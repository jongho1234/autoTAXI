"""Stationary safety adapter installed inside the sole CARLA bridge process.

No trajectory generation, extra ticks, or actor repositioning.
Autoware owns all moving steering/acceleration. The adapter supplies a stationary
brake before the first spawn tick and whenever native Drive is not admitted,
and only attenuates Ford Crown's initial native throttle ramp.
"""
import json
import time
import math
import threading
from pathlib import Path

from bridge_hold_policy import HoldRelease, LaunchThrottle


def install(interface, provider):
    import carla
    from autoware_adapi_v1_msgs.msg import OperationModeState
    from autoware_control_msgs.msg import Control
    from autoware_vehicle_msgs.msg import GearCommand
    from autoware_operation_mode_transition_manager.msg import OperationModeTransitionManagerDebug
    from rclpy.qos import QoSProfile, DurabilityPolicy
    from coordinator_deployment import verify_permit

    def brake(moving=False):
        return carla.VehicleControl(throttle=0., brake=1., hand_brake=not moving)

    original_spawn = provider.request_new_actor

    def spawn(model, spawn_point, rolename="scenario", **kwargs):
        if rolename != "ego_vehicle":
            return original_spawn(model, spawn_point, rolename, **kwargs)
        # Suppress only provider's premature initialization tick. SensorWrapper's
        # existing bridge-owned tick follows, after this brake has been applied.
        kwargs['tick'] = False
        actor = original_spawn(model, spawn_point, rolename, **kwargs)
        if actor is None:
            raise RuntimeError('Ego spawn failed')
        actor.apply_control(brake())
        print(json.dumps({'event': 'spawn_hold_before_first_tick', 'actor_id': actor.id,
                          'requested_transform': str(spawn_point),
                          'provider_z_offset_m': .2, 'brake': 1., 'hand_brake': True}), flush=True)
        return actor

    provider.request_new_actor = staticmethod(spawn)
    original_subs = interface._initialize_subscriptions
    original_control = interface.control_callback
    original_step = interface.run_step

    def subscriptions(self):
        self._hold_release = HoldRelease()
        self._launch_throttle = LaunchThrottle()
        self._hold_command_lock = threading.Lock()
        self._hold_command = None
        self._force_final_control = None
        self._force_final_stamp = None
        self._hold_control_message = None
        self._hold_gear_message = None
        self._launch_trace_until = None
        self._handoff_trace_last_brake = 1.
        self._hold_mode = None
        self._hold_debug = None
        self._hold_debug_at = self._hold_control_at = None
        self._hold_last_state = None
        self._hold_log_at = 0.
        original_subs(self)
        self.current_control = brake()
        def mode(msg):
            self._hold_mode = msg
        def debug(msg):
            self._hold_debug = msg
            self._hold_debug_at = time.monotonic()
        self._hold_mode_sub = self.ros2_node.create_subscription(
            OperationModeState, '/api/operation_mode/state', mode,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self._hold_debug_sub = self.ros2_node.create_subscription(
            OperationModeTransitionManagerDebug,
            '/control/autoware_operation_mode_transition_manager/debug_info', debug, 10)
        from rclpy.qos import qos_profile_sensor_data
        self._launch_control_sub = self.ros2_node.create_subscription(
            Control, '/control/command/control_cmd',
            lambda m: setattr(self, '_hold_control_message', m), qos_profile_sensor_data)
        self._launch_gear_sub = self.ros2_node.create_subscription(
            GearCommand, '/control/command/gear_cmd',
            lambda m: setattr(self, '_hold_gear_message', m), qos_profile_sensor_data)

    def control(self, msg):
        with self._hold_command_lock:
            stamp = msg.header.stamp.sec + msg.header.stamp.nanosec*1e-9
            sim = getattr(self, 'timestamp', None)
            values = (msg.actuation.accel_cmd, msg.actuation.brake_cmd, msg.actuation.steer_cmd)
            valid = (sim is not None and math.isfinite(stamp) and stamp > 0
                     and -.05 <= sim-stamp < .5
                     and all(math.isfinite(x) for x in values)
                     and 0 <= values[0] <= 1 and 0 <= values[1] <= 1)
            if not valid:
                self._hold_control_at = None
                self._hold_command = {'valid': False, 'stamp': stamp, 'received_sim': sim}
                return
            original_control(self, msg)
            if self.physics_control and self.ego_actor:
                self._hold_control_at = time.monotonic()
                self._hold_command = {'valid': True, 'stamp': stamp, 'received_sim': sim,
                                      'force_stamp_key': (int(msg.header.stamp.sec),
                                                          int(msg.header.stamp.nanosec)),
                                      'received_monotonic': self._hold_control_at,
                                      'throttle': values[0], 'brake': values[1]}

    def initialpose(self, msg):
        # Persistent sessions already use STOP -> destroy/spawn -> localization.
        # The upstream /initialpose callback bypasses that and calls set_transform.
        self.logger.warning('Direct /initialpose teleport rejected; use Interactive Start')

    def step(self, input_data, timestamp):
        original_step(self, input_data, timestamp)
        # Match the exact native object with its receipt, not an asynchronously
        # observed ROS message from a different frame.
        with self._hold_command_lock:
            native = self.current_control
            command = self._hold_command
            control_at = self._hold_control_at
        try:
            journal = json.loads(Path('/interactive_logs/mode-coordinator.json').read_text())
        except (OSError, ValueError):
            journal = {}
        mode = self._hold_mode
        debug = self._hold_debug
        permitted = verify_permit('/interactive_logs', journal.get('epoch'))
        # Snapshot callback timestamps BEFORE sampling observation time. File
        # verification can let a callback run; using an earlier `now` then
        # rejects that fresh command as coming from the future and pulses brake.
        debug_at = self._hold_debug_at
        now = time.monotonic()
        autonomous = bool(mode and mode.mode == 2 and not mode.is_in_transition)
        debug_fresh = bool(debug and debug_at is not None
                           and 0 <= now-debug_at < 1.
                           and debug.status == 'AUTONOMOUS' and not debug.in_transition)
        ford = self.ego_actor.type_id == 'vehicle.ford.crown'
        gear_msg = self._hold_gear_message
        gear_age = (timestamp-gear_msg.stamp.sec-gear_msg.stamp.nanosec*1e-9
                    if gear_msg else None)
        forward_requested = bool(gear_msg and gear_msg.command == GearCommand.DRIVE
                                 and -.05 <= gear_age < .5)
        actual_control = self.ego_actor.get_control()
        velocity = self.ego_actor.get_velocity().length()
        # Upstream adapter ignores GearCommand and always reports DRIVE. CARLA
        # does NOT select 1st when reverse=false remains unchanged: its default
        # automatic transmission can stay neutral while the engine spins up.
        # Honour native DRIVE under full stationary brake, before any throttle.
        gear_ready = not ford or self._launch_throttle.forward_gear_ready(
            timestamp, forward_requested, actual_control.gear, actual_control.reverse, velocity)
        allowed = self._hold_release.allow(now, journal, permitted, autonomous and gear_ready,
                                           debug_fresh, control_at)
        output = native if allowed else brake(velocity >= .1)
        if ford:
            try:
                weather_native = False
                if allowed and permitted:
                    try:
                        permit = json.loads(Path('/interactive_logs/mode-coordinator.enabled').read_text())
                        weather_native = self._hold_release.weather_native_actuation(journal, permit)
                    except (OSError, ValueError):
                        weather_native = False
                pitch = self.ego_actor.get_transform().rotation.pitch if allowed and not weather_native else 0.
                throttle = self._launch_throttle.filter(
                    timestamp, native.throttle, native.brake, velocity, allowed, uphill_pitch=pitch)
                if weather_native:
                    # Forward the validated native demand, not a synthesized
                    # pedal or a guessed hill threshold. Brake always wins.
                    throttle = 0. if native.brake > 0 else native.throttle
                if allowed:
                    # Copy, never mutate a callback-owned native command.
                    output = carla.VehicleControl(throttle=throttle, steer=native.steer,
                        brake=native.brake, hand_brake=native.hand_brake, reverse=native.reverse,
                        manual_gear_shift=native.manual_gear_shift, gear=native.gear)
                    if self._launch_throttle.hill_brake:
                        output = brake(moving=True)
            except ValueError:
                allowed = False
                self._launch_throttle.reset()
                output = brake(velocity >= .1)
            if not allowed and forward_requested and velocity < .01:
                output.manual_gear_shift = True
                output.gear = 1
                output.reverse = False
        state = 'AUTOWARE' if allowed else 'BRAKE_HOLD'
        if allowed and self._hold_last_state != 'AUTOWARE':
            self._launch_trace_until = timestamp+12.
        if allowed and self._handoff_trace_last_brake > 0 and native.brake == 0:
            # Observe a warm signal restart too, without changing its output.
            self._launch_trace_until = timestamp+3.
        self._handoff_trace_last_brake = native.brake
        if self._launch_trace_until is not None and timestamp <= self._launch_trace_until:
            snapshot = self.ego_actor.get_world().get_snapshot()
            actor = snapshot.find(self.ego_actor.id)
            applied = self.ego_actor.get_control()
            ctrl = self._hold_control_message
            print(json.dumps({'event':'launch_handoff_trace','sim':timestamp,
                'frame':snapshot.frame,'snapshot_sim':snapshot.timestamp.elapsed_seconds,
                'state':state,'epoch':journal.get('epoch'),'actuation_receipt':command,
                'native_gear_command':gear_msg.command if gear_msg else None,
                'gear_command_age':gear_age,'gear_ready':gear_ready,
                'control_stamp':ctrl.stamp.sec+ctrl.stamp.nanosec*1e-9 if ctrl else None,
                'control_speed':ctrl.longitudinal.velocity if ctrl else None,
                'control_acceleration':ctrl.longitudinal.acceleration if ctrl else None,
                'native':[native.throttle,native.brake,native.hand_brake],
                'output_for_next_tick':[output.throttle,output.brake,output.hand_brake],
                'actor_control':[applied.throttle,applied.brake,applied.hand_brake,applied.gear],
                'speed':actor.get_velocity().length() if actor else None,
                'acceleration':str(actor.get_acceleration()) if actor else None,
                'launch_filter_complete':self._launch_throttle.complete,
                'hill_launch_brake':self._launch_throttle.hill_brake,
                'weather_native_actuation':bool(ford and allowed and weather_native)}),flush=True)
        # The force controller runs after this safety gate returns its final
        # CARLA command. Preserve provenance only when native actuation was
        # fresh and the existing gate admitted it; never pair a synthesized
        # BRAKE_HOLD output with an older Control message.
        self._force_final_control = output
        self._force_final_stamp = (
            command.get('force_stamp_key')
            if allowed and not self._launch_throttle.hill_brake and command and command.get('valid')
            else None
        )
        if state != self._hold_last_state or (not allowed and now-self._hold_log_at > 2.):
            t = self.ego_actor.get_transform()
            print(json.dumps({'event':'bridge_hold', 'sim':timestamp, 'actor_id':self.ego_actor.id,
                              'state':state, 'x':t.location.x, 'y':t.location.y, 'z':t.location.z,
                              'speed':velocity, 'native_throttle':native.throttle,
                              'native_brake':native.brake, 'brake':output.brake,
                              'hand_brake':output.hand_brake, 'gear':output.gear,
                              'manual_gear_shift':output.manual_gear_shift,
                              'gear_ready':gear_ready, 'epoch':journal.get('epoch')}), flush=True)
            self._hold_log_at = now
            self._hold_last_state = state
        return output

    interface._initialize_subscriptions = subscriptions
    interface.control_callback = control
    interface.initialpose_callback = initialpose
    interface.run_step = step
