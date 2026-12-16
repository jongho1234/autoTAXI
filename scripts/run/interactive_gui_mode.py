"""Connect RViz's remapped Auto/Stop buttons to the existing guarded GUI flow."""
import json
import os
import time
from pathlib import Path

from interactive_drive_admission import check_admission_state, mission_context


# Ground Truth publishes every 100 ms of simulation time. In the stationary
# capture the largest source gap was 100 ms and the largest observed
# clock-to-message offset was one 50 ms CARLA tick. Allow three source periods
# plus that tick before declaring loss.
GT_OBJECT_MAX_AGE_NS = 350_000_000
GT_OBJECT_CLOCK_LEAD_NS = 50_000_000
GT_OBJECT_STOP = 'ground_truth_vehicle_input_stale'


def queue_drive(directory, coordinator, *, expected_epoch=None, preset_weather_event=None):
    directory = Path(directory)
    # Passenger context reads Coordinator too; never nest its file lock.
    mission_context(directory)
    with coordinator.locked() as state:
        check_admission_state(state, state['epoch'] if expected_epoch is None else expected_epoch)
        status = directory / 'ui-command.status'
        if status.exists() and status.read_text().startswith('RUNNING'):
            raise RuntimeError('another GUI command is running')
        if (directory / 'drive-stop-latch').exists():
            raise RuntimeError('STOP is in progress')
        if preset_weather_event:
            from passenger.weather_handoff import scope, settled, source_matches
            event = scope(state)
            if not (event.get('id') == preset_weather_event and event.get('phase') == 'RECOVERED'
                    and event.get('epoch') == state['epoch'] and settled(state)
                    and source_matches(state, event.get('recovered_uuid'), event.get('generation'))):
                raise RuntimeError('Passenger weather recovery is no longer current')
            request = directory / 'ui-command.request'
            temporary = directory / f'.passenger-weather-drive.{os.getpid()}'
            temporary.write_text(f'drive-passenger-weather {state["epoch"]} {event["id"]}\n')
            try:
                if request.exists():
                    raise RuntimeError('Another GUI command is queued')
                event['phase'] = 'RESUMED'
                coordinator.write(state)
                os.link(temporary, request)
            finally:
                temporary.unlink(missing_ok=True)
            return
        # Exclusive creation rejects repeated button clicks; no direct DRIVE.
        with (directory / 'ui-command.request').open('x') as stream:
            stream.write('drive\n')


class GuiModeAdapter:
    def __init__(self, manager):
        from autoware_adapi_v1_msgs.srv import ChangeOperationMode
        from rclpy.clock import Clock, ClockType
        self.manager = manager
        self.pending_drive = None
        self.timer = manager.create_timer(
            0.1, self.poll_pending_drive, clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.services = [
            manager.create_service(ChangeOperationMode,
                '/interactive/disabled_rviz_mode/change_to_autonomous', self.auto),
            manager.create_service(ChangeOperationMode,
                '/interactive/disabled_rviz_mode/change_to_stop', self.stop),
        ]
        self.gt_enabled = os.environ.get('INTERACTIVE_CARLA_GROUND_TRUTH_OBJECTS') == '1'
        if self.gt_enabled:
            from autoware_perception_msgs.msg import DetectedObjects
            from rclpy.qos import qos_profile_sensor_data
            from rosgraph_msgs.msg import Clock as ClockMessage

            self.gt_clock = None
            self.gt_clock_started = None
            self.gt_clock_progress_at = None
            self.gt_last_stamp = None
            self.gt_pending_stamp = None
            self.gt_stale = False
            self.gt_diagnostic_counts = {}
            self.gt_diagnostic_last_detail = {}
            self.gt_diagnostic_summary_at = time.monotonic()
            self.gt_subscriptions = [
                manager.create_subscription(ClockMessage, '/clock', self.on_ground_truth_clock,
                                            qos_profile_sensor_data),
                manager.create_subscription(
                    DetectedObjects, '/perception/object_recognition/detection/carla_ground_truth/objects',
                    self.on_ground_truth_objects, qos_profile_sensor_data),
            ]
            self.gt_timer = manager.create_timer(
                0.1, self.check_ground_truth_input, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def on_ground_truth_clock(self, message):
        stamp = message.clock.sec * 10**9 + message.clock.nanosec
        if stamp <= 0 or stamp == self.gt_clock:
            return
        if self.gt_clock is None or stamp < self.gt_clock:
            self.gt_clock_started = stamp
            self.gt_last_stamp = None
            self.gt_pending_stamp = None
        self.gt_clock = stamp
        self.gt_clock_progress_at = time.monotonic()
        pending = self.gt_pending_stamp
        if pending is not None and pending <= stamp:
            self.gt_pending_stamp = None
            self.accept_ground_truth_stamp(pending, rechecked=True)

    def on_ground_truth_objects(self, message):
        stamp = message.header.stamp.sec * 10**9 + message.header.stamp.nanosec
        if message.header.frame_id != 'map':
            self.record_ground_truth_decision('rejected', 'invalid_frame', stamp)
            return
        self.accept_ground_truth_stamp(stamp)

    def accept_ground_truth_stamp(self, stamp, *, rechecked=False):
        clock = self.gt_clock
        if clock is None:
            reason = 'clock_unavailable'
        elif stamp <= 0:
            reason = 'nonpositive_stamp'
        elif stamp < clock - GT_OBJECT_MAX_AGE_NS:
            reason = 'stamp_too_old'
        elif self.gt_last_stamp is not None and stamp <= self.gt_last_stamp:
            reason = 'duplicate_or_older_stamp'
        elif stamp <= clock + GT_OBJECT_CLOCK_LEAD_NS:
            self.gt_last_stamp = stamp
            self.record_ground_truth_decision('accepted', 'clock_caught_up' if rechecked else 'in_window', stamp)
            return
        elif stamp > clock + GT_OBJECT_MAX_AGE_NS:
            reason = 'stamp_too_far_ahead'
        elif self.gt_pending_stamp is not None and stamp >= self.gt_pending_stamp:
            reason = 'earlier_stamp_pending'
        else:
            # Keep the earliest candidate until /clock actually reaches it.
            self.gt_pending_stamp = stamp
            self.record_ground_truth_decision('deferred', 'clock_behind', stamp)
            return
        self.record_ground_truth_decision('rejected', reason, stamp)

    def record_ground_truth_decision(self, decision, reason, stamp):
        key = f'{decision}:{reason}'
        self.gt_diagnostic_counts[key] = self.gt_diagnostic_counts.get(key, 0) + 1
        now = time.monotonic()
        fields = dict(clock_ns=self.gt_clock, header_stamp_ns=stamp,
                      last_source_stamp_ns=self.gt_last_stamp)
        if decision != 'accepted' or reason == 'clock_caught_up':
            if now - self.gt_diagnostic_last_detail.get(decision, float('-inf')) >= 1.0:
                self.gt_diagnostic_last_detail[decision] = now
                self.manager.log('ground_truth_input_decision', decision=decision,
                                 reason=reason, wall_ns=time.time_ns(), **fields)
        if now - self.gt_diagnostic_summary_at >= 5.0:
            self.gt_diagnostic_summary_at = now
            self.manager.log('ground_truth_input_summary', counts=self.gt_diagnostic_counts,
                             decision=decision, reason=reason, wall_ns=time.time_ns(), **fields)
            self.gt_diagnostic_counts = {}

    def check_ground_truth_input(self):
        if self.gt_clock is None or time.monotonic() - self.gt_clock_progress_at >= .35:
            # A frozen clock is handled by the existing simulation-pause barrier.
            # It cannot refresh the source, clear a latch, or establish a STOP.
            return
        coordinator = self.manager.mode_coordinator
        if self.gt_clock - (self.gt_last_stamp or self.gt_clock_started) < GT_OBJECT_MAX_AGE_NS:
            if not self.gt_stale or self.gt_last_stamp is None:
                return
            with coordinator.locked() as state:
                if not (state['state'] == 'HOLD' and state['confirmed']
                        and state['final_stop'] and state['last_stop_ok'] and not state['pending']):
                    return
                if (state.get('drive_inhibit') or {}).get('reason') == GT_OBJECT_STOP:
                    del state['drive_inhibit']
                    coordinator.write(state)
            self.gt_stale = False
            self.manager.log('ground_truth_input_recovered_hold', stamp_ns=self.gt_last_stamp)
            return

        if (Path(self.manager.log_dir) / 'drive-stop-latch').exists():
            # An existing STOP dispatcher already owns the stop transaction.
            return
        with coordinator.locked() as state:
            moving_admission = state['state'] in ('DRIVE_PENDING', 'DRIVING')
            already_held = (state['state'] == 'HOLD' and state['confirmed']
                            and state['last_stop_ok'] and not state['pending'])
            if not state.get('drive_inhibit'):
                state['drive_inhibit'] = {'reason': GT_OBJECT_STOP, 'mission_id': GT_OBJECT_STOP}
                coordinator.write(state)
        if self.gt_stale and not moving_admission:
            return
        self.gt_stale = True
        self.manager.log('ground_truth_input_stale', clock_ns=self.gt_clock, wall_ns=time.time_ns(),
                         last_source_stamp_ns=self.gt_last_stamp, pending_stamp_ns=self.gt_pending_stamp)
        if already_held:
            # The inhibit above already blocks a departure until fresh input
            # returns. Another STOP would only cancel the passenger's trip.
            return
        from autoware_adapi_v1_msgs.srv import ChangeOperationMode
        self.request_stop(ChangeOperationMode.Request(), GT_OBJECT_STOP)

    def _route_reply(self):
        path = Path(self.manager.log_dir) / 'route-response.json'
        return json.loads(path.read_text()) if path.exists() else {}

    def _route_reply_pending(self, reply, state):
        if reply.get('message') == 'route request pending':
            return True
        if reply.get('outcome') != 'UNKNOWN_TIMEOUT' or reply.get('phase') != 'set_route_points':
            return False
        # A deadline can expire just before the fenced API callback arrives.
        # Give only an already-observed, still-owned point Route a short grace.
        path = Path(self.manager.log_dir) / 'route-response.json'
        if time.time() - path.stat().st_mtime > 1.0:
            return False
        ownership = state.get('route_ownership') or {}
        lease = ownership.get('lease') or {}
        receipt = ownership.get('pending') or {}
        uuid = receipt.get('observed_uuid')
        return (
            lease.get('phase') == 'ACTIVE' and lease.get('family') == 'normal'
            and lease.get('epoch') == state['epoch']
            and lease.get('generation') == reply.get('goal_generation')
            and receipt.get('owner') == 'gui' and receipt.get('action') == 'set'
            and all(receipt.get(key) == lease.get(key)
                    for key in ('epoch', 'revision', 'generation', 'mission_id'))
            and bool(uuid and any(uuid)) and uuid == ownership.get('route_uuid')
        )

    def _check_weather(self):
        if self.manager.world.get_weather().precipitation >= self.manager.args.rain_threshold:
            raise RuntimeError('Rain safety stop active; ordinary GUI Drive is blocked until weather clears')

    def cancel_pending_drive(self, reason):
        if self.pending_drive is not None:
            self.pending_drive = None
            self.manager.log('gui_auto_wait_cancelled', reason=reason)

    def defer_drive(self):
        manager = self.manager
        directory = Path(manager.log_dir)
        reply = self._route_reply()
        generation = manager.goal_generation
        if reply.get('goal_generation') != generation:
            return False
        state = manager.mode_coordinator.snapshot()
        if not self._route_reply_pending(reply, state):
            return False
        from passenger_door_sequence import DRIVE_INTERLOCK
        epoch = state['epoch']
        check_admission_state(state, epoch)
        status = directory / 'ui-command.status'
        if ((status.exists() and status.read_text().startswith(('RUNNING', 'QUEUED')))
                or any((directory / name).exists() for name in
                       ('drive-stop-latch', 'ui-command.request', DRIVE_INTERLOCK))):
            raise RuntimeError('another GUI command, STOP, or Passenger door sequence is active')
        goal = json.loads((directory / 'selected-goal-pose.json').read_text())
        iteration = manager.iteration_state().get('iteration')
        if (not goal.get('valid') or goal.get('goal_generation') != generation
                or goal.get('iteration') != iteration or reply.get('iteration') != iteration):
            return False
        if self.pending_drive is None:
            # A point Goal may require both clear_route and set_route_points.
            self.pending_drive = (iteration, generation, epoch, time.monotonic() + 16.0)
            manager.log('gui_auto_waiting_for_route', iteration=iteration, generation=generation)
        return True

    def poll_pending_drive(self):
        if self.pending_drive is None:
            return
        iteration, generation, epoch, deadline = self.pending_drive
        manager = self.manager
        try:
            if (time.monotonic() >= deadline or generation != manager.goal_generation
                    or iteration != manager.iteration_state().get('iteration')):
                raise RuntimeError('Goal changed or Drive wait expired')
            self._check_weather()
            state = manager.mode_coordinator.snapshot()
            check_admission_state(state, epoch)
            reply = self._route_reply()
            if (reply.get('iteration'), reply.get('goal_generation')) != (iteration, generation):
                raise RuntimeError('Route reply changed while waiting for Drive')
            if not reply.get('success'):
                if self._route_reply_pending(reply, state):
                    return
                raise RuntimeError(reply.get('message') or 'Route rejected')
            queue_drive(manager.log_dir, manager.mode_coordinator, expected_epoch=epoch)
            self.pending_drive = None
            manager.log('gui_auto_wait_dispatched', iteration=iteration, generation=generation)
        except (OSError, ValueError, KeyError, RuntimeError) as error:
            self.cancel_pending_drive(str(error))

    def auto(self, request, response):
        try:
            self._check_weather()
            if self.pending_drive is not None or self.defer_drive():
                response.status.message = 'Auto waiting for this Goal Route; existing Drive checks will follow'
            else:
                queue_drive(self.manager.log_dir, self.manager.mode_coordinator)
                response.status.message = 'Auto queued: current Route and physical HOLD checks precede Coordinator DRIVE'
            response.status.success = True
        except (OSError, ValueError, KeyError, RuntimeError) as error:
            response.status.success = False
            response.status.message = str(error)
        self.manager.log('gui_auto_admission', accepted=response.status.success,
                         reason=response.status.message)
        return response

    def request_stop(self, request, reason):
        # Revoke in-flight/queued Drive immediately, not after dispatcher polling.
        # GuardedClient preserves and resolves the real STOP service response.
        self.cancel_pending_drive(reason)
        self.manager.mode_coordinator.fail(reason)
        requested_wall_ns = time.time_ns()
        future = self.manager.change_stop.call_async(request)
        self.manager._gui_stop_future = future
        directory = Path(self.manager.log_dir)
        (directory / 'mode-coordinator.enabled').unlink(missing_ok=True)
        temporary = directory / 'ui-command.stop.tmp'
        temporary.write_text('hold\n')
        os.replace(temporary, directory / 'ui-command.request')
        if reason == GT_OBJECT_STOP:
            self.manager.log('gui_stop_requested', reason=reason, wall_ns=requested_wall_ns,
                             clock_ns=self.gt_clock, last_source_stamp_ns=self.gt_last_stamp)
        else:
            self.manager.log('gui_stop_requested', reason=reason)

    def stop(self, request, response):
        self.request_stop(request, 'explicit RViz STOP')
        response.status.success = True
        response.status.message = 'STOP requested; physical HOLD confirmation pending'
        return response
