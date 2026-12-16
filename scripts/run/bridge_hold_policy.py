"""Fail-closed release decision for the existing bridge's stopped-vehicle brake.

This module cannot send commands or authorize Drive. It only permits the bridge
to return the native Autoware actuation after the existing admission completes.
"""


class HoldRelease:
    def __init__(self):
        self.epoch = None
        self.armed_at = None

    def allow(self, now, journal, permit, autonomous, debug_fresh, control_at):
        eligible = (permit and autonomous and debug_fresh
                    and journal.get("state") == "DRIVING"
                    and not journal.get("pending")
                    and not journal.get("drive_inhibit"))
        if not eligible:
            self.epoch = self.armed_at = None
            return False
        if self.epoch != journal.get("epoch"):
            self.epoch = journal.get("epoch")
            self.armed_at = now
        return (control_at is not None and control_at > self.armed_at
                and 0 <= now - control_at < .5)

    @staticmethod
    def weather_native_actuation(journal, permit):
        """Select an already-admitted weather manoeuvre, never authorize Drive.

        Caller must still pass verify_permit and allow() for this tick. The
        weather executor writes this permit only after native path/scene and
        physical HOLD validation. Its native low-speed/acceleration limits
        must not be replaced with the extra cold-launch pedal attenuator.
        """
        mission = journal.get('weather_mission', {})
        return bool(journal.get('state') == 'DRIVING'
            and not journal.get('pending') and not journal.get('drive_inhibit')
            and mission.get('mission_id')
            and mission.get('normal_suspended')
            and mission.get('phase') in ('WEATHER_PULL_OVER_PLANNING',
                'WEATHER_PULL_OVER_DRIVING', 'WEATHER_RESUMING')
            and permit.get('scope') == 'gui_weather'
            and permit.get('checks_passed') is True
            and permit.get('epoch') == journal.get('epoch')
            and permit.get('mission_id') == mission.get('mission_id'))


class LaunchThrottle:
    """Attenuate native Ford launch effort; never create a driving command.

    Simulation-time positive slew 0.05 pedal/s, never above native demand.
    A fixed 0.10 standstill ceiling was tested but prevented the Crown from
    leaving its ~0.09m/s creep region even after first gear preparation. Keep
    the smooth transition without that uncalibrated steady-state ceiling.
    This is not an acceleration guarantee. No reduction delay.
    Release only after native demand is met for 1s above 0.5m/s, so leaving
    the launch phase cannot cause a step. STOP/revocation resets immediately.
    """
    def __init__(self):
        self.reset()

    def reset(self):
        self.last_time = None
        self.last_throttle = 0.
        self.matched_since = None
        self.complete = False
        self.neutral_shift_since = None
        self.forward_gear_seen = False
        self.hill_brake = False
        self.hill_released = False
        self.hill_assist = False

    def forward_gear_ready(self, sim, forward_requested, gear, reverse, speed):
        """Keep native control during a bounded moving automatic gear shift.

        CARLA briefly reports neutral between automatic forward gears. It is
        not a new standstill launch. Initial neutral/reverse and an unbounded
        neutral condition still require the existing brake/gear preparation.
        This never grants Coordinator/permit/mode or command-freshness approval.
        """
        if not forward_requested or reverse:
            self.neutral_shift_since = None
            self.forward_gear_seen = False
            return False
        if gear >= 1:
            self.neutral_shift_since = None
            self.forward_gear_seen = True
            return True
        if gear == 0 and self.forward_gear_seen and speed >= .5:
            if self.neutral_shift_since is None:
                self.neutral_shift_since = sim
            if 0 <= sim-self.neutral_shift_since < .5:
                return True
        self.neutral_shift_since = None
        self.forward_gear_seen = False
        return False

    def filter(self, sim, throttle, brake, speed, allowed, *, uphill_pitch=0.):
        import math
        if not allowed:
            self.reset()
            return 0.
        if not all(math.isfinite(v) for v in (sim, throttle, brake, speed, uphill_pitch)):
            raise ValueError('nonfinite launch observation')
        dt = 0. if self.last_time is None else sim-self.last_time
        if dt < 0 or dt > .2:
            raise ValueError('launch simulation clock discontinuity')
        self.last_time = sim
        self.hill_brake = False
        if brake > 0:
            if speed < .15:
                self.hill_released = False
            self.hill_assist = False
            self.last_throttle = 0.
            self.matched_since = None
            return 0.
        # Uphill start: build the pedal that holds this grade with the brake still
        # applied, then release. The native demand alone is too small on a grade:
        # it left the car braked for ever above 12 deg and rolling back below it.
        holding = min(.65, .047*uphill_pitch)
        if throttle > 0 and uphill_pitch >= 2. and speed < .15 and not self.hill_released:
            self.last_throttle = min(max(throttle, holding), self.last_throttle + .75*dt)
            if self.last_throttle < holding:
                self.hill_brake = True
                return 0.
            self.hill_released = True
            self.hill_assist = True
        if self.hill_assist:
            if speed < 1. and uphill_pitch >= 2. and throttle > 0:
                self.last_throttle = max(throttle, holding)
                return self.last_throttle
            self.hill_assist = False
        if self.complete:
            return throttle
        out = min(throttle, self.last_throttle + (.75 if self.hill_released else .05)*dt)
        self.last_throttle = out
        if speed >= .5 and abs(out-throttle) < 1e-6:
            if self.matched_since is None:
                self.matched_since = sim
            if sim-self.matched_since >= 1.:
                self.complete = True
        else:
            self.matched_since = None
        return out
