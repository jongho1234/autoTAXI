"""Corroborate latched API state with installed periodic transition telemetry."""
def mode_confirmed(mode, in_transition, debug, received_at, now, expected=1):
    label={1:'STOP',2:'AUTONOMOUS'}.get(expected)
    return bool(label and mode==expected and not in_transition and debug is not None and
                received_at is not None and 0<=now-received_at<1.0 and
                debug.status==label and not debug.in_transition)


def carla_ego_snapshot(world, previous_frame=None, *, wait=True):
    """Observe one fresh bridge-owned frame. Never advance the simulator.

    A new CARLA client can initially report no actors or cached/default actor
    state. Position and speed must come from the same received snapshot.
    Missing/duplicate frames or ambiguous ego identity cannot confirm HOLD.
    """
    try:
        snapshot=world.wait_for_tick(2.0) if wait else world.get_snapshot()
        if snapshot is None or (previous_frame is not None and snapshot.frame<=previous_frame):
            return None
        egos=[e for e in world.get_actors().filter('vehicle.*')
              if e.attributes.get('role_name')=='ego_vehicle']
        if len(egos)!=1:return None
        actor=snapshot.find(egos[0].id)
        if actor is None:return None
        return {'frame':snapshot.frame,'sim_time':snapshot.timestamp.elapsed_seconds,'speed':actor.get_velocity().length(),
                'position':actor.get_transform().location}
    except RuntimeError:
        return None


class PhysicalStopWindow:
    """Accumulate only advancing, contiguous simulator observations, never wall time."""
    def __init__(self, seconds=2., speed_limit=.1, drift_limit=.05):
        self.seconds=seconds;self.speed_limit=speed_limit;self.drift_limit=drift_limit
        self.reset()

    def reset(self):
        self.origin=None;self.start=None;self.previous=None;self.duration=0.

    def update(self, sample, telemetry_ok, wall_now):
        import math
        if sample is None or not telemetry_ok:
            self.reset();return False
        sim=sample['sim_time'];frame=sample['frame'];p=sample['position']
        xyz=(p.x,p.y,p.z);speed=sample['speed']
        if not all(math.isfinite(v) for v in (*xyz,sim,speed,wall_now)) or abs(speed)>=self.speed_limit:
            self.reset();return False
        if self.previous is not None:
            old_frame,old_sim,old_wall=self.previous
            if frame<=old_frame or sim<=old_sim or not 0<wall_now-old_wall<1. or sim-old_sim>=1.:
                self.reset()
        if self.origin is None or math.dist(xyz,self.origin)>self.drift_limit:
            self.origin=xyz;self.start=sim
        self.previous=(frame,sim,wall_now);self.duration=sim-self.start
        return self.duration>=self.seconds
