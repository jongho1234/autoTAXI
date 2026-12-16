"""Admission checks only; never changes a trajectory or sends vehicle commands."""
import math


def validate_speed_plan(requested_cap, received_cap, trajectory_speeds, *, hard_limit=1.0):
    """Reject a plan above the requested cap; tolerance is float32 roundoff only.

    Passing this check is NOT evidence of physical speed tracking. That requires
    separate CARLA measurements, STOP and HOLD observations.
    """
    tolerance = 1e-6
    if not all(math.isfinite(v) for v in (requested_cap, received_cap, hard_limit)):
        raise ValueError('non-finite speed limit')
    if not 0 < requested_cap <= hard_limit:
        raise ValueError('requested cap outside physical test limit')
    if not 0 < received_cap <= requested_cap + tolerance:
        raise ValueError('received limit exceeds requested cap or is invalid')
    speeds = list(trajectory_speeds)
    if not speeds or not all(math.isfinite(v) for v in speeds):
        raise ValueError('missing or non-finite trajectory speed')
    if max(abs(v) for v in speeds) > min(requested_cap, received_cap) + tolerance:
        raise ValueError('trajectory exceeds received/requested speed limit')


def validate_speed_window(samples, now, *, duration=2.0, freshness=0.3):
    """Require multiple fresh, already validated observations across the window."""
    if (len(samples) < 3 or now - samples[-1] > freshness
            or samples[-1] - samples[0] < duration
            or any(b <= a or b - a > freshness for a, b in zip(samples, samples[1:]))):
        raise ValueError('speed-plan observations are incomplete or stale')


def validate_speed_timestamps(sim_now, limit_stamp, trajectory_stamp, *, max_age=0.3):
    """Receipt freshness alone does not reject republished old ROS messages."""
    for stamp in (limit_stamp, trajectory_stamp):
        if not math.isfinite(stamp) or not math.isfinite(sim_now) or stamp <= 0:
            raise ValueError('invalid speed-plan simulation timestamp')
        age = sim_now - stamp
        if age < -1e-6 or age > max_age:
            raise ValueError('stale/future speed-plan simulation timestamp')


def validate_runtime_speed_parameters(node, values):
    """Only parameters whose installed native callbacks were verified.

    In Controller 0.52.0, max_acc readback changes but m_max_acc does not.
    It must be supplied at node construction, never certified by a hot readback.
    This allowlist is for the isolated/low-speed experiment, not arbitrary tuning.
    """
    allowed = {
        '/planning/scenario_planning/velocity_smoother': {'max_vel', 'engage_acceleration'},
        '/control/trajectory_follower/controller_node_exe': {'lpf_vel_error_gain'},
    }
    if node not in allowed or not values or set(values) - allowed[node]:
        raise ValueError('unverified/startup-only runtime parameter; readback is insufficient')
    if not all(math.isfinite(v) for v in values.values()):
        raise ValueError('non-finite runtime parameter')
