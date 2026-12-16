"""Conservative *preselection* of forward, same-direction GUI shoulder goals.

Only filters map-derived proposals. It never certifies routing, parking,
obstacles, drivable area, or Drive permission. The accepted native Route,
Planner output, and Coordinator remain the final authorities.
"""
import math

DEFAULT_GUI_SHOULDER_DIRECTION = {
    'min_forward_m': 10.0,
    'max_heading_difference_deg': 60.0,
    'min_right_lateral_m': -2.5,
    'max_right_lateral_m': 12.0,
}


def direction_policy(overrides=None):
    """Validate limits so malformed config cannot silently disable filtering."""
    policy = dict(DEFAULT_GUI_SHOULDER_DIRECTION)
    if overrides:
        unknown = set(overrides) - set(policy)
        if unknown:
            raise ValueError('UNKNOWN_GUI_DIRECTION_SETTING: ' + ','.join(sorted(unknown)))
        policy.update(overrides)
    try:
        policy = {key: float(value) for key, value in policy.items()}
    except (TypeError, ValueError, OverflowError) as error:
        raise ValueError('INVALID_GUI_DIRECTION_SETTING') from error
    if any(not math.isfinite(value) for value in policy.values()):
        raise ValueError('INVALID_GUI_DIRECTION_SETTING')
    if not 2 <= policy['min_forward_m'] <= 50:
        raise ValueError('INVALID_GUI_MIN_FORWARD')
    if not 10 <= policy['max_heading_difference_deg'] <= 90:
        raise ValueError('INVALID_GUI_HEADING_DIFFERENCE')
    if not -5 <= policy['min_right_lateral_m'] <= 0:
        raise ValueError('INVALID_GUI_RIGHT_LATERAL_MIN')
    if not 2 <= policy['max_right_lateral_m'] <= 20:
        raise ValueError('INVALID_GUI_RIGHT_LATERAL_MAX')
    return policy


def assess_shoulder_goal(current_pose, goal_pose, policy=None):
    """Current/goal are (x,y,yaw) in ROS map frame; metres and radians.

    A local tangent check cannot prove global lanelet routing through a bend.
    That is why this deliberately may reject some legitimate turns; native
    routing must still validate every proposal that passes it.
    """
    p = direction_policy(policy)
    try:
        cx, cy, cyaw = (float(v) for v in current_pose)
        gx, gy, gyaw = (float(v) for v in goal_pose)
    except (ValueError, TypeError, OverflowError) as error:
        raise ValueError('INVALID_GUI_DIRECTION_POSE') from error
    if not all(math.isfinite(v) for v in (cx,cy,cyaw,gx,gy,gyaw)):
        raise ValueError('INVALID_GUI_DIRECTION_POSE')
    dx, dy = gx-cx, gy-cy
    forward = dx*math.cos(cyaw) + dy*math.sin(cyaw)
    right = dx*math.sin(cyaw) - dy*math.cos(cyaw)
    difference = abs((gyaw-cyaw+math.pi)%(2*math.pi)-math.pi)
    heading_deg = math.degrees(difference)
    if forward < p['min_forward_m']:
        reason = 'GOAL_NOT_FAR_ENOUGH_FORWARD'
    elif heading_deg > p['max_heading_difference_deg']:
        reason = 'GOAL_HEADING_INCOMPATIBLE'
    elif right < p['min_right_lateral_m']:
        reason = 'GOAL_LEFT_OF_FORWARD_CORRIDOR'
    elif right > p['max_right_lateral_m']:
        reason = 'GOAL_TOO_FAR_TO_RIGHT'
    else:
        reason = 'DIRECTIONALLY_ELIGIBLE_NATIVE_VALIDATION_REQUIRED'
    return dict(eligible=reason.startswith('DIRECTIONALLY_ELIGIBLE'), reason=reason,
                forward_m=round(forward,4), right_lateral_m=round(right,4),
                heading_difference_deg=round(heading_deg,4))
