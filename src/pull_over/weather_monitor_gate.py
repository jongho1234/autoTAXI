"""Weather-monitor admission gate for the GUI executor.

The passive monitor starts with UNKNOWN until it receives a CARLA snapshot.
An UNKNOWN weather observation is not permission to drive.  It may only be
waited out while an already requested STOP is in progress or confirmed.
"""


def weather_monitor_gate(status, expected_config_sha, coordinator_state):
    """Return ACCEPT, WAIT_STOPPED, or REJECT for one monitor observation.

    Invalid scope/hash are never tolerated.  UNKNOWN is tolerated only as a
    non-driving transient while STOPPING or HOLD; the caller must suppress
    progress for that observation and retain its bounded stage timeout.
    """
    if not isinstance(status, dict):
        return "REJECT"
    if (
        status.get("scope") != "weather_only"
        or status.get("config_sha256") != expected_config_sha
    ):
        return "REJECT"
    state = status.get("state")
    if state in ("OUTSIDE", "NORMAL"):
        return "ACCEPT"
    if state == "UNKNOWN" and coordinator_state in ("STOPPING", "HOLD"):
        return "WAIT_STOPPED"
    return "REJECT"


def recovery_weather_interrupted(status, precipitation, recovery_armed):
    """A confirmed renewed violation fences recovery; no additional debounce.

    Caller must first validate scope/hash and observation freshness. UNKNOWN is
    not clearance and is handled by the existing fail-closed monitor gate.
    """
    import math
    return bool(recovery_armed and (status.get('state') == 'OUTSIDE' or
        (math.isfinite(precipitation) and precipitation >= 10.)))
