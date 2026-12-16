"""Consumer-side checks; mere existence of an ODD topic is insufficient."""
import math


def require_status(status: dict | None, received_wall: float | None, now: float,
                   profile: str, max_age_s: float, *, admission: bool) -> None:
    if not isinstance(status, dict) or received_wall is None:
        raise RuntimeError("ODD monitor unavailable: start odd_monitor.sh monitor first")
    age = now - received_wall
    if not math.isfinite(age) or age < 0 or age >= max_age_s:
        raise RuntimeError("ODD status heartbeat stale")
    if status.get("schema_version") != 1 or status.get("profile") != profile:
        raise RuntimeError("ODD status schema/profile mismatch")
    if not isinstance(status.get("config_sha256"), str) or len(status["config_sha256"]) != 64:
        raise RuntimeError("ODD status missing policy fingerprint")
    if status.get("stop_required") is not False:
        raise RuntimeError("ODD stop latch: " + str(status.get("latched_reasons")))
    allowed = ("NORMAL",) if admission else ("NORMAL", "DEGRADED")
    flag = "admission_allowed" if admission else "continue_allowed"
    if status.get("state") not in allowed or status.get(flag) is not True:
        raise RuntimeError("ODD policy denied motion: " + str(status.get("reasons")))
