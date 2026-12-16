"""Revoke motion admission before host emergency pause; pause is NOT STOP."""
from pathlib import Path
from drive_stop_coordinator import Coordinator

def record_unconfirmed_pause(log_dir,reason):
    log=Path(log_dir)
    (log/'mode-coordinator.enabled').unlink(missing_ok=True)
    co=Coordinator(log)
    co.fail('SIMULATION_PAUSED_STOP_UNCONFIRMED: '+str(reason))
    # Preserve unresolved requests. Only fresh server responses may settle them.
    return co.snapshot()
