"""Diagnostic-only tracing: never issue CARLA RPCs from a trace boundary."""
import contextlib
import faulthandler
import json
import os
import threading
import time
import traceback

faulthandler.enable()
faulthandler.dump_traceback_later(45, repeat=True)
_seen = set()


def emit(stage, phase, values, **extra):
    owner = values.get("self")
    ego = values.get("actor", values.get("vehicle", getattr(owner, "ego_actor", None)))
    sensor = values.get("sensor")
    spec = values.get("sensor_spec", {})
    record = dict(stage=stage, phase=phase, time=time.time(), monotonic=time.monotonic(),
                  pid=os.getpid(), thread=threading.get_ident(),
                  ego_id=getattr(ego, "id", None), sensor_actor_id=getattr(sensor, "id", None),
                  sensor_type=spec.get("type"), sensor_id=spec.get("id"),
                  parent_id=getattr(values.get("vehicle"), "id", None),
                  map=values.get("map_name"), actor_count=values.get("actor_count"),
                  metadata_policy="no_RPC; live world/frame/alive from external observer")
    record.update(extra)
    world = values.get('world', getattr(owner, 'world', None))
    if world is None:
        world = values.get('self') if hasattr(values.get('self'), 'get_snapshot') else None
    if world is not None:
        # Cached snapshot only: do not introduce an RPC or tick at a boundary.
        snap = world.get_snapshot()
        record.update(world_id=world.id, python_world_handle=id(world),
                      frame=snap.frame, elapsed_seconds=snap.timestamp.elapsed_seconds)
    settings = values.get('settings')
    if settings is not None:
        record['local_settings_sync'] = settings.synchronous_mode
        # CARLA wheel's optional<double> accessor can abort when unset in async.
        if settings.synchronous_mode:
            record['local_settings_fixed_delta'] = settings.fixed_delta_seconds
    print("[BRIDGE TRACE] " + json.dumps(record, default=str), flush=True)


@contextlib.contextmanager
def span(stage, values):
    emit(stage, "BEFORE", values)
    try:
        yield
    except BaseException as exc:
        emit(stage, "EXCEPTION", values, exception_type=type(exc).__name__,
             exception_message=str(exc), traceback=traceback.format_exc())
        raise
    finally:
        emit(stage, "EXIT", values)


def first(stage, values):
    if stage not in _seen:
        _seen.add(stage)
        emit(stage, "FIRST_ENTER", values)
