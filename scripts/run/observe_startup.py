"""Read-only CARLA observer. Never tick, reload, apply settings or change actors."""
import argparse
import json
import time
import carla

p = argparse.ArgumentParser()
p.add_argument('--seconds', type=float, default=15)
a = p.parse_args()
c = carla.Client('127.0.0.1', 2000)
c.set_timeout(3)
w = c.get_world()
deadline = time.monotonic()+a.seconds
while time.monotonic()<deadline:
    # Reacquire after a possible map load: a pre-load World proxy can retain an
    # old episode id while its streamed snapshot already follows the new map.
    # Keep both ids visible; this is a read-only RPC, never a synchronization tick.
    previous_world_id = w.id
    w = c.get_world()
    s = w.get_snapshot()
    settings = w.get_settings()
    actors = w.get_actors()
    print(json.dumps(dict(observer='independent_passive', time=time.time(), world_id=w.id,
        previous_world_id=previous_world_id, python_handle=id(w), map=w.get_map().name, frame=s.frame,
        elapsed_seconds=s.timestamp.elapsed_seconds, sync=settings.synchronous_mode,
        fixed_delta_seconds=settings.fixed_delta_seconds if settings.synchronous_mode else None,
        actor_count=len(actors), status='INITIAL_SNAPSHOT_PENDING' if s.frame==0 else 'SNAPSHOT_RECEIVED',
        actors=[dict(id=x.id,type=x.type_id,alive=x.is_alive,
                     parent=x.parent.id if x.parent else None,
                     location=str(x.get_location())) for x in actors
                if x.type_id.startswith(('vehicle.','sensor.'))])), flush=True)
    try:
        w.wait_for_tick(1)
    except RuntimeError as exc:
        print(json.dumps(dict(observer='independent_passive',event='wait_timeout',error=str(exc))),flush=True)
    time.sleep(0.2)
