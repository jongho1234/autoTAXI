"""Read-only CARLA observation: no ticks, reloads, spawns or setting changes."""
import json
import time
import traceback
import carla

client = carla.Client('127.0.0.1', 2000)
client.set_timeout(5.0)
for sample in range(36):
    print(json.dumps(dict(event='query_begin', sample=sample, time=time.time())), flush=True)
    try:
        world = client.get_world()
        snapshot = world.get_snapshot()
        actors = world.get_actors()
        settings = world.get_settings()
        relevant = []
        for actor in actors:
            if actor.type_id.startswith(('vehicle.', 'sensor.')):
                parent = actor.parent
                relevant.append(dict(id=actor.id, type=actor.type_id, alive=actor.is_alive,
                                     role=actor.attributes.get('role_name'), parent_id=parent.id if parent else None))
        print(json.dumps(dict(event='query_result', sample=sample, time=time.time(),
                              world_id=world.id, map=world.get_map().name, frame=snapshot.frame,
                              observation_status='INITIAL_SNAPSHOT_PENDING' if snapshot.frame == 0 else 'SNAPSHOT_RECEIVED',
                              actor_count=len(actors), synchronous_mode=settings.synchronous_mode,
                              fixed_delta_seconds=settings.fixed_delta_seconds, actors=relevant)), flush=True)
    except Exception as exc:
        print(json.dumps(dict(event='query_exception', time=time.time(),
                              exception_type=type(exc).__name__, message=str(exc),
                              traceback=traceback.format_exc())), flush=True)
    time.sleep(5)
