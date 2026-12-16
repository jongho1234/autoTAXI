"""One bridge-owned bootstrap tick for an abandoned synchronous CARLA world.

No runtime/timestamp/sensor changes. Requires exclusive CARLA tick ownership,
just as the upstream synchronous bridge does. A progressing sync world is refused.
"""
from pathlib import Path

path = Path('/opt/autoware/autoware_carla_interface/lib/python3.12/site-packages/autoware_carla_interface/carla_autoware.py')
source = path.read_text()
old = '''        client.set_timeout(self.timeout)
        client.load_world_if_different(self.carla_map)
'''
new = '''        client.set_timeout(self.timeout)
        # A previous bridge may leave sync enabled with no remaining tick owner.
        # Fresh clients then have no streamed snapshot; passive readiness cannot
        # populate their actor cache. Bootstrap BEFORE load/readiness, in this
        # same process which owns all subsequent spawn/sensor/runtime ticks.
        bootstrap_world = client.get_world()
        if bootstrap_world.get_settings().synchronous_mode:
            try:
                bootstrap_world.wait_for_tick(1.0)
            except RuntimeError:
                print(f"[BOOTSTRAP] BEFORE sole-owner tick world={bootstrap_world.id} "
                      f"frame={bootstrap_world.get_snapshot().frame}", flush=True)
                bootstrap_frame = bootstrap_world.tick(self.timeout)
                print(f"[BOOTSTRAP] AFTER sole-owner tick world={bootstrap_world.id} "
                      f"requested_frame={bootstrap_frame} "
                      f"snapshot_frame={bootstrap_world.get_snapshot().frame}", flush=True)
            else:
                raise RuntimeError("Synchronous CARLA is already advancing; another tick owner may be active")
        client.load_world_if_different(self.carla_map)
'''
assert source.count(old) == 1, 'Unexpected installed version or already patched'
path.write_text(source.replace(old, new, 1))
print('BOOTSTRAP patch applied (runtime unchanged)', flush=True)
