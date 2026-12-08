#!/usr/bin/env python3
"""Spawn N autopilot vehicles (CARLA traffic manager, async) around the ego vehicle once it exists;
destroy them on SIGTERM/SIGINT."""
import math, os, random, signal, sys, time
import carla

host = os.environ.get("CARLA_HOST", "localhost")
port = int(os.environ.get("CARLA_PORT", "2000"))
n = int(os.environ.get("NUM_VEHICLES", "25"))
seed = int(os.environ.get("SEED", "1"))
rng = random.Random(seed)

client = carla.Client(host, port)
client.set_timeout(30.0)
world = client.get_world()
ego = None
for _ in range(120):
    for a in world.get_actors().filter("vehicle.*"):
        if a.attributes.get("role_name") == "ego_vehicle":
            ego = a
    if ego:
        break
    time.sleep(1)
if ego is None:
    print("[traffic] ego vehicle not found", flush=True)
    sys.exit(1)
time.sleep(3)
eloc = ego.get_location()
cmap = world.get_map()
wps = [w for w in cmap.generate_waypoints(8.0)
       if not w.is_junction and w.lane_type == carla.LaneType.Driving
       and 15.0 < w.transform.location.distance(eloc) < 200.0]
wps.sort(key=lambda w: w.transform.location.distance(eloc))
pool = wps[:max(4 * n, n)]
rng.shuffle(pool)
bps = [b for b in world.get_blueprint_library().filter("vehicle.*")
       if b.has_attribute("number_of_wheels") and int(b.get_attribute("number_of_wheels")) == 4
       and not any(k in b.id for k in ("carlacola", "cybertruck", "t2", "ambulance", "firetruck", "european_hgv", "fusorosa"))]
bps.sort(key=lambda b: b.id)
tm = client.get_trafficmanager(8000)
tm.set_synchronous_mode(False)
tm.set_random_device_seed(seed)
tm.set_global_distance_to_leading_vehicle(2.5)
tm.global_percentage_speed_difference(20.0)
# the GPIR ego ignores traffic lights (no behaviour layer), so the traffic does too
actors = []
for w in pool:
    if len(actors) >= n:
        break
    tr = w.transform
    tr.location.z += 0.5
    v = world.try_spawn_actor(rng.choice(bps), tr)
    if v is not None:
        v.set_autopilot(True, tm.get_port())
        tm.auto_lane_change(v, False)
        tm.ignore_lights_percentage(v, 100.0)
        actors.append(v)
print("[traffic] spawned %d autopilot vehicles around ego" % len(actors), flush=True)

def stop(*_):
    client.apply_batch([carla.command.DestroyActor(a) for a in actors])
    print("[traffic] destroyed %d vehicles" % len(actors), flush=True)
    sys.exit(0)
signal.signal(signal.SIGTERM, stop)
signal.signal(signal.SIGINT, stop)
k = 0
while True:
    time.sleep(1)
    k += 1
    if k % 10 == 0:
        try:
            vs = [a.get_velocity().length() for a in actors]
            e = ego.get_location()
            near = [a for a in actors if a.get_location().distance(e) < 50.0]
            print("[traffic] t=%ds mean speed %.1f m/s, stopped %d/%d, within 50 m of ego %d, ego speed %.1f"
                  % (k, sum(vs) / max(1, len(vs)), sum(1 for v in vs if v < 0.5), len(vs), len(near),
                     ego.get_velocity().length()), flush=True)
        except RuntimeError:
            pass
