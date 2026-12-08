#!/usr/bin/env python3
"""Load the CARLA town (MAP_SOURCE=carla, default; the repo's hdmap uses the same TownXX.xodr) or generate
the world from the repository's OpenDRIVE file (MAP_SOURCE=xodr, what upstream carla_setup.launch does;
with CARLA 0.9.15 the generated mesh let the ego fall through the road in our tests), and pick a
deterministic ego spawn point on a multi-lane road segment.
Prints two lines: MAP_NAME=<carla map name>  SPAWN=<x,y,z,roll,pitch,yaw in ROS convention>."""
import os, random, sys
import carla

host = os.environ.get("CARLA_HOST", "localhost")
port = int(os.environ.get("CARLA_PORT", "2000"))
town = os.environ.get("TOWN", "Town03")
seed = int(os.environ.get("SEED", "1"))
xodr = os.path.join(sys.argv[1], "opendrive", town + ".xodr")

client = carla.Client(host, port)
client.set_timeout(60.0)
with open(xodr) as f:
    data = f.read()
if os.environ.get("MAP_SOURCE", "carla") == "xodr":
    params = carla.OpendriveGenerationParameters(
        vertex_distance=2.0, max_road_length=50.0, wall_height=0.0,
        additional_width=0.6, smooth_junctions=True, enable_mesh_visibility=True)
    world = client.generate_opendrive_world(data, params)
else:
    world = client.get_world()
    if not world.get_map().name.endswith("/" + town):
        world = client.load_world(town)
world.tick() if world.get_settings().synchronous_mode else world.wait_for_tick()
cmap = world.get_map()
# compare the simulator's road network with the repository's xodr used by the planner's hdmap
import re as _re
def _roads(x):
    return {m.group(1): round(float(m.group(2)), 2) for m in _re.finditer(r'<road[^>]*?id="(-?\d+)"[^>]*?length="([\d.eE+-]+)"', x)}
def _roads2(x):
    out = {}
    for m in _re.finditer(r'<road\s[^>]*>', x):
        t = m.group(0)
        i = _re.search(r'\bid="(-?\d+)"', t); l = _re.search(r'\blength="([\d.eE+-]+)"', t)
        if i and l:
            out[i.group(1)] = round(float(l.group(1)), 2)
    return out
ra, rb = _roads2(data), _roads2(cmap.to_opendrive())
same = sum(1 for k in ra if k in rb and abs(ra[k] - rb[k]) < 0.05)
print("XODR_MATCH=%d/%d roads (sim has %d)" % (same, len(ra), len(rb)))

def same_dir_neighbour(wp):
    for n in (wp.get_left_lane(), wp.get_right_lane()):
        if n is not None and n.lane_type == carla.LaneType.Driving and n.lane_id * wp.lane_id > 0:
            return True
    return False

cands = []
for wp in cmap.generate_waypoints(4.0):
    if wp.is_junction or wp.lane_type != carla.LaneType.Driving or not same_dir_neighbour(wp):
        continue
    # require 60 m of road ahead without junction
    ok, cur = True, wp
    for _ in range(12):
        nxt = cur.next(5.0)
        if not nxt or nxt[0].is_junction:
            ok = False
            break
        cur = nxt[0]
    if ok:
        cands.append(wp)
if not cands:
    print("ERROR no spawn candidate", file=sys.stderr)
    sys.exit(1)
cands.sort(key=lambda w: (w.road_id, w.lane_id, w.s))
wp = random.Random(seed).choice(cands)
t = wp.transform
print("MAP_NAME=%s" % cmap.name)
print("SPAWN=%.2f,%.2f,%.2f,0,0,%.2f" % (t.location.x, -t.location.y, t.location.z + 0.5, -t.rotation.yaw))
print("CANDIDATES=%d" % len(cands))
sys.stdout.flush()
