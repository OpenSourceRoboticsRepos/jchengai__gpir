#!/usr/bin/env python3
"""Scenario driver for the headless GPIR demo (replaces the upstream pygame keyboard console):
starts random driving (one /move_base_simple/goal), adds a static virtual obstacle to the ego lane
every OBSTACLE_PERIOD s of simulated time (Joy button 5, as keyboard.py does), and records ego
odometry and collision events for DEMO_SECONDS of simulated time. Writes a JSON summary."""
import json, math, os, sys, time
import rospy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Joy
from carla_msgs.msg import CarlaCollisionEvent

duration = float(os.environ.get("DEMO_SECONDS", "240"))
period = float(os.environ.get("OBSTACLE_PERIOD", "10"))
out = sys.argv[1] if len(sys.argv) > 1 else "/tmp/driver.json"

st = {"dist": 0.0, "last": None, "speeds": [], "collisions": [], "obstacles": 0}

def odom_cb(m):
    p = m.pose.pose.position
    if st["last"] is not None:
        st["dist"] += math.hypot(p.x - st["last"][0], p.y - st["last"][1])
    st["last"] = (p.x, p.y)
    v = m.twist.twist.linear
    st["speeds"].append(math.hypot(v.x, v.y))

def coll_cb(m):
    t = rospy.get_time()
    if not st["collisions"] or t - st["collisions"][-1][0] > 1.0 or st["collisions"][-1][1] != m.other_actor_id:
        st["collisions"].append((t, m.other_actor_id))
        print("[driver] collision with actor %d at sim t=%.1f" % (m.other_actor_id, t), flush=True)

rospy.init_node("osrr_demo_driver")
rospy.Subscriber("/carla/ego_vehicle/odometry", Odometry, odom_cb)
rospy.Subscriber("/carla/ego_vehicle/collision", CarlaCollisionEvent, coll_cb)
goal_pub = rospy.Publisher("/move_base_simple/goal", PoseStamped, queue_size=1, latch=True)
joy_pub = rospy.Publisher("/joy", Joy, queue_size=1)

rospy.wait_for_message("/carla/ego_vehicle/odometry", Odometry, timeout=180)
time.sleep(3.0)
g = PoseStamped(); g.header.frame_id = "map"; g.pose.orientation.w = 1.0
goal_pub.publish(g)
print("[driver] random-drive mode started", flush=True)
t0 = rospy.get_time(); w0 = time.time()
next_obs = t0 + period
while not rospy.is_shutdown():
    now = rospy.get_time()
    if now - t0 >= duration:
        break
    if now >= next_obs:
        j = Joy(); j.header.stamp = rospy.Time.now(); j.axes = [0.0] * 8; j.buttons = [0] * 8; j.buttons[5] = 1
        joy_pub.publish(j)
        st["obstacles"] += 1
        next_obs += period
    time.sleep(0.02)
    if time.time() - w0 > 4 * duration + 120:
        print("[driver] wall-clock guard hit", flush=True)
        break
sim, wall = rospy.get_time() - t0, time.time() - w0
sp = st["speeds"]
res = {"sim_seconds": sim, "wall_seconds": wall, "distance_m": st["dist"],
       "mean_speed_mps": (sum(sp) / len(sp)) if sp else 0.0, "max_speed_mps": max(sp) if sp else 0.0,
       "collisions": len(st["collisions"]), "obstacles_added": st["obstacles"]}
json.dump(res, open(out, "w"))
print("[driver] " + json.dumps(res), flush=True)
