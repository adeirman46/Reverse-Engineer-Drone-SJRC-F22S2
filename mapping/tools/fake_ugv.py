#!/usr/bin/env python3
"""A pretend UGV for the 3D view (./map.sh --view): drives a map's route and publishes what the real one does, under
the same names: GPS (/ugv/gnss/fix, NavSatFix), FAST-LIO2 odometry (/Odometry, camera_init -> body) and its
registered LiDAR scan (/cloud_registered, in camera_init). Run it with a rosbridge of its own, in the UGV's image, on
a ROS domain of its own: on domain 0 the real UGV stack (its navsat_transform, the mission's home) would take these
made-up fixes as its own, and the UGV's rosbridge already has port 9090.

    docker run --rm --network host -e ROS_DOMAIN_ID=77 -e ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST \\
      -v "MAP:/map:ro" -v "$PWD/tools:/tools:ro" ugv:dgx bash -c 'source /opt/ros/*/setup.bash; \\
      (ros2 launch rosbridge_server rosbridge_websocket_launch.xml port:=9191 &); python3 /tools/fake_ugv.py /map'

then in the 3D view: rosbridge ws://localhost:9191, Connect. The odometry frame is turned YAW degrees and starts where
the UGV starts, like FAST-LIO2's: the view's "auto from GPS" must find that turn by itself. The scan is the drone map's
own ground (3d/scene.json heights), so with the right offset its points lie on the splat.
"""
import argparse
import base64
import csv
import json
import math
import os
import time

import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import NavSatFix, PointCloud2, PointField

R_EARTH = 6371008.8


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("map", help="the map's folder (with route.csv and 3d/scene.json)")
    ap.add_argument("--speed", type=float, default=2.0, help="m/s")
    ap.add_argument("--yaw", type=float, default=37.0, help="degrees between the odometry frame and east")
    ap.add_argument("--lidar-h", type=float, default=1.0)
    ap.add_argument("--radius", type=float, default=25.0, help="the scan's reach, m")
    a = ap.parse_args()
    if os.environ.get("ROS_DOMAIN_ID", "0") in ("", "0"):
        raise SystemExit("Refusing to run on ROS domain 0, the UGV's: set ROS_DOMAIN_ID (e.g. 77) so that no real "
                         "UGV node takes these made-up fixes and odometry as its own.")
    scene = json.load(open(os.path.join(a.map, "3d", "scene.json")))
    lat0, lon0 = scene["datum"]["lat"], scene["datum"]["lon"]
    k = R_EARTH * math.cos(math.radians(lat0))
    rows = list(csv.DictReader(open(os.path.join(a.map, "route.csv"))))
    route = np.array([[float(r["east_m"]), float(r["north_m"])] for r in rows])
    g = scene["ground"]
    zg = np.frombuffer(base64.b64decode(g["z_dm_int16_b64"]), "<i2").reshape(g["h"], g["w"]).astype(float) / 10
    zg[zg == -3276.8] = np.nan
    fill = np.nanmedian(zg)

    def ground(x, y):
        c = np.clip(((np.asarray(x) - g["x_min"]) / g["res"]).astype(int), 0, g["w"] - 1)
        r = np.clip(((g["y_max"] - np.asarray(y)) / g["res"]).astype(int), 0, g["h"] - 1)
        v = zg[r, c]
        return np.where(np.isfinite(v), v, fill)

    seg = np.linalg.norm(np.diff(route, axis=0), axis=1)
    dist = np.concatenate([[0], np.cumsum(seg)])
    th = math.radians(a.yaw)
    Rz = np.array([[math.cos(th), -math.sin(th)], [math.sin(th), math.cos(th)]])  # odometry -> map
    start = route[0]
    t0z = float(ground(*start)) + a.lidar_h                                       # where the LiDAR started

    rclpy.init()
    node = Node("fake_ugv")
    pub_fix = node.create_publisher(NavSatFix, "/ugv/gnss/fix", 10)
    pub_odom = node.create_publisher(Odometry, "/Odometry", 10)
    pub_cloud = node.create_publisher(PointCloud2, "/cloud_registered", 2)
    rng = np.random.default_rng(0)
    t_start, n = time.monotonic(), 0
    print(f"driving {dist[-1]:.0f} m of route at {a.speed} m/s; odometry turned {a.yaw} degrees", flush=True)
    while rclpy.ok():
        s = ((time.monotonic() - t_start) * a.speed) % dist[-1]
        i = min(int(np.searchsorted(dist, s, side="right")) - 1, len(seg) - 1)
        f = (s - dist[i]) / max(seg[i], 1e-6)
        xy = route[i] + f * (route[i + 1] - route[i])
        heading = math.atan2(*(route[i + 1] - route[i])[::-1])                    # map frame, from east
        z = float(ground(*xy)) + a.lidar_h
        o = Rz.T @ (xy - start)                                                   # in the odometry frame
        yaw_o = heading - th
        stamp = node.get_clock().now().to_msg()
        od = Odometry()
        od.header.stamp, od.header.frame_id, od.child_frame_id = stamp, "camera_init", "body"
        od.pose.pose.position.x, od.pose.pose.position.y, od.pose.pose.position.z = float(o[0]), float(o[1]), z - t0z
        od.pose.pose.orientation.z, od.pose.pose.orientation.w = math.sin(yaw_o / 2), math.cos(yaw_o / 2)
        pub_odom.publish(od)
        if n % 2 == 0:  # GPS at 5 Hz, a few decimetres of noise
            e, nn = xy + rng.normal(0, 0.3, 2)
            fx = NavSatFix()
            fx.header.stamp, fx.header.frame_id = stamp, "gnss"
            fx.status.status = 0
            fx.latitude, fx.longitude = lat0 + math.degrees(nn / R_EARTH), lon0 + math.degrees(e / k)
            fx.altitude = z
            pub_fix.publish(fx)
        if n % 5 == 0:  # a scan at 2 Hz: the ground around the UGV, with the map's trees and roofs
            ang = rng.uniform(0, 2 * math.pi, 6000)
            rad = a.radius * np.sqrt(rng.uniform(0.02, 1, 6000))
            px, py = xy[0] + rad * np.cos(ang), xy[1] + rad * np.sin(ang)
            pz = ground(px, py) + rng.normal(0, 0.05, 6000)
            q = Rz.T @ np.vstack([px - start[0], py - start[1]])
            pts = np.column_stack([q[0], q[1], pz - t0z]).astype("<f4")
            pc = PointCloud2()
            pc.header.stamp, pc.header.frame_id = stamp, "camera_init"
            pc.height, pc.width = 1, len(pts)
            pc.fields = [PointField(name=c, offset=4 * j, datatype=PointField.FLOAT32, count=1) for j, c in enumerate("xyz")]
            pc.is_bigendian, pc.point_step, pc.row_step, pc.is_dense = False, 12, 12 * len(pts), True
            pc.data = pts.tobytes()
            pub_cloud.publish(pc)
        n += 1
        time.sleep(0.1)


if __name__ == "__main__":
    main()
