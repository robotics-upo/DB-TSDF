#!/usr/bin/env python3
"""Feed scans and ground-truth poses to the DB-TSDF node, one at a time.

Publishes each scan (sensor frame) and its pose as a TransformStamped. The
next scan is sent only after the node has published /cloud for the current
one, so no scan is dropped and the map does not depend on CPU speed.
"""
import argparse
import glob
import os
import sys
import time
from pathlib import Path

import numpy as np
import open3d as o3d
import rclpy
from builtin_interfaces.msg import Time
from geometry_msgs.msg import TransformStamped
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rosbags.highlevel import AnyReader
from rosbags.typesys import Stores, get_typestore
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import PointCloud2, PointField

AHEAD = 5


def read_calib(path):
    """Return the 4x4 'Tr' matrix of a KITTI calib file (identity if absent)."""
    matrix = np.eye(4)
    if os.path.isfile(path):
        with open(path, encoding="utf-8") as handle:
            for line in handle:
                if line.startswith("Tr"):
                    values = [float(v) for v in line.split(":")[1].split()]
                    matrix[:3, :4] = np.reshape(values, (3, 4))
    return matrix


def college_scans(folder, limit):
    """SHINE-Mapping 'quad' subset: pcd/, poses.txt, calib.txt."""
    scans = sorted(glob.glob(os.path.join(folder, "pcd", "*.pcd")))
    raw = np.loadtxt(os.path.join(folder, "poses.txt")).reshape(-1, 3, 4)
    calib = read_calib(os.path.join(folder, "calib.txt"))
    if len(scans) != len(raw):
        raise ValueError(f"{len(scans)} scans but {len(raw)} poses")
    poses = []
    for row in raw:
        pose = np.eye(4)
        pose[:3, :4] = row
        poses.append(np.linalg.inv(calib) @ pose @ calib)  # as SHINE's LiDARDataset
    count = limit or len(scans)
    return poses[:count], lambda i: np.asarray(o3d.io.read_point_cloud(scans[i]).points)


def mai_scans(folder, limit):
    """MaiCity bag (rosbag2): /velodyne_points, each with its /tf pose."""
    store = get_typestore(Stores.ROS2_HUMBLE)
    clouds, poses = [], {}
    with AnyReader([Path(folder)], default_typestore=store) as reader:
        for conn, _, data in reader.messages():
            msg = reader.deserialize(data, conn.msgtype)
            if conn.topic == "/tf":
                for item in msg.transforms:
                    q, t = item.transform.rotation, item.transform.translation
                    pose = np.eye(4)
                    pose[:3, :3] = Rotation.from_quat([q.x, q.y, q.z, q.w]).as_matrix()
                    pose[:3, 3] = t.x, t.y, t.z
                    poses[item.header.stamp.sec, item.header.stamp.nanosec] = pose
            elif conn.topic == "/velodyne_points":
                raw = np.frombuffer(msg.data, dtype=np.uint8).reshape(-1, msg.point_step)
                xyz = raw[:, :12].copy().view(np.float32)
                clouds.append(((msg.header.stamp.sec, msg.header.stamp.nanosec), xyz))
    count = limit or len(clouds)
    return [poses[stamp] for stamp, _ in clouds[:count]], lambda i: clouds[i][1]


def to_msg(points, stamp):
    msg = PointCloud2()
    msg.header.stamp = stamp
    msg.header.frame_id = "lidar"
    msg.height, msg.width = 1, len(points)
    msg.fields = [PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32,
                             count=1) for i, n in enumerate("xyz")]
    msg.point_step, msg.row_step = 12, 12 * len(points)
    msg.is_dense = True
    msg.data = np.asarray(points, dtype=np.float32).tobytes()
    return msg


def pose_msg(index, pose):
    msg = TransformStamped()
    msg.header.stamp.sec = 1 + index
    msg.header.frame_id = "odom"
    msg.child_frame_id = "lidar"
    t, q = msg.transform.translation, msg.transform.rotation
    t.x, t.y, t.z = (float(v) for v in pose[:3, 3])
    q.x, q.y, q.z, q.w = (float(v) for v in Rotation.from_matrix(pose[:3, :3]).as_quat())
    return msg


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--dataset", choices=("mai", "college"), required=True)
    parser.add_argument("--data", required=True)
    parser.add_argument("--cloud-topic", required=True)
    parser.add_argument("--tf-topic", required=True)
    parser.add_argument("--frames", type=int, default=0, help="0 = all")
    parser.add_argument("--timeout", type=float, default=120.0)
    args = parser.parse_args()

    rclpy.init()
    node = rclpy.create_node("db_tsdf_player")
    qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
    pub_tf = node.create_publisher(TransformStamped, args.tf_topic, qos)
    pub_pc = node.create_publisher(PointCloud2, args.cloud_topic, qos)
    done = []
    node.create_subscription(PointCloud2, "/cloud", lambda m: done.append(m.width), qos)
    while pub_pc.get_subscription_count() == 0 or pub_tf.get_subscription_count() == 0:
        rclpy.spin_once(node, timeout_sec=0.1)
    time.sleep(1.0)

    # Poses go out AHEAD scans early: the node picks the pose with the nearest
    # stamp and drops a scan that it handles before its pose.
    source = mai_scans if args.dataset == "mai" else college_scans
    poses, load = source(args.data, args.frames)
    for index in range(min(AHEAD, len(poses))):
        pub_tf.publish(pose_msg(index, poses[index]))
    time.sleep(1.0)
    for index in range(len(poses)):
        if index + AHEAD < len(poses):
            pub_tf.publish(pose_msg(index + AHEAD, poses[index + AHEAD]))
        pts = load(index)
        pub_pc.publish(to_msg(pts, Time(sec=1 + index)))
        limit = time.monotonic() + args.timeout
        while len(done) <= index and time.monotonic() < limit:
            rclpy.spin_once(node, timeout_sec=0.1)
        if len(done) <= index:
            print(f"[player] no output for scan {index + 1}", file=sys.stderr)
            return 1
        if index % 100 == 0:
            print(f"[player] scan {index + 1}: {len(pts)} points, {done[-1]} in range", flush=True)
    print(f"[player] {len(done)} of {len(poses)} scans integrated")
    node.destroy_node()
    rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
