#!/usr/bin/env python3
"""Synthetic RGB-D scene with ground-truth instance segmentation for TSDF++.

A static camera looks at a "room" (floor + two walls, instance label 0 -> TSDF++
object id 1 = background) and a box (label 1 -> object id 2) that translates
and rotates over the sequence. Each frame is ray-cast analytically and every
instance is published as its own sensor_msgs/PointCloud2 (pcl::PointXYZRGBL
layout) on /camera/object_segment, all segments of a frame sharing one stamp,
exactly as TSDF++ expects in its ground-truth segmentation mode. The camera
pose is broadcast as TF world -> camera.

At the end the ground-truth box poses are written to /output/gt_poses.json.
"""
import json
import math
import os
import struct
import sys

import numpy as np
import rospy
import tf2_ros
from geometry_msgs.msg import TransformStamped
from sensor_msgs.msg import PointCloud2, PointField

W, H, F = 320, 240, 300.0
CX, CY = W / 2.0, H / 2.0
BOX_HALF = np.array([0.20, 0.125, 0.10])     # 40 x 25 x 20 cm box
BOX_START = np.array([-0.15, 0.10, 0.10])
BOX_VEL = np.array([0.008, 0.0, 0.0])        # 8 mm per frame along x
BOX_YAW_RATE = math.radians(1.0)             # 1 deg per frame


def rot_z(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])


def look_at(eye, target):
    """Rotation R_W_C for an optical camera frame (z fwd, x right, y down)."""
    z = target - eye
    z /= np.linalg.norm(z)
    x = np.cross(z, np.array([0, 0, 1.0]))
    x /= np.linalg.norm(x)
    y = np.cross(z, x)
    return np.stack([x, y, z], axis=1)


def quat_from_R(R):
    w = math.sqrt(max(0.0, 1 + R[0, 0] + R[1, 1] + R[2, 2])) / 2
    x = (R[2, 1] - R[1, 2]) / (4 * w)
    y = (R[0, 2] - R[2, 0]) / (4 * w)
    z = (R[1, 0] - R[0, 1]) / (4 * w)
    return x, y, z, w


def box_pose(k):
    return BOX_START + k * BOX_VEL, k * BOX_YAW_RATE


def raycast(cam_t, R_W_C, k):
    u, v = np.meshgrid(np.arange(W) + 0.5, np.arange(H) + 0.5)
    d_C = np.stack([(u - CX) / F, (v - CY) / F, np.ones_like(u)], -1).reshape(-1, 3)
    d_W = d_C @ R_W_C.T
    n = d_W.shape[0]
    t_best = np.full(n, np.inf)
    label = np.full(n, -1, dtype=np.int32)
    color = np.zeros((n, 3), dtype=np.uint8)

    # Background planes: floor z=0, back wall y=1.0, side wall x=-1.0.
    for normal, offset, col in (((0, 0, 1.0), 0.0, (150, 150, 150)),
                                ((0, 1.0, 0), 1.0, (200, 180, 140)),
                                ((1.0, 0, 0), -1.0, (140, 180, 200))):
        nrm = np.array(normal)
        denom = d_W @ nrm
        with np.errstate(divide="ignore", invalid="ignore"):
            t = (offset - cam_t @ nrm) / denom
        hit = (t > 0.1) & (t < t_best)
        p = cam_t + t[:, None] * d_W
        hit &= (p[:, 0] >= -1.0 - 1e-6) & (p[:, 1] <= 1.0 + 1e-6) & (p[:, 2] >= -1e-6) & (p[:, 2] <= 1.5)
        t_best[hit] = t[hit]
        label[hit] = 0
        color[hit] = col

    # Oriented box (slab test in box frame).
    c, yaw = box_pose(k)
    R_W_B = rot_z(yaw)
    o_B = (cam_t - c) @ R_W_B
    d_B = d_W @ R_W_B
    with np.errstate(divide="ignore", invalid="ignore"):
        t1 = (-BOX_HALF - o_B) / d_B
        t2 = (BOX_HALF - o_B) / d_B
    tmin = np.nanmax(np.minimum(t1, t2), axis=1)
    tmax = np.nanmin(np.maximum(t1, t2), axis=1)
    hit = (tmax >= tmin) & (tmin > 0.1) & (tmin < t_best)
    t_best[hit] = tmin[hit]
    label[hit] = 1
    # Colour each face differently so the box is visually distinguishable.
    p_B = o_B + tmin[:, None] * d_B
    face = np.argmax(np.abs(p_B) / BOX_HALF, axis=1)
    palette = np.array([[220, 40, 40], [40, 200, 40], [40, 40, 220]], dtype=np.uint8)
    color[hit] = palette[face[hit]]

    valid = label >= 0
    pts_C = (t_best[:, None] * d_C)  # depth along z (d_C has z=1)
    return pts_C[valid], color[valid], label[valid]


def make_cloud(pts, cols, lab, stamp, frame_id):
    fields = [PointField("x", 0, PointField.FLOAT32, 1),
              PointField("y", 4, PointField.FLOAT32, 1),
              PointField("z", 8, PointField.FLOAT32, 1),
              PointField("rgb", 16, PointField.FLOAT32, 1),
              PointField("label", 20, PointField.UINT32, 1)]
    n = pts.shape[0]
    buf = np.zeros(n, dtype=[("x", "<f4"), ("y", "<f4"), ("z", "<f4"), ("pad", "<f4"),
                             ("b", "u1"), ("g", "u1"), ("r", "u1"), ("a", "u1"),
                             ("label", "<u4"), ("pad2", "<f4"), ("pad3", "<f4")])
    buf["x"], buf["y"], buf["z"] = pts[:, 0], pts[:, 1], pts[:, 2]
    buf["r"], buf["g"], buf["b"], buf["a"] = cols[:, 0], cols[:, 1], cols[:, 2], 255
    buf["label"] = lab
    msg = PointCloud2()
    msg.header.stamp = stamp
    msg.header.frame_id = frame_id
    msg.height, msg.width = 1, n
    msg.fields = fields
    msg.is_bigendian = False
    msg.point_step = buf.dtype.itemsize  # 32 bytes, as pcl::PointXYZRGBL
    msg.row_step = msg.point_step * n
    msg.is_dense = True
    msg.data = buf.tobytes()
    return msg


def main():
    rospy.init_node("synthetic_scene")
    n_frames = int(rospy.get_param("~frames", 40))
    rate_hz = float(rospy.get_param("~rate", 2.0))
    out_dir = rospy.get_param("~output_dir", "/output")
    pub = rospy.Publisher("/camera/object_segment", PointCloud2, queue_size=100)
    br = tf2_ros.StaticTransformBroadcaster()

    cam_t = np.array([0.9, -1.4, 1.1])
    R_W_C = look_at(cam_t.copy(), np.array([0.0, 0.1, 0.1]))
    ts = TransformStamped()
    ts.header.stamp = rospy.Time(0)
    ts.header.frame_id = "world"
    ts.child_frame_id = "camera"
    ts.transform.translation.x, ts.transform.translation.y, ts.transform.translation.z = cam_t
    q = quat_from_R(R_W_C)
    (ts.transform.rotation.x, ts.transform.rotation.y,
     ts.transform.rotation.z, ts.transform.rotation.w) = q
    br.sendTransform(ts)

    # Wait for the TSDF++ node to subscribe.
    t0 = rospy.Time.now()
    while pub.get_num_connections() == 0 and not rospy.is_shutdown():
        if (rospy.Time.now() - t0).to_sec() > 60:
            rospy.logerr("No subscriber on /camera/object_segment")
            sys.exit(1)
        rospy.sleep(0.2)
    rospy.sleep(1.0)

    rate = rospy.Rate(rate_hz)
    gt = []
    # One extra frame at the end: TSDF++ integrates a frame only when the
    # next frame's first segment arrives.
    for k in range(n_frames + 1):
        if rospy.is_shutdown():
            break
        pts, cols, lab = raycast(cam_t, R_W_C, k)
        stamp = rospy.Time.now()
        counts = {}
        for l in (0, 1):
            m = lab == l
            counts[l] = int(m.sum())
            if m.any():
                pub.publish(make_cloud(pts[m], cols[m], lab[m], stamp, "camera"))
        c, yaw = box_pose(k)
        if k < n_frames:
            gt.append({"frame": k + 1, "center": c.tolist(), "yaw": yaw})
        rospy.loginfo("[scene] frame %d/%d published: background %d pts, box %d pts, box at (%.3f, %.3f, %.3f) yaw %.1f deg",
                      k + 1, n_frames, counts[0], counts[1], c[0], c[1], c[2], math.degrees(yaw))
        rate.sleep()

    os.makedirs(out_dir, exist_ok=True)
    with open(os.path.join(out_dir, "gt_poses.json"), "w") as f:
        json.dump({"box_half_extents": BOX_HALF.tolist(), "poses": gt,
                   "camera_t": cam_t.tolist(), "R_W_C": R_W_C.tolist()}, f, indent=1)
    rospy.loginfo("[scene] done, %d frames", n_frames)


if __name__ == "__main__":
    main()
