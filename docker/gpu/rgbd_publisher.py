#!/usr/bin/env python3
"""Publish a TUM-format RGB-D sequence (rgb.txt, depth.txt, groundtruth.txt; depth PNG scaled
by 5000) as the topics the TSDF++ pipeline expects, with the ground-truth camera pose on TF.

/camera/rgb/image_raw (rgb8), /camera/depth/image_raw (32FC1, m), /camera/rgb/camera_info,
TF world -> camera.  Frames are re-stamped with the current ROS time (all three messages and
the TF share the stamp). Writes <output_dir>/frames.json with the frame list.
"""
import bisect
import json
import os
import sys

import cv2
import numpy as np
import rospy
import tf2_ros
from geometry_msgs.msg import TransformStamped
from sensor_msgs.msg import CameraInfo, Image


def read_list(path):
    out = []
    for line in open(path):
        if line.startswith('#') or not line.strip():
            continue
        p = line.split()
        out.append((float(p[0]), p[1:]))
    return out


def main():
    rospy.init_node('rgbd_publisher')
    seq = rospy.get_param('~sequence')
    start = int(rospy.get_param('~start', 0))
    frames = int(rospy.get_param('~frames', 60))
    step = int(rospy.get_param('~step', 5))
    rate = float(rospy.get_param('~rate', 0.5))
    K = [float(v) for v in rospy.get_param('~intrinsics')]
    out_dir = rospy.get_param('~output_dir', '/output')

    rgb = read_list(os.path.join(seq, 'rgb.txt'))
    depth = read_list(os.path.join(seq, 'depth.txt'))
    gt = read_list(os.path.join(seq, 'groundtruth.txt'))
    dts = [d[0] for d in depth]
    gts = [g[0] for g in gt]

    def nearest(ts, t):
        i = bisect.bisect_left(ts, t)
        cands = [j for j in (i - 1, i) if 0 <= j < len(ts)]
        return min(cands, key=lambda j: abs(ts[j] - t))

    pub_rgb = rospy.Publisher('/camera/rgb/image_raw', Image, queue_size=2)
    pub_depth = rospy.Publisher('/camera/depth/image_raw', Image, queue_size=2)
    pub_info = rospy.Publisher('/camera/rgb/camera_info', CameraInfo, queue_size=2)
    br = tf2_ros.TransformBroadcaster()
    rospy.sleep(3.0)  # let subscribers connect

    log = []
    idx = start
    sent = 0
    r = rospy.Rate(rate)
    while sent < frames and idx < len(rgb) and not rospy.is_shutdown():
        t_rgb, rgb_file = rgb[idx][0], rgb[idx][1][0]
        jd = nearest(dts, t_rgb)
        jg = nearest(gts, t_rgb)
        idx += step
        if abs(dts[jd] - t_rgb) > 0.02 or abs(gts[jg] - t_rgb) > 0.02:
            continue
        img = cv2.imread(os.path.join(seq, rgb_file), cv2.IMREAD_COLOR)[:, :, ::-1].copy()
        dimg = cv2.imread(os.path.join(seq, depth[jd][1][0]), cv2.IMREAD_UNCHANGED)
        d = dimg.astype(np.float32) / 5000.0
        d[dimg == 0] = np.nan
        tx, ty, tz, qx, qy, qz, qw = [float(v) for v in gt[jg][1][:7]]

        stamp = rospy.Time.now()
        ts = TransformStamped()
        ts.header.stamp = stamp
        ts.header.frame_id = 'world'
        ts.child_frame_id = 'camera'
        ts.transform.translation.x, ts.transform.translation.y, ts.transform.translation.z = tx, ty, tz
        ts.transform.rotation.x, ts.transform.rotation.y = qx, qy
        ts.transform.rotation.z, ts.transform.rotation.w = qz, qw
        br.sendTransform(ts)
        rospy.sleep(0.05)

        h, w = d.shape
        im = Image(height=h, width=w, encoding='rgb8', is_bigendian=0, step=3 * w, data=img.tobytes())
        dm = Image(height=h, width=w, encoding='32FC1', is_bigendian=0, step=4 * w, data=d.tobytes())
        info = CameraInfo(height=h, width=w, distortion_model='plumb_bob', D=[0.0] * 5,
                          K=K, R=[1, 0, 0, 0, 1, 0, 0, 0, 1],
                          P=[K[0], 0, K[2], 0, 0, K[4], K[5], 0, 0, 0, 1, 0])
        for m in (im, dm, info):
            m.header.stamp = stamp
            m.header.frame_id = 'camera'
        pub_rgb.publish(im)
        pub_depth.publish(dm)
        pub_info.publish(info)
        # keep re-sending the TF so late lookups at this stamp succeed
        log.append({'n': sent, 'stamp': stamp.to_sec(), 'rgb': rgb_file, 't_rgb': t_rgb,
                    'pose': [tx, ty, tz, qx, qy, qz, qw]})
        sent += 1
        rospy.loginfo('frame %d/%d %s', sent, frames, rgb_file)
        r.sleep()
        ts.header.stamp = rospy.Time.now()
        br.sendTransform(ts)

    json.dump(log, open(os.path.join(out_dir, 'frames.json'), 'w'), indent=1)
    print('[gpu] published %d frames' % sent)


if __name__ == '__main__':
    sys.exit(main())
