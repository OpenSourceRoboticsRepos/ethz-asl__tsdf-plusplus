#!/usr/bin/env python3
"""Record Mask R-CNN detections (class, score, mask area) and latency per frame, and count the
segments that rgbd_segmentation sends to TSDF++. Writes <out>/detections.json on shutdown."""
import json
import os
import rospy
from mask_rcnn_ros.msg import Result
from sensor_msgs.msg import PointCloud2

out = rospy.get_param('/monitor/output_dir', '/output')
dets, segs = [], {}


def on_result(m):
    now = rospy.Time.now()
    dets.append({'stamp': m.header.stamp.to_sec(), 'latency_s': (now - m.header.stamp).to_sec(),
                 'classes': list(m.class_names), 'scores': [round(float(s), 3) for s in m.scores]})


def on_seg(m):
    k = round(m.header.stamp.to_sec(), 3)
    segs[k] = segs.get(k, 0) + 1


rospy.init_node('monitor')
rospy.Subscriber('/mask_rcnn/result', Result, on_result, queue_size=50)
rospy.Subscriber('/rgbd_segmentation_node/segment_pointcloud', PointCloud2, on_seg, queue_size=500)


def dump():
    json.dump({'detections': dets, 'segments_per_frame': segs},
              open(os.path.join(out, 'detections.json'), 'w'), indent=1)


rospy.on_shutdown(dump)
rospy.spin()
