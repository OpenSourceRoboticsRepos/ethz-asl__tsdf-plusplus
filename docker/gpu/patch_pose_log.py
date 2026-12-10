#!/usr/bin/env python3
"""Add one glog line per ICP-tracked object (incremental + accumulated pose) to the TSDF++
controller, so the demo can report object motion without the PCL visualizer. Image only."""
import sys
from pathlib import Path
f = Path(sys.argv[1]) / "tsdf_plusplus_ros/src/controller.cc"
s = f.read_text()
anchor = "      object_volume->accumulateTransform(T_O_S);\n"
assert anchor in s
s = s.replace(anchor, anchor + r'''      {
        const Transformation T_acc = object_volume->getPose();
        Eigen::Vector3f c_G = Eigen::Vector3f::Zero();
        for (const auto& p : G_segment_pcl_cloud->points) c_G += p.getVector3fMap();
        if (!G_segment_pcl_cloud->points.empty()) c_G /= G_segment_pcl_cloud->points.size();
        LOG(INFO) << "[osrr-pose] object " << segment->object_id_ << " class "
                  << static_cast<int>(object_volume->getSemanticClass())
                  << " points " << segment->points_C_.size()
                  << " step_t " << T_O_S.getPosition().norm()
                  << " step_r_deg " << T_O_S.getRotation().log().norm() * 57.29578
                  << " acc_t " << T_acc.getPosition().norm()
                  << " acc_r_deg " << T_acc.getRotation().log().norm() * 57.29578
                  << " T_acc " << T_acc.getPosition().transpose() << " "
                  << T_acc.getRotation().w() << " " << T_acc.getRotation().x() << " "
                  << T_acc.getRotation().y() << " " << T_acc.getRotation().z()
                  << " seg_centroid_G " << c_G.transpose();
      }
''', 1)
f.write_text(s)
print("patched", f)
