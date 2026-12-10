# TSDF++ (ICRA 2021) — multi-object TSDF for dynamic object tracking & reconstruction.
# ROS 1 Noetic / Ubuntu 20.04, CPU only.
#
# Build:   docker build --progress=plain -t osrr/ethz-asl__tsdf-plusplus:demo .
#
# Run the headless demo (synthetic RGB-D scene with ground-truth instance
# segmentation: static room + one box that translates and rotates; TSDF++ node
# tracks the box with ICP and reconstructs both objects; the final object mesh is
# compared with the ground-truth box pose; prints "[demo] RESULT: PASS|FAIL"):
#          docker run --rm --name osrr_tsdfpp -e ROS_DOMAIN_ID=193 osrr/ethz-asl__tsdf-plusplus:demo
#   options (env): DEMO_FRAMES=40  DEMO_TRACKING=true|false  ROS_MASTER_PORT=11493
#   outputs (meshes, per-object PLYs, metrics) in /output -> add -v $PWD/out:/output
#
# Notes:
#  * Builds against system PCL 1.10 / gflags via tiny shim packages
#    (docker/shims/{pcl_catkin,gflags_catkin}) instead of compiling PCL from source.
#  * The Mask R-CNN front-end (mask_rcnn_ros, rgbd_segmentation, cloud_segmentation)
#    is NOT built: the demo uses ground-truth segmentation (gt_segmentation mode).
FROM osrf/ros:noetic-desktop-full

ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
        python3-catkin-tools python3-numpy git build-essential autoconf libtool \
        libgoogle-glog-dev libgflags-dev libprotobuf-dev protobuf-compiler \
    && rm -rf /var/lib/apt/lists/*

# Dependencies from tsdf_plusplus_https.rosinstall, pinned to the commits current at replication time.
WORKDIR /catkin_ws/src
RUN set -e; clone() { git clone -q "$1" "$2" && git -C "$2" checkout -q "$3"; }; \
    clone https://github.com/catkin/catkin_simple.git      catkin_simple  0e62848b12da76c8cc58a1add42b4f894d1ac21e; \
    clone https://github.com/ethz-asl/eigen_catkin.git     eigen_catkin   3323b388540fa95ec9da6f9cd887f70ead055edb; \
    clone https://github.com/ethz-asl/eigen_checks.git     eigen_checks   22a6247a3df11bc285d43d1a030f4e874a413997; \
    clone https://github.com/ethz-asl/glog_catkin.git      glog_catkin    40a9edadd15c59f8b57dc947d0135b0a007ea10b; \
    clone https://github.com/ethz-asl/protobuf_catkin.git  protobuf_catkin 721a6cc17e7e937e7accfb88a9967b26134db6f9; \
    clone https://github.com/ethz-asl/minkindr.git         minkindr       564f12639a8447d4d3e5e7707851424302941056; \
    clone https://github.com/ethz-asl/minkindr_ros.git     minkindr_ros   5528b042124fe056a7cf53f96c8b39e1e32ec2b9; \
    clone https://github.com/ethz-asl/voxblox.git          voxblox        c8066b04075d2fee509de295346b1c0b788c4f38

COPY docker/shims /catkin_ws/src/shims
COPY tsdf_plusplus /catkin_ws/src/tsdf-plusplus/tsdf_plusplus
COPY tsdf_plusplus_ros /catkin_ws/src/tsdf-plusplus/tsdf_plusplus_ros
# Fix UB that crashes the service calls with GCC 9 -O2 (bool callbacks without
# return) and the destructor joining a never-started visualizer thread.
COPY docker/patches.diff /tmp/patches.diff
RUN cd /catkin_ws/src/tsdf-plusplus && patch -p1 < /tmp/patches.diff

ARG JOBS=3
WORKDIR /catkin_ws
RUN . /opt/ros/noetic/setup.sh \
 && catkin init \
 && catkin config --extend /opt/ros/noetic --merge-devel \
      --cmake-args -DCMAKE_CXX_STANDARD=14 -DCMAKE_BUILD_TYPE=Release \
 && catkin build -j${JOBS} --no-status --summarize tsdf_plusplus_ros

COPY docker/demo /demo
RUN chmod +x /demo/*.sh /demo/*.py
ENV ROS_HOME=/output
ENTRYPOINT ["/demo/entrypoint.sh"]
CMD ["/demo/run_demo.sh"]
