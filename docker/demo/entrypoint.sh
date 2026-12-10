#!/bin/bash
source /catkin_ws/devel/setup.bash
export ROS_MASTER_PORT=${ROS_MASTER_PORT:-$((11300 + ${ROS_DOMAIN_ID:-0}))}
export ROS_MASTER_URI=http://localhost:${ROS_MASTER_PORT}
export GLOG_logtostderr=${GLOG_logtostderr:-1}   # TSDF++ logs progress with glog LOG(INFO)
mkdir -p /output
exec "$@"
