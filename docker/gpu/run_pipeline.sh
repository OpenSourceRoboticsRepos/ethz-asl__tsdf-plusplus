#!/bin/bash
# TSDF++ full pipeline (Mask R-CNN on GPU) on a TUM-format RGB-D sequence.
# usage: run_pipeline.sh <sequence_dir>   env: SEQ_START SEQ_FRAMES SEQ_STEP SEQ_RATE SENSOR
set -u
SEQ=${1:-/data/rgbd_dataset_freiburg3_long_office_household}
START=${SEQ_START:-0}; FRAMES=${SEQ_FRAMES:-60}; STEP=${SEQ_STEP:-5}; RATE=${SEQ_RATE:-0.5}
SENSOR=${SENSOR:-tum_fr3}
OUT=/output
mkdir -p $OUT && cd $OUT && rm -rf tpp_objects tpp_map.ply detections.json frames.json metrics_gpu.json
[ -f /weights/mask_rcnn_coco.h5 ] || { echo "[gpu] RESULT: FAIL (mount the COCO weights at /weights/mask_rcnn_coco.h5)"; exit 1; }
[ -f $SEQ/rgb.txt ] || { echo "[gpu] RESULT: FAIL (no rgb.txt in $SEQ)"; exit 1; }
python3 -c "import tensorflow as tf; print('[gpu] TF', tf.__version__, 'GPU available:', tf.test.is_gpu_available())" 2>/dev/null
INTR=$(python3 -c "import yaml;print(yaml.safe_load(open('/demo_gpu/config/$SENSOR.yaml'))['camera_intrinsics'])")
echo "[gpu] sequence=$SEQ start=$START frames=$FRAMES step=$STEP rate=$RATE Hz sensor=$SENSOR"

roslaunch -p ${ROS_MASTER_PORT} /demo_gpu/pipeline.launch sensor:=$SENSOR > $OUT/pipeline.log 2>&1 &
LPID=$!
for i in $(seq 120); do rosservice list 2>/dev/null | grep -q save_objects && break; sleep 1; done
# wait until Mask R-CNN has loaded the weights (node subscribes to its input once ready)
for i in $(seq 180); do rostopic info /rgbd_segmentation_node/rgb/image_raw 2>/dev/null | grep -q "/mask_rcnn" && break; sleep 1; done
rostopic info /rgbd_segmentation_node/rgb/image_raw 2>/dev/null | grep -q "/mask_rcnn" || { tail -n 30 ~/.ros/log/latest/mask_rcnn*.log $ROS_HOME/log/latest/mask_rcnn*.log 2>/dev/null; echo "[gpu] RESULT: FAIL (mask_rcnn node not up)"; kill -INT $LPID; exit 1; }
echo "[gpu] pipeline up"
python3 /demo_gpu/monitor.py _output_dir:=$OUT __name:=monitor &
MPID=$!
T0=$(date +%s)
python3 /demo_gpu/rgbd_publisher.py _sequence:=$SEQ _start:=$START _frames:=$FRAMES _step:=$STEP \
    _rate:=$RATE "_intrinsics:=$INTR" _output_dir:=$OUT
sleep 15   # drain the pipeline
# one extra frame closes the last TSDF++ frame: nothing to send; integration of the last one is skipped
echo "[gpu] frames integrated by TSDF++: $(grep -c 'Integrating frame' $OUT/pipeline.log) in $(( $(date +%s) - T0 )) s"
# save the per-object meshes first: generate_mesh of the full multi-object map can segfault
rosservice call /tsdf_plusplus_node/save_objects "{}" >/dev/null && echo "[gpu] save_objects OK"
rosservice call /tsdf_plusplus_node/generate_mesh "{}" >/dev/null && echo "[gpu] generate_mesh OK" || echo "[gpu] generate_mesh FAILED (node crashed)"
awk '/Timings:/{buf=""} {buf=buf"\n"$0} END{print buf}' $OUT/pipeline.log | grep -E "all/|icp/align|preprocess" | head -10
kill -INT $MPID; wait $MPID 2>/dev/null
cp $ROS_HOME/log/latest/mask_rcnn*.log $ROS_HOME/log/latest/cloud_segmentation*.log $ROS_HOME/log/latest/rgbd_segmentation*.log $OUT/ 2>/dev/null
kill -INT $LPID; wait $LPID 2>/dev/null
python3 /demo_gpu/evaluate_pipeline.py $OUT
