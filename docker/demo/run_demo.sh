#!/bin/bash
# Headless TSDF++ demo: synthetic scene with GT segmentation -> tsdf_plusplus_node
# -> generate_mesh / save_objects services -> evaluation against GT box pose.
set -u
FRAMES=${DEMO_FRAMES:-40}
TRACKING=${DEMO_TRACKING:-true}
OUT=/output
mkdir -p $OUT && cd $OUT && rm -rf tpp_objects tpp_map.ply gt_poses.json metrics.json
echo "[demo] ROS_MASTER_URI=$ROS_MASTER_URI frames=$FRAMES tracking=$TRACKING"

roslaunch -p ${ROS_MASTER_PORT} /demo/demo.launch frames:=$FRAMES tracking:=$TRACKING > $OUT/tsdf_plusplus_node.log 2>&1 &
LPID=$!
for i in $(seq 60); do rosservice list 2>/dev/null | grep -q save_objects && break; sleep 1; done
rosservice list 2>/dev/null | grep -q save_objects || { tail -n 20 $OUT/tsdf_plusplus_node.log; echo "[demo] RESULT: FAIL (tsdf_plusplus_node did not start)"; exit 1; }

START=$(date +%s.%N)
python3 /demo/synthetic_scene.py _frames:=$FRAMES _rate:=${DEMO_RATE:-2.0} _output_dir:=$OUT || { echo "[demo] RESULT: FAIL (scene publisher)"; kill $LPID; exit 1; }

# Wait until the node has integrated all frames.
for i in $(seq 300); do
  n=$(grep -c "Integrating frame" $OUT/tsdf_plusplus_node.log)
  [ "$n" -ge "$FRAMES" ] && grep -q "Integrated .* segments" <(tail -n 200 $OUT/tsdf_plusplus_node.log) && break
  kill -0 $LPID 2>/dev/null || { echo "[demo] tsdf_plusplus_node exited early"; break; }
  sleep 1
done
sleep 2
END=$(date +%s.%N)
echo "[demo] frames integrated: $(grep -c 'Integrating frame' $OUT/tsdf_plusplus_node.log) in $(awk "BEGIN{printf \"%.1f\", $END-$START}") s (load: $(cut -d' ' -f1-3 /proc/loadavg))"
grep -E "Skipping pose tracking|ICP has not converged" $OUT/tsdf_plusplus_node.log | sort | uniq -c | head -5

rosservice call /tsdf_plusplus_node/generate_mesh "{}" >/dev/null && echo "[demo] generate_mesh OK"
rosservice call /tsdf_plusplus_node/save_objects "{}" >/dev/null && echo "[demo] save_objects OK"
sleep 1
echo "[demo] --- TSDF++ timings (last frame) ---"
awk '/Timings:/{buf=""} {buf=buf"\n"$0} END{print buf}' $OUT/tsdf_plusplus_node.log | grep -E "all/|icp/align|preprocess" | head -8
ls -la $OUT/tpp_objects $OUT/tpp_map.ply 2>&1 | sed 's/^/[demo]   /'

kill -INT $LPID; wait $LPID 2>/dev/null
python3 /demo/evaluate.py $OUT
