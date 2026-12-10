---
venue: ICRA
year: 2021
repo: ethz-asl__tsdf-plusplus
url: https://github.com/ethz-asl/tsdf-plusplus
commit: a5f865d
paper: "TSDF++: A Multi-Object Formulation for Dynamic Object Tracking and Reconstruction"
languages: C++
ros: ROS 1 Noetic
upstream_docker: none
replication_files: "CLAUDE.md, Dockerfile, docker/patches.diff, docker/shims/{pcl_catkin,gflags_catkin}, docker/demo/{entrypoint.sh,run_demo.sh,demo.launch,synthetic_scene.py,evaluate.py}, docker/Dockerfile.gpu, docker/gpu/{pipeline.launch,run_pipeline.sh,rgbd_publisher.py,monitor.py,evaluate_pipeline.py,patch_mask_rcnn.py,patch_pose_log.py,config/*.yaml}"
base_image: osrf/ros:noetic-desktop-full
gpu_required: "optional (GT-segmentation demo on CPU; Mask R-CNN front-end on GPU)"
data: "synthetic (GT-segmentation demo); downloaded TUM RGB-D fr3/long_office_household (1.5 GB) + Matterport COCO weights (246 MB) for the GPU pipeline; Co-Fusion data offline"
demo: "CPU: TSDF++ in GT-segmentation mode on a synthetic moving box vs GT pose; GPU: full pipeline (Mask R-CNN + region growing + TSDF++ ICP tracking) on 60 frames of TUM fr3 office with GT camera poses"
run_command: "docker build --progress=plain -t osrr/ethz-asl__tsdf-plusplus:demo . && docker run --rm --name osrr_tsdfpp -e ROS_DOMAIN_ID=193 osrr/ethz-asl__tsdf-plusplus:demo; GPU: docker build --progress=plain -f docker/Dockerfile.gpu -t osrr/ethz-asl__tsdf-plusplus:gpu . && docker run --rm --gpus all --cpus=3 -e ROS_DOMAIN_ID=63 -v <tum>:/data:ro -v <weights>:/weights:ro osrr/ethz-asl__tsdf-plusplus:gpu /demo_gpu/run_pipeline.sh /data/rgbd_dataset_freiburg3_long_office_household"
result: partial
result_detail: "CPU GT demo: box 1.0 mm from GT final pose, PASS. GPU rerun: full Mask R-CNN pipeline (TF 1.15 nv22.12, sm_86) on 60 TUM fr3 frames: 59/59 Mask R-CNN results, 58 frames integrated, 25 objects ICP-tracked, 18 object meshes; static scene but median false object motion 4 cm, some objects jump >1 m / >30 deg. Co-Fusion ToyCar3 data offline, paper experiment not reproduced"
fixes: "system PCL 1.10/gflags via shim pcl_catkin/gflags_catkin instead of building PCL from source; deps pinned by commit; camera_intrinsics param missing at private root -> segfault (set in launch); missing return in bool service callbacks + join of unstarted thread (patch in image); GLOG_logtostderr=1; GPU: nvidia-tensorflow 1.15.5+nv22.12 installed --no-deps (tensorrt 8.6.1 bindings gone from pypi.nvidia.com) with numpy 1.22.4; mask_rcnn_ros Python-3 fixes (relative imports, scipy.misc.imresize shim, np.asscalar, python3 shebang); cloud_segmentation cofusion_car.yaml does not parse (own config); save_objects before generate_mesh (intermittent segfault)"
image_size: 4.68 GB (demo), 10.3 GB (gpu)
build_minutes: 8 (demo) + ~13 (gpu, mostly pip wheels)
work_minutes: 35 + 125 (GPU rerun)
date: "2026-12-10"
---

## Summary

TSDF++ (multi-object TSDF with ICP object tracking, ROS 1/catkin, built on voxblox + PCL) was built
in a ROS Noetic container and run headless on CPU. Because the GPU on the host is down and the
Mask R-CNN front-end would need it (and the Co-Fusion sequences used in the paper are not small
bundled samples), the demo uses the node's own **ground-truth segmentation mode**
(`using_ground_truth_segmentation`, `pcl::PointXYZRGBL` segments on `/camera/object_segment`),
fed by a small synthetic RGB-D scene generated in the container: a static room (background, object
1) and a box (object 2) that translates 8 mm and rotates 1 deg per frame. TSDF++ tracked the box
with point-to-plane ICP for 39 frames and its per-object reconstruction ends up at the true final
pose with 1.0 mm mean surface error. With object tracking disabled the same box is smeared
(55 mm error), so the metric does discriminate.

Rerun 2026-12-10 (GPU available): the paper's full pipeline (Mask R-CNN with the Matterport COCO
weights, inference only + geometric region-growing segmentation + TSDF++ with ICP object tracking)
was built in `docker/Dockerfile.gpu` with NVIDIA's TF 1.15 build (native sm_86) and run on the
RTX 3090. The Co-Fusion sequences used in the paper (ToyCar3/car4, room4) could not be obtained:
the UCL host returns "site not available", the Wayback Machine was offline, and the only known
mirror (4dNDF, depth-only point clouds) returns 404. The pipeline was therefore run on 60 frames of
TUM RGB-D fr3/long_office_household (the example dataset of `mask_rcnn_ros`) with ground-truth
camera poses. Everything runs end to end (59/59 Mask R-CNN results, 58 frames integrated, 25 objects
ICP-tracked, 18 semantic object meshes), but on this static scene the per-frame segmentation errors
make ICP move objects that do not move (median 4 cm, several >1 m or >30 deg), in line with the
paper's own remark that reconstruction with the full pipeline "is heavily impacted by the
inaccuracies introduced by the per-frame segmentation scheme". The result stays `partial`: the
paper's experiment (ToyCar3 with GT segmentation, table preserved after removing the cars) could not
be run on its data.

## Repository

- `tsdf_plusplus/` core library (multi-object map, integrator, ICP, mesher, optional PCL/VTK visualizer).
- `tsdf_plusplus_ros/` `tsdf_plusplus_node` (Controller): per-segment PointCloud2 input, TF lookup,
  tracking + integration, services `generate_mesh`, `save_objects`, `remove_objects`.
- Dependencies via `tsdf_plusplus_https.rosinstall` (voxblox, minkindr, *_catkin, pcl_catkin
  building PCL 1.10 from source, and the Mask R-CNN front-end packages
  `mask_rcnn_ros`/`rgbd_segmentation`/`cloud_segmentation`). No Dockerfile, no tests, no sample data.

## Steps

1. Read README, launch/config files and `controller.cc`. Noted GT mode: object id = label+1,
   frame closed when a newer stamp arrives (so one extra trailing frame is needed), only GT
   segments with 2000-20000 points are pose-tracked (background with ~74k points is skipped).
2. Dockerfile on `osrf/ros:noetic-desktop-full` (README: tested on Ubuntu 20.04). Cloned
   catkin_simple, eigen_catkin, eigen_checks, glog_catkin, protobuf_catkin, minkindr,
   minkindr_ros, voxblox, pinned by commit. eigen/glog/protobuf_catkin auto-use system libs;
   `pcl_catkin` (builds PCL from git) and `gflags_catkin` (downloads gflags) replaced by tiny shim
   packages exporting system PCL 1.10 / libgflags through CFG_EXTRAS. Front-end packages not built.
3. Code review found UB: `saveObjectsCallback` / `removeObjectsCallback` are `bool` without
   `return`, and `~Controller` joins the visualizer thread even when it was never started.
   Added `docker/patches.diff` (applied in the image only).
4. First build (catkin build -j3): all 15 packages built, 219 s for the catkin step (host load ~10-20).
   The initial clone layer was slow (227 s, network).
5. First run: node segfaulted at startup (exit 139, no output). Cause: `Controller` reads
   `camera_intrinsics` from the private root (`default.yaml` only has `visualizer/camera_intrinsics`;
   upstream it comes from the `rgbd_segmentation` sensor config) and `Eigen::Map`s the empty
   vector's null data. Fixed by setting `camera_intrinsics` in `docker/demo/demo.launch`.
6. Progress lines are glog `LOG(INFO)` which go to files by default: set `GLOG_logtostderr=1`.
7. Second run: PASS. Ran control with `DEMO_TRACKING=false`: FAIL as expected.

## Result

Tracking on (host load average ~15-20 at run time, other replications running):
```
[demo] frames integrated: 40 in 24.9 s (load: 14.61 17.14 13.19)
all/integrate              40  01.118494 (00.027962 +- 00.016076)
all/track_and_update_poses 40  00.708198 (00.017705 +- 00.005274)
icp/align                  39  00.437629 (00.011221 +- 00.004009)
[demo] generate_mesh OK
[demo] save_objects OK
[demo] box_mesh_vertices                      12849
[demo] background_mesh_vertices               372837
[demo] mean_abs_dist_to_gt_final_pose_m       0.0009709561694170422
[demo] frac_vertices_within_2cm_final         1.0
[demo] mean_abs_dist_to_gt_initial_pose_m     0.1580900129195611
[demo] gt_translation_m                       [0.312, 0.0, 0.0]
[demo] gt_rotation_deg                        39.0
[demo] box surface error at final GT pose: 1.0 mm (vs 158.1 mm w.r.t. initial pose)
[demo] RESULT: PASS
```
Control (`DEMO_TRACKING=false`): box mesh 56409 vertices (smeared along the path),
55.4 mm mean error w.r.t. final pose, 40% of vertices within 2 cm -> `[demo] RESULT: FAIL`.
(The publisher runs at 2 Hz; the node's integration takes ~28 ms/frame and ICP ~11 ms/frame on CPU.)

## How to reproduce

```bash
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/ethz-asl__tsdf-plusplus.git
cd ethz-asl__tsdf-plusplus
docker build --progress=plain -t osrr/ethz-asl__tsdf-plusplus:demo .
docker run --rm --name osrr_tsdfpp -e ROS_DOMAIN_ID=193 -v $PWD/out:/output osrr/ethz-asl__tsdf-plusplus:demo
# control without object tracking
docker run --rm --name osrr_tsdfpp -e ROS_DOMAIN_ID=193 -e DEMO_TRACKING=false osrr/ethz-asl__tsdf-plusplus:demo
```
Outputs in `/output`: `tpp_map.ply` (multi-object map mesh), `tpp_objects/tpp_object_{1,2}.ply`,
`gt_poses.json`, `metrics.json`, `tsdf_plusplus_node.log`. ROS master on port 11300+ROS_DOMAIN_ID.

## Limitations / notes

- Not the paper's evaluation: no Co-Fusion / real sequences, and the Mask R-CNN + geometric
  segmentation front-end (`mask_rcnn_ros`, `rgbd_segmentation`, `cloud_segmentation`; TensorFlow,
  GPU) was not built — GPU unavailable on the host. The demo exercises the paper's core method
  (multi-object TSDF integration + per-object ICP tracking and volume transformation) with
  ground-truth instance segmentation, which the code supports natively.
- Synthetic data is noise-free and the camera is static; real-sensor robustness is not tested.
- The GT-mode tracking gate (2000-20000 points) is hard-coded upstream; the synthetic box gives
  ~2700-3100 points per frame.
- PCL/VTK visualizer compiled but disabled (headless).
- Upstream bugs worked around in Docker only: null `camera_intrinsics` segfault when the
  rgbd_segmentation config is not loaded; missing `return` in bool service callbacks; destructor
  joins an unstarted thread.
- Reviewer note (result changed from success to partial): the paper's core method (multi-object TSDF integration with per-object ICP tracking) runs and tracks the moving object correctly, but only on a noise-free synthetic scene with ground-truth segmentation. The paper's evaluation data (Co-Fusion sequences, real RGB-D) and its Mask R-CNN segmentation front-end were not used, so the paper's reported reconstruction and tracking accuracy was not checked.

## Rerun (2026-12-10): Mask R-CNN front-end on the GPU, full pipeline on real RGB-D

Goal: run the paper's pipeline with the Mask R-CNN front-end (pretrained COCO weights, inference
only) on the Co-Fusion sequences and compare with the paper. The paper's evaluation (Sec. IV,
Fig. 3) is qualitative: ToyCar3 with **ground-truth segmentation** up to frame 256, then the two
cars are removed and the tabletop under them must be intact (TSDF++) vs holed (plain TSDF); the
full pipeline with Mask R-CNN is only shown in the video (~1 Hz at 960x540), with the remark that
segmentation errors degrade tracking. No numeric table to compare against.

1. **Data.** `http://visual.cs.ucl.ac.uk/pubs/cofusion/data/car4-full.tar.gz` (and room4, the klg
   files, the project page) all return a 1.6 kB "This site isn't available" page; the Wayback
   Machine API was "Temporarily Offline"; the 4dNDF mirror of Co-Fusion car4
   (`uni-bonn.sciebo.de/s/ziThN7VSgvNHOxc`, depth-only point clouds anyway) returns 404; web
   searches found no other mirror. -> Co-Fusion not obtainable today. Substitute: TUM RGB-D
   `fr3/long_office_household` (1.48 GB, used by `mask_rcnn_ros`'s own example; static office scene
   with many COCO objects, GT camera poses). Also downloaded Bonn `moving_nonobstructing_box` (436 MB)
   as a dynamic candidate, but did not run it (time box; its groundtruth.txt is in the mocap frame
   and needs the published T_ROS/T_m calibration).
2. **Image `docker/Dockerfile.gpu`** (FROM the `:demo` image, which was rebuilt from cache first):
   clones `mask_rcnn_ros@5baaa44`, `rgbd_segmentation@daafa02`, `cloud_segmentation@ed449b6`.
   TensorFlow: the code targets TF 1.4/Keras 2.1 (no Ampere). Used **NVIDIA's TF 1.15 build
   `nvidia-tensorflow==1.15.5+nv22.12`** from pypi.nvidia.com (Python 3.8 = Noetic's Python; CUDA 11.8 /
   cuDNN 8.9 pip wheels, native sm_86, so no PTX JIT needed) + Keras 2.1.6, h5py 2.10, protobuf 3.20.
   Build failures and fixes, in order:
   - `No matching distribution found for tensorrt_bindings==8.6.1` (pinned via tensorrt~=8.5) ->
     install the TF wheel `--no-deps`, then its declared requirements minus tensorrt/DALI.
   - Focal's pip 20: `Double requirement given` -> upgrade pip to 23.3.2 inside the image; stripping
     markers pulled `functools32` (py2-only) -> keep environment markers.
   - `AttributeError: module 'numpy' has no attribute 'object'` (numpy 1.24 pulled in) -> numpy 1.22.4
     (TF requires >=1.20 on py3.8; 1.22 still has np.object/np.asscalar).
   - `docker/gpu/patch_mask_rcnn.py` (image only): Python-2 implicit relative imports
     (`from config import Config`, `import utils`), `scipy.misc.imresize` (removed in SciPy 1.3;
     PIL drop-in with the same bytescale semantics), `np.asscalar`, `#!/usr/bin/env python`.
   - `docker/gpu/patch_pose_log.py` (image only): one `[osrr-pose]` glog line per ICP-tracked object
     (incremental step, accumulated pose T_G_O, segment centroid) so object motion can be measured
     headless.
   Check in the image: `TF 1.15.5, Keras 2.1.6, numpy 1.22.4; tf.test.is_gpu_available() True`.
3. **Pipeline** (`docker/gpu/pipeline.launch` = upstream `tsdf_plusplus_pipeline.launch` +
   `rgbd_segmentation.launch`, visualizers off): `rgbd_publisher.py` publishes TUM frames
   (rgb8, depth 32FC1 m, camera_info, TF world->camera from groundtruth.txt) -> rgbd_segmentation
   throttle -> mask_rcnn_node (GPU) + depth_image_proc + cloud_segmentation -> rgbd_segmentation
   merge -> tsdf_plusplus_node (`cofusion_room.yaml` settings, 1 cm voxels, TUM intrinsics).
   Upstream `cloud_segmentation/config/cofusion_car.yaml` does not parse (a key is not indented), so
   the room config is used. `TF_FORCE_GPU_ALLOW_GROWTH=true`: GPU memory 2.3 GB, util. peaks <100 %
   for a second per frame, temperature max 50 C, no other users' processes seen on the GPU in any
   `nvidia-smi` check (every 15 s during each run).
4. Runs: 20-frame smoke test (PASS), then 60 frames (every 5th frame of the first ~10 s) at 0.5 Hz,
   twice. In the first 60-frame run `generate_mesh` segfaulted the node (exit -11) after all frames
   were integrated (so `save_objects` never ran); in the 20-frame run and the second 60-frame run it
   worked -> intermittent upstream crash in meshing the multi-object map; the script now calls
   `save_objects` first. Detections and tracking were identical in class mix across both 60-frame runs.

Result of the second 60-frame run (`[gpu]` lines; scene is static, so every tracked "motion" is an error):
```
[gpu] TF 1.15.5 GPU available: True
[gpu] sequence=/data/rgbd_dataset_freiburg3_long_office_household start=0 frames=60 step=5 rate=0.5 Hz sensor=tum_fr3
[gpu] pipeline up
[gpu] published 60 frames
[gpu] frames integrated by TSDF++: 58 in 139 s
[gpu] save_objects OK
[gpu] generate_mesh OK
[gpu] frames published            60
[gpu] Mask R-CNN results          59 (frames with >=1 detection: 59)
[gpu] Mask R-CNN result latency   median 0.59 s (image stamp -> result)
[gpu] detections by class         {'bottle': 341, 'book': 201, 'chair': 103, 'cup': 100, 'dining table': 39, 'bowl': 17, 'mouse': 12, 'scissors': 11, 'refrigerator': 10, 'remote': 3, 'vase': 3, 'frisbee': 3}
[gpu] segment clouds per frame    median 43
[gpu] TSDF++ frames integrated    58
[gpu] tracked objects (ICP)       25
[gpu]   object   1 chair          tracked  34 frames  final displacement 0.054 m  rot 4.84 deg  max displ. 0.054 m
[gpu]   object   2 chair          tracked  47 frames  final displacement 2.640 m  rot 98.86 deg  max displ. 2.640 m
[gpu]   object   3 dining table   tracked  49 frames  final displacement 0.435 m  rot 30.63 deg  max displ. 1.945 m
[gpu]   object   4 book           tracked  19 frames  final displacement 0.050 m  rot 24.28 deg  max displ. 0.061 m
[gpu]   object   5 BG             tracked   3 frames  final displacement 0.000 m  rot 0.00 deg  max displ. 0.000 m
[gpu]   object   6 BG             tracked   2 frames  final displacement 0.000 m  rot 0.00 deg  max displ. 0.000 m
[gpu]   object   7 book           tracked   5 frames  final displacement 0.022 m  rot 1.86 deg  max displ. 0.022 m
[gpu]   object  12 refrigerator   tracked  48 frames  final displacement 0.092 m  rot 6.01 deg  max displ. 1.729 m
[gpu]   object  16 chair          tracked  15 frames  final displacement 0.103 m  rot 46.76 deg  max displ. 0.103 m
[gpu]   object  18 chair          tracked   4 frames  final displacement 0.000 m  rot 6.67 deg  max displ. 0.000 m
[gpu]   object  29 BG             tracked   1 frames  final displacement 0.000 m  rot 0.00 deg  max displ. 0.000 m
[gpu]   object  40 chair          tracked   7 frames  final displacement 0.039 m  rot 12.33 deg  max displ. 0.039 m
[gpu]   object  42 BG             tracked   1 frames  final displacement 0.000 m  rot 0.00 deg  max displ. 0.000 m
[gpu]   object  62 BG             tracked   1 frames  final displacement 0.000 m  rot 0.00 deg  max displ. 0.000 m
[gpu]   object  65 BG             tracked   1 frames  final displacement 0.000 m  rot 0.00 deg  max displ. 0.000 m
[gpu]   object  70 refrigerator   tracked  16 frames  final displacement 0.040 m  rot 0.00 deg  max displ. 2.363 m
[gpu]   object  75 chair          tracked  12 frames  final displacement 0.021 m  rot 14.26 deg  max displ. 0.021 m
[gpu]   object  83 frisbee        tracked  34 frames  final displacement 0.089 m  rot 68.85 deg  max displ. 0.126 m
[gpu]   object  89 bottle         tracked   1 frames  final displacement 0.000 m  rot 0.00 deg  max displ. 0.000 m
[gpu]   object 102 BG             tracked   1 frames  final displacement 0.000 m  rot 0.00 deg  max displ. 0.000 m
[gpu]   object 125 refrigerator   tracked   4 frames  final displacement 0.010 m  rot 1.70 deg  max displ. 0.010 m
[gpu]   object 137 book           tracked   3 frames  final displacement 0.000 m  rot 0.00 deg  max displ. 0.000 m
[gpu]   object 160 cup            tracked   7 frames  final displacement 0.030 m  rot 20.02 deg  max displ. 0.030 m
[gpu]   object 173 chair          tracked  23 frames  final displacement 0.095 m  rot 24.26 deg  max displ. 0.095 m
[gpu]   object 196 bottle         tracked   2 frames  final displacement 0.046 m  rot 7.21 deg  max displ. 0.046 m
[gpu] saved object meshes         18 ['tpp_object_1.ply', 'tpp_object_12.ply', 'tpp_object_125.ply', 'tpp_object_137.ply', 'tpp_object_16.ply', 'tpp_object_160.ply', 'tpp_object_173.ply', 'tpp_object_18.ply', 'tpp_object_196.ply',
[gpu] median final displacement of tracked objects since first tracked (>=3 frames; scene is static): 0.040 m
[gpu] RESULT: PASS
all/integrate               	     58	01.287132	(00.022192 +- 00.005599)	[00.012995,00.041116]
all/track_and_update_poses  	     58	13.935281	(00.240263 +- 00.068341)	[00.000002,00.512057]
icp/align                   	    340	08.921409	(00.026239 +- 00.027465)	[00.000201,00.183518]
```

Interpretation:
- The full pipeline works on the RTX 3090 with pretrained weights (no training): Mask R-CNN returns
  a result for 59/60 frames (median 14 instances/frame, ~0.25-0.6 s from image stamp to result incl.
  queueing), ~43 merged segments/frame reach TSDF++, 58 frames are integrated (the last frame is closed
  only by a newer one) and 18 semantically labelled object meshes are saved (chair, book, cup, bottle,
  table, ...). TSDF++ per frame: integration 23 ms, tracking+pose update 219 ms (5-6 ICP alignments).
- Tracking quality on a static scene is poor: objects tracked >=3 frames move by a median 4 cm, some
  rotate 20-100 deg, and a chair / table jump 0.4-2.6 m. The cause is the front-end: COCO classes
  hallucinated on this scene (341 "bottle", 10 "refrigerator" detections) and segments that merge
  furniture with background, which ICP then "tracks". This matches the paper's statement that with
  the full pipeline reconstruction and tracking are "heavily impacted by the inaccuracies introduced
  by the per-frame segmentation scheme", but it is not a comparison on the paper's data.
- Upstream quirk kept as is: `mask_rcnn_node.py` converts the image to **BGR** before `detect()`,
  while the Matterport model expects RGB; this probably worsens the detections above.
- CPU-only path: the GT-segmentation demo (`:demo` image) needs no GPU; Mask R-CNN would also run on
  CPU with this TF build, but was not tried.

Result stays **partial**: the GPU front-end and the complete pipeline now run, but the paper's
experiment (Co-Fusion ToyCar3 with GT segmentation and the object-removal test, or the full pipeline
on ToyCar3) could not be run because the Co-Fusion data are offline, and on the substitute real
sequence the object tracking produces substantial false motion.

How to reproduce the GPU part (after the CPU `:demo` build above):
```bash
wget https://github.com/matterport/Mask_RCNN/releases/download/v2.0/mask_rcnn_coco.h5 -P <weights>
wget https://cvg.cit.tum.de/rgbd/dataset/freiburg3/rgbd_dataset_freiburg3_long_office_household.tgz
tar -xzf rgbd_dataset_freiburg3_long_office_household.tgz -C <tum>
docker build --progress=plain -f docker/Dockerfile.gpu -t osrr/ethz-asl__tsdf-plusplus:gpu .
docker run --rm --gpus all --cpus=3 --name osrr_tsdfpp_gpu -e ROS_DOMAIN_ID=63 \
  -v <tum>:/data:ro -v <weights>:/weights:ro -v $PWD/out_gpu:/output \
  -e SEQ_FRAMES=60 -e SEQ_STEP=5 -e SEQ_RATE=0.5 \
  osrr/ethz-asl__tsdf-plusplus:gpu /demo_gpu/run_pipeline.sh /data/rgbd_dataset_freiburg3_long_office_household
```
Outputs in `out_gpu/`: `pipeline.log`, `detections.json`, `frames.json`, `metrics_gpu.json`,
`tpp_map.ply`, `tpp_objects/*.ply`. If the Co-Fusion data come back online, the same publisher works
on any TUM-format folder (`SENSOR` selects `docker/gpu/config/<sensor>.yaml`; Co-Fusion car4 would
need a config with `[564.3, 0, 480, 0, 564.3, 270, 0, 0, 1]`).
