# CLAUDE.md

## What this is

TSDF++ (Grinvald et al., ICRA 2021): a multi-object TSDF formulation for dynamic object
tracking and reconstruction. Each voxel stores several object surfaces (multi-object
voxels), so one volume holds the whole scene, and objects that move are tracked with
point-to-plane ICP and their surfaces are moved inside the shared volume.
ROS 1 (catkin) C++14 code built on voxblox and PCL.

## Layout

- `tsdf_plusplus/` — core library (catkin_simple):
  - `core/` — `Map` (multi-object voxel layer + one `ObjectVolume` TSDF layer per object),
    `MOVoxel`, `Segment` (one per-frame instance point cloud).
  - `integrator/` — ray-casting integration of segments into the multi-object map,
    segment-to-object overlap and ID assignment (for the Mask R-CNN front-end).
  - `alignment/` — PCL `IterativeClosestPointWithNormals` + point-to-plane wrapper (`ICP`).
  - `mesh/` — multi-object mesh integrator, per-object colour map.
  - `visualizer/` — PCL/VTK window (optional; disabled in Docker).
- `tsdf_plusplus_ros/` — `tsdf_plusplus_node` (`Controller`): subscribes to per-segment
  `sensor_msgs/PointCloud2` (all segments of a frame share a stamp; a newer stamp closes
  the frame), looks up TF `world <- sensor`, tracks objects (ICP), integrates, and offers
  services `~generate_mesh` (writes `meshing/mesh_filename`), `~save_objects`
  (writes `tpp_objects/tpp_object_<id>.ply` in the node cwd), `~remove_objects`.
  Config in `config/*.yaml`, launch files `tsdf_plusplus_node.launch`,
  `tsdf_plusplus_pipeline.launch` (the latter also needs `rgbd_segmentation` + `mask_rcnn_ros`).
- Inputs: either the Mask R-CNN + geometric segmentation front-end
  (`PointXYZRGBCNormal` with semantic class) or ground-truth segmentation
  (`gt_segmentation:=true`, `pcl::PointXYZRGBL`, topic `/camera/object_segment`,
  object id = label + 1, label 0 is background).
  In GT mode only segments with 2000–20000 points are pose-tracked.

## Build (upstream)

catkin workspace with `tsdf_plusplus_https.rosinstall` (voxblox, minkindr, *_catkin
packages, pcl_catkin which compiles PCL 1.10 from source, Mask R-CNN ROS front-end),
`catkin build tsdf_plusplus_ros rgbd_segmentation mask_rcnn_ros cloud_segmentation`.

## Docker (replication)

- `Dockerfile` — `osrf/ros:noetic-desktop-full`; clones the rosinstall deps pinned by commit
  (only those needed for `tsdf_plusplus_ros`), replaces `pcl_catkin` and `gflags_catkin` by
  shims exporting the system libraries (`docker/shims/`), applies `docker/patches.diff`
  (missing `return true;` in two bool service callbacks — UB that can crash at -O2 — and
  a destructor joining a never-started visualizer thread), `catkin build -j3`.
- `docker/demo/synthetic_scene.py` — analytic ray-cast RGB-D scene (room = background,
  40x25x20 cm box moving 8 mm and 1 deg per frame), publishes per-instance clouds with GT
  labels + static TF; writes `gt_poses.json`.
- `docker/demo/demo.launch` — headless node in GT-segmentation mode, visualizer off.
- `docker/demo/run_demo.sh` — runs master on port 11300+ROS_DOMAIN_ID, the node, the scene,
  calls `generate_mesh` / `save_objects`, then `evaluate.py` which measures the distance of
  the box object's mesh to the GT box at its final pose and prints `[demo] RESULT: PASS|FAIL`.

```bash
docker build --progress=plain -t osrr/ethz-asl__tsdf-plusplus:demo .
docker run --rm --name osrr_tsdfpp -e ROS_DOMAIN_ID=193 -v $PWD/out:/output osrr/ethz-asl__tsdf-plusplus:demo
docker run --rm --name osrr_tsdfpp -e ROS_DOMAIN_ID=193 -e DEMO_TRACKING=false osrr/ethz-asl__tsdf-plusplus:demo  # ablation
```

CPU only; no GPU needed in GT-segmentation mode (Mask R-CNN front-end not built in this image).

### Full pipeline with Mask R-CNN (GPU), `docker/Dockerfile.gpu`

Layered on the `:demo` image; adds `mask_rcnn_ros`, `rgbd_segmentation`, `cloud_segmentation`
(pinned), NVIDIA TF 1.15 (`nvidia-tensorflow 1.15.5+nv22.12`, native sm_86) + Keras 2.1.6, and
`docker/gpu/` (headless `pipeline.launch`, TUM-format `rgbd_publisher.py` with GT camera pose on TF,
`monitor.py`, `evaluate_pipeline.py`, image-only patches `patch_mask_rcnn.py` (Python 3 / SciPy) and
`patch_pose_log.py` (logs `[osrr-pose]` per ICP-tracked object)). Inference only, COCO weights mounted.

```bash
docker build --progress=plain -f docker/Dockerfile.gpu -t osrr/ethz-asl__tsdf-plusplus:gpu .
docker run --rm --gpus all --cpus=3 --name osrr_tsdfpp_gpu -e ROS_DOMAIN_ID=63 \
  -v <tum_dir>:/data:ro -v <weights_dir>:/weights:ro -v $PWD/out_gpu:/output \
  osrr/ethz-asl__tsdf-plusplus:gpu /demo_gpu/run_pipeline.sh /data/rgbd_dataset_freiburg3_long_office_household
```
Env: `SEQ_START SEQ_FRAMES(60) SEQ_STEP(5) SEQ_RATE(0.5 Hz) SENSOR(tum_fr3|bonn)`. `TF_FORCE_GPU_ALLOW_GROWTH`
is set (~2.3 GB GPU memory). `generate_mesh` occasionally segfaults on the multi-object map, so
`save_objects` is called first.
