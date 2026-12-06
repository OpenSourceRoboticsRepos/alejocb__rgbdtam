# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Overview

RGBDTAM (Concha & Civera, IROS 2017): CPU real-time RGB-D SLAM. Semi-dense photometric + geometric (depth) direct tracking against local maps, keyframe-based mapping, loop closure/relocalization with DBoW2 (ORB vocabulary from ORB-SLAM) and a Sim(3) pose graph optimized with g2o. Single ROS 1 (catkin, ROS Indigo / Ubuntu 14.04 era) package producing one executable `rgbdtam`.

## Architecture

- `src/main.cpp` -> `ros::init`, constructs `vo_system` (`src/vo_system.cpp`), `ros::spin()`.
- `vo_system` reads `src/data.yml` (via `ros::package::getPath("rgbdtam")`), advertises `rgbdtam/map`, `rgbdtam/camera/image`, `odom1`, and launches threads (OpenMP sections spawning boost threads):
  - `ThreadSemiDenseTracker` (`SemiDenseTracking.cpp`) – direct tracking, keyframe decisions, sequence-end detection (3 s without frames and > 10 keyframes), then posegraph printout and `ros::shutdown()`.
  - `ThreadSemiDenseMapper` (`SemiDenseMapping.cpp`) – semi-dense depth maps, kinect initialization.
  - `ThreadViewerUpdater` – PCL `PCLVisualizer` window (needs an X display; Xvfb works).
  - `loopcloser.cpp` – DBoW2 database, loop detection, `posegraph_Optimizer.cpp` (g2o Sim3).
  - `DenseMapping.cpp` / `superpixel.cpp` – 3D superpixels (disabled: `calculate_superpixels: 0`).
- Input modes (`data.yml`): `use_ros: 1` subscribes `camera_path` / `depth_camera_path` topics (README usage with a TUM rosbag); `use_ros: 0` reads `path_to_folder` + `files_rgb.txt` / `files_depth.txt` (21-char TUM names, depth scaled /5000).
- Outputs are written to **CWD-relative** `src/rgbdtam/src/{evaluation,results_depth_maps}/` – run from the catkin workspace root. Directories under the package path are wiped at start. `evaluation/trajectory_posegraph.txt` (keyframes, TUM format, position only) and `results_depth_maps/reconstruction_after_optimization_total.ply`.
- ThirdParty: `DBoW2`, `g2o` (built by `build_thirdparty.sh`, linked by absolute `.so` paths), `segment` (Felzenszwalb, used by superpixels). Vocabulary must be at `ThirdParty/DBoW2/ORBvoc.txt` or the program exits.

## Build (native)

```bash
sh build_thirdparty.sh                     # DBoW2, g2o, segment
# ORBvoc.txt from ORB_SLAM2 Vocabulary/ORBvoc.txt.tar.gz -> ThirdParty/DBoW2/
catkin_make rgbdtam -j3                    # needs PCL >= 1.7.2, OpenCV 2.4, Eigen3, cholmod
rosrun rgbdtam rgbdtam                     # from the catkin workspace root
```

## Docker

`Dockerfile` (root, added for the replication): `ros:indigo-perception` (Ubuntu 14.04, apt from snapshots.ros.org) + PCL 1.7.2 built from source into `/usr/local` (trusty has 1.7.1, which lacks `PCLVisualizer::updateCoordinateSystemPose`) + ThirdParty + ORB vocabulary + `catkin_make -DPCL_DIR=/usr/local/share/pcl-1.7`.

```bash
docker build --progress=plain -t osrr/alejocb__rgbdtam:demo .
docker run --rm --name osrr_rgbdtam -v /host/cache:/data osrr/alejocb__rgbdtam:demo
```

`docker/run_demo.sh` downloads/extracts TUM `rgbd_dataset_freiburg3_long_office_household` into `/data` if missing, switches the image's copy of `data.yml` to folder mode, starts `roscore -p $ROS_MASTER_PORT` (11376) and Xvfb, runs `rosrun rgbdtam rgbdtam`, copies results to `/data/results_rgbdtam/`, and `docker/ate.py` computes keyframe ATE (SE3-aligned) vs `groundtruth.txt`, printing `[demo] RESULT: PASS|FAIL` (threshold `ATE_MAX`, default 0.10 m). Env: `SEQ`, `MAX_FRAMES`, `TIMEOUT`.

<!-- osrr-prebuilt-image -->
- Prebuilt image (instead of building): the fork's GitHub Actions workflow (`.github/workflows/osrr-docker.yml`)
  builds this Dockerfile on every push to `osrr-replication` and publishes it as a public package (linux/amd64):
  `docker pull ghcr.io/opensourceroboticsrepos/alejocb__rgbdtam:demo`
  `docker tag ghcr.io/opensourceroboticsrepos/alejocb__rgbdtam:demo osrr/alejocb__rgbdtam:demo`
  then use the same `docker run` command as above. The demo itself still runs locally (data/GPU as noted above).
