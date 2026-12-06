---
venue: IROS
year: 2017
repo: alejocb__rgbdtam
url: https://github.com/alejocb/rgbdtam
commit: 28227ba
paper: "RGBDTAM: A cost-effective and accurate RGB-D tracking and mapping system"
languages: C++, C
ros: ROS 1 Indigo
upstream_docker: none
replication_files: CLAUDE.md, Dockerfile, docker/run_demo.sh, docker/ate.py
base_image: ros:indigo-perception
gpu_required: "no"
data: downloaded TUM RGB-D fr3/long_office_household (tgz, 1.48 GB) + ORB-SLAM2 ORBvoc.txt (42 MB, at build)
demo: full TUM fr3/long_office_household sequence (2585 frames) through rgbdtam in folder mode under Xvfb; keyframe ATE vs ground truth + dense PLY
run_command: docker build --progress=plain -t osrr/alejocb__rgbdtam:demo . && docker run --rm --name osrr_rgbdtam -v <cache_dir>:/data osrr/alejocb__rgbdtam:demo
result: success
result_detail: "fr3/long_office_household: 139 keyframes, 7+ loop closures, ATE RMSE 2.94 cm (no posegraph) / 5.15 cm (posegraph, SE3-aligned), 5.5M-point PLY, 186 s on CPU; [demo] RESULT: PASS"
fixes: PCL 1.7.2 built from source (trusty has 1.7.1, lacks PCLVisualizer::updateCoordinateSystemPose); ORB vocabulary fetched from ORB_SLAM2 GitHub; data.yml switched to folder mode (use_ros 0) in image copy; Xvfb for the mandatory PCL viewer; set +u before sourcing ROS setup
image_size: 2.28 GB
build_minutes: 6
work_minutes: 30
date: "2026-12-04"
---

## Summary

RGBDTAM (CPU RGB-D SLAM: semi-dense photometric+geometric direct tracking, keyframe mapping, DBoW2 loop closure, g2o Sim3 pose graph) builds in an era-correct ROS Indigo / Ubuntu 14.04 image and runs the README's TUM sequence (fr3/long_office_household) end to end, headless. It produced 139 keyframes, closed the loop, wrote the dense reconstruction (5.5 M points) and a keyframe trajectory with ATE RMSE 2.9 cm, which is close to the ~2.7 cm the paper reports for this sequence.

## Repository

- Single catkin package `rgbdtam` (≈9.3k lines C++), executable `rgbdtam`; ThirdParty DBoW2, g2o, segment built by `build_thirdparty.sh`.
- Config `src/data.yml` (fr3 intrinsics by default). `use_ros: 1` subscribes to TUM rosbag topics; `use_ros: 0` reads an image folder (`files_rgb.txt`, `files_depth.txt`).
- Needs `ThirdParty/DBoW2/ORBvoc.txt` (not bundled) and opens a PCL visualizer window unconditionally.
- Outputs to CWD-relative `src/rgbdtam/src/{evaluation,results_depth_maps}` (must run from the catkin workspace root).
- No Dockerfile upstream.

## Steps

1. Read README/CMakeLists/sources. Requirements: ROS Indigo, PCL >= 1.7.2, OpenCV 2.4, cholmod, Eigen3.
2. Base `ros:indigo-perception`: apt still works (snapshots.ros.org/indigo/final + archive.ubuntu.com trusty). It ships PCL 1.7.1, and `find_package(PCL 1.7.2 REQUIRED)` plus `PCLVisualizer::updateCoordinateSystemPose` (not present in the 1.7.1 header) require 1.7.2, so PCL 1.7.2 is built from the GitHub tag into /usr/local with only the needed modules (common, octree, io, kdtree, search, sample_consensus, filters, geometry, visualization). catkin_make gets `-DPCL_DIR=/usr/local/share/pcl-1.7`.
3. `build_thirdparty.sh` ran unchanged; ORBvoc.txt.tar.gz downloaded from raulmur/ORB_SLAM2 (README link points to ORB_SLAM v1 repo). catkin_make compiled with no source changes. The first build failed only at `chmod docker/*.sh` because docker/ was still empty; the second build succeeded (about 6 min in total, mostly PCL).
4. Demo script: folder mode (sed on the image's copy of data.yml: `use_ros: 0`, `path_to_folder`), generates `files_rgb.txt`/`files_depth.txt`, starts `roscore -p 11376` and Xvfb :99, runs `rosrun rgbdtam rgbdtam`, then `docker/ate.py` (TUM-style association, Umeyama SE3/Sim3 alignment).
5. First run: `/opt/ros/indigo/setup.sh: line 48: TMPDIR: unbound variable` (my `set -u`), fixed with `set +u` before sourcing.
6. Second run: the full sequence completed in 186 s and the result was PASS.

## Result

```
[demo] sequence rgbd_dataset_freiburg3_long_office_household: 2585 rgb, 2509 depth frames
Reading the Vocabulary and creating a database... Number of words = 971815
***    RGBDTAM is working     ***
Closing loop. Number of links: 2 ... 33
REUSING previous Keyframe#:  5  Current Keyframes#:  137
Printing keyframes after posegraph optimization
Total keyframes: 139
thread tracking finished
leaving...
rgbdtam: /usr/include/boost/thread/pthread/mutex.hpp:108: boost::mutex::~mutex(): Assertion `!posix::pthread_mutex_destroy(&m)' failed.
[demo] rgbdtam exit status 134 after 186 s
[demo] reconstruction_after_optimization_total.ply vertices: 5548097
[ate] trajectory_posegraph.txt: 139 keyframes (139 associated), gt path 20.93 m, ATE RMSE SE3 0.0515 m, Sim3 0.0359 m (s=1.019)
[ate] trajectory_no_posegraph.txt: 139 keyframes (139 associated), gt path 20.93 m, ATE RMSE SE3 0.0294 m, Sim3 0.0290 m (s=0.997)
[demo] best: trajectory_no_posegraph.txt ATE 0.0294 m over 139 keyframes; reconstruction points 5548097; threshold 0.100 m
[demo] RESULT: PASS
```

Results (PLYs, trajectories, log) are copied to `/data/results_rgbdtam/` (here `/data/ecervera/replication_scratch/alejocb__rgbdtam/dl/results_rgbdtam`).

## How to reproduce

```bash
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/alejocb__rgbdtam.git
cd alejocb__rgbdtam
docker build --progress=plain -t osrr/alejocb__rgbdtam:demo .
docker run --rm --name osrr_rgbdtam -v /data/ecervera/replication_scratch/alejocb__rgbdtam/dl:/data osrr/alejocb__rgbdtam:demo
# the script downloads the 1.48 GB TUM tgz into /data if it is missing; env: SEQ, MAX_FRAMES, ATE_MAX, ROS_MASTER_PORT, TIMEOUT
```

## Limitations / notes

- The process aborts at exit (boost mutex destructor assertion, exit 134) after `ros::shutdown()`. This happens after all results are written, so the demo ignores the exit status and judges the run on the outputs.
- Interestingly, the pose-graph-optimized keyframe trajectory has a higher SE3 ATE (5.2 cm) than the non-optimized one (2.9 cm); with Sim3 alignment it is 3.6 cm. The evaluation files contain positions only (the quaternion fields are written as 0).
- Folder mode (`use_ros: 0`) processes frames as fast as possible rather than at bag rate. The README's rosbag mode (`use_ros: 1`) was not exercised; the binary and ROS deps for it are in the image.
- The CPU-only method used about 5 cores; no GPU is involved.
- The PCL viewer runs on Xvfb (Mesa software GL); no visual inspection of the window was done.
