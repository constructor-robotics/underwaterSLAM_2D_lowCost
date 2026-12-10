---
venue: ICRA
year: 2024
repo: constructor-robotics__underwaterSLAM_2D_lowCost
url: https://github.com/constructor-robotics/underwaterSLAM_2D_lowCost
commit: b48d5e8
paper: An Open-Source Solution for Fast and Accurate Underwater Mapping with a Low-Cost Mechanical Scanning Sonar
languages: C++, C
ros: ROS 2 Humble
upstream_docker: none
replication_files: Dockerfile, docker/entrypoint.sh, docker/run_demo.sh, docker/slam_headless.launch.py, docker/slam_recorder.py, docker/fastdds.xml
base_image: ros:humble-ros-base-jammy
gpu_required: "no"
data: bundled (data/ValentinBunkerKellerNew.zip, 131 MB rosbag2, 53 min)
demo: "plays the first 600 s of the bundled Ping360+DVL+IMU bag into ekfNode + rosSlamTest (FS2D scan registration, GTSAM ISAM2 graph, loop closures), records path/loop closures/occupancy map, PASS if registrations ran and a map was built"
run_command: docker build --progress=plain -t osrr/constructor-robotics__underwaterslam_2d_lowcost:demo . && docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void -e ROS_DOMAIN_ID=44 -v $PWD/out:/out --name osrr_uwslam osrr/constructor-robotics__underwaterslam_2d_lowcost:demo
result: success
result_detail: "600 s of bundled real bag: 3831 graph vertices, 11 FS2D scan registrations (~3.3 s each, CPU), 22 loop-closure edges; SLAM path deviates from dead reckoning by mean 0.51 m / final 1.51 m; 512x512 sonar map built (76k cells)"
fixes: "GTSAM 4.2a7 and OpenCV 4.7.0 built from source (CMake demands OpenCV >= 4.7, Jammy has 4.5.4); message packages from constructor-robotics/datasetMessageDefinitions@62d8a5d; headless launch without RViz; Humble ros2 bag play has no --playback-duration (timeout -s INT); ekfNode can ignore SIGINT so the demo kills the nodes; slamEndPose stamps are seconds misread as nanoseconds (decoded in the recorder)"
image_size: 1.92 GB
build_minutes: 10
work_minutes: 95
date: "2026-12-09"
---

## Summary

This is the ROS 2 Humble package `low_cost_underwater_slam` from the ICRA 2024 paper by Hansen & Birk (DOI 10.1109/ICRA57147.2024.10609976). It does 2D pose-graph SLAM for a BlueROV2 that has a Ping360 mechanical scanning sonar, a Waterlinked A50 DVL and an IMU. An EKF fuses the DVL and the IMU. Consecutive sonar scans are registered with Fourier-SOFT 2D (FS2D), and the edges plus loop closures go into GTSAM ISAM2. There was no Docker support. I wrote a Humble Dockerfile that builds the pinned GTSAM 4.2a7 and OpenCV 4.7.0 from source, together with the authors' message-definition repo. I also wrote a headless demo that replays the bundled real-world bag ("ValentinBunkerKellerNew") through the two upstream nodes in real time and records the SLAM output. The method ran end to end on CPU: FS2D registrations, loop-closure edges, an optimised trajectory and a sonar intensity map of a long, straight-walled basin.

## Repository

- `src/stateEstimation` (`ekfNode`), `src/slamRuns/rosSlamExp1.cpp` (`rosSlamTest`), `src/registration/fs2D` (FS2D), vendored `soft20` and `find-peaks`, `src/poseGraph` (GTSAM wrapper), `src/slamTools`.
- `launch/exampleSlamRun.py` starts the EKF, SLAM and RViz. The README says to play the bag afterwards. `config/slamSettings.yaml` holds all parameters.
- The bag holds `/imu/data` (sensor_msgs/Imu), `/velocity_estimate` (waterlinked_a50/TransducerReportStamped) and `/sonar/intensity` (ping360_sonar_msgs/SonarEcho, step 1, 200 samples, 20 m range). It has 364k messages over 3160 s.
- There are no tests and no ground truth for the bag.

## Steps

1. I read the README, CMakeLists and the nodes. The dependencies are GTSAM `4.2a7` with system Eigen, OpenCV 4.7 (`find_package(OpenCV 4.7.0 REQUIRED)`), FFTW3 and CGAL. The message packages `ping360_sonar_msgs`, `waterlinked_a50` and `px4_msgs` come from https://github.com/constructor-robotics/datasetMessageDefinitions. The bag metadata is version 5 (sqlite3), which means Humble.
2. Dockerfile: `ros:humble-ros-base-jammy` + apt (Boost, Eigen, FFTW, CGAL, rosbag2), then GTSAM 4.2a7 built from source (tests, examples, unstable, python and TBB off) in about 5 min and OpenCV 4.7.0 (core, imgproc, imgcodecs, highgui, no GUI) in about 3.5 min. datasetMessageDefinitions is cloned at `62d8a5d` into the colcon workspace. colcon builds all 5 packages in 50 s with warnings only. The bag is unzipped to `/data`. The first build succeeded.
3. Demo design: `docker/slam_headless.launch.py` (the upstream launch file without RViz), `docker/slam_recorder.py` (subscribes to SLAM outputs, EKF and sonar, and writes `/out`) and `docker/run_demo.sh`. `rosSlamTest` waits in wall time for EKF messages, so the bag is played at real-time rate. The demo plays the first 600 s by default.
4. `ros2 bag play --playback-duration` does not exist in Humble, so I wrap the play in `timeout -s INT`.
5. A 120 s trial produced vertices but no registrations. The first 3 keyframes, about 120 s of sonar sweep at 1.5 keyframes per rotation and ~62 s per rotation, only fill the initial scans. 600 s gives 11 FS2D registrations (~3.2 s each on 3 CPUs).
6. After the run, `ros2 launch` hung because `ekfNode` did not exit on SIGINT. `run_demo.sh` now SIGKILLs the nodes after 5 s.
7. Metrics problems I found and fixed in the recorder:
   - `positionOverTimeGT` is all zeros, because the vertices' ground-truth transform is never set.
   - `slamEndPose.header.stamp` is built with `rclcpp::Time(double seconds)`, which the int64 constructor reads as nanoseconds. `sec*1e9+nanosec` gives back the vertex time to the whole second.
   - The SLAM frame is the flattened EKF body frame, and the EKF is in NED with roll ≈ 180°. A naive `inv(T0)*T` comparison therefore mirrors the trajectory. The recorder now rebuilds dead reckoning the way `calculatePoseDiffByTimeDepOnEKF` does (body-frame increments, z/roll/pitch dropped, chained in 2D) and compares it with the SLAM pose at the same second.

## Result

```
[demo] bag=/data/ValentinBunkerKellerNew duration=600s rate=1.0 ROS_DOMAIN_ID=44
[demo] timeout -s INT 600.0 ros2 bag play /data/ValentinBunkerKellerNew --rate 1.0 --topics /imu/data /velocity_estimate /sonar/intensity
[demo] bag playback finished after 600 s
[recorder] summary {"vertices": 3831, "loop_closure_edges": 22, "slam_end_pose_msgs": 3567, "ekf_path_length_m": 18.6, "slam_path_length_m": 24.02, "slam_vs_ekf_first_m": 0.049, "slam_vs_ekf_max_m": 1.589, "slam_vs_ekf_mean_m": 0.509, "slam_vs_ekf_final_m": 1.513, "slam_extent_m": [4.55, 7.26], "map_nonzero_cells": 76094, "map_size": [512, 512]}
[demo] SLAM node stats: 11 consecutive scan registrations, 11 loop-closure searches, 0 registrations rejected
[demo]   [rosSlamTest-2] Loop closure computation time: 3804
[demo]   [rosSlamTest-2] Loop closure computation time: 3149
[demo]   [rosSlamTest-2] Loop closure computation time: 3331
[demo] vertices=3831 loop_closure_edges=22 dead_reckoning_path=18.6 m slam_path=24.02 m slam_vs_ekf first/mean/max/final=0.049/0.509/1.589/1.513 m map_cells=76094
[demo] outputs: map.png trajectory.png slam_path.csv ekf_path.csv summary.json slam_nodes.log
[demo] RESULT: PASS
```

The 600 s run was repeated three times (the earlier runs had recorder metric bugs that are now fixed). Each run gave 11 registrations and 22 loop-closure edges with ~3830 vertices, so the result is repeatable. In `trajectory.png` the two paths match for the first ~2 m. After that, the FS2D registrations and loop closures rotate the SLAM path away from the dead-reckoning drift by up to 1.6 m.

Outputs in `/out`: `map.png` (occupancy/intensity map with the SLAM path: two parallel walls about 10 m apart running diagonally across the 45 m map), `trajectory.png` (dead reckoning vs SLAM path, with loop-closure edges in green), `slam_path.csv`, `ekf_path.csv`, `summary.json`, `slam_nodes.log`.

## How to reproduce

```bash
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/constructor-robotics__underwaterSLAM_2D_lowCost.git
cd constructor-robotics__underwaterSLAM_2D_lowCost
docker build --progress=plain -t osrr/constructor-robotics__underwaterslam_2d_lowcost:demo .   # ~10 min
mkdir -p out
docker run --rm --cpus=3 -e ROS_DOMAIN_ID=44 -v $PWD/out:/out --name osrr_uwslam \
    osrr/constructor-robotics__underwaterslam_2d_lowcost:demo          # ~11 min, ends with [demo] RESULT: PASS
# whole 53-min bag: add -e DEMO_DURATION=0
```
(On hosts whose default Docker runtime is nvidia, add `-e NVIDIA_VISIBLE_DEVICES=void`. No GPU is used.)

## Limitations / notes

- The bag has no ground truth, and the paper's quantitative comparisons (other datasets, other SLAM baselines) are not in the repo. The demo shows that the pipeline runs and how far the scan-matching/loop-closure graph moves the trajectory away from dead reckoning. It does not measure accuracy.
- The demo covers 600 s of the 53-min bag to keep the run short. `DEMO_DURATION=0` plays the whole bag (not run here).
- The system is wall-clock coupled (`waitForEKFMessagesToArrive`, a 5 s map timer). Faster playback (`DEMO_RATE`) or slower CPUs can change which registrations happen. Each registration took ~3.2 s with `--cpus=3`, well within the ~41 s between keyframes.
- Upstream quirks: the `slamEndPose` stamp bug above; `positionOverTimeGT` is never filled; `ekfNode` may ignore SIGINT; `yawRotationIMU` is declared but not in the yaml; an out-of-order EKF message calls `exit(0)`.
- RViz (`launch/exampleSlamRun.py`) is not in the image (ros-base). The headless launch runs the same nodes with the same parameters.
