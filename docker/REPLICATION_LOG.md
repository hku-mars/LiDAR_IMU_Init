---
venue: IROS
year: 2022
repo: hku-mars__LiDAR_IMU_Init
url: https://github.com/hku-mars/LiDAR_IMU_Init
commit: 66b157a
paper: Robust Real-time LiDAR-inertial Initialization
languages: C++, Python (plotting), MATLAB (plotting)
ros: ROS 1 Melodic
upstream_docker: "Dockerfile works (env only: ros:melodic + PCL + ceres 2.0.0 + livox_ros_driver; does not build LI-Init itself)"
replication_files: docker/Dockerfile.demo, docker/demo/run_demo.sh, docker/demo/li_init_demo.launch
base_image: osrr/hku-mars__lidar_imu_init:upstream (built from docker/Dockerfile, FROM ros:melodic)
gpu_required: "no"
data: downloaded authors' test bag avia_500ms_indoor.bag (212 MB, Google Drive; also tested avia_100ms_indoor.bag 235 MB)
demo: plays the authors' Avia bag with an injected IMU delay into li_init (headless), checks estimated time lag and extrinsic rotation, then 10 s FAST-LIO refinement
run_command: docker build -t osrr/hku-mars__lidar_imu_init:upstream docker/ && docker build -f docker/Dockerfile.demo -t osrr/hku-mars__lidar_imu_init:demo . && docker run --rm --name osrr_liinit -v $PWD/bags:/data osrr/hku-mars__lidar_imu_init:demo
result: success
result_detail: "avia_500ms bag: time lag -0.5015 s (injected 500 ms), init rotation (-0.75,-0.11,0.80) deg; avia_100ms bag: -0.1015 s; init + refinement results written; PASS"
fixes: built LI-Init on top of upstream env image; published bags are unindexed -> rosbag reindex in demo; headless launch with bag topics (/livox/imu/async) and mean_acc_norm=1; online_refine_time 20->10 s so refinement finishes within 38 s bag; wget instead of curl (not in image)
image_size: 3.26 GB (demo), 3.08 GB (upstream)
build_minutes: 20
work_minutes: 60
date: "2026-12-04"
---

## Summary

LI-Init (target-free LiDAR-IMU temporal + extrinsic calibration, gravity and bias initialization, followed by FAST-LIO2 refinement) builds unchanged in the upstream `ros:melodic` Docker environment. A thin demo layer builds the catkin package and runs a headless demo on the authors' own temporal-calibration bags. The paper's main claim holds: on bags where the IMU was delayed by 500 ms and 100 ms, LI-Init estimates time lags of -0.5015 s and -0.1015 s, and an extrinsic rotation within 0.8 deg of identity (the bags use the Avia built-in IMU, so identity is the expected answer). CPU only.

## Repository

- ROS 1 catkin package `lidar_imu_init`, one executable `li_init` (`src/laserMapping.cpp` plus `include/LI_init/LI_init.cpp` for the initialization, ikd-Tree, preprocess for each LiDAR type). Launch/config files for Avia, Horizon, Mid360, Velodyne, Ouster, Hesai, Robosense.
- Dependencies: PCL, Eigen, ceres 2.0.0, livox_ros_driver (CustomMsg), Python headers (matplotlibcpp; the plotting function is never called).
- Upstream `docker/Dockerfile` (contributed): ros:melodic + deps + ceres 2.0.0 from source + livox_ros_driver v2.6.0 workspace in `/home/catkin_ws`. The repo is expected to be bind-mounted, so the Dockerfile does not build it.
- Results go to `result/Initialization_result.txt` in the source dir (`ROOT_DIR` is compiled in). The repo ships an old result file. The demo deletes it inside the container before running, so only results from the current run are read.
- Test data: Google Drive folder with `Temporal Calibration/avia_{50,100,500}ms_indoor.bag`, `mid360_{50,100,500}ms_delay.bag` (190-350 MB) and `Extrinsic Calibration/avia_apartment.bag` (550 MB), `Hesai_apartment.bag` (4.5 GB).

## Steps

1. Built upstream `docker/Dockerfile` as-is (`osrr/hku-mars__lidar_imu_init:upstream`). It worked: apt (bionic still served), pip matplotlib (py2), ceres 2.0.0 (-j2, most of the ~20 min), livox_ros_driver v2.6.0 (clones Livox-SDK from GitHub at build time). No fixes needed.
2. Listed the Drive folder with gdown and checked sizes with ranged requests. Downloaded `avia_100ms_indoor`, `avia_500ms_indoor`, `mid360_500ms_delay`. `rosbag info` gave `ERROR bag unindexed ... Run rosbag reindex`. After `rosbag reindex`, the bags are 37.7 s long and contain `/livox/lidar` (livox_ros_driver/CustomMsg, 378 msgs) and `/livox/imu/async` (sensor_msgs/Imu, ~7.6k msgs). The "mid360" bag also starts in Dec 2021 with the same layout, so it looks like the same Avia setup.
3. `docker/Dockerfile.demo`: FROM the upstream image, COPY the repo into `/home/catkin_ws/src/LiDAR_IMU_Init`, `catkin_make` (compiled cleanly, only C++14 warnings).
4. `docker/demo/li_init_demo.launch`: same as `livox_avia.launch` but without RViz, with `imu_topic=/livox/imu/async` and `mean_acc_norm=1` (built-in Livox IMU reports g units). `avia.yaml` defaults to an external `/wit/imu` with 9.805.
5. `docker/demo/run_demo.sh`: fetch the bag, reindex it, start roscore on port 11355, launch, run `rosbag play`, send SIGINT, parse the results, then print PASS/FAIL.
6. First run, with the yaml's 20 s refinement: initialization result -0.50176 s, but the bag ended before refinement finished (`[WARN]: Online refinement not finished yet.`). Set `online_refine_time:=10` as the demo default. Refinement then completes and the "Refinement result" block is written.
7. The fresh-volume run failed at download because `curl` is not in the image. Switched to `wget`. After that, the full fresh run (download + reindex + demo) passed.
8. Extra check with `DEMO_BAG=avia_100ms_indoor` also passed.

## Result

Fresh run (download into an empty volume), `avia_500ms_indoor`:
```
[Init Result] Rotation LiDAR to IMU    = -0.747253 -0.114184  0.797266 deg
[Init Result] Translation LiDAR to IMU = -0.036293  0.035937 -0.035122 m
[Init Result] Time Lag IMU to LiDAR    = -0.50145472 s
[Init Result] Bias of Gyroscope        =  0.004702 -0.000088  0.000934 rad/s
[Init Result] Gravity in World Frame   =  0.808755  0.083641 -9.776248 m/s^2
[Final Result] Rotation LiDAR to IMU    = -2.237358  4.077825  0.343623 deg
[Final Result] Translation LiDAR to IMU = -0.024221  0.032971  0.000877 m
[Final Result] Time Lag IMU to LiDAR    = -0.50145472 s
[demo] bag=avia_500ms_indoor injected_delay=500ms estimated_time_lag=-0.50145472s init_written=1 refinement_written=1
[demo] initialization rotation LiDAR->IMU (deg) = -0.747253 -0.114184  0.797266 (tolerance 3.0 deg vs identity)
[demo] RESULT: PASS
```
`avia_100ms_indoor`:
```
[Init Result] Time Lag IMU to LiDAR    = -0.10149039 s
[Final Result] Rotation LiDAR to IMU    = -0.759619 -0.243295  0.337463 deg
[demo] RESULT: PASS
```
Each run takes about 47 s plus the download.

## How to reproduce

```bash
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/hku-mars__LiDAR_IMU_Init.git
cd hku-mars__LiDAR_IMU_Init
docker build --progress=plain -t osrr/hku-mars__lidar_imu_init:upstream docker/
docker build --progress=plain -f docker/Dockerfile.demo -t osrr/hku-mars__lidar_imu_init:demo .
docker run --rm --name osrr_liinit -v $PWD/bags:/data osrr/hku-mars__lidar_imu_init:demo
# other bags: -e DEMO_BAG=avia_100ms_indoor | avia_50ms_indoor | mid360_{50,100,500}ms_delay
```


## Limitations / notes

- The time lag is reported as negative (IMU relative to LiDAR). The check compares |lag| against the injected delay.
- The time lag and the initial extrinsic are accurate. After the 10 s FAST-LIO refinement, the rotation on the 500 ms bag drifted to about 4 deg, while on the 100 ms bag it stayed below 0.8 deg. The final rotation is therefore printed but not checked. The authors suggest 15-30 s of refinement, which these 38 s bags cannot provide after initialization.
- Only the temporal-calibration bags were run. The extrinsic `avia_apartment` (550 MB) and `Hesai_apartment` (4.5 GB) bags were not tried; Hesai is over the size budget.
- The published bags are unindexed (`avia_100ms_indoor.bag` also looks truncated: its index_pos points past EOF). `rosbag reindex` recovers them.
- Data comes from Google Drive. If the Drive links are rate-limited, the demo download fails; mount a folder that already holds the bags at `/data`.
- RViz is disabled. A GUI run is possible with the upstream launch files and X11 forwarding.
