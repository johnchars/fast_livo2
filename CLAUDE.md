# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Project

ROS2 Humble port of HKU MARS Lab's FAST-LIVO2 (LiDAR-Inertial-Visual Odometry). ROS package name is `fast_livo`; executable is `fastlivo_mapping`. Working branch is `humble`; PR base is `main`.

## Workspace assumption

CMakeLists.txt links vikit via hard-coded relative paths:

```
${CMAKE_SOURCE_DIR}/../../install/vikit_common/lib/libvikit_common.so
${CMAKE_SOURCE_DIR}/../../install/vikit_ros/lib/libvikit_ros.so
```

This assumes the layout `<ws>/src/fast_livo2/` with `<ws>/install/vikit_{common,ros}/` already built. Building this package without first building `vikit_common` and `vikit_ros` (from `Rhymer-Lcy/rpg_vikit_ros2_fisheye`) into the same colcon workspace will fail at link time. `livox_ros_driver2` must also be in the workspace.

## Common commands

Run from the colcon workspace root (the directory containing `src/fast_livo2`, e.g. `~/workspace/slam_ws`):

```bash
# build only this package (deps must already be built)
colcon build --packages-select fast_livo --symlink-install

# build with deps in topological order
colcon build --packages-up-to fast_livo --symlink-install

# always source after build
source install/setup.bash
```

Launch (each launch file pins a specific `<dataset>.yaml` + `camera_<dataset>.yaml` pair from `config/`):

```bash
ros2 launch fast_livo mapping_aviz.launch.py            use_rviz:=True use_sim_time:=True   # Avia + pinhole
ros2 launch fast_livo mapping_aviz_metacamedu.launch.py use_rviz:=True use_sim_time:=True   # MID360 + fisheye
ros2 launch fast_livo mapping_ouster_ntu.launch.py                                          # NTU_VIRAL (Ouster)
ros2 launch fast_livo mapping_avia_marslvig.launch.py                                       # MARS-LVIG
ros2 launch fast_livo real_mapping.launch.py                                                # mid360.yaml (real device)
ros2 launch fast_livo sim_mapping.launch.py             use_sim_time:=True                  # sim_mid360.yaml
```

There is no test suite. Code style is enforced by `.clang-format` (Google base, 2-space indent, 120-col).

## Architecture

Single-node pipeline. `src/main.cpp` creates one `LIVMapper` and calls `mapper.run(nh)`, which is a busy loop that drains sensor buffers and drives the EKF.

```
sensor topics  →  LIVMapper callbacks (lock mtx_buffer)
                      ↓
            sync_packages(LidarMeasures)         // align LiDAR sweep + IMU + image by time
                      ↓
            [first-frame init / gravityAlignment]
                      ↓
            stateEstimationAndMapping
              ├── handleVIO()   →  VIOManager (vio.cpp)         photometric direct EKF on patches
              └── handleLIO()   →  VoxelMapManager (voxel_map.cpp) plane-based EKF on voxel map
                      ↓
            publish odom / path / cloud / image; optional pcd_save / colmap_output
```

Source layers are split into separate static libs in CMakeLists.txt:

- `pre` — `preprocess.cpp` — per-LiDAR-type preprocessing (Avia / Velo16 / Ouster64 / L515 / XT32 / Pandar128 / MID360, enum in `common_lib.h`).
- `imu_proc` — `IMU_Processing.cpp` — IMU forward propagation and undistortion.
- `lio` — `voxel_map.cpp` (+ `utils`) — adaptive voxel/octree map and LiDAR residuals.
- `vio` — `vio.cpp` + `frame.cpp` + `visual_point.cpp` — sparse direct visual update; uses vikit camera models including the fisheye-extended `equidistant_camera` from the forked vikit.
- `laser_mapping` — `LIVMapper.cpp` — top-level orchestration, ROS plumbing, EKF state machine.

Cross-cutting state lives in `include/common_lib.h`: `DIM_STATE = 19`, `enum SLAM_MODE { ONLY_LO, ONLY_LIO, LIVO }`, `enum EKF_STATE { WAIT, VIO, LIO, LO }`, `LidarMeasureGroup`, `StatesGroup`.

A second IMU-rate odom can be published from a timer callback (`imu_prop_callback`) when `uav.imu_rate_odom: true`; this path uses its own propagation buffer protected by `mtx_buffer_imu_prop` and is decoupled from the main EKF cadence.

## Configuration

Each run needs **two** YAMLs merged as ROS params (the launch files load them as `parameters=[lidar_yaml, camera_yaml]`):

1. A LiDAR/IMU/system yaml (`avia.yaml`, `mid360.yaml`, `MARS_LVIG.yaml`, `NTU_VIRAL.yaml`, `sim_mid360.yaml`, ...). Contains `common.{img/lid/imu}_topic`, `extrin_calib`, `time_offset`, `preprocess.lidar_type` (matches the `LID_TYPE` enum), `vio`, `imu`, `lio`, `local_map`, `publish`, `pcd_save`.
2. A camera yaml (`camera_pinhole.yaml`, `camera_metacamedu.yaml`, `camera_NTU_VIRAL.yaml`, `camera_MARS_LVIG.yaml`). Consumed by vikit's `camera_loader`.

When pairing a new dataset, copy an existing launch file and swap both yaml names.

## Image input

Launch files always start an `image_transport republish` node that converts `compressed → raw` on the same topic name (in/out both `/left_camera/image` by default). Rosbags with raw `Image` will work; bags with only `CompressedImage` are also handled this way. `LIVMapper` itself also has a JPEG decode path (`jpeg_callback` / `sub_img_compressed`).

## Rosbag note (ROS1 → ROS2)

After `rosbags-convert`, edit `metadata.yaml` and rewrite the LiDAR topic message type from `livox_ros_driver/msg/CustomMsg` to `livox_ros_driver2/msg/CustomMsg` — this repo uses driver2 only.

## Build flags worth knowing

- Default `CMAKE_BUILD_TYPE` is forced to `Release` in CMakeLists.
- x86 gets `-O3 -march=native -mtune=native -funroll-loops`; aarch64/arm gets `-O3 -mcpu=native -mtune=native -ffast-math` and `-DARM_ARCH`.
- OpenMP thread count is capped: `MP_PROC_NUM = min(N, 4)`.
- `mimalloc` is linked into `fastlivo_mapping` if found (silently skipped otherwise).
- `ROOT_DIR` is baked in as the source directory; debug logs go to `Log/` under it (`DEBUG_FILE_DIR(name)`).

## Known issues (from `todo.md`)

- Intermittent crashes (cause unknown).
- Mapping misalignment / projection errors in simulation.
- Output pose oscillation that scales with motion speed.
- Inconsistent / noisy logging.

Treat these as live bugs; if a change touches the EKF update, sync logic, or publishing path, weigh it against these symptoms.
