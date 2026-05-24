# AGENTS.md — ws-rm/src

RoboMaster onboard software: auto-aim (infantry/hero) and autonomous sentry.

## Scope

| Subsystem       | Packages                                                                                                                                                                                                                          |
| --------------- | --------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| Auto-aim        | `rm_armor_finder`, `rm_armor_processor`, `rm_buff`, `buff_tracker`, `buff_calculator`, `rm_serial_port`, `rm_aim_launch`                                                                                                          |
| Sentry autonomy | `rm_sentry_ai`, `rm_nav2_bringup`, `rm_nav2_plugins`, `terrain_analysis`, `terrain_analysis_ext`, `ifr_pointcloud_to_laserscan`, `loam_interface`, `rm_localizer`, `localizer_interface`, `pcd_laser_to_foot`, `rm_sentry_launch` |
| Shared          | `rm_interface`, `rm_referee_interface`, `rm_common`, `rm_gimbal_description`, `rm_fake_referee`                                                                                                                                   |

## Build

```bash
cd ws-rm/src
./build.bash              # all packages
./build.bash --aim        # only up to rm_aim_launch topologically (--pEnd rm_aim_launch)
./build.bash --sentry     # all (same as no flag)
```

**Important:** `--aim` skips sentry packages (`rm_sentry_ai`, Nav2, terrain, etc.). Use it for quick vision iteration.
If you change `rm_interface`, `rm_referee_interface`, or `rm_common`, rebuild all downstream.

## Critical Conventions

### Launch Config Pattern

Every launch file expects **two YAMLs**:

- `default.yaml` (committed)
- `local.yaml` (`.gitignore`d; must exist, can be empty)

```python
params_file_1 = .../default.yaml
params_file_2 = .../local.yaml   # assert exists; create empty file if missing
```

### Components & Zero-Copy

- All major nodes are `rclcpp_components` plugins inside `ComposableNodeContainer`.
- Register new nodes with `rclcpp_components_register_node()` in CMakeLists.

### Serial Port Dual Mode

`rm_serial_port` builds two executables:

- `rm_serial_port_motor` — gimbal-only (infantry/hero)
- `rm_serial_port_sentry` — chassis + gimbal + referee (sentry)
  Serial packets: `IMU_Data`/`IMU_Test` (`0x5C`), `MotorControl` (`0x5B`), `FullControl` (`0x5A`). CRC8.

### Behavior Tree (Sentry)

- BehaviorTree.CPP **v3** (not v4).
- Groot2 monitor port: `1667`.
- BT XML root: `rm_sentry_ai/trees/root.xml`.

### Header Include Guards

Strict macro format; `tools/file_header.py` rewrites guards in place:

```cpp
#ifndef IFR_ROS2_CV__PACKAGE_RM_ARMOR_FINDER__DETECTOR__HPP
```

### Build Quirks

| Package                                     | Quirk                                        |
| ------------------------------------------- | -------------------------------------------- |
| `buff_tracker`                              | CUDA `sm_72` (Jetson) required               |
| `buff_calculator`                           | Ceres required                               |
| `rm_localizer`                              | **Hardcodes Release** — ignores `--DEBUG`    |
| `terrain_analysis` / `terrain_analysis_ext` | C++14, plain `add_executable`                |
| `rm_armor_finder`                           | `USE_MLP OFF` (LibTorch disabled by default) |

Release flags `-O3 -flto -march=native` hardcoded in many CMakeLists.

### Camera Driver Switching

`rm_aim_launch/launch/auto_aim.launch.py` switches cameras by commenting/uncommenting `ComposableNode` blocks (currently HikVision active; Daheng commented out).

### Models

`rm_armor_finder/model/`: `model-ifr/` (custom `.ifr_model`), `model-test/` (ONNX + labels). Do not commit large models.

### Sentry Launch

`rm_sentry_launch/launch/sentry.launch.py` starts Livox + IMU + FAST-LIO + Nav2 + terrain + pc2scan. Any node crash kills all others (`OnProcessExit` → `Shutdown()`). `localizer` commented out.

### URDF

`rm_gimbal_description/urdf/` has per-robot xacro files. Optical frames: `rpy="${-pi/2} 0 ${-pi/2}"`. Gimbal joints are `floating`.

## Topic Prefixes

| Prefix           | Purpose                   |
| ---------------- | ------------------------- |
| `/rm/finder/*`   | Armor detection           |
| `/rm/tracker/*`  | Tracking                  |
| `/rm/ai/*`       | Sentry decisions          |
| `/serial/*`      | Serial I/O                |
| `/image_bayer/*` | Camera input (from ws-cv) |
| `/livox/*`       | LiDAR                     |

## Key Messages

- **rm_interface:** `RmArmor`, `RmArmors`, `RmTarget`, `RmTrackerInfo`, `SerialControl`, `SerialImuData`, ...
- **rm_referee_interface:** `GameStatus`, `GameRobotHP`, `BulletRemaining`, `ShootData`, ...

## Tests

- CMake `BUILD_TESTING` blocks are commented out (no gtests).
- Active "tests" are launch files: `rm_armor_finder/launch/mlp_test.launch.py`, `buff_calculator/launch/test.launch.py`, `rm_serial_port/launch/test.py`.

## Agent Rules

- Use `./build.bash --aim` for vision-only iteration.
- Create `local.yaml` alongside `default.yaml` in new launch configs.
- All runtime logic is C++; Python only for launch files.
- WSL: see `wsl.md`.
