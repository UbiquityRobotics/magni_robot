# Ubiquity Robotics `magni_robot` (ROS 2 Jazzy)

Minimal 2-package repository providing the single source of truth for Magni robot geometry, TF frames, sensor extrinsics, and Gazebo Harmonic simulation.

> Physical robot hardware bringup, `/etc/ubiquity/robot.yaml`, and systemd services live in [`UbiquityRobotics/robot_bringup`](https://github.com/UbiquityRobotics/robot_bringup).

## Packages

| Package | Role | Deployed To |
| :--- | :--- | :--- |
| **`magni_description`** | Flat, self-contained URDF/Xacro variants (`gen_6_mini`, `gen_6_midi`, `gen_6_microtractor`, `gen_5_silver`), thin sensor/extrinsics macros, stock extrinsics YAMLs, meshes, RViz display launcher, and contract tests. Zero GUI or Gazebo runtime dependencies. | Production robots (`ros-jazzy-magni-description_*_all.deb`) and desktops |
| **`magni_gazebo`** | Gazebo Harmonic (`gz-sim`) simulation launcher, worlds, `ros_gz_bridge` config, `diff_drive_controller` configs, and ArUco fiducial world assets. | Desktop / CI simulation only |

## Quickstart

### Build & Run Contract Tests

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select magni_description magni_gazebo
source install/setup.bash
colcon test --packages-select magni_description --event-handlers console_direct+
colcon test-result --verbose
```

### Visualize a Robot in RViz2

```bash
ros2 launch magni_description display.launch.py robot_type:=gen_6_mini
```

### Launch Gazebo Harmonic Simulation

```bash
ros2 launch magni_gazebo sim.launch.py robot_type:=gen_6_mini
```

## Sensor Extrinsics & `/tf_static` Ownership

`magni_description` (`robot_state_publisher`) is the sole writer of `/robot_description` and `/tf_static`. Sensor mounts are loaded from optional YAML overrides (`lidar_extrinsics_file`, `camera_extrinsics_file`, `gps_extrinsics_file`) via `urdf/extrinsics/extrinsics_helpers.xacro`, with variant defaults as fallback.
