# `magni_description`

Single source of truth for Ubiquity Robotics Magni URDF/Xacro models, calibrated sensor extrinsics, `/tf_static` frames, and visual meshes on ROS 2 Jazzy.

## Structure

- `urdf/robots/` — Flat, self-contained variant URDFs (`gen_6_mini`, `gen_6_midi`, `gen_6_microtractor`, `gen_5_silver`) using analytical collision primitives and analytical inertia macros (`urdf/inertial.xacro`).
- `urdf/sensors/` — Thin sensor macros (`ld19_lidar`, `ur_c1_lidar`, `ur50_lidar`, `raspi_camera`, `gps_antenna`, `sonar_hc-sr04`) with Gazebo Harmonic `<gazebo>` plugins strictly gated behind `simulate:=true`.
- `urdf/extrinsics/` — `extrinsics_helpers.xacro` (YAML overrides + Gen 6 `camera_link -> camera_optical_frame -> raspicam_sensor` chain) and stock YAML presets.
- `launch/magni_description.launch.py` — Canonical `robot_state_publisher` launcher (default `use_sim_time:=false`).
- `launch/robot_description.launch.py` — Simulation compatibility wrapper forwarding all arguments (default `use_sim_time:=true`).
- `launch/display.launch.py` — RViz2 + `joint_state_publisher_gui` visualizer (`use_sim_time:=false`).
- `hooks/magni_description.dsv.in` — Exports `share/` to `GZ_SIM_RESOURCE_PATH` automatically.
- `test/test_urdf_contracts.py` — Automated `xacro`, `check_urdf`, inertia, extrinsics, and `gz sdf -p` test suite.
