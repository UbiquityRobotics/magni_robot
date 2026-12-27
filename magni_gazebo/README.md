# `magni_gazebo`

Gazebo Harmonic (`gz-sim`) simulation harness for Ubiquity Robotics Magni platforms on ROS 2 Jazzy.

## Launch

```bash
# Magni Gen 6 Mini (default)
ros2 launch magni_gazebo sim.launch.py robot_type:=gen_6_mini

# Other variants: gen_6_midi, gen_6_microtractor, gen_5_silver
ros2 launch magni_gazebo sim.launch.py robot_type:=gen_6_midi world:=two_rooms_hallway.sdf
```

## Notes
- `diff_drive_controller` handles `cmd_vel_timeout` natively (`0.2 s`) and publishes `/odom`, `/tf`, and `/joint_states` directly via `gz_ros2_control`.
- `config/gz_bridge.yaml` bridges `/clock`, `/scan`, `/camera/image_raw`, `/camera/camera_info`, `/gnss/fix`, and `/gnss/imu`.
