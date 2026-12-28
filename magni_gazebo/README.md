# `magni_gazebo`

Gazebo Harmonic (`gz-sim`) simulation harness for Ubiquity Robotics Magni platforms on ROS 2 Jazzy.

## Launch

```bash
# Magni Gen 6 Mini (default)
ros2 launch magni_gazebo sim.launch.py robot_type:=gen_6_mini

# Other variants: gen_6_midi, gen_6_microtractor, gen_5_silver
ros2 launch magni_gazebo sim.launch.py robot_type:=gen_6_midi world:=two_rooms_hallway.sdf
```

## Teleop

`diff_drive_controller` on ROS 2 Jazzy expects `geometry_msgs/msg/TwistStamped` on `/cmd_vel`:

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p stamped:=true
```

## Notes
- `diff_drive_controller` handles `cmd_vel_timeout` natively (`0.2 s`), publishes odometry on `/diffbot_base_controller/odom`, and broadcasts `odom -> base_footprint` on `/tf` (with `/joint_states` published via `gz_ros2_control`).
- `config/gz_bridge.yaml` bridges `/clock`, `/scan`, `/camera/image_raw`, `/camera/camera_info`, `/gnss/fix`, and `/gnss/imu`.
