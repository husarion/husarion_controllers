# husarion_controllers

[ros2_control](https://control.ros.org) controllers used on Husarion robots:

- [`husarion_mecanum_drive_controller`](husarion_mecanum_drive_controller): drive controller for mecanum-wheeled robots (velocity commands → wheel commands, odometry).
- [`twist_mux_controller`](twist_mux_controller/README.md): picks the highest-priority velocity command from several topics and forwards it to the drive controller.
- [`low_pass_filter`](low_pass_filter/README.md): smooths noisy state interfaces (e.g. IMU) for other controllers.

| ROS 2 distro | Supported |
| ------------ | --------- |
| Lyrical      | ✅ |
| Jazzy        | ✅ |
| Humble       | ❌ last supported: [`humble`](https://github.com/husarion/husarion_controllers/tree/humble) tag (`mecanum_drive_controller` only) |
