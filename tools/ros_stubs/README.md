Minimal stand-ins for `rclpy` (including actions), a few message packages and the
generated `arm_interfaces` action. They are used ONLY by the tests in `tools/`, so the
action server and the serial bridge can be exercised on a machine without ROS 2.
They implement just enough API for those tests. With ROS 2 Humble sourced, the real
packages are used by `colcon build` / `ros2 run`; these files are never installed.
