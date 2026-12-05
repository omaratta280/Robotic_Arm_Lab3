# Lab 3 — Autonomous Robotic Arm: Pick and Place

Robotics | Mechatronics Engineering | Alexandria University

## Overview

This project extends the Lab 2 robotic arm to autonomous pick-and-place using ROS 2 actions, forward kinematics (FK), inverse kinematics (IK) and a four-state execution sequence. It also includes a mathematical Denavit–Hartenberg (DH) derivation and MoveIt 2 motion planning as bonus features.

**Platform:** Ubuntu 22.04, ROS 2 Humble, Gazebo Fortress, RViz2, Python 3, Arduino Uno.

## System architecture

```text
Action client: /pick_and_place
              |
    Pick-and-place action server
       |           |          ^
    FK / IK    MoveIt 2       | /joint_states (feedback)
               (bonus)       |
       |           |          |
  Arm trajectory controller in Gazebo
       |                      |
       |                  RViz2 / TF
       |
  Serial bridge -> Arduino Uno -> Four arm servos

  Gripper controller -> Simulated gripper and payload
```

The analytical mode generates joint trajectories from Cartesian targets. The optional MoveIt 2 mode plans and executes collision-aware trajectories. The serial bridge follows controller setpoints, so both modes can command the same four physical arm servos. Physical joint position is not measured; gripper and payload verification are simulated.

## Repository structure

```text
src/
  arm_description/     URDF/Xacro and RViz configuration
  arm_simulation/      Gazebo world and ROS 2 controllers
  arm_interfaces/      PickAndPlace action definition
  arm_autonomy/        FK, IK, action server and main launch
  arm_hardware/        Serial bridge and servo calibration
  arm_moveit_config/   MoveIt 2 configuration (bonus)
firmware/
  arm_servo_firmware/   Arduino four-servo firmware
README.md
```

Include the DH/IK derivation in `docs/` or as a PDF in the repository root. Additional documentation and hardware illustrations are optional. The project does not require a separate `tools/` folder for its normal build or launch.

## Robot dimensions

| Component | Length |
|---|---:|
| Base | 7.1 cm |
| L1 | 10 cm |
| L2 | 12.8 cm |
| L3 | 7 cm |
| End effector | 11 cm |

Joint1 rotates around Z; joints 2–4 rotate around Y. The zero-pose tool tip is at (0.308, 0, 0.171) m. The four revolute joints control the arm. A separate simulated prismatic joint controls the gripper opening.

## Installation and build

Install ROS 2 Humble first, then install the required dependencies:

```bash
sudo apt update
sudo apt install -y ros-humble-desktop ros-dev-tools ros-humble-xacro \
  ros-humble-ros-gz ros-humble-gz-ros2-control \
  ros-humble-ros2-control ros-humble-ros2-controllers \
  ros-humble-joint-state-publisher-gui python3-serial \
  ros-humble-moveit
```

Stop any Lab 2 launch. Place the repository contents in `~/robotic_arm_ws2` with `src/` directly inside the workspace. Open a fresh terminal to avoid mixing overlays.

```bash
cd ~/robotic_arm_ws2
source /opt/ros/humble/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
```

If rosdep has not been initialized, use `sudo rosdep init` and `rosdep update` first.

## Basic demonstration — analytical IK

### Terminal 1: launch simulation

```bash
cd ~/robotic_arm_ws2
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=42
export LIBGL_ALWAYS_SOFTWARE=1
ros2 launch arm_autonomy lab3.launch.py use_moveit:=false hardware:=false verify_object:=true gripper_closed_m:=0.01
```

### Terminal 2: send the goal

Wait for `READY: /pick_and_place can accept a goal` before sending this command.

```bash
source /opt/ros/humble/setup.bash
source ~/robotic_arm_ws2/install/setup.bash
export ROS_DOMAIN_ID=42
ros2 action send_goal /pick_and_place arm_interfaces/action/PickAndPlace \
  "{pick_pose: {position: {x: 0.1, y: 0.0, z: 0.2}, orientation: {w: 1.0}}, drop_pose: {position: {x: 0.2, y: 0.1, z: 0.05}, orientation: {w: 1.0}}}" --feedback
```

The coordinates are expressed in metres relative to the base frame. The goal uses position targets; orientation is not imposed as a full independent constraint by the analytical solver.

## ROS 2 action interface

`arm_interfaces/action/PickAndPlace.action` defines:

```text
geometry_msgs/Pose pick_pose
geometry_msgs/Pose drop_pose
---
bool success
---
int32 distance
int8 status
```

| Status | State | Operation |
|---:|---|---|
| 0 | Move to pick | Compute IK and move to the pickup position |
| 1 | Grip | Close the simulated gripper and attach the payload |
| 2 | Move to drop | Transport the payload to the destination |
| 3 | Release | Open the gripper, detach and verify release |

Distance feedback is expressed in millimetres and computed from the FK position using `/joint_states`. Object verification is enabled for the demonstration; success is returned after the required checks. The simulated grasp uses a detachable joint, rather than proving real friction-based grasping.

## Kinematics — DH and IK bonus

The FK model uses homogeneous transformations with DH parameters to compute the tool position. The DH chain has a shoulder height of 0.171 m, two arm segments of 0.128 m and 0.070 m, and a final tool offset of 0.110 m. The geometric IK solver obtains base yaw from the target XY coordinates and solves the planar arm using the law of cosines. Candidate solutions are evaluated against joint limits and collision constraints. The complete DH/IK derivation accompanies the project separately.

## MoveIt 2 — motion planning bonus

The `arm_moveit_config` package includes the SRDF planning groups, kinematics configuration, joint limits, OMPL planner configuration and trajectory execution settings. MoveIt plans collision-aware arm trajectories and uses the same simulated controllers.

Stop the basic simulation first. The launch below starts Gazebo headless to avoid graphics-related startup problems encountered during development.

### Terminal 1: launch MoveIt 2

```bash
cd ~/robotic_arm_ws2
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=42
export IGN_PARTITION=lab3_moveit_$(date +%s)
ros2 launch arm_autonomy lab3.launch.py use_moveit:=true hardware:=false \
  verify_object:=true gripper_closed_m:=0.01 gazebo_gui:=false rviz:=false &
```

After the controller and action server report readiness, open the displays from the **same terminal**, preserving `IGN_PARTITION`:

```bash
LIBGL_ALWAYS_SOFTWARE=1 ign gazebo -g &
ros2 run rviz2 rviz2 -d "$(ros2 pkg prefix arm_description)/share/arm_description/rviz/arm.rviz" \
  --ros-args -p use_sim_time:=true
```

### Terminal 2: send the action goal

Use the same Terminal 2 action command from the analytical demonstration. Restart the simulation between independent payload demonstrations. Stop the previous launch and any display processes before switching modes.

These launch examples assume the latest runtime fixes are present in the workspace. The original unpatched archive may not expose the `gripper_closed_m` setting; check `ros2 launch arm_autonomy lab3.launch.py --show-args` and ensure the corrected launch forwards the setting to the action server.

## Physical Arduino operation

For either launch mode, replace `hardware:=false` with `hardware:=true dry_run:=false port:=/dev/ttyACM0` after uploading and calibrating the Lab 3 firmware. The action command is unchanged. To inspect serial commands without a physical board, use `hardware:=true dry_run:=true` instead.

Upload `firmware/arm_servo_firmware/arm_servo_firmware.ino` using Arduino IDE with Arduino Uno selected. Use four standard 180-degree positional servos.

| Joint | Function | Signal pin | Home angle | ROS joint range |
|---|---|---|---:|---|
| joint1 | Base | D9 | 90° | -80° to +80° |
| joint2 | Shoulder | D10 | 90° | -80° to +80° |
| joint3 | Elbow | D11 | 30° | -20° to +140° |
| joint4 | Wrist | D12 | 30° | -20° to +140° |

Lab 3's elbow and wrist home offsets differ from Lab 2. Mount and calibrate the servo horns accordingly. Verify each servo's direction and safe travel before commanding the full arm. Use an external supply rated for the servos' voltage and combined peak current, with common ground between the supply and Arduino. Do not power servos from Arduino's 5V pin. Close the Arduino Serial Monitor before running ROS. If needed, add your user to `dialout` and log out and back in.

**Communication:** USB serial, 115200 baud, four comma-separated integer angles with a newline, ordered D9/D10/D11/D12. Home command: `90,90,30,30\n`. The nominal software travel is 10° to 170°. Calibration is defined in `src/arm_hardware/config/bridge.yaml` and should match the firmware.

## Verification and limitations

```bash
ros2 control list_controllers
ros2 action list
ros2 topic echo /joint_states --once
```

Use a sourced terminal in the same ROS domain as the launch. Expected active controllers are `joint_state_broadcaster`, `arm_controller` and `gripper_controller`. A successful action returns `success: true` and status `SUCCEEDED`.

Basic and MoveIt 2 pick-and-place simulation cycles have succeeded on the development computer after runtime fixes. The latest geometry-only appearance changes and physical four-servo operation require separate verification. The real Arduino controls the four arm joints, not the simulated gripper; complete physical object handling is therefore not claimed.
