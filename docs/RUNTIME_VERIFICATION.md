# Lab 3 — runtime compatibility revision

## Source and evidence
Starting point: `robotic_arm_ws2_lab3_final_reviewed.zip`; Lab 2 visual reference: `robotic_arm_project_final(1).zip`. Original assignment PDF requires 7.1, 10, 12.8, 7 and 11 cm. The student's native diagnostic showed all three controllers active, a live /clock and /joint_states, MoveIt active, and the action goal rejected. It did not include the specific server rejection reason, so the exact runtime cause cannot be established from that log alone.

## Changes
| File | Correction |
|---|---|
| `src/arm_description/urdf/arm.urdf.xacro` | Original Lab 2 jaw width and symmetric open shape; open initial state; no changes to mandatory link lengths or arm axes. |
| `src/arm_autonomy/arm_autonomy/kinematics.py` | Update collision geometry to match jaws; reject rank-deficient position-IK endpoints. |
| `src/arm_hardware/arm_hardware/serial_bridge.py` | Current Humble controller_state/reference plus legacy state/desired fallback; compatible subscriber QoS; duplicate/out-of-order protection; no bypass of hardware safety. |
| `src/arm_autonomy/arm_autonomy/pick_and_place_server.py` | Compatible joint/pose subscriber QoS, named Gazebo pose fallback, readiness messages, actual-pose RViz marker and pick/drop markers. |
| `src/arm_autonomy/launch/lab3.launch.py` | A missing dry-run bridge handshake no longer prevents simulation-only motion; real Arduino handshake is still mandatory. |
| `src/arm_simulation/launch/sim.launch.py` | Bridge Fortress SceneBroadcaster named pose vector. |
| `src/arm_description/rviz/arm.rviz` | Display cube and pick/drop targets. |
| `src/arm_autonomy/package.xml`, `src/arm_simulation/package.xml` | Declare TF message and visualization dependencies. |
| `tools/test_bridge_e2e.py`, `tools/test_server_state_machine.py`, `tools/ros_stubs/` | Six added regressions and supporting stubs. |
| `README.md`, `docs/CHANGELOG.md` | Updated run commands and limitations. |

## Actual testing
Command: `python -m pytest -q src/arm_autonomy/test src/arm_hardware/test tools`
Final result: **118 passed, 1 skipped in 55.15 seconds**. Previous intermediate run had Xacro mock-expansion errors after adding an optional macro parameter; corrected with explicit initial parameters and reran successfully. The skip is intentional for non-simulation URDF. Static checks: 53 Python files parsed, 9 XML-family files parsed, 7 YAML/RViz files parsed. The actual server's collision validator passed home-to-pick, pick-to-lift, lift-to-drop with updated geometry. The mocked full payload cycle exercises all four phases and attachment/release checks, but does not execute Gazebo physics. Existing tests use stubbed ROS messages, fake plant and serial data, a host-compiled firmware test and an offline Xacro subset. No native ROS 2, Fortress, MoveIt or Arduino toolchain/physical board was available. Thus no native colcon, actual grasp, physics motion, GUI rendering, real hardware or DDS compatibility claim is made. The attachment is simulated magnetic-style, not contact-based. Collision sampling is not a mathematical guarantee. DH/IK equations and tool frame unchanged; earlier PDF remains valid for the mathematical model, not a new native test certificate.

## References checked
- Humble JTC documentation: https://control.ros.org/humble/doc/ros2_controllers/joint_trajectory_controller/doc/userdoc.html
- Humble JTC source (legacy state/desired and current controller_state/reference): https://github.com/ros-controls/ros2_controllers/blob/humble/joint_trajectory_controller/src/joint_trajectory_controller.cpp
- Fortress detachable joint: https://gazebosim.org/api/gazebo/6/detachablejoints.html
- Humble bridge message types and named TFMessage mapping: https://github.com/gazebosim/ros_gz/tree/humble/ros_gz_bridge

## Ubuntu acceptance
Follow the first two command blocks of README. Wait for actual action-server READY, then send the example goal. Confirm visible cube lift, transport and release in Gazebo, actual red cube marker motion in RViz, and success=true. Repeat with MoveIt, then calibrated Arduino. Restart simulation between cycles. If rejected, obtain the specific READY/rejection log before changing settings; do not disable object verification as a substitute for a full demonstration.
