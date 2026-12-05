# Lab 3 — Project verification report

**Alexandria University | Mechatronics Engineering**  
**Workspace:** `robotic_arm_ws2` · ROS 2 Humble / Gazebo Fortress · 2 December 2026

## 1. Release status

The existing Claude-developed archive was extracted and modified in place, without rebuilding the project architecture. The final offline suite passed. This is a corrected source release for Ubuntu acceptance testing, not a certification of native simulation or physical hardware. ROS 2, Gazebo, Xacro, colcon, check_urdf and the Arduino toolchain were not installed in the review environment. No actual Gazebo payload transport, native MoveIt plan or real servo movement was observed here.

| Test stage | Passed | Failed | Skipped |
|---|---:|---:|---:|
| Original ZIP | 99 | 0 | 1 |
| Initial corrected project | 99 | 0 | 1 |
| First expanded regression run | 109 | 1 | 1 |
| Final expanded regression run | 110 | 0 | 1 |

The intermediate regression failure was a missing Python `math` import in the controller-state callback. It was corrected; the isolated test passed, then the full release run passed in 45.70 seconds. The skip is intentional: `use_sim=false` does not include ros2_control. The raw outputs, including the intermediate failure, are in `docs/offline_test_results.txt`.

## 2. Corrected defects

| Original problem | Implemented correction |
|---|---|
| DH tool position agreed, orientation differed | Separate DH and URDF FK; fixed tool transform Rx(+90°); position Jacobian and rank analysis. |
| Centerline-only collision tests | Oriented boxes for robot geometry, working plane, base, fixture and payload; sampled checks along each motion. |
| Gripper motion alone indicated grasp | Dynamic 12 mm cube (5 g), fixture and detachable joint; check measured pose during pickup lift, transport and release. Reject stationary/jammed gripper. |
| Concurrent goals, cancellation race | Atomic goal reservation, interruptible planning/IK, guarded publication, cancel/abort hold and attached-object lockout. |
| Arrival based only on tip distance | Require joint convergence, Cartesian error and settling from fresh feedback; controller readiness, motion timeouts and failure paths. |
| MoveIt scene failure ignored | Fail closed, explicit start state, scene includes fixture/plane and payload; sample-check normalized waypoints before dispatch. |
| Serial timing/interpolation mismatch | Integrated bridge follows actual JTC desired state; standalone position-only interpolation. Stale/reset/disconnect interlocks and exact READY/ACK checks. |
| Firmware accepted malformed input | Reject embedded NUL and conversion overflow; retain bounded output, pins, baud and protocol. |

## 3. Fixed technical configuration

Ubuntu 22.04; ROS 2 Humble; Gazebo Fortress (`ign gazebo`); RViz2; MoveIt 2 Humble. The existing `gz_ros2_control` support is retained, including position proportional gain 1.0, damping 0.2 and friction 0.0. The user's specific installed package build `0.7.21-1jammy.20261110.120209` cannot be loaded in this environment.

| Item | Verified source configuration |
|---|---|
| Base / L1 / L2 / L3 / tool | 0.071 / 0.100 / 0.128 / 0.070 / 0.110 m |
| Home tool point | (0.308, 0, 0.171) m |
| Pick point | (0.10, 0, 0.20) m |
| Drop point | (0.20, 0.10, 0.05) m |
| Servo pins | D9, D10, D11, D12 |
| Home servo angles | 90°, 90°, 30°, 30° |
| Serial | 115200 baud, four comma-separated integer angles and newline |
| Joint trajectory topic | `/arm_controller/joint_trajectory` |

Both example points solve analytically within the configured joint limits and sampled collision checks. Position-only IK preserves the assignment's optional-orientation convention. The extra 30 mm lift is an intermediate verification movement, not a change to either goal coordinate.

## 4. Test scope and evidence

| Verification | Result and scope |
|---|---|
| Python syntax compilation | Passed (`compileall` over src and tools). |
| XML and YAML source parsing | Passed; see raw log for counts. Not equivalent to Xacro expansion or URDF validation. |
| FK, IK, Jacobian, home and assignment targets | Passed offline numerical tests, including DH/URDF position and orientation-frame correction, rank and finite-difference checks. |
| Collision and intermediate path checking | Passed sampled geometric tests; not a mathematical guarantee. |
| Action, admission, cancellation, settling, jam and payload logic | Passed using ROS stubs/mock plant; not a live ROS action or Gazebo contact test. |
| Serial and interpolation | Passed offline math and host bridge tests; controller state simulated. |
| Firmware | Actual sketch compiled with g++ and host Arduino stubs; parser exercised; no Uno cross-compilation or electrical test. |
| MoveIt and launch files | Offline interface/configuration and mocked planning checks passed. No actual OMPL run or launch. |
| Xacro, check_urdf, colcon, Gazebo, Arduino IDE | Not executed: required native tooling/hardware unavailable. |

Command: `python -m pytest -q src/arm_autonomy/test src/arm_hardware/test tools`

## 5. Remaining limitations and design decisions

- Grasping uses the Fortress DetachableJoint system, not friction-based contact. A real dynamic cube starts near the tool point on a small fixture. The plugin and model pose bridge must work in the installed Fortress version (`initial_attach=false` needs a recent Fortress 6.x; on older builds the server's start-up detach releases the cube instead). The server aborts if measured movement cannot verify lift or release. The fixture and cube dimensions, mass and position were selected for this demonstration; the assignment did not prescribe them. Reset the simulation between trials.
- The oriented-box collision model and discretized checks include geometry and payload but cannot prove continuous-time collision avoidance. Position-only normalization makes interpolation consistent; it does not guarantee smooth acceleration or exact physical tracking. The finite approach-angle scan is not a complete IK search. Native OMPL and Gazebo must be tested.
- The Arduino drives four arm joints only. It has no measured servo-position feedback, physical gripper or E-stop circuitry. Integer-degree quantization, backlash, calibration and load affect accuracy. Firmware startup commands home. Support the arm, align horns, verify directions and use an external rated supply, common ground and a separate power cutoff. Stop/restart and realign after a clock reset, pause or communication loss. Do not run unattended.
- Readiness combines controller subscriptions, fresh feedback and bridge readiness; the user must also confirm active controller states on Ubuntu. The integrated bridge is armed by the main trajectory topic; do not assume arbitrary external MoveIt execution paths will arm it.

## 6. Ubuntu acceptance procedure

Stop Lab 2 and use fresh terminals. Do not overwrite the original `~/robotic_arm_ws`. If a previous `~/robotic_arm_ws2` exists, rename it before extracting.

```bash
cd ~
unzip ~/Downloads/robotic_arm_ws2_lab3_final.zip
cd ~/robotic_arm_ws2
source /opt/ros/humble/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
python3 -m pytest -q src/arm_autonomy/test src/arm_hardware/test tools
xacro src/arm_description/urdf/arm.urdf.xacro > /tmp/arm.urdf
check_urdf /tmp/arm.urdf
ros2 launch arm_autonomy lab3.launch.py hardware:=false
```

In another terminal, source Humble and the new workspace. Confirm all controllers active (`ros2 control list_controllers`) and only one `/joint_states` publisher (`ros2 topic info /joint_states -v`). Run the exact assignment goal:

```bash
ros2 action send_goal /pick_and_place arm_interfaces/action/PickAndPlace \
  '{pick_pose: {position: {x: 0.1, y: 0.0, z: 0.2}, orientation: {w: 1.0}}, drop_pose: {position: {x: 0.2, y: 0.1, z: 0.05}, orientation: {w: 1.0}}}' --feedback
```

Confirm statuses 0, 1, 2, 3 and visual cube lift, transport and release. Observe `/model/lab3_payload/pose` and `/arm_controller/state`. Success must not occur if the cube fails to move. Restart and repeat for each launch mode:

```bash
ros2 launch arm_autonomy lab3.launch.py dry_run:=true
ros2 launch arm_autonomy lab3.launch.py use_moveit:=true
ros2 launch arm_autonomy lab3.launch.py dry_run:=false port:=/dev/ttyACM0
```

Only run the last command after uploading the sketch, calibrating the horns, verifying power and closing Serial Monitor. Follow the complete dependency, wiring, troubleshooting, cancellation and demo instructions in README.md. Demonstrate unreachable-target and cancellation cases in simulation first.

## 7. Modified files and assignment coverage

The detailed file-by-file list is in `docs/CHANGELOG.md`. It covers the kinematics, action server, autonomy launch, URDF, SDF world, simulation launch, serial bridge, firmware, dependencies, tests, ROS stubs and documentation. Both bonus deliverables are implemented in source (DH derivation and MoveIt). The native acceptance steps above must be completed before marking the live demonstration and hardware operation verified. The README contains the assignment compliance checklist.

**Release contents:** six existing ROS 2 packages, firmware, wiring diagrams, corrected DH report and source, verification report and source, offline tests and logs. No build/install/log directories or Python caches are included.
