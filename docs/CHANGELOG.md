# Runtime revision
- Restore Lab 2 finger width (12 mm), symmetric open jaw position and open initial state; keep Lab 3 dimensions and calibrated joint limits.
- Update collision boxes and finger sweep envelope to match the URDF.
- Subscribe with sensor-data QoS for joint states and controller feedback; support modern and legacy Humble controller-state interfaces without double-stream clock-reset faults.
- Add a named world-pose fallback from Fortress SceneBroadcaster and explicit readiness reasons; no mandatory physical bridge handshake in dry-run mode.
- Show measured cube and assignment pick/drop coordinates in RViz. No fake payload or unconditional success.
- Reject singular IK endpoints using the full position Jacobian; home remains a valid starting configuration.
- Add tests for current controller messages, stale data, named payload pose, all three actual server-validated paths, and mocked full payload cycle.

# Final revision — Lab 3

The existing workspace and six ROS packages were retained. The action interface, dimensions, Humble/Fortress target, serial baud rate, pins, home positions and Lab 2 controller tuning were preserved.

| File (relative to workspace) | Changes |
|---|---|
| `src/arm_autonomy/arm_autonomy/kinematics.py` | Fixed DH/URDF tool rotation; analytical position Jacobian and rank; oriented-box collision envelopes for links, gripper, base, plane, fixture and payload; sampled path checks and interruptible IK. |
| `src/arm_autonomy/arm_autonomy/pick_and_place_server.py` | Atomic reservation, guarded cancellation/publication, fresh complete joint feedback, convergence and settling, gripper timeout and failure, payload pose verification before/after attachment/lift and release; MoveIt scene failure abort, explicit start state, attached payload, position-only waypoint normalization and post-plan sampled checks. |
| `src/arm_autonomy/launch/lab3.launch.py`, `package.xml` | Integrated bridge follows controller state with simulation time; bridge readiness interlock; message dependencies. |
| `src/arm_description/urdf/arm.urdf.xacro` | Fortress DetachableJoint plugin for simulated attachment; existing damping, friction, gain and geometry retained. |
| `src/arm_simulation/worlds/arm_world.sdf`, `launch/sim.launch.py`, `package.xml` | Dynamic cube, pickup fixture, dedicated object pose publisher, ROS/Gazebo pose and attach/detach bridges; message dependencies. |
| `src/arm_hardware/arm_hardware/serial_bridge.py`, `servo_math.py` | Controller desired-state mirroring, trajectory validation, time reset/stale interlock, exact readiness handshake, ACK timeout, reconnect safety, standalone scheduling and hold. |
| `src/arm_hardware/launch/serial_bridge.launch.py`, `package.xml` | Controller-follow option and dependencies; four-servo description. |
| `firmware/arm_servo_firmware/arm_servo_firmware.ino` | Reject embedded NUL and integer overflow, retain four-servo protocol and bounded output. |
| `src/arm_autonomy/test/test_kinematics.py`, `tools/test_server_state_machine.py`, `tools/test_model_consistency.py`, `tools/test_bridge_e2e.py`, `tools/test_firmware_host.py`, `tools/ros_stubs/` | Regression coverage of new math, cancellation, atomic admission, stall rejection, payload confirmation, controller stream, firmware malformed input; offline stubs extended. |
| `README.md`, `docs/` | Updated installation, demo, calibration, acceptance checklist, corrected DH derivation, test log and limitations. |

No native ROS, Gazebo or physical Arduino execution was performed in the review environment. See the verification report for precise test scope.

## Review fixes (Claude, after the final revision)

| File | Change |
|---|---|
| `pick_and_place_server.py` | `initial_attach=false` is only supported by recent Fortress 6.x builds (it is in the current Fortress API reference but not in the older tutorial page); older builds start with the cube welded to the gripper. The server now sends `/lab3/detach` while idle and rejects goals until released (3 s). New ROS parameter `verify_object` (default true). Goal rejections now log their reason. |
| `lab3.launch.py` | Launch argument `verify_object` (default true; false = motion-only test of any reachable poses). |
| `tools/test_server_state_machine.py` | Tests for start-up release, rejection logging and the `verify_object` parameter; test plant now selects the `/joint_states` subscription and trajectory publishers by topic. |
| `README.md` | Start-up release, `verify_object`, rejection reasons, reset between runs. |

Offline result after these fixes: 112 passed, 1 skipped.
