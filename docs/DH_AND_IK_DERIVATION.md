# Lab 3 bonus — DH parameters and inverse-kinematics derivation

**Course:** Robotics — Advanced ROS 2, Lab 3 · **Author:** Omar Mohamed Atta, Mechatronics Engineering, Alexandria University
**Code:** `src/arm_autonomy/arm_autonomy/kinematics.py` (FK, IK) · tests in `src/arm_autonomy/test/` and `tools/`

---

## 1. The robot

The arm in assignment Figure 1 has one yaw joint and three pitch joints. All four are driven by 180° hobby servos. The gripper is separate (a prismatic finger) and does not change the tip position.

| Symbol | Meaning | Value |
|---|---|---|
| h_b | base height (working plane → joint1) | 0.071 m |
| L1 | first link (joint1 → joint2), vertical | 0.100 m |
| H = h_b + L1 | height of the shoulder (joint2) above the plane | 0.171 m |
| L2 | joint2 → joint3 | 0.128 m |
| L3 | joint3 → joint4 | 0.070 m |
| LE | joint4 → gripper tip (end effector) | 0.110 m |

**Joint variables** (same as the URDF and the `/joint_states` message):
- q1 is the base yaw about the vertical axis; positive turns the arm counter-clockwise seen from above.
- q2, q3 and q4 are the shoulder, elbow and wrist pitch. Each is measured relative to the previous link, and a **positive pitch tips the arm down**.

**Zero pose:** L1 vertical; L2, L3 and the gripper horizontal along +x. The tip is then at (0.308, 0, 0.171) m.

**Joint limits:** each servo has 160° of safe travel (10–170°).
- q1, q2 ∈ [−80°, +80°].
- q3, q4 ∈ [−20°, +140°]. The arm bends down much more than up, so these servo horns are mounted offset: servo 30° = joint 0°.

## 2. Frame assignment

![DH frames](dh_frames.svg)

The frames follow the **standard (distal) DH convention**: frame *i* is fixed to link *i* at its far end, and z_i is the axis of joint *i+1*.

* **Frame 0**: origin on the working plane under joint1. z0 points up and is the yaw axis of joint1; x0 points forward.
* **Frame 1**: origin at the shoulder (joint2), 0.171 m above frame 0. z1 must be the joint2 pitch axis, which is horizontal. A twist of α1 = −90° about x1 turns z0 (up) into the horizontal axis pointing *into the page*, the URDF +y axis. As a result, y1 points **down**, so a positive rotation about z1 moves x1 toward −z. That is exactly the URDF convention that a positive pitch tips the arm down, so the DH joint angles equal the URDF joint angles with no offset or sign change.
* **Frames 2 and 3**: at joint3 and joint4. All pitch axes are parallel (α = 0), and each origin lies L2 or L3 along the previous x-axis (a2 = L2, a3 = L3).
* **Frame 4**: at joint4 too (a4 = 0). It only adds the wrist rotation q4.
* **Frame E** (tool): a fixed transform T4E that moves 0.110 m along x4 to the gripper tip (the same position as the `tool_tip` frame in the URDF, but a different orientation).

## 3. DH table

| i | θ_i | d_i | a_i | α_i | comment |
|---|---|---|---|---|---|
| 1 | q1 | 0.171 | 0 | −90° | base height + L1; turns z to the pitch axis |
| 2 | q2 | 0 | 0.128 | 0 | L2 |
| 3 | q3 | 0 | 0.070 | 0 | L3 |
| 4 | q4 | 0 | 0 | 0 | wrist rotation only |
| E | 0 | 0 | 0.110 | 0 | tool, fixed |

Each row gives the standard homogeneous transform T_{i−1,i} = Rot_z(θ_i) · Trans_z(d_i) · Trans_x(a_i) · Rot_x(α_i):

```
            | cθ   −sθ·cα    sθ·sα   a·cθ |
T(θ,d,a,α) = | sθ    cθ·cα   −cθ·sα   a·sθ |
            | 0       sα        cα       d   |
            | 0       0         0        1   |
```

## 4. Forward kinematics

```
T_total = T01 · T12 · T23 · T34 · T4E
```

**Row 1** (α = −90°, so cos α = 0 and sin α = −1):
```
       | c1   0   −s1   0     |
T01 =  | s1   0    c1   0     |
       | 0   −1    0    0.171 |
       | 0    0    0    1     |
```

**Rows 2–4** are planar rotations about parallel axes, so their product only adds the angles. Write c23 = cos(q2+q3), s234 = sin(q2+q3+q4), and so on. Multiplying everything out gives the tip position:

```
ρ = L2·cos q2 + L3·cos(q2+q3) + LE·cos(q2+q3+q4)        (horizontal reach)
x = cos q1 · ρ
y = sin q1 · ρ
z = H − [ L2·sin q2 + L3·sin(q2+q3) + LE·sin(q2+q3+q4) ]
```

The minus sign in z is the "positive pitch tips down" convention. It comes from the −1 in row 3 of T01 (y1 points down).

**Check at zero angles** (assignment hint 7). The code `fk_dh_matrix((0,0,0,0))` returns
```
| 1   0   0   0.308 |
| 0   0   1   0     |
| 0  −1   0   0.171 |
| 0   0   0   1     |
```
The tip is at (0.308, 0, 0.171) = (L2+L3+LE, 0, H), the home position. The DH tool x-axis points forward and y_E points down, as drawn in the figure. The URDF frame has the same origin but differs by a fixed rotation about the common x-axis:

```
T_0U = T_0E Rx(+90°)
Rx(+90°) = [ 1  0  0  0 ]
           [ 0  0 -1  0 ]
           [ 0  1  0  0 ]
           [ 0  0  0  1 ]
T_0U(q=0) = [ 1  0  0  0.308 ]
            [ 0  1  0  0     ]
            [ 0  0  1  0.171 ]
            [ 0  0  0  1     ]
```

`fk_matrix()` returns the URDF pose; `fk_dh_matrix()` returns the standard DH product. With φ=q2+q3+q4, the URDF tool rotation is Rz(q1) Ry(φ). The additional rotation affects orientation only. The remaining individual DH matrices are A2, A3 and A4 of the form below, with a=L2, L3 and 0 respectively; A4E is Tx(0.110).

```
Ai = [ ci -si  0  ai*ci ]
     [ si  ci  0  ai*si ]
     [  0   0  1    0   ]
     [  0   0  0    1   ]
```


**Other checks** (run by the tests):
- For 200 random joint sets inside the limits, the DH product equals an FK computed directly from the URDF joint origins and axes, to 10⁻⁹ m.
- It also equals the closed-form expression above, to 10⁻¹² m.
- The rotation part of T_total is orthonormal.

The action server uses this FK on `/joint_states` to compute the feedback distance (in mm) and to detect arrival: distance ≤ 5 mm, joint error ≤ 0.025 rad and speed ≤ 0.04 rad/s for three distinct feedback checks.

## 5. Inverse kinematics derivation

**Given:** a target tip position (x, y, z). The goal's orientation is not used: the assignment makes it optional, and a 4-DOF arm cannot reach an arbitrary 3-D orientation anyway.
**Find:** q1, q2, q3, q4.

### 5.1 Base yaw
All links move in the vertical plane that contains the z0 axis and the target, so

```
q1 = atan2(y, x),        r = √(x² + y²)   (horizontal distance to the target)
```
When r = 0 the target is on the base axis and q1 is undefined: the **yaw singularity**. Targets with r < 5 mm are rejected. Inside the arm plane we now use (r, z).

### 5.2 Redundancy: approach angle φ
Three pitch joints (q2, q3, q4) have to place a 2-D point (r, z), so there is one spare degree of freedom. Define the gripper's **approach angle**

```
φ = q2 + q3 + q4     (angle of the gripper below the horizontal; φ = 90° → pointing straight down)
```
Once φ is chosen, the problem has a closed-form solution.

### 5.3 Wrist point
The gripper is a straight 0.110 m segment at angle φ, so the wrist (joint4) lies 0.110 m back from the tip along the gripper:

```
r_w = r − LE·cos φ
z_w = z + LE·sin φ
```
Relative to the shoulder (0, H), with v measured **downward**:
```
u = r_w,        v = H − z_w
```

### 5.4 Two-link planar arm (law of cosines)
The shoulder, elbow and wrist form a triangle with sides L2, L3 and D = √(u² + v²). The law of cosines gives the elbow angle:

```
cos q3 = (u² + v² − L2² − L3²) / (2·L2·L3)
```
* |cos q3| > 1 → the wrist point is out of reach for this φ.
* Two solutions: **q3 = +acos(…)** (elbow up, because positive pitch is downward) and **q3 = −acos(…)** (elbow down).
* cos q3 = ±1 means the elbow is fully stretched or folded: a singularity of the two-link wrist subproblem at fixed φ. This is not necessarily a singularity of the full position Jacobian.

The shoulder angle is the direction to the wrist minus the interior angle of the triangle at the shoulder:

```
q2 = atan2(v, u) − atan2(L3·sin q3, L2 + L3·cos q3)
```

### 5.5 Wrist
```
q4 = φ − q2 − q3
```

These five steps are `ik_for_phi()` in the code. They are exact: substituting the result into the FK of Section 4 gives back (x, y, z). For 300 random joint sets, the tests check that **IK(FK(θ)) = θ** when the same φ, elbow branch and yaw are used (assignment hint 7).

### 5.6 Choosing φ and the elbow (`solve_ik()`)
The solver tries every φ from −90° to +90° in 1° steps, plus the current φ, and both elbow branches. It throws away any solution that:
1. is unreachable (|cos q3| > 1), or breaks a joint limit;
2. intersects the base, another non-adjacent link, or the working plane, using URDF-sized oriented collision boxes (1 mm plane clearance and a 2 cm minimum target height);
3. has an unsafe straight joint-space path from the current pose. Position-only trajectories are interpolated linearly by Humble JTC; the solver samples at least 41 poses and no more than 0.035 rad per joint step. The integrated bridge reads controller desired positions. This is a sampled check, not continuous collision certification.

Among the survivors it minimises

```
cost = |φ − 90°| (in rad)  +  0.3 (if elbow down)  +  0.05 · ‖q − q_current‖
```
so the gripper points as steeply down as possible (natural for picking), the elbow stays up, and the motion is short.

**Rejected targets:**
- farther than L2 + L3 + LE = 0.308 m from the shoulder (the PDF's "r > L2 + L3" test, extended by the end effector);
- within 5 mm of the base axis (yaw singularity guard);
- below the 2 cm clearance;
- not a number;
- or with no safe solution.

The action server then **aborts the goal with `success = false`** before anything moves.

### 5.7 Position Jacobian and singularity

Let a₂=q₂, a₃=q₂+q₃, a₄=φ, and l₂=L2, l₃=L3, l₄=LE. For j=2,3,4 define:

```
D_j = −sum(k=j..4) l_k sin(a_k)
Z_j = −sum(k=j..4) l_k cos(a_k)
Jp = [ −sin(q1)ρ   cos(q1)D₂  cos(q1)D₃  cos(q1)D₄ ]
     [  cos(q1)ρ   sin(q1)D₂  sin(q1)D₃  sin(q1)D₄ ]
     [       0          Z₂         Z₃         Z₄     ]
```

Rank is less than 3 when ρ=0 or all the planar minors D_i Z_j − D_j Z_i vanish. `position_singular()` implements this test with a numerical tolerance. At home the arm is fully stretched and rank is 2; it is still a valid known joint pose. A straight elbow q3=0 with a bent wrist q4≠0 can have full position rank, so it is not automatically rejected. This is a position-only rank criterion; it does not imply full six-axis dexterity. The solver searches redundant approach angles and both elbow branches; it is not an exhaustive global planner.

## 6. Worked examples (the assignment's CLI goal)

![IK geometry, pick pose](ik_geometry.svg)

**Pick pose (0.10, 0, 0.20) m**

| step | value |
|---|---|
| q1 = atan2(0, 0.10) | 0° |
| r | 0.100 m |
| chosen φ | 90° (gripper straight down) |
| wrist r_w = 0.100 − 0.11·cos 90°, z_w = 0.200 + 0.11·sin 90° | (0.100, 0.310) m |
| u, v = r_w, 0.171 − 0.310 | 0.100, −0.139 m |
| D = √(u² + v²) | 0.171 m (≤ L2 + L3 = 0.198 ✓) |
| cos q3 = (0.0293 − 0.01638 − 0.0049) / 0.01792 | 0.449 → q3 = ±63.4° |
| elbow-up: q2 = atan2(−0.139, 0.100) − atan2(0.0626, 0.1594) = −54.3° − 21.4° | −75.7° |
| q4 = 90° − (−75.7°) − 63.4° | 102.3° |
| elbow-down alternative | q4 = 186° > 140° limit → rejected |
| **result** | **q = (0°, −75.7°, 63.4°, 102.3°)**, FK → (0.100, 0.000, 0.200) ✓ |

The elbow ends up 29.5 cm and the wrist 31 cm above the plane, so the gripper comes straight down onto the object.

**Drop pose (0.20, 0.10, 0.05) m**

| step | value |
|---|---|
| q1 = atan2(0.10, 0.20) | 26.6° |
| r | 0.2236 m |
| chosen φ | 76° (the steepest safe angle: a steeper gripper puts the wrist out of reach) |
| wrist (r_w, z_w) | (0.197, 0.157) m |
| u, v | 0.197, 0.014 m → D = 0.1975 m |
| cos q3 | 0.989 → q3 = 8.4° (elbow almost straight) |
| q2 | 1.2° |
| q4 = 76.0° − 1.2° − 8.4° | 66.4° |
| **result** | **q = (26.6°, 1.2°, 8.4°, 66.4°)**, FK → (0.200, 0.100, 0.050) ✓ |

D = 0.1975 m is 99.7 % of L2 + L3 = 0.198 m, so this target is **near the edge of the workspace**: the arm is almost fully stretched. In simulation this is exact. On the real arm, a calibration error of a few degrees moves the tip by a few millimetres there. Choosing a drop pose a little closer to the base (e.g. x = 0.18) gives more margin.

**Servo angles:** start (90°, 90°, 30°, 30°) → pick (90°, 14°, 93°, 132°) → drop (117°, 91°, 38°, 96°). All are inside 10–170°, so nothing is clamped.

The object demonstration adds a 30 mm lift waypoint at (0.10, 0, 0.23) m after attachment. The selected joint angles are approximately (0°, −64.82°, 15.39°, 139.42°). This lifts the cube clear of its pedestal before transfer. The drop solution above remains valid. Payload transport and release must be confirmed by Gazebo pose feedback; the mathematical checks do not establish that the simulator actually executed the grasp.

## 7. Path planning with MoveIt 2 (second bonus)

With `use_moveit:=true` the analytical IK above still supplies the **goal** joint angles, but MoveIt 2 plans the **path**:
1. The server sends a plan-only `MoveGroup` request to `/move_action`. It uses group `arm` (chain `base_link` → `tool_tip`), a joint-space goal with ±0.001 rad tolerance, and the current state as the start.
2. OMPL (RRTConnect) finds a collision-free path. The scene includes the working plane, pickup fixture and payload (world object or attached collision object). Failure to apply the scene aborts planning.
3. MoveIt time-parameterises the path with the velocity and acceleration limits in `joint_limits.yaml` (scaled by 0.5).
4. The server strips velocity/acceleration arrays to normalize the planned waypoints to position-only interpolation, checks their sampled collision envelopes, and publishes the multi-point trajectory on `/arm_controller/joint_trajectory`, the Lab 2 topic. The integrated bridge uses the controller desired state, not a separate trajectory clock. Real servo position is not measured by the Uno.

The MoveIt kinematics plugin (KDL with `position_only_ik: true`, needed for a 4-DOF arm) is configured too. The server's own IK stays analytical, so the solution is exact and chosen deliberately (gripper down, elbow up) rather than whatever a numerical solver happens to converge to.


## 8. Source-code verification and scope

The offline suite checks the geometric FK against URDF joint origins, FK/IK round trips, joint limits, sampled collision envelopes and the assignment coordinates. The additional regression tests check the tool-frame rotation, the analytical Jacobian against finite differences, straight-elbow rank, the pickup lift, invalid inputs and cancellation. See `VERIFICATION_REPORT.pdf` for actual results. Native ROS 2 Humble, Gazebo Fortress, MoveIt and Arduino tests require the target Ubuntu system; no physical gripper feedback is available with four positional servos.
