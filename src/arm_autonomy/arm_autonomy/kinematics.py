"""Forward and inverse kinematics of the Lab 3 arm (metres, radians).

Geometry (assignment Figure 1 / link table, identical to arm_description/urdf/arm.urdf.xacro)
    base height  7.1 cm   working plane -> joint1
    L1          10.0 cm   joint1 -> joint2   (vertical link, rotates with joint1)
    L2          12.8 cm   joint2 -> joint3
    L3           7.0 cm   joint3 -> joint4
    end effector 11.0 cm  joint4 -> gripper tip (tool_tip frame in the URDF)

Joints: q1 = base yaw about +z; q2, q3, q4 = pitch about the URDF +y axis.
Sign convention: a POSITIVE pitch tips the arm DOWN. At q = 0 the arm is L1 vertical and
L2/L3/gripper horizontal along +x: tip at (0.308, 0, 0.171).

------------------------------------------------------------------------------------------
Denavit-Hartenberg table (standard DH, T_{i-1,i} = Rz(theta) Tz(d) Tx(a) Rx(alpha))

    i | theta_i | d_i               | a_i        | alpha_i
    1 |  q1     | 0.071 + 0.10      | 0          | -90 deg   (z1 = joint2 axis, y1 points down)
    2 |  q2     | 0                 | L2 = 0.128 |   0
    3 |  q3     | 0                 | L3 = 0.070 |   0
    4 |  q4     | 0                 | 0          |   0
    E |  0      | 0                 | 0.110      |   0       (tool: joint4 -> gripper tip)

    T_total = T01 T12 T23 T34 T4E        (fk() below multiplies exactly these matrices)

With alpha1 = -90 deg the z-axes of frames 1..3 coincide with the URDF +y pitch axes and
y1 points downward, so a positive DH theta equals a positive (downward) URDF angle.

------------------------------------------------------------------------------------------
Inverse kinematics (geometric decomposition, position only)
    1. yaw  q1 = atan2(y, x),  r = sqrt(x^2 + y^2)           (r ~ 0 -> singular, rejected)
    2. choose the approach angle phi = q2 + q3 + q4 of the gripper (positive = pointing down)
    3. wrist (joint4):  r_w = r - LE cos(phi),   z_w = z + LE sin(phi)
    4. planar 2-link L2/L3 from the shoulder (0, H), H = 0.171:
           u = r_w,  v = H - z_w   (v positive = below the shoulder)
           cos q3 = (u^2 + v^2 - L2^2 - L3^2) / (2 L2 L3)       |cos q3| > 1 -> unreachable
           q3 = +acos (elbow up) or -acos (elbow down)
           q2 = atan2(v, u) - atan2(L3 sin q3, L2 + L3 cos q3)
    5. q4 = phi - q2 - q3
A 4-DOF arm has one redundant DOF for a position-only target, so phi is chosen by
solve_ik(): every phi from -90 to +90 deg (1 deg steps, plus the current phi) and both
elbows are tried; solutions outside the joint limits, below the working plane, inside the
base block, or whose straight joint-space path from the current pose is unsafe, are
discarded. Among the rest the most downward-pointing gripper is preferred (natural for
picking), then elbow-up, then the smallest joint motion.
ik_for_phi() is the exact analytical solution: ik_for_phi(fk(q), phi(q), elbow(q), yaw=q1) == q.
"""
import math

# ---- geometry (must match the URDF; checked by tools/test_model_consistency.py) -------
BASE_H = 0.071
L1 = 0.10
L2 = 0.128
L3 = 0.07
LE = 0.11
H = BASE_H + L1                      # height of joint2 (shoulder) above the working plane

JOINT_NAMES = ('joint1', 'joint2', 'joint3', 'joint4')
# Joint limits = travel of the four physical servos (10..170 deg each, 160 deg span):
#   joint1, joint2: -80..+80 deg; joint3, joint4: -20..+140 deg (offset horn, servo 30 deg = 0)
LIMITS = ((-1.3963, 1.3963), (-1.3963, 1.3963), (-0.3491, 2.4435), (-0.3491, 2.4435))

# ---- safety envelope used by the IK -----------------------------------------------------
PLANE_CLEARANCE = 0.02               # target tip minimum; actual OBB plane clearance is 1 mm
BASE_HALF = 0.06                     # base block is 12 x 12 cm ...
BASE_MARGIN = 0.02                   # ... plus 2 cm (link half-thickness + margin)
SAMPLES_PER_LINK = 6
PATH_STEPS = 40

DH = (  # (a, alpha, d) per joint; theta = q_i
    (0.0, -math.pi / 2, H),
    (L2, 0.0, 0.0),
    (L3, 0.0, 0.0),
    (0.0, 0.0, 0.0),
)


# ---- 4x4 homogeneous transforms (pure Python, no numpy needed) ---------------------------
def dh_matrix(theta, d, a, alpha):
    ct, st, ca, sa = math.cos(theta), math.sin(theta), math.cos(alpha), math.sin(alpha)
    return [[ct, -st * ca, st * sa, a * ct],
            [st, ct * ca, -ct * sa, a * st],
            [0.0, sa, ca, d],
            [0.0, 0.0, 0.0, 1.0]]


def matmul(A, B):
    return [[sum(A[i][k] * B[k][j] for k in range(4)) for j in range(4)] for i in range(4)]


def transforms(q):
    """[T01, T02, T03, T04, T0E] - base frame to every DH frame and to the tool tip."""
    T = [[1.0 if i == j else 0.0 for j in range(4)] for i in range(4)]
    out = []
    for (a, alpha, d), theta in zip(DH, q):
        T = matmul(T, dh_matrix(theta, d, a, alpha))
        out.append(T)
    out.append(matmul(T, dh_matrix(0.0, 0.0, LE, 0.0)))      # T4E
    return out


def fk_dh_matrix(q):
    """Tip expressed in the standard DH tool frame."""
    return transforms(q)[-1]


def fk_matrix(q):
    """URDF tool_tip pose: DH tool frame followed by fixed Rx(+pi/2)."""
    return matmul(fk_dh_matrix(q), dh_matrix(0, 0, 0, math.pi / 2))


def position_jacobian(q):
    """Analytical 3 x 4 position Jacobian, metres per radian."""
    a = [q[1], q[1]+q[2], sum(q[1:])]
    lengths = (L2, L3, LE)
    r = sum(l*math.cos(t) for l,t in zip(lengths,a))
    c,s = math.cos(q[0]),math.sin(q[0])
    dr = [-sum(lengths[k]*math.sin(a[k]) for k in range(j,3)) for j in range(3)]
    dz = [-sum(lengths[k]*math.cos(a[k]) for k in range(j,3)) for j in range(3)]
    return [[-s*r]+[c*v for v in dr], [c*r]+[s*v for v in dr], [0.0]+dz]


def position_singular(q, tol=1e-8):
    """Rank < 3: yaw lever arm vanishes or all planar Jacobian minors vanish."""
    J = position_jacobian(q)
    r = math.hypot(J[0][0], J[1][0])
    c,s = math.cos(q[0]),math.sin(q[0])
    a = [c*J[0][i]+s*J[1][i] for i in range(1,4)]
    b = J[2][1:]
    return r < tol or max(abs(a[i]*b[j]-a[j]*b[i]) for i in range(3) for j in range(i+1,3)) < tol



def fk(q):
    """Joint angles -> gripper-tip position (x, y, z) in the base frame."""
    T = fk_matrix(q)
    return (T[0][3], T[1][3], T[2][3])


def joint_points(q):
    """Shoulder (joint2), elbow (joint3), wrist (joint4) and tip positions."""
    Ts = transforms(q)
    return [tuple(T[i][3] for i in range(3)) for T in (Ts[0], Ts[1], Ts[2], Ts[4])]


def approach_angle(q):
    return q[1] + q[2] + q[3]


def elbow_of(q):
    return 'up' if q[2] >= 0.0 else 'down'


# ---- safety ------------------------------------------------------------------------------
def within_limits(q):
    return len(q) == 4 and all(math.isfinite(v) and lo - 1e-9 <= v <= hi + 1e-9 for v, (lo, hi) in zip(q, LIMITS))


def _point_safe(p):
    x, y, z = p
    if z < PLANE_CLEARANCE:
        return False
    inside_base = (abs(x) < BASE_HALF + BASE_MARGIN and abs(y) < BASE_HALF + BASE_MARGIN
                   and z < BASE_H + BASE_MARGIN)
    return not inside_base


def _dot(a,b):
    return sum(x*y for x,y in zip(a,b))


def _cross(a,b):
    return (a[1]*b[2]-a[2]*b[1], a[2]*b[0]-a[0]*b[2], a[0]*b[1]-a[1]*b[0])


def _box(origin, yaw, pitch, offset, size):
    c,s = math.cos(yaw),math.sin(yaw)
    cp,sp = math.cos(pitch),math.sin(pitch)
    axes = ((c*cp,s*cp,-sp),(-s,c,0),(c*sp,s*sp,cp))
    center = tuple(origin[i]+sum(offset[j]*axes[j][i] for j in range(3)) for i in range(3))
    return center,axes,tuple(v/2 for v in size)


def _intersects(A,B):
    """Separating axis test of two oriented boxes (15 candidate axes)."""
    a,U,h=A; b,V,k=B
    d=tuple(y-x for x,y in zip(a,b))
    for n in (*U,*V,*(_cross(u,v) for u in U for v in V)):
        if _dot(n,n)<1e-16: continue
        radius=sum(t*abs(_dot(n,u)) for t,u in zip(h,U))+sum(t*abs(_dot(n,v)) for t,v in zip(k,V))
        if abs(_dot(d,n)) >= radius-1e-9: return False
    return True


def collision_boxes(q, grip=0.025, carried=False):
    """URDF collision box dimensions; conservative full-open gripper by default."""
    a,b,c,d=joint_points(q)
    yaw=q[0]; p=q[1]; t=p+q[2]; f=t+q[3]
    boxes=[_box((0,0,0),0,0,(0,0,BASE_H/2),(.12,.12,BASE_H)),
           _box((0,0,BASE_H),yaw,0,(0,0,L1/2),(.035,.035,L1)),
           _box(a,yaw,p,(L2/2,0,0),(L2,.03,.03)),
           _box(b,yaw,t,(L3/2,0,0),(L3,.025,.025)),
           _box(c,yaw,f,(.0175,-.0125,0),(.035,.075,.03)),
           _box(c,yaw,f,(.0725,-.023+grip,0),(.075,.012,.02)),
           _box(c,yaw,f,(.0725,-.035,0),(.075,.012,.02))]
    if carried:
        # Bounding cube encloses the payload for any orientation after attachment.
        boxes.append(_box(d,yaw,f,(-.005,-.024,0),(.019,.019,.019)))
    return boxes


def pose_safe(q, carried=False, grip=None):
    if not within_limits(q): return False
    # Validate both endpoints of gripper travel, plus the swept finger envelope.
    boxes=collision_boxes(q, .025 if grip is None else grip, carried)
    if grip is None:
        a,b,c,d=joint_points(q)
        boxes[5]=_box(c,q[0],sum(q[1:]),(.0725,-.0105,0),(.075,.037,.02))
    for i,(center,axes,half) in enumerate(boxes[2:],2):
        if center[2]-sum(h*abs(u[2]) for h,u in zip(half,axes)) < .001: return False
    # Adjacent links overlap by design at joints; palm/fingers touch by design.
    exempt={(0,1),(1,2),(2,3),(3,4),(4,5),(4,6),(5,6),(4,7),(5,7),(6,7)}
    for i in range(len(boxes)):
        for j in range(i+1,len(boxes)):
            if (i,j) not in exempt and _intersects(boxes[i],boxes[j]): return False
    return True


def path_safe(q_from, q_to, steps=PATH_STEPS, carried=False, grip=None):
    """Sample OBB collisions along linear joint segments; not continuous certification."""
    if not within_limits(q_from) or not within_limits(q_to): return False
    steps=max(steps, math.ceil(max(abs(a-b) for a,b in zip(q_from,q_to))/.035))
    return all(pose_safe(tuple(a+(b-a)*j/steps for a,b in zip(q_from,q_to)), carried, grip)
               for j in range(steps+1))


# ---- inverse kinematics ------------------------------------------------------------------
class IKError(ValueError):
    """Target unreachable, singular, or no safe solution."""


def ik_for_phi(target, phi, elbow='up', yaw=None):
    """Exact analytical IK for a given approach angle phi and elbow branch.
    Returns (q1, q2, q3, q4) or raises IKError. Joint limits are NOT checked here."""
    x, y, z = (float(v) for v in target)
    if not all(math.isfinite(v) for v in (x,y,z,phi)) or elbow not in ('up','down'):
        raise IKError('invalid IK input')
    if yaw is not None and (not math.isfinite(yaw) or abs(-x*math.sin(yaw)+y*math.cos(yaw))>1e-8):
        raise IKError('target does not lie in specified yaw plane')
    if yaw is None:
        q1, r = math.atan2(y, x), math.hypot(x, y)
    else:   # given yaw: signed horizontal distance (negative = reaching back over the base)
        q1, r = yaw, x * math.cos(yaw) + y * math.sin(yaw)
    rw = r - LE * math.cos(phi)
    zw = z + LE * math.sin(phi)
    u, v = rw, H - zw
    c3 = (u * u + v * v - L2 * L2 - L3 * L3) / (2.0 * L2 * L3)
    if c3 > 1.0 + 1e-12 or c3 < -1.0 - 1e-12:
        raise IKError('wrist point out of reach')
    c3 = max(-1.0, min(1.0, c3))
    q3 = math.acos(c3) if elbow == 'up' else -math.acos(c3)
    q2 = math.atan2(v, u) - math.atan2(L3 * math.sin(q3), L2 + L3 * math.cos(q3))
    q4 = phi - q2 - q3
    return (q1, q2, q3, q4)


def _wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def solve_ik(target, current=(0.0, 0.0, 0.0, 0.0), *, carried=False, cancel=None, check_path=True):
    """Target (x, y, z) -> safe joint angles, choosing phi and the elbow as described above.
    Raises IKError (a ValueError) if the target is not finite, singular, out of reach or has
    no safe solution."""
    x, y, z = target
    if not all(math.isfinite(v) for v in (x, y, z)):
        raise IKError('target is not a finite number')
    r = math.hypot(x, y)
    dist_from_shoulder = math.hypot(r, z - H)
    if dist_from_shoulder > L2 + L3 + LE + 1e-12:
        raise IKError(f'target {dist_from_shoulder * 100:.1f} cm from the shoulder; '
                      f'maximum reach is {(L2 + L3 + LE) * 100:.1f} cm')
    if r < 0.005:
        raise IKError('target on the base axis (yaw singularity); move it >= 5 mm sideways')
    if z < PLANE_CLEARANCE:
        raise IKError(f'target z = {z * 100:.1f} cm is below the {PLANE_CLEARANCE * 100:.0f} cm '
                      'clearance above the working plane')

    current = tuple(float(v) for v in current)
    if not within_limits(current): raise IKError("invalid current joint state")
    phis = {math.radians(d) for d in range(-90, 91)}
    phis.add(approach_angle(current))
    best, best_cost = None, None
    for phi in sorted(phis, key=lambda p: (abs(p-math.pi/2),p)):
        if cancel and cancel(): raise InterruptedError("canceled during IK")
        for elbow in ('up', 'down'):
            try:
                q = ik_for_phi(target, phi, elbow)
            except IKError:
                continue
            q = (q[0], q[1], q[2], _wrap(q[3]))
            if position_singular(q) or not pose_safe(q, carried) or math.dist(fk(q), (x, y, z)) > 1e-6:
                continue
            motion = math.sqrt(sum((a - b) ** 2 for a, b in zip(q, current)))
            cost = abs(phi - math.pi / 2) + (0.0 if elbow == 'up' else 0.3) + 0.05 * motion
            if best_cost is not None and cost >= best_cost:
                continue
            if check_path and not path_safe(current, q, carried=carried):
                continue
            best, best_cost = q, cost
    if best is None:
        raise IKError('no solution inside the joint limits that keeps the arm clear of the '
                      'working plane and the base')
    return best


# Backwards-compatible short names
ik = solve_ik
safe = pose_safe
