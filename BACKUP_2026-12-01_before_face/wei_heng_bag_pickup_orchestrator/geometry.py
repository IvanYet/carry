"""Pure 2-D geometry for the bag approach. No ROS imports, so it is unit-testable.

Frames
------
map / odom      : navigation frames (ROS domain 42).
base_footprint  : robot base, x forward, y left.
arm base_link   : Wei Heng's arm base frame (ROS domain 0). It is a DIFFERENT tree
                  from the nav TF; we only relate the two through `ArmMount`, a
                  fixed planar transform given as parameters.
"""
import math
from dataclasses import dataclass


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def rot(theta, x, y):
    c, s = math.cos(theta), math.sin(theta)
    return c * x - s * y, s * x + c * y


@dataclass(frozen=True)
class Pose2D:
    x: float
    y: float
    yaw: float

    def apply(self, px, py):
        """Point in this pose's frame -> parent frame."""
        rx, ry = rot(self.yaw, px, py)
        return self.x + rx, self.y + ry

    def inverse_apply(self, px, py):
        """Point in parent frame -> this pose's frame."""
        return rot(-self.yaw, px - self.x, py - self.y)


@dataclass(frozen=True)
class ArmMount:
    """Arm base_link pose in base_footprint (planar). NO defaults on purpose: the arm part
    of the nav URDF has wrong dimensions and must never be used for arm work (user, 26 Nov).
    These must come from a measurement on the real robot."""
    x: float
    y: float
    yaw: float

    def arm_to_base(self, ax, ay):
        return Pose2D(self.x, self.y, self.yaw).apply(ax, ay)

    def arm_yaw_to_base(self, yaw):
        return wrap(yaw + self.yaw)


def face_fit(points, viewpoint, min_span=0.13, max_rms=0.035):
    """27 Nov: fit the bag's visible FRONT FACE from floor-plane points sampled across the
    bag body (x, y in one frame). min_span 0.13 m (samples cover 70% of the width): WIDE face only (a paper bag's
    narrow side is ~0.12 m; 28 Nov a side-face fit sent the approach 79 deg off). Returns (normal_yaw, span, rms) with the normal pointing
    toward `viewpoint` (the robot), or None if the points do not form a clear face."""
    pts = [p for p in points if p is not None]
    if len(pts) < 4:
        return None
    mx = sum(p[0] for p in pts) / len(pts)
    my = sum(p[1] for p in pts) / len(pts)
    sxx = sum((p[0] - mx) ** 2 for p in pts)
    syy = sum((p[1] - my) ** 2 for p in pts)
    sxy = sum((p[0] - mx) * (p[1] - my) for p in pts)
    ang = 0.5 * math.atan2(2 * sxy, sxx - syy)            # main direction of the face line
    dx, dy = math.cos(ang), math.sin(ang)
    along = [(p[0] - mx) * dx + (p[1] - my) * dy for p in pts]
    across = [-(p[0] - mx) * dy + (p[1] - my) * dx for p in pts]
    span = max(along) - min(along)
    rms = math.sqrt(sum(a * a for a in across) / len(across))
    if span < min_span or rms > max_rms:
        return None
    nx, ny = -dy, dx
    if nx * (viewpoint[0] - mx) + ny * (viewpoint[1] - my) < 0:
        nx, ny = -nx, -ny
    return math.atan2(ny, nx), span, rms


def pickup_goal(bag_map, robot_map, bag_in_base, heading=None):
    """Robot pose (map) that puts the bag at `bag_in_base` (x, y in base_footprint),
    keeping the approach direction the robot currently sees the bag from - or, when
    `heading` is given (27 Nov: square to the bag's face, from the D455 face fit), arriving
    along that direction.
    """
    bx, by = bag_map
    if heading is None:
        heading = math.atan2(by - robot_map.y, bx - robot_map.x)
    yaw = wrap(heading - math.atan2(bag_in_base[1], bag_in_base[0]))
    ox, oy = rot(yaw, bag_in_base[0], bag_in_base[1])
    return Pose2D(bx - ox, by - oy, yaw)


def staging_goal(bag_map, robot_map, distance):
    """Point on the robot->bag line, `distance` from the bag, facing the bag.
    Kept outside the costmap inflation so Nav2 can actually reach it."""
    bx, by = bag_map
    dx, dy = bx - robot_map.x, by - robot_map.y
    d = math.hypot(dx, dy)
    if d < 1e-6:
        raise ValueError('robot is on top of the bag estimate')
    ux, uy = dx / d, dy / d
    return Pose2D(bx - ux * distance, by - uy * distance, math.atan2(dy, dx))


def fine_correction(measured_xy, measured_yaw, desired_xy, desired_yaw):
    """Base-frame motion (dx, dy, dyaw) in the CURRENT base_footprint frame that moves
    the bag from its measured base-frame pose to the desired one.

    Bag pose in new frame must equal desired:  p = t + R(dyaw) p*,  phi = dyaw + phi*.
    Handle yaw is a line direction, so a 180 deg flip is the same line: use the closer.
    """
    dyaw = wrap(measured_yaw - desired_yaw)
    if abs(dyaw) > math.pi / 2:
        dyaw = wrap(dyaw - math.pi)
    rx, ry = rot(dyaw, desired_xy[0], desired_xy[1])
    return measured_xy[0] - rx, measured_xy[1] - ry, dyaw


def diff_drive_segments(dx, dy, dyaw, min_move=0.005):
    """Split a planar move into rotate -> straight -> rotate for a differential base.
    Returns [('rotate', rad) | ('forward', m)]. Backs up instead of turning around
    when the target is behind."""
    d = math.hypot(dx, dy)
    if d < min_move:
        return [('rotate', dyaw)] if abs(dyaw) > 1e-3 else []
    heading = math.atan2(dy, dx)
    dist = d
    if abs(heading) > math.pi / 2:
        heading = wrap(heading - math.pi)
        dist = -d
    segs = []
    if abs(heading) > 1e-3:
        segs.append(('rotate', heading))
    segs.append(('forward', dist))
    last = wrap(dyaw - heading)
    if abs(last) > 1e-3:
        segs.append(('rotate', last))
    return segs


def handle_yaw(left_xy, right_xy):
    return math.atan2(right_xy[1] - left_xy[1], right_xy[0] - left_xy[0])


def base_move_to_reference(bag_arm_xy, ref_arm_xy, mount):
    """28 Nov (user): move the WHEELS, not the arm's base joint A0 (3-4 deg of slack), so the bag
    ends up on the friend's validated reference grasp spot.

    bag_arm_xy : bag handle midpoint measured by the arm camera, in the arm's base_link (x, y)
    ref_arm_xy : the reference spot in the same frame (arm_checks.REFERENCE_MID)
    mount      : ArmMount (arm base_link pose in base_footprint)

    Robot motion = turn on the spot by `turn` (rad, left +), then drive straight `forward` (m).
    The bag is fixed in the world; with m = bag and r = reference in base_footprint, after the
    move the bag is at R(-turn) m - (forward, 0). Requiring that to equal r:
      |r + (forward, 0)| = |m|  ->  forward = -r_x +- sqrt(|m|^2 - r_y^2)   (smaller |forward|)
      turn = angle(m) - angle(r + (forward, 0))
    Returns (turn, forward, error_m) with error_m = current bag-to-reference distance, or None
    when no such move exists (|m| < |r_y|: the bag is beside the robot, not in front)."""
    m = mount.arm_to_base(*bag_arm_xy)
    r = mount.arm_to_base(*ref_arm_xy)
    err = math.hypot(m[0] - r[0], m[1] - r[1])
    rad = m[0] ** 2 + m[1] ** 2 - r[1] ** 2
    if rad < 0:
        return None
    root = math.sqrt(rad)
    forward = min((-r[0] + root, -r[0] - root), key=abs)
    turn = wrap(math.atan2(m[1], m[0]) - math.atan2(r[1], r[0] + forward))
    return turn, forward, err


def arm_point_after_move(p_arm, turn, forward, mount):
    """29 Nov: where a FIXED world point (arm base_link x, y, z) appears in the arm frame after
    the robot turned `turn` on the spot and then drove `forward` straight. Used to shift the
    arm-camera reading taken at the look spot by the blind final wheel move (the bag is then too
    close for the arm camera). Height z is unchanged (flat floor)."""
    bx, by = mount.arm_to_base(p_arm[0], p_arm[1])
    nx, ny = Pose2D(0.0, 0.0, turn).inverse_apply(bx, by)     # after the turn
    nx -= forward                                              # after the straight drive
    ax, ay = Pose2D(mount.x, mount.y, mount.yaw).inverse_apply(nx, ny)
    return [ax, ay] + list(p_arm[2:])


def move_between(p0, p1):
    """29 Nov: the (turn, forward) that took the robot from pose p0 to pose p1 (odometry), for a
    rotate-then-straight move: turn = yaw change, forward = travel along the new heading."""
    turn = wrap(p1.yaw - p0.yaw)
    dx, dy = p1.x - p0.x, p1.y - p0.y
    forward = dx * math.cos(p1.yaw) + dy * math.sin(p1.yaw)
    return turn, forward


def base_move_to_point(m_base, target_base):
    """29 Nov: the same turn + straight move as base_move_to_reference, but with both points
    already in base_footprint (used to drive from the D455 bag position to the look spot).
    Returns (turn, forward) or None."""
    m, r = m_base, target_base
    rad = m[0] ** 2 + m[1] ** 2 - r[1] ** 2
    if rad < 0:
        return None
    root = math.sqrt(rad)
    forward = min((-r[0] + root, -r[0] - root), key=abs)
    turn = wrap(math.atan2(m[1], m[0]) - math.atan2(r[1], r[0] + forward))
    return turn, forward
