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


def pickup_goal(bag_map, robot_map, bag_in_base):
    """Robot pose (map) that puts the bag at `bag_in_base` (x, y in base_footprint),
    keeping the approach direction the robot currently sees the bag from.

    The bag's handle orientation is not observable from the D455 at distance; the arm
    camera fine alignment (`fine_correction`) fixes yaw once the robot is close.
    """
    bx, by = bag_map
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
