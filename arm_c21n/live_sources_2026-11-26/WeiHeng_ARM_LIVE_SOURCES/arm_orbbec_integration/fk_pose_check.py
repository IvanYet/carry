#!/usr/bin/env python3
"""
Read-only forward kinematics for the teammate's URDF.
No serial ports, no ROS controller, no motor commands.
"""

import math
import xml.etree.ElementTree as ET
from pathlib import Path

PATH = Path.home() / (
    "arm_orbbec_integration/model/my_arm.urdf"
)

# Camera-viewing posture tested manually.
ANGLES = {
    "base_joint": 0.9,
    "joint_1": 0.0,
    "joint_2": 0.9,
    "joint_3": -1.5,
    "joint_4": -0.3,
}

FIRMWARE_LIMITS = {
    "base_joint": (0.02, 2.65),
    "joint_1": (-1.60, 0.38),
    "joint_2": (-1.23, 1.60),
    "joint_3": (-1.54, 1.52),
    "joint_4": (-1.55, 3.14),
}

# Nominal positions after firmware H.
HOME = {
    "base_joint": 0.05,
    "joint_1": 0.33,
    "joint_2": -1.20,
    "joint_3": 1.49,
    "joint_4": -1.52,
}


def identity():
    return [
        [1.0 if i == j else 0.0 for j in range(4)]
        for i in range(4)
    ]


def mul(a, b):
    return [
        [
            sum(a[i][k] * b[k][j] for k in range(4))
            for j in range(4)
        ]
        for i in range(4)
    ]


def xyz_matrix(xyz):
    t = identity()
    for i in range(3):
        t[i][3] = xyz[i]
    return t


def axis_rotation(axis, angle):
    x, y, z = axis
    length = math.sqrt(x*x+y*y+z*z)

    if length < 1e-10:
        raise ValueError("Zero-length joint axis")

    x, y, z = x/length, y/length, z/length

    c = math.cos(angle)
    s = math.sin(angle)
    d = 1-c

    r = [
        [c+x*x*d, x*y*d-z*s, x*z*d+y*s],
        [y*x*d+z*s, c+y*y*d, y*z*d-x*s],
        [z*x*d-y*s, z*y*d+x*s, c+z*z*d],
    ]

    t = identity()
    for i in range(3):
        for j in range(3):
            t[i][j] = r[i][j]
    return t


def rpy_matrix(roll, pitch, yaw):
    rx = axis_rotation([1, 0, 0], roll)
    ry = axis_rotation([0, 1, 0], pitch)
    rz = axis_rotation([0, 0, 1], yaw)
    return mul(mul(rz, ry), rx)


def values(text, default):
    if not text:
        return list(default)
    result = [float(x) for x in text.split()]
    if len(result) != 3:
        raise ValueError("Expected three coordinates")
    return result


def joint_transform(joint):
    origin = joint.find("origin")
    xyz = [0, 0, 0]
    rpy = [0, 0, 0]

    if origin is not None:
        xyz = values(
            origin.get("xyz"), [0, 0, 0]
        )
        rpy = values(
            origin.get("rpy"), [0, 0, 0]
        )

    transform = mul(
        xyz_matrix(xyz),
        rpy_matrix(*rpy)
    )

    name = joint.get("name")
    kind = joint.get("type")
    angle = ANGLES.get(name, 0.0)

    axis_tag = joint.find("axis")
    axis = (
        values(axis_tag.get("xyz"), [1, 0, 0])
        if axis_tag is not None
        else [1, 0, 0]
    )

    if kind in ("revolute", "continuous"):
        transform = mul(
            transform,
            axis_rotation(axis, angle)
        )
    elif kind == "prismatic":
        transform = mul(
            transform,
            xyz_matrix([v*angle for v in axis])
        )

    return transform


def format_vec(v):
    return "(" + ", ".join(
        f"{x:+.4f}" for x in v
    ) + ")"


root = ET.parse(PATH).getroot()

print("=" * 65)
print("ORBBEC ARM — READ-ONLY FORWARD KINEMATICS")
print("=" * 65)
print("URDF:", PATH)
print("Robot:", root.get("name"))
print()
print("TESTED CAMERA-VIEWING JOINT ANGLES (radians)")

for name, angle in ANGLES.items():
    joint = root.find(
        f"./joint[@name='{name}']"
    )
    if joint is None:
        raise RuntimeError(
            "Missing joint: " + name
        )

    limit = joint.find("limit")
    low = float(limit.get("lower"))
    high = float(limit.get("upper"))

    firmware_low, firmware_high = (
        FIRMWARE_LIMITS[name]
    )

    ok = (
        low <= angle <= high
        and firmware_low <= angle <= firmware_high
    )

    print(
        f"{name:12} {angle:+.3f} "
        f"{'WITHIN LIMITS' if ok else 'OUT OF LIMITS'}"
    )

    if not ok:
        raise RuntimeError(
            name + " target exceeds a joint limit"
        )

print()
print("URDF VS FIRMWARE HOME POSITION CHECK")

for name, home in HOME.items():
    joint = root.find(
        f"./joint[@name='{name}']"
    )
    limit = joint.find("limit")
    low = float(limit.get("lower"))
    high = float(limit.get("upper"))

    if not low <= home <= high:
        print(
            f"WARNING: {name} nominal H={home:+.3f} "
            f"is outside URDF [{low:+.3f},{high:+.3f}]"
        )

print()
print("COMPUTING FRAME TRANSFORMS ...")

transforms = {"base_link": identity()}
remaining = list(root.findall("joint"))

for _ in range(len(remaining)+1):
    next_remaining = []

    for joint in remaining:
        parent = joint.find("parent").get("link")
        child = joint.find("child").get("link")

        if parent not in transforms:
            next_remaining.append(joint)
            continue

        if child in transforms:
            continue

        transforms[child] = mul(
            transforms[parent],
            joint_transform(joint)
        )

    if len(next_remaining) == len(remaining):
        break

    remaining = next_remaining


def frame_report(name):
    if name not in transforms:
        raise RuntimeError(
            "Frame unavailable: " + name
        )

    tf = transforms[name]

    xyz = [tf[i][3] for i in range(3)]

    print()
    print(name)
    print("  XYZ relative to base_link, metres:")
    print(" ", format_vec(xyz))

    for axis_no, label in enumerate("XYZ"):
        direction = [
            tf[i][axis_no] for i in range(3)
        ]
        print(
            f"  Local +{label} direction:",
            format_vec(direction)
        )

    return xyz


for link in (
    "link_1",
    "link_2",
    "link_3",
    "link_4",
    "link_5"
):
    frame_report(link)

gripper = frame_report("gripper_base")
camera = frame_report("camera_link")

offset = [
    camera[i]-gripper[i]
    for i in range(3)
]

print()
print("=" * 65)
print("CAMERA / GRIPPER RELATIONSHIP")
print("=" * 65)

print(
    "Camera minus gripper_base (base axes):",
    format_vec(offset), "m"
)

print(
    "Distance between reference origins:",
    f"{math.sqrt(sum(v*v for v in offset)):.4f} m"
)

print()
print("IMPORTANT:")
print("Camera joint XYZ and rotation are not calibrated.")
print("Gripper-base origin is NOT the fingertip TCP.")
print("Camera optical-frame alignment is not verified.")
print("No mesh collisions or physical movement checked.")
print("NO MOTOR COMMANDS SENT.")
print("=" * 65)
