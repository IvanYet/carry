from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np
import math

MODEL = Path.home() / "arm_orbbec_integration/model/my_arm_yaw_candidate_step35.urdf"
ORIGINAL = Path.home() / "arm_orbbec_integration/model/my_arm.urdf"

# Previously reported initialized posture.
CURRENT = {
    "base_joint": 1.05,
    "joint_1": 0.0,
    "joint_2": 0.9,
    "joint_3": -1.5,
    "joint_4": -0.2,
}

N = 15000
BASE = "base_link"
GRIPPER = "gripper_base"
CAMERA = "camera_link"

def vec(text, default):
    if not text:
        return np.array(default, dtype=float)
    return np.array([float(x) for x in text.split()], dtype=float)

def rpy_matrix(rpy):
    r, p, y = rpy
    cr, sr = math.cos(r), math.sin(r)
    cp, sp = math.cos(p), math.sin(p)
    cy, sy = math.cos(y), math.sin(y)

    Rx = np.array([
        [1, 0, 0],
        [0, cr, -sr],
        [0, sr, cr]
    ])
    Ry = np.array([
        [cp, 0, sp],
        [0, 1, 0],
        [-sp, 0, cp]
    ])
    Rz = np.array([
        [cy, -sy, 0],
        [sy, cy, 0],
        [0, 0, 1]
    ])
    return Rz @ Ry @ Rx

def make_transform(xyz, rpy):
    T = np.eye(4)
    T[:3, :3] = rpy_matrix(rpy)
    T[:3, 3] = xyz
    return T

def axis_rotation(axis, q):
    axis = axis / np.linalg.norm(axis)
    x, y, z = axis
    K = np.array([
        [0, -z, y],
        [z, 0, -x],
        [-y, x, 0]
    ])
    return np.eye(3) + math.sin(q)*K + (1-math.cos(q))*(K @ K)

def joint_limits(j):
    typ = j.get("type")
    if typ == "continuous":
        return -math.pi, math.pi
    if typ in ("revolute", "prismatic"):
        lim = j.find("limit")
        if lim is None:
            raise ValueError("Missing limits: " + j.get("name"))
        return float(lim.get("lower")), float(lim.get("upper"))
    return None

def load_model(path):
    root = ET.parse(path).getroot()
    joints = root.findall("joint")
    child_map = {}
    for j in joints:
        child_map[j.find("child").get("link")] = j
    return root, joints, child_map

def get_chain(child_map, base, target):
    chain = []
    current = target
    while current != base:
        if current not in child_map:
            raise ValueError(
                f"No path from {base} to {target}; stopped at {current}"
            )
        j = child_map[current]
        chain.append(j)
        current = j.find("parent").get("link")
    return chain[::-1]

def joint_origin(j):
    o = j.find("origin")
    if o is None:
        return np.eye(4)
    xyz = vec(o.get("xyz"), [0, 0, 0])
    rpy = vec(o.get("rpy"), [0, 0, 0])
    return make_transform(xyz, rpy)

def fk(chain, qvalues):
    T = np.eye(4)
    for j in chain:
        T = T @ joint_origin(j)
        typ = j.get("type")
        if typ == "fixed":
            continue

        name = j.get("name")
        q = qvalues.get(name, 0.0)
        axis = vec(j.find("axis").get("xyz")
                   if j.find("axis") is not None else None,
                   [1, 0, 0])

        M = np.eye(4)
        if typ in ("revolute", "continuous"):
            M[:3, :3] = axis_rotation(axis, q)
        elif typ == "prismatic":
            M[:3, 3] = axis * q
        else:
            raise ValueError("Unsupported joint type: " + str(typ))

        T = T @ M
    return T

def describe_chain(chain):
    print("\nJOINT CHAIN:")
    for j in chain:
        typ = j.get("type")
        name = j.get("name")
        parent = j.find("parent").get("link")
        child = j.find("child").get("link")
        xyz = vec(j.find("origin").get("xyz")
                  if j.find("origin") is not None else None, [0,0,0])
        rpy = vec(j.find("origin").get("rpy")
                  if j.find("origin") is not None else None, [0,0,0])
        axis = vec(j.find("axis").get("xyz")
                   if j.find("axis") is not None else None, [0,0,0])
        print(f"{name}: {parent} -> {child} | {typ}")
        print("  origin xyz:", np.round(xyz, 5))
        print("  origin rpy:", np.round(rpy, 5))
        if typ != "fixed":
            print("  axis:", axis)
            print("  limits:", joint_limits(j))

def print_pose(label, T):
    print(f"\n{label}")
    print("XYZ (m):", np.round(T[:3, 3], 5))
    print("Distance from base origin (m):",
          round(float(np.linalg.norm(T[:3, 3])), 5))

def geometry_summary(root):
    print("\nGRIPPER GEOMETRY:")
    for lname in ["link_5", "gripper_base",
                  "left_finger", "right_finger"]:
        link = root.find(f"./link[@name='{lname}']")
        if link is None:
            continue
        print("\n", lname)
        for kind in ["visual", "collision"]:
            for item in link.findall(kind):
                geom = item.find("geometry")
                if geom is None:
                    continue
                shape = list(geom)[0]
                print(" ", kind, shape.tag, shape.attrib)
                origin = item.find("origin")
                if origin is not None:
                    print("  geometry origin:",
                          origin.get("xyz"), origin.get("rpy"))

def signature(path):
    root, joints, child_map = load_model(path)
    chain = get_chain(child_map, BASE, GRIPPER)
    result = []
    for j in chain:
        origin = j.find("origin")
        result.append((
            j.get("name"),
            j.get("type"),
            j.find("parent").get("link"),
            j.find("child").get("link"),
            origin.get("xyz") if origin is not None else None,
            origin.get("rpy") if origin is not None else None,
            j.find("axis").get("xyz") if j.find("axis") is not None else None,
            tuple(joint_limits(j)) if joint_limits(j) else None
        ))
    return result

if not MODEL.exists():
    raise SystemExit("Candidate URDF not found: " + str(MODEL))

root, joints, child_map = load_model(MODEL)

print("=" * 65)
print("STEP 36B-1: REACHABLE WORKSPACE AUDIT")
print("=" * 65)
print("Model:", MODEL)
print("Links:", len(root.findall("link")))
print("Joints:", len(joints))

chain = get_chain(child_map, BASE, GRIPPER)
describe_chain(chain)

# Check whether Step 35A changed the actual arm geometry.
if ORIGINAL.exists():
    same = signature(ORIGINAL) == signature(MODEL)
    print("\nORIGINAL VS CANDIDATE ARM CHAIN IDENTICAL:", same)

# Current posture FK (provisional until live feedback is confirmed).
T_gripper = fk(chain, CURRENT)
print_pose("GRIPPER BASE - PREVIOUSLY REPORTED POSTURE", T_gripper)

camera_chain = get_chain(child_map, BASE, CAMERA)
T_camera = fk(camera_chain, CURRENT)
print_pose("CAMERA LINK - PREVIOUSLY REPORTED POSTURE", T_camera)

T_relative = np.linalg.inv(T_gripper) @ T_camera
print("\nCAMERA RELATIVE TO GRIPPER BASE:")
print("XYZ (m):", np.round(T_relative[:3, 3], 5))
print("Offset magnitude (m):",
      round(float(np.linalg.norm(T_relative[:3, 3])), 5))

# Joint-limit margins at the previously reported posture.
print("\nJOINT LIMIT MARGINS:")
for j in chain:
    if j.get("type") == "fixed":
        continue
    name = j.get("name")
    lo, hi = joint_limits(j)
    q = CURRENT.get(name, 0.0)
    margin = min(q-lo, hi-q)
    print(
        f"{name}: q={q:.4f}, limits=({lo:.4f},{hi:.4f}), "
        f"nearest margin={margin:.4f}"
    )

# Random sampling of the full URDF joint limits.
active = [j for j in chain if j.get("type") != "fixed"]
rng = np.random.default_rng(20261116)
points = np.zeros((N, 3))

for i in range(N):
    q = {}
    for j in active:
        lo, hi = joint_limits(j)
        q[j.get("name")] = rng.uniform(lo, hi)
    points[i] = fk(chain, q)[:3, 3]

print("\n" + "=" * 65)
print("THEORETICAL GRIPPER-BASE WORKSPACE")
print("=" * 65)
print("Samples:", N)
print("X min/max:", np.round([points[:,0].min(), points[:,0].max()], 4))
print("Y min/max:", np.round([points[:,1].min(), points[:,1].max()], 4))
print("Z min/max:", np.round([points[:,2].min(), points[:,2].max()], 4))
print("Radial XY min/max:",
      np.round([
          np.linalg.norm(points[:,:2], axis=1).min(),
          np.linalg.norm(points[:,:2], axis=1).max()
      ], 4))
print("3D radius min/max:",
      np.round([
          np.linalg.norm(points, axis=1).min(),
          np.linalg.norm(points, axis=1).max()
      ], 4))

print("\nXYZ percentiles (5, 50, 95):")
for axis, name in enumerate(["X", "Y", "Z"]):
    print(name, np.round(np.percentile(points[:,axis],
                                      [5, 50, 95]), 4))

geometry_summary(root)

print("\n" + "=" * 65)
print("AUDIT COMPLETE")
print("No motor commands issued.")
print("No URDF files modified.")
print("Workspace ignores collision/self-collision constraints.")
print("=" * 65)
