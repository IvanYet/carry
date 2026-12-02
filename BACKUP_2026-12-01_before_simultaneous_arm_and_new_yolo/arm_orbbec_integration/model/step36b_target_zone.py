import contextlib
import io
import runpy
import numpy as np

with contextlib.redirect_stdout(io.StringIO()):
    model = runpy.run_path("step36b_workspace_audit.py")

fk = model["fk"]
gripper_chain = model["chain"]
camera_chain = model["camera_chain"]
active = model["active"]
joint_limits = model["joint_limits"]

N = 30000
rng = np.random.default_rng(3603)

gripper_xyz = np.zeros((N, 3))
camera_xyz = np.zeros((N, 3))
limit_margin = np.zeros(N)

for i in range(N):
    q = {}
    margins = []

    for joint in active:
        lo, hi = joint_limits(joint)
        value = rng.uniform(lo, hi)
        q[joint.get("name")] = value
        margins.append(min(value - lo, hi - value))

    gripper_xyz[i] = fk(gripper_chain, q)[:3, 3]
    camera_xyz[i] = fk(camera_chain, q)[:3, 3]
    limit_margin[i] = min(margins)

# Approximate bag rim is 15–17 cm above floor.
# Approximate base_link origin is 36 cm above floor.
# Thus the target height relative to base_link is -0.21 to -0.19 m.
grasp = (
    (gripper_xyz[:, 2] >= -0.21) &
    (gripper_xyz[:, 2] <= -0.19)
)

# Tentative camera height for roughly vertical viewing
# from 30 to 50 cm above the bag rim.
view = (
    (camera_xyz[:, 2] >= 0.09) &
    (camera_xyz[:, 2] <= 0.31)
)

margin_ok = limit_margin >= 0.10

def report(label, mask, xyz):
    print("\n" + label)
    print("Candidate samples:", int(mask.sum()))
    print("With >=0.10 rad joint-limit margin:",
          int((mask & margin_ok).sum()))

    if not np.any(mask):
        print("No samples in this subset.")
        return

    p = xyz[mask]
    radial = np.linalg.norm(p[:, :2], axis=1)

    print("X range (m):", np.round(
        [p[:, 0].min(), p[:, 0].max()], 3))
    print("Y range (m):", np.round(
        [p[:, 1].min(), p[:, 1].max()], 3))
    print("Z range (m):", np.round(
        [p[:, 2].min(), p[:, 2].max()], 3))
    print("XY radial range (m):", np.round(
        [radial.min(), radial.max()], 3))

    for lo, hi in [
        (0.00, 0.15),
        (0.15, 0.25),
        (0.25, 0.35),
        (0.35, 0.45),
        (0.45, 0.55),
        (0.55, 0.70)
    ]:
        count = int(((radial >= lo) & (radial < hi)).sum())
        print(f"  XY radius {lo:.2f}-{hi:.2f} m: {count}")

print("=" * 60)
print("STEP 36B-3: FLOOR BAG WORKSPACE REFINEMENT")
print("=" * 60)
print("Samples:", N)
print("Estimated bag-contact Z: -0.21 to -0.19 m")

report("A: GRIPPER-BASE AT BAG-RIM HEIGHT",
       grasp, gripper_xyz)

report("B: CAMERA HEIGHT FOR 30-50 CM OBSERVATION",
       view, camera_xyz)

print("\nIMPORTANT:")
print("These are mathematical FK samples, not validated IK poses.")
print("No collision or camera-view-direction checks performed.")
print("Gripper-base origin is not the exact fingertip contact point.")
print("Camera-link origin is not the exact optical centre.")
print("No physical movement performed.")
