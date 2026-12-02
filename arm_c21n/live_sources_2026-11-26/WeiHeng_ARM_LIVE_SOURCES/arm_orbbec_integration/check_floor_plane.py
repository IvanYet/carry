import time
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2
from rclpy.qos import qos_profile_sensor_data

class FloorPlane(Node):
    def __init__(self):
        super().__init__("orbbec_floor_plane_check")
        self.done = False
        self.create_subscription(
            PointCloud2,
            "/arm_camera/depth/color/points",
            self.callback,
            qos_profile_sensor_data
        )
        print("Waiting for floor point cloud...")
        print("READ ONLY - NO MOTOR COMMANDS")

    def callback(self, msg):
        if self.done:
            return

        fields = {f.name: f for f in msg.fields}
        if msg.height < 2 or any(
            k not in fields or fields[k].datatype != 7
            for k in ("x", "y", "z")
        ):
            print("Invalid organized XYZ cloud")
            self.done = True
            return

        dtype = np.dtype(
            ">f4" if msg.is_bigendian else "<f4"
        )

        xyz = np.stack([
            np.ndarray(
                (msg.height, msg.width),
                dtype=dtype,
                buffer=msg.data,
                offset=fields[k].offset,
                strides=(msg.row_step, msg.point_step)
            )
            for k in ("x", "y", "z")
        ], axis=-1)

        p = xyz[::4, ::4].reshape(-1, 3)
        valid = (
            np.isfinite(p).all(axis=1)
            & (p[:, 2] > 0.3)
            & (p[:, 2] < 2.5)
        )
        p = p[valid].astype(np.float64)

        if len(p) < 300:
            print("Insufficient points")
            self.done = True
            return

        rng = np.random.default_rng(17)
        best = None

        for _ in range(150):
            a, b, c = p[
                rng.choice(len(p), 3, replace=False)
            ]
            n = np.cross(b-a, c-a)
            size = np.linalg.norm(n)

            if size < 1e-8:
                continue

            n /= size
            mask = np.abs((p-a) @ n) < 0.015

            if best is None or mask.sum() > best.sum():
                best = mask

        if best is None or best.sum() < 300:
            print("No reliable candidate plane")
            self.done = True
            return

        points = p[best]
        centre = points.mean(axis=0)

        covariance = np.cov(points.T)
        eigenvalues, eigenvectors = np.linalg.eigh(
            covariance
        )
        normal = eigenvectors[:, 0]

        # Point normal towards the camera origin.
        if np.dot(normal, centre) > 0:
            normal = -normal

        distance = abs(np.dot(normal, centre))

        model_up = np.array(
            [-0.162, 0.352, -0.922]
        )
        model_up /= np.linalg.norm(model_up)

        angle_error = np.degrees(np.arccos(
            np.clip(
                np.dot(normal, model_up),
                -1.0, 1.0
            )
        ))

        residual = np.abs(
            (points-centre) @ normal
        )

        print("\n=== FLOOR PLANE CALIBRATION CHECK ===")
        print("Frame:", msg.header.frame_id)
        print("Candidate inliers:", len(points))
        print("Total valid:", len(p))
        print(
            "Inlier fraction:",
            round(len(points)/len(p), 3)
        )
        print(
            "Fitted plane RMSE:",
            round(float(np.sqrt(
                np.mean(residual**2)
            )), 4), "m"
        )
        print(
            "Camera-frame floor normal:",
            np.round(normal, 4)
        )
        print(
            "Perpendicular floor distance:",
            round(float(distance), 4), "m"
        )
        print("Physical measured height: ~0.835 m")
        print(
            "Difference:",
            round(float(distance-0.835), 4), "m"
        )
        print(
            "Normal disagreement with URDF:",
            round(float(angle_error), 2),
            "degrees"
        )
        print("====================================")

        if len(points)/len(p) < 0.6:
            print(
                "WARNING: Floor may not dominate "
                "the sampled scene."
            )

        self.done = True


rclpy.init()
node = FloorPlane()
deadline = time.monotonic() + 15

try:
    while (
        rclpy.ok()
        and not node.done
        and time.monotonic() < deadline
    ):
        rclpy.spin_once(node, timeout_sec=0.2)
finally:
    if not node.done:
        print("Timeout waiting for point cloud")
    node.destroy_node()
    rclpy.shutdown()
