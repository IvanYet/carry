#!/usr/bin/env python3
"""Raw Orbbec floor-distance diagnostic. READ ONLY."""

import time
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2
from rclpy.qos import qos_profile_sensor_data

TOPIC = "/arm_camera/depth/color/points"


class FloorCheck(Node):
    def __init__(self):
        super().__init__("orbbec_floor_distance_check")
        self.count = 0
        self.create_subscription(
            PointCloud2,
            TOPIC,
            self.callback,
            qos_profile_sensor_data
        )
        print("READ ONLY - NO ARM COMMANDS")
        print("Waiting for Orbbec point cloud...")

    def callback(self, msg):
        if self.count >= 5:
            return

        if msg.height <= 1:
            print("ERROR: Point cloud not organized")
            self.count = 5
            return

        fields = {f.name: f for f in msg.fields}

        if not all(
            k in fields and fields[k].datatype == 7
            for k in ("x", "y", "z")
        ):
            print("ERROR: XYZ Float32 fields missing")
            self.count = 5
            return

        dtype = np.dtype(
            ">f4" if msg.is_bigendian else "<f4"
        )

        arrays = []
        for name in ("x", "y", "z"):
            f = fields[name]
            arrays.append(np.ndarray(
                (msg.height, msg.width),
                dtype=dtype,
                buffer=msg.data,
                offset=f.offset,
                strides=(msg.row_step, msg.point_step)
            ))

        u = msg.width // 2
        v = msg.height // 2

        patch = np.stack([
            a[v-20:v+21, u-20:u+21]
            for a in arrays
        ], axis=-1).reshape(-1, 3)

        valid = (
            np.isfinite(patch).all(axis=1)
            & (patch[:, 2] > 0.20)
            & (patch[:, 2] < 3.0)
        )

        points = patch[valid]
        self.count += 1

        print("\n=== FLOOR TEST", self.count, "/5 ===")
        print("Frame:", msg.header.frame_id)
        print("Cloud:", msg.width, "x", msg.height)
        print("Valid:", len(points), "/", len(patch))

        if len(points) < 30:
            print("INSUFFICIENT VALID DEPTH")
            return

        xyz = np.median(points, axis=0)

        distances = np.linalg.norm(
            points, axis=1
        )

        measured = float(np.median(distances))
        optical_z = float(xyz[2])

        print("Median XYZ (m):", np.round(xyz, 4))
        print("Optical Z depth: %.3f m" % optical_z)
        print("Straight-line range: %.3f m" % measured)
        print(
            "Range 10th-90th percentile:",
            np.round(
                np.percentile(distances, [10, 90]),
                3
            )
        )

        # Using PRELIMINARY TF orientation only.
        if msg.header.frame_id == (
            "arm_camera_color_optical_frame"
        ):
            drop = (
                0.162*xyz[0]
                - 0.352*xyz[1]
                + 0.922*xyz[2]
            )

            print(
                "Model-estimated vertical drop: "
                "%.3f m" % drop
            )
            print(
                "Measured lens height: ~0.835 m"
            )
            print(
                "(Comparison assumes current "
                "URDF camera orientation.)"
            )

        print("============================", flush=True)


def main():
    rclpy.init()
    node = FloorCheck()
    deadline = time.monotonic() + 20

    try:
        while (
            rclpy.ok()
            and node.count < 5
            and time.monotonic() < deadline
        ):
            rclpy.spin_once(
                node, timeout_sec=0.2
            )
    finally:
        if node.count == 0:
            print("No point cloud received")
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
