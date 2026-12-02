#!/usr/bin/env python3
"""Compare raw floor depth with previous bag-contact depths.
READ ONLY. No motor commands.
"""

import time
import numpy as np
import rclpy

from rclpy.node import Node
from sensor_msgs.msg import PointCloud2
from rclpy.qos import qos_profile_sensor_data

# Pixel locations calculated from previous
# bag XYZ values using camera intrinsics.
CONTACTS = {
    "LEFT":  (403, 239, 0.925),
    "RIGHT": (473, 246, 0.911)
}


class Check(Node):
    def __init__(self):
        super().__init__("check_contact_pixel_depth")
        self.count = 0
        self.create_subscription(
            PointCloud2,
            "/arm_camera/depth/color/points",
            self.callback,
            qos_profile_sensor_data
        )

        print("CHECKING PREVIOUS BAG PIXELS")
        print("NO ARM COMMANDS", flush=True)

    def callback(self, msg):
        if self.count >= 3:
            return

        if msg.height <= 1:
            print("ERROR: Unorganized cloud")
            self.count = 3
            return

        fields = {f.name: f for f in msg.fields}

        if not all(
            name in fields and fields[name].datatype == 7
            for name in ("x", "y", "z")
        ):
            print("ERROR: XYZ Float32 missing")
            self.count = 3
            return

        dtype = np.dtype(
            ">f4" if msg.is_bigendian else "<f4"
        )

        xyz = np.stack([
            np.ndarray(
                (msg.height, msg.width),
                dtype=dtype,
                buffer=msg.data,
                offset=fields[name].offset,
                strides=(
                    msg.row_step,
                    msg.point_step
                )
            )
            for name in ("x", "y", "z")
        ], axis=-1)

        self.count += 1

        print("\n============================")
        print("RAW CLOUD SAMPLE", self.count)
        print("Cloud:", msg.width, "x", msg.height)
        print("Frame:", msg.header.frame_id)

        for label, (u, v, bag_z) in CONTACTS.items():

            if not (
                3 <= u < msg.width-3
                and 3 <= v < msg.height-3
            ):
                print(label, "OUTSIDE CLOUD")
                continue

            centre = xyz[v, u]

            patch = xyz[
                v-3:v+4,
                u-3:u+4
            ].reshape(-1, 3)

            valid = (
                np.isfinite(patch).all(axis=1)
                & (patch[:, 2] > 0.2)
                & (patch[:, 2] < 3.0)
            )

            points = patch[valid]

            print("\n", label, "PIXEL", (u, v))

            if len(points) == 0:
                print("NO VALID DEPTH")
                continue

            floor_z = float(
                np.median(points[:, 2])
            )

            range_m = float(np.median(
                np.linalg.norm(points, axis=1)
            ))

            print(
                "Valid nearby points:",
                len(points), "/49"
            )

            if np.isfinite(centre).all():
                print(
                    "Exact pixel optical Z:",
                    round(float(centre[2]), 4),
                    "m"
                )

            print(
                "Nearby median optical Z:",
                round(floor_z, 4), "m"
            )

            print(
                "Nearby median range:",
                round(range_m, 4), "m"
            )

            print(
                "Previous bag contact Z:",
                bag_z, "m"
            )

            print(
                "Floor minus previous bag Z:",
                round(floor_z-bag_z, 4),
                "m"
            )

        print("============================", flush=True)


rclpy.init()
node = Check()

try:
    deadline = time.monotonic() + 15

    while (
        rclpy.ok()
        and node.count < 3
        and time.monotonic() < deadline
    ):
        rclpy.spin_once(
            node, timeout_sec=0.2
        )
finally:
    node.destroy_node()
    rclpy.shutdown()
