#!/usr/bin/env python3
"""
Orbbec v2.3 -> arm base coordinate probe.

READ ONLY:
- No serial connection
- No motor commands
- No gripper commands
- No movement authorization

Currently uses latest TF, suitable for testing
with a stationary simulated arm posture.
"""

import json
import math
import time
from pathlib import Path
from datetime import datetime

import rclpy
from rclpy.node import Node
from rclpy.time import Time
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener

INPUT_TOPIC = (
    "/task1/arm_camera/bag_grasp_candidates"
)

OUTPUT_TOPIC = (
    "/arm_orbbec/contacts_base_readonly"
)

EXPECTED_FRAME = "arm_camera_color_optical_frame"


def valid_point(record):
    if not isinstance(record, dict):
        return None

    xyz = record.get("xyz_camera_m")

    if not isinstance(xyz, (list, tuple)):
        return None

    if len(xyz) != 3:
        return None

    try:
        p = [float(x) for x in xyz]
    except (TypeError, ValueError):
        return None

    if not all(math.isfinite(x) for x in p):
        return None

    return p


def cross(a, b):
    return [
        a[1]*b[2] - a[2]*b[1],
        a[2]*b[0] - a[0]*b[2],
        a[0]*b[1] - a[1]*b[0]
    ]


def transform_xyz(t, xyz):
    p = xyz

    rotation = t.transform.rotation
    translation = t.transform.translation

    q = [
        rotation.x,
        rotation.y,
        rotation.z,
        rotation.w
    ]

    magnitude = math.sqrt(
        sum(v*v for v in q)
    )

    if magnitude < 0.5:
        raise ValueError("Invalid quaternion")

    q = [v/magnitude for v in q]

    qvector = q[:3]
    qw = q[3]

    temp = cross(qvector, p)
    temp = [2*v for v in temp]

    correction = cross(qvector, temp)

    rotated = [
        p[i] + qw*temp[i] + correction[i]
        for i in range(3)
    ]

    return [
        rotated[0] + translation.x,
        rotated[1] + translation.y,
        rotated[2] + translation.z
    ]


def fmt(p):
    return (
        f"X={p[0]:+.4f} "
        f"Y={p[1]:+.4f} "
        f"Z={p[2]:+.4f} m"
    )


class V23BaseProbe(Node):
    def __init__(self):
        super().__init__(
            "v23_to_arm_base_readonly"
        )

        self.buffer = Buffer()
        self.listener = TransformListener(
            self.buffer, self
        )

        self.publisher = self.create_publisher(
            String,
            OUTPUT_TOPIC,
            10
        )

        self.create_subscription(
            String,
            INPUT_TOPIC,
            self.on_detection,
            10
        )

        self.last_report = 0.0
        self.last_print = 0.0   # 28 Nov: console printing stays at 1 Hz

        folder = (
            Path.home()
            / "arm_orbbec_integration/results"
        )
        folder.mkdir(
            parents=True, exist_ok=True
        )

        name = datetime.now().strftime(
            "contacts_%Y%m%d_%H%M%S.jsonl"
        )

        self.path = folder / name
        self.log = self.path.open(
            "a", encoding="utf-8"
        )

        self.get_logger().info(
            "Orbbec v2.3 to arm base started"
        )
        self.get_logger().info(
            "LOG FILE: " + str(self.path)
        )
        self.get_logger().warning(
            "READ ONLY - MOTOR MOVEMENT DISABLED"
        )

    def on_detection(self, msg):
        now = time.monotonic()

        # 28 Nov (user): was 1.0 s = only ONE detector frame per second was converted
        # (22 of 357 measured frames in the 16:00 search). Now up to 20 Hz; the console
        # printing below stays at 1 Hz. Backup: CONVERTER_RATE_ORIGINAL_BACKUP_20261128
        if now-self.last_report < 0.05:
            return

        self.last_report = now
        show = now-self.last_print >= 1.0
        if show:
            self.last_print = now

        try:
            data = json.loads(msg.data)
        except (TypeError, json.JSONDecodeError):
            self.get_logger().warning(
                "Invalid v2.3 JSON message"
            )
            return

        status = data.get("status", "UNKNOWN")

        left = data.get("left")
        right = data.get("right")

        l_cam = valid_point(left)
        r_cam = valid_point(right)

        if l_cam is None or r_cam is None:
            if show:
                self.get_logger().info(
                    f"V2.3: {status} | "
                    "Two valid contact points not available"
                )
            return

        frame = data.get("coordinate_frame")

        if frame != EXPECTED_FRAME:
            self.get_logger().warning(
                "Unexpected source frame: "
                + str(frame)
            )
            return

        try:
            tf = self.buffer.lookup_transform(
                "base_link",
                frame,
                Time()
            )
        except Exception as exc:
            self.get_logger().warning(
                "TF unavailable: " + str(exc)
            )
            return

        l_base = transform_xyz(tf, l_cam)
        r_base = transform_xyz(tf, r_cam)

        left_method = left.get("method")
        right_method = right.get("method")

        separation = math.dist(
            l_base, r_base
        )

        confidence = data.get(
            "auto_rim_confidence"
        )
        rmse = data.get("plane_rmse_m")
        sync_ms = data.get(
            "rgb_cloud_delta_ms"
        )

        result = {
            "status": status,
            "frame": "base_link",
            "left_camera_xyz_m": l_cam,
            "right_camera_xyz_m": r_cam,
            "left_base_xyz_m": l_base,
            "right_base_xyz_m": r_base,
            "left_method": left_method,
            "right_method": right_method,
            "separation_m": round(
                separation, 5
            ),
            "rim_confidence": confidence,
            "plane_rmse_m": rmse,
            "rgb_cloud_delta_ms": sync_ms,
            "uses_latest_tf": True,
            "camera_mount_calibrated": False,
            "arm_position_live": False,
            "motion_authorized": False
        }

        output = String()
        output.data = json.dumps(result)

        self.publisher.publish(output)

        self.log.write(
            json.dumps(result) + "\n"
        )
        self.log.flush()

        if not show:
            return

        print()
        print("=" * 58)
        print("ORBBEC V2.3 -> ARM BASE")
        print("=" * 58)
        print("STATUS:", status)
        print("RIM CONFIDENCE:", confidence)
        print("PLANE RMSE (m):", rmse)
        print("RGB/CLOUD DELTA (ms):", sync_ms)

        print()
        print("LEFT CONTACT")
        print("  CAMERA:", fmt(l_cam))
        print("  BASE:  ", fmt(l_base))
        print("  METHOD:", left_method)

        print()
        print("RIGHT CONTACT")
        print("  CAMERA:", fmt(r_cam))
        print("  BASE:  ", fmt(r_base))
        print("  METHOD:", right_method)

        print()
        print(
            f"CONTACT SEPARATION: "
            f"{separation*100:.2f} cm"
        )

        if (
            left_method != "DIRECT_MEASUREMENT"
            or right_method != "DIRECT_MEASUREMENT"
        ):
            print(
                "WARNING: At least one contact "
                "is a surface estimate."
            )

        print(
            "MODEL / CAMERA CALIBRATION: "
            "NOT VERIFIED"
        )
        print("ARM MOVEMENT: DISABLED")
        print("=" * 58, flush=True)

    def destroy_node(self):
        self.log.close()
        super().destroy_node()


def main():
    rclpy.init()
    node = V23BaseProbe()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
