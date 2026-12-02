#!/usr/bin/env python3

import math
import time
import sys
import select
import serial

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import String


PORT = (
    "/dev/serial/by-id/"
    "usb-Espressif_USB_JTAG_serial_debug_unit_"
    "50:78:7D:17:3B:84-if00"
)

BAUD = 115200

JOINT_NAMES = [
    "base_joint",
    "joint_1",
    "joint_2",
    "joint_3",
    "joint_4",
    "left_finger_joint"
]

LIMITS = [
    (0.02, 2.65),
    (-1.60, 0.30),
    (-1.23, 1.60),
    (-1.54, 1.26),
    (-1.55, 3.14),
    (0.00, 0.04)
]


class ESP32Bridge(Node):

    def __init__(self):
        super().__init__("esp32_joint_state_bridge")

        self.joint_pub = self.create_publisher(
            JointState,
            "/arm_pose_preview/joint_states",
            10
        )

        self.status_pub = self.create_publisher(
            String,
            "/arm_hardware/status",
            10
        )

        self.last_state = None
        self.last_rx = time.monotonic()


        self.stale_reported = False
        self.homing_requested = False
        self.last_error = None
        self.last_j_print = 0.0

        self.get_logger().info(
            "ESP32 HARDWARE BRIDGE STARTED"
        )

        self.get_logger().info(
            "Native Arm_v3 commands enabled: H, A, P, X, R, M, G, V, Q, E, T, ?."
        )

    def publish_status(self, value):
        msg = String()
        msg.data = value
        self.status_pub.publish(msg)

    def process_line(self, line):

        parts = line.strip().split()

        if not parts:
            return

        if parts[0] == "J":
            print("[ESP32 J] " + line.strip(), flush=True)

        if parts[0] == "J":
            print("[ESP32 J] " + line.strip(), flush=True)

        if parts[0] == "J":
            print("[ESP32 J] " + line.strip(), flush=True)

        if parts[0] in ("I", "F"):
            print("[ESP32] " + line.strip(), flush=True)

            if parts[0] == "F":
                self.get_logger().error(line.strip())

            return

        if parts[0] != "J" or len(parts) != 8:
            return

        try:
            state = int(parts[1])
            positions = [float(x) for x in parts[2:8]]
        except ValueError:
            return

        if state not in (0, 1, 2, 3):
            return

        if not all(math.isfinite(x) for x in positions):
            return

        self.last_rx = time.monotonic()
        self.stale_reported = False

        previous = self.last_state

        if state != previous:
            self.get_logger().info(
                f"ESP32 state: {previous} -> {state}"
            )

        self.last_state = state

        if state == 0 and previous == 1:
            self.homing_requested = False

        if state == 2:
            self.homing_requested = False

        self.publish_status(
            f"state={state}; homed={state == 2}; source=ESP32"
        )

        # Never publish provisional or unhomed positions.
        if state != 2:
            return

        for name, value, limits in zip(
            JOINT_NAMES, positions, LIMITS
        ):

            lower, upper = limits

            tolerance = 0.002 if name == "left_finger_joint" else 0.03

            if value < lower - tolerance or value > upper + tolerance:

                error = f"{name} outside limits: {value:.5f}"

                if error != self.last_error:
                    self.get_logger().error(error)
                    self.last_error = error

                self.publish_status("INVALID: joint limit violation")
                return

        self.last_error = None

        msg = JointState()

        msg.header.stamp = (
            self.get_clock().now().to_msg()
        )

        msg.name = JOINT_NAMES
        msg.position = positions

        self.joint_pub.publish(msg)

    def check_timeout(self):

        if time.monotonic() - self.last_rx > 1.0:

            if not self.stale_reported:

                self.get_logger().error(
                    "ESP32 feedback timeout"
                )

                self.publish_status(
                    "STALE: no recent ESP32 feedback"
                )

                self.stale_reported = True


def main():

    rclpy.init()

    node = ESP32Bridge()
    ser = None

    try:

        ser = serial.Serial()

        ser.port = PORT
        ser.baudrate = BAUD
        ser.timeout = 0.10
        ser.dtr = False
        ser.rts = False
        ser.exclusive = True

        ser.open()

        node.get_logger().info(
            f"Connected to ESP32: {PORT}"
        )

        print("")
        print("========== ESP32 HARDWARE BRIDGE ==========")
        print("H  = Home all joints (physical movement)")
        print("?  = Firmware configuration/status")
        print("E  = Encoder diagnostics")
        print("X  = Stop/abort homing")
        print("Ctrl+C = Exit bridge")
        print("===========================================")
        print("")

        while rclpy.ok():

            raw = ser.readline()

            if raw:
                line = raw.decode(
                    "utf-8", errors="ignore"
                )
                node.process_line(line)

            node.check_timeout()

            # Interactive commands through the SAME serial connection.
            if sys.stdin.isatty():

                ready, _, _ = select.select(
                    [sys.stdin], [], [], 0
                )

                if ready:

                    command = sys.stdin.readline().strip().upper()

                    if command == "H":

                        if node.last_state == 1:
                            print(
                                "H BLOCKED: ESP32 is already homing; wait or send X.",
                                flush=True
                            )

                        elif node.homing_requested:
                            print(
                                "H already requested. Wait for completion.",
                                flush=True
                            )

                        else:
                            ser.write(b"H\n")
                            ser.flush()
                            node.homing_requested = True

                            print(
                                "[PC -> ESP32] H SENT",
                                flush=True
                            )

                    elif command and command.split(maxsplit=1)[0] in ("?", "Q", "E", "X", "A", "P", "R", "M", "G", "V", "T"):

                        ser.write((command + "\n").encode())
                        ser.flush()

                        print(
                            f"[PC -> ESP32] {command}",
                            flush=True
                        )

                    elif command:
                        print(
                            "Rejected. Allowed: native Arm_v3 commands H, A, P, X, R, M, G, V, Q, E, T, ?.",
                            flush=True
                        )

            rclpy.spin_once(
                node, timeout_sec=0.0
            )

    except KeyboardInterrupt:
        pass

    except Exception as exc:
        node.get_logger().error(str(exc))

    finally:

        if ser is not None and ser.is_open:
            ser.close()

        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
