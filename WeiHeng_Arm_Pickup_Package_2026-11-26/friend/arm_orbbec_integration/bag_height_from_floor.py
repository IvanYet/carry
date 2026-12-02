import json
import math
import time
import rclpy
from rclpy.node import Node
from std_msgs.msg import String

# Measured floor plane in camera optical coordinates.
# Valid only while the physical camera pose remains unchanged.
NORMAL = (0.0292, -0.4769, -0.8785)
FLOOR_DISTANCE = 0.8145

class BagHeight(Node):
    def __init__(self):
        super().__init__("bag_height_from_floor")
        self.done = False
        self.create_subscription(
            String,
            "/task1/arm_camera/bag_grasp_candidates",
            self.callback,
            10
        )
        print("Waiting for bag detection...")
        print("READ ONLY - NO ARM MOVEMENT", flush=True)

    def callback(self, msg):
        try:
            data = json.loads(msg.data)
        except json.JSONDecodeError:
            return

        if data.get("coordinate_frame") != \
                "arm_camera_color_optical_frame":
            print("Unexpected coordinate frame")
            self.done = True
            return

        if not data.get("left") or not data.get("right"):
            return

        print("\nSTATUS:", data.get("status"))

        for side in ("left", "right"):
            point = data[side]["xyz_camera_m"]

            height = (
                sum(a*b for a, b in zip(NORMAL, point))
                + FLOOR_DISTANCE
            )

            distance = math.sqrt(
                sum(a*a for a in point)
            )

            print(
                side.upper(),
                "range: %.1f cm" % (distance*100),
                "height: %.1f cm" % (height*100)
            )

        self.done = True

rclpy.init()
node = BagHeight()

try:
    deadline = time.monotonic() + 20

    while (
        rclpy.ok()
        and not node.done
        and time.monotonic() < deadline
    ):
        rclpy.spin_once(node, timeout_sec=0.2)

    if not node.done:
        print("No complete bag detection received")
finally:
    node.destroy_node()
    rclpy.shutdown()
