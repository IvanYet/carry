#!/usr/bin/env python3
"""
Bag face reconstruction v2.0
ROS2 Humble + Orbbec Astra Embedded S + YOLO

Outputs camera-optical-frame 3D surface candidates.
Never commands the arm.
"""

import argparse
import json
import time
from collections import Counter, deque
from datetime import datetime
from pathlib import Path

import cv2
import numpy as np
from auto_rim_v23 import detect_auto_rim

K_DEFAULT = (456.48538, 456.48538, 316.68106, 242.14217)
ZMIN, ZMAX = 0.28, 1.08
WIN = "BAG GRASP SURFACE V2.3 AUTO RIM"


def ts(msg):
    t = msg.header.stamp
    return t.sec + t.nanosec * 1e-9


def decode_rgb(msg):
    enc = msg.encoding.lower()
    h, w = msg.height, msg.width

    channels = {
        "rgb8": 3, "bgr8": 3,
        "rgba8": 4, "bgra8": 4
    }.get(enc)

    if channels is None:
        raise ValueError("Unsupported RGB encoding: " + enc)

    a = np.ndarray(
        (h, w, channels), np.uint8,
        buffer=msg.data,
        strides=(msg.step, channels, 1)
    ).copy()

    conversions = {
        "rgb8": cv2.COLOR_RGB2BGR,
        "rgba8": cv2.COLOR_RGBA2BGR,
        "bgra8": cv2.COLOR_BGRA2BGR
    }

    if enc in conversions:
        a = cv2.cvtColor(a, conversions[enc])

    # STEP31: Optional RGB horizontal alignment test.
    # Point-cloud XYZ is deliberately unchanged.
    import os
    if os.environ.get("BAG_RGB_MIRROR_TEST", "1") == "1":
        a = cv2.flip(a, 1)

    return a


def decode_xyz(msg):
    if msg.height <= 1:
        raise ValueError("Unorganized PointCloud2")

    fields = {f.name: f for f in msg.fields}
    dtype = np.dtype(
        ">f4" if msg.is_bigendian else "<f4"
    )

    xyz = []
    for name in ("x", "y", "z"):
        f = fields.get(name)
        if f is None or f.datatype != 7:
            raise ValueError("Invalid XYZ Float32 fields")

        a = np.ndarray(
            (msg.height, msg.width),
            dtype=dtype,
            buffer=msg.data,
            offset=int(f.offset),
            strides=(msg.row_step, msg.point_step)
        )
        xyz.append(a)

    out = np.stack(xyz, axis=-1).astype(np.float32)
    return out.copy()


def camera_ray(u, v, shape, k):
    h, w = shape[:2]
    fx, fy, cx, cy = k

    # Normal camera orientation: no pixel rotation.
    raw_u = u
    raw_v = v

    return np.array([
        (raw_u-cx)/fx,
        (raw_v-cy)/fy,
        1.0
    ], np.float64)


def fit_surface(xyz, box, k):
    h, w = xyz.shape[:2]
    x1, y1, x2, y2 = map(float, box)
    bw, bh = x2-x1, y2-y1

    if bw < 25 or bh < 35:
        return None, "BOX_TOO_SMALL"


    rng = np.random.default_rng(17)

    # Prefer the body rather than the handles.
    # Fall back to a wider region when the visible
    # body has shifted under perspective.
    bands = [
        (.15, .85, .43, .91),
        (.07, .93, .31, .94)
    ]

    samples = None
    pixels = None

    for xf1, xf2, yf1, yf2 in bands:
        xa = max(0, int(x1+xf1*bw))
        xb = min(w, int(x1+xf2*bw))
        ya = max(0, int(y1+yf1*bh))
        yb = min(h, int(y1+yf2*bh))

        if xb <= xa or yb <= ya:
            continue

        us = np.arange(xa, xb, 2)
        vs = np.arange(ya, yb, 2)
        uu, vv = np.meshgrid(us, vs)

        block = xyz[ya:yb:2, xa:xb:2]
        good = (
            np.isfinite(block).all(axis=2)
            & (block[:, :, 2] >= ZMIN)
            & (block[:, :, 2] <= ZMAX)
        )

        if good.sum() < 70:
            continue

        p = block[good].astype(np.float64)
        uv = np.stack(
            (uu[good], vv[good]), axis=1
        ).astype(np.float64)

        # Remove extreme near-depth outliers,
        # while allowing a genuine depth gradient.
        # STEP 26: Remove floor-level samples before RANSAC.
        # Valid only while camera pose remains unchanged.
        floor_n = np.array(
            [0.0292, -0.4769, -0.8785],
            dtype=np.float64
        )
        floor_n /= np.linalg.norm(floor_n)

        height_above_floor = 0.8145 + p @ floor_n

        foreground = (
            (height_above_floor >= 0.05)
            & (height_above_floor <= 0.40)
        )

        p, uv = p[foreground], uv[foreground]

        if len(p) < 70:
            continue

        # Apply the near-depth filter after removing the floor.
        near = float(np.percentile(p[:, 2], 10))
        keep = (
            (p[:, 2] >= near-0.03)
            & (p[:, 2] <= near+0.08)
        )

        p, uv = p[keep], uv[keep]

        if len(p) < 70:
            continue

        if len(p) > 3500:
            idx = rng.choice(
                len(p), 3500, replace=False
            )
            p, uv = p[idx], uv[idx]

        samples, pixels = p, uv
        break

    if samples is None:
        return None, "INSUFFICIENT_NEAR_DEPTH"

    p, uv = samples, pixels

    best = None
    best_count = 0

    # Fit the actual 3D bag surface, rather than
    # demanding that every upper pixel has depth.
    for _ in range(200):
        ids = rng.choice(len(p), 3, replace=False)
        a, b, c = p[ids]

        n = np.cross(b-a, c-a)
        norm = np.linalg.norm(n)

        if norm < 1e-8:
            continue

        n /= norm

        # A bag's camera-facing wall cannot be
        # almost edge-on to the optical axis.
        if abs(n[2]) < 0.30:
            continue

        residual = np.abs((p-a) @ n)
        keep = residual < 0.018
        count = int(keep.sum())

        if count > best_count:
            best_count = count
            best = keep

    if best is None or best_count < 65:
        return None, "NO_CONSISTENT_SURFACE"

    inliers = p[best]
    centre = np.mean(inliers, axis=0)

    # Refine the plane through all inliers.
    _, _, vh = np.linalg.svd(
        inliers-centre,
        full_matrices=False
    )
    normal = vh[-1]

    if normal[2] > 0:
        normal = -normal

    residual = np.abs((p-centre) @ normal)
    keep = residual < 0.023

    inliers = p[keep]
    uv_in = uv[keep]

    if len(inliers) < 65:
        return None, "INSUFFICIENT_PLANE_INLIERS"

    centre = np.mean(inliers, axis=0)

    _, _, vh = np.linalg.svd(
        inliers-centre,
        full_matrices=False
    )
    normal = vh[-1]

    if normal[2] > 0:
        normal = -normal

    residual = np.abs(
        (inliers-centre) @ normal
    )

    rmse = float(
        np.sqrt(np.mean(residual**2))
    )

    span_x = float(
        np.percentile(uv_in[:, 0], 95)
        - np.percentile(uv_in[:, 0], 5)
    )
    span_y = float(
        np.percentile(uv_in[:, 1], 95)
        - np.percentile(uv_in[:, 1], 5)
    )

    if (
        rmse > 0.018
        or span_x < 0.18*bw
        or span_y < 0.12*bh
    ):
        return None, "INSUFFICIENT_FACE_GEOMETRY"

    # Independent geometric registration check.
    # The point cloud must project back near its
    # own source image pixels.
    fx, fy, cx, cy = k
    pu = fx*inliers[:, 0]/inliers[:, 2]+cx
    pv = fy*inliers[:, 1]/inliers[:, 2]+cy

    reprojection = np.sqrt(
        (pu-uv_in[:, 0])**2
        + (pv-uv_in[:, 1])**2
    )
    reproj_median = float(
        np.median(reprojection)
    )

    if reproj_median > 12:
        return None, (
            "XYZ_INTRINSICS_MISMATCH:"
            f"{reproj_median:.1f}px"
        )

    return {
        "point": centre,
        "normal": normal,
        "rmse_m": rmse,
        "inlier_count": int(len(inliers)),
        "span_x_px": span_x,
        "span_y_px": span_y,
        "support_pixels": uv_in,
        "reprojection_median_px": reproj_median
    }, "SURFACE_FOUND"


def contact_at(xyz, box, k, plane, u, v):
    h, w = xyz.shape[:2]
    ray = camera_ray(u, v, xyz.shape, k)

    normal = plane["normal"]
    centre = plane["point"]
    denominator = float(normal @ ray)

    if abs(denominator) < 0.15:
        return None

    z = float(normal @ centre / denominator)

    if not (ZMIN <= z <= ZMAX):
        return None

    predicted = ray*z

    # First look for actual measured depth at
    # the proposed upper contact location.
    ui, vi = int(round(u)), int(round(v))
    xa, xb = max(0, ui-7), min(w, ui+8)
    ya, yb = max(0, vi-7), min(h, vi+8)

    patch = xyz[ya:yb, xa:xb].reshape(-1, 3)

    good = (
        np.isfinite(patch).all(axis=1)
        & (patch[:, 2] >= ZMIN)
        & (patch[:, 2] <= ZMAX)
    )

    patch = patch[good]

    if len(patch):
        residual = np.abs(
            (patch-centre) @ normal
        )
        patch = patch[residual < 0.022]

    if len(patch) >= 10:
        measured = np.median(patch, axis=0)

        if np.linalg.norm(
            measured-predicted
        ) < 0.05:
            return {
                "pixel": [ui, vi],
                "xyz_camera_m": [
                    round(float(a), 5)
                    for a in measured
                ],
                "method": "DIRECT_MEASUREMENT",
                "depth_support_pixels": int(
                    len(patch)
                )
            }

    # No direct upper depth: estimate from the
    # measured lower/middle bag-face plane.
    support = plane["support_pixels"]
    d = np.sqrt(
        (support[:, 0]-u)**2
        + (support[:, 1]-v)**2
    )
    nearest = float(np.min(d))

    _, y1, _, y2 = box
    bh = max(y2-y1, 1.0)

    # Do not extrapolate excessively far from
    # actual measured bag-surface support.
    if nearest > 0.48*bh:
        return None

    return {
        "pixel": [ui, vi],
        "xyz_camera_m": [
            round(float(a), 5)
            for a in predicted
        ],
        "method": "PLANE_ESTIMATE",
        "nearest_measured_pixel_distance":
            round(nearest, 2),
        "depth_support_pixels": 0
    }


def estimate(xyz, box, k, rim_points=None):
    if rim_points is None or len(rim_points) != 2:
        return {
            "status": "AUTO_RIM_UNCERTAIN",
            "left": None,
            "right": None,
            "plane_rmse_m": None,
            "plane_inliers": 0,
            "surface_normal_camera_xyz": None,
            "reprojection_median_px": None,
            "motion_authorized": False
        }

    plane, reason = fit_surface(xyz, box, k)

    result = {
        "status": reason,
        "left": None,
        "right": None,
        "plane_rmse_m": None,
        "plane_inliers": 0,
        "surface_normal_camera_xyz": None,
        "reprojection_median_px": None,
        "motion_authorized": False
    }

    if plane is None:
        return result

    x1, y1, x2, y2 = map(float, box)
    bw, bh = x2-x1, y2-y1

    result.update({
        "plane_rmse_m": round(
            plane["rmse_m"], 5
        ),
        "plane_inliers": plane["inlier_count"],
        "surface_normal_camera_xyz": [
            round(float(a), 5)
            for a in plane["normal"]
        ],
        "reprojection_median_px": round(
            plane["reprojection_median_px"], 3
        )
    })


    # EXPERIMENTAL FLOOR-PLANE REJECTION
    # Valid only for the unchanged calibrated camera pose.
    floor_normal = np.array(
        [0.0292, -0.4769, -0.8785],
        dtype=np.float64
    )
    surface_normal = np.asarray(
        plane["normal"], dtype=np.float64
    )

    floor_normal /= np.linalg.norm(floor_normal)
    surface_normal /= np.linalg.norm(surface_normal)

    similarity = np.clip(
        abs(float(np.dot(
            floor_normal, surface_normal
        ))),
        0.0, 1.0
    )

    angle_deg = float(np.degrees(
        np.arccos(similarity)
    ))

    result["floor_normal_separation_deg"] = (
        round(angle_deg, 2)
    )

    if angle_deg < 20.0:
        result["status"] = "REJECTED_FLOOR_PLANE"
        result["left"] = None
        result["right"] = None
        return result

    for side, fraction in (
        ("left", .26),
        ("right", .74)
    ):
        u = x1+fraction*bw

        (ax, ay), (bx, by) = rim_points

        if abs(bx-ax) < 0.10:
            continue

        rim_fraction = (
            ay+(fraction-ax)
            * (by-ay)/(bx-ax)
        )

        # 12 mm below the real bag-body opening,
        # scaled using fitted surface distance.
        surface_z = max(
            float(plane["point"][2]), 0.28
        )
        inward_px = float(np.clip(
            k[1]*0.012/surface_z,
            4.0, 27.0
        ))

        v = (
            y1+rim_fraction*bh+inward_px
        )

        result[side] = contact_at(
            xyz, box, k, plane, u, v
        )

    valid = [
        result["left"], result["right"]
    ]

    if all(valid):
        methods = [
            p["method"] for p in valid
        ]
        result["status"] = (
            "BOTH_CONTACTS_MEASURED"
            if all(
                m == "DIRECT_MEASUREMENT"
                for m in methods
            )
            else "BOTH_CONTACTS_ESTIMATED"
        )
    elif any(valid):
        result["status"] = "ONE_CONTACT_ONLY"
    else:
        result["status"] = "NO_SAFE_CONTACT_GEOMETRY"

    # Even a valid perception result is not a
    # complete, collision-checked grasp pose.
    return result


def test_synthetic():
    h, w = 400, 640
    yy, xx = np.indices((h, w))

    k = K_DEFAULT

    rayx = (w-1-xx-k[2])/k[0]
    rayy = (h-1-yy-k[3])/k[1]

    # A genuinely slanted 3D plane.
    n = np.array([.30, -.06, -.952], np.float64)
    n /= np.linalg.norm(n)
    p0 = np.array([0, 0, .65])

    z = float(n @ p0) / (
        n[0]*rayx+n[1]*rayy+n[2]
    )

    xyz = np.stack(
        (rayx*z, rayy*z, z),
        axis=-1
    ).astype(np.float32)

    box = (180, 35, 385, 310)

    # Upper bag depth is absent. Only the lower
    # section has actual bag-surface measurements.
    valid = (
        (xx >= 205) & (xx <= 360)
        & (yy >= 190) & (yy <= 295)
    )

    xyz[~valid] = np.nan

    result = estimate(xyz, box, k, [(0.15, 0.20), (0.85, 0.20)])

    assert result["left"] is not None, result
    assert result["right"] is not None, result

    assert (
        result["left"]["method"]
        == "PLANE_ESTIMATE"
    ), result

    print(
        "PASS: recover both upper contact points "
        "using lower-face depth"
    )

    empty = np.full_like(xyz, np.nan)
    result2 = estimate(empty, box, k, [(0.15, 0.20), (0.85, 0.20)])

    assert (
        result2["left"] is None
        and result2["right"] is None
    )

    print(
        "PASS: reject surfaces with no depth"
    )
    print("SELF_TEST_PASS")


def replay(folder):
    folder = Path(folder).expanduser()
    paths = sorted(folder.glob("auto_*.npz"))

    if not paths:
        print("NO_SNAPSHOTS_FOUND:", folder)
        return

    print("\n=== REAL SNAPSHOT REPLAY ===")
    counts = Counter()

    for path in paths:
        with np.load(path) as data:
            xyz = data["xyz"]
            box = data["box"]
            points = data["rim_points"].tolist()

        result = estimate(
            xyz, box, K_DEFAULT, points
        )

        counts[result["status"]] += 1

        print(
            path.name[:49],
            "=>", result["status"],
            "| inliers:", result["plane_inliers"],
            "| RMSE:", result["plane_rmse_m"],
            "| reprojection:",
            result["reprojection_median_px"]
        )

    print("REPLAY_COUNTS:", dict(counts))


def run(args):
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Image, PointCloud2, CameraInfo
    from std_msgs.msg import String
    from ultralytics import YOLO

    model = YOLO(str(
        Path(args.model).expanduser()
    ))

    class Vision(Node):
        def __init__(self):
            super().__init__(
                "arm_bag_grasp_surface_v2"
            )

            self.rgbs = deque(maxlen=8)
            self.clouds = deque(maxlen=8)
            self.k = None
            self.box = None
            self.rim_points = []
            self.auto_rim_state = None
            self.last_frame = None
            self.last_record = None
            self.quit = False
            self.counts = Counter()

            self.pub = self.create_publisher(
                String,
                "/task1/arm_camera/bag_grasp_candidates",
                10
            )

            self.create_subscription(
                Image,
                "/arm_camera/color/image_raw",
                self.rgb_cb,
                qos_profile_sensor_data
            )
            self.create_subscription(
                PointCloud2,
                "/arm_camera/depth/color/points",
                self.cloud_cb,
                qos_profile_sensor_data
            )
            self.create_subscription(
                CameraInfo,
                "/arm_camera/color/camera_info",
                self.info_cb,
                qos_profile_sensor_data
            )

            cv2.namedWindow(
                WIN, cv2.WINDOW_NORMAL
            )
            cv2.setMouseCallback(
                WIN, self.mouse
            )

            self.log = Path(
                "grasp_surface_v2_"
                + datetime.now().strftime(
                    "%Y%m%d_%H%M%S"
                ) + ".jsonl"
            ).open("w")

            print(
                "LOG:", self.log.name,
                flush=True
            )

        def rgb_cb(self, msg):
            self.rgbs.append(
                (ts(msg), time.monotonic(), msg)
            )

        def cloud_cb(self, msg):
            self.clouds.append(
                (ts(msg), time.monotonic(), msg)
            )

        def info_cb(self, msg):
            self.k = (
                float(msg.k[0]),
                float(msg.k[4]),
                float(msg.k[2]),
                float(msg.k[5])
            )

        def mouse(self, event, x, y, flags, param):
            if (
                event != cv2.EVENT_LBUTTONDOWN
                or self.box is None
            ):
                return

            x1, y1, x2, y2 = self.box

            if not (
                x1 <= x <= x2
                and y1 <= y <= y2
            ):
                return

            if len(self.rim_points) >= 2:
                self.rim_points = []

            fx = (x-x1)/max(x2-x1, 1)
            fy = (y-y1)/max(y2-y1, 1)

            self.rim_points.append(
                (fx, fy)
            )

            print(
                "RIM_POINT:",
                len(self.rim_points),
                flush=True
            )

        def next_pair(self):
            if not self.rgbs or not self.clouds:
                return None

            options = [
                (
                    abs(a[0]-b[0]),
                    i, j
                )
                for i, a in enumerate(self.rgbs)
                for j, b in enumerate(self.clouds)
            ]

            delta, i, j = min(options)

            if delta > 0.045:
                return None

            a = self.rgbs[i]
            b = self.clouds[j]

            if (
                time.monotonic()
                - max(a[1], b[1]) > .30
            ):
                self.rgbs.clear()
                self.clouds.clear()
                return None

            for _ in range(i+1):
                self.rgbs.popleft()
            for _ in range(j+1):
                self.clouds.popleft()

            return a[2], b[2], delta

        def process(self):
            pair = self.next_pair()

            if pair is None or self.k is None:
                return

            rgbmsg, cloudmsg, delta = pair

            record = {
                "status": "UNPROCESSED",
                "rgb_cloud_delta_ms":
                    round(delta*1000, 2),
                "motion_authorized": False,
                "coordinate_frame":
                    cloudmsg.header.frame_id
            }

            image = None

            try:
                image = decode_rgb(rgbmsg)
                xyz = decode_xyz(cloudmsg)

                self.last_frame = image.copy()

                if image.shape[:2] != xyz.shape[:2]:
                    record["status"] = (
                        "STREAM_SHAPE_MISMATCH"
                    )
                    raise ValueError(
                        "RGB and XYZ dimensions differ"
                    )

                pred = model.predict(
                    image,
                    conf=args.conf,
                    imgsz=640,
                    verbose=False
                )[0]

                detections = []

                for box in pred.boxes:
                    cls = int(box.cls[0])

                    if str(pred.names[cls]).lower().replace(
                        " ", "_"
                    ) != "paper_bag":
                        continue

                    detections.append(
                        box.xyxy[0]
                        .cpu().numpy().tolist()
                    )

                self.box = None

                if len(detections) == 0:
                    record["status"] = "NO_BAG_RGB"

                elif len(detections) > 1:
                    record["status"] = (
                        "MULTIPLE_BAGS_NEED_SELECTION"
                    )
                    self.rim_points = []

                else:
                    box = detections[0]
                    self.box = box

                    cv2.rectangle(
                        image,
                        (int(box[0]), int(box[1])),
                        (int(box[2]), int(box[3])),
                        (0, 255, 255), 2
                    )

                    automatic = detect_auto_rim(
                        image, box
                    )

                    if automatic is not None:
                        new_points = np.asarray(
                            automatic["points"],
                            dtype=np.float64
                        )

                        old = self.auto_rim_state

                        if (
                            old is not None
                            and np.max(
                                np.abs(new_points-old)
                            ) < 0.16
                        ):
                            self.auto_rim_state = (
                                0.65*old
                                + 0.35*new_points
                            )
                        else:
                            self.auto_rim_state = (
                                new_points
                            )
                    else:
                        self.auto_rim_state = None

                    if len(self.rim_points) == 2:
                        selected_rim = self.rim_points
                        rim_mode = "MANUAL"
                    elif len(self.rim_points) == 1:
                        selected_rim = None
                        rim_mode = "WAITING_FOR_P2"
                    elif self.auto_rim_state is not None:
                        selected_rim = (
                            self.auto_rim_state.tolist()
                        )
                        rim_mode = "AUTO"
                    else:
                        selected_rim = None
                        rim_mode = "AUTO_UNCERTAIN"

                    result = estimate(
                        xyz,
                        box,
                        self.k,
                        selected_rim
                    )

                    record.update(result)
                    record["rim_mode"] = rim_mode
                    record["auto_rim_confidence"] = (
                        automatic["confidence"]
                        if automatic else None
                    )
                    record["auto_rim_fit_error_px"] = (
                        automatic["fit_error_px"]
                        if automatic else None
                    )
                    record["rim_points_used"] = (
                        selected_rim
                    )

                    for side, color in (
                        ("left", (0, 255, 255)),
                        ("right", (255, 255, 0))
                    ):
                        target = result[side]
                        if target is None:
                            continue

                        u, v = target["pixel"]

                        cv2.circle(
                            image, (u, v), 8,
                            color, 2
                        )

                        cv2.putText(
                            image,
                            side.upper(),
                            (u+8, v-8),
                            cv2.FONT_HERSHEY_SIMPLEX,
                            .47, color, 2
                        )

                    if selected_rim is not None:
                        (ax, ay), (bx, by) = (
                            selected_rim
                        )
                        x1, y1, x2, y2 = box
                        p1 = (
                            int(x1+ax*(x2-x1)),
                            int(y1+ay*(y2-y1))
                        )
                        p2 = (
                            int(x1+bx*(x2-x1)),
                            int(y1+by*(y2-y1))
                        )
                        cv2.line(
                            image, p1, p2,
                            (255, 0, 255), 2
                        )

                    cv2.putText(
                        image,
                        "RIM: "+rim_mode,
                        (8, 48),
                        cv2.FONT_HERSHEY_SIMPLEX,
                        .52,
                        (255, 255, 255), 2
                    )

            except Exception as exc:
                record["error"] = repr(exc)

                if record["status"] == "UNPROCESSED":
                    record["status"] = (
                        "PROCESSING_ERROR"
                    )

                print(
                    "PROCESSING_ERROR:",
                    repr(exc), flush=True
                )

            self.last_record = record
            self.counts[record["status"]] += 1

            output = {
                "timestamp_unix": round(
                    time.time(), 3
                ),
                **record
            }

            line = json.dumps(output)
            self.log.write(line+"\n")
            self.log.flush()

            msg = String()
            msg.data = line
            self.pub.publish(msg)

            if image is not None:
                cv2.putText(
                    image,
                    record["status"],
                    (8, 25),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    .55, (0, 255, 255), 2
                )
                cv2.putText(
                    image,
                    "R=reset rim | S=save | Q=quit",
                    (8, image.shape[0]-12),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    .42, (255, 255, 255), 1
                )
                cv2.imshow(WIN, image)
                self.last_frame = image

        def keys(self):
            key = cv2.waitKey(1) & 0xff

            if key == ord("q"):
                self.quit = True

            if key == ord("r"):
                self.rim_points = []
                print(
                    "AUTO RIM MODE", flush=True
                )

            if (
                key == ord("s")
                and self.last_frame is not None
            ):
                folder = Path("captures")
                folder.mkdir(exist_ok=True)

                name = datetime.now().strftime(
                    "%Y%m%d_%H%M%S_%f"
                )

                cv2.imwrite(
                    str(folder/(name+".png")),
                    self.last_frame
                )
                (folder/(name+".json")).write_text(
                    json.dumps(
                        self.last_record,
                        indent=2
                    )
                )

                print(
                    "SAVED_CAPTURE:", name,
                    flush=True
                )

    rclpy.init()
    node = Vision()
    begin = time.monotonic()

    try:
        while rclpy.ok() and not node.quit:
            rclpy.spin_once(
                node, timeout_sec=.03
            )
            node.process()
            node.keys()

            if (
                args.seconds > 0
                and time.monotonic()-begin
                >= args.seconds
            ):
                break

    except KeyboardInterrupt:
        pass

    finally:
        print(
            "FINAL_COUNTS:",
            dict(node.counts)
        )
        node.log.close()
        node.destroy_node()
        rclpy.shutdown()
        cv2.destroyAllWindows()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--self-test", action="store_true"
    )
    parser.add_argument(
        "--replay", default=""
    )
    parser.add_argument(
        "--run", action="store_true"
    )
    parser.add_argument(
        "--model",
        default=str(
            Path.home()
            / "Desktop/robocup-v1-main/models/"
            "best_task1_yolo26.pt"
        )
    )
    parser.add_argument(
        "--conf", type=float, default=.40
    )
    parser.add_argument(
        "--seconds", type=float, default=120
    )
    args = parser.parse_args()

    if args.self_test:
        test_synthetic()
    elif args.replay:
        replay(args.replay)
    elif args.run:
        run(args)
    else:
        parser.print_help()


if __name__ == "__main__":
    main()
