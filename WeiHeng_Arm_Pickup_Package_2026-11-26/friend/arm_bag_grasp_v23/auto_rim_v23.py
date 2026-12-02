import cv2
import numpy as np


def detect_auto_rim(image, box):
    """
    Detect the continuous top boundary of a mostly
    uniform-colour bag body, excluding thin handles.

    Returns normalized rim endpoints and confidence,
    or None when the evidence is insufficient.
    """
    h, w = image.shape[:2]
    x1, y1, x2, y2 = map(float, box)
    bw, bh = x2-x1, y2-y1

    if bw < 65 or bh < 75:
        return None

    lab = cv2.cvtColor(image, cv2.COLOR_BGR2LAB)
    lab = lab.astype(np.float32)

    # Learn bag-body colour from its central lower
    # region, away from most handles and top edges.
    xa = max(0, int(x1+0.24*bw))
    xb = min(w, int(x1+0.76*bw))
    ya = max(0, int(y1+0.57*bh))
    yb = min(h, int(y1+0.85*bh))

    reference = lab[ya:yb, xa:xb]

    if reference.size < 300:
        return None

    reference_color = np.median(
        reference.reshape(-1, 3),
        axis=0
    )

    deviation = np.linalg.norm(
        reference-reference_color,
        axis=2
    )

    threshold = float(np.clip(
        np.percentile(deviation, 75)+13,
        30, 52
    ))

    difference = np.linalg.norm(
        lab-reference_color,
        axis=2
    )

    mask = (difference < threshold).astype(
        np.uint8
    )

    # Remove isolated pixels and fill small texture
    # gaps without connecting a large handle loop.
    mask = cv2.morphologyEx(
        mask,
        cv2.MORPH_OPEN,
        np.ones((3, 3), np.uint8)
    )
    mask = cv2.morphologyEx(
        mask,
        cv2.MORPH_CLOSE,
        np.ones((5, 5), np.uint8)
    )

    points = []
    strengths = []

    search_top = max(3, int(y1+0.035*bh))
    search_end = min(h-3, int(y1+0.60*bh))
    window = max(12, int(0.12*bh))
    above = max(8, int(0.045*bh))

    for u in np.arange(
        x1+0.17*bw,
        x1+0.83*bw,
        4.0
    ):
        x = int(round(u))
        if x < 4 or x >= w-4:
            continue

        col = np.mean(
            mask[:, x-3:x+4], axis=1
        )

        smooth = np.convolve(
            col,
            np.ones(window)/window,
            mode="same"
        )

        selected = None
        selected_strength = 0.0

        for y in range(search_top, search_end):
            if (
                y-above < 0
                or y+window >= h
            ):
                continue

            below_ratio = float(np.mean(
                col[y+3:y+window]
            ))
            above_ratio = float(np.mean(
                col[y-above:y-3]
            ))

            # The top of the body should transition
            # from mostly background/handle space
            # into a broad solid bag-body region.
            if (
                smooth[y] >= 0.70
                and below_ratio >= 0.70
                and above_ratio <= 0.48
            ):
                selected = y
                selected_strength = max(
                    0.0,
                    below_ratio-above_ratio
                )
                break

        if selected is not None:
            points.append((float(x), float(selected)))
            strengths.append(selected_strength)

    if len(points) < 9:
        return None

    pts = np.asarray(points, np.float64)
    rng = np.random.default_rng(230)

    tolerance = max(5.0, 0.025*bh)
    best = None

    # Robust fit allows a sloping rim even when
    # some columns contain clutter or graphics.
    for _ in range(160):
        a, b = rng.choice(
            len(pts), size=2, replace=False
        )

        dx = pts[b, 0]-pts[a, 0]
        if abs(dx) < 10:
            continue

        slope = (
            pts[b, 1]-pts[a, 1]
        )/dx

        if abs(slope) > 0.85:
            continue

        intercept = pts[a, 1]-slope*pts[a, 0]

        error = np.abs(
            pts[:, 1] -
            (slope*pts[:, 0]+intercept)
        )

        inliers = error < tolerance

        if best is None or (
            inliers.sum() > best.sum()
        ):
            best = inliers

    if best is None:
        return None

    count = int(best.sum())
    ratio = count/len(pts)

    if count < 9 or ratio < 0.65:
        return None

    inlier_points = pts[best]

    span = float(
        np.ptp(inlier_points[:, 0])
    )

    if span < 0.45*bw:
        return None

    slope, intercept = np.polyfit(
        inlier_points[:, 0],
        inlier_points[:, 1],
        1
    )

    if abs(slope) > 0.85:
        return None

    fit_error = float(np.median(
        np.abs(
            inlier_points[:, 1]
            - (
                slope*inlier_points[:, 0]
                + intercept
            )
        )
    ))

    if fit_error > tolerance:
        return None

    # Validate the visual transition across the
    # detected line, not only geometric agreement.
    changes = []

    for u, _ in inlier_points:
        x = int(round(u))
        y = int(round(slope*u+intercept))

        if (
            x < 3 or x >= w-3
            or y < 12 or y >= h-13
        ):
            continue

        upper = np.median(
            lab[y-11:y-4, x-2:x+3],
            axis=(0, 1)
        )
        lower = np.median(
            lab[y+5:y+12, x-2:x+3],
            axis=(0, 1)
        )

        changes.append(float(
            np.linalg.norm(lower-upper)
        ))

    contrast = (
        float(np.median(changes))
        if changes else 0.0
    )

    transition = float(np.median(
        np.asarray(strengths)[best]
    ))

    confidence = (
        0.55*ratio
        + 0.25*min(contrast/38.0, 1.0)
        + 0.20*min(transition, 1.0)
    )

    if confidence < 0.60:
        return None

    # Endpoints correspond to the width of the bag
    # body rather than the extreme bbox corners.
    ul = x1+0.15*bw
    ur = x1+0.85*bw

    vl = slope*ul+intercept
    vr = slope*ur+intercept

    if not (
        y1+0.01*bh <= vl <= y1+0.62*bh
        and y1+0.01*bh <= vr <= y1+0.62*bh
    ):
        return None

    return {
        "points": [
            (
                float((ul-x1)/bw),
                float((vl-y1)/bh)
            ),
            (
                float((ur-x1)/bw),
                float((vr-y1)/bh)
            )
        ],
        "confidence": round(
            confidence, 3
        ),
        "fit_error_px": round(
            fit_error, 2
        ),
        "support_columns": count,
        "colour_threshold": round(
            threshold, 1
        )
    }


def self_test():
    for name, colour, left_top, right_top in [
        ("white", (220, 222, 224), 95, 115),
        ("brown", (72, 112, 157), 125, 92)
    ]:
        image = np.full(
            (400, 640, 3),
            (75, 81, 87),
            np.uint8
        )

        polygon = np.asarray([
            [150, left_top],
            [395, right_top],
            [395, 345],
            [150, 345]
        ], np.int32)

        cv2.fillConvexPoly(
            image, polygon, colour
        )

        # Simulated thin handles.
        cv2.ellipse(
            image,
            (275, 96),
            (72, 76),
            0, 185, 355,
            colour, 5
        )

        # A printed graphic must not become the rim.
        cv2.circle(
            image, (270, 225),
            20, (25, 25, 25), -1
        )

        bbox = (135, 15, 415, 365)
        detected = detect_auto_rim(
            image, bbox
        )

        assert detected is not None, (
            name, "rim not detected"
        )

        p1, p2 = detected["points"]
        fx = (270-bbox[0]) / (
            bbox[2]-bbox[0]
        )
        fy = p1[1]+(
            (fx-p1[0])
            * (p2[1]-p1[1])
            / (p2[0]-p1[0])
        )
        predicted = (
            bbox[1]
            + fy*(bbox[3]-bbox[1])
        )

        actual = (
            left_top
            + (270-150)
            * (right_top-left_top)
            / (395-150)
        )

        error = abs(predicted-actual)

        assert error < 16, (
            name, "rim error", error
        )

        print(
            "PASS:", name,
            "rim_error_px:", round(error, 2),
            "confidence:",
            detected["confidence"]
        )

    print("AUTO_RIM_SELF_TEST_PASS")


if __name__ == "__main__":
    self_test()
