"""Pointing gesture -> chosen bag. Pure maths (no ROS), so it is unit-testable.

Input keypoints are COCO-17 indices (YOLO pose) already turned into 3-D points in the
map frame (x, y forward/left on the floor plane, z up, floor at z = floor_z).
"""
import math

L_SHOULDER, R_SHOULDER, L_ELBOW, R_ELBOW, L_WRIST, R_WRIST = 5, 6, 7, 8, 9, 10
ARMS = (('left', L_SHOULDER, L_ELBOW, L_WRIST), ('right', R_SHOULDER, R_ELBOW, R_WRIST))

MIN_ELBOW_DEG = 140.0      # straight arm
MIN_REACH_M = 0.25         # wrist this far from the shoulder (horizontally)
MIN_DROP_M = 0.05          # wrist below the shoulder: pointing down at the floor
MAX_FLOOR_HIT_M = 5.0      # ignore rays that hit the floor absurdly far away
MAX_BAG_ANGLE_DEG = 25.0   # a bag must lie within this angle of the pointing direction


def _sub(a, b):
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def _norm(v):
    return math.sqrt(sum(c * c for c in v))


def _angle_deg(u, v):
    nu, nv = _norm(u), _norm(v)
    if nu < 1e-9 or nv < 1e-9:
        return 180.0
    c = max(-1.0, min(1.0, sum(a * b for a, b in zip(u, v)) / (nu * nv)))
    return math.degrees(math.acos(c))


def pointing_ray(kp, floor_z=0.0):
    """kp: {index: (x, y, z)} in the map frame. Returns the best pointing arm as
    dict(side, origin=(x, y, z) shoulder, wrist, dir_xy=(dx, dy) unit, floor_hit=(x, y), score)
    or None when nobody is clearly pointing."""
    best = None
    for side, s_i, e_i, w_i in ARMS:
        if not all(i in kp for i in (s_i, e_i, w_i)):
            continue
        s, e, w = kp[s_i], kp[e_i], kp[w_i]
        elbow = 180.0 - _angle_deg(_sub(e, s), _sub(w, e))   # 180 = perfectly straight
        sw = _sub(w, s)
        reach = math.hypot(sw[0], sw[1])
        drop = s[2] - w[2]
        if elbow < MIN_ELBOW_DEG or reach < MIN_REACH_M or drop < MIN_DROP_M:
            continue
        t = (floor_z - s[2]) / (w[2] - s[2])          # along shoulder->wrist, wrist at t = 1
        if t <= 1.0:
            continue
        hit = (s[0] + t * sw[0], s[1] + t * sw[1])
        if math.hypot(hit[0] - s[0], hit[1] - s[1]) > MAX_FLOOR_HIT_M:
            continue
        score = reach + drop + (elbow - MIN_ELBOW_DEG) / 100.0
        if best is None or score > best['score']:
            best = dict(side=side, origin=s, wrist=w, dir_xy=(sw[0] / reach, sw[1] / reach),
                        floor_hit=hit, score=score)
    return best


# ---------------------------------------------------------------- 2-D pointing (27 Nov)
# Real test 27 Nov: the 3-D rule above almost never fired. The straight-elbow (140 deg) rule
# rejected natural, slightly bent pointing, and the thin wrist's depth often hits the wall
# behind the operator. Choosing 1 of ~2 bags does not need a precise 3-D ray (pointing
# research: simple body lines are only roughly accurate anyway), so decide in the IMAGE:
#   pointing  = arm lifted away from the torso (shoulder->wrist vs shoulder->hip) >= 20 deg,
#               elbow may be bent
#   direction = mean of shoulder->wrist and elbow->wrist (robust to a bent elbow)
#   bag       = the bag whose image direction from the wrist is closest, within 30 deg
KP2D_MIN_CONF = 0.35
MIN_ARM_TORSO_DEG = 12.0          # 30 Nov (user): was 20 (pointing down at floor bags sits at 15-19 deg)
MIN_FOREARM_TORSO_DEG = 25.0      # ... OR the forearm (elbow->wrist) is this far from the torso line
MAX_BAG_2D_DEG = 30.0
MIN_FOREARM_PX = 12.0
L_HIP, R_HIP = 11, 12


def _a2(u, v):
    """Angle in degrees between 2-D vectors."""
    nu, nv = math.hypot(*u), math.hypot(*v)
    if nu < 1e-9 or nv < 1e-9:
        return 180.0
    c = max(-1.0, min(1.0, (u[0] * v[0] + u[1] * v[1]) / (nu * nv)))
    return math.degrees(math.acos(c))


def _unit2(v):
    n = math.hypot(*v)
    return (v[0] / n, v[1] / n) if n > 1e-9 else (0.0, 0.0)


def point_2d(kxy, kconf, bag_px):
    """kxy/kconf: YOLO-pose keypoints (17 x (u, v)) and confidences of ONE person.
    bag_px: [(u, v), ...] bag centres in the same image.
    Returns dict(bag=index or None, angle, side, torso_deg, elbow_deg, why)."""
    out = dict(bag=None, angle=None, side=None, torso_deg=None, elbow_deg=None, why='')
    best, whys = None, []
    for side, s_i, e_i, w_i, h_i in (('left', L_SHOULDER, L_ELBOW, L_WRIST, L_HIP),
                                     ('right', R_SHOULDER, R_ELBOW, R_WRIST, R_HIP)):
        if min(kconf[s_i], kconf[e_i], kconf[w_i]) < KP2D_MIN_CONF:
            whys.append('%s arm not visible' % side)
            continue
        s, e, w = kxy[s_i], kxy[e_i], kxy[w_i]
        down = ((kxy[h_i][0] - s[0], kxy[h_i][1] - s[1]) if kconf[h_i] >= KP2D_MIN_CONF
                else (0.0, 1.0))                                   # no hip: image 'down'
        arm = (w[0] - s[0], w[1] - s[1])
        torso_deg = _a2(arm, down)
        elbow_deg = 180.0 - _a2((e[0] - s[0], e[1] - s[1]), (w[0] - e[0], w[1] - e[1]))
        fore = (w[0] - e[0], w[1] - e[1])
        fore_deg = _a2(fore, down)
        if torso_deg < MIN_ARM_TORSO_DEG and fore_deg < MIN_FOREARM_TORSO_DEG:
            whys.append('%s arm down by the body (%.0f deg from torso, need %.0f; forearm %.0f, need %.0f)'
                        % (side, torso_deg, MIN_ARM_TORSO_DEG, fore_deg, MIN_FOREARM_TORSO_DEG))
            continue
        if math.hypot(*fore) < MIN_FOREARM_PX:
            whys.append('%s forearm too short in image' % side)
            continue
        u1, u2 = _unit2(arm), _unit2(fore)
        d = (u1[0] + u2[0], u1[1] + u2[1])
        cand = dict(side=side, torso_deg=torso_deg, elbow_deg=elbow_deg, bag=None, angle=None)
        for i, b in enumerate(bag_px):
            ang = _a2(d, (b[0] - w[0], b[1] - w[1]))
            if ang <= MAX_BAG_2D_DEG and (cand['angle'] is None or ang < cand['angle']):
                cand['bag'], cand['angle'] = i, ang
        if cand['bag'] is None:
            whys.append('%s arm raised (%.0f deg) but no bag within %.0f deg of it'
                        % (side, torso_deg, MAX_BAG_2D_DEG))
        # prefer the arm that hits a bag, then the more raised arm
        key = (cand['bag'] is not None, torso_deg)
        if best is None or key > best[0]:
            best = (key, cand)
    if best is not None:
        out.update(best[1])
    out['why'] = '; '.join(whys)
    return out


def choose_bag(bags, ray):
    """bags: [(x, y), ...] in the map frame. ray: result of pointing_ray().
    Returns (index, angle_deg) of the pointed bag, or (None, None)."""
    if not bags or ray is None:
        return None, None
    wx, wy = ray['wrist'][0], ray['wrist'][1]
    hx, hy = ray['floor_hit']
    best = None
    for i, (bx, by) in enumerate(bags):
        ang = _angle_deg((ray['dir_xy'][0], ray['dir_xy'][1], 0.0), (bx - wx, by - wy, 0.0))
        if ang > MAX_BAG_ANGLE_DEG:
            continue
        key = (round(ang / 5.0), math.hypot(bx - hx, by - hy))   # angle first, then closeness to the hit
        if best is None or key < best[0]:
            best = (key, i, ang)
    return (best[1], best[2]) if best else (None, None)


def nearest_bag(bags, point):
    """Fallback when nobody points: the bag nearest to `point` (e.g. the operator)."""
    if not bags or point is None:
        return None
    return min(range(len(bags)), key=lambda i: math.hypot(bags[i][0] - point[0], bags[i][1] - point[1]))


def solve_mount(pairs):
    """2-D rigid fit for the arm mount. pairs: [((ax, ay) arm base_link, (bx, by) base_footprint)].
    Returns (x, y, yaw) of the arm base in base_footprint and the RMS residual (m).
    Needs >= 2 pairs that are >= 0.1 m apart."""
    if len(pairs) < 2:
        raise ValueError('need at least 2 bag positions')
    n = float(len(pairs))
    ca = (sum(p[0][0] for p in pairs) / n, sum(p[0][1] for p in pairs) / n)
    cb = (sum(p[1][0] for p in pairs) / n, sum(p[1][1] for p in pairs) / n)
    if max(math.hypot(p[0][0] - ca[0], p[0][1] - ca[1]) for p in pairs) < 0.05:
        raise ValueError('bag positions too close together; move the bag at least 10 cm')
    sxx = sxy = 0.0
    for (ax, ay), (bx, by) in pairs:
        ax, ay, bx, by = ax - ca[0], ay - ca[1], bx - cb[0], by - cb[1]
        sxx += ax * bx + ay * by
        sxy += ax * by - ay * bx
    yaw = math.atan2(sxy, sxx)
    c, s = math.cos(yaw), math.sin(yaw)
    tx = cb[0] - (c * ca[0] - s * ca[1])
    ty = cb[1] - (s * ca[0] + c * ca[1])
    res = 0.0
    for (ax, ay), (bx, by) in pairs:
        px, py = tx + c * ax - s * ay, ty + s * ax + c * ay
        res += (px - bx) ** 2 + (py - by) ** 2
    return (tx, ty, yaw), math.sqrt(res / n)
