#!/usr/bin/env python3
"""Webcam lab for guest enrollment with face matching and OSNet fallback.

Press E to enroll the requested guest, L to clear temporary tracker IDs after
everyone leaves the view, and Q to quit. Images are processed locally; the
saved gallery contains embeddings, not camera frames.
"""

import argparse
import hashlib
import json
import os
from pathlib import Path
import sys
import tempfile
import time
import urllib.request

import cv2
import numpy as np
from ultralytics import YOLO

ROOT = Path(os.environ.get("ROBO_CUP_ROOT", Path(__file__).resolve().parents[1])).resolve()
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))
from robo_cup_robot.vision.osnet_encoder import OsnetEncoder

PERSON_MODEL = ROOT / "yolov8n.pt"
OSNET_MODEL = ROOT / "robo_cup_robot/vision/models/osnet_x0_25_msmt17.onnx"
MODEL_DIR = Path(__file__).resolve().parent / "models"
YUNET_MODEL = MODEL_DIR / "face_detection_yunet_2023mar.onnx"
SFACE_MODEL = MODEL_DIR / "face_recognition_sface_2021dec.onnx"
GALLERY_FILE = Path(__file__).resolve().parent / "guest_gallery.json"
TRACKER_CONFIG = Path(__file__).resolve().parent / "botsort_follow.yaml"
GALLERY_SIZE = 10
ENCODE_INTERVAL_S = 0.50
NO_PERSON_RESET_S = 2.0
BODY_THRESHOLD = 0.60
FACE_THRESHOLD = 0.45
MATCH_MARGIN = 0.05
IDENTITY_MISMATCH_LIMIT = 3
MIN_PERSON_HEIGHT = 100
MIN_FACE_SIZE = 30
MODEL_URLS = {
    YUNET_MODEL: "https://media.githubusercontent.com/media/opencv/opencv_zoo/main/models/face_detection_yunet/face_detection_yunet_2023mar.onnx",
    SFACE_MODEL: "https://media.githubusercontent.com/media/opencv/opencv_zoo/main/models/face_recognition_sface/face_recognition_sface_2021dec.onnx",
}


def sha256(path):
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def ensure_face_models():
    MODEL_DIR.mkdir(parents=True, exist_ok=True)
    for path, url in MODEL_URLS.items():
        if path.exists() and path.stat().st_size > 1024:
            continue
        print(f"Downloading {path.name} from OpenCV Zoo …")
        temp_path = path.with_suffix(path.suffix + ".download")
        try:
            urllib.request.urlretrieve(url, temp_path)
            if temp_path.stat().st_size < 1024:
                raise RuntimeError("download was unexpectedly small (possibly a Git LFS pointer)")
            os.replace(temp_path, path)
        except Exception:
            if temp_path.exists():
                temp_path.unlink()
            raise


def normalize(vector):
    vector = np.asarray(vector, dtype=np.float32).reshape(-1)
    norm = float(np.linalg.norm(vector))
    if not np.isfinite(vector).all() or norm < 1e-8:
        raise ValueError("invalid embedding")
    return vector / norm


def gallery_score(gallery, query):
    if not gallery or query is None:
        return None
    scores = sorted(float(np.dot(sample, query)) for sample in gallery)
    top_count = max(2, len(scores) // 3)
    return sum(scores[-top_count:]) / top_count


def identity_score(record, body_vector, face_vector):
    body = gallery_score(record["body"], body_vector)
    face = gallery_score(record["face"], face_vector)
    if face is not None:
        if face < FACE_THRESHOLD or body is None or body < 0.40:
            return None, "face+body", body, face
        return 0.75 * face + 0.25 * body, "face+body", body, face
    if body is not None and body >= BODY_THRESHOLD:
        return body, "body fallback", body, None
    return None, "body fallback", body, None


def load_gallery(path, encoder_hash, face_hash):
    if not path.exists():
        return {}
    payload = json.loads(path.read_text(encoding="utf-8"))
    if (payload.get("format") != 2
            or payload.get("osnet_sha256") != encoder_hash
            or payload.get("sface_sha256") != face_hash):
        raise RuntimeError("Saved gallery uses different recognition models; refusing to compare it.")
    guests = {}
    for item in payload.get("guests", []):
        body = [normalize(v) for v in item["body_embeddings"]]
        face = [normalize(v) for v in item["face_embeddings"]]
        if not 2 <= len(body) <= GALLERY_SIZE or len(face) != len(body):
            raise RuntimeError(f"Invalid saved gallery for {item.get('guest_id', '?')}")
        guests[str(item["guest_id"])] = {
            "label": str(item.get("label", item["guest_id"])),
            "body": body,
            "face": face,
        }
    return guests


def save_gallery(path, guests, encoder_hash, face_hash):
    payload = {
        "format": 2,
        "osnet_sha256": encoder_hash,
        "sface_sha256": face_hash,
        "guests": [
            {
                "guest_id": guest_id,
                "label": record["label"],
                "body_embeddings": [v.astype(float).tolist() for v in record["body"]],
                "face_embeddings": [v.astype(float).tolist() for v in record["face"]],
            }
            for guest_id, record in guests.items()
        ],
    }
    path.parent.mkdir(parents=True, exist_ok=True)
    fd, temp_name = tempfile.mkstemp(prefix=path.name + ".", suffix=".tmp", dir=path.parent)
    try:
        with os.fdopen(fd, "w", encoding="utf-8") as stream:
            json.dump(payload, stream, separators=(",", ":"))
            stream.write("\n")
            stream.flush()
            os.fsync(stream.fileno())
        os.replace(temp_name, path)
    finally:
        if os.path.exists(temp_name):
            os.unlink(temp_name)


def person_crop(frame, box):
    x1, y1, x2, y2 = box
    h, w = frame.shape[:2]
    x1, x2 = max(0, x1), min(w, x2)
    y1, y2 = max(0, y1), min(h, y2)
    if x2 - x1 < 35 or y2 - y1 < 65:
        return None
    return frame[y1:y2, x1:x2].copy()


def closeness(person):
    x1, y1, x2, y2 = person["box"]
    return (y2 - y1) * (x2 - x1)


def face_embedding(frame, face_row, recognizer):
    x, y, width, height = map(int, face_row[:4])
    if width < MIN_FACE_SIZE or height < MIN_FACE_SIZE:
        return None
    try:
        aligned = recognizer.alignCrop(frame, face_row.reshape(1, -1))
        return normalize(recognizer.feature(aligned))
    except cv2.error:
        return None


def attach_faces(frame, people, detector, recognizer):
    height, width = frame.shape[:2]
    detector.setInputSize((width, height))
    _, faces = detector.detect(frame)
    if faces is None:
        return
    for row in faces:
        fx, fy, fw, fh = row[:4]
        cx, cy = fx + fw / 2, fy + fh / 2
        candidates = []
        for index, person in enumerate(people):
            x1, y1, x2, y2 = person["box"]
            if x1 <= cx <= x2 and y1 <= cy <= y2:
                candidates.append((max(0, (x2 - x1) * (y2 - y1)), index))
        if not candidates:
            continue
        _, index = min(candidates)
        vector = face_embedding(frame, row, recognizer)
        if vector is not None:
            people[index]["face"] = vector
            people[index]["face_box"] = tuple(map(int, row[:4]))


def parse_args():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--camera", default="0", help="Webcam index or device path (default: 0)")
    parser.add_argument("--confidence", type=float, default=0.20,
                        help="YOLO person detection confidence from 0 to 1 (default: 0.20)")
    parser.add_argument("--guest-id", default="guest_1", help="ID to enroll, e.g. guest_1")
    parser.add_argument("--label", help="Display name; prompted if omitted")
    parser.add_argument("--gallery", type=Path, default=GALLERY_FILE, help="Local embedding gallery JSON")
    parser.add_argument("--overwrite", action="store_true", help="Replace this guest's enrollment")
    parser.add_argument("--face-threshold", type=float, default=FACE_THRESHOLD,
                        help="Starting SFace cosine threshold; calibrate with your camera")
    parser.add_argument("--body-threshold", type=float, default=BODY_THRESHOLD,
                        help="Starting OSNet cosine threshold; calibrate with your camera")
    return parser.parse_args()


def main():
    global FACE_THRESHOLD, BODY_THRESHOLD
    args = parse_args()
    label = (args.label or input("Guest name/label: ")).strip()
    if not label:
        raise SystemExit("A guest label is required.")
    if not PERSON_MODEL.is_file() or not OSNET_MODEL.is_file():
        raise SystemExit(f"Missing model file: {PERSON_MODEL if not PERSON_MODEL.is_file() else OSNET_MODEL}")
    if not 0.0 < args.face_threshold < 1.0 or not 0.0 < args.body_threshold < 1.0:
        raise SystemExit("Similarity thresholds must be between 0 and 1.")
    if not 0.0 < args.confidence < 1.0:
        raise SystemExit("Detection confidence must be between 0 and 1.")

    ensure_face_models()
    detector = YOLO(str(PERSON_MODEL))
    body_encoder = OsnetEncoder(OSNET_MODEL, threads=int(os.getenv("RECEPTIONIST_REID_THREADS", "2")))
    face_detector = cv2.FaceDetectorYN_create(
        str(YUNET_MODEL), "", (640, 480), 0.85, 0.3, 5000
    )
    face_recognizer = cv2.FaceRecognizerSF_create(str(SFACE_MODEL), "")
    encoder_hash, face_hash = sha256(OSNET_MODEL), sha256(SFACE_MODEL)
    gallery_path = args.gallery.expanduser().resolve()
    guests = load_gallery(gallery_path, encoder_hash, face_hash)
    FACE_THRESHOLD = args.face_threshold
    BODY_THRESHOLD = args.body_threshold
    if args.overwrite:
        guests.pop(args.guest_id, None)

    source = int(args.camera) if args.camera.isdigit() else args.camera
    camera = cv2.VideoCapture(source)
    if not camera.isOpened():
        raise SystemExit(f"Could not open webcam {args.camera!r}; try --camera 1 or another device path.")
    camera.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
    camera.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)

    # Keep the live controls attached to the webcam window.
    video_window = "Face + Body Guest Registration Test"
    cv2.namedWindow(video_window, cv2.WINDOW_NORMAL)
    cv2.createTrackbar("YOLO confidence (%)", video_window,
                       round(args.confidence * 100), 99, lambda _value: None)
    cv2.createTrackbar("Face match threshold (%)", video_window,
                       round(args.face_threshold * 100), 99, lambda _value: None)
    cv2.createTrackbar("Body match threshold (%)", video_window,
                       round(args.body_threshold * 100), 99, lambda _value: None)

    bindings = {}
    pending = {}
    cached = {}
    identity_mismatch_hits = {}
    enrollment = None
    last_embed = 0.0
    no_people_since = None
    status = "Gallery loaded" if guests else "No guests enrolled; press E"
    print("Keys: E enroll; L clear live IDs after everyone leaves; Q quit.")
    print("Enroll one person, full-body and face clearly visible; turn slowly for 10 samples.")
    print("For the return test, leave view for 2 seconds, then return. Gallery stores embeddings only.")

    try:
        while True:
            args.confidence = max(1, cv2.getTrackbarPos("YOLO confidence (%)", video_window)) / 100.0
            FACE_THRESHOLD = max(1, cv2.getTrackbarPos("Face match threshold (%)", video_window)) / 100.0
            BODY_THRESHOLD = max(1, cv2.getTrackbarPos("Body match threshold (%)", video_window)) / 100.0
            ok, frame = camera.read()
            if not ok:
                status = "Webcam frame unavailable"
                cv2.waitKey(1)
                continue
            now = time.monotonic()
            result = detector.track(
                frame, persist=True, tracker=str(TRACKER_CONFIG), classes=[0], conf=args.confidence, verbose=False
            )[0]
            people = []
            if result.boxes is not None:
                for box in result.boxes:
                    coords = tuple(map(int, box.xyxy[0].tolist()))
                    people.append({
                        "box": coords,
                        "track_id": int(box.id[0]) if box.id is not None else None,
                        "confidence": float(box.conf[0]),
                        "crop": person_crop(frame, coords),
                        "body": None,
                        "face": None,
                        "face_box": None,
                    })
            attach_faces(frame, people, face_detector, face_recognizer)

            if people:
                no_people_since = None
            elif guests and enrollment is None:
                if no_people_since is None:
                    no_people_since = now
                elif now - no_people_since >= NO_PERSON_RESET_S:
                    bindings.clear()
                    pending.clear()
                    cached.clear()
                    identity_mismatch_hits.clear()
                    status = "Return test armed; saved guest gallery kept"
                    no_people_since = now + 3600

            if (guests or enrollment is not None) and now - last_embed >= ENCODE_INTERVAL_S:
                last_embed = now
                quality = [p for p in people if p["track_id"] is not None and p["crop"] is not None]
                try:
                    vectors = body_encoder.encode_batch([p["crop"] for p in quality])
                    for person, vector in zip(quality, vectors):
                        person["body"] = vector
                except Exception as exc:
                    status = f"OSNet error: {exc}"

                active_guest_ids = {
                    guest_id for track_id, guest_id in bindings.items()
                    if any(p["track_id"] == track_id for p in people)
                }
                encoded_track_ids = {p["track_id"] for p in people if p["body"] is not None}
                for old_track in list(identity_mismatch_hits):
                    if old_track not in encoded_track_ids:
                        identity_mismatch_hits.pop(old_track, None)
                for person in people:
                    track_id = person["track_id"]
                    body, face = person["body"], person["face"]
                    if track_id is None or body is None:
                        continue
                    bound_guest = bindings.get(track_id)
                    if bound_guest is not None:
                        score, method, body_score, face_score = identity_score(
                            guests[bound_guest], body, face
                        )
                        if score is not None and bound_guest not in active_guest_ids - {bound_guest}:
                            identity_mismatch_hits.pop(track_id, None)
                            cached[track_id] = {
                                "guest_id": bound_guest, "state": "TRACKING", "score": score,
                                "method": method, "body_score": body_score, "face_score": face_score,
                            }
                            continue
                        mismatch_hits = identity_mismatch_hits.get(track_id, 0) + 1
                        identity_mismatch_hits[track_id] = mismatch_hits
                        if mismatch_hits >= IDENTITY_MISMATCH_LIMIT:
                            bindings.pop(track_id, None)
                            identity_mismatch_hits.pop(track_id, None)
                            active_guest_ids.discard(bound_guest)
                            cached[track_id] = {
                                "guest_id": None, "state": "IDENTITY_AMBIGUOUS",
                                "score": score or 0.0, "mismatch_hits": mismatch_hits,
                            }
                        else:
                            cached[track_id] = {
                                "guest_id": bound_guest, "state": "TRACKING_UNCERTAIN",
                                "score": score or 0.0, "mismatch_hits": mismatch_hits,
                                "method": method, "body_score": body_score,
                                "face_score": face_score,
                            }
                        continue

                    scored = []
                    for guest_id, record in guests.items():
                        if guest_id in active_guest_ids:
                            continue
                        score, method, body_score, face_score = identity_score(record, body, face)
                        if score is not None:
                            scored.append((score, guest_id, method, body_score, face_score))
                    scored.sort(reverse=True)
                    if not scored:
                        cached[track_id] = {"guest_id": None, "state": "NEW_PERSON", "score": 0.0}
                        pending.pop(track_id, None)
                        continue
                    score, guest_id, method, body_score, face_score = scored[0]
                    second = scored[1][0] if len(scored) > 1 else -1.0
                    if score - second < MATCH_MARGIN:
                        cached[track_id] = {"guest_id": None, "state": "IDENTITY_AMBIGUOUS", "score": score}
                        pending.pop(track_id, None)
                        continue
                    old = pending.get(track_id)
                    hits = old[1] + 1 if old and old[0] == guest_id and now - old[2] <= 1.5 else 1
                    pending[track_id] = (guest_id, hits, now)
                    if hits >= 3 and guest_id not in active_guest_ids:
                        for old_track, old_guest in list(bindings.items()):
                            if old_guest == guest_id:
                                bindings.pop(old_track, None)
                        bindings[track_id] = guest_id
                        pending.pop(track_id, None)
                        active_guest_ids.add(guest_id)
                        state = "REID_RECOVERED"
                    else:
                        state = f"MATCHING {hits}/3"
                    cached[track_id] = {
                        "guest_id": guest_id if state == "REID_RECOVERED" else None,
                        "candidate": guest_id,
                        "state": state,
                        "score": score,
                        "method": method,
                        "body_score": body_score,
                        "face_score": face_score,
                    }

            if enrollment is not None:
                if now - enrollment["started"] > 45.0:
                    enrollment = None
                    status = "Enrollment timed out; press E to retry"
                elif (person := next((p for p in people if p["track_id"] == enrollment["track_id"]), None)) is None:
                    status = "Enrollment target lost; step back into view"
                else:
                    x1, y1, x2, y2 = person["box"]
                    good_person = person["crop"] is not None and y2 - y1 >= MIN_PERSON_HEIGHT
                    face = person["face"]
                    body = person["body"]
                    if not good_person:
                        status = "Person too small; move closer"
                    elif face is None:
                        status = f"No clear face ({MIN_FACE_SIZE}px+); look at the camera, face uncovered"
                    elif body is not None and any(
                        (gallery_score(record["face"], face) or 0.0) >= FACE_THRESHOLD
                        and (gallery_score(record["body"], body) or 0.0) >= 0.40
                        for guest_id, record in guests.items()
                        if guest_id != args.guest_id
                    ):
                        status = "This person appears to match an already enrolled guest"
                    elif body is not None and now - enrollment["last_sample"] >= 0.55:
                        duplicate = bool(enrollment["face"]) and max(
                            float(np.dot(face, previous)) for previous in enrollment["face"]
                        ) >= 0.998
                        enrollment["last_sample"] = now
                        if duplicate:
                            status = f"View too similar ({len(enrollment['face'])}/10); turn head/body slightly"
                        else:
                            enrollment["face"].append(face.copy())
                            enrollment["body"].append(body.copy())
                            status = f"Registering {label}: {len(enrollment['face'])}/10; turn slowly"
                    if len(enrollment["face"]) >= GALLERY_SIZE:
                        if args.guest_id in guests and not args.overwrite:
                            status = f"{args.guest_id} exists; restart with --overwrite"
                        else:
                            guests[args.guest_id] = {
                                "label": label,
                                "face": enrollment["face"][:GALLERY_SIZE],
                                "body": enrollment["body"][:GALLERY_SIZE],
                            }
                            if person["track_id"] is not None:
                                bindings[person["track_id"]] = args.guest_id
                            save_gallery(gallery_path, guests, encoder_hash, face_hash)
                            status = f"Saved {label} as {args.guest_id}; leave view to test return"
                        enrollment = None

            display = frame.copy()
            for person in people:
                x1, y1, x2, y2 = person["box"]
                track_id = person["track_id"]
                identity = cached.get(track_id, {}) if track_id is not None else {}
                guest_id = identity.get("guest_id")
                candidate = identity.get("candidate")
                shown = guests.get(guest_id or candidate, {}).get("label", guest_id or candidate or identity.get("state", "person"))
                color = (0, 200, 0) if guest_id else (0, 180, 255) if candidate else (0, 0, 220)
                if enrollment is not None and track_id == enrollment["track_id"]:
                    color, shown = (255, 0, 255), f"ENROLLING {label}"
                cv2.rectangle(display, (x1, y1), (x2, y2), color, 2)
                details = f"{shown} | track {track_id}"
                if "score" in identity:
                    details += f" | {identity['score']:.2f} {identity.get('method', '')}"
                cv2.putText(display, details, (x1, max(22, y1 - 8)), cv2.FONT_HERSHEY_SIMPLEX, 0.48, color, 2)
                if person["face_box"] is not None:
                    fx, fy, fw, fh = person["face_box"]
                    cv2.rectangle(display, (fx, fy), (fx + fw, fy + fh), (255, 180, 0), 1)

            cv2.rectangle(display, (0, 0), (display.shape[1], 34), (24, 24, 24), -1)
            cv2.putText(display, status[:110], (8, 23), cv2.FONT_HERSHEY_SIMPLEX, 0.52, (255, 255, 255), 1)
            parameter_text = (
                f"YOLO {args.confidence:.2f} | face {FACE_THRESHOLD:.2f} | body {BODY_THRESHOLD:.2f}"
            )
            cv2.putText(display, parameter_text, (8, display.shape[0] - 10),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)
            cv2.imshow(video_window, display)
            key = cv2.waitKey(1) & 0xFF
            if key in (ord("q"), 27):
                break
            if key == ord("e"):
                if args.guest_id in guests and not args.overwrite:
                    status = f"{args.guest_id} exists; use --overwrite to replace"
                elif not (tracked := [p for p in people if p["track_id"] is not None]):
                    status = "Enrollment starts when a tracked person is visible"
                else:
                    # Closest person = tallest bounding box; lock enrollment to their track.
                    target = max(tracked, key=closeness)
                    enrollment = {"started": now, "face": [], "body": [], "last_sample": 0.0,
                                  "track_id": target["track_id"]}
                    status = f"Enrolling {label} (track {target['track_id']}); show your face and turn slowly"
            elif key == ord("l"):
                if people:
                    status = "Everyone must leave the camera view before clearing live IDs"
                elif guests:
                    bindings.clear()
                    pending.clear()
                    cached.clear()
                    identity_mismatch_hits.clear()
                    status = "Live IDs cleared; saved guest gallery kept"
                    no_people_since = now + 3600
                else:
                    status = "Enroll a guest first"
    finally:
        camera.release()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
