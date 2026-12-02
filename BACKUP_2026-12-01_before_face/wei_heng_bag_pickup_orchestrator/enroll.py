"""28 Nov (user): guest enrollment inside the nav test, by voice, from the D455 images the robot
stack already publishes (no need to stop the stack for /dev/videoN).

Same models, same checks and same gallery format as the enrollment tool
(~/Desktop/help me carry/task2/task2/guest_register.py, imported, not changed), so the frozen
follower reads it exactly as before:
  * person box at least MIN_PERSON_HEIGHT (100 px) tall      -> else "please come closer"
  * face at least MIN_FACE_SIZE (30 px), the "30px" message  -> else "please come closer and look at me"
  * one face + body sample every 0.55 s, near-duplicate views skipped, 10 samples
  * 28 Nov (user): FRONT VIEW ONLY - the person is never asked to turn around
The gallery holds embeddings only (no images); the nav test wipes it when it ends.
"""
import importlib.util
import os
import sys
import time
from pathlib import Path

REGISTER_PY = Path(os.environ.get(
    'GUEST_REGISTER_PY', Path.home() / 'Desktop/help me carry/task2/task2/guest_register.py'))

SAY = dict(
    start='Before we start, I need to learn what you look like. Please stand in front of me, '
          'about two metres away, and look at me.',
    nobody='I cannot see you. Please stand in front of me.',
    closer='Please come a little closer.',
    back='Please step back a little, so I can see all of you.',
    face='Please come closer and look at me, so I can see your face clearly.',
    many='Please make sure only you are in front of me.',
    begin='I can see you. Please stay there and keep looking at me.',
    half='Halfway there. Keep looking at me.',
    similar='Please move your head a little.',
    again='Let us try again. Please stand in front of me and look at me.',
    done='Thank you. I know you now.',
)


class EnrollCoach:
    """What to say and whether to keep a sample, from one observation per frame. No camera,
    no models: testable offline."""
    SAMPLE_GAP_S = 0.55
    REPEAT_S = 5.0          # the same advice at most this often
    DUPLICATE = 0.998       # face cosine to an earlier sample above this = same view
    NEAREST_RATIO = 1.4     # 29 Nov (user: enroll the CLOSEST person): with several people the
                            # nearest is enrolled when it is this much taller than the next one
    MIN_PERSON_PX = 60      # smaller boxes (far away / posters / chairs) are not counted

    def __init__(self, need=10, clock=time.monotonic):
        self.need, self.clock = need, clock
        self.face, self.body = [], []
        self.last_sample = -1e9
        self.last_said = {}
        self.track = None
        self.half_said = False

    def _say_once(self, key):
        now = self.clock()
        if now - self.last_said.get(key, -1e9) >= self.REPEAT_S:
            self.last_said[key] = now
            return key
        return None

    def step(self, obs):
        """obs: dict(people=int, track=id|None, tall=bool, face=vec|None, body=vec|None,
        dot=callable(a, b)->float). Returns (advice key or None, done: bool)."""
        if obs['people'] == 0:
            return self._say_once('nobody'), False
        if obs['people'] > 1 and self.track is None and obs.get('ratio', 1.0) < self.NEAREST_RATIO:
            return self._say_once('many'), False        # nobody is clearly the closest
        if obs.get('too_close'):                      # 30 Nov (user): dynamic - too close = step BACK
            return self._say_once('back'), False
        if not obs['tall']:
            return self._say_once('closer'), False
        if obs['face'] is None:                      # face below 30 px or not facing the camera
            return self._say_once('face'), False
        if obs['body'] is None or self.clock() - self.last_sample < self.SAMPLE_GAP_S:
            return None, False
        self.last_sample = self.clock()
        if self.face and max(obs['dot'](obs['face'], f) for f in self.face) >= self.DUPLICATE:
            return self._say_once('similar'), False
        first = not self.face
        self.track = obs['track']
        self.face.append(obs['face'])
        self.body.append(obs['body'])
        if len(self.face) >= self.need:
            return 'done', True
        if first:
            return 'begin', False
        if not self.half_said and len(self.face) >= self.need // 2:
            self.half_said = True
            return 'half', False
        return None, False


def load_register(root):
    """Import the enrollment tool as a module (its models and helpers), unchanged."""
    os.environ.setdefault('ROBO_CUP_ROOT', str(root))
    spec = importlib.util.spec_from_file_location('guest_register_lib', str(REGISTER_PY))
    mod = importlib.util.module_from_spec(spec)
    if str(root) not in sys.path:
        sys.path.insert(0, str(root))
    spec.loader.exec_module(mod)
    return mod


def enroll(frame_fn, say, log, gallery_path, root, guest_id='guest_1', label='Guest1',
           abort=None, timeout_s=90.0, tries=3):
    """Voice-guided enrollment from `frame_fn()` (latest BGR image or None). Writes the
    gallery (only this guest) and returns True when 10 samples were saved."""
    import cv2
    import numpy as np
    gr = load_register(root)
    gr.ensure_face_models()
    detector = gr.YOLO(str(gr.PERSON_MODEL))
    body_enc = gr.OsnetEncoder(gr.OSNET_MODEL, threads=2)
    face_det = cv2.FaceDetectorYN_create(str(gr.YUNET_MODEL), '', (640, 480), 0.85, 0.3, 5000)
    face_rec = cv2.FaceRecognizerSF_create(str(gr.SFACE_MODEL), '')
    enc_hash, face_hash = gr.sha256(gr.OSNET_MODEL), gr.sha256(gr.SFACE_MODEL)
    dot = lambda a, b: float(np.dot(a, b))
    say(SAY['start'])
    for attempt in range(1, tries + 1):
        coach = EnrollCoach(need=gr.GALLERY_SIZE)
        end = time.monotonic() + timeout_s
        last_frame = None
        while time.monotonic() < end:
            if abort is not None and abort.is_set():
                return False
            frame = frame_fn()
            if frame is None or frame is last_frame:
                time.sleep(0.03)
                continue
            last_frame = frame
            res = detector.track(frame, persist=True, tracker=str(gr.TRACKER_CONFIG), classes=[0],
                                 conf=0.25, verbose=False)[0]
            people = []
            if res.boxes is not None:
                for b in res.boxes:
                    box = tuple(map(int, b.xyxy[0].tolist()))
                    people.append({'box': box, 'track_id': int(b.id[0]) if b.id is not None else None,
                                   'crop': gr.person_crop(frame, box), 'face': None, 'body': None})
            gr.attach_faces(frame, people, face_det, face_rec)
            target = None
            if coach.track is not None:
                target = next((p for p in people if p['track_id'] == coach.track), None)
            if target is None and people:
                target = max(people, key=gr.closeness)       # nearest = largest box
            heights = sorted((p['box'][3] - p['box'][1] for p in people), reverse=True)
            big = [h for h in heights if h >= EnrollCoach.MIN_PERSON_PX]
            ratio = big[0] / big[1] if len(big) > 1 else 99.0
            obs = dict(people=len(big), track=None, tall=False, face=None, body=None, dot=dot, ratio=ratio)
            if target is not None:
                x1, y1, x2, y2 = target['box']
                obs.update(track=target['track_id'], face=target['face'],
                           tall=target['crop'] is not None and y2 - y1 >= gr.MIN_PERSON_HEIGHT,
                           too_close=(y2 - y1) >= 0.85 * frame.shape[0] or y1 <= 3)
                if obs['tall'] and target['face'] is not None and target['crop'] is not None:
                    obs['body'] = body_enc.encode_batch([target['crop']])[0]
            key, done = coach.step(obs)
            if key:
                log('enroll %d/%d: %s' % (len(coach.face), coach.need, key))
                if key != 'done':
                    say(SAY[key])
            if done:
                guests = {guest_id: {'label': label, 'face': coach.face[:coach.need],
                                     'body': coach.body[:coach.need]}}
                gr.save_gallery(Path(gallery_path), guests, enc_hash, face_hash)
                log('enrolled %s: %d face + %d body samples -> %s'
                    % (guest_id, len(coach.face), len(coach.body), gallery_path))
                say(SAY['done'])
                return True
        log('enrollment attempt %d/%d timed out with %d/%d samples' % (attempt, tries, len(coach.face), coach.need))
        if attempt < tries:
            say(SAY['again'])
    return False


def wipe_gallery(gallery_path, log):
    """Delete the gallery (face/body embeddings of the operator) when the test ends."""
    p = Path(gallery_path)
    try:
        p.unlink()
        log('gallery wiped: %s' % p)
    except FileNotFoundError:
        pass
