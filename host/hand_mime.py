"""
hand_mime.py - Milestone 7: the robot hand copies your hand.

Webcam -> MediaPipe Hand Landmarker -> finger curl (0-100 %) -> USB packet -> STM32.

Packet (same as wave_test.py):  0xAA 0x55 thumb index middle ring pinky checksum

Run:
    python hand_mime.py              # webcam + robot hand, with a video window
    python hand_mime.py --no-serial  # webcam only (test tracking without the board)
    python hand_mime.py --headless   # no window (Jetson): watch & calibrate in a browser at
                                     #   http://<this-computer>:8080
Options:
    --port PATH     serial port (default: auto - /dev/hand-mime, /dev/ttyACM*, /dev/tty.usbmodem*)
    --camera N      camera index (default 0)
    --web-port N    browser preview port (default 8080), --no-web to turn it off

Keys (click the video window first, or use the buttons on the browser page):
    o  = calibrate OPEN   (hold your hand flat and open, fingers spread, then press o)
    c  = calibrate CLOSED (make a fist, then press c)
    a  = auto-learn on/off (learns your range from normal movement; on by default)
    d  = show/hide the raw curl numbers next to each bar
    r  = reset calibration to defaults (and forget everything auto-learn learned)
    q  = quit

Auto-learn: while your hand is in the box, each finger's bend is recorded.
Every second, the open/closed limits are nudged toward the 5th / 95th percentile
of what you've actually done in the last minute. The more you open, close and
move your fingers, the better the robot's range matches yours. Learned values are
saved to calibration.json, so it keeps improving across sessions.

Close any `screen` session first - only one program can use the serial port.
"""

import argparse
import glob
import json
import math
import os
import platform
import signal
import sys
import threading
import time
import urllib.request
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse

import cv2
import numpy as np
import mediapipe as mp
from mediapipe.tasks import python as mp_python
from mediapipe.tasks.python import vision

HERE = os.path.dirname(os.path.abspath(__file__))
MODEL_PATH = os.path.join(HERE, "hand_landmarker.task")
MODEL_URL = ("https://storage.googleapis.com/mediapipe-models/hand_landmarker/"
             "hand_landmarker/float16/1/hand_landmarker.task")
CALIB_PATH = os.path.join(HERE, "calibration_v2.json")   # v2: new curl units

SEND_HZ = 30          # max packets per second

# Control box, as fractions of the video frame (0 = left/top, 1 = right/bottom).
# Only a hand whose palm is inside this box controls the robot.
BOX = (0.40, 0.10, 0.95, 0.90)   # (left, top, right, bottom)
PALM_POINTS = (0, 5, 9, 13, 17)  # wrist + the 4 knuckles = palm centre
# Smoothing (One Euro filter): steady when your hand is still, fast when it moves.
FILTER_MIN_CUTOFF = 1.5   # Hz. Lower = steadier when still (but more lag)
FILTER_BETA = 0.02        # Higher = less lag on fast moves (but more jitter)
NAMES = ["thumb", "index", "middle", "ring", "pinky"]

# Landmark indices (MediaPipe hand model)
#   0 wrist | thumb 1-4 | index 5-8 | middle 9-12 | ring 13-16 | pinky 17-20
FINGER_CHAINS = {               # (knuckle, middle joint, top joint, tip)
    "index":  (5, 6, 7, 8),
    "middle": (9, 10, 11, 12),
    "ring":   (13, 14, 15, 16),
    "pinky":  (17, 18, 19, 20),
}

# "Curl" = joint angles (degrees) + a distance term, combined into one number.
#   Fingers: angles at all 3 joints  +  how close the fingertip has come to the wrist.
#   Thumb:   angles at its 2 joints  +  how far the thumb tip has crossed toward the pinky.
# Two independent measurements -> one bad landmark can't fool it as easily.
DIST_WEIGHT = 100.0       # how much the distance term counts (in "degree" units)
THUMB_DIST_WEIGHT = 100.0

# Default curl for an open and a closed finger. Press o / c to calibrate, or let auto-learn.
DEFAULT_OPEN = {"thumb": 20.0, "index": 15.0, "middle": 15.0, "ring": 15.0, "pinky": 15.0}
DEFAULT_CLOSED = {"thumb": 200.0, "index": 300.0, "middle": 310.0, "ring": 310.0, "pinky": 300.0}

# ---- Auto-learn settings ----
AUTO_LEARN_DEFAULT = True
HISTORY_LEN = 1800       # samples kept per finger (~1 minute at 30 fps)
MIN_SAMPLES = 150        # need ~5 s of data before learning anything
LEARN_EVERY = 30         # frames between updates (~1 s)
LEARN_RATE = 0.2         # how far to move toward the new estimate each update (0..1)
LOW_PCT, HIGH_PCT = 5, 95   # percentiles used as "open" and "closed" (ignore outliers)
# Only learn a finger if you've actually moved it through at least this much curl.
# Stops the range from collapsing when you hold still.
MIN_SPAN = {"thumb": 60.0, "index": 120.0, "middle": 120.0, "ring": 120.0, "pinky": 120.0}
SAVE_EVERY_S = 10

HAND_CONNECTIONS = [
    (0, 1), (1, 2), (2, 3), (3, 4),
    (0, 5), (5, 6), (6, 7), (7, 8),
    (5, 9), (9, 10), (10, 11), (11, 12),
    (9, 13), (13, 14), (14, 15), (15, 16),
    (13, 17), (0, 17), (17, 18), (18, 19), (19, 20),
]


# ---------------------------------------------------------------- helpers

def ensure_model():
    if os.path.exists(MODEL_PATH):
        return
    print("Downloading hand model (about 8 MB)...")
    try:
        urllib.request.urlretrieve(MODEL_URL, MODEL_PATH)
    except Exception as e:
        sys.exit(f"Could not download the model: {e}\n"
                 f"Download it manually with:\n  curl -o {MODEL_PATH} {MODEL_URL}")
    print("Model saved.")


def load_calibration():
    if os.path.exists(CALIB_PATH):
        with open(CALIB_PATH) as f:
            data = json.load(f)
        return data["open"], data["closed"]
    return dict(DEFAULT_OPEN), dict(DEFAULT_CLOSED)


def save_calibration(open_deg, closed_deg):
    with open(CALIB_PATH, "w") as f:
        json.dump({"open": open_deg, "closed": closed_deg}, f, indent=2)


def learn_step(history, open_deg, closed_deg):
    """Nudge each finger's open/closed limits toward what the user actually does.
    Returns the names of the fingers that were updated."""
    updated = []
    for name in NAMES:
        if len(history[name]) < MIN_SAMPLES:
            continue
        data = np.fromiter(history[name], dtype=float)
        lo = float(np.percentile(data, LOW_PCT))
        hi = float(np.percentile(data, HIGH_PCT))
        if hi - lo < MIN_SPAN[name]:
            continue  # not enough movement yet for this finger
        open_deg[name] += LEARN_RATE * (lo - open_deg[name])
        closed_deg[name] += LEARN_RATE * (hi - closed_deg[name])
        updated.append(name)
    return updated


def bend_deg(a, b, c):
    """How far the joint at b is bent away from straight, in degrees (0 = straight)."""
    v1, v2 = a - b, c - b
    cosang = np.dot(v1, v2) / (np.linalg.norm(v1) * np.linalg.norm(v2) + 1e-9)
    inner = math.degrees(math.acos(float(np.clip(cosang, -1.0, 1.0))))
    return 180.0 - inner


def finger_curls(world_landmarks):
    """Curl of each finger (bigger = more closed), from 3D world landmarks (metres)."""
    pts = np.array([[p.x, p.y, p.z] for p in world_landmarks])
    palm_len = np.linalg.norm(pts[9] - pts[0]) + 1e-9    # wrist -> middle knuckle
    palm_w = np.linalg.norm(pts[5] - pts[17]) + 1e-9     # index knuckle -> pinky knuckle

    curls = {}
    for name, (mcp, pip, dip, tip) in FINGER_CHAINS.items():
        angles = (bend_deg(pts[0], pts[mcp], pts[pip]) +
                  bend_deg(pts[mcp], pts[pip], pts[dip]) +
                  bend_deg(pts[pip], pts[dip], pts[tip]))
        reach = np.linalg.norm(pts[tip] - pts[0]) / palm_len   # ~2.0 open, ~1.0 fist
        curls[name] = angles + DIST_WEIGHT * (2.0 - reach)

    t_angles = bend_deg(pts[1], pts[2], pts[3]) + bend_deg(pts[2], pts[3], pts[4])
    across = np.linalg.norm(pts[4] - pts[17]) / palm_w          # big = thumb out, small = tucked
    curls["thumb"] = t_angles + THUMB_DIST_WEIGHT * (2.0 - across)
    return curls


class OneEuro:
    """One Euro filter: smooths jitter when still, follows quickly when moving fast."""
    def __init__(self, min_cutoff=FILTER_MIN_CUTOFF, beta=FILTER_BETA, d_cutoff=1.0):
        self.min_cutoff, self.beta, self.d_cutoff = min_cutoff, beta, d_cutoff
        self.x = None
        self.dx = 0.0
        self.t = None

    @staticmethod
    def _alpha(cutoff, dt):
        tau = 1.0 / (2 * math.pi * cutoff)
        return 1.0 / (1.0 + tau / dt)

    def __call__(self, x, t):
        if self.x is None:
            self.x, self.t = x, t
            return x
        dt = max(t - self.t, 1e-3)
        self.t = t
        a_d = self._alpha(self.d_cutoff, dt)
        self.dx = a_d * (x - self.x) / dt + (1 - a_d) * self.dx
        cutoff = self.min_cutoff + self.beta * abs(self.dx)
        a = self._alpha(cutoff, dt)
        self.x = a * x + (1 - a) * self.x
        return self.x


def curls_to_pct(curls, open_deg, closed_deg):
    out = []
    for name in NAMES:
        lo, hi = open_deg[name], closed_deg[name]
        span = hi - lo if abs(hi - lo) > 1e-3 else 1e-3
        out.append(max(0.0, min(100.0, (curls[name] - lo) / span * 100.0)))
    return out


def make_packet(pcts):
    data = bytes(int(round(max(0, min(100, p)))) for p in pcts)
    return b"\xAA\x55" + data + bytes([sum(data) & 0xFF])


def find_port(port_arg=None):
    """Explicit --port, else the udev alias, else Linux ttyACM*, else Mac usbmodem*."""
    if port_arg:
        return port_arg
    candidates = (["/dev/hand-mime"] if os.path.exists("/dev/hand-mime") else []) + \
        sorted(glob.glob("/dev/ttyACM*")) + sorted(glob.glob("/dev/tty.usbmodem*"))
    return candidates[0] if candidates else None


def open_serial(port_arg=None, quiet=False):
    """Open the STM32's serial port. Returns None if it isn't there (caller retries)."""
    import serial  # pip install pyserial
    port = find_port(port_arg)
    if not port:
        if not quiet:
            print("No serial port found yet (is the Feather plugged in?) - will keep trying.")
        return None
    try:
        ser = serial.Serial(port, 115200, timeout=0, write_timeout=0.1)
        print(f"Serial: {port}")
        return ser
    except Exception as e:
        if not quiet:
            print(f"Could not open {port}: {e} - will keep trying.")
        return None


def _configure(cap):
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)    # smaller frames = faster tracking, less lag
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
    cap.set(cv2.CAP_PROP_FPS, 30)


def _looks_black(cap, frames=20):
    """Read a few frames (lets auto-exposure settle) and check the picture isn't all black."""
    f = None
    for _ in range(frames):
        ok, f = cap.read()
        if not ok:
            return True
    return f is None or float(f.mean()) < 5.0


def open_camera(index):
    """Open the webcam. On Linux (Jetson) try V4L2 + MJPG first (fastest on USB webcams).
    Some webcams send black frames in MJPG mode, so if the picture is black, fall back to
    the camera's default format."""
    if platform.system() != "Linux":
        cap = cv2.VideoCapture(index)
        _configure(cap)
        return cap

    cap = cv2.VideoCapture(index, cv2.CAP_V4L2)
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
    _configure(cap)
    if cap.isOpened() and not _looks_black(cap):
        print("Camera: MJPG mode")
        return cap

    print("Camera: MJPG picture is black - switching to the default format")
    cap.release()
    cap = cv2.VideoCapture(index, cv2.CAP_V4L2)
    _configure(cap)
    if _looks_black(cap):
        print("Camera: picture is still black - is the lens shutter open?")
    else:
        print("Camera: default format")
    return cap


class LatestFrame:
    """Reads the camera in a background thread and keeps ONLY the newest frame.
    Without this, the camera queues up frames while the hand tracker is busy, and the
    tracker ends up working on pictures that are several frames old (= lag)."""

    def __init__(self, cap):
        self.cap = cap
        self.frame = None
        self.ok = True
        self.cond = threading.Condition()
        self.running = True
        threading.Thread(target=self._loop, daemon=True).start()

    def _loop(self):
        while self.running:
            ok, f = self.cap.read()
            with self.cond:
                self.ok, self.frame = ok, f
                self.cond.notify_all()
            if not ok:
                break

    def read(self):
        """Wait for a frame newer than the last one we handed out, then return it."""
        with self.cond:
            while self.frame is None and self.ok:
                self.cond.wait(timeout=1.0)
            f, self.frame = self.frame, None
            return (f is not None), f

    def isOpened(self):
        return self.cap.isOpened()

    def release(self):
        self.running = False
        self.cap.release()


# ---------------------------------------------------------------- browser preview

PAGE = """<!doctype html><html><head><meta name=viewport content="width=device-width">
<title>Hand Mime</title><style>
body{font-family:sans-serif;background:#111;color:#eee;text-align:center;margin:0;padding:12px}
img{max-width:100%;border-radius:8px}
button{font-size:16px;margin:6px;padding:10px 14px;border-radius:8px;border:0;cursor:pointer}
</style></head><body>
<img src="/stream"><div>
<button onclick="k('o')">Calibrate OPEN (o)</button>
<button onclick="k('c')">Calibrate FIST (c)</button>
<button onclick="k('a')">Auto-learn on/off (a)</button>
<button onclick="k('d')">Debug numbers (d)</button>
<button onclick="k('r')">Reset calibration (r)</button></div>
<script>function k(c){fetch('/cmd?k='+c)}</script></body></html>"""


class Preview:
    """Tiny web server: live MJPEG video + buttons that send the same keys as the window."""

    def __init__(self, port):
        self.jpeg = None
        self.lock = threading.Lock()
        self.new_frame = threading.Condition(self.lock)
        self.keys = deque()
        self.viewers = 0
        preview = self

        class Handler(BaseHTTPRequestHandler):
            def log_message(self, *args):   # keep the terminal quiet
                pass

            def do_GET(self):
                url = urlparse(self.path)
                if url.path == "/":
                    body = PAGE.encode()
                    self.send_response(200)
                    self.send_header("Content-Type", "text/html")
                    self.send_header("Content-Length", str(len(body)))
                    self.end_headers()
                    self.wfile.write(body)
                elif url.path == "/cmd":
                    k = parse_qs(url.query).get("k", [""])[0][:1]
                    if k:
                        preview.keys.append(k)
                    self.send_response(204)
                    self.end_headers()
                elif url.path == "/stream":
                    self.send_response(200)
                    self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
                    self.end_headers()
                    with preview.lock:
                        preview.viewers += 1
                    try:
                        while True:
                            with preview.lock:
                                preview.new_frame.wait(timeout=2.0)
                                jpg = preview.jpeg
                            if jpg is None:
                                continue
                            self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\n"
                                             b"Content-Length: " + str(len(jpg)).encode() +
                                             b"\r\n\r\n" + jpg + b"\r\n")
                    except (BrokenPipeError, ConnectionResetError, OSError):
                        pass
                    finally:
                        with preview.lock:
                            preview.viewers -= 1
                else:
                    self.send_response(404)
                    self.end_headers()

        self.server = ThreadingHTTPServer(("0.0.0.0", port), Handler)
        self.server.daemon_threads = True
        threading.Thread(target=self.server.serve_forever, daemon=True).start()

    def publish(self, frame):
        """Encode a frame for viewers (skipped entirely when nobody is watching)."""
        if self.viewers == 0:
            return
        ok, buf = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, 70])
        if ok:
            with self.lock:
                self.jpeg = buf.tobytes()
                self.new_frame.notify_all()

    def pop_key(self):
        return self.keys.popleft() if self.keys else None

    def close(self):
        self.server.shutdown()


def palm_center(landmarks):
    """Palm centre in frame fractions (x, y)."""
    xs = [landmarks[i].x for i in PALM_POINTS]
    ys = [landmarks[i].y for i in PALM_POINTS]
    return sum(xs) / len(xs), sum(ys) / len(ys)


def in_box(landmarks):
    x, y = palm_center(landmarks)
    left, top, right, bottom = BOX
    return left <= x <= right and top <= y <= bottom


def draw_box(frame, active):
    h, w = frame.shape[:2]
    left, top, right, bottom = BOX
    color = (0, 220, 0) if active else (0, 0, 255)   # green = controlling, red = not
    cv2.rectangle(frame, (int(left * w), int(top * h)), (int(right * w), int(bottom * h)),
                  color, 2)
    label = "CONTROLLING" if active else "put your hand in the box"
    cv2.putText(frame, label, (int(left * w) + 8, int(top * h) + 24),
                cv2.FONT_HERSHEY_SIMPLEX, 0.6, color, 2, cv2.LINE_AA)


def draw(frame, landmarks, pcts, status, curls=None, open_deg=None, closed_deg=None):
    h, w = frame.shape[:2]
    if landmarks:
        pts = [(int(p.x * w), int(p.y * h)) for p in landmarks]
        for a, b in HAND_CONNECTIONS:
            cv2.line(frame, pts[a], pts[b], (255, 255, 255), 2)
        for x, y in pts:
            cv2.circle(frame, (x, y), 4, (0, 140, 255), -1)

    # Finger bars
    x0, y0 = 20, 40
    for i, name in enumerate(NAMES):
        y = y0 + i * 32
        cv2.putText(frame, f"{name:6s}", (x0, y + 15), cv2.FONT_HERSHEY_SIMPLEX, 0.55,
                    (255, 255, 255), 1, cv2.LINE_AA)
        cv2.rectangle(frame, (x0 + 80, y), (x0 + 280, y + 18), (80, 80, 80), 1)
        if pcts is not None:
            fill = int(2.0 * pcts[i])
            cv2.rectangle(frame, (x0 + 80, y), (x0 + 80 + fill, y + 18), (0, 200, 120), -1)
            cv2.putText(frame, f"{int(pcts[i]):3d}%", (x0 + 290, y + 15),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 1, cv2.LINE_AA)
            if curls is not None:   # debug: raw curl and the calibrated [open-closed] range
                cv2.putText(frame, f"raw {curls[name]:4.0f}  [{open_deg[name]:.0f}-{closed_deg[name]:.0f}]",
                            (x0 + 345, y + 15), cv2.FONT_HERSHEY_SIMPLEX, 0.45,
                            (180, 180, 180), 1, cv2.LINE_AA)

    cv2.putText(frame, status, (20, h - 45), cv2.FONT_HERSHEY_SIMPLEX, 0.6,
                (0, 255, 255), 2, cv2.LINE_AA)
    cv2.putText(frame, "o = open   c = fist   a = auto-learn   d = debug   r = reset   q = quit",
                (20, h - 18), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (200, 200, 200), 1, cv2.LINE_AA)


# ---------------------------------------------------------------- main

def parse_args():
    ap = argparse.ArgumentParser(description="Hand Mime: webcam -> robot hand")
    ap.add_argument("--no-serial", action="store_true", help="don't talk to the STM32")
    ap.add_argument("--headless", action="store_true", help="no video window (use the browser)")
    ap.add_argument("--port", default=None, help="serial port (default: auto)")
    ap.add_argument("--camera", type=int, default=0, help="camera index (default 0)")
    ap.add_argument("--web-port", type=int, default=8080, help="browser preview port")
    ap.add_argument("--no-web", action="store_true", help="turn off the browser preview")
    ap.add_argument("--hands", type=int, default=1,
                    help="hands to look for (1 = fastest; 2 = a hand outside the box can't hide yours)")
    return ap.parse_args()


def _stop(*_):
    raise KeyboardInterrupt   # lets systemd's stop signal save calibration cleanly


def main():
    args = parse_args()
    use_serial = not args.no_serial
    signal.signal(signal.SIGTERM, _stop)
    ensure_model()
    open_deg, closed_deg = load_calibration()
    ser = open_serial(args.port) if use_serial else None
    last_serial_try = time.monotonic()

    preview = None
    if not args.no_web:
        try:
            preview = Preview(args.web_port)
            print(f"Browser preview: http://localhost:{args.web_port}  "
                  f"(from another computer: http://<this machine's IP>:{args.web_port})")
        except OSError as e:
            print(f"Browser preview off (port {args.web_port} busy?): {e}")

    options = vision.HandLandmarkerOptions(
        base_options=mp_python.BaseOptions(model_asset_path=MODEL_PATH),
        running_mode=vision.RunningMode.VIDEO,
        num_hands=args.hands,   # 1 = fast: after finding a hand it only tracks it.
                                # 2 = slower: keeps re-scanning the whole picture for a 2nd hand
        min_hand_detection_confidence=0.5,
        min_hand_presence_confidence=0.5,
        min_tracking_confidence=0.5,
    )
    landmarker = vision.HandLandmarker.create_from_options(options)

    cap = LatestFrame(open_camera(args.camera))   # always work on the newest frame
    if not cap.isOpened():
        sys.exit("Could not open the webcam. On a Mac, allow camera access for Terminal in "
                 "System Settings > Privacy & Security > Camera. On the Jetson, check that "
                 "`ls /dev/video*` shows the camera, then try again.")

    smoothed = None
    filters = [OneEuro() for _ in NAMES]
    show_debug = True
    last_curls = None
    last_send = 0.0
    status = "Show your hand to the camera"

    auto_learn = AUTO_LEARN_DEFAULT
    history = {name: deque(maxlen=HISTORY_LEN) for name in NAMES}
    frames_in_box = 0
    unsaved = False
    last_save = time.monotonic()
    fps_frames, fps_t0 = 0, time.monotonic()
    print("Running. " + ("Ctrl+C to quit." if args.headless
                         else "Click the video window, then press q to quit."))

    try:
        while True:
            ok, frame = cap.read()
            if not ok:
                print("Camera frame failed.")
                break

            # Frame rate report every 5 s (useful on the Jetson)
            fps_frames += 1
            if time.monotonic() - fps_t0 >= 5.0:
                print(f"[vision] {fps_frames / (time.monotonic() - fps_t0):.1f} fps")
                fps_frames, fps_t0 = 0, time.monotonic()

            # Serial unplugged or not there yet? Try to (re)connect every 2 s
            if use_serial and ser is None and time.monotonic() - last_serial_try > 2.0:
                ser = open_serial(args.port, quiet=True)
                last_serial_try = time.monotonic()
            frame = cv2.flip(frame, 1)  # mirror view, feels natural
            rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
            mp_image = mp.Image(image_format=mp.ImageFormat.SRGB, data=rgb)
            result = landmarker.detect_for_video(mp_image, time.monotonic_ns() // 1_000_000)

            # Pick the first detected hand whose palm is inside the control box
            chosen = None
            for i, hand in enumerate(result.hand_landmarks):
                if in_box(hand):
                    chosen = i
                    break

            # Draw any hands outside the box faintly, so you can see they're ignored
            for i, hand in enumerate(result.hand_landmarks):
                if i != chosen:
                    hh, ww = frame.shape[:2]
                    for p in hand:
                        cv2.circle(frame, (int(p.x * ww), int(p.y * hh)), 3, (120, 120, 120), -1)

            landmarks2d = None
            if chosen is not None:
                last_curls = finger_curls(result.hand_world_landmarks[chosen])

                # ---- Auto-learn: record, and every ~1 s adjust the limits ----
                if auto_learn:
                    for name in NAMES:
                        history[name].append(last_curls[name])
                    frames_in_box += 1
                    if frames_in_box % LEARN_EVERY == 0:
                        if learn_step(history, open_deg, closed_deg):
                            unsaved = True

                pcts = curls_to_pct(last_curls, open_deg, closed_deg)
                t_now = time.monotonic()
                smoothed = [max(0.0, min(100.0, f(p, t_now))) for f, p in zip(filters, pcts)]
                landmarks2d = result.hand_landmarks[chosen]

                now = time.monotonic()
                if ser and now - last_send >= 1.0 / SEND_HZ:
                    try:
                        ser.write(make_packet(smoothed))
                    except Exception as e:
                        print(f"Serial write failed ({e}) - reconnecting.")
                        ser.close()
                        ser = None
                    last_send = now
            # (no hand in the box -> nothing sent -> board holds position after 'link lost')
            draw_box(frame, chosen is not None)

            if ser:
                try:
                    incoming = ser.read(512)
                except Exception:
                    incoming = b""
                    ser.close()
                    ser = None
                if incoming:
                    print(incoming.decode(errors="ignore"), end="", flush=True)

            # Save learned calibration every so often
            if unsaved and time.monotonic() - last_save > SAVE_EVERY_S:
                save_calibration(open_deg, closed_deg)
                unsaved = False
                last_save = time.monotonic()

            n = len(history["index"])
            learn_txt = (f"auto-learn ON ({n} samples)" if auto_learn else "auto-learn OFF (press a)")
            draw(frame, landmarks2d, smoothed if landmarks2d else None,
                 f"{status}   |   {learn_txt}",
                 last_curls if (show_debug and landmarks2d) else None, open_deg, closed_deg)
            if preview:
                preview.publish(frame)

            key = -1
            if not args.headless:
                cv2.imshow("Hand Mime", frame)
                key = cv2.waitKey(1) & 0xFF
            if preview:
                web_key = preview.pop_key()
                if web_key:
                    key = ord(web_key)

            if key == ord("q"):
                break
            elif key == ord("o") and last_curls:
                open_deg = dict(last_curls)
                save_calibration(open_deg, closed_deg)
                status = "Saved OPEN calibration"
                print("OPEN:", {k: round(v) for k, v in open_deg.items()})
            elif key == ord("c") and last_curls:
                closed_deg = dict(last_curls)
                save_calibration(open_deg, closed_deg)
                status = "Saved FIST calibration"
                print("CLOSED:", {k: round(v) for k, v in closed_deg.items()})
            elif key == ord("d"):
                show_debug = not show_debug
            elif key == ord("a"):
                auto_learn = not auto_learn
                status = "Auto-learn " + ("ON" if auto_learn else "OFF")
            elif key == ord("r"):
                open_deg, closed_deg = dict(DEFAULT_OPEN), dict(DEFAULT_CLOSED)
                for name in NAMES:
                    history[name].clear()
                unsaved = False
                if os.path.exists(CALIB_PATH):
                    os.remove(CALIB_PATH)
                status = "Calibration reset to defaults"
    except KeyboardInterrupt:
        print("\nStopping.")
    finally:
        if unsaved:
            save_calibration(open_deg, closed_deg)
            print("Saved learned calibration:",
                  {k: (round(open_deg[k]), round(closed_deg[k])) for k in NAMES})
        cap.release()
        if not args.headless:
            cv2.destroyAllWindows()
        landmarker.close()
        if preview:
            preview.close()
        if ser:
            ser.close()


if __name__ == "__main__":
    main()
