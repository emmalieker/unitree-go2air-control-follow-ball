"""
go2_follow_ball.py - the Unitree Go2 follows a coloured ball (e.g. a blue spiky ball) seen by its
front camera, and stops as soon as it loses the ball.

How it works
  1. Colour detection (OpenCV HSV threshold) finds the largest blob of the OBJECT's colour.
  2. Turning keeps the ball centred: yaw rate z = -K_YAW * horizontal offset (-1 left .. +1 right).
  3. Distance is estimated from the ball's apparent width, its real diameter and the camera's field
     of view (v1.4: centre-effective HFOV, fisheye lens). Only blobs that are round enough
     (MIN_ROUNDNESS) and closer than MAX_FOLLOW_M count as the ball (rejects sky, small same-coloured things).
     Farther than STOP_M: walk forward; STOP_M..BACK_M: hold and turn only; closer than BACK_M:
     back up (if ALLOW_BACKWARD).
  4. Commands go out as Sport API Move (api 1008, x = forward m/s, z = yaw rad/s) at SEND_HZ.
     When the ball has been lost for LOST_TIMEOUT_S, or following is paused, StopMove (1003) is sent.
  5. Sitting (v1.1): the dog sits at the start, when the ball has been lost for SIT_AFTER_LOST_S and
     when you pause (f). Seated, it stands up (L2+X, "Stand up from a fall") once the ball is seen
     for WAKE_HOLD_S, waits STAND_SETTLE_S and follows again. With REARM_HIDE = True the ball must
     first be OUT of view for REARM_S (stops a sit/stand loop when the camera still sees the ball).
     States shown: SEATED (re-arming) -> ARMED (waiting for ball) -> RISING -> FOLLOW.
  6. Tilt (v1.6): body pitch (Sport API Euler, api 1007) follows the ball up/down.
     TILT_MODE "full": ball beyond DEAD_Y above/below centre -> tilt fully (PITCH_UP_MAX /
     PITCH_DOWN_MAX); ball past RELEVEL_Y the other way -> level again; TILT_SETTLE_S between changes.
     TILT_MODE "track": tilt rate = K_PITCH * vertical offset outside DEAD_Y.
     v1.6.1: tilts only while the ball is closer than TILT_NEAR_M (farther: walk and turn as usual),
     levels again when it is farther than TILT_NEAR_M + TILT_RELEVEL_M, not in the first
     TILT_AFTER_STAND_S after standing, and re-sends the tilt at TILT_HZ so the posture is held.
     With WALK_WHILE_TILTED = True (default) it keeps walking and turning while tilted. False = no Move
     at all while tilted (no walking, no turning), so a ball held at shoulder height stops it instead of
     walking it into the person. Lost near the top/bottom edge (LOST_EDGE_Y):
     it keeps tilting that way for LOST_TILT_S before sitting. It always levels out before sitting.
     The pitch SIGN is not documented by Unitree: check with key t and set PITCH_SIGN.
  8. Objects (v1.7): the name and size of the object it is looking for are shown on screen; key n cycles
     through OBJECT_PRESETS and "custom" (the dog stops and sits on a switch). "custom" = learn on the fly:
     the dog sits, you hold any round object about LEARN_DIST_M from the lens inside the centre box, and
     after LEARN_HOLD_S of steady detection its colour and diameter are locked (this run only; a preset line
     to paste into OBJECT_PRESETS is printed). Round objects are found without a known colour: the centre
     box is split into LEARN_CLUSTERS colour groups (k-means, Lab colour), and the group whose blob is
     round (MIN_ROUNDNESS), covers the box centre and lies inside the box is taken. Key c uses the same
     search (colour only, size kept), so objects outside the box are never sampled.
  7. LED (v1.6): steady green = ball seen, steady red = ball not seen, flashing red = locked
     (paused with f, or after the e-stop). VUI api 1007; sent even in DRY_RUN.

Object: OBJECT = a key of OBJECT_PRESETS uses its preset colour and size; OBJECT = "custom" learns a new
object at the start (see 8). Press l with the ball in the centre box to re-measure its colour; the
range is used at once and printed. Hold the ball at a measured 1 m and compare the distance shown on
screen to check CAMERA_HFOV_DEG. Learned diameters scale with the hold distance: +-10 cm at 0.55 m
gives about +-18 % in diameter and in all distances. Red objects (hue near 0/179) may calibrate poorly.

Keys (video window focused)
  f = start / pause (starts PAUSED; pausing sits)  l = calibrate colour from a round object in the centre box
  n = next object (presets, then "custom" = learn a new one)
  0 = DAMPING (L2+B, soft e-stop, also pauses)   1 = Reset / Stand up from a fall (L2+X)
  2 = Sit (R1+B, also pauses; f resumes)        t = tilt test (nose DOWN by PITCH_DOWN_MAX for 2 s)
  c = next camera (CAMERA_SOURCES; pauses following)   l = learn colour (was c)
  q / Esc = quit (sends StopMove first)

Video window: mask outline, ball circle, centre box, dead bands, state (PAUSED / FOLLOWING / LOST),
the command being sent, estimated distance vs target, FPS.

Safety: the dog WALKS. Large clear area, nobody between dog and obstacles, physical remote in hand
(L2+B = soft stop). Stand the dog up first (key 1). Unitree app closed (one WebRTC client at a time).
DRY_RUN = True computes and shows the commands but sends no motion (keys 0, 1, 2, t and the LED still send).
Colour detection can lock onto any object of the same colour: keep other objects of that colour out of view.

Requires: pip install unitree_webrtc_connect opencv-python numpy
Run:      python3 go2_follow_ball.py

v1.8.0: c switches the camera live (CAMERA_SOURCES); switching pauses following (f resumes).
        Colour calibration moved from c to l (LEARN_KEY).

Author: Emma L. D. Lieker, 2026-12-02 (1.7.0: 2026-12-16; 1.7.1, 1.7.2: 2026-12-17; 1.8.0: 2026-12-18), Version 1.8.0
"""

# =============================================================================
# MASTER VALUES  (edit only this block)
# =============================================================================
CONN_METHOD    = "LocalSTA"     # "LocalSTA" (home Wi-Fi) or "LocalAP"
ROBOT_IP       = None           # None = auto-discover; or "192.168.x.y"
SERIAL_NUMBER  = None           # optional, if several robots are on the network
DISCOVERY_S    = 3
CAMERA_SOURCE  = "dog"          # "dog" = the dog's front camera; 0 = laptop camera (test only)
CAMERA_SOURCES = ["dog", 0, 1]  # window key CAMERA_KEY cycles through these ("dog" needs ROBOT_CONNECT)
CAMERA_KEY     = "c"            # same camera key in every script
LEARN_KEY      = "l"            # colour calibration from the centre box (was c)
ROBOT_CONNECT  = True           # False = local-camera test, nothing is sent
DRY_RUN        = False            # True = show commands only; set False to let the dog walk

# --- Object --------------------------------------------------------------------
OBJECT         = "blueball"   # a preset below, or "custom" (learn on the fly, see LEARN_*); key n cycles. Repo default: "tennisball"
OBJECT_PRESETS = {              # HSV on OpenCV scale (H 0..179, S/V 0..255); diameter in metres
    "tennisball": {"hsv": ((25, 80, 90), (45, 255, 255)), "diameter_m": 0.067},  # optic yellow, ITF 6.54-6.86 cm
    "basketball": {"hsv": ((5, 120, 70), (20, 255, 255)), "diameter_m": 0.24},    # classic orange, size 7 (~24 cm)
    "blueball": {"hsv": ((95, 120, 50), (130, 255, 255)), "diameter_m": 0.09},     # blue spiky ball, fist-sized
    # "orangeballdark": {"hsv": ((0, 145, 120), (5, 255, 255)), "diameter_m": 0.054},   # neon orange rubber ball, 17 cm circumference
    # "orangeballlight": {"hsv": ((5, 120, 70), (20, 255, 255)), "diameter_m": 0.054},   # neon orange rubber ball, 17 cm circumference
    # "orangeballdog": {"hsv": ((172, 110, 90), (179, 255, 255)), "diameter_m": 0.054},   # neon orange rubber ball, 17 cm circumference (dog camera)
    }
# Custom Object Settings
LEARN_BOX      = 0.35           # centre box (fraction of image width): c and "custom" look only inside it
LEARN_DIST_M   = 0.55           # "custom": hold the object this far from the lens (arm's length)
LEARN_HOLD_S   = 2.0            # "custom": steady detection this long -> colour + diameter locked
LEARN_STABLE   = 0.15           # timer restarts if the diameter changes by more than this fraction...
LEARN_HUE_TOL  = 8              # ...or the hue by more than this (OpenCV H units, 0..179)
LEARN_CLUSTERS = 3              # colour groups the box is split into (object + background)
CALIB_MARGIN   = (10, 60, 60)   # +- H, S, V around the sampled median
MIN_DIAMETER_PX = 10            # ignore blobs smaller than this
CAMERA_HFOV_DEG = 78            # centre-effective HFOV (9 cm ball = 5.6% of width at 1 m, 2026-12-01); edges ~103 (fisheye)
MIN_ROUNDNESS  = 0.5            # blob area / enclosing-circle area; ball ~0.7-0.9, sky strips / bars much lower

# --- Following -------------------------------------------------------------------
MAX_FOLLOW_M   = 1.5            # ignore the ball farther than this (also sets the minimum blob size)
STOP_M         = 0.3            # walk forward while the ball is farther than this
BACK_M         = 0.2            # back up only when the ball is closer than this
DEAD_X         = 0.10           # no turning while |offset| < this (offset -1..1)
K_YAW          = 1.2            # rad/s per unit of offset
K_FWD          = 0.8            # m/s per metre beyond STOP_M
MAX_YAW        = 0.8            # rad/s
MAX_FWD        = 0.4            # m/s forward (Go2 walks up to ~2.5 m/s; keep low)
MAX_BACK       = 0.2            # m/s backward (fixed speed while closer than BACK_M)
ALLOW_BACKWARD = True           # back off when the ball is closer than BACK_M
SMOOTH         = 0.5            # 0 = no smoothing .. 0.9 = heavy (exponential average of the ball)
LOST_TIMEOUT_S = 0.5            # ball unseen this long -> StopMove
SEND_HZ        = 10             # Move commands per second

# --- Sitting (show + safe idle) ------------------------------------------------
SIT_AT_START   = True           # sit right after connecting
SIT_WHEN_LOST  = True           # sit when the ball is lost (False = just stop, standing)
SIT_ON_PAUSE   = True           # sit when you pause with f
SIT_AFTER_LOST_S = 1.5          # ball lost this long while following -> sit
REARM_HIDE     = False          # True = after sitting, the ball must be hidden before the dog can wake again
REARM_S        = 1.0            # REARM_HIDE: ball must be OUT of view this long (after STAND_SETTLE_S)
WAKE_HOLD_S    = 1.0            # seated + armed: ball seen this long -> stand up
STAND_SETTLE_S = 2.0            # posture change time: after standing before walking, after sitting

# --- Tilt tracking (v1.6) -------------------------------------------------------
TILT_TRACK     = True           # body pitch follows the ball up/down
TILT_MODE      = "full"         # "full" = tilt fully up/down at once; "track" = gradual (K_PITCH)
DEAD_Y         = 0.4            # no tilting while |vertical offset| < this (offset -1 top .. +1 bottom)
RELEVEL_Y      = 0.4            # full: tilted and ball this far past centre the other way -> level
TILT_SETTLE_S  = 1.0            # full: wait this long after a tilt change before the next one
K_PITCH        = 0.3            # track: tilt rate, rad/s per unit of vertical offset
PITCH_UP_MAX   = 0.3            # max nose-up, rad (~17 deg; Unitree limit 0.75)
PITCH_DOWN_MAX = 0.5            # max nose-down, rad (~29 deg; Unitree limit 0.75)
PITCH_SIGN     = +1             # +1 if key t tilts the nose DOWN, else -1 (sign undocumented)
TILT_HZ        = 5              # Euler updates per second
WALK_WHILE_TILTED = True        # True (default) = keeps walking/turning while tilted; False = no walking AND no turning while tilted
LOST_EDGE_Y    = 0.6            # ball lost with |vertical offset| > this -> keep tilting that way...
LOST_TILT_S    = 1.5            # ...for this long (s) before sitting
TILT_NEAR_M    = 0.8            # tilt only while the ball is closer than this (m)
TILT_RELEVEL_M = 0.2            # level again when the ball is farther than TILT_NEAR_M + this
TILT_AFTER_STAND_S = 1.0        # no tilting this long after standing up (+ STAND_SETTLE_S)

# --- LED indicator (v1.6) --------------------------------------------------------
LED_ON         = True           # front colour LED shows the state (sent even in DRY_RUN)
LED_BALL       = "green"        # ball seen (steady)
LED_LOST       = "red"          # ball not seen (steady)
LED_LOCKED     = "red"          # paused with f or after the e-stop (flashing)
LED_FLASH_MS   = 500            # flash period, ms (library: 499 .. time * 1000)
LED_REFRESH_S  = 2.0            # re-sent this often; each lasts LED_REFRESH_S + 1 s, so it lapses if the script stops

# --- Keys and remote frames ----------------------------------------------------
ESTOP_BUTTONS  = ["L2", "B"]    # key 0: Damping (soft e-stop)
RESET_BUTTONS  = ["L2", "X"]    # key 1 and wake-up: Stand up from a fall (also ends Sit)
SIT_BUTTONS    = ["R1", "B"]    # key 2 and auto-sit: Sit Down
PRESS_S        = 0.5
NEUTRAL_S      = 0.3
REMOTE_HZ      = 20
KEYS_BITMAP    = ["R1", "L1", "Start", "Select", "R2", "L2", "F1", "F2",
                  "A", "B", "X", "Y", "Up", "Right", "Down", "Left"]  # bits 0..15
LOG_DIR        = "logs"         # relative = next to this script
# =============================================================================

import os
import sys
import csv
import json
import math
import time
import asyncio
import logging
import threading
from datetime import datetime

import cv2

_WIN_RECT = os.environ.get("GO2_WIN_RECT")   # demo launcher: "x,y,w,h" (screen points) for this script's window
if _WIN_RECT:   # every frame is letterboxed to the slot, so the window opens at exactly that size (no refit)
    _WX, _WY, _WW, _WH = map(int, _WIN_RECT.split(",")); _WH = max(_WH - 28, 100)   # 28 pt title bar
    _imshow0, _placed = cv2.imshow, set()
    def _imshow_fit(name, img):
        ih, iw = img.shape[:2]; s = min(_WW / iw, _WH / ih)
        img = cv2.resize(img, (max(1, int(iw * s)), max(1, int(ih * s))))
        py, px = _WH - img.shape[0], _WW - img.shape[1]
        _imshow0(name, cv2.copyMakeBorder(img, py // 2, py - py // 2, px // 2, px - px // 2, cv2.BORDER_CONSTANT, value=0))
        if name not in _placed: _placed.add(name); cv2.moveWindow(name, _WX, _WY)
    cv2.imshow = _imshow_fit
import numpy as np
from unitree_webrtc_connect import UnitreeWebRTCConnection, WebRTCConnectionMethod, discover_ip_sn

# ---- Derived values ---------------------------------------------------------
logging.basicConfig(level=logging.FATAL)
_HERE     = os.path.dirname(os.path.abspath(__file__))
_LOG_DIR  = LOG_DIR if os.path.isabs(LOG_DIR) else os.path.join(_HERE, LOG_DIR)
_LOG_PATH = os.path.join(_LOG_DIR, f"go2_follow_ball_{datetime.now():%Y%m%d_%H%M%S}.csv")
_TOPIC_SPORT, _TOPIC_WC = "rt/api/sport/request", "rt/wirelesscontroller"
_TOPIC_VUI = "rt/api/vui/request"
_LED_TIME  = int(math.ceil(LED_REFRESH_S)) + 1                         # s each LED command lasts
_TILT_ZERO = 0.02                                                      # rad; |tilt| below this counts as level
if TILT_MODE not in ("full", "track"):
    sys.exit('TILT_MODE must be "full" or "track"')
_DOG_CAM  = CAMERA_SOURCE == "dog"
_DT       = 1.0 / SEND_HZ
_KERNEL   = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
_WIN      = "Go2 follow ball"
_GREEN, _RED, _YEL, _WHITE = (0, 200, 0), (0, 0, 255), (0, 200, 255), (255, 255, 255)
_OBJECTS  = list(OBJECT_PRESETS) + ["custom"]                         # order of key n
if OBJECT not in _OBJECTS:
    sys.exit(f"OBJECT must be one of {_OBJECTS}")
_TAN_HALF = math.tan(math.radians(CAMERA_HFOV_DEG) / 2)                 # distance = diameter / (2 * frac * this)
if not (0.05 <= LEARN_BOX <= 1.0 and LEARN_DIST_M > 0 and LEARN_CLUSTERS >= 2):
    sys.exit("Need 0.05 <= LEARN_BOX <= 1, LEARN_DIST_M > 0, LEARN_CLUSTERS >= 2")
if not _DOG_CAM and not isinstance(CAMERA_SOURCE, int):
    sys.exit('CAMERA_SOURCE must be "dog" or a camera number (0, 1, ...)')
if _DOG_CAM and not ROBOT_CONNECT:
    sys.exit('ROBOT_CONNECT = False needs a local camera (CAMERA_SOURCE = 0, 1, ...)')
if not (0 < BACK_M < STOP_M < MAX_FOLLOW_M):
    sys.exit("Need 0 < BACK_M < STOP_M < MAX_FOLLOW_M")
if not (0 <= PITCH_UP_MAX <= 0.75 and 0 <= PITCH_DOWN_MAX <= 0.75 and PITCH_SIGN in (1, -1)):
    sys.exit("Tilt limits must be within Unitree's Euler range (0..0.75 rad) and PITCH_SIGN +1 or -1")
if not 499 <= LED_FLASH_MS <= _LED_TIME * 1000:
    sys.exit("LED_FLASH_MS must be between 499 and (LED_REFRESH_S + 1) * 1000")
if not (0 < MAX_FWD <= 1.0 and 0 <= MAX_BACK <= 0.5 and 0 < MAX_YAW <= 1.5):
    sys.exit("Speed limits out of the script's safe range (MAX_FWD <= 1.0, MAX_BACK <= 0.5, MAX_YAW <= 1.5)")


def mask_of_bin(m):
    return cv2.morphologyEx(cv2.morphologyEx(m, cv2.MORPH_OPEN, _KERNEL), cv2.MORPH_CLOSE, _KERNEL)


def mask_of(rgb_hsv, lo, hi):
    return mask_of_bin(cv2.inRange(rgb_hsv, np.array(lo, np.uint8), np.array(hi, np.uint8)))


def find_ball(img, lo, hi, min_frac):
    """Largest round, near-enough blob of the colour -> (cx, cy, radius_px, contour, roundness) or None."""
    m = mask_of(cv2.cvtColor(img, cv2.COLOR_BGR2HSV), lo, hi)
    cs, _ = cv2.findContours(m, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    w, best = img.shape[1], None
    for c in sorted(cs, key=cv2.contourArea, reverse=True):
        (x, y), r = cv2.minEnclosingCircle(c)      # works for spiky outlines too
        if 2 * r < max(MIN_DIAMETER_PX, min_frac * w):
            break                                   # sorted by area: the rest are smaller still
        roundness = cv2.contourArea(c) / (math.pi * r * r)
        if roundness >= MIN_ROUNDNESS:
            best = (x, y, r, c, roundness)
            break
    return best


def command(offset, dist):
    """Ball offset (-1..1, + = image right) and distance (m) -> (x m/s, z rad/s). Image right = dog's right."""
    z = 0.0 if abs(offset) < DEAD_X else -K_YAW * offset           # + z = turn left
    if dist > STOP_M:
        x = min(MAX_FWD, K_FWD * (dist - STOP_M))                      # follow
    elif dist < BACK_M and ALLOW_BACKWARD:
        x = -MAX_BACK                                                   # too close: back up
    else:
        x = 0.0                                                         # hold, turn only
    return round(x, 3), round(max(-MAX_YAW, min(MAX_YAW, z)), 3)


def box_of(img):
    """Centre box (x0, y0, x1, y1), LEARN_BOX of the image width, square, clipped to the image."""
    h, w = img.shape[:2]
    b = max(4, min(int(w * LEARN_BOX / 2), h // 2))
    return w // 2 - b, h // 2 - b, w // 2 + b, h // 2 + b


def learn_in_box(img):
    """Round object in the centre box, any colour -> (lo, hi, hue, diameter_frac, cx, cy, r) or None.
    The box is split into LEARN_CLUSTERS colour groups (k-means in Lab); the group whose blob covers the box
    centre, is round enough and lies inside the box wins; its own pixels give the HSV range."""
    x0, y0, x1, y1 = box_of(img)
    patch = img[y0:y1, x0:x1]
    lab = cv2.cvtColor(patch, cv2.COLOR_BGR2LAB).reshape(-1, 3).astype(np.float32)
    crit = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 10, 1.0)
    _, labels, _ = cv2.kmeans(lab, LEARN_CLUSTERS, None, crit, 2, cv2.KMEANS_PP_CENTERS)
    labels = labels.reshape(patch.shape[:2])
    bh, bw = labels.shape
    best = None
    for k in range(LEARN_CLUSTERS):
        m = mask_of_bin((labels == k).astype(np.uint8) * 255)
        cs, _ = cv2.findContours(m, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        for c in cs:
            (x, y), r = cv2.minEnclosingCircle(c)
            if (2 * r < MIN_DIAMETER_PX or cv2.pointPolygonTest(c, (bw / 2, bh / 2), False) < 0
                    or x - r < 1 or y - r < 1 or x + r > bw - 1 or y + r > bh - 1):
                continue                            # too small, off centre, or touches the box (= background)
            rnd = cv2.contourArea(c) / (math.pi * r * r)
            if rnd >= MIN_ROUNDNESS and (best is None or rnd > best[0]):
                best = (rnd, c, x, y, r, m)
    if best is None:
        return None
    _, c, x, y, r, m = best
    fill = np.zeros_like(m)
    cv2.drawContours(fill, [c], -1, 255, -1)
    px = cv2.cvtColor(patch, cv2.COLOR_BGR2HSV)[(fill > 0) & (m > 0)]
    if len(px) < 20:
        return None
    med = np.median(px, axis=0)
    lo = tuple(int(max(0, v - d)) for v, d in zip(med, CALIB_MARGIN))
    hi = tuple(int(min(179 if i == 0 else 255, v + d)) for i, (v, d) in enumerate(zip(med, CALIB_MARGIN)))
    return lo, hi, float(med[0]), 2 * r / img.shape[1], x0 + x, y0 + y, r


def resolve_ip():
    if CONN_METHOD != "LocalSTA" or ROBOT_IP:
        return ROBOT_IP
    found = discover_ip_sn(timeout=DISCOVERY_S, device_type="Go2", sn=SERIAL_NUMBER) or {}
    if SERIAL_NUMBER in found:
        return found[SERIAL_NUMBER]
    if len(found) == 1 and not SERIAL_NUMBER:
        return next(iter(found.values()))
    sys.exit(f"Robot not found uniquely ({found}). Set ROBOT_IP or SERIAL_NUMBER.")


def main():
    obj = {"name": OBJECT, "lo": None, "hi": None, "d": None, "calib": False}

    def set_object(name):
        """Preset -> colour + size at once; "custom" -> learn (colour + size locked later)."""
        p = OBJECT_PRESETS.get(name)
        obj.update(name=name, calib=False, lo=p["hsv"][0] if p else None, hi=p["hsv"][1] if p else None,
                   d=p["diameter_m"] if p else None)
    set_object(OBJECT)
    learn = {"on": OBJECT == "custom", "t0": None, "hue": 0.0, "fracs": []}
    print("The dog WALKS in this script. Clear area, remote in hand, dog standing.")
    if input(f"Type 'yes' to start (DRY_RUN = {DRY_RUN}): ").strip().lower() != "yes":
        sys.exit("Not approved. Nothing was sent.")
    os.makedirs(_LOG_DIR, exist_ok=True)
    fh = open(_LOG_PATH, "w", newline="")
    log = csv.writer(fh)
    log.writerow(["wall_time", "topic", "data_json", "note"])
    stamp = lambda: datetime.now().isoformat(timespec="milliseconds")

    # WebRTC in a background asyncio loop; OpenCV on the main thread (macOS GUI rule).
    loop = asyncio.new_event_loop()
    threading.Thread(target=loop.run_forever, daemon=True).start()
    latest = {"img": None, "n": 0}
    conn = cap = None
    cam = {"src": CAMERA_SOURCE}                           # the camera in use (CAMERA_KEY switches it)

    async def on_track(track):
        while True:
            frame = await track.recv()
            if cam["src"] == "dog":                        # dog video arrives always; used only when selected
                latest["img"], latest["n"] = frame.to_ndarray(format="bgr24"), latest["n"] + 1

    if ROBOT_CONNECT:
        ip = resolve_ip()
        print(f"Connecting via {CONN_METHOD} to {ip}...")
        conn = UnitreeWebRTCConnection(getattr(WebRTCConnectionMethod, CONN_METHOD), ip=ip)

        async def setup():
            await conn.connect()
            if _DOG_CAM or "dog" in CAMERA_SOURCES:
                conn.video.add_track_callback(on_track)
                conn.video.switchVideoChannel(True)
        asyncio.run_coroutine_threadsafe(setup(), loop).result(timeout=30)
    if not _DOG_CAM:
        cap = cv2.VideoCapture(CAMERA_SOURCE)
        if not cap.isOpened():
            sys.exit(f"Camera {CAMERA_SOURCE} could not be opened (macOS: allow camera access).")

    def request(topic, api_id, param, note):
        """API request (sport / vui), sent on the asyncio thread (fire and forget)."""
        log.writerow([stamp(), topic, json.dumps({"api_id": api_id, **param}), note])
        if conn is None:
            return
        req = {"header": {"identity": {"id": int(time.time() * 1000) % 2147483648, "api_id": api_id}},
               "parameter": json.dumps(param)}
        loop.call_soon_threadsafe(conn.datachannel.pub_sub.publish_without_callback, topic, req, "req")

    def sport(api_id, param, note):
        request(_TOPIC_SPORT, api_id, param, note)

    def euler(t, note):
        """Body pitch t (rad, + = nose down; PITCH_SIGN maps it to the robot). Not sent in DRY_RUN."""
        if DRY_RUN:
            log.writerow([stamp(), "-", "-", f"dry run: {note} {t:+.2f}"])
        else:
            sport(1007, {"x": 0.0, "y": PITCH_SIGN * t, "z": 0.0}, note)

    def led(color, flash_ms):
        p = {"color": color, "time": _LED_TIME}
        if flash_ms:
            p["flash_cycle"] = flash_ms
        request(_TOPIC_VUI, 1007, p, "led")

    async def tilt_test():
        sport(1002, {}, "BalanceStand (tilt test)")
        sport(1007, {"x": 0.0, "y": PITCH_SIGN * PITCH_DOWN_MAX, "z": 0.0}, "tilt test (nose should go DOWN)")
        await asyncio.sleep(2.0)
        sport(1007, {"x": 0.0, "y": 0.0, "z": 0.0}, "level (tilt test)")

    async def press(buttons, note):
        mask = sum(1 << KEYS_BITMAP.index(b) for b in buttons)
        for keys, secs, n in ((0, NEUTRAL_S, "neutral"), (mask, PRESS_S, note), (0, NEUTRAL_S, "neutral")):
            for _ in range(max(1, round(secs * REMOTE_HZ))):
                conn.datachannel.pub_sub.publish_without_callback(
                    _TOPIC_WC, {"lx": 0.0, "ly": 0.0, "rx": 0.0, "ry": 0.0, "keys": keys})
                await asyncio.sleep(1.0 / REMOTE_HZ)
        log.writerow([stamp(), _TOPIC_WC, json.dumps({"keys": mask}), note])

    active, moving = False, False             # active = f pressed; moving = last sent was a Move
    state, rise_t, sit_t, seen_since = "STANDING", 0.0, 0.0, None  # SEATED/ARMED/RISING/FOLLOW/STANDING
    sm, rnd = None, 0.0                        # smoothed (cx, cy, r), roundness of the last ball
    tilt = sent_tilt = 0.0                     # body pitch, rad (+ = nose down): wanted / last sent
    last_oy, last_tilt_t, last_tilt_send, tilt_change_t = 0.0, 0.0, 0.0, 0.0
    last_dist = 99.0                           # last distance estimate of the ball (m)
    led_state, led_t = None, 0.0
    last_seen, last_send, last_frame, fps = 0.0, 0.0, 0.0, 0.0
    seen_n, msg, msg_until = 0, "", 0.0
    blank = np.full((360, 640, 3), 40, np.uint8)
    cv2.putText(blank, "waiting for video...  q = quit", (20, 180), cv2.FONT_HERSHEY_SIMPLEX, 0.8, _WHITE, 2)
    cv2.imshow(_WIN, blank)
    print(f"Object {OBJECT}. Keys: f = follow/pause, l = learn colour, c = next camera, n = next object, 0 = E-STOP, 1 = RESET, 2 = SIT, t = tilt test, q = quit. "
          f"Log: {_LOG_PATH}")

    def stop(note):
        nonlocal moving
        if moving:
            if not DRY_RUN:
                sport(1003, {}, note)
            moving = False

    async def level_then(buttons, note):
        """Level the body (Euler 0), wait for it, then press the buttons."""
        sport(1007, {"x": 0.0, "y": 0.0, "z": 0.0}, "level")
        await asyncio.sleep(1.0)
        await press(buttons, note)

    def posture(buttons, note):
        """Sit / stand via the virtual remote (not sent in DRY_RUN); levels a tilted body first."""
        nonlocal tilt, sent_tilt
        level = sent_tilt != 0.0
        tilt = sent_tilt = 0.0
        log.writerow([stamp(), "-", "-", f"{'dry run: ' if DRY_RUN else ''}{note}"])
        if conn and not DRY_RUN:
            asyncio.run_coroutine_threadsafe(level_then(buttons, note) if level else press(buttons, note), loop)
        return f"{'DRY RUN: would ' if DRY_RUN else ''}{note}"

    if SIT_AT_START:
        msg, msg_until, state = posture(SIT_BUTTONS, "sit (start)"), time.monotonic() + 3, "SEATED"
        sit_t = time.monotonic()

    try:
        while True:
            now = time.monotonic()
            if cap is not None:
                ok, frame = cap.read()
                if ok:
                    latest["img"], latest["n"] = frame, latest["n"] + 1
            img = latest["img"]
            if img is not None and latest["n"] != seen_n:
                seen_n, fps, last_frame = latest["n"], 1.0 / max(now - last_frame, 1e-6), now
                h, w = img.shape[:2]
                view = img.copy()
                k_dist = obj["d"] / (2 * _TAN_HALF) if obj["d"] else None
                ball = find_ball(img, obj["lo"], obj["hi"], k_dist / MAX_FOLLOW_M) if k_dist else None
                if learn["on"]:                                 # "custom": learn a round object in the box
                    got = learn_in_box(img)
                    ok_ = got is not None and learn["t0"] is not None and \
                        abs(got[3] - np.mean(learn["fracs"])) <= LEARN_STABLE * np.mean(learn["fracs"]) and \
                        min(abs(got[2] - learn["hue"]), 180 - abs(got[2] - learn["hue"])) <= LEARN_HUE_TOL
                    if got is None:
                        learn.update(t0=None, fracs=[])
                    elif not ok_:
                        learn.update(t0=now, hue=got[2], fracs=[got[3]])
                    else:
                        learn["fracs"].append(got[3])
                    if got is not None:
                        cv2.circle(view, (int(got[4]), int(got[5])), int(got[6]), _YEL, 2)
                    if got is not None and learn["t0"] is not None and now - learn["t0"] >= LEARN_HOLD_S:
                        d = float(np.mean(learn["fracs"])) * 2 * LEARN_DIST_M * _TAN_HALF
                        obj.update(lo=got[0], hi=got[1], d=d)
                        learn.update(on=False, t0=None, fracs=[])
                        state, sit_t, sm, seen_since = "SEATED", now, None, None   # settle, then wake as usual
                        msg, msg_until = f"LEARNED: {d * 100:.1f} cm, HSV {got[0]}..{got[1]}", now + 6
                        print(msg + f'\n  preset line: "learned": {{"hsv": ({got[0]}, {got[1]}), '
                              f'"diameter_m": {d:.3f}}},')
                        log.writerow([stamp(), "-", "-", msg])
                if ball:
                    x0, y0, r0, cnt, rnd = ball
                    sm = (x0, y0, r0) if sm is None else tuple(SMOOTH * a + (1 - SMOOTH) * b
                                                                for a, b in zip(sm, (x0, y0, r0)))
                    last_seen, seen_since = now, seen_since or now
                    last_oy = (y0 - h / 2) / (h / 2)                     # -1 top .. +1 bottom
                    cv2.drawContours(view, [cnt], -1, _YEL, 1)
                    cv2.circle(view, (int(sm[0]), int(sm[1])), int(sm[2]), _GREEN, 2)
                lost = now - last_seen > LOST_TIMEOUT_S
                if lost:
                    sm, seen_since = None, None
                x_cmd = z_cmd = 0.0
                if sm is not None:
                    offset, dist = (sm[0] - w / 2) / (w / 2), k_dist / (2 * sm[2] / w)
                    x_cmd, z_cmd = command(offset, dist)
                    cv2.putText(view, f"distance ~{dist:.2f} m (go >{STOP_M}, back <{BACK_M})  "
                                f"size {2 * sm[2] / w:.3f}  round {rnd:.2f}  offset {offset:+.2f}",
                                (10, h - 40), cv2.FONT_HERSHEY_SIMPLEX, 0.6, _WHITE, 2)
                    last_dist = dist
                dt_t, last_tilt_t = min(now - last_tilt_t, 0.2), now
                if TILT_TRACK and active and state == "FOLLOW":
                    can_tilt = last_dist < TILT_NEAR_M and now - rise_t >= STAND_SETTLE_S + TILT_AFTER_STAND_S
                    oy = (sm[1] - h / 2) / (h / 2) if sm is not None and can_tilt else None  # -1 top .. +1 bottom
                    lost_edge = (can_tilt and lost and abs(last_oy) > LOST_EDGE_Y
                                 and now - last_seen < LOST_TILT_S)
                    if sm is not None and tilt != 0.0 and last_dist > TILT_NEAR_M + TILT_RELEVEL_M:
                        tilt, tilt_change_t = 0.0, now                  # ball moved away: level, follow
                    if TILT_MODE == "full":
                        if lost_edge:                                   # keep looking that way
                            oy = math.copysign(1.0, last_oy)
                        if oy is not None and now - tilt_change_t >= TILT_SETTLE_S:
                            new = tilt
                            if (tilt < 0 and oy > RELEVEL_Y) or (tilt > 0 and oy < -RELEVEL_Y):
                                new = 0.0                               # ball went back the other way
                            elif tilt == 0.0 and oy < -DEAD_Y:
                                new = -PITCH_UP_MAX
                            elif tilt == 0.0 and oy > DEAD_Y:
                                new = PITCH_DOWN_MAX
                            if new != tilt:
                                tilt, tilt_change_t = new, now
                    else:
                        if oy is not None and abs(oy) > DEAD_Y:
                            tilt += K_PITCH * oy * dt_t
                        elif lost_edge:
                            tilt += K_PITCH * math.copysign(1.0, last_oy) * dt_t
                    tilt = min(PITCH_DOWN_MAX, max(-PITCH_UP_MAX, tilt))
                    if not WALK_WHILE_TILTED and (abs(tilt) > _TILT_ZERO or abs(sent_tilt) > _TILT_ZERO):
                        x_cmd = z_cmd = 0.0                             # tilted: no walking, no turning
                    if now - last_tilt_send >= 1.0 / TILT_HZ and (abs(tilt - sent_tilt) > 0.005
                                                                   or abs(tilt) > _TILT_ZERO):  # keep alive
                        if sent_tilt == 0.0 and not DRY_RUN:
                            stop("tilt")
                            sport(1002, {}, "BalanceStand (tilt)")
                        euler(tilt, "tilt")
                        sent_tilt, last_tilt_send = tilt, now
                motion = ("BACKING UP" if x_cmd < 0 else "FOLLOWING" if x_cmd > 0 else
                          "TURNING" if z_cmd != 0 else "HOLDING")      # shown + logged, from the command
                absent = now - last_seen
                if not active:
                    stop("paused")
                    if state in ("RISING", "FOLLOW") and SIT_ON_PAUSE:   # posture() levels first
                        msg, msg_until, state = posture(SIT_BUTTONS, "sit (paused)"), now + 3, "SEATED"
                        sit_t = now
                elif state == "SEATED":                       # settle (and, with REARM_HIDE, ball hidden)
                    if (now - max(last_seen, sit_t + STAND_SETTLE_S) >= REARM_S if REARM_HIDE
                            else now - sit_t >= STAND_SETTLE_S):
                        state = "ARMED"
                elif state == "ARMED":
                    if seen_since is not None and now - seen_since >= WAKE_HOLD_S:
                        msg, msg_until = posture(RESET_BUTTONS, "stand up (ball seen)"), now + 3
                        state, rise_t = "RISING", now
                elif state == "RISING":
                    if now - rise_t >= STAND_SETTLE_S:
                        state = "FOLLOW"
                elif state == "FOLLOW":
                    if not lost and (x_cmd or z_cmd) and now - last_send >= _DT:
                        if not DRY_RUN:
                            sport(1008, {"x": x_cmd, "y": 0.0, "z": z_cmd}, f"follow ({motion.lower()})")
                        moving, last_send = True, now
                    elif not lost and not (x_cmd or z_cmd):
                        stop("hold")                                    # no Move(0,0) over a tilt
                    if lost:
                        stop("ball lost")
                        edge = TILT_TRACK and abs(last_oy) > LOST_EDGE_Y
                        if SIT_WHEN_LOST and absent >= max(SIT_AFTER_LOST_S, LOST_TILT_S if edge else 0.0):
                            msg, msg_until = posture(SIT_BUTTONS, "sit (ball lost)"), now + 3
                            state, sit_t = "SEATED", now

                # overlay: centre box, dead band, state
                bx0, by0, bx1, by1 = box_of(img)
                cv2.rectangle(view, (bx0, by0), (bx1, by1), _YEL if learn["on"] else _WHITE, 2 if learn["on"] else 1)
                for sx in (-1, 1):
                    xx = int(w / 2 + sx * DEAD_X * w / 2)
                    cv2.line(view, (xx, 0), (xx, h), (120, 120, 120), 1)
                label = {"SEATED": "SEATED - hide the ball to re-arm" if REARM_HIDE else "SEATED", "ARMED": "ARMED - show the ball",
                         "RISING": "STANDING UP", "STANDING": "STANDING",
                         "FOLLOW": "LOST - stopped" if lost else motion}[state]
                col = _YEL if not active else (_GREEN if state == "FOLLOW" and not lost else _RED
                                               if state == "FOLLOW" else _WHITE)
                if learn["on"]:
                    held = now - learn["t0"] if learn["t0"] is not None else 0.0
                    label = f"LEARNING - hold it ~{LEARN_DIST_M * 100:.0f} cm away in the box {held:.1f}/{LEARN_HOLD_S:.1f} s"
                cv2.putText(view, f"{'' if active else 'PAUSED (f)  '}{label}{'  DRY RUN' if DRY_RUN else ''}",
                            (10, 30),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.9, col, 2)
                if LED_ON and conn:
                    want = ((LED_LOCKED, LED_FLASH_MS) if not active else (LED_BALL, 0) if not lost
                            else (LED_LOST, 0))
                    if want and (want != led_state or now - led_t >= LED_REFRESH_S):
                        led(*want)
                        led_t = now
                    led_state = want
                cv2.putText(view, f"cmd x {x_cmd:+.2f} m/s  z {z_cmd:+.2f} rad/s  tilt {tilt:+.2f} rad   {fps:.0f} fps", (10, 60),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.6, _WHITE, 2)
                size = f"{obj['d'] * 100:.1f} cm" if obj["d"] else "learning..."
                cv2.putText(view, f"OBJECT: {obj['name']} ({size}){'  c-calibrated' if obj['calib'] else ''}   n = next",
                            (10, 90), cv2.FONT_HERSHEY_SIMPLEX, 0.6, _YEL, 2)
                if now < msg_until:
                    cv2.putText(view, msg, (10, h - 12), cv2.FONT_HERSHEY_SIMPLEX, 0.6, _YEL, 2)
                cv2.imshow(_WIN, view)

            key = cv2.waitKey(1) & 0xFF
            if key == ord("0"):
                active, state, sit_t = False, "SEATED", now  # damped dog is down; no extra sit
                tilt = sent_tilt = 0.0
                stop("e-stop")
                if conn:
                    asyncio.run_coroutine_threadsafe(press(ESTOP_BUTTONS, "Damping (e-stop)"), loop)
                msg, msg_until = "E-STOP sent (L2+B), following paused", now + 3
            elif key == ord("1") and conn:
                asyncio.run_coroutine_threadsafe(press(RESET_BUTTONS, "Stand up from a fall"), loop)
                msg, msg_until = "RESET sent (L2+X)", now + 3
                tilt = sent_tilt = 0.0
                state, rise_t = ("RISING", now) if active else ("STANDING", rise_t)
            elif key == ord("2") and conn:
                active, state, sit_t = False, "SEATED", now  # manual sit pauses following; f resumes
                stop("sit (key 2)")
                asyncio.run_coroutine_threadsafe(
                    level_then(SIT_BUTTONS, "Sit Down") if sent_tilt else press(SIT_BUTTONS, "Sit Down"), loop)
                tilt = sent_tilt = 0.0
                msg, msg_until = "SIT sent (R1+B), following paused", now + 3
            elif key == ord("t") and conn and state not in ("SEATED", "ARMED"):
                stop("tilt test")
                tilt = sent_tilt = 0.0
                asyncio.run_coroutine_threadsafe(tilt_test(), loop)
                msg, msg_until = "TILT TEST: nose should go DOWN for 2 s (else set PITCH_SIGN = -1)", now + 4
            elif key == ord("f"):
                active = not active
                if active and state == "STANDING":
                    state, rise_t = "RISING", now
                msg, msg_until = ("ON" if active else "paused"), now + 3
                log.writerow([stamp(), "-", "-", msg])
            elif key == ord(LEARN_KEY) and img is not None and not learn["on"]:
                got = learn_in_box(img)
                if got is None:
                    msg, msg_until = "l: no round object found in the box", now + 4
                else:
                    obj.update(lo=got[0], hi=got[1], calib=True)
                    msg, msg_until = f"colour set: {obj['name']} hsv = ({got[0]}, {got[1]})", now + 6
                    print(msg)
                log.writerow([stamp(), "-", "-", msg])
            elif key == ord(CAMERA_KEY):
                active = False                             # a new view must not steer the dog unasked
                stop("camera switch")
                srcs = [x for x in CAMERA_SOURCES if x != "dog" or conn is not None] or [cam["src"]]
                nxt = srcs[(srcs.index(cam["src"]) + 1) % len(srcs)] if cam["src"] in srcs else srcs[0]
                if cap is not None:
                    cap.release()
                    cap = None
                if nxt != "dog":
                    cap = cv2.VideoCapture(nxt)
                    if not cap.isOpened():
                        cap.release()
                        cap = None
                cam["src"] = nxt
                latest["img"] = None                       # no stale frame from the old camera
                msg = (f"camera: {nxt} (paused, f resumes)" if nxt == "dog" or cap is not None
                       else f"camera {nxt} could not be opened (press {CAMERA_KEY} again)")
                msg_until = now + 4
                log.writerow([stamp(), "-", "-", msg])
                print(msg)
            elif key == ord("n"):
                stop("object switch")
                if state not in ("SEATED", "ARMED"):            # sit like at the start (levels first)
                    posture(SIT_BUTTONS, "sit (object switch)")
                state, sit_t, sm, seen_since = "SEATED", now, None, None
                set_object(_OBJECTS[(_OBJECTS.index(obj["name"]) + 1) % len(_OBJECTS)])
                learn.update(on=obj["name"] == "custom", t0=None, fracs=[])
                msg, msg_until = f"OBJECT: {obj['name']}", now + 3
                log.writerow([stamp(), "-", "-", msg])
            elif key in (ord("q"), 27):
                break
    finally:
        cv2.destroyAllWindows()
        if cap is not None:
            cap.release()
        if conn:
            try:
                sport(1007, {"x": 0.0, "y": 0.0, "z": 0.0}, "level (quit)")
                sport(1003, {}, "quit")
                time.sleep(0.3)
                asyncio.run_coroutine_threadsafe(conn.disconnect(), loop).result(5)
            except Exception:
                pass
        fh.close()
        print(f"Log saved: {_LOG_PATH}")


if __name__ == "__main__":
    main()
