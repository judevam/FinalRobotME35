# camera_node.py - ceiling camera tracking + go-to-point control + mission logic
# pip install opencv-contrib-python numpy paho-mqtt
#
# Arena coordinates: centimeters, origin = arena top-left, x right, y down
# (same orientation as the camera image, so angles are clockwise-positive).
#
# Keys: f = flip image (cycle)   g = fake "loaded" msg   d = fake drop msg   r = recalibrate   q = quit
#       z/x = Kp down/up   c/v = Kd down/up (live tuning, printed in terminal)
#       t = test the 3x3 stage only (skip the zones)
#       SPACE = emergency stop + reset mission (then press g, d to run again)

import cv2, itertools, math, json, os, time
import numpy as np
import paho.mqtt.client as mqtt

# =====================  CONFIG  =====================
CAM_INDEX = 1
CAM_EXPOSURE = None              # fixed shutter to stop auto-exposure "flashing" and motion blur. None = leave on auto.
                                 # DirectShow uses log2 seconds: try -6 (bright room) .. -8 (dim); lower = darker image.
TAG_MEMORY_S = 5.0               # floor tags don't move: keep using a tag this long after it was last detected
TAG_SMOOTH = 0.2                 # 0..1 averaging of each floor tag's corners over time (lower = steadier)
CAM_FLIP = None                  # fix a flipped image: None = as is, 1 = mirror left/right,
                                 # 0 = upside-down mirror, -1 = rotate 180 deg. Press f to cycle live.
BROKER_HOST, BROKER_PORT = "10.5.15.187", 1883
TOPIC_LOADED = "team/loaded"     # TODO: RC bot's "fully loaded" topic
TOPIC_DROP = "milan/drop"        # <-- CHANGE ME: topic of the zone-color message {"A": color, "B": color, "C": color}

ROBOT_ID = 2
TAG_OPTIONAL_PHASES = ("SETTLE", "DROPPING", "CHUTE_WAIT", "MULTI")   # robot is parked here: tag not needed to finish the drop
HEADING_OFFSET = 0.0             # rad; adjust if marker "up" isn't the robot's front
PIVOT_BACK_CM = 13.5             # from the tracked point (the dropper, DROP_OFFSET_CM ahead of the tag) BACK to the wheel axle.
                                 # Measured by fitting the spins in drive_log.csv (13.3 and 13.6 cm). Spinning in place swings
                                 # the dropper around the axle on a circle of this radius, so stops are reached by driving the
                                 # AXLE to its spot, then turning (the axle stays put, the dropper lands on the target).
DROP_OFFSET_CM = 5.08            # distance from marker center forward to the drop point
                                 # (dropper sticks out ~2 in in front of the tag; measure and tune)

FT = 30.48
DRIVE_ONLY = False               # True = test driving only: skip carousel/drop, just visit each stop

# Layout (cm, 213 x 152 arena; see arena_map.png): zones A/B/C on the EAST wall with A at the BOTTOM and C at
# the TOP of the image; loading dock at the top center; 3x3 platform at the bottom center (in the dock's column,
# on zone A's row). The robot sits west of the zones facing east. Positions come from the 1 ft tape squares
# of the original diagram turned 180 degrees as the camera sees it. TODO: verify against the actual tape.
ROTATE_180 = True
ARENA_W, ARENA_H = 7 * FT, 5 * FT
def arena_xy(x, y): return (ARENA_W - x, ARENA_H - y) if ROTATE_180 else (x, y)

ZONE_POS = {"A": arena_xy(0.5 * FT, 0.5 * FT), "B": arena_xy(0.5 * FT, 2.5 * FT), "C": arena_xy(0.5 * FT, 4.5 * FT)}
LOADING_DOCK = arena_xy(3.5 * FT, 4.5 * FT)
# Per-zone correction added to the DROP TARGET only (the calibration still uses the tag positions above).
# After a test drop: if the marble landed 3 cm west of the zone center, set (+3, 0) so the robot drops 3 cm
# further east. Units cm, x east-positive, y south-positive (same as the arena coordinates).
# x = -9: stop 9 cm west of the zone center (was -4; moved 5 cm farther back from the zone). Tune per zone.
ZONE_TRIM_CM = {"A": (-10.0, 0.0), "B": (-10.0, 0.0), "C": (-10.0, 0.0)}
CELL_CM = 8.0                    # drawing platform cell size
# Final return stop: where the robot parks at the end (before the photo). It arrives heading north (up the image),
# so a NEGATIVE dy drives it further. It was stopping about 5 in (12.7 cm) short of the real dock -> -12.7.
# (dx, dy) cm added to LOADING_DOCK, x east-positive, y south-positive. Mind the wall: the dock is only ~15 cm from it.
RETURN_TRIM_CM = (0.0, -12.7)
RETURN_POS = (LOADING_DOCK[0] + RETURN_TRIM_CM[0], LOADING_DOCK[1] + RETURN_TRIM_CM[1])
DRAW_CENTER = (LOADING_DOCK[0], ZONE_POS["A"][1])   # 3x3 platform: in the loading dock's column, on zone A's row
# The robot parks north of the platform, facing south, and its ARM aims each column. Column 0 is the robot's
# LEFT (the east side while facing south); each column is filled back->front, then the next column to the right.
# Headings are in the image frame: pi/2 = facing down/south, -pi/2 = up/north, 0 = east, pi = west.
DRAW_HEADING = math.pi / 2       # robot faces the platform from the north (the platform is against the south wall)
DRAW_APPROACH_CM = 50.0          # the robot first drives to a point this much FARTHER back (north) than the drawing spot,
                                 # turns/lines up there with room to spare, then drives straight in. Was APPROACH_CM (30).
DRAW_STANDOFF_CM = 12.9          # robot marker center -> platform center, along DRAW_HEADING (was 35, 23, 20.5; now 3 in closer)
# Nudge for the whole 3x3 drawing: (dx, dy) cm added to the parking spot, x east-positive, y south-positive.
# The robot faces south, so its LEFT is east (+x). Drawing too far to the robot's left -> negative dx (west);
# too far to its right -> positive dx. Drawing too far toward the grid's back (south) -> negative dy.
DRAW_TRIM_CM = (-2.0, 0.0)
DRAW_TOL_CM = 2.5                # position tolerance at the 3x3 stop (was 4; the arm aims by position, so be tight)
DRAW_ALIGN_TOL_RAD = math.radians(4)   # heading tolerance at the 3x3 stop (zones use ALIGN_TOL_RAD = 8 deg)
CALIB_OUTLIER_CM = 25.0          # a reference tag this far from where the fit puts it is ignored as an outlier
POST_DROP_WAIT_S = 3.0           # stay put this long after a drop so the marble finishes rolling down the chute
DROP_TIMEOUT_S = 10.0            # longest drop is a 3x3 one: aim + 1.2 s settle + 1 s gate + 2 s arm hold = ~5 s, so 10 s is safe slack

# Reference tags lying flat at the CENTER of each tape square (tag id -> arena cm).
# A full perspective fit needs 4 points with no 3 in a line (A, B, C are collinear, so tags 4 and 5 are both
# needed for it); with fewer it uses the approximate fit. Robot tag is ROBOT_ID (2), so don't reuse it here.
REF_MARKERS = {0: ZONE_POS["A"], 1: ZONE_POS["B"], 3: ZONE_POS["C"],
               4: DRAW_CENTER,       # tag 4 = drawing zone (center of the 3x3 platform)
               5: LOADING_DOCK}      # tag 5 = loading dock (optional; needs a tag with that ID)

ZONE_TAG = {"A": 0, "B": 1, "C": 3}   # floor tag id at each drop zone (matches REF_MARKERS)
COLOR_TO_SLOT = {"red": 0, "black": 1, "blue": 2, "green": 3}   # bucket slot for each marble color
COLOR_ALIASES = {"white": "black"}   # message color -> our bucket color (white marbles are in the black bucket for now)

GOAL_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "goal.json")

def load_goal_grid():
    """GOAL_GRID[row][col] (row 0 = back) from goal.json, written by read_goal.py."""
    try:
        with open(GOAL_FILE) as f:
            grid = json.load(f)["goal_grid"]
    except (OSError, ValueError, KeyError) as e:
        raise SystemExit(f"Can't read goal grid from {GOAL_FILE} ({e!r}). Run read_goal.py first.")
    missing = sorted({c for row in grid for c in row} - set(COLOR_TO_SLOT) - {"white"})
    if missing:
        raise SystemExit(f"goal.json uses colors {missing} that aren't in COLOR_TO_SLOT {COLOR_TO_SLOT}")
    return grid

GOAL_GRID = load_goal_grid()

# Controller tuning
ARRIVE_TOL_CM = 2.0              # default (drawing grid needs precision)
ZONE_TOL_CM = 5.0               # drop zones are 30 cm squares, so there is a lot of slack
ARRIVE_FRAMES = 5                # must stay inside tolerance this many frames before dropping
TURN_IN_PLACE_RAD = math.radians(35)
KV, MAX_V = 0.015, 0.7           # forward speed = KV * distance, capped
MAX_W = 0.6                      # max turn command
HEAD_KP, HEAD_KI, HEAD_KD = 0.6, 0.0, 0.2     # heading gains; tune live with keys z/x (Kp) and c/v (Kd)
HEAD_D_FILTER = 0.4              # 0..1 low-pass on the D term (lower = smoother but laggier)
TURN_EXIT_RAD = math.radians(20) # hysteresis: stop turning in place once error is below this
ALIGN_TOL_RAD = math.radians(8)  # heading tolerance when lining up at a zone
STOP_TIMEOUT_S = 15.0            # if a stop can't settle in this long, drop anyway (stuck guard)
ALIGN_PULSE_BELOW_RAD = math.radians(30)   # inside this, align by pulses instead of continuous spin
ALIGN_PULSE_S = 0.06             # how long each corrective turn pulse lasts (shorter = finer steps). The ESP times the pulse
                                 # itself (drive message carries "ms"), so it no longer lasts a whole 0.2 s camera frame.
ZONE_ALIGN_TOL_RAD = math.radians(5)   # heading tolerance when parked at a drop zone (was 8)
USE_MEASURED_TAGS = True         # aim at where the zone/draw floor tag ACTUALLY is in the image (+ our trim), not where
                                 # the layout says it should be. Aligns the robot tag's center with the floor tag's center.
MEASURED_TAG_MAX_SHIFT_CM = 15.0 # ignore a measured tag that is further than this from its nominal spot (misread)
ALIGN_PAUSE_S = 0.25             # wait after each pulse so the camera sees the result before the next
APPROACH_CM = 30.0               # zone approach point sits this far in front of the zone center
APPROACH_TOL_CM = 6.0
ZONE_HEADING = 0.0 if ROTATE_180 else math.pi   # heading while dropping: facing the zone wall (0 = east, pi = west)
HEAD_I_MAX = 0.2                 # cap on the integral term's contribution (anti-windup)
STEER_FREEZE_CM = 10.0           # inside this radius bearing is noisy (the tag is off the wheel axis, so the position
                                 # swings ~10 cm while spinning) -> stop steering and creep in. Was 5; raised to stop spin-chasing.
CREEP_TURN_MIN_RAD = math.radians(50)   # inside STEER_FREEZE_CM: if the target is more than this off to the side, pulse-turn to it
CREEP_STEER_MAX = 0.25           # ...otherwise creep toward it with at most this much steering
SPIN_MAX = 0.45                  # cap on turn-in-place power (0.6 coasted 20-25 deg past the target and overshot)
TURN_LAG_S = 0.25                # lead: aim using the heading we WILL have this long from now (camera + MQTT + motor lag).
                                 # Raise if it still overshoots when turning, lower if it stops short / turns sluggishly.
MIN_PWR = 0.30                   # below this the wheels just stall (deadband)

# =====================  MQTT  =====================
bot = {"last_hb": None, "alive": False}   # autobot heartbeat tracking (it sends "hb" every 1 s)
ev = {"loaded": False, "drop_msg": None, "slot_ready": False, "slot": None, "dropped": False, "drop_err": None}

def parse_zone_colors(data):
    """Zone-color message {"A": "red", ...} -> {zone: bucket slot}. Never raises.
    Returns None for a message that isn't a {zone: color} dict; skips (with a warning) any zone
    or color we don't know, so the other zones still run."""
    if not isinstance(data, dict):
        print(f'zone message ignored: expected {{"A": color, ...}}, got {data!r}')
        return None
    out, shown = {}, []
    for z, c in data.items():
        zone, color = str(z).strip().upper(), str(c).strip().lower()
        bucket_color = COLOR_ALIASES.get(color, color)
        if zone not in ZONE_POS:
            print(f"zone message: unknown zone {z!r} skipped"); continue
        if bucket_color not in COLOR_TO_SLOT:
            print(f"zone message: no bucket for color {c!r} (zone {zone}) -> skipped"); continue
        out[zone] = COLOR_TO_SLOT[bucket_color]
        alias = f"->{bucket_color}" if bucket_color != color else ""
        shown.append(f"{zone}={color}{alias}(slot {out[zone]})")
    print("zones:", "  ".join(shown) if shown else "none")
    return out

def on_message(c, u, msg):
    if msg.topic == TOPIC_LOADED:
        ev["loaded"] = True
        return
    try:
        data = json.loads(msg.payload)
    except Exception:
        return
    if msg.topic == TOPIC_DROP:
        zones = parse_zone_colors(data)
        if zones is not None:                  # a bad message is ignored; keep waiting for a good one
            ev["drop_msg"] = zones
    elif msg.topic == "autobot/status":
        e = data.get("evt")
        if e == "slot_ready": ev["slot"] = data.get("slot"); ev["slot_ready"] = True
        elif e == "dropped": ev["dropped"] = True
        elif e == "error":
            print("ESP error:", data)
            if data.get("msg") in ("bucket not ready", "drop busy"): ev["drop_err"] = time.time()   # drop was refused: retry
        elif e == "connected": print("AUTOBOT CONNECTED to the broker")
        if e is not None:                       # any status message (incl. hb) proves the robot is alive
            if not bot["alive"]: print("autobot is ONLINE (heartbeat received)")
            bot["alive"], bot["last_hb"] = True, time.time()

client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2)   # paho-mqtt 2.x
client.on_message = on_message
client.connect(BROKER_HOST, BROKER_PORT)
for t in (TOPIC_LOADED, TOPIC_DROP, "autobot/status"):
    client.subscribe(t)
client.loop_start()

floor_pos = {}                   # floor tag id -> measured center in arena cm (last seen; the tags never move)
_drive_ms = [0]                  # set by align(): the ESP should stop this pulse by itself after this many ms
def send_drive(l, r):
    d = {"l": round(l, 3), "r": round(r, 3)}
    if _drive_ms[0] and (l or r): d["ms"] = _drive_ms[0]
    _drive_ms[0] = 0
    client.publish("autobot/drive", json.dumps(d))
def send_select(slot): client.publish("autobot/select", json.dumps({"slot": slot}))
def send_drop(ramp=None):   # ramp 0/1/2 = left/middle/right column (arm aims it); None = zone drop
    client.publish("autobot/drop", json.dumps({} if ramp is None else {"ramp": ramp}))
def send_arm(ramp): client.publish("autobot/arm", json.dumps({"ramp": ramp}))
def send_stop(): client.publish("autobot/stop", "{}")

# =====================  GEOMETRY  =====================
def wrap(a): return (a + math.pi) % (2 * math.pi) - math.pi

def similarity_H(src, dst):
    """Least-squares scale+rotation+translation (no mirroring) as a 3x3 matrix.
    Works even when all points are collinear, unlike a full homography."""
    z = src[:, 0] + 1j * src[:, 1]
    w = dst[:, 0] + 1j * dst[:, 1]
    zc, wc = z - z.mean(), w - w.mean()
    a = (np.conj(zc) * wc).sum() / (np.abs(zc) ** 2).sum()
    b = w.mean() - a * z.mean()
    return np.array([[a.real, -a.imag, b.real],
                     [a.imag,  a.real, b.imag],
                     [0.0,     0.0,    1.0]])

def to_arena(px_pts, H):
    return cv2.perspectiveTransform(np.asarray(px_pts, np.float32).reshape(-1, 1, 2), H).reshape(-1, 2)

def robot_pose(corners, H):
    pts = to_arena(corners, H)                       # TL, TR, BR, BL in arena cm
    front = (pts[0] + pts[1]) / 2                    # marker "up" edge = robot front
    back = (pts[3] + pts[2]) / 2
    v = front - back
    th = math.atan2(v[1], v[0]) + HEADING_OFFSET
    c = pts.mean(axis=0)
    return (c[0] + DROP_OFFSET_CM * math.cos(th), c[1] + DROP_OFFSET_CM * math.sin(th), th)

class PID:
    def __init__(self, kp, ki, kd, i_max, out_max, d_alpha=1.0):
        self.kp, self.ki, self.kd, self.i_max, self.out_max = kp, ki, kd, i_max, out_max
        self.d_alpha = d_alpha
        self.reset()

    def reset(self):
        self.i, self.prev, self.t, self.d = 0.0, None, None, 0.0

    def update(self, err, now, integrate=True):
        dt = None if self.t is None else now - self.t
        if dt is not None and 0 < dt < 0.3:          # long gap (marker lost) -> skip D and I
            d_raw = wrap(err - self.prev) / dt
            self.d += self.d_alpha * (d_raw - self.d)   # low-pass: pixel jitter would spike raw D
            if integrate and self.ki:
                lim = self.i_max / self.ki
                self.i = max(-lim, min(lim, self.i + err * dt))
        else:
            self.d = 0.0
        self.prev, self.t = err, now
        out = self.kp * err + self.ki * self.i + self.kd * self.d
        return max(-self.out_max, min(self.out_max, out))

heading_pid = PID(HEAD_KP, HEAD_KI, HEAD_KD, HEAD_I_MAX, MAX_W, HEAD_D_FILTER)
align_pid = PID(HEAD_KP, 0.0, HEAD_KD, 0.0, MAX_W, HEAD_D_FILTER)   # same Kp/Kd, used for turning in place
_last_target = None
_turning = False

def spin(w):
    """Turn in place: wheels need MIN_PWR to move at all. w > 0 = clockwise."""
    p = math.copysign(min(SPIN_MAX, max(abs(w), MIN_PWR)), w)
    return p, -p

_omega = {"th": None, "t": None, "w": 0.0}      # measured turn rate of the robot (rad/s, clockwise +)

def track_omega(th, now):
    """Update and return the smoothed heading rate from successive poses."""
    o = _omega
    if o["t"] is not None and 0 < now - o["t"] < 0.3:
        o["w"] += 0.5 * (wrap(th - o["th"]) / (now - o["t"]) - o["w"])
    else:
        o["w"] = 0.0                              # first sample or a long gap (tag lost)
    o["th"], o["t"] = th, now
    return o["w"]

_pulse = {"on": False, "t": 0.0}

def pulse_turn(err, now):
    """Fine turn toward err (rad, + = clockwise) in short ESP-timed pulses with a pause so the camera sees the result.
    Returns (left, right); (0, 0) during the pause."""
    if _pulse["on"]:
        if now - _pulse["t"] >= ALIGN_PULSE_S: _pulse["on"], _pulse["t"] = False, now
    elif now - _pulse["t"] >= ALIGN_PAUSE_S:
        _pulse["on"], _pulse["t"] = True, now
    if _pulse["on"]:
        p = math.copysign(MIN_PWR + 0.05, err)
        _drive_ms[0] = int(ALIGN_PULSE_S * 1000)
        return p, -p
    return 0.0, 0.0

def align(pose, desired, tol=ALIGN_TOL_RAD):
    """Rotate in place to heading `desired`. Returns (left, right, aligned).
    Far from the target: continuous PD spin. Close: short pulses with a pause between them,
    so the camera/network delay can't make it overshoot (min turn power is a big step)."""
    err = wrap(desired - pose[2])
    now = time.time()
    w_now = track_omega(pose[2], now)
    if abs(err) < tol:
        align_pid.reset(); _pulse["on"] = False
        return 0.0, 0.0, True
    if abs(err) > ALIGN_PULSE_BELOW_RAD:
        _pulse["on"], _pulse["t"] = False, now
        w = align_pid.update(wrap(err - w_now * TURN_LAG_S), now, integrate=False)   # lead: use the predicted error
        l, r = spin(w)
        return l, r, False
    align_pid.reset()
    if _pulse["on"]:
        if now - _pulse["t"] >= ALIGN_PULSE_S: _pulse["on"], _pulse["t"] = False, now
    elif now - _pulse["t"] >= ALIGN_PAUSE_S:
        _pulse["on"], _pulse["t"] = True, now
    if _pulse["on"]:
        p = math.copysign(MIN_PWR + 0.05, err)
        _drive_ms[0] = int(ALIGN_PULSE_S * 1000)          # short, ESP-timed nudge: finer than one camera frame
        return p, -p, False
    return 0.0, 0.0, False

def control(pose, target, tol=ARRIVE_TOL_CM):
    """Returns (left, right, arrived). If it turns the wrong way, swap the signs on w."""
    global _last_target, _turning
    if target != _last_target:                       # new leg: forget old error history
        heading_pid.reset(); _last_target = target; _turning = False
    x, y, th = pose
    dx, dy = target[0] - x, target[1] - y
    dist = math.hypot(dx, dy)
    if dist < tol:
        heading_pid.reset()
        return 0.0, 0.0, True
    err_now = wrap(math.atan2(dy, dx) - th)
    err = wrap(err_now - track_omega(th, time.time()) * TURN_LAG_S)   # lead: the error we'll have after the lag
    speed = max(MIN_PWR, min(MAX_V, KV * dist))
    if dist < STEER_FREEZE_CM:                       # close: no spinning (the tag is off-axis, so a spin swings the position)
        _turning = False
        if CREEP_TURN_MIN_RAD < abs(err_now) < math.pi - CREEP_TURN_MIN_RAD:
            # target is off to the SIDE: creeping forward/back can never reach it, so turn toward it in fine pulses
            l, r = pulse_turn(err_now, time.time())
            return l, r, False
        # target mostly ahead (or behind -> reverse): creep, steering gently toward it
        e = err_now if math.cos(err_now) >= 0 else wrap(err_now - math.pi)
        w = max(-CREEP_STEER_MAX, min(CREEP_STEER_MAX, HEAD_KP * e))
        v = math.copysign(speed, math.cos(err_now))
        return max(-1, min(1, v + w)), max(-1, min(1, v - w)), False
    # hysteresis so it doesn't chatter between turning and driving around one threshold
    if abs(err) > TURN_IN_PLACE_RAD: _turning = True
    elif abs(err) < TURN_EXIT_RAD: _turning = False
    w = heading_pid.update(err, time.time(), integrate=not _turning)
    if _turning:
        l, r = spin(w)
    else:
        # no per-wheel deadband here: v already >= MIN_PWR, and clamping each wheel
        # separately would turn small steering corrections into big jerks (oscillation)
        v = speed * max(0.0, math.cos(err))
        l, r = v + w, v - w                          # positive err = turn clockwise (right)
    return max(-1, min(1, l)), max(-1, min(1, r)), False

def _residuals(ids, seen, H):
    return {k: float(np.hypot(*(to_arena([seen[k].mean(axis=0)], H)[0] - np.float32(REF_MARKERS[k])))) for k in ids}

def _four_in_general_position(pts):
    """True if some 4 of the points have no 3 in a line (a homography needs that; A, B, C alone are collinear,
    so it takes at least two more tags well off their line)."""
    for quad in itertools.combinations(range(len(pts)), 4):
        ok = True
        for i, j, k in itertools.combinations(quad, 3):
            a, b, c = pts[i], pts[j], pts[k]
            longest = max(np.linalg.norm(b - a), np.linalg.norm(c - b), np.linalg.norm(c - a))
            if abs((b - a)[0] * (c - a)[1] - (b - a)[1] * (c - a)[0]) / max(longest, 1e-6) < 20.0:   # shortest altitude < 20 cm
                ok = False; break
        if ok: return True
    return False

def calibrate(seen, vis):
    """Pixel->arena map from the visible reference tags. Returns (H, tags_used, tags_ignored, mode).
    1) Fit the stable scale+rotation+shift model and ignore any tag that disagrees by > CALIB_OUTLIER_CM
       (a misplaced or misread tag), never going below 3 tags.
    2) If the remaining tags allow it, upgrade to a full perspective fit."""
    ids, dropped = list(vis), []
    while True:
        dst = np.float32([REF_MARKERS[k] for k in ids])
        src = np.float32([seen[k].mean(axis=0) for k in ids])
        H = similarity_H(src, dst)
        err = _residuals(ids, seen, H)
        worst = max(err, key=err.get)
        if err[worst] <= CALIB_OUTLIER_CM or len(ids) <= 3: break
        dropped.append(worst); ids.remove(worst)
    mode = "approximate, assumes camera looks straight down"
    if len(ids) >= 4 and _four_in_general_position(dst):
        Hf, _ = cv2.findHomography(src, dst)
        if Hf is not None and max(_residuals(ids, seen, Hf).values()) <= CALIB_OUTLIER_CM:
            H, mode = Hf, "full perspective"
    return H, ids, dropped, mode

# =====================  MISSION  =====================
def order_by_travel(stops, start):
    """Nearest-neighbour order starting from `start` (from the dock this gives C, B, A)."""
    left, out, p = list(stops), [], start
    while left:
        n = min(left, key=lambda s: math.hypot(s["pos"][0] - p[0], s["pos"][1] - p[1]))
        left.remove(n); out.append(n); p = n["pos"]
    return out

class Mission:
    def __init__(self):
        self.state, self.targets, self.i, self.phase, self.t0 = "IDLE", [], 0, "START", 0
        self.hold = 0                                    # consecutive frames inside tolerance
        self.sel_t = 0.0                                 # when the last select was sent (for retries)
        self.k, self.sub = 0, "SEL"                      # 3x3 progress: drop index + sub-phase
        self.t_stop, self.force = 0.0, False             # when this stop began / stuck guard tripped
        self.drop_arg = None                             # arg of the drop in flight (for retry_drop)
        self.last_pose = None                            # last pose seen; reused while parked at a stop (tag may be hidden)

    def tpos(self, t):
        """Target position for a stop. If the stop is tied to a floor tag (zone / draw platform), shift it by how far
        that tag's MEASURED center is from where the layout says it is, so the robot lines up on the real tag."""
        k = t.get("tag")
        if USE_MEASURED_TAGS and k in floor_pos and k in REF_MARKERS:
            sx, sy = floor_pos[k][0] - REF_MARKERS[k][0], floor_pos[k][1] - REF_MARKERS[k][1]
            if math.hypot(sx, sy) < MEASURED_TAG_MAX_SHIFT_CM:
                return (t["pos"][0] + sx, t["pos"][1] + sy)
        return t["pos"]

    def retry_drop(self, now):
        """The ESP refused the drop (bucket still moving / busy): send it again 1 s later instead of timing out."""
        if ev["drop_err"] is not None and now - ev["drop_err"] > 1.0:
            ev["drop_err"] = None
            print("retrying drop")
            send_drop(self.drop_arg)

    def tag_optional(self):
        """Parked at a drop stop and dropping: the robot isn't moving, so it doesn't need to see its own tag."""
        return self.state == "RUN" and self.phase in TAG_OPTIONAL_PHASES and self.last_pose is not None

    def slot_ready(self, t, now):
        """True once the ESP reports the bucket wheel is on this target's slot.
        MQTT is fire-and-forget, so if the confirmation hasn't come, re-send the select every 2 s."""
        if ev["slot_ready"] and ev["slot"] == t["slot"]:
            return True
        if now - self.sel_t > 2.0:
            send_select(t["slot"]); self.sel_t = now
        return False

    def build(self, drop_msg):
        """drop_msg = {zone: bucket slot} from parse_zone_colors()."""
        slot_of = {**COLOR_TO_SLOT, **{c: COLOR_TO_SLOT[b] for c, b in COLOR_ALIASES.items()}}   # for the goal-grid draws
        drops = [{"pos": (ZONE_POS[z][0] + ZONE_TRIM_CM[z][0], ZONE_POS[z][1] + ZONE_TRIM_CM[z][1]), "slot": s, "name": f"zone{z}", "tol": ZONE_TOL_CM,
                  "heading": ZONE_HEADING, "tag": ZONE_TAG[z], "align_tol": ZONE_ALIGN_TOL_RAD}
                 for z, s in drop_msg.items() if z in ZONE_POS]
        # Each zone = approach stop (in front of the zone, lined up) + a straight final leg onto the
        # zone at the required heading, so the robot never sweeps sideways across the floor tag.
        stops = []
        for d in order_by_travel(drops, LOADING_DOCK):
            ax = d["pos"][0] - APPROACH_CM * math.cos(ZONE_HEADING)
            ay = d["pos"][1] - APPROACH_CM * math.sin(ZONE_HEADING)
            stops.append({"pos": (ax, ay), "slot": d["slot"], "name": d["name"] + "_approach",
                          "tol": APPROACH_TOL_CM, "heading": ZONE_HEADING, "approach": True, "tag": d["tag"]})
            stops.append(dict(d, sel=False))         # carousel already selected at the approach stop
        # 3x3 drawing: approach in front of the platform, then park and let the arm aim each column.
        # Order (matches read_goal.py): column left->right, each column back->front (GOAL_GRID row 0 = back).
        draws = [{"slot": slot_of[GOAL_GRID[r][c]], "col": c, "row": r} for c in range(3) for r in range(3)]
        def draw_pos(extra):
            d = DRAW_STANDOFF_CM + extra
            return (DRAW_CENTER[0] - d * math.cos(DRAW_HEADING) + DRAW_TRIM_CM[0],
                    DRAW_CENTER[1] - d * math.sin(DRAW_HEADING) + DRAW_TRIM_CM[1])
        stops.append({"pos": draw_pos(DRAW_APPROACH_CM), "slot": draws[0]["slot"], "name": "draw_approach",
                      "tol": APPROACH_TOL_CM, "heading": DRAW_HEADING, "approach": True, "sel": False, "tag": 4})
        stops.append({"pos": draw_pos(0), "slot": draws[0]["slot"], "name": "draw", "tol": DRAW_TOL_CM,
                      "heading": DRAW_HEADING, "drops": draws, "sel": False,
                      "tight": True, "align_tol": DRAW_ALIGN_TOL_RAD, "tag": 4})
        self.targets = stops
        self.i, self.phase = 0, "START"
        print("plan:", [(t["name"], t["slot"]) for t in self.targets])

    def in_place(self, pose, t):
        """Pre-drop check: still inside tolerance (and facing the right way) after settling?"""
        if self.force: return True                       # stuck guard tripped: drop where we are
        if t.get("tight"):                               # 3x3 stop: the arm aims by position, so keep it close
            tol, htol = t["tol"] * 1.2, t["align_tol"] * 1.5
        else:
            # Turning in place swings the dropper (it sits ahead of the wheels), so allow generous slack here
            tol, htol = t.get("tol", ARRIVE_TOL_CM) * 2.0, 2 * t.get("align_tol", ALIGN_TOL_RAD)
        ok = math.hypot(pose[0] - self.tpos(t)[0], pose[1] - self.tpos(t)[1]) < tol
        if "heading" in t:
            ok = ok and abs(wrap(t["heading"] - pose[2])) < htol
        return ok

    def current_target(self):
        if self.state == "RUN" and self.i < len(self.targets): return self.tpos(self.targets[self.i])
        if self.state == "RETURN": return RETURN_POS
        return None

    def step(self, pose, raw_frame):
        """Returns (left, right) wheel command."""
        now = time.time()
        if self.state == "IDLE":
            if ev["loaded"]: self.state = "WAIT_DROP"; print("loaded -> waiting for drop message")
        if self.state == "WAIT_DROP":
            if ev["drop_msg"] is not None: self.build(ev["drop_msg"]); self.state = "RUN"   # {} = no zones
            return 0, 0
        if pose is not None: self.last_pose = pose
        elif self.tag_optional(): pose = self.last_pose      # parked + dropping: carry on without the tag
        if self.state in ("IDLE", "DONE") or pose is None:
            return 0, 0

        if self.state == "RUN":
            if self.i >= len(self.targets):
                self.state, self.phase = "RETURN", "DRIVE"; return 0, 0
            t = self.targets[self.i]
            if self.phase == "START":
                if t.get("sel", True):
                    ev["slot_ready"] = False
                    if not DRIVE_ONLY: send_select(t["slot"]); self.sel_t = now   # bucket wheel turns while we drive
                self.phase, self.hold, self.k = "DRIVE", 0, 0
                self.t_stop, self.force = now, False
            # Stuck guard: never spend more than STOP_TIMEOUT_S trying to line up one stop
            if self.phase in ("DRIVE", "ALIGN") and now - self.t_stop > STOP_TIMEOUT_S:
                dist = math.hypot(pose[0] - self.tpos(t)[0], pose[1] - self.tpos(t)[1])
                if t.get("approach"):
                    print(f"{t['name']}: not settled after {STOP_TIMEOUT_S:.0f}s ({dist:.1f} cm off) -> moving on")
                    self.i += 1; self.phase = "START"; return 0, 0
                if not self.force:
                    print(f"{t['name']}: not settled after {STOP_TIMEOUT_S:.0f}s ({dist:.1f} cm off) -> dropping anyway")
                self.force = True
                if "drops" in t: self.phase, self.sub = "MULTI", "SEL"
                elif DRIVE_ONLY or self.slot_ready(t, now): self.phase, self.t0 = "SETTLE", now
                return 0, 0
            if self.phase == "DRIVE":
                if "heading" in t:
                    # Drive the AXLE to where it must be so that, once we turn to t["heading"], the dropper is on target
                    hd, tp = t["heading"], self.tpos(t)
                    goal = (tp[0] - PIVOT_BACK_CM * math.cos(hd), tp[1] - PIVOT_BACK_CM * math.sin(hd))
                    axle = (pose[0] - PIVOT_BACK_CM * math.cos(pose[2]), pose[1] - PIVOT_BACK_CM * math.sin(pose[2]), pose[2])
                    l, r, arrived = control(axle, goal, t.get("tol", ARRIVE_TOL_CM))
                else:
                    l, r, arrived = control(pose, self.tpos(t), t.get("tol", ARRIVE_TOL_CM))
                self.hold = self.hold + 1 if arrived else 0
                if self.hold >= ARRIVE_FRAMES:
                    if "heading" in t:                   # must also face the right way
                        self.phase, self.hold = "ALIGN", 0
                    elif DRIVE_ONLY or self.slot_ready(t, now):
                        self.phase, self.t0 = "SETTLE", now
                return l, r
            if self.phase == "ALIGN":
                l, r, aligned = align(pose, t["heading"], t.get("align_tol", ALIGN_TOL_RAD))
                self.hold = self.hold + 1 if aligned else 0
                if self.hold >= ARRIVE_FRAMES:
                    if t.get("approach"):                # lined up in front of the zone: now go in
                        self.i += 1; self.phase = "START"
                    elif "drops" in t:                   # 3x3: arm-aimed multi-drop
                        self.phase, self.sub = "MULTI", "SEL"
                    elif DRIVE_ONLY or self.slot_ready(t, now):
                        self.phase, self.t0 = "SETTLE", now
                return l, r
            if self.phase == "SETTLE":
                if DRIVE_ONLY:                         # pause so you can see where it stopped
                    if now - self.t0 > 2.0:
                        print(f"arrived at {t['name']}: pose {pose[0]:.1f},{pose[1]:.1f} cm "
                              f"(target {self.tpos(t)[0]:.1f},{self.tpos(t)[1]:.1f})")
                        self.i += 1; self.phase = "START"
                    return 0, 0
                if now - self.t0 > 0.5:
                    if not self.in_place(pose, t):       # drifted while settling: go correct it first
                        self.phase, self.hold = "DRIVE", 0
                        return 0, 0
                    print(f"DROP {t['name']}: dropper at ({pose[0]:.1f},{pose[1]:.1f}) cm facing {math.degrees(pose[2]):.0f} deg, "
                          f"target ({self.tpos(t)[0]:.1f},{self.tpos(t)[1]:.1f}), "
                          f"error dx={pose[0] - self.tpos(t)[0]:+.1f} dy={pose[1] - self.tpos(t)[1]:+.1f} cm")
                    ev["dropped"] = False; ev["drop_err"] = None; self.drop_arg = None
                    send_drop(); self.phase, self.t0 = "DROPPING", now
                return 0, 0
            if self.phase == "DROPPING":
                self.retry_drop(now)
                if ev["dropped"]:
                    print("dropped at", t["name"]); self.phase, self.t0 = "CHUTE_WAIT", now
                elif now - self.t0 > DROP_TIMEOUT_S:
                    print("drop timeout at", t["name"]); self.phase, self.t0 = "CHUTE_WAIT", now
                return 0, 0
            if self.phase == "CHUTE_WAIT":             # hold still until the marble has left the chute
                if now - self.t0 > POST_DROP_WAIT_S: self.i += 1; self.phase = "START"
                return 0, 0
            if self.phase == "MULTI":
                drops = t["drops"]
                if DRIVE_ONLY:                         # drive test: just pause at the platform
                    if now - self.t0 > 2.0 or self.sub == "SEL":
                        if self.sub == "SEL": self.sub, self.t0 = "WAIT", now
                        else: self.i += 1; self.phase = "START"
                    return 0, 0
                if self.k >= len(drops):
                    if self.sub != "CHUTE_WAIT": self.sub, self.t0 = "CHUTE_WAIT", now
                    if now - self.t0 < POST_DROP_WAIT_S: return 0, 0   # last marble still on the ramp
                    send_arm(1)                        # stow the arm at center before driving off
                    print("3x3 done"); self.i += 1; self.phase = "START"
                    return 0, 0
                d = drops[self.k]
                if self.sub == "SEL":                  # 1) bucket wheel to the right color first
                    ev["slot_ready"] = False; ev["dropped"] = False
                    send_select(d["slot"]); self.sel_t = now
                    self.sub, self.t0 = "WAITSLOT", now
                elif self.sub == "WAITSLOT":
                    if self.slot_ready(d, now): self.sub, self.t0 = "SETTLE", now
                elif self.sub == "SETTLE":             # 2) robot still + in place, 3) arm aims, gate opens
                    if now - self.t0 > (0.5 if self.k == 0 else 0.2):
                        if not self.in_place(pose, t):
                            self.phase, self.hold = "DRIVE", 0
                            return 0, 0
                        if self.k == 0:
                            print(f"3x3 PARKED: pose ({pose[0]:.1f},{pose[1]:.1f}) cm heading {math.degrees(pose[2]):.1f} deg, "
                                  f"error dx={pose[0] - self.tpos(t)[0]:+.1f} dy={pose[1] - self.tpos(t)[1]:+.1f} cm, "
                                  f"heading {math.degrees(wrap(pose[2] - t['heading'])):+.1f} deg (use to tune DRAW_TRIM_CM)")
                        ev["dropped"] = False; ev["drop_err"] = None; self.drop_arg = d["col"]
                        send_drop(d["col"])
                        self.sub, self.t0 = "DROPPING", now
                elif self.sub == "DROPPING":
                    self.retry_drop(now)
                    if ev["dropped"] or now - self.t0 > DROP_TIMEOUT_S:
                        if not ev["dropped"]: print(f"drop timeout col{d['col']} row{d['row']}")
                        self.k += 1; self.sub = "SEL"
                return 0, 0

        if self.state == "RETURN":
            l, r, arrived = control(pose, RETURN_POS, ZONE_TOL_CM)
            if arrived:
                if self.phase == "DRIVE": self.phase, self.t0 = "PHOTO", now
                elif now - self.t0 > 1.0:
                    cv2.imwrite("drawing.jpg", raw_frame); print("saved drawing.jpg"); self.state = "DONE"
                return 0, 0
            return l, r
        return 0, 0

# =====================  MAIN  =====================
def open_camera():
    """Try CAM_INDEX first, then the other indices, each with DirectShow, Media Foundation, default.
    Returns an opened camera that delivers a frame, or exits with a helpful message."""
    backends = [("DSHOW", cv2.CAP_DSHOW), ("MSMF", cv2.CAP_MSMF), ("default", cv2.CAP_ANY)]
    order = [CAM_INDEX] + [i for i in range(4) if i != CAM_INDEX]
    for idx in order:
        for name, be in backends:
            cam = cv2.VideoCapture(idx, be)
            if cam.isOpened():
                ok, _ = cam.read()
                if ok:
                    print(f"camera opened: index {idx}, backend {name}"
                          + ("" if idx == CAM_INDEX else f"  (set CAM_INDEX = {idx} to skip the search)"))
                    return cam
            cam.release()
    raise SystemExit("No camera found. Close other apps using it (Zoom, Teams, Camera app, another "
                     "Python run), check the USB cable, and check Windows camera privacy settings.")

def main():
    global CAM_FLIP
    cam = open_camera()
    cam.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))   # needed for 1080p @ 30fps
    cam.set(cv2.CAP_PROP_FRAME_WIDTH, 1920)
    cam.set(cv2.CAP_PROP_FRAME_HEIGHT, 1080)
    cam.set(cv2.CAP_PROP_FPS, 30)
    cam.set(cv2.CAP_PROP_BUFFERSIZE, 1)
    cam.set(cv2.CAP_PROP_AUTOFOCUS, 0)                     # lock focus so it doesn't hunt
    if CAM_EXPOSURE is not None:
        cam.set(cv2.CAP_PROP_AUTO_EXPOSURE, 0.25)          # DirectShow: 0.25 = manual exposure
        cam.set(cv2.CAP_PROP_EXPOSURE, CAM_EXPOSURE)

    params = cv2.aruco.DetectorParameters()
    params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    # more forgiving detection: try more threshold sizes (glare/shadows), accept smaller or slightly bent squares
    params.adaptiveThreshWinSizeMin, params.adaptiveThreshWinSizeMax, params.adaptiveThreshWinSizeStep = 3, 53, 6
    params.minMarkerPerimeterRate = 0.02
    params.polygonalApproxAccuracyRate = 0.05
    detector = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50), params)

    H = Hinv = None
    last_vis = None
    tag_mem = {}                     # floor tag id -> {"c": smoothed corners (4x2 px), "t": last time seen}
    mission = Mission()
    log = open("drive_log.csv", "w")
    log.write("t,state,phase,x_cm,y_cm,heading_deg,target_x,target_y,left,right\n")
    t_start = time.time()

    while True:
        ok, frame = cam.read()
        if not ok: break
        if CAM_FLIP is not None: frame = cv2.flip(frame, CAM_FLIP)
        raw = frame.copy()
        corners, ids, _ = detector.detectMarkers(frame)
        seen = {}
        if ids is not None:
            cv2.aruco.drawDetectedMarkers(frame, corners, ids)
            seen = {int(i): c[0] for i, c in zip(ids.flatten(), corners)}

        # Calibrate from the reference tags. Keep re-fitting every frame until the mission starts (so moving
        # a tag or the camera just works), then freeze it so the robot blocking a tag can't shift the map.
        # Floor tags never move, so smooth them over time and keep using them for a few seconds after the last
        # detection: a flicker of glare or exposure can't drop a tag out of the calibration for one frame.
        now_t = time.time()
        for k in REF_MARKERS:
            if k in seen:
                m = tag_mem.get(k)
                if m is None or np.linalg.norm(m["c"].mean(axis=0) - seen[k].mean(axis=0)) > 40:   # new or moved tag
                    tag_mem[k] = {"c": seen[k].astype(np.float32).copy(), "t": now_t}
                else:
                    m["c"] = (1 - TAG_SMOOTH) * m["c"] + TAG_SMOOTH * seen[k]; m["t"] = now_t
        stable = {k: m["c"] for k, m in tag_mem.items() if now_t - m["t"] < TAG_MEMORY_S}
        for k, c in stable.items():                          # yellow outline = remembered, not detected this frame
            if k not in seen: cv2.polylines(frame, [c.astype(np.int32)], True, (0, 255, 255), 2)
        vis = [k for k in REF_MARKERS if k in stable]
        if H is not None:                                    # where each floor tag really is (arena cm)
            for k, c in stable.items():
                p_new = to_arena([c.mean(axis=0)], H)[0]
                if k not in floor_pos or math.hypot(p_new[0] - floor_pos[k][0], p_new[1] - floor_pos[k][1]) > 0.7:
                    floor_pos[k] = (float(p_new[0]), float(p_new[1]))   # only move on real change: a jittering target would reset the PD
        if (H is None or mission.state in ("IDLE", "WAIT_DROP")) and len(vis) >= 3:
            H_new, used, dropped, mode = calibrate(stable, vis)
            if H_new is not None:
                H, Hinv = H_new, np.linalg.inv(H_new)
                key_now = (tuple(used), tuple(dropped))
                if key_now != last_vis:
                    print(f"calibrated ({mode}) with tags {used}")
                    if dropped: print(f"  ignoring tags {dropped}: they don't fit the others (wrong ID or position?)")
                last_vis = key_now

        pose = None
        if H is not None and ROBOT_ID in seen:
            pose = robot_pose(seen[ROBOT_ID], H)

        l, r = mission.step(pose, raw)
        send_drive(l, r)
        tgt = mission.current_target()
        if pose and tgt:
            log.write(f"{time.time() - t_start:.3f},{mission.state},{mission.phase},{pose[0]:.2f},{pose[1]:.2f},"
                      f"{math.degrees(pose[2]):.1f},{tgt[0]:.1f},{tgt[1]:.1f},{l:.3f},{r:.3f}\n")

        # ----- overlay -----
        if H is None:
            cv2.putText(frame, f"Calibrating: see tags {sorted(vis)}, need 3 (A,B,C)", (10, 40),
                        cv2.FONT_HERSHEY_SIMPLEX, 1.0, (0, 0, 255), 2)
        else:
            for name, p in ZONE_POS.items():
                q = to_arena([p], Hinv)[0].astype(int)
                cv2.circle(frame, tuple(q), 8, (255, 0, 0), 2)
                cv2.putText(frame, name, tuple(q + 10), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 0, 0), 2)
            if not pose:                                     # say why there is no arrow
                cv2.putText(frame, f"NO ROBOT POSE: robot tag {ROBOT_ID} not seen (tags seen: {sorted(seen)})",
                            (10, 80), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 255), 2)
            if pose:
                q = to_arena([pose[:2]], Hinv)[0]
                tip = to_arena([(pose[0] + 15 * math.cos(pose[2]), pose[1] + 15 * math.sin(pose[2]))], Hinv)[0]
                cv2.arrowedLine(frame, tuple(q.astype(int)), tuple(tip.astype(int)), (0, 255, 0), 3)
                cv2.putText(frame, f"{pose[0]:.0f},{pose[1]:.0f} cm  {math.degrees(pose[2]):.0f}deg",
                            (10, 80), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 0), 2)
        cv2.putText(frame, f"state: {mission.state}/{mission.phase}", (10, 120),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 255), 2)
        cv2.putText(frame, f"Kp={heading_pid.kp:.2f} Kd={heading_pid.kd:.2f}  (z/x Kp, c/v Kd)", (10, 160),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 255), 2)

        cv2.imshow("arena", cv2.resize(frame, (1280, 720)))
        if bot["alive"] and time.time() - bot["last_hb"] > 4.0:
            bot["alive"] = False; print("WARNING: autobot heartbeat lost (no status for 4 s) - robot offline?")
        key = cv2.waitKey(1) & 0xFF
        if key == ord("q"): break
        elif key == ord("g"): ev["loaded"] = True
        elif key == ord("d"): ev["drop_msg"] = parse_zone_colors({"A": "red", "B": "white", "C": "green"})
        elif key == ord("t"): ev["loaded"] = True; ev["drop_msg"] = {}   # test: run ONLY the 3x3 stage
        elif key == ord("r"): H = Hinv = None; last_vis = None; tag_mem.clear()
        elif key == ord("f"):                              # cycle image flip, then recalibrate
            order = [None, 1, 0, -1]
            CAM_FLIP = order[(order.index(CAM_FLIP) + 1) % 4]
            H = Hinv = None; last_vis = None; tag_mem.clear()
            print("CAM_FLIP =", CAM_FLIP, "(set this in the config once it looks right)")
        elif key in (ord("z"), ord("x"), ord("c"), ord("v")):   # live PD tuning
            if key == ord("z"): heading_pid.kp = max(0.0, heading_pid.kp - 0.1)
            if key == ord("x"): heading_pid.kp += 0.1
            if key == ord("c"): heading_pid.kd = max(0.0, heading_pid.kd - 0.05)
            if key == ord("v"): heading_pid.kd += 0.05
            align_pid.kp, align_pid.kd = heading_pid.kp, heading_pid.kd
            print(f"Kp={heading_pid.kp:.2f}  Kd={heading_pid.kd:.2f}")
        elif key == ord(" "):                              # emergency stop + reset mission
            send_stop(); mission = Mission(); ev.update(loaded=False, drop_msg=None, slot_ready=False, slot=None, dropped=False)
            print("STOP / mission reset")

    log.close()
    send_stop()
    cam.release()
    cv2.destroyAllWindows()

main()
