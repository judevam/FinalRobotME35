# camera_node.py - ceiling camera tracking + go-to-point control + mission logic
# pip install opencv-contrib-python numpy paho-mqtt
#
# Arena coordinates: centimeters, origin = arena top-left, x right, y down
# (same orientation as the camera image, so angles are clockwise-positive).
#
# Keys: g = fake "loaded" msg   d = fake drop msg   r = recalibrate   q = quit
#       z/x = Kp down/up   c/v = Kd down/up (live tuning, printed in terminal)
#       SPACE = emergency stop + reset mission (then press g, d to run again)

import cv2, math, json, os, time
import numpy as np
import paho.mqtt.client as mqtt

# =====================  CONFIG  =====================
CAM_INDEX = 1
BROKER_HOST, BROKER_PORT = "10.5.15.187", 1883
TOPIC_LOADED = "team/loaded"     # TODO: RC bot's "fully loaded" topic
TOPIC_DROP = "milan/drop"        # TODO: professor's topic

ROBOT_ID = 2
HEADING_OFFSET = 0.0             # rad; adjust if marker "up" isn't the robot's front
DROP_OFFSET_CM = 0.0             # distance from marker center forward to the drop point
                                 # (easiest: mount the marker centered over the drop tube)

FT = 30.48
DRIVE_ONLY = True                # True = test driving only: skip carousel/drop, just visit each stop

# From the arena diagram (1 ft squares, centers). TODO: verify against the actual tape.
ZONE_POS = {"A": (0.5 * FT, 0.5 * FT), "B": (0.5 * FT, 2.5 * FT), "C": (0.5 * FT, 4.5 * FT)}
LOADING_DOCK = (3.5 * FT, 4.5 * FT)
CELL_CM = 8.0                    # drawing platform cell size
ARENA_W = 7 * FT
DRAW_CENTER = (ARENA_W - 15, 15) # center of the 3x3 platform (top-right corner)
DRAW_STOP = DRAW_CENTER          # TODO: where the robot parks for all 9 drawing drops
DRAW_HEADING = -math.pi / 2      # TODO: heading while drawing (-pi/2 = facing north, toward the top wall)

# Reference tags lying flat at the CENTER of each tape square (tag id -> arena cm).
# Calibration needs >= 4 points with no 3 in a line (A, B, C are collinear, so the dock
# and drawing corner are needed too). Robot tag is ROBOT_ID (2), so don't reuse it here.
REF_MARKERS = {0: ZONE_POS["A"], 1: ZONE_POS["B"], 3: ZONE_POS["C"],
               4: LOADING_DOCK, 5: (6.5 * FT, 0.5 * FT)}   # 4 and 5 are TODO: need a tag with that ID

COLOR_TO_SLOT = {"red": 0, "blue": 1, "black": 2, "green": 3}   # set after the RC bot loads

GOAL_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "goal.json")

def load_goal_grid():
    """GOAL_GRID[row][col] (row 0 = back) from goal.json, written by read_goal.py."""
    try:
        with open(GOAL_FILE) as f:
            grid = json.load(f)["goal_grid"]
    except (OSError, ValueError, KeyError) as e:
        raise SystemExit(f"Can't read goal grid from {GOAL_FILE} ({e!r}). Run read_goal.py first.")
    missing = sorted({c for row in grid for c in row} - set(COLOR_TO_SLOT))
    if missing:
        raise SystemExit(f"goal.json uses colors {missing} that aren't in COLOR_TO_SLOT {COLOR_TO_SLOT}")
    return grid

GOAL_GRID = load_goal_grid()

# Controller tuning
ARRIVE_TOL_CM = 2.0              # default (drawing grid needs precision)
ZONE_TOL_CM = 3.0               # drop zones are 30 cm squares, so there is slack
ARRIVE_FRAMES = 5                # must stay inside tolerance this many frames before dropping
TURN_IN_PLACE_RAD = math.radians(35)
KV, MAX_V = 0.015, 0.7           # forward speed = KV * distance, capped
MAX_W = 0.6                      # max turn command
HEAD_KP, HEAD_KI, HEAD_KD = 0.6, 0.0, 0.2     # heading gains; tune live with keys z/x (Kp) and c/v (Kd)
HEAD_D_FILTER = 0.4              # 0..1 low-pass on the D term (lower = smoother but laggier)
TURN_EXIT_RAD = math.radians(20) # hysteresis: stop turning in place once error is below this
ALIGN_TOL_RAD = math.radians(8)  # heading tolerance when lining up at a zone
ALIGN_PULSE_BELOW_RAD = math.radians(30)   # inside this, align by pulses instead of continuous spin
ALIGN_PULSE_S = 0.08             # how long each corrective turn pulse lasts (shorter = finer steps)
ALIGN_PAUSE_S = 0.25             # wait after each pulse so the camera sees the result before the next
APPROACH_CM = 30.0               # zone approach point sits this far in front of the zone center
APPROACH_TOL_CM = 6.0
ZONE_HEADING = math.pi           # heading while dropping: pi = facing west (toward the wall)
HEAD_I_MAX = 0.2                 # cap on the integral term's contribution (anti-windup)
STEER_FREEZE_CM = 5.0            # inside this radius bearing is noisy, so stop steering and creep in
MIN_PWR = 0.30                   # below this the wheels just stall (deadband)

# =====================  MQTT  =====================
ev = {"loaded": False, "drop_msg": None, "slot_ready": False, "dropped": False}

def on_message(c, u, msg):
    if msg.topic == TOPIC_LOADED:
        ev["loaded"] = True
        return
    try:
        data = json.loads(msg.payload)
    except Exception:
        return
    if msg.topic == TOPIC_DROP:
        ev["drop_msg"] = data
    elif msg.topic == "autobot/status":
        e = data.get("evt")
        if e == "slot_ready": ev["slot_ready"] = True
        elif e == "dropped": ev["dropped"] = True
        elif e == "error": print("ESP error:", data)

client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2)   # paho-mqtt 2.x
client.on_message = on_message
client.connect(BROKER_HOST, BROKER_PORT)
for t in (TOPIC_LOADED, TOPIC_DROP, "autobot/status"):
    client.subscribe(t)
client.loop_start()

def send_drive(l, r): client.publish("autobot/drive", json.dumps({"l": round(l, 3), "r": round(r, 3)}))
def send_select(slot): client.publish("autobot/select", json.dumps({"slot": slot}))
def send_drop(ramp=None):   # ramp 0/1/2 = left/middle/right column; None = zone drop
    client.publish("autobot/drop", json.dumps({} if ramp is None else {"ramp": ramp}))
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
    p = math.copysign(max(abs(w), MIN_PWR), w)
    return p, -p

_pulse = {"on": False, "t": 0.0}

def align(pose, desired):
    """Rotate in place to heading `desired`. Returns (left, right, aligned).
    Far from the target: continuous PD spin. Close: short pulses with a pause between them,
    so the camera/network delay can't make it overshoot (min turn power is a big step)."""
    err = wrap(desired - pose[2])
    now = time.time()
    if abs(err) < ALIGN_TOL_RAD:
        align_pid.reset(); _pulse["on"] = False
        return 0.0, 0.0, True
    if abs(err) > ALIGN_PULSE_BELOW_RAD:
        _pulse["on"], _pulse["t"] = False, now
        w = align_pid.update(err, now, integrate=False)
        l, r = spin(w)
        return l, r, False
    align_pid.reset()
    if _pulse["on"]:
        if now - _pulse["t"] >= ALIGN_PULSE_S: _pulse["on"], _pulse["t"] = False, now
    elif now - _pulse["t"] >= ALIGN_PAUSE_S:
        _pulse["on"], _pulse["t"] = True, now
    if _pulse["on"]:
        p = math.copysign(MIN_PWR + 0.05, err)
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
    err = wrap(math.atan2(dy, dx) - th)
    speed = max(MIN_PWR, min(MAX_V, KV * dist))
    if dist < STEER_FREEZE_CM:                       # close: no steering, creep (backwards if we overshot)
        _turning = False
        v = math.copysign(speed, math.cos(err))
        return max(-1, min(1, v)), max(-1, min(1, v)), False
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

# =====================  MISSION  =====================
def drawing_targets():
    """All 9 drawing drops from one parked spot. The release servo aims the ramp at each column
    (ramp 0/1/2 = left/middle/right); each column is filled back -> middle -> front."""
    rows, cols = ("back", "middle", "front"), ("left", "middle", "right")
    out = []
    for c in range(3):
        for r in range(3):
            out.append({"pos": DRAW_STOP, "heading": DRAW_HEADING, "ramp": c,
                        "slot": COLOR_TO_SLOT[GOAL_GRID[r][c]], "name": f"{rows[r]} {cols[c]}"})
    return out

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

    def build(self, drop_msg):
        drops = [{"pos": ZONE_POS[z], "slot": COLOR_TO_SLOT[c], "name": f"zone{z}", "tol": ZONE_TOL_CM,
                  "heading": ZONE_HEADING}
                 for z, c in drop_msg.items() if z in ZONE_POS]
        # Each zone = approach stop (in front of the zone, lined up) + a straight final leg onto the
        # zone at the required heading, so the robot never sweeps sideways across the floor tag.
        stops = []
        for d in order_by_travel(drops, LOADING_DOCK):
            ax = d["pos"][0] - APPROACH_CM * math.cos(ZONE_HEADING)
            ay = d["pos"][1] - APPROACH_CM * math.sin(ZONE_HEADING)
            stops.append({"pos": (ax, ay), "slot": d["slot"], "name": d["name"] + "_approach",
                          "tol": APPROACH_TOL_CM, "heading": ZONE_HEADING, "approach": True})
            stops.append(dict(d, sel=False))         # carousel already selected at the approach stop
        # drawing: park once, then fill column by column (left -> right, back -> front)
        self.targets = stops + drawing_targets()
        self.i, self.phase = 0, "START"
        print("plan:", [(t["name"], t["slot"]) for t in self.targets])

    def current_target(self):
        if self.state == "RUN" and self.i < len(self.targets): return self.targets[self.i]["pos"]
        if self.state == "RETURN": return LOADING_DOCK
        return None

    def step(self, pose, raw_frame):
        """Returns (left, right) wheel command."""
        now = time.time()
        if self.state == "IDLE":
            if ev["loaded"]: self.state = "WAIT_DROP"; print("loaded -> waiting for drop message")
        if self.state == "WAIT_DROP":
            if ev["drop_msg"]: self.build(ev["drop_msg"]); self.state = "RUN"
            return 0, 0
        if self.state in ("IDLE", "DONE") or pose is None:
            return 0, 0

        if self.state == "RUN":
            if self.i >= len(self.targets):
                self.state, self.phase = "RETURN", "DRIVE"; return 0, 0
            t = self.targets[self.i]
            if self.phase == "START":
                if t.get("sel", True):
                    ev["slot_ready"] = False
                    if not DRIVE_ONLY: send_select(t["slot"])   # carousel turns while we drive
                self.phase, self.hold = "DRIVE", 0
            if self.phase == "DRIVE":
                l, r, arrived = control(pose, t["pos"], t.get("tol", ARRIVE_TOL_CM))
                self.hold = self.hold + 1 if arrived else 0
                if self.hold >= ARRIVE_FRAMES:
                    if "heading" in t:                   # must also face the right way
                        self.phase, self.hold = "ALIGN", 0
                    elif ev["slot_ready"] or DRIVE_ONLY:
                        self.phase, self.t0 = "SETTLE", now
                return l, r
            if self.phase == "ALIGN":
                l, r, aligned = align(pose, t["heading"])
                self.hold = self.hold + 1 if aligned else 0
                if self.hold >= ARRIVE_FRAMES:
                    if t.get("approach"):                # lined up in front of the zone: now go in
                        self.i += 1; self.phase = "START"
                    elif ev["slot_ready"] or DRIVE_ONLY:
                        self.phase, self.t0 = "SETTLE", now
                return l, r
            if self.phase == "SETTLE":
                if DRIVE_ONLY:                         # pause so you can see where it stopped
                    if now - self.t0 > 2.0:
                        print(f"arrived at {t['name']}: pose {pose[0]:.1f},{pose[1]:.1f} cm "
                              f"(target {t['pos'][0]:.1f},{t['pos'][1]:.1f})")
                        self.i += 1; self.phase = "START"
                    return 0, 0
                if now - self.t0 > 0.5:
                    ev["dropped"] = False; send_drop(t.get("ramp")); self.phase, self.t0 = "DROPPING", now
                return 0, 0
            if self.phase == "DROPPING":
                if ev["dropped"]:
                    print("dropped at", t["name"]); self.i += 1; self.phase = "START"
                elif now - self.t0 > 6:
                    print("drop timeout at", t["name"]); self.i += 1; self.phase = "START"
                return 0, 0

        if self.state == "RETURN":
            l, r, arrived = control(pose, LOADING_DOCK)
            if arrived:
                if self.phase == "DRIVE": self.phase, self.t0 = "PHOTO", now
                elif now - self.t0 > 1.0:
                    cv2.imwrite("drawing.jpg", raw_frame); print("saved drawing.jpg"); self.state = "DONE"
                return 0, 0
            return l, r
        return 0, 0

# =====================  MAIN  =====================
def main():
    cam = cv2.VideoCapture(CAM_INDEX, cv2.CAP_DSHOW)       # drop CAP_DSHOW on Mac/Linux
    cam.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))   # needed for 1080p @ 30fps
    cam.set(cv2.CAP_PROP_FRAME_WIDTH, 1920)
    cam.set(cv2.CAP_PROP_FRAME_HEIGHT, 1080)
    cam.set(cv2.CAP_PROP_FPS, 30)
    cam.set(cv2.CAP_PROP_BUFFERSIZE, 1)
    cam.set(cv2.CAP_PROP_AUTOFOCUS, 0)                     # lock focus so it doesn't hunt

    params = cv2.aruco.DetectorParameters()
    params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    detector = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50), params)

    H = Hinv = None
    mission = Mission()
    log = open("drive_log.csv", "w")
    log.write("t,state,phase,x_cm,y_cm,heading_deg,target_x,target_y,left,right\n")
    t_start = time.time()

    while True:
        ok, frame = cam.read()
        if not ok: break
        raw = frame.copy()
        corners, ids, _ = detector.detectMarkers(frame)
        seen = {}
        if ids is not None:
            cv2.aruco.drawDetectedMarkers(frame, corners, ids)
            seen = {int(i): c[0] for i, c in zip(ids.flatten(), corners)}

        # Calibrate once >= 4 reference tags are visible (and not all in a line), then freeze
        vis = [k for k in REF_MARKERS if k in seen]
        if H is None and len(vis) >= 3:
            dst = np.float32([REF_MARKERS[k] for k in vis])
            src = np.float32([seen[k].mean(axis=0) for k in vis])
            spread = np.linalg.svd(dst - dst.mean(axis=0), compute_uv=False)[1]
            if len(vis) >= 4 and spread > 30:                # full perspective fit
                H, _ = cv2.findHomography(src, dst)
                print("calibrated (full perspective) with tags", vis)
            else:                                            # only collinear tags (e.g. A,B,C): scale+rotation+shift
                H = similarity_H(src, dst)
                print("calibrated (approximate, assumes camera looks straight down) with tags", vis,
                      "- add a tag off the A/B/C line and press r for full accuracy")
            Hinv = np.linalg.inv(H)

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
        key = cv2.waitKey(1) & 0xFF
        if key == ord("q"): break
        elif key == ord("g"): ev["loaded"] = True
        elif key == ord("d"): ev["drop_msg"] = {"A": "red", "B": "blue", "C": "green"}
        elif key == ord("r"): H = Hinv = None
        elif key in (ord("z"), ord("x"), ord("c"), ord("v")):   # live PD tuning
            if key == ord("z"): heading_pid.kp = max(0.0, heading_pid.kp - 0.1)
            if key == ord("x"): heading_pid.kp += 0.1
            if key == ord("c"): heading_pid.kd = max(0.0, heading_pid.kd - 0.05)
            if key == ord("v"): heading_pid.kd += 0.05
            align_pid.kp, align_pid.kd = heading_pid.kp, heading_pid.kd
            print(f"Kp={heading_pid.kp:.2f}  Kd={heading_pid.kd:.2f}")
        elif key == ord(" "):                              # emergency stop + reset mission
            send_stop(); mission = Mission(); ev.update(loaded=False, drop_msg=None)
            print("STOP / mission reset")

    log.close()
    send_stop()
    cam.release()
    cv2.destroyAllWindows()

main()
