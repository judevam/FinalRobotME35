# camera_node.py - ceiling camera tracking + go-to-point control + mission logic
# pip install opencv-contrib-python numpy paho-mqtt
#
# Arena coordinates: centimeters, origin = arena top-left, x right, y down
# (same orientation as the camera image, so angles are clockwise-positive).
#
# Keys: g = fake "loaded" msg   d = fake drop msg   r = recalibrate   q = quit

import cv2, math, json, time
import numpy as np
import paho.mqtt.client as mqtt

# =====================  CONFIG  =====================
CAM_INDEX = 1
BROKER_HOST, BROKER_PORT = "192.168.1.10", 1883
TOPIC_LOADED = "team/loaded"     # TODO: RC bot's "fully loaded" topic
TOPIC_DROP = "milan/drop"        # TODO: professor's topic

ROBOT_ID = 0
HEADING_OFFSET = 0.0             # rad; adjust if marker "up" isn't the robot's front
DROP_OFFSET_CM = 0.0             # distance from marker center forward to the drop point
                                 # (easiest: mount the marker centered over the drop tube)

FT = 30.48
# Reference markers placed on the floor; value = their CENTER in arena cm. TODO: measure!
REF_MARKERS = {10: (10, 10), 11: (203, 10), 12: (203, 234), 13: (10, 234)}

# TODO: all placeholders - measure from the tape on the floor
ZONE_POS = {"A": (15, 15), "B": (15, 120), "C": (15, 225)}
LOADING_DOCK = (76, 122)
CELL_CM = 8.0                    # drawing platform cell size
ARENA_W = 7 * FT
DRAW_CENTER = (ARENA_W - 15, 15) # center of the 3x3 platform (top-right corner)

COLOR_TO_SLOT = {"red": 0, "white": 1, "green": 2, "blue": 3}   # set after the RC bot loads
GOAL_GRID = [["red", "white", "green"],                          # TODO: parse from goal.jpg
             ["blue", "red", "white"],
             ["green", "blue", "red"]]

# Controller tuning
ARRIVE_TOL_CM = 2.0
TURN_IN_PLACE_RAD = math.radians(35)
KV, MAX_V = 0.015, 0.7           # forward speed = KV * distance, capped
KW, MAX_W = 0.8, 0.6             # turn gain on heading error (rad)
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
def send_drop(): client.publish("autobot/drop", "{}")
def send_stop(): client.publish("autobot/stop", "{}")

# =====================  GEOMETRY  =====================
def wrap(a): return (a + math.pi) % (2 * math.pi) - math.pi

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

def control(pose, target):
    """Returns (left, right, arrived). If it turns the wrong way, swap the signs on w."""
    x, y, th = pose
    dx, dy = target[0] - x, target[1] - y
    dist = math.hypot(dx, dy)
    if dist < ARRIVE_TOL_CM:
        return 0.0, 0.0, True
    err = wrap(math.atan2(dy, dx) - th)
    if abs(err) > TURN_IN_PLACE_RAD:
        v = 0.0
    else:
        v = max(MIN_PWR, min(MAX_V, KV * dist)) * max(0.0, math.cos(err))
    w = max(-MAX_W, min(MAX_W, KW * err))
    l, r = v + w, v - w                              # positive err = turn clockwise (right)
    def dead(p): return math.copysign(max(abs(p), MIN_PWR), p) if abs(p) > 0.02 else 0.0
    return max(-1, min(1, dead(l))), max(-1, min(1, dead(r))), False

# =====================  MISSION  =====================
def drawing_targets():
    out = []
    for r in range(3):
        for c in range(3):
            x = DRAW_CENTER[0] + (c - 1) * CELL_CM
            y = DRAW_CENTER[1] + (r - 1) * CELL_CM
            out.append({"pos": (x, y), "slot": COLOR_TO_SLOT[GOAL_GRID[r][c]], "name": f"cell{r}{c}"})
    return out

class Mission:
    def __init__(self):
        self.state, self.targets, self.i, self.phase, self.t0 = "IDLE", [], 0, "START", 0

    def build(self, drop_msg):
        drops = [{"pos": ZONE_POS[z], "slot": COLOR_TO_SLOT[c], "name": f"zone{z}"}
                 for z, c in drop_msg.items() if z in ZONE_POS]
        # group by slot so the one-way carousel turns as little as possible
        self.targets = sorted(drops, key=lambda t: t["slot"]) + sorted(drawing_targets(), key=lambda t: t["slot"])
        self.i, self.phase = 0, "START"
        print("plan:", [(t["name"], t["slot"]) for t in self.targets])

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
                ev["slot_ready"] = False
                send_select(t["slot"])                 # carousel turns while we drive
                self.phase = "DRIVE"
            if self.phase == "DRIVE":
                l, r, arrived = control(pose, t["pos"])
                if arrived and ev["slot_ready"]:
                    self.phase, self.t0 = "SETTLE", now
                return l, r
            if self.phase == "SETTLE":
                if now - self.t0 > 0.5:
                    ev["dropped"] = False; send_drop(); self.phase, self.t0 = "DROPPING", now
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

    while True:
        ok, frame = cam.read()
        if not ok: break
        raw = frame.copy()
        corners, ids, _ = detector.detectMarkers(frame)
        seen = {}
        if ids is not None:
            cv2.aruco.drawDetectedMarkers(frame, corners, ids)
            seen = {int(i): c[0] for i, c in zip(ids.flatten(), corners)}

        # Calibrate once all 4 reference markers are visible, then freeze
        if H is None and all(k in seen for k in REF_MARKERS):
            src = [seen[k].mean(axis=0) for k in REF_MARKERS]
            dst = [REF_MARKERS[k] for k in REF_MARKERS]
            H, _ = cv2.findHomography(np.float32(src), np.float32(dst))
            Hinv = np.linalg.inv(H)
            print("calibrated")

        pose = None
        if H is not None and ROBOT_ID in seen:
            pose = robot_pose(seen[ROBOT_ID], H)

        l, r = mission.step(pose, raw)
        send_drive(l, r)

        # ----- overlay -----
        if H is None:
            cv2.putText(frame, "Need all 4 reference markers to calibrate", (10, 40),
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

        cv2.imshow("arena", cv2.resize(frame, (1280, 720)))
        key = cv2.waitKey(1) & 0xFF
        if key == ord("q"): break
        elif key == ord("g"): ev["loaded"] = True
        elif key == ord("d"): ev["drop_msg"] = {"A": "red", "B": "white", "C": "green"}
        elif key == ord("r"): H = Hinv = None

    send_stop()
    cam.release()
    cv2.destroyAllWindows()

main()
