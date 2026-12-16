#  Autobot firmware - ESP32 MicroPython (run/save from Thonny as main.py)
#
# Needs umqtt.simple. If missing: Thonny > Tools > Manage packages > "micropython-umqtt.simple"
# (or in the REPL: import mip; mip.install("umqtt.simple"))
#
# Topics:
#   autobot/drive  {"l":-1..1,"r":-1..1}   wheel speeds (send ~20 Hz)
#   autobot/select {"slot":0..3}           spin bucket wheel to slot (color)
#   autobot/drop   {} or {"ramp":0..2}     dispense one marble (ramp = aim the arm at left/middle/right 3x3 column)
#   autobot/arm    {"ramp":0..2}           move the arm only (ramp 1 = stowed at center)
#   autobot/stop   {}                      stop everything
#   autobot/status events: hb, slot_ready, dropped, error

import network, time, json
from machine import Pin, PWM
import neopixel
from umqtt.simple import MQTTClient

# ---------- Network ----------
WIFI_SSID = "tufts_eecs"
WIFI_PASS = "foundedin1883"
MQTT_HOST = "10.5.15.187"   # broker IP
MQTT_PORT = 1883

# ---------- Pins (change to match your wiring) ----------
L_IN1, L_IN2 = 12, 13        # left drive motor (verified with wheel_test.py)
R_IN1, R_IN2 = 14, 27        # right drive motor (verified with wheel_test.py)
BUCKET_PIN = 5             # servo: spins the 4-bucket wheel over the hole
ARM_PIN = 18                 # servo: arm that swings side to side to aim the marble
GATE_PIN = 19                # servo: blocks the hole under the bucket / opens to release one marble
NEOPIXEL_PIN = 15            # NeoPixel data pin (D15)
NEOPIXEL_COUNT = 2           # number of pixels (all show the same status color)

# ---------- Tuning ----------
PWM_FREQ = 20000
DRIVE_TIMEOUT_MS = 400

SLOTS = 4
# Bucket servo angle (0..180) that centers each bucket over the hole (calibrate!)
SLOT_ANGLES = (10, 65, 120, 175)
BUCKET_HOME = SLOT_ANGLES[0]
SERVO_MS_PER_DEG = 4         # estimated servo travel time (~0.15-0.2 s per 60 deg, with margin)
SERVO_BASE_MS = 120          # extra settle time added to every bucket move
BUCKET_DEG_PER_SEC = 60      # bucket wheel speed when changing slots (lower = slower/gentler; ~300+ = full speed)

GATE_CLOSED, GATE_OPEN = 0, 90           # closed = covers hole, open = marble drops (calibrate)
GATE_OPEN_MS, GATE_CLOSE_MS = 1000, 300 # gate stays open this long so the marble can leave / re-cover (tuned)
ARM_LEFT, ARM_CENTER, ARM_RIGHT = 50, 90, 130   # arm aim for 3x3 columns 0,1,2 (calibrate!)
ARM_MS_PER_DEG = 4                      # arm travel time estimate
ARM_BASE_MS = 120                       # extra settle time after the arm moves
ARM_SETTLE_MS = 1200                    # 3x3 drops: arm sits still this long on its column BEFORE the gate opens (tuned)
ARM_HOLD_MS = 2000                      # 3x3 drops: arm stays on the column this long AFTER the gate closes (tuned)
                                        # (marble must clear the ramp before the arm moves to the next column)

# Override servo angles with values saved by calibrate.py (calib.json on the board)
try:
    with open("calib.json") as f:
        _c = json.load(f)
    SLOT_ANGLES = tuple(_c.get("slot_angles", SLOT_ANGLES))
    GATE_CLOSED = _c.get("gate_closed", GATE_CLOSED)
    GATE_OPEN = _c.get("gate_open", GATE_OPEN)
    ARM_LEFT = _c.get("arm_left", ARM_LEFT)
    ARM_CENTER = _c.get("arm_center", ARM_CENTER)
    ARM_RIGHT = _c.get("arm_right", ARM_RIGHT)
except Exception:
    pass   # no calib.json yet -> use defaults above
ARM_ANGLES = (ARM_LEFT, ARM_CENTER, ARM_RIGHT)   # indexed by 3x3 column

# ---------- Motors ----------
def make_pwm(pin):
    p = PWM(Pin(pin), freq=PWM_FREQ)
    p.duty_u16(0)
    return p

l1, l2 = make_pwm(L_IN1), make_pwm(L_IN2)
r1, r2 = make_pwm(R_IN1), make_pwm(R_IN2)

def duty(x):
    return int(max(0.0, min(1.0, x)) * 65535)

def set_motor(a, b, s):
    s = max(-1.0, min(1.0, s))
    if s > 0:
        a.duty_u16(duty(s)); b.duty_u16(0)
    elif s < 0:
        a.duty_u16(0); b.duty_u16(duty(-s))
    else:
        a.duty_u16(0); b.duty_u16(0)

def drive_stop():
    set_motor(l1, l2, 0); set_motor(r1, r2, 0)

# ---------- Status LED (NeoPixel) ----------
# red = no WiFi | yellow = connecting to WiFi | blue = WiFi OK, MQTT not connected | green = MQTT connected
LED_RED, LED_YELLOW, LED_BLUE, LED_GREEN = (40, 0, 0), (40, 25, 0), (0, 0, 40), (0, 40, 0)   # dim on purpose
try:
    np_led = neopixel.NeoPixel(Pin(NEOPIXEL_PIN), NEOPIXEL_COUNT)
    print("NeoPixel ready on pin", NEOPIXEL_PIN)
except Exception as e:
    np_led = None
    print("NeoPixel init failed:", e)

def led(color):
    if np_led is None:
        return
    try:
        for i in range(NEOPIXEL_COUNT):
            np_led[i] = color
        np_led.write()
    except Exception as e:
        print("LED write failed:", e)

# ---------- Servos ----------
def make_servo(pin):
    return PWM(Pin(pin), freq=50)

def servo_write(s, angle):
    # 0.5 ms .. 2.5 ms pulse in a 20 ms period
    angle = max(0, min(180, angle))     # servos only travel 180 degrees
    us = 500 + (angle / 180.0) * 2000
    s.duty_u16(int(us / 20000 * 65535))

bucket = make_servo(BUCKET_PIN)
arm = make_servo(ARM_PIN)
gate = make_servo(GATE_PIN)

# ---------- MQTT ----------
client = None

def publish_status(evt, msg=None, **extra):
    d = {"evt": evt}
    if msg:
        d["msg"] = msg
    d.update(extra)
    try:
        client.publish(b"autobot/status", json.dumps(d))
    except Exception as e:
        print("publish failed:", e)

# ---------- Servo sequencer ----------
# Bucket servo (BUCKET_PIN): spins the 4-bucket wheel so the chosen color sits over the hole.
# Gate servo   (GATE_PIN):   covers the hole while the wheel spins; opens to let one marble fall.
# Arm servo    (ARM_PIN):    swings side to side to aim at a 3x3 column (only used for the 3x3).
#
# Zone drop:   select slot (bucket moves first) -> slot_ready -> drop: gate OPEN, wait, gate CLOSED -> "dropped"
# 3x3 drop:    same, but drop {"ramp":0..2} swings the arm to that column first, then opens the gate.
B_IDLE, B_MOVING = 0, 1
b_state = B_IDLE
b_slot = 0
b_angle = None           # last commanded bucket TARGET angle (None = unknown)
b_cur = 0.0              # where the bucket servo is right now (moves gradually toward b_angle)
b_from = 0.0
b_dur = 0                # ms the ramp takes
b_ms = 0
b_wait = 0
b_announce = True        # send "slot_ready" when the current bucket move finishes (not for the drive-mode park)
pending_drop = None      # [arm_target] = a drop that arrived while the bucket was still moving; runs when it's ready

D_IDLE, D_AIM, D_GATE_OPEN, D_GATE_CLOSE = 0, 1, 2, 3
d_state = D_IDLE
d_ms = 0
d_wait = 0
d_arm = False            # this drop uses the arm (3x3), so it also holds the arm in place afterwards
arm_angle = None         # last commanded arm angle (None = unknown)

def bucket_goto(target, announce):
    """Move the bucket servo to `target` degrees, ramped at BUCKET_DEG_PER_SEC."""
    global b_state, b_angle, b_ms, b_wait, b_cur, b_from, b_dur, b_announce
    servo_write(gate, GATE_CLOSED)   # hole must be covered while the wheel turns
    if b_angle is None:
        # unknown start position: jump there (can't ramp from an unknown angle), assume worst-case full sweep
        b_from = b_cur = target
        b_dur = 0
        b_wait = SERVO_BASE_MS + 180 * SERVO_MS_PER_DEG
        servo_write(bucket, target)
    else:
        b_from = b_cur
        b_dur = int(abs(target - b_cur) / BUCKET_DEG_PER_SEC * 1000)
        b_wait = SERVO_BASE_MS + b_dur
    b_angle = target
    b_announce = announce
    b_ms = time.ticks_ms()
    b_state = B_MOVING

def select_slot(slot):
    global b_slot
    if slot is None or slot < 0 or slot >= SLOTS:
        publish_status("error", "bad slot"); return
    if d_state != D_IDLE:
        publish_status("error", "drop busy"); return
    b_slot = slot
    bucket_goto(SLOT_ANGLES[slot], True)

def bucket_update():
    global b_state, b_cur
    if b_state != B_MOVING:
        return
    el = time.ticks_diff(time.ticks_ms(), b_ms)
    if b_dur > 0 and b_cur != b_angle:                   # ramp the servo gradually toward the target
        f = min(1.0, el / b_dur)
        b_cur = b_from + (b_angle - b_from) * f
        servo_write(bucket, b_cur)
    if el > b_wait:
        b_cur = b_angle
        b_state = B_IDLE
        if b_announce:
            publish_status("slot_ready", slot=b_slot)

def arm_target(msg):
    """Arm angle from {"ramp":0..2} or {"angle":0..180}; None if the message has neither."""
    if "ramp" in msg:
        c = int(msg["ramp"])
        if c < 0 or c >= len(ARM_ANGLES):
            raise ValueError("bad ramp")
        return ARM_ANGLES[c]
    if "angle" in msg:
        return max(0, min(180, float(msg["angle"])))
    return None

def move_arm(target):
    """Command the arm and return how long (ms) it needs to get there."""
    global arm_angle
    travel = 180 if arm_angle is None else abs(target - arm_angle)
    servo_write(arm, target)
    arm_angle = target
    return ARM_BASE_MS + travel * ARM_MS_PER_DEG

def start_drop(target=None):
    """Bucket must already be on its slot. target = arm angle for 3x3 drops; None = leave the arm alone."""
    global d_state, d_ms, d_wait, d_arm, pending_drop
    if d_state != D_IDLE:
        publish_status("error", "drop busy"); return
    if b_angle is None:
        publish_status("error", "bucket not ready"); return
    if b_state != B_IDLE:                             # bucket still getting onto its slot: run the drop when it's there
        pending_drop = [target]; return
    d_ms = time.ticks_ms()
    d_arm = target is not None
    if target is None:                      # zone drop: just open the gate
        servo_write(gate, GATE_OPEN)
        d_state = D_GATE_OPEN
    else:                                   # 3x3 drop: aim first, gate opens after the arm settles
        servo_write(gate, GATE_CLOSED)
        d_wait = move_arm(target) + ARM_SETTLE_MS     # travel time + extra time to stop wobbling
        d_state = D_AIM

def pending_drop_update():
    global pending_drop
    if pending_drop is not None and b_state == B_IDLE and d_state == D_IDLE:
        tgt = pending_drop[0]
        pending_drop = None
        start_drop(tgt)

def dropper_update():
    global d_state, d_ms
    if d_state == D_IDLE:
        return
    t = time.ticks_diff(time.ticks_ms(), d_ms)
    if d_state == D_AIM and t > d_wait:
        servo_write(gate, GATE_OPEN); d_state = D_GATE_OPEN; d_ms = time.ticks_ms()
    elif d_state == D_GATE_OPEN and t > GATE_OPEN_MS:
        servo_write(gate, GATE_CLOSED); d_state = D_GATE_CLOSE; d_ms = time.ticks_ms()
    elif d_state == D_GATE_CLOSE and t > GATE_CLOSE_MS + (ARM_HOLD_MS if d_arm else 0):
        d_state = D_IDLE
        publish_status("dropped", slot=b_slot)

# ---------- Message handler ----------
last_drive_ms = 0
pulse_end = 0            # ticks_ms deadline of a timed drive pulse ({"l","r","ms"}); 0 = none

def on_message(topic, payload):
    global last_drive_ms, b_state, d_state, pending_drop, pulse_end
    try:
        d = json.loads(payload) if payload else {}
    except Exception:
        return
    t = topic.decode()

    if t == "autobot/drive":
        set_motor(l1, l2, float(d.get("l", 0)))
        set_motor(r1, r2, float(d.get("r", 0)))
        last_drive_ms = time.ticks_ms()
        # optional "ms": stop by ourselves after this long (fine turn nudges shorter than one camera frame)
        pulse_end = time.ticks_add(last_drive_ms, int(d["ms"])) if d.get("ms") else 0
    elif t == "autobot/select":
        select_slot(d.get("slot"))
    elif t == "autobot/drop":
        try:
            start_drop(arm_target(d))
        except Exception:
            publish_status("error", "bad arm target")
    elif t == "autobot/arm":                 # move the arm only (e.g. stow at center after the 3x3)
        try:
            tgt = arm_target(d)
            if tgt is not None and d_state == D_IDLE:
                move_arm(tgt)
        except Exception:
            publish_status("error", "bad arm target")
    elif t == "autobot/stop":
        drive_stop()
        servo_write(gate, GATE_CLOSED)
        b_state = B_IDLE
        d_state = D_IDLE
        pending_drop = None

# ---------- Connectivity ----------
def wifi_connect():
    wlan = network.WLAN(network.STA_IF)
    wlan.active(True)
    if not wlan.isconnected():
        led(LED_YELLOW)
        wlan.connect(WIFI_SSID, WIFI_PASS)
        t0 = time.ticks_ms()
        while not wlan.isconnected() and time.ticks_diff(time.ticks_ms(), t0) < 10000:
            time.sleep_ms(100)
    led(LED_BLUE if wlan.isconnected() else LED_RED)
    return wlan.isconnected()

def mqtt_connect():
    global client
    client = MQTTClient("autobot", MQTT_HOST, port=MQTT_PORT, keepalive=30)
    client.set_callback(on_message)
    client.connect()
    for t in (b"autobot/drive", b"autobot/select", b"autobot/drop", b"autobot/arm", b"autobot/stop"):
        client.subscribe(t)
    print("MQTT connected")
    led(LED_GREEN)
    publish_status("connected", "autobot online")

# ---------- Main ----------
def main():
    global last_drive_ms, pulse_end
    led(LED_RED)
    servo_write(gate, GATE_CLOSED)
    move_arm(ARM_CENTER)
    select_slot(0)          # park bucket wheel at slot 0 (works before WiFi is up)

    connected = False
    last_hb = time.ticks_ms()
    last_try = 0

    while True:
        # Always service hardware, even if the network is down
        bucket_update()
        pending_drop_update()
        dropper_update()
        if time.ticks_diff(time.ticks_ms(), last_drive_ms) > DRIVE_TIMEOUT_MS:
            drive_stop()    # watchdog
        if pulse_end and time.ticks_diff(time.ticks_ms(), pulse_end) >= 0:
            drive_stop(); pulse_end = 0     # timed pulse finished

        # Network
        if not connected:
            if time.ticks_diff(time.ticks_ms(), last_try) > 3000:
                last_try = time.ticks_ms()
                try:
                    if wifi_connect():
                        mqtt_connect()
                        connected = True
                except Exception as e:
                    print("connect failed:", e)
                    led(LED_BLUE if network.WLAN(network.STA_IF).isconnected() else LED_RED)
        else:
            try:
                client.check_msg()
                if time.ticks_diff(time.ticks_ms(), last_hb) > 1000:
                    last_hb = time.ticks_ms()
                    publish_status("hb")
            except Exception as e:
                print("mqtt error:", e)
                connected = False
                led(LED_BLUE if network.WLAN(network.STA_IF).isconnected() else LED_RED)
                drive_stop()

        time.sleep_ms(2)

main()

