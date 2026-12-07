#  Claudes First Attempt
#  Autobot firmware - ESP32 MicroPython (run/save from Thonny as main.py)
#
# Needs umqtt.simple. If missing: Thonny > Tools > Manage packages > "micropython-umqtt.simple"
# (or in the REPL: import mip; mip.install("umqtt.simple"))
#
# Topics:
#   autobot/drive  {"l":-1..1,"r":-1..1}   wheel speeds (send ~20 Hz)
#   autobot/select {"slot":0..3}           spin bucket wheel to slot (color)
#   autobot/drop   {"ramp":0..2}           dispense one marble; ramp = left/middle/right column
#                                          (omit ramp for zone drops: uses RELEASE_OPEN)
#   autobot/stop   {}                      stop everything
#   autobot/status events: hb, slot_ready, dropped, error

import network, time, json
from machine import Pin, PWM
from umqtt.simple import MQTTClient

# ---------- Network ----------
WIFI_SSID = "tufts_eecs"
WIFI_PASS = "foundedin1883"
MQTT_HOST = "10.5.15.187"   # broker IP
MQTT_PORT = 1883

# ---------- Pins (change to match your wiring) ----------
L_IN1, L_IN2 = 13, 12        # left drive motor (pins swapped to flip direction)
R_IN1, R_IN2 = 14, 27        # right drive motor (pins swapped to flip direction)
BUCKET_PIN = 32              # servo: spins the 4-bucket wheel over the hole
BLOCK_PIN = 18               # servo: blocks / unblocks the hole under the bucket
RELEASE_PIN = 19             # servo: holds / releases the marble onto the chute

# ---------- Tuning ----------
PWM_FREQ = 20000
DRIVE_TIMEOUT_MS = 400

SLOTS = 4
# Bucket servo angle (0..180) that centers each bucket over the hole (calibrate!)
SLOT_ANGLES = (10, 65, 120, 175)
BUCKET_HOME = SLOT_ANGLES[0]
SERVO_MS_PER_DEG = 4         # estimated servo travel time (~0.15-0.2 s per 60 deg, with margin)
SERVO_BASE_MS = 120          # extra settle time added to every bucket move

BLOCK_CLOSED, BLOCK_OPEN = 0, 90         # closed = covers hole (calibrate)
RELEASE_CLOSED, RELEASE_OPEN = 0, 90     # closed = holds marble, open = dumps to chute
RAMP_ANGLES = (60, 90, 120)              # release angle that aims the ramp at the left/middle/right column (calibrate)
BLOCK_OPEN_MS, BLOCK_CLOSE_MS = 400, 300       # time for marble to fall / blocker to re-cover
RELEASE_OPEN_MS, RELEASE_CLOSE_MS = 500, 250   # time for marble to slide down chute

# Override servo angles with values saved by calibrate.py (calib.json on the board)
try:
    with open("calib.json") as f:
        _c = json.load(f)
    SLOT_ANGLES = tuple(_c.get("slot_angles", SLOT_ANGLES))
    BLOCK_CLOSED = _c.get("block_closed", BLOCK_CLOSED)
    BLOCK_OPEN = _c.get("block_open", BLOCK_OPEN)
    RELEASE_CLOSED = _c.get("release_closed", RELEASE_CLOSED)
    RELEASE_OPEN = _c.get("release_open", RELEASE_OPEN)
    RAMP_ANGLES = tuple(_c.get("ramp_angles", RAMP_ANGLES))
except Exception:
    pass   # no calib.json yet -> use defaults above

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

# ---------- Servos ----------
def make_servo(pin):
    return PWM(Pin(pin), freq=50)

def servo_write(s, angle):
    # 0.5 ms .. 2.5 ms pulse in a 20 ms period
    angle = max(0, min(180, angle))     # servos only travel 180 degrees
    us = 500 + (angle / 180.0) * 2000
    s.duty_u16(int(us / 20000 * 65535))

bucket = make_servo(BUCKET_PIN)
block = make_servo(BLOCK_PIN)
release = make_servo(RELEASE_PIN)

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
# Bucket servo: spins the 4-bucket wheel so the chosen color sits over the hole.
# Block servo:  covers the hole while the wheel spins, opens to let one marble fall.
# Release servo: catches the marble, then opens to send it down the chute.
#
# Drop sequence: block OPEN -> (marble falls onto release) -> block CLOSED
#                -> release OPEN (marble down chute) -> release CLOSED -> "dropped"
B_IDLE, B_MOVING = 0, 1
b_state = B_IDLE
b_slot = 0
b_angle = None           # last commanded bucket angle (None = unknown)
b_ms = 0
b_wait = 0

D_IDLE, D_BLOCK_OPEN, D_BLOCK_CLOSE, D_REL_OPEN, D_REL_CLOSE = 0, 1, 2, 3, 4
d_state = D_IDLE
d_ms = 0
d_open = RELEASE_OPEN    # release angle for the current drop (RELEASE_OPEN or a ramp angle)

def select_slot(slot):
    global b_state, b_slot, b_angle, b_ms, b_wait
    if slot is None or slot < 0 or slot >= SLOTS:
        publish_status("error", "bad slot"); return
    if d_state != D_IDLE:
        publish_status("error", "drop busy"); return
    target = SLOT_ANGLES[slot]
    # unknown start position -> assume worst-case full sweep
    travel = 180 if b_angle is None else abs(target - b_angle)
    b_slot = slot
    block_hole()                 # hole must be covered while the wheel turns
    servo_write(bucket, target)
    b_angle = target
    b_wait = SERVO_BASE_MS + travel * SERVO_MS_PER_DEG
    b_ms = time.ticks_ms()
    b_state = B_MOVING

def block_hole():
    servo_write(block, BLOCK_CLOSED)

def bucket_update():
    global b_state
    if b_state == B_MOVING and time.ticks_diff(time.ticks_ms(), b_ms) > b_wait:
        b_state = B_IDLE
        publish_status("slot_ready", slot=b_slot)

def start_drop(ramp=None):
    global d_state, d_ms, d_open
    if d_state != D_IDLE:
        publish_status("error", "drop busy"); return
    if b_state != B_IDLE or b_angle is None:
        publish_status("error", "bucket not ready"); return
    if ramp is None:
        d_open = RELEASE_OPEN                  # zone drop: normal chute
    elif ramp in (0, 1, 2):
        d_open = RAMP_ANGLES[ramp]             # drawing: aim the ramp at this column
    else:
        publish_status("error", "bad ramp"); return
    servo_write(release, RELEASE_CLOSED)   # catcher shut before hole opens
    servo_write(block, BLOCK_OPEN)
    d_state = D_BLOCK_OPEN
    d_ms = time.ticks_ms()

def dropper_update():
    global d_state, d_ms
    if d_state == D_IDLE:
        return
    t = time.ticks_diff(time.ticks_ms(), d_ms)
    if d_state == D_BLOCK_OPEN and t > BLOCK_OPEN_MS:
        servo_write(block, BLOCK_CLOSED); d_state = D_BLOCK_CLOSE; d_ms = time.ticks_ms()
    elif d_state == D_BLOCK_CLOSE and t > BLOCK_CLOSE_MS:
        servo_write(release, d_open); d_state = D_REL_OPEN; d_ms = time.ticks_ms()
    elif d_state == D_REL_OPEN and t > RELEASE_OPEN_MS:
        servo_write(release, RELEASE_CLOSED); d_state = D_REL_CLOSE; d_ms = time.ticks_ms()
    elif d_state == D_REL_CLOSE and t > RELEASE_CLOSE_MS:
        d_state = D_IDLE
        publish_status("dropped", slot=b_slot)

# ---------- Message handler ----------
last_drive_ms = 0

def on_message(topic, payload):
    global last_drive_ms, b_state, d_state
    try:
        d = json.loads(payload) if payload else {}
    except Exception:
        return
    t = topic.decode()

    if t == "autobot/drive":
        set_motor(l1, l2, float(d.get("l", 0)))
        set_motor(r1, r2, float(d.get("r", 0)))
        last_drive_ms = time.ticks_ms()
    elif t == "autobot/select":
        select_slot(d.get("slot"))
    elif t == "autobot/drop":
        start_drop(d.get("ramp"))
    elif t == "autobot/stop":
        drive_stop()
        servo_write(block, BLOCK_CLOSED)
        servo_write(release, RELEASE_CLOSED)
        b_state = B_IDLE
        d_state = D_IDLE

# ---------- Connectivity ----------
def wifi_connect():
    wlan = network.WLAN(network.STA_IF)
    wlan.active(True)
    if not wlan.isconnected():
        wlan.connect(WIFI_SSID, WIFI_PASS)
        t0 = time.ticks_ms()
        while not wlan.isconnected() and time.ticks_diff(time.ticks_ms(), t0) < 10000:
            time.sleep_ms(100)
    return wlan.isconnected()

def mqtt_connect():
    global client
    client = MQTTClient("autobot", MQTT_HOST, port=MQTT_PORT, keepalive=30)
    client.set_callback(on_message)
    client.connect()
    for t in (b"autobot/drive", b"autobot/select", b"autobot/drop", b"autobot/stop"):
        client.subscribe(t)
    print("MQTT connected")

# ---------- Main ----------
def main():
    global last_drive_ms
    servo_write(block, BLOCK_CLOSED)
    servo_write(release, RELEASE_CLOSED)
    select_slot(0)          # park bucket wheel at slot 0 (works before WiFi is up)

    connected = False
    last_hb = time.ticks_ms()
    last_try = 0

    while True:
        # Always service hardware, even if the network is down
        bucket_update()
        dropper_update()
        if time.ticks_diff(time.ticks_ms(), last_drive_ms) > DRIVE_TIMEOUT_MS:
            drive_stop()    # watchdog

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
        else:
            try:
                client.check_msg()
                if time.ticks_diff(time.ticks_ms(), last_hb) > 1000:
                    last_hb = time.ticks_ms()
                    publish_status("hb")
            except Exception as e:
                print("mqtt error:", e)
                connected = False
                drive_stop()

        time.sleep_ms(2)

main()