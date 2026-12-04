#  Claudes First Attempt
#  Autobot firmware - ESP32 MicroPython (run/save from Thonny as main.py)
#
# Needs umqtt.simple. If missing: Thonny > Tools > Manage packages > "micropython-umqtt.simple"
# (or in the REPL: import mip; mip.install("umqtt.simple"))
#
# Topics:
#   autobot/drive  {"l":-1..1,"r":-1..1}   wheel speeds (send ~20 Hz)
#   autobot/select {"slot":0..3}           rotate carousel to slot
#   autobot/drop   {}                      dispense one marble
#   autobot/stop   {}                      stop everything
#   autobot/status events: hb, slot_ready, dropped, error

import network, time, json
from machine import Pin, PWM
from umqtt.simple import MQTTClient

# ---------- Network ----------
WIFI_SSID = "YOUR_WIFI"
WIFI_PASS = "YOUR_PASS"
MQTT_HOST = "10.5.15.187"   # broker IP
MQTT_PORT = 1883

# ---------- Pins (change to match your wiring) ----------
L_IN1, L_IN2 = 13, 12        # left drive motor (pins swapped to flip direction)
R_IN1, R_IN2 = 14, 27        # right drive motor (pins swapped to flip direction)
C_IN1, C_IN2 = 32, 33        # carousel motor (one-way)
ENC_PIN = 34                 # single-channel encoder
HOME_PIN = 35                # hall sensor at slot 0, active LOW (needs external 10k pullup)
DOOR_PIN, GATE_PIN = 18, 19  # servos

# ---------- Tuning ----------
PWM_FREQ = 20000
DRIVE_TIMEOUT_MS = 400

COUNTS_PER_REV = 400         # encoder counts per full carousel turn (measure!)
SLOTS = 4
HOME_OFFSET = 0              # counts to assume when home edge fires
FAST_DUTY, SLOW_DUTY = 0.80, 0.45
SLOW_ZONE = 60               # counts before target to slow down
BRAKE_ZONE = 12              # counts before target to brake (tune with loaded containers)
CAROUSEL_TIMEOUT_MS = 8000
SETTLE_MS = 150

DOOR_CLOSED, DOOR_OPEN = 0, 80       # degrees (calibrate)
GATE_CLOSED, GATE_OPEN = 0, 80
DOOR_OPEN_MS, DOOR_CLOSE_MS = 400, 250
GATE_OPEN_MS, GATE_CLOSE_MS = 500, 250

# ---------- Motors ----------
def make_pwm(pin):
    p = PWM(Pin(pin), freq=PWM_FREQ)
    p.duty_u16(0)
    return p

l1, l2 = make_pwm(L_IN1), make_pwm(L_IN2)
r1, r2 = make_pwm(R_IN1), make_pwm(R_IN2)
c1, c2 = make_pwm(C_IN1), make_pwm(C_IN2)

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

def carousel_run(d):
    c1.duty_u16(duty(d)); c2.duty_u16(0)

def carousel_coast():
    c1.duty_u16(0); c2.duty_u16(0)

def carousel_brake():
    c1.duty_u16(65535); c2.duty_u16(65535)   # short the motor terminals

# ---------- Servos ----------
def make_servo(pin):
    return PWM(Pin(pin), freq=50)

def servo_write(s, angle):
    # 0.5 ms .. 2.5 ms pulse in a 20 ms period
    us = 500 + (angle / 180.0) * 2000
    s.duty_u16(int(us / 20000 * 65535))

door = make_servo(DOOR_PIN)
gate = make_servo(GATE_PIN)

# ---------- Encoder / home interrupts ----------
enc_count = 0
home_seen = False
last_home_us = 0

def on_enc(pin):
    global enc_count
    enc_count += 1

def on_home(pin):
    global enc_count, home_seen, last_home_us
    now = time.ticks_us()
    if time.ticks_diff(now, last_home_us) < 50000:   # debounce
        return
    last_home_us = now
    enc_count = HOME_OFFSET     # re-zero every pass
    home_seen = True

enc = Pin(ENC_PIN, Pin.IN)
home = Pin(HOME_PIN, Pin.IN)
enc.irq(trigger=Pin.IRQ_RISING, handler=on_enc)
home.irq(trigger=Pin.IRQ_FALLING, handler=on_home)

def pos_counts():
    return enc_count % COUNTS_PER_REV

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

# ---------- Carousel state machine ----------
C_IDLE, C_HOMING, C_MOVING, C_SETTLING = 0, 1, 2, 3
c_state = C_IDLE
c_target = 0
c_slot = 0
c_start = 0
c_settle = 0
carousel_ready = False   # homed at least once
announce_ready = False   # publish slot_ready when settled

def start_homing():
    global home_seen, c_state, c_start, announce_ready
    home_seen = False
    announce_ready = False
    c_state = C_HOMING
    c_start = time.ticks_ms()
    carousel_run(SLOW_DUTY)

def select_slot(slot):
    global c_state, c_target, c_slot, c_start
    if not carousel_ready:
        publish_status("error", "carousel not homed"); return
    if slot is None or slot < 0 or slot >= SLOTS:
        publish_status("error", "bad slot"); return
    c_slot = slot
    c_target = (slot * (COUNTS_PER_REV // SLOTS)) % COUNTS_PER_REV
    dist = (c_target - pos_counts()) % COUNTS_PER_REV
    if dist <= 3 or dist >= COUNTS_PER_REV - 3:
        publish_status("slot_ready", slot=c_slot)    # already aligned
        return
    c_state = C_MOVING
    c_start = time.ticks_ms()

def carousel_update():
    global c_state, c_settle, carousel_ready, announce_ready
    now = time.ticks_ms()

    if c_state == C_HOMING:
        if home_seen:
            carousel_brake()
            carousel_ready = True
            c_state = C_SETTLING
            c_settle = now
            announce_ready = False
        elif time.ticks_diff(now, c_start) > CAROUSEL_TIMEOUT_MS:
            carousel_coast(); c_state = C_IDLE
            publish_status("error", "homing timeout")

    elif c_state == C_MOVING:
        dist = (c_target - pos_counts()) % COUNTS_PER_REV
        if dist <= BRAKE_ZONE or dist > COUNTS_PER_REV - 3:
            carousel_brake()
            c_state = C_SETTLING
            c_settle = now
            announce_ready = True
        elif dist <= SLOW_ZONE:
            carousel_run(SLOW_DUTY)
        else:
            carousel_run(FAST_DUTY)
        if c_state == C_MOVING and time.ticks_diff(now, c_start) > CAROUSEL_TIMEOUT_MS:
            carousel_coast(); c_state = C_IDLE
            publish_status("error", "carousel timeout")

    elif c_state == C_SETTLING:
        if time.ticks_diff(now, c_settle) > SETTLE_MS:
            carousel_coast()
            c_state = C_IDLE
            if announce_ready:
                publish_status("slot_ready", slot=c_slot)
                announce_ready = False

# ---------- Dropper state machine ----------
D_IDLE, D_DOOR_OPEN, D_DOOR_CLOSE, D_GATE_OPEN, D_GATE_CLOSE = 0, 1, 2, 3, 4
d_state = D_IDLE
d_ms = 0

def start_drop():
    global d_state, d_ms
    if d_state != D_IDLE:
        publish_status("error", "drop busy"); return
    if c_state != C_IDLE:
        publish_status("error", "carousel moving"); return
    servo_write(gate, GATE_CLOSED)   # gate shut before door opens
    servo_write(door, DOOR_OPEN)
    d_state = D_DOOR_OPEN
    d_ms = time.ticks_ms()

def dropper_update():
    global d_state, d_ms
    if d_state == D_IDLE:
        return
    t = time.ticks_diff(time.ticks_ms(), d_ms)
    if d_state == D_DOOR_OPEN and t > DOOR_OPEN_MS:
        servo_write(door, DOOR_CLOSED); d_state = D_DOOR_CLOSE; d_ms = time.ticks_ms()
    elif d_state == D_DOOR_CLOSE and t > DOOR_CLOSE_MS:
        servo_write(gate, GATE_OPEN); d_state = D_GATE_OPEN; d_ms = time.ticks_ms()
    elif d_state == D_GATE_OPEN and t > GATE_OPEN_MS:
        servo_write(gate, GATE_CLOSED); d_state = D_GATE_CLOSE; d_ms = time.ticks_ms()
    elif d_state == D_GATE_CLOSE and t > GATE_CLOSE_MS:
        d_state = D_IDLE
        publish_status("dropped")

# ---------- Message handler ----------
last_drive_ms = 0

def on_message(topic, payload):
    global last_drive_ms, c_state, d_state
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
        start_drop()
    elif t == "autobot/stop":
        drive_stop()
        carousel_coast()
        c_state = C_IDLE
        servo_write(gate, GATE_CLOSED)
        servo_write(door, DOOR_CLOSED)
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
    servo_write(door, DOOR_CLOSED)
    servo_write(gate, GATE_CLOSED)
    start_homing()          # homing runs even before WiFi is up

    connected = False
    last_hb = time.ticks_ms()
    last_try = 0

    while True:
        # Always service hardware, even if the network is down
        carousel_update()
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