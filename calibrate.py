# Servo calibration - run from Thonny on the ESP32 (F5), use the Shell to answer prompts.
# Saves calib.json on the board; autobot.py loads it automatically at boot.
#
# At each prompt:  number = jump to that angle (0-180)
#                  +/-    = nudge by 5 degrees   (++ / -- = 1 degree)
#                  Enter  = save this angle and move on
#                  q      = quit without saving

import json
from machine import Pin, PWM

BUCKET_PIN, BLOCK_PIN, RELEASE_PIN = 32, 18, 19   # keep in sync with autobot.py

def servo_write(s, angle):
    angle = max(0, min(180, angle))
    us = 500 + (angle / 180.0) * 2000
    s.duty_u16(int(us / 20000 * 65535))

servos = {
    "bucket": PWM(Pin(BUCKET_PIN), freq=50),
    "block": PWM(Pin(BLOCK_PIN), freq=50),
    "release": PWM(Pin(RELEASE_PIN), freq=50),
}

# (label, servo, key in calib.json, index or None)
STEPS = [
    ("Bucket slot 0 (centered over hole)", "bucket", "slot_angles", 0),
    ("Bucket slot 1", "bucket", "slot_angles", 1),
    ("Bucket slot 2", "bucket", "slot_angles", 2),
    ("Bucket slot 3", "bucket", "slot_angles", 3),
    ("BLOCK closed (covers hole)", "block", "block_closed", None),
    ("BLOCK open (marble can fall)", "block", "block_open", None),
    ("RELEASE closed (holds marble)", "release", "release_closed", None),
    ("RELEASE open (marble slides to chute)", "release", "release_open", None),
    ("RELEASE ramp LEFT column", "release", "ramp_angles", 0),
    ("RELEASE ramp MIDDLE column", "release", "ramp_angles", 1),
    ("RELEASE ramp RIGHT column", "release", "ramp_angles", 2),
]

def tune(label, name, start):
    s, a = servos[name], start
    servo_write(s, a)
    while True:
        r = input("%s [%d] > " % (label, a)).strip()
        if r == "":
            return a
        if r == "q":
            return None
        if r in ("+", "-", "++", "--"):
            a += (5 if len(r) == 1 else 1) * (1 if r[0] == "+" else -1)
        else:
            try:
                a = int(r)
            except ValueError:
                print("?"); continue
        a = max(0, min(180, a))
        servo_write(s, a)

def run():
    try:
        cal = json.load(open("calib.json"))
    except Exception:
        cal = {}
    cal.setdefault("slot_angles", [10, 65, 120, 175])
    cal.setdefault("ramp_angles", [60, 90, 120])
    for label, name, key, idx in STEPS:
        cur = cal[key][idx] if idx is not None else cal.get(key, 0 if "closed" in key else 90)
        v = tune(label, name, cur)
        if v is None:
            print("Aborted, nothing saved."); return
        if idx is not None:
            cal[key][idx] = v
        else:
            cal[key] = v
    json.dump(cal, open("calib.json", "w"))
    print("Saved calib.json:", cal)

run()
