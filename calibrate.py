# Servo calibration - run from Thonny on the ESP32 (F5), use the Shell to answer prompts.
# Saves calib.json on the board; autobot.py loads it automatically at boot.
#
# At each prompt:  number = jump to that angle (0-180)
#                  +/-    = nudge by 5 degrees   (++ / -- = 1 degree)
#                  Enter  = save this angle and move on
#                  q      = quit without saving
#
# After calibrating you can run test drops (real marbles will drop!):  "1" = zone-style drop of bucket slot 1,
# "1 2" = 3x3-style drop of slot 1 with the arm aimed at column 2 (0 = left, 1 = center, 2 = right).

import json, time
from machine import Pin, PWM

BUCKET_PIN, ARM_PIN, GATE_PIN = 5, 18, 19   # keep in sync with autobot.py
MOTOR_PINS = (12, 13, 14, 27)               # drive motors (L_IN1, L_IN2, R_IN1, R_IN2 in autobot.py)

# Hold the drive-motor inputs LOW the whole time. If nothing drives these pins, they float (or keep the
# last PWM from a stopped autobot.py) and the H-bridge can spin the wheels. Same PWM setup as autobot.py.
motors = [PWM(Pin(p), freq=20000) for p in MOTOR_PINS]
for m in motors:
    m.duty_u16(0)

def servo_write(s, angle):
    angle = max(0, min(180, angle))
    us = 500 + (angle / 180.0) * 2000
    s.duty_u16(int(us / 20000 * 65535))

servos = {
    "bucket": PWM(Pin(BUCKET_PIN), freq=50),
    "arm": PWM(Pin(ARM_PIN), freq=50),
    "gate": PWM(Pin(GATE_PIN), freq=50),
}

# (label, servo, key in calib.json, index or None)
STEPS = [
    ("Bucket slot 0 (centered over hole)", "bucket", "slot_angles", 0),
    ("Bucket slot 1", "bucket", "slot_angles", 1),
    ("Bucket slot 2", "bucket", "slot_angles", 2),
    ("Bucket slot 3", "bucket", "slot_angles", 3),
    ("GATE closed (covers hole)", "gate", "gate_closed", None),
    ("GATE open (marble drops)", "gate", "gate_open", None),
    ("ARM left column (3x3 column 0)", "arm", "arm_left", None),
    ("ARM center column (3x3 column 1, also stowed position)", "arm", "arm_center", None),
    ("ARM right column (3x3 column 2)", "arm", "arm_right", None),
]

DEFAULTS = {"gate_closed": 0, "gate_open": 90, "arm_left": 50, "arm_center": 90, "arm_right": 130}

# Timings: keep in sync with autobot.py
SERVO_MS_PER_DEG, SERVO_BASE_MS = 4, 120     # bucket travel estimate
ARM_MS_PER_DEG, ARM_BASE_MS = 4, 120         # arm travel estimate
ARM_SETTLE_MS, ARM_HOLD_MS = 1200, 2000       # arm waits on the column before the gate opens / after it closes
GATE_OPEN_MS, GATE_CLOSE_MS = 1000, 300      # gate stays open / re-cover time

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

def load_cal():
    try:
        cal = json.load(open("calib.json"))
    except Exception:
        cal = {}
    cal.setdefault("slot_angles", [10, 65, 120, 175])
    return cal

def calibrate():
    cal = load_cal()
    for label, name, key, idx in STEPS:
        cur = cal[key][idx] if idx is not None else cal.get(key, DEFAULTS.get(key, 90))
        v = tune(label, name, cur)
        if v is None:
            print("Aborted, nothing saved."); return None
        if idx is not None:
            cal[key][idx] = v
        else:
            cal[key] = v
    json.dump(cal, open("calib.json", "w"))
    print("Saved calib.json:", cal)
    return cal

def test_drops(cal):
    """Run the same sequence autobot.py does: bucket -> (arm) -> gate open, wait, gate closed."""
    gate_closed = cal.get("gate_closed", DEFAULTS["gate_closed"])
    gate_open = cal.get("gate_open", DEFAULTS["gate_open"])
    arm_angles = (cal.get("arm_left", DEFAULTS["arm_left"]), cal.get("arm_center", DEFAULTS["arm_center"]),
                  cal.get("arm_right", DEFAULTS["arm_right"]))
    slots = cal["slot_angles"]
    bucket_at = arm_at = None            # unknown start -> assume a full sweep
    servo_write(servos["gate"], gate_closed)
    servo_write(servos["arm"], arm_angles[1]); arm_at = arm_angles[1]
    time.sleep_ms(500)
    print("\nTest drops - REAL marbles will drop. Enter 'slot' (0-3) or 'slot column' (column 0-2). Blank = done.")
    while True:
        r = input("drop > ").split()
        if not r:
            break
        try:
            slot = int(r[0]); col = int(r[1]) if len(r) > 1 else None
            assert 0 <= slot < len(slots) and (col is None or 0 <= col < 3)
        except Exception:
            print("? use e.g.  1   or   1 2"); continue
        t0 = time.ticks_ms()
        target = slots[slot]                                   # 1) bucket first, gate shut
        servo_write(servos["gate"], gate_closed)
        servo_write(servos["bucket"], target)
        time.sleep_ms(SERVO_BASE_MS + (180 if bucket_at is None else abs(target - bucket_at)) * SERVO_MS_PER_DEG)
        bucket_at = target
        print("  bucket on slot", slot)
        if col is not None:                                    # 2) arm aims the column (3x3 drops only)
            a = arm_angles[col]
            servo_write(servos["arm"], a)
            time.sleep_ms(ARM_BASE_MS + abs(a - arm_at) * ARM_MS_PER_DEG + ARM_SETTLE_MS)
            arm_at = a
            print("  arm on column", col)
        servo_write(servos["gate"], gate_open)                 # 3) gate opens, marble falls
        print("  gate OPEN for", GATE_OPEN_MS, "ms")
        time.sleep_ms(GATE_OPEN_MS)
        servo_write(servos["gate"], gate_closed)               # 4) gate closes
        time.sleep_ms(GATE_CLOSE_MS)
        if col is not None:                                    # stay on the column, then stow like the robot does
            print("  holding arm", ARM_HOLD_MS, "ms")
            time.sleep_ms(ARM_HOLD_MS)
            servo_write(servos["arm"], arm_angles[1]); time.sleep_ms(ARM_BASE_MS + abs(arm_angles[1] - arm_at) * ARM_MS_PER_DEG)
            arm_at = arm_angles[1]
        print("  done in %d ms" % time.ticks_diff(time.ticks_ms(), t0))

def run():
    mode = input("[c] calibrate  [t] test drops only  [b] both (default b) > ").strip().lower() or "b"
    cal = load_cal()
    if mode in ("c", "b"):
        cal = calibrate()
        if cal is None:
            return
    if mode in ("t", "b"):
        test_drops(cal)

run()
