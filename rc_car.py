# main.py - car: BLE drive + 4 servos
#
# Commands from the controller (one letter per line, each ending in "\n"):
#   drive:    F / B / L / R / S
#   servo 1:  U (turn one way) / D (turn the other way) / X (hold)     moves while held
#   servo 2:  O (open) / C (close)                                     gripper
#   servo 3:  < (pan left) / > (pan right) / = (hold)                  pan
#   servo 4:  V (drop one ball)                                        gate

import machine, time, bluetooth

try:
    _b = bluetooth.BLE()
    _b.active(False)
    time.sleep_ms(200)
    del _b
except OSError:
    machine.reset()


import gc
from machine import Pin, PWM
from BLE_CEEO import Yell
from micropython import const

CAR_NAME = "Car"
CMD_TIMEOUT_MS = const(400)        # stop if no command arrives for this long

# ---------------- drive motors ----------------
INV_L = -1                         # flip to 1 if that side runs backwards
INV_R = -1
DRIVE_SPEED = 1.0
TURN_SPEED = 1.0
LEFT_PINS = (12, 13)               # RoboESP32 motor port
RIGHT_PINS = (27, 14)              # RoboESP32 motor port

# ---------------- servo pins (CHANGE to match your wiring) ----------------
SERVO1_PIN = 4                     # continuous rotation
SERVO2_PIN = 5                     # gripper
SERVO3_PIN = 18                    # pan
SERVO4_PIN = 19                    # gate

# ---------------- servo 1: moves while a button is held (works like the pan servo) ----------------
SERVO1_START_DEG = 90
SERVO1_MIN_DEG = 0
SERVO1_MAX_DEG = 180
SERVO1_STEP_DEG = 1                # degrees per step while the button is held
SERVO1_STEP_MS = 20                # time between steps (speed = STEP_DEG / STEP_MS)
SERVO1_INVERT = False              # True swaps which button turns which way

# ---------------- servo 2: gripper (joystick click in drive mode) ----------------
SERVO2_CLOSED_DEG = 0
SERVO2_OPEN_DEG = 90

# ---------------- servo 3: pan (joystick left/right in drop mode) ----------------
SERVO3_CENTER_DEG = 90
SERVO3_MIN_DEG = 30
SERVO3_MAX_DEG = 150
SERVO3_STEP_DEG = 1                # degrees per step while the stick is held
SERVO3_STEP_MS = 20                # time between steps (speed = STEP_DEG / STEP_MS)
SERVO3_INVERT = False              # True swaps which way "left" pans

# ---------------- servo 4: gate, drops one ball (joystick click in drop mode) ----------------
SERVO4_CLOSED_DEG = 0
SERVO4_OPEN_DEG = 40
SERVO4_OPEN_MS = 100               # how long the gate stays open (adjust so only one ball drops)
SERVO4_COOLDOWN_MS = 500           # ignore new drop requests this long after a drop

# drive state flags (small ints, no strings)
STOP = const(0)
FWD = const(1)
BACK = const(2)
LEFT = const(3)
RIGHT = const(4)

DRIVE_NAMES = ("STOP", "FWD", "BACK", "LEFT", "RIGHT")

mode = STOP
servo1_cmd = 0                     # 1, -1, or 0
gripper_open = False
pan_cmd = 0                        # -1, 1, or 0
gate_req = False
last_cmd = 0


class Motor:
    def __init__(self, a, b, inv):
        self.a = PWM(Pin(a), freq=1000, duty_u16=0)
        self.b = PWM(Pin(b), freq=1000, duty_u16=0)
        self.inv = inv

    def set(self, speed):
        speed *= self.inv
        d = int(abs(speed) * 65535)
        if d > 65535:
            d = 65535
        if speed >= 0:
            self.a.duty_u16(d); self.b.duty_u16(0)
        else:
            self.a.duty_u16(0); self.b.duty_u16(d)


class Servo:
    def __init__(self, pin):
        self.pwm = PWM(Pin(pin), freq=50, duty_u16=0)

    def pulse_us(self, us):
        self.pwm.duty_u16(int(us / 20000 * 65535))

    def angle(self, deg):
        # 0.5 ms = 0 deg, 2.5 ms = 180 deg
        self.pulse_us(500 + (deg / 180) * 2000)

    def off(self):
        self.pwm.duty_u16(0)


left = Motor(LEFT_PINS[0], LEFT_PINS[1], INV_L)
right = Motor(RIGHT_PINS[0], RIGHT_PINS[1], INV_R)

servo1 = Servo(SERVO1_PIN)         # continuous rotation
servo2 = Servo(SERVO2_PIN)         # gripper
servo3 = Servo(SERVO3_PIN)         # pan
servo4 = Servo(SERVO4_PIN)         # gate


def drive(l, r):
    left.set(l); right.set(r)


def stop_all():
    drive(0, 0)


# start in a known state
servo1_deg = SERVO1_START_DEG
pan_deg = SERVO3_CENTER_DEG
servo1.angle(servo1_deg)
servo2.angle(SERVO2_CLOSED_DEG)
servo3.angle(pan_deg)
servo4.angle(SERVO4_CLOSED_DEG)
stop_all()
gate_active = False
gate_until = 0
gate_block_until = 0
last_pan_ms = 0
last_s1_ms = 0
gripper_applied = False
gc.collect()

# ---------------- BLE command intake ----------------
cmd_buf = b""


def on_rx(data):
    # runs in the BLE IRQ: set flags directly, no queue, no decode
    global cmd_buf, mode, servo1_cmd, gripper_open, pan_cmd, gate_req, last_cmd
    cmd_buf += data
    while b"\n" in cmd_buf:
        line, cmd_buf = cmd_buf.split(b"\n", 1)
        if line == b"F":
            mode = FWD
        elif line == b"B":
            mode = BACK
        elif line == b"L":
            mode = LEFT
        elif line == b"R":
            mode = RIGHT
        elif line == b"S":
            mode = STOP
        elif line == b"U":
            servo1_cmd = 1
        elif line == b"D":
            servo1_cmd = -1
        elif line == b"X":
            servo1_cmd = 0
        elif line == b"O":
            gripper_open = True
        elif line == b"C":
            gripper_open = False
        elif line == b"<":
            pan_cmd = -1
        elif line == b">":
            pan_cmd = 1
        elif line == b"=":
            pan_cmd = 0
        elif line == b"V":
            gate_req = True
        else:
            continue
        last_cmd = time.ticks_ms()
    if len(cmd_buf) > 32:      # drop garbage so the buffer can't grow
        cmd_buf = b""


p = Yell(CAR_NAME, interval_us=30000, verbose=False)
p.callback = on_rx

try:
    while True:
        print("Advertising as", CAR_NAME)
        p.connect_up()
        print("Controller connected")

        mode = STOP
        servo1_cmd = 0
        pan_cmd = 0
        gate_req = False
        cmd_buf = b""
        last_cmd = time.ticks_ms()
        last_printed = None

        while p.is_connected:
            now = time.ticks_ms()

            # ---- safety: controller went quiet -> stop ----
            if time.ticks_diff(now, last_cmd) > CMD_TIMEOUT_MS:
                mode = STOP
                servo1_cmd = 0
                pan_cmd = 0

            # ---- print what we're receiving (only when it changes) ----
            state = (mode, servo1_cmd, gripper_open, pan_cmd)
            if state != last_printed:
                last_printed = state
                print("RX drive:", DRIVE_NAMES[mode], "| servo1:", servo1_cmd,
                      "| gripper:", "OPEN" if gripper_open else "CLOSED", "| pan:", pan_cmd)

            # ---- drive motors ----
            if mode == FWD:
                drive(DRIVE_SPEED, DRIVE_SPEED)
            elif mode == BACK:
                drive(-DRIVE_SPEED, -DRIVE_SPEED)
            elif mode == LEFT:
                drive(-TURN_SPEED, TURN_SPEED)
            elif mode == RIGHT:
                drive(TURN_SPEED, -TURN_SPEED)
            else:
                drive(0, 0)

            # ---- servo 1: turns while a button is held, holds its angle when released ----
            if servo1_cmd != 0 and time.ticks_diff(now, last_s1_ms) >= SERVO1_STEP_MS:
                last_s1_ms = now
                step = servo1_cmd * SERVO1_STEP_DEG
                if SERVO1_INVERT:
                    step = -step
                servo1_deg += step
                if servo1_deg < SERVO1_MIN_DEG:
                    servo1_deg = SERVO1_MIN_DEG
                elif servo1_deg > SERVO1_MAX_DEG:
                    servo1_deg = SERVO1_MAX_DEG
                servo1.angle(servo1_deg)

            # ---- servo 2: gripper open/close ----
            if gripper_open != gripper_applied:
                gripper_applied = gripper_open
                servo2.angle(SERVO2_OPEN_DEG if gripper_open else SERVO2_CLOSED_DEG)

            # ---- servo 3: pan while the stick is held left/right ----
            if pan_cmd != 0 and time.ticks_diff(now, last_pan_ms) >= SERVO3_STEP_MS:
                last_pan_ms = now
                step = pan_cmd * SERVO3_STEP_DEG
                if SERVO3_INVERT:
                    step = -step
                pan_deg += step
                if pan_deg < SERVO3_MIN_DEG:
                    pan_deg = SERVO3_MIN_DEG
                elif pan_deg > SERVO3_MAX_DEG:
                    pan_deg = SERVO3_MAX_DEG
                servo3.angle(pan_deg)

            # ---- servo 4: gate opens briefly to drop one ball ----
            if gate_req:
                gate_req = False
                if not gate_active and time.ticks_diff(now, gate_block_until) >= 0:
                    servo4.angle(SERVO4_OPEN_DEG)
                    gate_until = time.ticks_add(now, SERVO4_OPEN_MS)
                    gate_active = True
                    print("RX drop")
            elif gate_active and time.ticks_diff(now, gate_until) >= 0:
                servo4.angle(SERVO4_CLOSED_DEG)
                gate_active = False
                gate_block_until = time.ticks_add(now, SERVO4_COOLDOWN_MS)

            time.sleep_ms(10)

        stop_all()
        servo4.angle(SERVO4_CLOSED_DEG)
        gate_active = False
        print("Controller lost, stopped. Re-advertising...")
except KeyboardInterrupt:
    pass
finally:
    stop_all()
