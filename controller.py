# Controller (joystick + 2 buttons + status lights)
#
# MODE 1 (drive, green):
#   joystick          = drive the car (hold to move)
#   two buttons       = servo 1 spins (CW button / CCW button, hold)
#   joystick click    = servo 2 gripper: one click opens, next click closes
# MODE 2 (drop, orange):
#   joystick left/right = servo 3 pans (forward/back does nothing, car stays still)
#   joystick click      = servo 4 gate drops one ball
# Press BOTH buttons at the same time to switch between modes.
#
# Messages to the car (one letter per line, each ending in "\n"):
#   drive F/B/L/R/S | servo1 U/D/X | gripper O/C | pan < > = | gate V

import bluetooth, gc, time
try:
    bluetooth.BLE().active(False)
except Exception:
    pass
time.sleep_ms(200)
gc.collect()

from BLE_CEEO import Listen
from machine import ADC, Pin
from neopixel import NeoPixel

CAR_NAME = "Car"        # must match the car's name

# ---------------- pins ----------------
BTN_CW_PIN = 25         # CHANGE to the pin your first button is on (servo 1 CW)
BTN_CCW_PIN = 26        # CHANGE to the pin your second button is on (servo 1 CCW)
NEOPIXEL_PIN = 15
NUM_PIXELS = 2
LED_BRIGHT = 30

# ---------------- modes and light colors ----------------
MODE_DRIVE = 1
MODE_DROP = 2
DRIVE_MODE_COLOR = (0, LED_BRIGHT, 0)                    # green
DROP_MODE_COLOR = (LED_BRIGHT, LED_BRIGHT // 3, 0)       # orange

np = NeoPixel(Pin(NEOPIXEL_PIN), NUM_PIXELS)


def set_leds(rgb):
    np.fill(rgb)
    np.write()


# ---------------- joystick ----------------
adc_x = ADC(Pin(32)); adc_x.atten(ADC.ATTN_11DB)
adc_y = ADC(Pin(33)); adc_y.atten(ADC.ATTN_11DB)

CENTER_X = 30850
CENTER_Y = 31250
DEADZONE = 10000
CLICK_PEAK = 57000      # pressing the stick saturates X; treat as STOP
STABLE_READS = 5        # state must hold ~50 ms (filters the blip when clicking)
HEARTBEAT_MS = 100      # resend the current state this often

cand, cand_count, state = "S", 0, "S"


def read_state():
    """Returns F / B / L / R / S based on where the stick is right now."""
    global cand, cand_count, state
    x = adc_x.read_u16()
    y = adc_y.read_u16()
    dx = x - CENTER_X
    dy = y - CENTER_Y

    if x >= CLICK_PEAK:
        raw = "S"
    elif abs(dx) > DEADZONE and abs(dx) >= abs(dy):
        raw = "F" if dx > 0 else "B"
    elif abs(dy) > DEADZONE:
        raw = "L" if dy > 0 else "R"
    else:
        raw = "S"

    # require a few consistent reads before changing state
    if raw == cand:
        cand_count += 1
    else:
        cand, cand_count = raw, 1
    if cand_count >= STABLE_READS or raw == "S":   # stopping is instant
        state = cand
    return state


# ---------------- joystick click ----------------
CLICK_READS = 3         # click must hold ~30 ms to count
click_count = 0


def read_click():
    """True while the stick is pressed in."""
    global click_count
    if adc_x.read_u16() >= CLICK_PEAK:
        click_count += 1
    else:
        click_count = 0
    return click_count >= CLICK_READS


# ---------------- the two buttons ----------------
# Buttons wired to GND, so pressed = 0 (internal pull-up).
btn_cw = Pin(BTN_CW_PIN, Pin.IN, Pin.PULL_UP)
btn_ccw = Pin(BTN_CCW_PIN, Pin.IN, Pin.PULL_UP)

b_cand, b_cand_count, b_state = "X", 0, "X"


def read_buttons():
    """Returns U (CW button), D (CCW button), B (both), or X (none)."""
    global b_cand, b_cand_count, b_state
    cw = btn_cw.value() == 0
    ccw = btn_ccw.value() == 0

    if cw and ccw:
        raw = "B"
    elif cw:
        raw = "U"
    elif ccw:
        raw = "D"
    else:
        raw = "X"

    if raw == b_cand:
        b_cand_count += 1
    else:
        b_cand, b_cand_count = raw, 1
    if b_cand_count >= STABLE_READS or raw == "X":   # release is instant
        b_state = b_cand
    return b_state


# ---------------- BLE ----------------
rx_buf = b""
finished = False


def on_rx(data):
    global rx_buf, finished
    rx_buf += data
    while b"\n" in rx_buf:
        line, rx_buf = rx_buf.split(b"\n", 1)
        if line.decode() == "FINISH":
            finished = True


p = None
try:
    p = Listen(CAR_NAME, verbose=False)
    p.callback = on_rx
    print("Looking for", CAR_NAME, "...")
    if p.connect_up():
        print("Connected! Mode 1 (drive). Press both buttons to switch modes.")
        control_mode = MODE_DRIVE
        set_leds(DRIVE_MODE_COLOR)

        gripper_open = False
        last_click = False
        last_buttons = "X"
        buttons_locked = False      # after a mode switch, wait for both buttons to be released
        last_msg = None
        last_send_ms = 0

        while p.is_connected:
            now = time.ticks_ms()
            stick = read_state()
            buttons = read_buttons()
            click = read_click()

            # ---- both buttons together = switch mode ----
            if buttons == "B" and last_buttons != "B":
                if control_mode == MODE_DRIVE:
                    control_mode = MODE_DROP
                    set_leds(DROP_MODE_COLOR)
                    print("Mode 2: drop")
                else:
                    control_mode = MODE_DRIVE
                    set_leds(DRIVE_MODE_COLOR)
                    print("Mode 1: drive")
                buttons_locked = True
            last_buttons = buttons
            if buttons == "X":
                buttons_locked = False

            # ---- joystick click (once per press) ----
            if click and not last_click:
                if control_mode == MODE_DRIVE:
                    gripper_open = not gripper_open
                    print("Gripper:", "OPEN" if gripper_open else "CLOSED")
                else:
                    p.send("V\n")
                    print("Drop!")
            last_click = click

            # ---- work out what to send for the current mode ----
            if control_mode == MODE_DRIVE:
                drive_cmd = stick
                servo1_cmd = "X" if buttons_locked or buttons == "B" else buttons
                pan_cmd = "="
            else:
                drive_cmd = "S"                      # car stays still in drop mode
                servo1_cmd = "X"
                pan_cmd = "<" if stick == "L" else (">" if stick == "R" else "=")
            gripper_cmd = "O" if gripper_open else "C"

            msg = drive_cmd + "\n" + servo1_cmd + "\n" + gripper_cmd + "\n" + pan_cmd + "\n"
            if msg != last_msg or time.ticks_diff(now, last_send_ms) >= HEARTBEAT_MS:
                p.send(msg)
                if msg != last_msg:
                    print("Sent:", drive_cmd, servo1_cmd, gripper_cmd, pan_cmd)
                last_msg = msg
                last_send_ms = now

            if finished:
                finished = False

            time.sleep_ms(10)
    print("Lost connection")
finally:
    set_leds((0, 0, 0))
    if p:
        p.disconnect()
        try:
            p._ble.active(False)
        except Exception:
            pass