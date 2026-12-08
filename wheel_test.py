# wheel_test.py - run directly on the ESP32 from Thonny (F5). No MQTT/WiFi needed.
# Lift the robot's wheels off the ground first! Stop autobot.py first so it isn't holding the pins.
# Answer the prompts in Thonny's Shell. Copy the pins from autobot.py if you change them.

from machine import Pin, PWM
import time

L_IN1, L_IN2 = 12, 13        # keep in sync with autobot.py
R_IN1, R_IN2 = 14, 27
POWER, SECONDS = 0.5, 1.5

def make_pwm(pin):
    p = PWM(Pin(pin), freq=20000)
    p.duty_u16(0)
    return p

l1, l2 = make_pwm(L_IN1), make_pwm(L_IN2)
r1, r2 = make_pwm(R_IN1), make_pwm(R_IN2)

def set_motor(a, b, s):          # same logic as autobot.py: s > 0 = forward
    d = int(min(1.0, abs(s)) * 65535)
    a.duty_u16(d if s > 0 else 0)
    b.duty_u16(d if s < 0 else 0)

def stop():
    set_motor(l1, l2, 0); set_motor(r1, r2, 0)

def drive(l, r):
    set_motor(l1, l2, l); set_motor(r1, r2, r)
    time.sleep(SECONDS)
    stop()

def ask(question):
    while True:
        a = input(question + " [f=forward, b=backward, n=didn't move]: ").strip().lower()
        if a in ("f", "b", "n"):
            return a

try:
    input("Wheels off the ground? Press Enter to start...")

    print("\nTest 1: LEFT wheel only, forward")
    drive(POWER, 0);  left = ask("Which way did the LEFT wheel turn")
    time.sleep(0.5)

    print("\nTest 2: RIGHT wheel only, forward")
    drive(0, POWER);  right = ask("Which way did the RIGHT wheel turn")

    print("\n--- Result ---")
    for name, a, pins in (("LEFT", left, "L_IN1, L_IN2"), ("RIGHT", right, "R_IN1, R_IN2")):
        if a == "f":   print(name + ": OK")
        elif a == "b": print(name + ": REVERSED -> swap the two numbers in " + pins + " (here and in autobot.py)")
        else:          print(name + ": didn't move -> check wiring/pins/power (or raise POWER)")

    if left == "f" and right == "f":
        print("\nTest 3: spin clockwise (left forward, right backward) - robot should rotate to its right")
        drive(POWER, -POWER)
finally:
    stop()
