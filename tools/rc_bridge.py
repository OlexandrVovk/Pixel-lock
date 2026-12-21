#!/usr/bin/env python3
"""Transmitter bridge, runs on Windows: an EdgeTX radio (RadioMaster TX12) in USB joystick mode
-> RC channels over UDP -> tools/rc_relay.py in WSL -> ArduPilot SITL.

    python tools\\rc_bridge.py --calibrate   # once: learn which axis is which (interactive)
    python tools\\rc_bridge.py               # fly (while scripts/sim.sh runs in WSL)

Output channels, matching config/fpv_quad.parm:
    1 roll, 2 pitch (1000 = stick forward), 3 throttle, 4 yaw,
    5 arm switch (1000 disarmed / 2000 armed), 6 flight mode switch (1000 / 1500 / 2000)
Needs pygame (pip install pygame). Config: %USERPROFILE%\\.fpvsim\\rc_bridge.json.
"""
import argparse
import json
import os
import socket
import struct
import subprocess
import sys
import time

os.environ["PYGAME_HIDE_SUPPORT_PROMPT"] = "1"
# Keep reading the radio while another window (the FPV view) has the focus.
os.environ["SDL_JOYSTICK_ALLOW_BACKGROUND_EVENTS"] = "1"
import pygame  # noqa: E402

CONFIG = os.path.join(os.path.expanduser("~"), ".fpvsim", "rc_bridge.json")
MODES = ("STABILIZE", "ALT_HOLD", "ACRO")          # switch outputs 1000 / 1500 / 2000

# (name, prompt for 1000 us, prompt for 2000 us)
STICKS = (
    ("roll", "Roll stick fully LEFT", "Roll stick fully RIGHT"),
    ("pitch", "Pitch stick fully FORWARD (away from you)", "Pitch stick fully BACK (towards you)"),
    ("throttle", "Throttle stick fully DOWN", "Throttle stick fully UP"),
    ("yaw", "Yaw stick fully LEFT", "Yaw stick fully RIGHT"),
)
MIXER_HELP = """
  The radio does not send this switch over USB. In EdgeTX, open the model you fly with:
  MODEL -> MIXES, and add
      CH5: source SF   (arm switch)
      CH6: source SC   (flight mode switch)
  then run the calibration again."""


def open_joystick(index):
    pygame.init()
    pygame.joystick.init()
    if pygame.joystick.get_count() <= index:
        sys.exit("No joystick found. Connect the radio over USB and choose 'USB Joystick (HID)'.")
    js = pygame.joystick.Joystick(index)
    js.init()
    return js


def read_axes(js, seconds=0.25):
    """Average of all axes over a short window (steadier than one sample)."""
    acc, n, t_end = [0.0] * js.get_numaxes(), 0, time.time() + seconds
    while time.time() < t_end:
        pygame.event.pump()
        for a in range(len(acc)):
            acc[a] += js.get_axis(a)
        n += 1
        time.sleep(0.01)
    return [v / n for v in acc]


def ask(js, prompt):
    input("  %-48s then press Enter " % (prompt + ","))
    return read_axes(js)


def calibrate(js):
    print("Calibrating '%s' (%d axes). Hold each position and press Enter.\n"
          % (js.get_name(), js.get_numaxes()))
    cfg = {"joystick": js.get_name(), "sticks": {}, "switches": {}}
    used = set()
    for name, low, high in STICKS:
        a, b = ask(js, low), ask(js, high)
        diffs = [abs(x - y) for x, y in zip(a, b)]
        axis = max(range(len(diffs)), key=diffs.__getitem__)
        if diffs[axis] < 0.5:
            sys.exit("  No axis moved enough for %s; check the stick and try again." % name)
        if axis in used:
            print("  warning: axis %d is already used by another stick" % axis)
        used.add(axis)
        cfg["sticks"][name] = {"axis": axis, "at_1000": a[axis], "at_2000": b[axis]}
        print("    -> %s on axis %d (%+.2f .. %+.2f)\n" % (name, axis, a[axis], b[axis]))

    print("Arm switch (SF):")
    a, b = ask(js, "SF in the DISARMED position"), ask(js, "SF in the ARMED position")
    diffs = [abs(x - y) for x, y in zip(a, b)]
    axis = max(range(len(diffs)), key=diffs.__getitem__)
    if diffs[axis] < 0.5 or axis in used:
        print(MIXER_HELP)
        sys.exit(1)
    used.add(axis)
    cfg["switches"]["arm"] = {"axis": axis, "values": [a[axis], b[axis]], "pwm": [1000, 2000]}
    print("    -> arm on axis %d\n" % axis)

    print("Flight mode switch (SC):")
    readings = [ask(js, "SC in the position for %s" % m) for m in MODES]
    spread = [max(r[i] for r in readings) - min(r[i] for r in readings)
              for i in range(js.get_numaxes())]
    axis = max(range(len(spread)), key=spread.__getitem__)
    if spread[axis] < 0.5 or axis in used:
        print(MIXER_HELP)
        sys.exit(1)
    cfg["switches"]["mode"] = {"axis": axis, "values": [r[axis] for r in readings],
                               "pwm": [1000, 1500, 2000], "names": list(MODES)}
    print("    -> mode on axis %d\n" % axis)

    os.makedirs(os.path.dirname(CONFIG), exist_ok=True)
    with open(CONFIG, "w") as f:
        json.dump(cfg, f, indent=2)
    print("Saved", CONFIG)


def stick_pwm(axes, s):
    span = s["at_2000"] - s["at_1000"]
    t = (axes[s["axis"]] - s["at_1000"]) / span if span else 0.5
    return int(round(1000 + 1000 * min(1.0, max(0.0, t))))


def switch_pos(axes, sw):
    """Index of the calibrated position nearest to the current reading."""
    v = axes[sw["axis"]]
    return min(range(len(sw["values"])), key=lambda i: abs(v - sw["values"][i]))


def wsl_ip():
    out = subprocess.run(["wsl.exe", "hostname", "-I"], capture_output=True, text=True,
                         timeout=15).stdout.split()
    if not out:
        sys.exit("Could not get the WSL IP address (is WSL running?). Use --host.")
    return out[0]


def run(js, cfg, host, port, rate):
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sticks, arm, mode = cfg["sticks"], cfg["switches"]["arm"], cfg["switches"]["mode"]
    print("Sending to %s:%d at %d Hz. Ctrl+C to stop (the relay then goes to failsafe)." %
          (host, port, rate))
    period, next_t, last_print = 1.0 / rate, time.perf_counter(), 0.0
    while True:
        for ev in pygame.event.get():
            if ev.type == pygame.JOYDEVICEREMOVED:
                print("\nRadio disconnected; nothing is sent until it is back.")
                while pygame.joystick.get_count() == 0:
                    pygame.event.pump()
                    time.sleep(0.5)
                js = pygame.joystick.Joystick(0)
                js.init()
                print("Radio back.")
        axes = [js.get_axis(a) for a in range(js.get_numaxes())]
        ch = [1500] * 16
        ch[0] = stick_pwm(axes, sticks["roll"])
        ch[1] = stick_pwm(axes, sticks["pitch"])
        ch[2] = stick_pwm(axes, sticks["throttle"])
        ch[3] = stick_pwm(axes, sticks["yaw"])
        armed = switch_pos(axes, arm) == 1
        ch[4] = arm["pwm"][1] if armed else arm["pwm"][0]
        m = switch_pos(axes, mode)
        ch[5] = mode["pwm"][m]
        sock.sendto(struct.pack("<16H", *ch), (host, port))

        now = time.perf_counter()
        if now - last_print > 0.2:
            last_print = now
            sys.stdout.write("\r R %4d  P %4d  T %4d  Y %4d | %-8s | %-9s " % (
                ch[0], ch[1], ch[2], ch[3], "ARM" if armed else "disarm", mode["names"][m]))
            sys.stdout.flush()
        next_t += period
        time.sleep(max(0.0, next_t - time.perf_counter()))


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--calibrate", action="store_true", help="interactive axis calibration")
    ap.add_argument("--joystick", type=int, default=0, help="joystick index (default 0)")
    ap.add_argument("--host", help="WSL IP address (default: ask wsl.exe)")
    ap.add_argument("--port", type=int, default=5510)
    ap.add_argument("--rate", type=int, default=50, help="packets per second")
    args = ap.parse_args()

    js = open_joystick(args.joystick)
    if args.calibrate:
        calibrate(js)
        return
    if not os.path.exists(CONFIG):
        sys.exit("No calibration yet: run  python tools\\rc_bridge.py --calibrate")
    with open(CONFIG) as f:
        cfg = json.load(f)
    try:
        run(js, cfg, args.host or wsl_ip(), args.port, args.rate)
    except KeyboardInterrupt:
        print("\nStopped.")


if __name__ == "__main__":
    main()
