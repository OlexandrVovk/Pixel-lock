#!/usr/bin/env python3
"""Transmitter bridge, runs on Windows: an EdgeTX radio (RadioMaster TX12) in USB joystick mode
-> RC channels over UDP -> tools/rc_relay.py in WSL -> ArduPilot SITL.

    python tools\\rc_bridge.py --calibrate         # once: learn which axis is which (interactive)
    python tools\\rc_bridge.py --calibrate track   # add/redo only the tracking switch (SB)
    python tools\\rc_bridge.py --calibrate box     # add/redo only the capture box size slider
    python tools\\rc_bridge.py                     # fly (while scripts/sim.sh runs in WSL)

Output channels, matching config/fpv_quad.parm:
    1 roll, 2 pitch (1000 = stick forward), 3 throttle, 4 yaw,
    5 arm switch (1000 disarmed / 2000 armed), 6 flight mode switch (1000 / 1500 / 2000),
    7 target tracking switch SB (1000 off / 1500 aim / 2000 track; read by the FPV view, not by
      ArduPilot. A two-position calibration from before sends only 1000 / 2000.)
    11 capture box size slider (1000..2000, 0 when not calibrated; read by the FPV view only)

Over USB, EdgeTX sends channels 1-8 as analog axes and channels 9-32 only as on/off buttons.
Sticks, three-position switches and the slider therefore need channels 1-8; a two-position switch
(SF) works on a button channel too. The calibration finds each control on axes and buttons alike.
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
  The radio does not send this control over USB. In EdgeTX, open the model you fly with:
  MODEL -> MIXES, and give it a channel: SF (arm), SC (flight modes), SB (tracking), the
  capture box slider. Channels 1-8 are analog over USB, 9-32 are on/off buttons: SC, SB and
  the slider need 1-8, SF can go to 9 or higher. Then run the calibration again."""


def open_joystick(index):
    pygame.init()
    pygame.joystick.init()
    if pygame.joystick.get_count() <= index:
        sys.exit("No joystick found. Connect the radio over USB and choose 'USB Joystick (HID)'.")
    js = pygame.joystick.Joystick(index)
    js.init()
    return js


def inputs(js):
    """All inputs as one vector: the axes, then each button as -1 (released) / +1 (pressed).
    Indices below get_numaxes() are axes (channels 1-8), the rest buttons (channels 9-32)."""
    return ([js.get_axis(a) for a in range(js.get_numaxes())]
            + [1.0 if js.get_button(b) else -1.0 for b in range(js.get_numbuttons())])


def describe(js, index):
    n = js.get_numaxes()
    return "axis %d (CH%d)" % (index, index + 1) if index < n else "button %d (CH%d)" % (index - n, index - n + 9)


def read_inputs(js, seconds=0.25):
    """Average of all inputs over a short window (steadier than one sample)."""
    pygame.event.pump()
    acc, n, t_end = [0.0] * len(inputs(js)), 0, time.time() + seconds
    while time.time() < t_end:
        pygame.event.pump()
        for i, v in enumerate(inputs(js)):
            acc[i] += v
        n += 1
        time.sleep(0.01)
    return [v / n for v in acc]


def ask(js, prompt):
    input("  %-48s then press Enter " % (prompt + ","))
    return read_inputs(js)


def calibrate(js):
    print("Calibrating '%s' (%d axes, %d buttons). Hold each position and press Enter.\n"
          % (js.get_name(), js.get_numaxes(), js.get_numbuttons()))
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
        print("    -> %s on %s (%+.2f .. %+.2f)\n" % (name, describe(js, axis), a[axis], b[axis]))

    print("Arm switch (SF):")
    a, b = ask(js, "SF in the DISARMED position"), ask(js, "SF in the ARMED position")
    diffs = [abs(x - y) for x, y in zip(a, b)]
    axis = max(range(len(diffs)), key=diffs.__getitem__)
    if diffs[axis] < 0.5 or axis in used:
        print(MIXER_HELP)
        sys.exit(1)
    used.add(axis)
    cfg["switches"]["arm"] = {"axis": axis, "values": [a[axis], b[axis]], "pwm": [1000, 2000]}
    print("    -> arm on %s\n" % describe(js, axis))

    print("Flight mode switch (SC):")
    readings = [ask(js, "SC in the position for %s" % m) for m in MODES]
    spread = [max(r[i] for r in readings) - min(r[i] for r in readings)
              for i in range(len(readings[0]))]
    axis = max(range(len(spread)), key=spread.__getitem__)
    if spread[axis] < 0.5 or axis in used or axis >= js.get_numaxes():
        print(MIXER_HELP)
        sys.exit(1)
    cfg["switches"]["mode"] = {"axis": axis, "values": [r[axis] for r in readings],
                               "pwm": [1000, 1500, 2000], "names": list(MODES)}
    print("    -> mode on %s\n" % describe(js, axis))
    used.add(axis)

    calibrate_track(js, cfg, used)
    if "track" in cfg["switches"]:
        used.add(cfg["switches"]["track"]["axis"])
    calibrate_box(js, cfg, used)
    save(cfg)


TRACK_STAGES = ("OFF", "AIM", "TRACK")      # SB up / middle / down -> 1000 / 1500 / 2000


def calibrate_track(js, cfg, used):
    """Tracking switch SB, three positions: off / aim (capture box shown) / track.
    Optional: without it the bridge just sends 'off'."""
    print("Tracking switch (SB):")
    readings = [ask(js, "SB in the %s position" % name) for name in TRACK_STAGES]
    spread = [max(r[i] for r in readings) - min(r[i] for r in readings) for i in range(len(readings[0]))]
    axis = max(range(len(spread)), key=spread.__getitem__)
    if spread[axis] < 0.5 or axis in used or axis >= js.get_numaxes():
        print(MIXER_HELP)
        print("  (tracking switch skipped; everything else still works)")
        cfg["switches"].pop("track", None)
        return
    cfg["switches"]["track"] = {"axis": axis, "values": [r[axis] for r in readings],
                                "pwm": [1000, 1500, 2000], "names": list(TRACK_STAGES)}
    print("    -> track on %s\n" % describe(js, axis))


SLIDERS = (("box", "Capture box SIZE slider"),)


def calibrate_box(js, cfg, used):
    """One slider for the side of the square capture box (sent on channel 11). Optional."""
    print("Capture box size slider:")
    cfg["sliders"] = {}
    for key, label in SLIDERS:
        a, b = ask(js, label + " at MINIMUM"), ask(js, label + " at MAXIMUM")
        diffs = [abs(x - y) for x, y in zip(a, b)]
        axis = max(range(len(diffs)), key=diffs.__getitem__)
        if diffs[axis] < 0.3 or axis in used:
            print("  no free input moved; %s skipped" % label.lower())
            continue
        if axis >= js.get_numaxes():
            free = ["CH%d" % (a + 1) for a in range(js.get_numaxes()) if a not in used]
            print("  this slider is only seen as an on/off %s: over USB only channels 1-8 are\n"
                  "  analog. In the EdgeTX mixer move it to %s, then run\n"
                  "  python tools\\rc_bridge.py --calibrate box   (%s skipped)" % (
                      describe(js, axis),
                      "a free analog channel: " + ", ".join(free) if free
                      else "channels 1-8 (all taken: SF can move to CH9+, a button channel)",
                      label.lower()))
            continue
        used.add(axis)
        cfg["sliders"][key] = {"axis": axis, "at_1000": a[axis], "at_2000": b[axis]}
        print("    -> %s on %s\n" % (key, describe(js, axis)))


def save(cfg):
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
    track = cfg["switches"].get("track")
    sliders = cfg.get("sliders", {})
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
        axes = inputs(js)
        ch = [1500] * 16
        ch[0] = stick_pwm(axes, sticks["roll"])
        ch[1] = stick_pwm(axes, sticks["pitch"])
        ch[2] = stick_pwm(axes, sticks["throttle"])
        ch[3] = stick_pwm(axes, sticks["yaw"])
        armed = switch_pos(axes, arm) == 1
        ch[4] = arm["pwm"][1] if armed else arm["pwm"][0]
        m = switch_pos(axes, mode)
        ch[5] = mode["pwm"][m]
        stage = "-"
        if track is not None:
            k = switch_pos(axes, track)
            ch[6] = track["pwm"][k]
            stage = track.get("names", ("OFF", "TRACK"))[k]
        else:
            ch[6] = 1000
        # Capture box size slider; 0 = not calibrated, the FPV view then keeps its keyboard size.
        # ("box_w" is the width slider of an earlier two-slider calibration.)
        box = sliders.get("box") or sliders.get("box_w")
        ch[10] = stick_pwm(axes, box) if box else 0
        sock.sendto(struct.pack("<16H", *ch), (host, port))

        now = time.perf_counter()
        if now - last_print > 0.2:
            last_print = now
            sys.stdout.write("\r R %4d  P %4d  T %4d  Y %4d | %-8s | %-9s | %-5s | box %s " % (
                ch[0], ch[1], ch[2], ch[3], "ARM" if armed else "disarm", mode["names"][m],
                stage if track else "no SB", ch[10] if box else "-"))
            sys.stdout.flush()
        next_t += period
        time.sleep(max(0.0, next_t - time.perf_counter()))


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--calibrate", nargs="?", const="all", choices=("all", "track", "box"),
                    help="interactive calibration: all controls, only the tracking switch SB, "
                         "or only the capture box size slider")
    ap.add_argument("--joystick", type=int, default=0, help="joystick index (default 0)")
    ap.add_argument("--host", help="WSL IP address (default: ask wsl.exe)")
    ap.add_argument("--port", type=int, default=5510)
    ap.add_argument("--rate", type=int, default=50, help="packets per second")
    args = ap.parse_args()

    js = open_joystick(args.joystick)
    if args.calibrate == "all":
        calibrate(js)
        return
    if args.calibrate in ("track", "box"):
        if not os.path.exists(CONFIG):
            sys.exit("Run the full calibration first:  python tools\\rc_bridge.py --calibrate")
        with open(CONFIG) as f:
            cfg = json.load(f)
        used = {s["axis"] for s in cfg["sticks"].values()}
        used |= {cfg["switches"][k]["axis"] for k in ("arm", "mode")}
        if args.calibrate == "track":
            used |= {s["axis"] for s in cfg.get("sliders", {}).values()}
            calibrate_track(js, cfg, used)
        else:
            if "track" in cfg["switches"]:
                used.add(cfg["switches"]["track"]["axis"])
            calibrate_box(js, cfg, used)
        save(cfg)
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
