#!/usr/bin/env python3
"""Closed-loop evaluation of the pursuit autopilot on the fly-through ring (run inside WSL,
against a simulation started by scripts/guide_eval.sh, which does that for you).

The script plays the pilot: take off in GUIDED, fly to a start point, dive at the ring with the
nose pitched so that the OSD crosshair sits on it (the camera looks 30 deg above the nose, so a
pilot flying at the ring has the nose ~30 deg down), then flip SB (RC channel 7) to TRACK and let go.
From there the autopilot flies; the script only records and scores:

  * through: the quad crossed the ring's plane (east = the ring's axis) inside the ring's inner
    radius minus the quad's own half width;
  * miss: distance of that crossing from the ring's centre.

Two sources for the target's position in the image:
  --source gt       the exact projection of the ring (geometry from the simulator, perfect tracker):
                    scores the guidance and the autopilot layer alone. Needs no camera.
  --event NAME      instead of scoring the pass, test a hand-over (gt source): sb_off (SB leaves
                    TRACK), sticks (the pilot moves the roll stick), lost (the target vanishes for good: the
                    quad flies straight on, still in the autopilot's mode after 3 s, and is handed
                    back after the lost timeout, 5 s),
                    mode (something else, a failsafe or the mode switch, changes the mode: the
                    autopilot must let go and not fight it), ground (SB to TRACK on the ground:
                    must be refused). Each must end with the vehicle back in the mode the mode
                    switch selects (ALT_HOLD here), or untouched when ArduPilot decided.
  --entry MODE      how the pilot flies the dive before flipping SB: nogps (GUIDED_NOGPS attitude
                    commands, so the vehicle is already in the autopilot's mode) or althold (a
                    manual mode: the pitch stick holds the dive, then SB takes it over: the entry
                    a real pilot has, and where the vehicle used to level itself)
  --release         with --entry althold: the pilot lets go of the pitch stick 0.3 s after the
                    autopilot has taken over (it springs back to centre; must not count as a
                    takeover). Letting go *before* it takes over would level a self-levelling mode
                    such as ALT_HOLD by itself; in ACRO a released stick keeps the attitude.
  --repeat          (tracker source) after the pass: SB out of TRACK and back in the same session;
                    the second capture must engage too
  --blind SEC       (gt source) the tracker reports no box for SEC seconds, 2 s after the autopilot
                    engaged: it must fly straight on and pick the ring up again by itself
  --source tracker  the real FPV view (tools/fpv_view.py) as a subprocess: camera, OSD crosshair
                    capture, the Vit+CSRT tracker and everything else a user flies with.
"""
import argparse
import json
import math
import os
import subprocess
import sys
import threading
import time
from collections import deque

from pymavlink import mavutil

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from guidance import Camera, Config, Measurement, los_to_pixel, wrap_pi  # noqa: E402
from make_world import RING  # noqa: E402

D = math.radians
RING_E, RING_N, RING_ALT, RING_RI, RING_R, _ = RING[0], RING[1], RING[2], RING[3], RING[4], RING[5]
RING_OUTER_D = 2 * (RING_RI + 2 * RING_R)         # the box around the whole ring
QUAD_HALF = 0.2                                   # frame + props, m
FW, FH = 640, 480
CAM = Camera()
SB_OFF, SB_TRACK = 1000, 2000
HOVER = 0.125                                     # MOT_THST_HOVER (config/fpv_quad.parm): the thrust that hovers


def log(msg):
    print("%s  %s" % (time.strftime("%H:%M:%S"), msg), flush=True)


class Pilot:
    """MAVLink link on :14551 (one of MAVProxy's --out ports): flying, RC overrides, recording."""

    def __init__(self):
        self.m = mavutil.mavlink_connection("udpin:127.0.0.1:14551")
        self.m.wait_heartbeat(timeout=120)
        self.sys, self.comp = self.m.target_system, self.m.target_component
        self.mav = mavutil.mavlink
        self.rc = {"sb": SB_OFF, "thr": 0, "roll": 1500, "pitch": 1500}   # thr 0: not overridden (arming refuses mid throttle)
        self.att_log = deque(maxlen=4000)   # (time, roll, pitch, yaw, speed)
        self.modes = []                 # (time, mode name) on every change
        self.pos = None                 # (t, N, E, D, vN, vE, vD)
        self.att = None                 # (t, roll, pitch, yaw)
        self.track = []                 # positions since the SB flip
        self.recording = False
        self.att_count = 0
        self.att_t0 = None
        for mid, hz in ((self.mav.MAVLINK_MSG_ID_ATTITUDE, 50), (self.mav.MAVLINK_MSG_ID_LOCAL_POSITION_NED, 20)):
            self.m.mav.command_long_send(self.sys, self.comp, self.mav.MAV_CMD_SET_MESSAGE_INTERVAL, 0,
                                         mid, 1e6 / hz, 0, 0, 0, 0, 0)
        threading.Thread(target=self._override, daemon=True).start()

    def _override(self):
        """The 'transmitter': sticks centred, mid throttle once armed (ALT_HOLD hovers there), mid
        mode switch (ALT_HOLD, where the autopilot hands over to), SB as set. Channel 5 (arm) is
        left alone."""
        while True:
            self.m.mav.rc_channels_override_send(self.sys, self.comp, self.rc["roll"], self.rc["pitch"], self.rc["thr"], 1500, 0, 1500,
                                                 self.rc["sb"], 0)
            time.sleep(0.1)

    def pump(self, sec):
        t_end = time.time() + sec
        while time.time() < t_end:
            msg = self.m.recv_match(blocking=True, timeout=0.05)
            if msg is None:
                continue
            t, now = msg.get_type(), time.time()
            if t == "LOCAL_POSITION_NED":
                self.pos = (now, msg.x, msg.y, msg.z, msg.vx, msg.vy, msg.vz)
                if self.recording:
                    self.track.append(self.pos)
            elif t == "ATTITUDE":
                self.att = (now, msg.roll, msg.pitch, msg.yaw)
                self.att_log.append((now, msg.roll, msg.pitch, msg.yaw, math.hypot(*self.pos[4:6]) if self.pos else 0.0))
                self.att_count += 1
                self.att_t0 = self.att_t0 or now
            elif t == "HEARTBEAT" and msg.type != self.mav.MAV_TYPE_GCS:
                name = mavutil.mode_string_v10(msg)
                if not self.modes or self.modes[-1][1] != name:
                    self.modes.append((now, name))
            elif t == "STATUSTEXT":
                log("AP: " + msg.text)

    def mode(self):
        hb = self.m.messages.get("HEARTBEAT")
        return mavutil.mode_string_v10(hb) if hb else "?"

    def armed(self):
        hb = self.m.messages.get("HEARTBEAT")
        return bool(hb and hb.base_mode & self.mav.MAV_MODE_FLAG_SAFETY_ARMED)

    def set_mode(self, number):
        self.m.mav.command_long_send(self.sys, self.comp, self.mav.MAV_CMD_DO_SET_MODE, 0,
                                     self.mav.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, number, 0, 0, 0, 0, 0)

    def alt(self):
        return -self.pos[3] if self.pos else float("nan")

    def goto(self, n, e, alt, yaw):
        """GUIDED position target (NED) with a heading."""
        self.m.mav.set_position_target_local_ned_send(
            0, self.sys, self.comp, self.mav.MAV_FRAME_LOCAL_NED, 0b0000101111111000,
            n, e, -alt, 0, 0, 0, 0, 0, 0, yaw, 0)

    def hold_thrust(self):
        """Thrust that holds altitude in GUIDED_NOGPS (GUID_OPTIONS bit 3: thrust, not a climb rate):
        the hover thrust, corrected by the vertical speed."""
        vd = self.pos[6] if self.pos else 0.0
        return max(0.5 * HOVER, min(2.5 * HOVER, HOVER * (1.0 + 0.25 * vd)))

    def attitude_target(self, roll, pitch, yaw, thrust=None):
        from guidance import euler_to_quat
        self.m.mav.set_attitude_target_send(0, self.sys, self.comp, 0b00000111, list(euler_to_quat(roll, pitch, yaw)),
                                            0, 0, 0, self.hold_thrust() if thrust is None else thrust)

    def ring_los(self):
        """Azimuth, elevation and distance of the ring's centre from the quad now (NED)."""
        _, n, e, d = self.pos[:4]
        dn, de, dd = RING_N - n, RING_E - e, -RING_ALT - d
        return math.atan2(de, dn), math.atan2(-dd, math.hypot(dn, de)), math.sqrt(dn * dn + de * de + dd * dd)


class GtSource:
    """The ring as a perfect tracker would report it: its exact projection into the image."""

    def __init__(self, pilot, tel):
        self.pilot, self.tel = pilot, tel
        self.t = None
        self.meas = None
        self.blind = False              # the target vanishes (a --event lost test)

    def active(self):
        return True

    def measurement(self):
        now = time.time()
        if self.blind or self.pilot.pos is None or self.pilot.att is None:
            return None
        if self.meas is not None and now - self.t < 1 / 30.0:
            return self.meas                                  # 30 Hz, like the real tracker
        att = self.tel.attitude_now()
        if att is None:
            return None
        az, el, dist = self.pilot.ring_los()
        px = los_to_pixel(az, el, FW, FH, att, CAM)
        if px is None:
            self.meas = None
            return None
        size = CAM.focal(FW) * RING_OUTER_D / dist
        self.t = now
        inside = 0 <= px[0] < FW and 0 <= px[1] < FH
        self.meas = Measurement(now, px[0], px[1], size, size, FW, FH, inside)
        return self.meas


def entry_attitude(p, csv, t_sb):
    """How much the attitude moved in the first seconds after the autopilot took over (the
    complaint: the quad levelled itself): pitch at the moment of the switch and the largest
    deviation from it within 0.5 / 1 / 3 s, from the ATTITUDE stream."""
    if t_sb is None or not os.path.exists(csv):
        return {}
    try:
        lines = open(csv).read().splitlines()
        t0 = float(lines[1].split(",")[0])
    except (IndexError, ValueError):
        return {}
    log_ = list(p.att_log)
    before = [a for a in log_ if a[0] <= t0]
    if not before:
        return {}
    pitch0, roll0, speed0 = before[-1][2], before[-1][1], before[-1][4]
    out = {"engage_pitch_deg": round(math.degrees(pitch0), 1), "engage_speed_mps": round(speed0, 1),
           "engage_t_after_sb_s": round(t0 - t_sb, 2)}
    try:                                              # the sideways part of the velocity at the first command
        import csv as _csv
        r0 = next(_csv.DictReader(open(csv)))
        yaw, vn, ve = math.radians(float(r0["yaw_deg"])), float(r0["vn"]), float(r0["ve"])
        out["engage_sideslip_mps"] = round(-vn * math.sin(yaw) + ve * math.cos(yaw), 1)
    except (StopIteration, KeyError, ValueError):
        pass
    for w in (0.5, 1.0, 3.0):
        seg = [a for a in log_ if t0 <= a[0] <= t0 + w]
        if seg:
            out["pitch_dev_%gs_deg" % w] = round(max(abs(math.degrees(a[2] - pitch0)) for a in seg), 1)
            out["roll_dev_%gs_deg" % w] = round(max(abs(math.degrees(a[1] - roll0)) for a in seg), 1)
    return out


def score(track):
    """Plane crossing: first sample at E >= the ring's, interpolated from the one before."""
    for a, b in zip(track, track[1:]):
        if a[2] < RING_E <= b[2]:
            k = (RING_E - a[2]) / (b[2] - a[2])
            n, alt = a[1] + k * (b[1] - a[1]), -(a[3] + k * (b[3] - a[3]))
            miss = math.hypot(n - RING_N, alt - RING_ALT)
            return {"crossed": True, "miss_m": miss, "n_m": n - RING_N, "alt_m": alt - RING_ALT,
                    "through": miss < RING_RI - QUAD_HALF,
                    "speed_mps": math.hypot(b[4], b[5], b[6])}
    return {"crossed": False, "through": False, "miss_m": None}


def ground_test(p):
    """SB to TRACK while armed on the ground: the autopilot layer must refuse, and leave the mode alone."""
    from autoflight import AutoFlight
    from fpv_view import Telemetry
    tel = Telemetry("udpin:127.0.0.1:14552")
    tel.start()
    auto = AutoFlight(tel, GtSource(p, tel), CAM, Config(), log_path=None)
    auto.start()
    t0 = time.time()
    while time.time() - t0 < 30 and not (tel.vehicle and tel.params.get("FLTMODE_CH") is not None):
        p.pump(0.3)
    p.pump(1)
    mode0 = p.mode()
    p.rc["sb"] = SB_TRACK
    p.pump(3)
    msg = auto.snapshot()["message"]
    ok = (msg or "").endswith("ON GROUND") and not auto.engaged and p.mode() == mode0
    log("RESULT %s: message %r, engaged %s, mode %s -> %s" % ("PASS" if ok else "FAIL", msg, auto.engaged, mode0, p.mode()))
    p.rc["sb"] = SB_OFF
    p.m.mav.command_long_send(p.sys, p.comp, p.mav.MAV_CMD_COMPONENT_ARM_DISARM, 0, 0, 0, 0, 0, 0, 0, 0)
    p.pump(2)
    sys.exit(0 if ok else 1)


def event_test(p, args, auto, src):
    """3 s of pursuit, then the event; the vehicle must be handed back to the mode switch's mode."""
    p.pump(3.0)
    pos0 = p.pos
    t_ev = time.time()
    log("EVENT %s (autopilot engaged: %s, mode %s, %.1f m from the ring)" % (
        args.event, auto.engaged, p.mode(), math.hypot(RING_E - p.pos[2], RING_N - p.pos[1])))
    if args.event == "sb_off":
        p.rc["sb"] = SB_OFF
    elif args.event == "sticks":
        p.rc["roll"] = 1700
    elif args.event == "lost":
        src.blind = True
    elif args.event == "mode":
        p.set_mode(5)                                     # LOITER
    if args.event == "lost":
        p.pump(3.0)
        still = auto.engaged and not [m for t, m in p.modes if t > t_ev]
        snap = auto.snapshot()
        log("3 s without a box: still engaged and in %s: %s, state %s, speed %.1f m/s, pitch %.1f deg" % (
            p.mode(), still, snap["state"], math.hypot(*p.pos[4:6]), math.degrees(p.att[2])))
        if not still:
            log("RESULT FAIL: the autopilot gave up before its lost timeout")
            sys.exit(1)
        p.pump(4.0)
    else:
        p.pump(4.0)
    after = [m for t, m in p.modes if t > t_ev]
    msg = auto.snapshot()["message"]
    want = ["LOITER"] if args.event == "mode" else ["ALT_HOLD"]
    ok = (not auto.engaged) and after[:1] == want and len(after) == 1
    log("RESULT %s: %s -> modes after the event %s, message %r, engaged %s" % (
        "PASS" if ok else "FAIL", args.event, after, msg, auto.engaged))
    p.rc["sb"], p.rc["roll"] = SB_OFF, 1500
    p.set_mode(9)
    p.pump(8)
    sys.exit(0 if ok else 1)


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--source", choices=("gt", "tracker"), default="gt")
    ap.add_argument("--start-e", type=float, default=-40.0, help="start point, m east of the pad")
    ap.add_argument("--start-n", type=float, default=0.0, help="start point, m north of the pad")
    ap.add_argument("--start-alt", type=float, default=6.0)
    ap.add_argument("--box", type=int, default=24, help="tracker capture box, px")
    ap.add_argument("--speed", type=float, default=8.0, help="autopilot top speed, m/s")
    ap.add_argument("--known-size", type=int, default=1, help="tell the autopilot the ring's size (range)")
    ap.add_argument("--out", default=os.path.expanduser("~/.fpvsim/guide_eval"))
    ap.add_argument("--entry", choices=("nogps", "althold"), default="nogps")
    ap.add_argument("--release", action="store_true")
    ap.add_argument("--repeat", action="store_true")
    ap.add_argument("--blind", type=float, default=0.0)
    ap.add_argument("--roll-stick", type=int, default=1500, metavar="US",
                    help="with --entry althold: hold the roll stick at this PWM during the dive, so the "
                         "quad is sliding sideways when SB is flipped (e.g. 1600)")
    ap.add_argument("--aim-px", type=float, default=5.0, metavar="PX",
                    help="how far from the crosshair the ring may be when the pilot flips SB")
    ap.add_argument("--trigger-speed", type=float, default=11.0, metavar="MPS",
                    help="the pilot flips SB once aimed and faster than this")
    ap.add_argument("--param", action="append", default=[], metavar="NAME=VALUE",
                    help="set an ArduPilot parameter after arming (e.g. WP_SPD_DN=12), repeatable")
    ap.add_argument("--event", choices=("none", "sb_off", "sticks", "lost", "mode", "ground"), default="none")
    ap.add_argument("--name", default="run")
    ap.add_argument("--timeout", type=float, default=60.0, help="seconds from SB to give up")
    args = ap.parse_args()
    os.makedirs(args.out, exist_ok=True)
    csv = os.path.join(args.out, args.name + ".csv")

    p = Pilot()
    log("link up, mode %s" % p.mode())
    t0, last = time.time(), 0.0
    while time.time() - t0 < 90:                      # ready to arm
        p.pump(0.5)
        if time.time() - last > 10:
            last = time.time()
            ss, gps = p.m.messages.get("SYS_STATUS"), p.m.messages.get("GPS_RAW_INT")
            log("waiting to be ready: sys_status=%s gps_fix=%s" % (bool(ss), gps.fix_type if gps else None))
        ss, gps = p.m.messages.get("SYS_STATUS"), p.m.messages.get("GPS_RAW_INT")
        if ss and gps and gps.fix_type >= 3 and ss.onboard_control_sensors_health & p.mav.MAV_SYS_STATUS_PREARM_CHECK:
            break
    p.pump(1)
    p.set_mode(4)                                     # GUIDED
    p.pump(1)
    for attempt in range(8):
        p.m.arducopter_arm()
        p.pump(2)
        if p.armed():
            break
    if not p.armed():
        log("could not arm (mode %s, health %s)" % (p.mode(), p.m.messages.get("SYS_STATUS")))
        sys.exit(2)
    p.rc["thr"] = 1500
    log("armed, mode %s" % p.mode())
    for kv in args.param:
        name, value = kv.split("=")
        p.m.mav.param_set_send(p.sys, p.comp, name.encode(), float(value), p.mav.MAV_PARAM_TYPE_REAL32)
        p.pump(0.5)
        log("param %s = %s" % (name, value))
    if args.event == "ground":
        return ground_test(p)
    p.m.mav.command_long_send(p.sys, p.comp, p.mav.MAV_CMD_NAV_TAKEOFF, 0, 0, 0, 0, 0, 0, 0, args.start_alt)
    t0 = time.time()
    while time.time() - t0 < 25 and not (p.pos and p.alt() > args.start_alt - 0.5):
        p.pump(0.2)
    az0 = math.atan2(RING_E - args.start_e, RING_N - args.start_n)
    log("at %.1f m, going to (N %.0f, E %.0f) facing the ring" % (p.alt(), args.start_n, args.start_e))
    t0 = time.time()
    while time.time() - t0 < 40:
        p.goto(args.start_n, args.start_e, args.start_alt, az0)
        p.pump(0.25)
        if p.pos and math.hypot(p.pos[1] - args.start_n, p.pos[2] - args.start_e) < 1.0 \
                and math.hypot(*p.pos[4:6]) < 0.4 and abs(p.alt() - args.start_alt) < 0.7:
            break
    p.pump(1.5)
    log("start point reached: N %.1f E %.1f alt %.1f, ATTITUDE %.0f Hz" % (
        p.pos[1], p.pos[2], p.alt(), p.att_count / max(1e-3, time.time() - p.att_t0)))

    tel = auto = viewer = src = None
    cfg = Config(v_max=args.speed, target_width=RING_OUTER_D if args.known_size else None)
    if args.source == "gt":
        cfg.cam_latency = 0.0
        from autoflight import AutoFlight
        from fpv_view import Telemetry
        tel = Telemetry("udpin:127.0.0.1:14552")
        tel.start()
        src = GtSource(p, tel)
        auto = AutoFlight(tel, src, CAM, cfg, log_path=csv)
        auto.start()
        t0 = time.time()
        while time.time() - t0 < 30 and not (tel.vehicle and len(tel.rcmap_got) >= len(tel.PARAMS)):
            p.pump(0.3)
        log("autopilot layer up (params %d/%d)" % (len(tel.rcmap_got), len(tel.PARAMS)))
    else:
        viewer = subprocess.Popen(
            [sys.executable, os.path.join(HERE, "fpv_view.py"), "--target-size", str(RING_OUTER_D if args.known_size else 0),
             "--auto-speed", str(args.speed), "--track-box", str(args.box), "--auto-log", csv,
             "--snapshot", os.path.join(args.out, args.name + "_%03d.png"), "--snapshot-every", "1",
             "--exit-after", str(args.timeout + 80)],
            stdout=open(os.path.join(args.out, args.name + "_viewer.log"), "w"), stderr=subprocess.STDOUT)
        p.pump(8)                                         # the view comes up, gets its parameters

    # The dive. Pilot: nose pitched so the crosshair (30 deg above the nose) is on the ring.
    manual = args.entry == "althold"
    if manual:
        p.rc["roll"] = args.roll_stick
    p.set_mode(2 if manual else 20)                       # ALT_HOLD (sticks hold the dive) / GUIDED_NOGPS
    p.pump(0.5)
    log("mode %s: diving at the ring" % p.mode())
    t_dive = time.time()
    triggered, px = False, None
    t_sb = None
    stick = 1500.0

    def pilot(az, el):
        nonlocal stick
        want = max(D(-60), min(D(-5), el - CAM.tilt))
        if manual:                                        # pitch stick: ~500 us = ATC_ANGLE_MAX (60 deg)
            stick = max(1000.0, min(1500.0, 1500 + want / D(60) * 500 + 4.0 * (want - p.att[2]) / D(1)))
            p.rc["pitch"] = int(stick)
        else:
            p.attitude_target(0.0, want, az)

    while time.time() - t_dive < 40:
        az, el, dist = p.ring_los()
        speed = math.hypot(*p.pos[4:6])
        if not triggered:
            pilot(az, el)
            px = los_to_pixel(az, el, FW, FH, (p.att[1], p.att[2], p.att[3]), CAM)
            aimed = px is not None and abs(px[0] - FW / 2) < args.aim_px and abs(px[1] - FH / 2) < args.aim_px
            if int(time.time() - t_dive) != getattr(pilot, "last_dbg", -1):
                pilot.last_dbg = int(time.time() - t_dive)
                log("dive: %.0f m out, alt %.1f, %.1f m/s, pitch %.0f deg, ring at pixel %s" % (
                    dist, p.alt(), speed, math.degrees(p.att[2]), "(%.0f, %.0f)" % px if px else None))
            if speed > args.trigger_speed and aimed and dist < 90:
                log("aimed at %.0f m, %.1f m/s, pitch %.1f deg, ring box %.0f px: SB -> TRACK" % (
                    dist, speed, math.degrees(p.att[2]), CAM.focal(FW) * RING_OUTER_D / dist))
                p.rc["sb"], triggered, t_sb = SB_TRACK, True, time.time()
                p.recording = True
        else:
            # keep the pilot's command flowing until the autopilot has taken over
            engaged = (auto.engaged and auto.confirmed) if auto else (os.path.exists(csv) and os.path.getsize(csv) > 400)
            if auto and manual:
                engaged = auto.engaged
            if not engaged and time.time() - t_sb < 3.0:
                pilot(az, el)
            elif engaged:
                if manual and args.release:
                    p.pump(0.3)
                    p.rc["pitch"] = 1500                  # the pilot lets go of the stick
                break
        p.pump(0.02)
    if not triggered:
        log("never aimed at the ring within the dive: %s" % (px,))
    else:
        log("autopilot engaged after %.2f s" % (time.time() - t_sb))
        if args.event != "none":
            return event_test(p, args, auto, src)
        if args.blind and src is not None:
            p.pump(2.0)
            src.blind = True
            log("tracker blind for %.1f s (%.0f m from the ring, state %s)" % (
                args.blind, math.hypot(RING_E - p.pos[2], RING_N - p.pos[1]), auto.snapshot()["state"]))
            p.pump(args.blind)
            seen = auto.snapshot()["state"]
            src.blind = False
            p.pump(1.0)
            log("box back: state %s -> %s, engaged %s" % (seen, auto.snapshot()["state"], auto.engaged))
        t_end = time.time() + args.timeout
        done_at = None
        while time.time() < t_end:
            p.pump(0.25)
            e = p.pos[2]
            alive = (auto.engaged if auto else True)
            if auto and not alive and done_at is None:
                done_at = time.time()
            if e > RING_E + 25 or (done_at and time.time() - done_at > 6):
                break
            if auto is None and e > RING_E + 12:
                break
        p.pump(2)

    p.rc["sb"] = SB_OFF
    p.pump(1)
    again = None
    if args.repeat and viewer:
        vlog = os.path.join(args.out, args.name + "_viewer.log")
        n0 = len(open(vlog).read().splitlines())
        p.pump(1.5)
        p.rc["sb"] = SB_TRACK                             # second capture, whatever is at the crosshair
        p.pump(4)
        lines = [l for l in open(vlog).read().splitlines()[n0:] if l.startswith("autoflight:")]
        again = lines
        log("second SB -> TRACK: %s" % (lines,))
        p.rc["sb"] = SB_OFF
        p.pump(1)
    result = score(p.track)
    if again is not None:
        result["second_capture"] = again
    result.update(name=args.name, source=args.source, entry=args.entry, release=args.release, triggered=triggered,
                  start=[args.start_n, args.start_e, args.start_alt])
    result.update(entry_attitude(p, csv, t_sb))
    if p.track:
        import statistics
        dts = [b[0] - a[0] for a, b in zip(p.track, p.track[1:]) if b[0] > a[0]]
        result["pos_hz"] = round(1 / statistics.median(dts), 1) if dts else None
    result["attitude_hz"] = round(p.att_count / max(1e-3, time.time() - p.att_t0), 1)
    json.dump(result, open(os.path.join(args.out, args.name + ".json"), "w"), indent=1)
    json.dump([list(t) for t in p.track], open(os.path.join(args.out, args.name + "_track.json"), "w"))
    log("RESULT " + json.dumps(result))
    p.set_mode(9)                                         # LAND
    p.pump(10)
    if viewer:
        viewer.terminate()
        try:
            viewer.wait(timeout=5)
        except subprocess.TimeoutExpired:
            viewer.kill()
    sys.exit(0 if result.get("through") else 1)


if __name__ == "__main__":
    main()
