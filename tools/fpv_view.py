#!/usr/bin/env python3
"""FPV pilot view: the drone's camera straight from Gazebo, with a goggles-style OSD from MAVLink.

Reads frames from a gz-transport image topic (no ROS in the path, lowest latency) and flight data
from a MAVLink stream (MAVProxy forwards one to udp 14552 when sim.sh starts the viewer):
flight mode, armed state, heading tape, artificial horizon, stick positions (Betaflight-style
overlay, Mode 2), throttle, altitude and ground speed.

Target tracking, switch SB (channel 7): OFF; AIM shows the square capture box at the OSD crosshair,
sized with the radio's slider on channel 11, or with + / - without it; TRACK captures what is
inside it and follows it with the Vit+CSRT hybrid tracker (tools/target_tracker.py, cv/). Leaving
TRACK stops it. While in the air, TRACK also hands the quad to the pursuit autopilot
(tools/autoflight.py): it flies at the target; moving a stick, SB out of TRACK, or losing the target
gives control back to the pilot. `--no-auto` keeps tracking without flying.

Keys: q / Esc quit, f fullscreen, o OSD on/off, s screenshot (~/.fpvsim/screenshots),
      r restart the flight (see tools/reset_flight.py), t start/stop tracking (without the radio),
      + / - capture box size.
"""
import argparse
import math
import os
import sys
import threading
import time
from collections import deque

import cv2
import numpy as np
from gz.msgs10.empty_pb2 import Empty
from gz.msgs10.image_pb2 import Image
from gz.transport13 import Node

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from autoflight import AutoFlight, TrackerSource  # noqa: E402
from guidance import Camera, Config  # noqa: E402
from reset_flight import RESET_TOPIC, needs_reboot, prearm_ok, start_reset  # noqa: E402
from target_tracker import TRACK_WIDTH, TargetTracker  # noqa: E402

WINDOW = "FPV"
ARM_CHANNEL = 5             # arm switch SF (RC5_OPTION 153 in config/fpv_quad.parm)
TRACK_CHANNEL = 7           # tracking switch SB (tools/rc_bridge.py); ArduPilot ignores it
BOX_CHANNEL = 11            # capture box size slider (tools/rc_bridge.py)
BOX_MIN, BOX_MAX = 4, 30    # capture box side range, tracker pixels (640 px wide frame)


def slider_px(pwm):
    """1000..2000 us -> BOX_MIN..BOX_MAX px on a log scale: finer control at the small end.
    Mid slider ~11 px."""
    t = min(1.0, max(0.0, (pwm - 1000) / 1000.0))
    return int(round(BOX_MIN * (BOX_MAX / BOX_MIN) ** t))
SHOT_DIR = os.path.expanduser("~/.fpvsim/screenshots")


class FrameSource:
    """Keeps the newest frame from a gz image topic."""

    def __init__(self, topic):
        self.lock = threading.Lock()
        self.msg = None
        self.seq = 0
        self.t = 0.0                  # wall-clock arrival time of the newest frame
        self.node = Node()
        if not self.node.subscribe(Image, topic, self._cb):
            raise SystemExit("cannot subscribe to " + topic)

    def _cb(self, msg):
        with self.lock:
            self.msg = msg
            self.seq += 1
            self.t = time.time()

    def latest(self):
        with self.lock:
            return self.seq, self.msg

    def latest_t(self):
        """(sequence number, frame, arrival time)"""
        with self.lock:
            return self.seq, self.msg, self.t


class Telemetry(threading.Thread):
    """Listens to a MAVLink stream and keeps what the OSD shows."""

    RCMAP = ("RCMAP_ROLL", "RCMAP_PITCH", "RCMAP_THROTTLE", "RCMAP_YAW")
    FLTMODES = tuple("FLTMODE%d" % i for i in range(1, 7))
    # Fetched once from the vehicle: stick channels, the AHRS source (how a reset works), the hover
    # thrust and GUID_OPTIONS (the autopilot flies SET_ATTITUDE_TARGET with real thrust, which needs
    # bit 3) and the mode switch's modes.
    PARAMS = RCMAP + ("AHRS_EKF_TYPE", "MOT_THST_HOVER", "GUID_OPTIONS", "FLTMODE_CH") + FLTMODES

    def __init__(self, url):
        super().__init__(daemon=True)
        from pymavlink import mavutil
        self.mavutil = mavutil
        self.conn = mavutil.mavlink_connection(url, source_system=254)
        self.data = {}
        self.last_hb = 0.0
        self.att = None        # (receive time, roll, pitch, yaw, p, q, r), radians
        self.att_hist = deque(maxlen=400)   # the same, last ~8 s at 50 Hz: att_at() looks up the
                                            # attitude at the time a camera frame was taken
        self.params = {}                    # PARAMS as the vehicle reports them
        self.out_lock = threading.Lock()    # commands to the vehicle, sent by run(), the only
        self.out_att = None                 # user of the link: (quaternion, thrust)
        self.out_mode = None                # custom mode number
        self.out_params = []                # (name, value) to set on the vehicle
        self.vel = None                     # (receive time, vN, vE, vD) m/s, from GLOBAL_POSITION_INT
        self.rc = None         # raw RC input PWM, index 0 = channel 1
        # Stick -> channel mapping, ArduPilot defaults until the vehicle tells us (AETR).
        self.rcmap = {"RCMAP_ROLL": 1, "RCMAP_PITCH": 2, "RCMAP_THROTTLE": 3, "RCMAP_YAW": 4}
        self.rcmap_got = set()
        self.rcmap_asked = 0.0
        self.vehicle = None                  # (sysid, compid) of the autopilot
        self.reset_node = Node()
        self.reset_pub = self.reset_node.advertise(RESET_TOPIC, Empty)
        self.reset_wanted = False
        self.reset_t = None                  # when the last reset started, until ready again
        self.reset_rebooted = False
        self.ahrs_type = None                # decides whether a reset needs a reboot
        self.reset_min_age = 3.0
        self.prearm = None                   # ArduPilot's "ready to arm" flag (SYS_STATUS)
        self.reason, self.reason_t = None, 0.0   # latest "PreArm:"/"Arm:" reason
        self.reason_kind = None              # "PreArm" (not ready) or "Arm" (an arming attempt failed)
        self.prearm_asked = 0.0
        self.sf_high_since = None            # arm switch in ARM position since (while disarmed)

    def run(self):
        mav = self.mavutil.mavlink
        while True:
            if (self.vehicle and self.prearm is False and not self.data.get("armed")
                    and time.time() - self.prearm_asked > 2.0):
                # ArduPilot repeats pre-arm failures only every 30 s; ask for a fresh reason.
                self.conn.mav.command_long_send(*self.vehicle, mav.MAV_CMD_RUN_PREARM_CHECKS,
                                                0, 0, 0, 0, 0, 0, 0, 0)
                self.prearm_asked = time.time()
            self._flush_commands()
            if self.reset_wanted and self.vehicle:
                self.reset_wanted = False
                reboot = needs_reboot(self.ahrs_type)
                start_reset(self.conn.mav, *self.vehicle, self.reset_pub, reboot)
                self.reset_t, self.reset_rebooted = time.time(), not reboot
                self.reset_min_age = 3.0 if reboot else 1.5
            msg = self.conn.recv_match(blocking=True, timeout=0.2)
            if msg is None:
                if self.reset_t:
                    self.reset_rebooted = True   # silence after the reboot command
                continue
            t = msg.get_type()
            if t == "HEARTBEAT" and msg.type != mav.MAV_TYPE_GCS:
                if self.vehicle is None:
                    # MAVProxy only starts the telemetry streams after downloading all
                    # parameters (~15 s): ask for the arming state ourselves right away, and
                    # for the attitude at 50 Hz (the guidance wants it more often than 20 Hz).
                    for mid, us in ((mav.MAVLINK_MSG_ID_SYS_STATUS, 5e5), (mav.MAVLINK_MSG_ID_ATTITUDE, 2e4)):
                        self.conn.mav.command_long_send(msg.get_srcSystem(), msg.get_srcComponent(),
                                                        mav.MAV_CMD_SET_MESSAGE_INTERVAL, 0,
                                                        mid, us, 0, 0, 0, 0, 0)
                self.vehicle = (msg.get_srcSystem(), msg.get_srcComponent())
                self.data["mode"] = self.mavutil.mode_string_v10(msg)
                self.data["custom_mode"] = msg.custom_mode
                self.data["armed"] = bool(msg.base_mode & mav.MAV_MODE_FLAG_SAFETY_ARMED)
                self.last_hb = time.time()
                if len(self.rcmap_got) < len(self.PARAMS) and time.time() - self.rcmap_asked > 10:
                    self.ask_params(msg.get_srcSystem(), msg.get_srcComponent())
            elif t == "VFR_HUD":
                self.data["speed"] = msg.groundspeed
                self.data["climb"] = msg.climb                    # m/s, up positive
            elif t == "ATTITUDE":
                self.att = (time.time(), msg.roll, msg.pitch, msg.yaw,
                            msg.rollspeed, msg.pitchspeed, msg.yawspeed)
                self.att_hist.append(self.att)
            elif t == "RC_CHANNELS":
                self.rc = [getattr(msg, "chan%d_raw" % i) for i in range(1, 19)]
                if self.rc[ARM_CHANNEL - 1] > 1800 and not self.data.get("armed"):
                    self.sf_high_since = self.sf_high_since or time.time()
                else:
                    self.sf_high_since = None
            elif t == "STATUSTEXT" and msg.text.startswith(("PreArm: ", "Arm: ")):
                # "Arm:" comes from checks run only when arming (e.g. "Leaning"), so it can
                # appear while the ready-to-arm flag is set.
                self.reason_kind, self.reason = msg.text.split(": ", 1)
                self.reason_t = time.time()
            elif t == "PARAM_VALUE" and msg.param_id in self.PARAMS:
                self.params[msg.param_id] = msg.param_value
                if msg.param_id == "AHRS_EKF_TYPE":
                    self.ahrs_type = int(msg.param_value)
                elif msg.param_id in self.RCMAP:
                    self.rcmap[msg.param_id] = int(msg.param_value)
                self.rcmap_got.add(msg.param_id)
            elif t == "GLOBAL_POSITION_INT":
                self.data["alt"] = msg.relative_alt / 1000.0
                self.vel = (time.time(), msg.vx / 100.0, msg.vy / 100.0, msg.vz / 100.0)
            elif t == "SYS_STATUS":
                self.prearm = prearm_ok(msg)
                if self.prearm and self.reason_kind == "PreArm":
                    self.reason = None
                if (self.reset_t and self.reset_rebooted and self.prearm
                        and time.time() - self.reset_t > self.reset_min_age):
                    self.reset_t = None          # rebooted and ready to arm again

    def request_reset(self):
        """Restart the flight (runs in the telemetry thread, which owns the MAVLink link)."""
        self.reset_wanted = True

    # -- commands to the vehicle: queued here, sent by run() (the only user of the link) ------------
    def send_attitude_target(self, quat, thrust):
        """SET_ATTITUDE_TARGET: quaternion (w, x, y, z) and thrust; the newest replaces an unsent one."""
        with self.out_lock:
            self.out_att = (quat, thrust)

    def request_mode(self, custom_mode):
        with self.out_lock:
            self.out_mode = int(custom_mode)

    def request_param(self, name, value):
        """Set a vehicle parameter and read it back (the reply updates self.params)."""
        with self.out_lock:
            self.out_params.append((name, float(value)))

    def velocity_now(self):
        """NED velocity (m/s) from the last GLOBAL_POSITION_INT, None if older than 0.5 s."""
        if self.vel is None or time.time() - self.vel[0] > 0.5:
            return None
        return self.vel[1:]

    def _flush_commands(self):
        with self.out_lock:
            att, self.out_att = self.out_att, None
            mode, self.out_mode = self.out_mode, None
            params, self.out_params = self.out_params, []
        if not self.vehicle:
            return
        mav = self.mavutil.mavlink
        for name, value in params:
            self.conn.mav.param_set_send(*self.vehicle, name.encode(), value, mav.MAV_PARAM_TYPE_REAL32)
            self.conn.mav.param_request_read_send(*self.vehicle, name.encode(), -1)
        if mode is not None:
            self.conn.mav.command_long_send(*self.vehicle, mav.MAV_CMD_DO_SET_MODE, 0,
                                            mav.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, mode, 0, 0, 0, 0, 0)
        if att is not None:
            quat, thrust = att
            # type mask 0b00000111: body rates ignored, attitude and thrust used
            self.conn.mav.set_attitude_target_send(0, *self.vehicle, 0b00000111, list(quat), 0.0, 0.0, 0.0,
                                                   thrust)

    def att_at(self, t):
        """Attitude (roll, pitch, yaw) at wall-clock time t: interpolated between telemetry samples,
        or extrapolated with the body rates for up to 0.1 s past the newest one. None without data."""
        hist = list(self.att_hist)
        if not hist:
            return None
        if t >= hist[-1][0]:
            last = hist[-1]
            dt = min(t - last[0], 0.1)
            roll, pitch, yaw, p, q, r = last[1:]
            sr, cr = math.sin(roll), math.cos(roll)
            cp = max(0.1, abs(math.cos(pitch))) * (1 if math.cos(pitch) >= 0 else -1)
            return (roll + (p + (q * sr + r * cr) * math.sin(pitch) / cp) * dt,
                    pitch + (q * cr - r * sr) * dt,
                    yaw + ((q * sr + r * cr) / cp) * dt)
        if t <= hist[0][0]:
            return hist[0][1:4]
        for a, b in zip(reversed(hist[:-1]), reversed(hist[1:])):
            if a[0] <= t <= b[0]:
                k = (t - a[0]) / max(1e-6, b[0] - a[0])
                dyaw = (b[3] - a[3] + math.pi) % (2 * math.pi) - math.pi
                return (a[1] + k * (b[1] - a[1]), a[2] + k * (b[2] - a[2]), a[3] + k * dyaw)
        return hist[-1][1:4]

    def switch_mode(self):
        """Custom mode number the flight-mode switch (SC) selects right now; None if unknown."""
        n = int(self.params.get("FLTMODE_CH", 0))
        if not self.rc or not 1 <= n <= len(self.rc):
            return None
        pwm = self.rc[n - 1]
        if pwm in (0, 65535) or pwm < 900:
            return None
        slot = 1 if pwm < 1231 else 2 if pwm < 1361 else 3 if pwm < 1491 else 4 if pwm < 1621 \
            else 5 if pwm < 1750 else 6
        v = self.params.get("FLTMODE%d" % slot)
        return None if v is None else int(v)

    def ask_params(self, sysid, compid):
        """Which RC channel carries each stick (channels may be remapped), and the AHRS source."""
        self.rcmap_asked = time.time()
        for name in self.PARAMS:
            self.conn.mav.param_request_read_send(sysid, compid, name.encode(), -1)

    def snapshot(self):
        d = dict(self.data)
        d["link"] = time.time() - self.last_hb < 3.0
        d["attitude"] = self.attitude_now()
        d["sticks"] = self.sticks()
        d["rxloss"] = self.rx_loss()
        d["throttle"] = self.throttle_stick()
        d["resetting"] = self.reset_t is not None and time.time() - self.reset_t < 60
        d["prearm"] = self.prearm
        fresh = 10 if self.reason_kind == "PreArm" else 5
        d["reason"] = self.reason if time.time() - self.reason_t < fresh and not d.get("armed") else None
        d["arm_refused"] = d["reason"] is not None and self.reason_kind == "Arm"
        d["flip_sf"] = self.sf_high_since is not None and time.time() - self.sf_high_since > 1.0
        return d

    def track_switch(self):
        """Stage of switch SB: "off" / "aim" / "track", None without RC data."""
        if not self.rc or self.rc[TRACK_CHANNEL - 1] in (0, 65535):
            return None
        v = self.rc[TRACK_CHANNEL - 1]
        return "track" if v > 1800 else ("aim" if v > 1200 else "off")

    def box_slider(self):
        """Square capture box (side, side) in tracker pixels from the slider, None without it."""
        if not self.rc:
            return None
        v = self.rc[BOX_CHANNEL - 1]
        if not 900 < v < 2100:
            return None                      # 0: not calibrated in the bridge (or no radio)
        return slider_px(v), slider_px(v)

    def throttle_stick(self):
        """Throttle stick position in percent, like Betaflight's OSD (not ArduPilot's output
        thrust, which follows a mode-dependent curve)."""
        n = self.rcmap.get("RCMAP_THROTTLE", 3)
        if not self.rc or not 1 <= n <= len(self.rc) or self.rc[n - 1] in (0, 65535):
            return None
        return max(0.0, min(100.0, (self.rc[n - 1] - 1000) / 10.0))

    def rx_loss(self):
        """Throttle channel below ArduPilot's FS_THR_VALUE (975 us): the receiver (here
        tools/rc_relay.py) reports no signal."""
        n = self.rcmap.get("RCMAP_THROTTLE", 3)
        return bool(self.rc) and 0 < self.rc[n - 1] < 975

    def attitude_now(self):
        """Roll, pitch, yaw (rad) now. Telemetry arrives at ~20 Hz and video at 60, so propagate
        the last ATTITUDE with its body rates (Euler kinematics) for up to 100 ms."""
        if self.att is None:
            return None
        t, roll, pitch, yaw, p, q, r = self.att
        dt = min(time.time() - t, 0.1)
        sr, cr = math.sin(roll), math.cos(roll)
        cp = max(0.1, abs(math.cos(pitch))) * (1 if math.cos(pitch) >= 0 else -1)
        roll += (p + (q * sr + r * cr) * math.sin(pitch) / cp) * dt
        pitch += (q * cr - r * sr) * dt
        yaw += ((q * sr + r * cr) / cp) * dt
        return roll, pitch, yaw

    def sticks(self):
        """Stick positions as a Mode 2 pilot sees them: (yaw, throttle, roll, pitch), each in
        [-1, 1], + = right / up. On ArduPilot's pitch channel low PWM means stick forward."""
        if not self.rc:
            return None

        def ch(name):
            n = self.rcmap.get(name, 0)
            v = self.rc[n - 1] if 1 <= n <= len(self.rc) else 0
            if v in (0, 65535):
                return None
            return max(-1.0, min(1.0, (v - 1500) / 500.0))

        vals = [ch("RCMAP_YAW"), ch("RCMAP_THROTTLE"), ch("RCMAP_ROLL"), ch("RCMAP_PITCH")]
        if None in vals:
            return None
        yaw, thr, roll, pitch = vals
        return yaw, thr, roll, -pitch


WHITE, BLACK = (255, 255, 255), (0, 0, 0)


def text(img, s, org, scale, color=WHITE, anchor="left"):
    """OSD text with a dark outline, readable on sky and grass alike."""
    font, thick = cv2.FONT_HERSHEY_SIMPLEX, max(1, int(round(scale * 2)))
    (w, h), _ = cv2.getTextSize(s, font, scale, thick)
    x, y = org
    if anchor == "center":
        x -= w // 2
    elif anchor == "right":
        x -= w
    cv2.putText(img, s, (x, y), font, scale, BLACK, thick + 3, cv2.LINE_AA)
    cv2.putText(img, s, (x, y), font, scale, color, thick, cv2.LINE_AA)


def line(img, p, q, k, width=2):
    """White line with a dark outline."""
    cv2.line(img, p, q, BLACK, max(width + 2, int((width + 2) * k)), cv2.LINE_AA)
    cv2.line(img, p, q, WHITE, max(1, int(width * k)), cv2.LINE_AA)


def draw_horizon(img, roll, pitch, hfov, tilt, k):
    """Artificial horizon projected through the FPV camera, so it lies on the real horizon in
    the video. The camera is pinhole with horizontal FOV `hfov`, pitched up by `tilt` from the
    body (FRD) frame; roll/pitch are the vehicle attitude, radians."""
    h, w = img.shape[:2]
    f = (w / 2.0) / math.tan(hfov / 2.0)
    cx, cy = w / 2.0, h / 2.0
    sr, cr = math.sin(roll), math.cos(roll)
    sp, cp = math.sin(pitch), math.cos(pitch)
    st, ct = math.sin(tilt), math.cos(tilt)
    # World "up" in camera axes (x right, y down, z forward).
    a = -sr * cp
    b = sp * st - cr * cp * ct
    c = sp * ct + cr * cp * st
    # The horizon is where viewing rays are level: a*(u - cx)/f + b*(v - cy)/f + c = 0.
    n2 = a * a + b * b
    if n2 < 1e-9:
        return                                  # looking straight up or down
    C = c * f - a * cx - b * cy
    dist = (a * cx + b * cy + C) / math.sqrt(n2)
    if abs(dist) > 2 * (w + h):
        return                                  # far outside the image
    s = (a * cx + b * cy + C) / n2
    x0, y0 = cx - a * s, cy - b * s             # point of the line closest to the image centre
    n = math.sqrt(n2)
    tx, ty = -b / n, a / n                      # unit vector along the line
    gap, length = 60 * k, 2 * (w + h)           # gap in the middle keeps the centre readable
    for sgn in (1, -1):
        p = (int(x0 + sgn * tx * gap), int(y0 + sgn * ty * gap))
        q = (int(x0 + sgn * tx * length), int(y0 + sgn * ty * length))
        line(img, p, q, k)


def draw_heading_tape(img, heading, k):
    """Compass tape across the top: ticks every 10 deg, labels every 30 deg (N/E/S/W for the
    cardinal points), the current heading boxed under a pointer in the middle."""
    h, w = img.shape[:2]
    cx = w // 2
    half = int(0.23 * w)                    # tape spans 46 % of the width
    span = 60.0                             # degrees from the centre to either end
    px_per_deg = half / span
    base = int(58 * k)                      # tick baseline
    names = {0: "N", 90: "E", 180: "S", 270: "W"}

    line(img, (cx - half, base), (cx + half, base), k, 1)
    first = int(math.floor((heading - span) / 10.0)) * 10
    for deg in range(first, int(math.ceil(heading + span)) + 10, 10):
        x = int(round(cx + (deg - heading) * px_per_deg))
        if abs(x - cx) > half:
            continue
        major = deg % 30 == 0
        line(img, (x, base), (x, base - int((14 if major else 7) * k)), k, 2 if major else 1)
        if major and abs(x - cx) > 40 * k:  # keep labels clear of the centre box
            d = deg % 360
            label = names.get(d, "%d" % d)
            text(img, label, (x, base - int(20 * k)), (0.75 if d in names else 0.55) * k,
                 anchor="center")

    # Pointer and the current value.
    tri = np.array([(cx, base + int(2 * k)), (cx - int(7 * k), base + int(12 * k)),
                    (cx + int(7 * k), base + int(12 * k))], np.int32)
    cv2.fillPoly(img, [tri], WHITE)
    cv2.polylines(img, [tri], True, BLACK, max(1, int(k)), cv2.LINE_AA)
    bw, bh, by = int(36 * k), int(16 * k), base + int(30 * k)
    cv2.rectangle(img, (cx - bw, by - bh), (cx + bw, by + bh), BLACK, -1)
    cv2.rectangle(img, (cx - bw, by - bh), (cx + bw, by + bh), WHITE, max(1, int(2 * k)))
    text(img, "%03d" % (int(round(heading)) % 360), (cx, by + int(10 * k)), 0.8 * k,
         anchor="center")


def draw_sticks(img, sticks, k):
    """Betaflight-style stick overlay, Mode 2: left box throttle (vertical) and yaw, right box
    pitch and roll. `sticks` is (yaw, throttle, roll, pitch) in [-1, 1] or None."""
    h, w = img.shape[:2]
    size, gap = int(76 * k), int(28 * k)
    y0 = h - int(18 * k) - size
    lefts = (w // 2 - gap // 2 - size, w // 2 + gap // 2)
    dots = ((sticks[0], sticks[1]), (sticks[2], sticks[3])) if sticks else (None, None)
    for x0, dot in zip(lefts, dots):
        cv2.rectangle(img, (x0, y0), (x0 + size, y0 + size), BLACK, max(3, int(4 * k)))
        cv2.rectangle(img, (x0, y0), (x0 + size, y0 + size), WHITE, max(1, int(2 * k)))
        mx, my = x0 + size // 2, y0 + size // 2
        cv2.line(img, (mx, y0 + int(6 * k)), (mx, y0 + size - int(6 * k)), (150, 150, 150), 1)
        cv2.line(img, (x0 + int(6 * k), my), (x0 + size - int(6 * k), my), (150, 150, 150), 1)
        if dot is not None:
            r = (size // 2) - int(7 * k)
            p = (int(mx + dot[0] * r), int(my - dot[1] * r))
            cv2.circle(img, p, max(3, int(6 * k)), BLACK, -1, cv2.LINE_AA)
            cv2.circle(img, p, max(2, int(4 * k)), WHITE, -1, cv2.LINE_AA)


TRACK_COLORS = {"vit": (60, 230, 60), "csrt-hold": (0, 215, 255), "REINIT-VIT<-CSRT": (40, 40, 255)}


def draw_aim(img, box_px, frame_w):
    """AIM stage: the box TRACK will capture, centred on the crosshair (corner brackets, no label).
    box_px = (w, h) in tracker pixels of a frame_w wide frame."""
    h, w = img.shape[:2]
    k = h / 720.0
    sx = w / frame_w
    hw, hh = box_px[0] * sx / 2, box_px[1] * sx / 2
    x0, y0, x1, y1 = int(w / 2 - hw), int(h / 2 - hh), int(w / 2 + hw), int(h / 2 + hh)
    arm = max(6, int(min(x1 - x0, y1 - y0) / 4))
    col = (255, 255, 0)
    for (cx, cy), (dx, dy) in (((x0, y0), (1, 1)), ((x1, y0), (-1, 1)), ((x0, y1), (1, -1)),
                               ((x1, y1), (-1, -1))):
        for p, q in (((cx, cy), (cx + dx * arm, cy)), ((cx, cy), (cx, cy + dy * arm))):
            cv2.line(img, p, q, BLACK, max(3, int(4 * k)), cv2.LINE_AA)
            cv2.line(img, p, q, col, max(1, int(2 * k)), cv2.LINE_AA)


def draw_track(img, snap):
    """Tracked target: box coloured by tracker state, score, a line from the crosshair to it."""
    h, w = img.shape[:2]
    k = h / 720.0
    status_y = h - int(112 * k)                  # above the stick boxes
    if snap["error"]:
        text(img, "TRACKER ERROR", (w // 2, status_y), 0.6 * k, (40, 40, 255), "center")
        return
    if not snap["active"] or not snap["result"]:
        return
    r, (fw, fh) = snap["result"]
    sx, sy = w / fw, h / fh
    x, y, bw, bh = r.box
    p0, p1 = (int(x * sx), int(y * sy)), (int((x + bw) * sx), int((y + bh) * sy))
    col = TRACK_COLORS.get(r.state, (255, 220, 0))
    cv2.rectangle(img, p0, p1, BLACK, max(3, int(4 * k)), cv2.LINE_AA)
    cv2.rectangle(img, p0, p1, col, max(1, int(2 * k)), cv2.LINE_AA)
    centre = ((p0[0] + p1[0]) // 2, (p0[1] + p1[1]) // 2)
    cv2.line(img, (w // 2, h // 2), centre, col, 1, cv2.LINE_AA)
    label = "INIT" if r.score is None else "%.2f" % r.score
    text(img, label, (p0[0], p0[1] - int(6 * k)), 0.5 * k, col)
    state = {"vit": "TRACK", "csrt-hold": "TRACK HOLD", "REINIT-VIT<-CSRT": "TRACK REINIT"}
    text(img, "%s  %.0f ms" % (state.get(r.state, r.state), snap["ms"]), (w // 2, status_y),
         0.55 * k, col, "center")


def draw_auto(img, auto):
    """Autopilot status above the tracker's: what it is doing, with speed and range, or why it did
    not engage / let go (shown for a few seconds)."""
    h, w = img.shape[:2]
    k = h / 720.0
    y = h - int(112 * k) - int(30 * k)
    if auto["engaged"]:
        state = auto["state"] or "pursuit"
        label = {"pursuit": "AUTO PURSUIT", "commit": "AUTO COMMIT", "done": "AUTO DONE",
                 "lost": "AUTO NO BOX - STRAIGHT ON"}.get(state, "AUTO")
        if not auto["confirmed"]:
            label = "AUTO ENGAGING"
        if auto["v"] is not None and auto["confirmed"]:
            label += "  %.1f m/s" % auto["v"]
        if auto["range"]:
            label += "  %.0f m" % auto["range"]
        text(img, label, (w // 2, y), 0.6 * k, (0, 150, 255) if state == "lost" else (0, 230, 255), "center")
    elif auto["message"]:
        text(img, auto["message"], (w // 2, y), 0.6 * k, (0, 150, 255), "center")


def draw_osd(img, tel, cam):
    h, w = img.shape[:2]
    k = h / 720.0                      # layout designed at 720 px height
    sc, pad = 0.9 * k, int(24 * k)
    top, bottom = int(48 * k), h - int(28 * k)

    cx, cy, r = w // 2, h // 2, int(14 * k)   # small centre cross
    for p, q in (((cx - 2 * r, cy), (cx - r // 2, cy)), ((cx + r // 2, cy), (cx + 2 * r, cy)),
                 ((cx, cy - r), (cx, cy - r // 3))):
        line(img, p, q, k)

    if tel is None:
        return
    d = tel.snapshot()
    if d["resetting"]:
        text(img, "RESETTING", (w // 2, int(200 * k)), 1.2 * k, (0, 220, 255), "center")
    if not d["link"]:
        text(img, "NO TELEMETRY", (w // 2, top), sc, (0, 0, 255), "center")
        return
    if d["attitude"]:
        roll, pitch, yaw = d["attitude"]
        draw_horizon(img, roll, pitch, *cam, k)
        draw_heading_tape(img, math.degrees(yaw) % 360.0, k)
    draw_sticks(img, d["sticks"], k)
    if d["rxloss"]:
        text(img, "RXLOSS", (w // 2, int(150 * k)), 1.2 * k, (0, 0, 255), "center")
    text(img, d.get("mode", "?"), (pad, top), sc)
    if "armed" in d:
        text(img, "ARMED" if d["armed"] else "DISARMED", (w - pad, top), sc,
             (40, 40, 255) if d["armed"] else WHITE, anchor="right")
    if d.get("armed") is False and not d["resetting"]:
        # Arming state, like Betaflight's arming-disabled flags.
        y2, orange, yellow, green = top + int(36 * k), (0, 150, 255), (0, 230, 255), (90, 230, 90)
        if d["prearm"] is False or d["arm_refused"]:
            text(img, "ARM REFUSED" if d["arm_refused"] else "NOT READY", (w - pad, y2), 0.65 * k,
                 orange, "right")
            if d["reason"]:
                text(img, d["reason"], (w - pad, y2 + int(28 * k)), 0.55 * k, orange, "right")
        elif d["prearm"] and d["flip_sf"]:
            text(img, "FLIP SF TO ARM", (w - pad, y2), 0.65 * k, yellow, "right")
        elif d["prearm"]:
            text(img, "READY", (w - pad, y2), 0.65 * k, green, "right")
    if "alt" in d:
        text(img, "ALT %.1fm" % d["alt"], (pad, bottom), sc)
    if d["throttle"] is not None:
        text(img, "THR %d%%" % round(d["throttle"]), (pad, bottom - int(44 * k)), sc)
    if "speed" in d:
        text(img, "%.0f km/h" % (d["speed"] * 3.6), (w - pad, bottom), sc, anchor="right")


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--topic", default="/fpv/camera/image")
    ap.add_argument("--mavlink", default="udpin:127.0.0.1:14552",
                    help="MAVLink source for the OSD, or 'none'")
    ap.add_argument("--size", default="auto",
                    help="initial window size WxH (auto: 720 px high, camera aspect ratio)")
    ap.add_argument("--cam-hfov", type=float, default=110.0,
                    help="camera horizontal FOV, deg (as in models/fpv_quad/model.sdf)")
    ap.add_argument("--cam-tilt", type=float, default=30.0,
                    help="camera uptilt, deg (as in models/fpv_quad/model.sdf)")
    ap.add_argument("--fullscreen", action="store_true")
    ap.add_argument("--snapshot", metavar="PNG",
                    help="save one composed frame after 3 s of video (for tests and docs)")
    ap.add_argument("--snapshot-every", type=float, metavar="SEC",
                    help="with --snapshot PATTERN (e.g. shot_%%03d.png): save a frame every SEC")
    ap.add_argument("--exit-after", type=float, metavar="SEC", help="quit after SEC seconds")
    ap.add_argument("--track-box", type=int, default=16,
                    help="capture square side without the radio's slider, tracker pixels (640 px "
                         "wide frame); + / - change it")
    ap.add_argument("--track-step", type=int, default=2,
                    help="track every N-th camera frame (60 Hz camera: 2 = 30 Hz)")
    ap.add_argument("--no-auto", action="store_true",
                    help="track only: SB in TRACK never makes the autopilot fly the quad")
    ap.add_argument("--target-size", type=float, default=0.0, metavar="M",
                    help="real width of the target in metres (e.g. 7.8 for the fly-through ring): "
                         "gives the autopilot a range from the box width, to slow down and to "
                         "commit; 0 = unknown")
    ap.add_argument("--auto-speed", type=float, default=8.0, metavar="MPS",
                    help="autopilot's cruise speed; an engagement entered faster keeps the speed it "
                         "was entered at (up to --auto-speed-cap) instead of braking to this")
    ap.add_argument("--auto-speed-cap", type=float, default=20.0, metavar="MPS",
                    help="the highest speed an engagement entered fast keeps flying at")
    ap.add_argument("--auto-lost-timeout", type=float, default=5.0, metavar="SEC",
                    help="with no tracker box the autopilot flies straight on and resumes when a box "
                         "is back; after this many seconds it hands control back (0 = never)")
    ap.add_argument("--auto-log", metavar="CSV", help="write the autopilot's every command here")
    args = ap.parse_args()

    cam = (math.radians(args.cam_hfov), math.radians(args.cam_tilt))
    frames = FrameSource(args.topic)
    side = min(BOX_MAX, max(BOX_MIN, args.track_box))
    tracker = TargetTracker(frames, box=(side, side), step=args.track_step)
    tracker.start()
    track_sw, aiming = None, False
    tel = None
    if args.mavlink != "none":
        tel = Telemetry(args.mavlink)
        tel.start()
    auto = None
    if tel is not None:
        cfg = Config(v_max=args.auto_speed, v_cap=max(args.auto_speed, args.auto_speed_cap),
                     target_width=args.target_size or None, lost_timeout=args.auto_lost_timeout)
        auto = AutoFlight(tel, TrackerSource(tracker), Camera(*cam), cfg, log_path=args.auto_log,
                          enabled=not args.no_auto)
        auto.start()

    sized = args.size != "auto"
    win_w, win_h = (int(v) for v in args.size.split("x")) if sized else (960, 720)
    cv2.namedWindow(WINDOW, cv2.WINDOW_NORMAL)
    cv2.resizeWindow(WINDOW, win_w, win_h)
    if args.fullscreen:
        cv2.setWindowProperty(WINDOW, cv2.WND_PROP_FULLSCREEN, cv2.WINDOW_FULLSCREEN)

    show_osd, last_seq = True, 0
    started, first_frame_t, last_shot = time.time(), None, -1
    # Display performance, printed to the log every 10 s (logs/fpv_view.log when run by sim.sh).
    perf = {"t": time.time(), "shown": 0, "seq0": 0, "draw": 0.0, "show": 0.0}
    canvas = None
    view = None                  # (w, h) the frame is drawn at; follows real window resizes only
    pending, pending_n = None, 0
    while True:
        seq, msg = frames.latest()
        if seq != last_seq and msg is not None:
            now = time.time()
            last_seq = seq
            first_frame_t = first_frame_t or now
            if not sized:                                # match the camera's aspect ratio once
                win_w, win_h = int(round(720 * msg.width / msg.height)), 720
                cv2.resizeWindow(WINDOW, win_w, win_h)
                sized, view = True, None
            t_draw = time.perf_counter()
            rgb = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.width, 3)
            # Draw the OSD at window resolution so text stays sharp when the window grows. The
            # window's image rect depends on the image shown in it, so following it on every frame
            # makes a feedback loop: 1175x661 -> a 1175x660 image -> rect 1175x660 -> 1173x660 ...
            # and the whole picture jitters by a pixel or two. Only follow real resizes: more than
            # 4 px, held for 5 frames.
            _, _, ww, wh = cv2.getWindowImageRect(WINDOW)
            if ww <= 0 or wh <= 0:
                ww, wh = win_w, win_h
            if view is None:
                view = (ww, wh)
            elif abs(ww - view[0]) > 4 or abs(wh - view[1]) > 4:
                pending_n = pending_n + 1 if pending == (ww, wh) else 1
                pending = (ww, wh)
                if pending_n >= 5:
                    view, pending, pending_n = pending, None, 0
            else:
                pending, pending_n = None, 0
            scale = min(view[0] / msg.width, view[1] / msg.height)
            size = (max(1, int(msg.width * scale)), max(1, int(msg.height * scale)))
            canvas = cv2.resize(cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR), size,
                                interpolation=cv2.INTER_LINEAR)
            if show_osd:
                draw_osd(canvas, tel, cam)
                snap = tracker.snapshot()
                if aiming and not snap["active"]:
                    draw_aim(canvas, snap["box"], TRACK_WIDTH)
                draw_track(canvas, snap)
                if auto is not None:
                    draw_auto(canvas, auto.snapshot())
            if canvas.shape[:2] != perf.get("last_shape", canvas.shape[:2]):
                perf["resizes"] = perf.get("resizes", 0) + 1
            perf["last_shape"] = canvas.shape[:2]
            t_show = time.perf_counter()
            cv2.imshow(WINDOW, canvas)
            perf["draw"] += t_show - t_draw
            perf["show"] += time.perf_counter() - t_show
            perf["shown"] += 1
            if now - perf["t"] >= 10.0:
                n, dt = perf["shown"], now - perf["t"]
                print("display: %.1f fps shown of %.1f fps received, draw %.1f ms, imshow %.1f ms, "
                      "canvas %dx%d, size changes %d" % (
                          n / dt, (seq - perf["seq0"]) / dt, 1000 * perf["draw"] / n,
                          1000 * perf["show"] / n, canvas.shape[1], canvas.shape[0],
                          perf.get("resizes", 0)), flush=True)
                perf.update(t=now, shown=0, seq0=seq, draw=0.0, show=0.0, resizes=0)
            if args.snapshot and args.snapshot_every:
                n = int((now - first_frame_t) / args.snapshot_every)
                if n != last_shot:
                    cv2.imwrite(args.snapshot % n, canvas)
                    last_shot = n
            elif args.snapshot and now - first_frame_t > 3.0:
                cv2.imwrite(args.snapshot, canvas)
                print("snapshot saved:", args.snapshot, flush=True)
                args.snapshot = None
        elif canvas is None:
            wait = np.zeros((win_h, win_w, 3), np.uint8)
            text(wait, "waiting for " + args.topic, (win_w // 2, win_h // 2), 0.8, anchor="center")
            cv2.imshow(WINDOW, wait)

        sw = tel.track_switch() if tel else None
        if sw is not None:
            # Act on SB transitions only: SB already in TRACK when the view starts captures nothing.
            if track_sw is not None and sw != track_sw:
                if sw == "track":
                    tracker.start_tracking()
                elif track_sw == "track":
                    tracker.stop_tracking()
            aiming = sw == "aim"
            track_sw = sw
        slider = tel.box_slider() if tel else None
        if slider and not tracker.snapshot()["active"]:
            tracker.box = slider                         # the radio's slider sets the capture box

        key = cv2.waitKey(5) & 0xFF
        if key in (ord("q"), 27):
            break
        if key == ord("f"):
            full = cv2.getWindowProperty(WINDOW, cv2.WND_PROP_FULLSCREEN) == cv2.WINDOW_FULLSCREEN
            cv2.setWindowProperty(WINDOW, cv2.WND_PROP_FULLSCREEN,
                                  cv2.WINDOW_NORMAL if full else cv2.WINDOW_FULLSCREEN)
        elif key == ord("o"):
            show_osd = not show_osd
        elif key in (ord("+"), ord("="), ord("-")) and not tracker.snapshot()["active"] and not slider:
            side = min(BOX_MAX, max(BOX_MIN, tracker.box[0] + (2 if key != ord("-") else -2)))
            tracker.box = (side, side)
        elif key == ord("t"):
            (tracker.stop_tracking if tracker.snapshot()["active"] else tracker.start_tracking)()
        elif key == ord("r") and tel is not None:
            tel.request_reset()
            print("flight reset requested", flush=True)
        elif key == ord("s") and canvas is not None:
            os.makedirs(SHOT_DIR, exist_ok=True)
            path = os.path.join(SHOT_DIR, time.strftime("fpv_%Y%m%d_%H%M%S.png"))
            cv2.imwrite(path, canvas)
            print("screenshot:", path, flush=True)
        if cv2.getWindowProperty(WINDOW, cv2.WND_PROP_VISIBLE) < 1:
            break      # window closed with the mouse
        if args.exit_after and time.time() - started > args.exit_after:
            break
    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
