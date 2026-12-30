#!/usr/bin/env python3
"""Visual pursuit guidance for the FPV quad: from where the tracker sees the target in the image
to an ArduPilot attitude and thrust target. Pure maths, no I/O: tools/autoflight.py runs it,
tools/test_guidance.py tests it.

Frames: NED world (x north, y east, z down); FRD body (x forward, y right, z down); the camera
looks forward and up: it is tilted up by `Camera.tilt` about the body y axis. Angles are radians.
Azimuth counts from north, clockwise; elevation is positive up. ArduPilot pitch is positive nose
up, so flying forward means a negative pitch.

What it does (one camera = bearing only, no range):
  1. The target's pixel becomes a line of sight in the world frame: the pixel's ray in the camera
     frame, rotated to the body (camera tilt), then to NED with the attitude *at the time the frame
     was taken*. Tracker and rendering delay make the frame 30-60 ms old, and a quad turning at
     100 deg/s moves several degrees in that time.
  2. An alpha-beta filter smooths the line of sight (azimuth, elevation) and predicts it forward. A
     box that jumps implausibly far from the prediction (a tracker glitch: at 10 m a target cannot
     move 15 deg in a frame at 11 m/s) is left out; if the boxes stay there for 10 frames it was the
     target that moved and they are followed. One such glitch used to be frozen into the commit's
     line of sight: a 15 deg error, 2 m wide of the ring.
  3. Pure pursuit in 3D: the *velocity vector* is steered onto the line of sight. The desired
     horizontal velocity is `v * cos(el)` along the azimuth, with the speed v from the speed policy
     (5), and the vertical one is the horizontal speed times tan(el): the *flight path angle* equals
     the line-of-sight angle whatever the horizontal speed turns out to be (the larger of the
     wanted and the actual one is used: when braking is not possible, the quad dives steeper
     instead of arriving high). A velocity controller
     (P plus I, with a drag feed-forward) turns the velocity error into a desired acceleration; the
     thrust vector that produces it, `T = a - g + drag`, gives the attitude (roll and pitch for
     its direction, yaw to the azimuth) and the thrust (its vertical component, normalised to the
     hover thrust: ArduCopter, with GUID_OPTIONS bit 3, takes the SET_ATTITUDE_TARGET thrust field
     as throttle and boosts it by 1 / cos(tilt) itself). So the flight path angle is made by
     the tilt and the speed by the thrust, as a pilot does it, and a steep dive, a sideways
     drift or a climb are all the same problem; nothing in the vertical channel is capped at a
     climb rate. (The first version steered the horizontal speed with the pitch and the vertical
     speed through ArduPilot's climb-rate loop, 3 m/s and 1 m/s^2: from 40 m up the quad crossed the
     ring 30 m too high.)
  4. Keep the target in view: the camera looks 30 deg above the nose, so a target well below the
     horizon is only in the frame while the nose is down. The pitch is held inside the window in
     which the whole box stays `view_margin` inside the frame (without it, braking tilts the nose up,
     the target drops towards the bottom edge, the tracker's box inflates there: measured, the box
     doubled in a third of a second, its centre drifted 10-50 deg off, and the last line of sight it
     gave was stale). The window gives way only in the commit; a target that leaves the frame close
     by is not lost: see 6.
  5. Speed policy: slow down while the target is off to the side; with a known target size the
     range follows from the box width and the approach slows down for a fly-through, but only as far
     as the nose can come up without losing the target: for a target 10 deg or more below the horizon
     there is no slowing down at all (the path angle, not a slow pass, is what makes the aim good).
  6. Commit: close to the target the tracker's box inflates and drifts (measured on a ring: the box
     doubled and the azimuth went 2, 3, 8, 15 deg off inside the last 10 m, after being good to 0.1
     deg until 12 m), so the last stretch is flown on the last good line of sight (to fly through a
     ring), then the guidance reports "done". It starts when the box fills `commit_fraction_known` of
     the frame (the target's size is known: about 12 m from a 7.8 m ring) or `commit_fraction` (not
     known), when the range is under `commit_range`, when the box reaches the frame's edge close
     by, or when the box vanishes close by.
  7. No box (the target left the view, the tracker stalled): keep flying straight on, level, with
     the last heading and horizontal speed; pursuit resumes by itself when a box is back. The
     caller decides when to give up (`lost_timeout`).
  8. Bumpless start: entering GUIDED_NOGPS ArduPilot resets its attitude target to level, so the
     first command must be what the pilot was flying: the desired velocity starts at the measured
     one and the attitude at the entry attitude, both fading into the guidance's own over
     `blend_tau`; the speed the pilot was flying is kept as the cruise speed (up to `v_cap`).
"""
import math
from dataclasses import dataclass
from typing import Callable, Optional, Tuple


def wrap_pi(a: float) -> float:
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def clamp(x: float, lo: float, hi: float) -> float:
    return lo if x < lo else hi if x > hi else x


# ----------------------------------------------------------------------------------------------
# Geometry
# ----------------------------------------------------------------------------------------------
@dataclass(frozen=True)
class Camera:
    hfov: float = math.radians(110.0)     # horizontal field of view (models/fpv_quad/model.sdf)
    tilt: float = math.radians(30.0)      # uptilt

    def focal(self, frame_w: float) -> float:
        """Focal length in pixels of a frame_w wide image."""
        return (frame_w / 2.0) / math.tan(self.hfov / 2.0)


Attitude = Tuple[float, float, float]     # roll, pitch, yaw


def dcm(roll: float, pitch: float, yaw: float):
    """Body (FRD) -> NED rotation matrix, yaw-pitch-roll (ZYX)."""
    sr, cr, sp, cp, sy, cy = (math.sin(roll), math.cos(roll), math.sin(pitch), math.cos(pitch),
                              math.sin(yaw), math.cos(yaw))
    return ((cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr),
            (sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr),
            (-sp, cp * sr, cp * cr))


def pixel_to_los(u: float, v: float, fw: float, fh: float, att: Attitude, cam: Camera):
    """Pixel of a fw x fh frame -> (azimuth, elevation) of its line of sight in the world."""
    f = cam.focal(fw)
    a, b = (u - fw / 2.0) / f, (v - fh / 2.0) / f
    st, ct = math.sin(cam.tilt), math.cos(cam.tilt)
    rb = (ct + b * st, a, -st + b * ct)             # forward + a * right + b * down, in the body
    R = dcm(*att)
    n = [sum(R[i][j] * rb[j] for j in range(3)) for i in range(3)]
    return math.atan2(n[1], n[0]), math.atan2(-n[2], math.hypot(n[0], n[1]))


def los_to_pixel(az: float, el: float, fw: float, fh: float, att: Attitude, cam: Camera):
    """Inverse of pixel_to_los: (u, v), or None when the direction is behind the camera plane."""
    d = (math.cos(el) * math.cos(az), math.cos(el) * math.sin(az), -math.sin(el))
    R = dcm(*att)
    body = [sum(R[j][i] * d[j] for j in range(3)) for i in range(3)]     # R^T d
    st, ct = math.sin(cam.tilt), math.cos(cam.tilt)
    xc, yc, zc = body[1], st * body[0] + ct * body[2], ct * body[0] - st * body[2]
    if zc <= 1e-6:
        return None
    f = cam.focal(fw)
    return fw / 2.0 + f * xc / zc, fh / 2.0 + f * yc / zc


def euler_to_quat(roll: float, pitch: float, yaw: float):
    """(w, x, y, z), the order of MAVLink's SET_ATTITUDE_TARGET."""
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return (cr * cp * cy + sr * sp * sy, sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy)


# ----------------------------------------------------------------------------------------------
# Guidance
# ----------------------------------------------------------------------------------------------
@dataclass
class Measurement:
    """The target as the tracker reports it, in pixels of the tracker's fw x fh frame."""
    t: float                    # when the frame was taken (wall clock, same clock as the attitude)
    cx: float
    cy: float                   # box centre
    bw: float
    bh: float                   # box size
    fw: float
    fh: float
    healthy: bool = True        # tracker confident, box not degenerate


@dataclass
class Config:
    v_max: float = 8.0                       # m/s: the cruise speed (3D, along the line of sight)
    v_through: float = 4.0                   # m/s, final approach when the range is known
    slow_range: float = 25.0                 # m: start slowing down (range known)
    commit_range: float = 6.0                # m: commit when the range is known and below this
    commit_fraction: float = 0.5             # box width / frame width: commit (target size unknown)
    commit_fraction_known: float = 0.2       # ... and when the size is known: the box is trusted less than that
    near_range: float = 30.0                 # m: "close": no visibility window, loss means commit
    near_fraction: float = 0.15              # ... or a box this wide (fraction of the frame width)
    edge_fraction: float = 0.08              # a close box this near the frame's edge: commit
    commit_time: float = 2.0                 # s flown blind on the last line of sight, at least
    commit_overshoot: float = 4.0            # m flown past the target's range before "done"
    target_width: Optional[float] = None     # real size of the target in m, for the range
    v_cap: float = 20.0                      # m/s: the most an engagement entered faster keeps flying
    accel_max: float = 3.0                   # m/s^2 on the commanded speed
    align_zero: float = math.radians(60.0)   # no speed with the target this far off the nose
    min_alt: float = 1.0                     # m: below it, never descend
    # Velocity controller
    kv: float = 2.0                          # 1/s: acceleration per m/s of horizontal velocity error
    ki: float = 0.5                          # 1/s^2: integral of the horizontal velocity error
    i_max: float = 3.0                       # m/s^2: limit of the horizontal integral term
    kv_z: float = 3.5                        # the vertical axis answers to thrust at once, so it can take
    ki_z: float = 2.0                        # higher gains: in forward flight the sim quad needs ~20 % less
    i_max_z: float = 5.0                     # than the hover thrust to hold altitude (body lift), and an
                                             # integrator at 0.5 took 9 s to find that out
    drag_k: float = 0.035                    # m/s^2 per (m/s)^2: feed-forward for the quadratic drag
                                             # (the sim quad: tan(pitch) = 0.0036 v^2, 19 deg at 10 m/s)
    a_h_max: float = 15.0                    # m/s^2: horizontal acceleration command limit
    tilt_max: float = math.radians(55.0)     # the thrust vector never leans further (ATC_ANGLE_MAX is 60)
    up_min: float = 0.15                     # vertical thrust, in g: never less (no free fall to zero)
    up_max: float = 3.5                      # ... and never more
    hover_thrust: float = 0.125              # MOT_THST_HOVER: normalised thrust that hovers
    gravity: float = 9.81
    view_margin: float = math.radians(22.0)  # keep the whole box this far inside the frame's top/bottom edge
    brake_el_full: float = math.radians(0.0)  # slowing down for the final approach: in full for a target at
    brake_el_none: float = math.radians(-10.0)  # or above this elevation, not at all at or below this one
    blend_tau: float = 1.0                   # s: the entry state fades into the guidance's
    alpha: float = 0.7                       # line-of-sight filter
    beta: float = 0.15
    stale: float = 0.4                       # s without a measurement = no box: keep straight on
    lost_timeout: float = 5.0                # s without a box before AutoFlight hands control back
                                             # (0 = never: the pilot's sticks / SB are the only way out)
    innovation_max: float = math.radians(25.0)  # the most a single box may move the line of sight
    gate_base: float = math.radians(6.0)     # a box this far from the predicted line of sight is a glitch ...
    gate_rate: float = math.radians(60.0)    # ... plus this per second since the last box we believed
    gate_count: int = 10                     # ... unless it keeps being there for this many frames
    cam_latency: float = 0.03                # s from the frame's arrival time back to its exposure


Vec3 = Tuple[float, float, float]            # NED


@dataclass
class Command:
    state: str                  # pursuit | commit | done | lost
    roll: float = 0.0
    pitch: float = 0.0          # MAVLink convention: nose up positive
    yaw: float = 0.0            # absolute, NED
    thrust: float = 0.0         # normalised (hover = Config.hover_thrust): SET_ATTITUDE_TARGET's thrust
    climb: float = 0.0          # m/s, up positive: the vertical speed asked for (for the log)
    v: float = 0.0              # commanded speed along the line of sight, m/s
    range: Optional[float] = None
    az: Optional[float] = None
    el: Optional[float] = None
    yaw_err: float = 0.0


class Guidance:
    def __init__(self, cfg: Config = Config(), cam: Camera = Camera()):
        self.cfg, self.cam = cfg, cam
        self.reset()

    def reset(self, vel: Optional[Vec3] = None, roll: Optional[float] = None,
              pitch: Optional[float] = None):
        """Start of an engagement. The entry state (velocity, attitude now) makes the first command
        what the pilot was flying, see the module docstring."""
        cfg = self.cfg
        self.az = self.el = None
        self.az_rate = self.el_rate = 0.0
        self.t_f = 0.0                       # time of the last measurement folded into the filter
        self.rejects = 0                     # consecutive boxes left out as glitches
        self.t_seen = None                   # its raw timestamp
        self.last_meas: Optional[Measurement] = None
        speed = None if vel is None else math.sqrt(sum(c * c for c in vel))
        self.v = None if speed is None else clamp(speed, 0.0, cfg.v_cap)
        self.v_cruise = clamp(max(cfg.v_max, speed or 0.0), cfg.v_max, cfg.v_cap)
        self.vel_entry = vel
        self.att_entry = None if pitch is None else (roll or 0.0, pitch)
        self.g0 = self.t0 = None             # the guidance's first desired velocity, and when
        self._att0 = None                    # the attitude computed on the first step
        self.integ = [0.0, 0.0, 0.0]
        self.vel_last: Vec3 = vel or (0.0, 0.0, 0.0)
        self.vdes_last: Vec3 = (0.0, 0.0, 0.0)
        self.t_prev = None
        self.commit_t0 = None
        self.commit_dur = cfg.commit_time
        self.commit = None                   # (az, el) frozen at commit
        self.last_yaw = None

    # -- measurement ------------------------------------------------------------------------------
    def _fold(self, meas: Measurement, att_at: Callable[[float], Optional[Attitude]]):
        att = att_at(meas.t - self.cfg.cam_latency)
        if att is None:
            return
        az, el = pixel_to_los(meas.cx, meas.cy, meas.fw, meas.fh, att, self.cam)
        if self.az is None:
            self.az, self.el, self.az_rate, self.el_rate = az, el, 0.0, 0.0
        else:
            dt = max(1e-3, meas.t - self.t_f)
            paz, pel = self.az + self.az_rate * dt, self.el + self.el_rate * dt
            gate = min(self.cfg.innovation_max, self.cfg.gate_base + self.cfg.gate_rate * dt)
            if (abs(wrap_pi(az - paz)) > gate or abs(el - pel) > gate) and self.rejects < self.cfg.gate_count:
                self.rejects += 1                     # a glitch, until proven otherwise
                return
            self.rejects = 0
            lim = self.cfg.innovation_max             # a box that jumps (the tracker re-initialised, or
            raz = clamp(wrap_pi(az - paz), -lim, lim)  # picked another object) is followed at a bounded
            rel = clamp(el - pel, -lim, lim)           # rate, not with a whip of the quad
            self.az = wrap_pi(paz + self.cfg.alpha * raz)
            self.el = pel + self.cfg.alpha * rel
            self.az_rate = clamp(self.az_rate + self.cfg.beta * raz / dt, -1.0, 1.0)
            self.el_rate = clamp(self.el_rate + self.cfg.beta * rel / dt, -1.0, 1.0)
        self.t_f, self.last_meas = meas.t, meas

    def range_estimate(self) -> Optional[float]:
        m, w = self.last_meas, self.cfg.target_width
        if m is None or not w:
            return None
        return self.cam.focal(m.fw) * w / max(m.bw, m.bh, 1.0)

    def _start_commit(self, now: float, az: float, el: float):
        """Fly the rest on the line of sight (az, el): long enough to cover the range there was, and a
        bit more (it brakes from the entry speed to v_through and runs slower than that at the end, so a
        conservative average speed is used)."""
        cfg = self.cfg
        self.commit_t0, self.commit = now, (az, el)
        rng = self.range_estimate()
        self.commit_dur = cfg.commit_time if rng is None else clamp(
            (rng + cfg.commit_overshoot) / max(0.75 * cfg.v_through, 0.5 * (self.v or 0.0)), cfg.commit_time, 8.0)

    def _commit_fraction(self) -> float:
        return self.cfg.commit_fraction_known if self.cfg.target_width else self.cfg.commit_fraction

    def _commit_range(self) -> float:
        """The range at which the box reaches the commit size (target size known), at least commit_range."""
        m, w = self.last_meas, self.cfg.target_width
        if m is None or not w:
            return self.cfg.commit_range
        return max(self.cfg.commit_range, self.cam.focal(m.fw) * w / (self._commit_fraction() * m.fw))

    def _near(self) -> bool:
        m = self.last_meas
        if m is None:
            return False
        rng = self.range_estimate()
        return (rng is not None and rng < self.cfg.near_range) or max(m.bw, m.bh) >= self.cfg.near_fraction * m.fw

    def _should_commit(self) -> bool:
        m = self.last_meas
        if m is None:
            return False
        rng = self.range_estimate()
        e = self.cfg.edge_fraction
        at_edge = not (e * m.fw <= m.cx <= (1 - e) * m.fw and e * m.fh <= m.cy <= (1 - e) * m.fh)
        return (rng is not None and rng < self._commit_range()) or \
            max(m.bw, m.bh) >= self._commit_fraction() * m.fw or (self._near() and at_edge)

    def _slow_range(self) -> float:
        """Where to start slowing down for the final approach: far enough to brake from the cruise
        speed at the acceleration limit (a quad that entered at 17 m/s needs ~50 m)."""
        cfg = self.cfg
        brake = (self.v_cruise ** 2 - cfg.v_through ** 2) / (2.0 * cfg.accel_max)
        return max(cfg.slow_range, self._commit_range() + brake + 5.0)

    # -- one step -----------------------------------------------------------------------------------
    def update(self, now: float, meas: Optional[Measurement],
               att_at: Callable[[float], Optional[Attitude]], att_now: Attitude,
               vel: Optional[Vec3] = None, alt: Optional[float] = None,
               speed: Optional[float] = None) -> Command:
        """vel: NED velocity now (m/s); without it `speed` (ground speed) along the heading is used."""
        cfg = self.cfg
        dt = 0.02 if self.t_prev is None else clamp(now - self.t_prev, 1e-3, 0.1)
        self.t_prev = now
        yaw_now = att_now[2]
        if vel is None:
            vel = self.vel_last if speed is None else (speed * math.cos(yaw_now), speed * math.sin(yaw_now), 0.0)
        self.vel_last = vel
        v_now = math.sqrt(vel[0] ** 2 + vel[1] ** 2 + vel[2] ** 2)
        if self.v is None:
            self.v = clamp(v_now, 0.0, cfg.v_cap)
            self.v_cruise = max(self.v_cruise, self.v)
        if meas is not None and meas.healthy and meas.t != self.t_seen:
            self.t_seen = meas.t
            self._fold(meas, att_at)

        if self.commit_t0 is None and self.az is not None and now - self.t_f > cfg.stale and self._near():
            self._start_commit(now, self.az, self.el)                # vanished close by: it is just ahead
        if self.commit_t0 is not None:
            state = "commit" if now - self.commit_t0 < self.commit_dur else "done"
        elif self.az is None or now - self.t_f > cfg.stale:
            state = "lost"
        else:
            state = "pursuit"

        # --- 1. the velocity to fly: along the line of sight (or straight on, level, with no box)
        rng = az = el = None
        if state == "lost":
            yaw = self.last_yaw if self.last_yaw is not None else yaw_now
            vh = math.hypot(self.vdes_last[0], self.vdes_last[1])
            if vh < 0.5 and self.last_yaw is None:                # never had a box: hold what we have
                vdes = (vel[0], vel[1], 0.0)
            else:
                heading = math.atan2(self.vdes_last[1], self.vdes_last[0]) if vh >= 0.5 else yaw
                vdes = (vh * math.cos(heading), vh * math.sin(heading), 0.0)
            yaw_err = wrap_pi(yaw - yaw_now)
            self.v = math.hypot(*vdes)
        else:
            lead = clamp(now - self.t_f, 0.0, 0.15)
            az = wrap_pi(self.az + self.az_rate * lead)
            el = clamp(self.el + self.el_rate * lead, -math.radians(70), math.radians(70))
            rng = self.range_estimate()
            if state == "pursuit" and self._should_commit():
                state = "commit"
                self._start_commit(now, az, el)
            if state in ("commit", "done"):
                az, el = self.commit
                yaw, v_goal = az, cfg.v_through
            else:
                # Near the vertical the azimuth means nothing: keep the heading.
                yaw = self.last_yaw if (abs(el) > math.radians(75) and self.last_yaw is not None) else az
                c0 = math.cos(cfg.align_zero)
                align = clamp((math.cos(wrap_pi(yaw - yaw_now)) - c0) / (1.0 - c0), 0.0, 1.0)
                v_goal = self.v_cruise * align
                if rng is not None:
                    slow, cr = self._slow_range(), self._commit_range()
                    v_slow = max(cfg.v_through, self.v_cruise * (rng - cr) / max(1e-3, slow - cr))
                    # braking tilts the nose up: only as much as the target's elevation allows
                    w = clamp((el - cfg.brake_el_none) / (cfg.brake_el_full - cfg.brake_el_none), 0.0, 1.0)
                    v_goal = min(v_goal, v_goal - w * (v_goal - min(v_goal, v_slow)))
                    v_goal = min(v_goal, self.v_cruise * align)
            yaw_err = wrap_pi(yaw - yaw_now)
            step = cfg.accel_max * dt
            self.v += clamp(v_goal - self.v, -step, step)
            vh_goal = self.v * math.cos(el)                          # the speed policy is on the 3D speed
            vh_ref = max(vh_goal, math.hypot(vel[0], vel[1]))        # the path angle follows what the quad does
            vd = clamp(-vh_ref * math.tan(el), -cfg.v_cap, cfg.v_cap)
            vdes = (vh_goal * math.cos(az), vh_goal * math.sin(az), vd)
        self.vdes_last = vdes if state != "lost" else self.vdes_last

        # --- 2. bumpless start: the velocity starts at the measured one, the attitude at the pilot's
        k = 1.0
        if self.vel_entry is not None:
            if self.g0 is None:
                self.g0, self.t0 = vdes, now
            k = math.exp(-(now - self.t0) / cfg.blend_tau)
            vdes = tuple(vdes[i] + (self.vel_entry[i] - self.g0[i]) * k for i in range(3))
        if alt is not None and alt < cfg.min_alt and vdes[2] > 0:
            vdes = (vdes[0], vdes[1], 0.0)                         # never descend towards the ground

        # --- 3. velocity controller -> desired thrust vector -> attitude and thrust
        g = cfg.gravity
        err = [vdes[i] - vel[i] for i in range(3)]
        kv = (cfg.kv, cfg.kv, cfg.kv_z)
        ki = (cfg.ki, cfg.ki, cfg.ki_z)
        lim = (cfg.i_max, cfg.i_max, cfg.i_max_z)
        for i in range(3):
            self.integ[i] = clamp(self.integ[i] + ki[i] * err[i] * dt, -lim[i], lim[i])
        a = [kv[i] * err[i] + self.integ[i] + cfg.drag_k * v_now * vel[i] for i in range(3)]
        ah = math.hypot(a[0], a[1])
        if ah > cfg.a_h_max:
            a[0], a[1] = a[0] * cfg.a_h_max / ah, a[1] * cfg.a_h_max / ah
        t_up = clamp(g - a[2], cfg.up_min * g, cfg.up_max * g)     # thrust acceleration, up
        t_n, t_e = a[0], a[1]
        th = math.hypot(t_n, t_e)
        if th > t_up * math.tan(cfg.tilt_max):
            t_n, t_e = t_n * t_up * math.tan(cfg.tilt_max) / th, t_e * t_up * math.tan(cfg.tilt_max) / th
        norm = math.sqrt(t_n * t_n + t_e * t_e + t_up * t_up)
        dn, de, dd = -t_n / norm, -t_e / norm, t_up / norm         # the body z axis, opposite to the thrust
        cy, sy = math.cos(yaw), math.sin(yaw)
        dx, dy = cy * dn + sy * de, -sy * dn + cy * de             # in the yaw frame
        pitch_c = math.atan2(dx, dd)
        roll_c = math.asin(clamp(-dy, -1.0, 1.0))
        thrust = clamp(cfg.hover_thrust * t_up / g, 0.02, 1.0)

        if self.att_entry is not None:
            # The attitude the pilot had fades into the computed one, so the first command is it.
            if self._att0 is None:
                self._att0 = (roll_c, pitch_c)
            roll_c += (self.att_entry[0] - self._att0[0]) * k
            pitch_c += (self.att_entry[1] - self._att0[1]) * k
        tilt_cap = max(cfg.tilt_max, abs(self.att_entry[1]) if self.att_entry else 0.0)
        pitch_c = clamp(pitch_c, -tilt_cap, tilt_cap)
        if state == "pursuit" and el is not None and self.last_meas is not None:
            m = self.last_meas
            f = self.cam.focal(m.fw)
            box_half = math.atan((m.bh / 2.0) / f)                                       # the box's own half height
            half = math.atan((m.fh / 2.0) / f) - cfg.view_margin - min(box_half, math.radians(20))
            lo, hi = el - self.cam.tilt - half, el - self.cam.tilt + half               # pitch window, camera tilt in
            if lo <= hi:
                pitch_c = clamp(clamp(pitch_c, lo, hi), -tilt_cap, tilt_cap)   # the tilt limit wins
        self.last_yaw = yaw
        return Command(state, roll_c, pitch_c, yaw, thrust, -vdes[2], self.v, rng, az, el, yaw_err)
