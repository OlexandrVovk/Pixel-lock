#!/usr/bin/env python3
"""Visual pursuit guidance for the FPV quad: from where the tracker sees the target in the image
to an ArduPilot attitude target. Pure maths, no I/O: tools/autoflight.py runs it,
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
  2. An alpha-beta filter smooths the line of sight (azimuth, elevation) and predicts it forward.
  3. Pure pursuit: yaw to the azimuth; horizontal speed through the pitch (a feed-forward from
     speed, quadratic like the drag, plus feedback on the measured ground speed when there is one);
     vertical speed
     v * tan(elevation), sent as "thrust" (ArduCopter reads SET_ATTITUDE_TARGET thrust as a climb
     rate: 0.5 holds altitude); roll stays zero (the quad turns with yaw).
  4. Speed policy: slow down while the target is off to the side; with a known target size the
     range follows from the box width and the approach slows down for a fly-through.
  5. Commit: close to the target the box grows out of the frame, so the last stretch is flown on
     the last good heading (to fly through a ring), then the guidance reports "done".
  6. No box (the target left the view, the tracker stalled): keep flying straight, on the last
     heading, with the speed and pitch of the last pursuit and the altitude held; pursuit resumes
     by itself when a box is back. The caller decides when to give up (`lost_timeout`).
  7. Bumpless start: entering GUIDED_NOGPS ArduPilot resets its attitude target to level, so the
     first command must be the attitude the pilot had, and the speed the pilot was flying is kept
     as the cruise speed (up to `v_cap`). `reset()` takes that entry state; the commands start at
     it and fade to the guidance's own over `blend_tau`.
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


def climb_to_thrust(climb: float, speed_up: float, speed_down: float) -> float:
    """ArduCopter (without GUID_OPTIONS bit 3) reads the thrust field of SET_ATTITUDE_TARGET as a
    climb rate: 0.5 holds altitude, 1.0 climbs at WP_SPD_UP, 0.0 descends at WP_SPD_DN."""
    if climb == 0.0:
        return 0.5
    span = speed_up if climb > 0 else speed_down
    return clamp(0.5 + climb / (2.0 * span), 0.0, 1.0)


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
    v_max: float = 8.0                       # m/s, horizontal
    v_through: float = 4.0                   # m/s, final approach when the range is known
    slow_range: float = 25.0                 # m: start slowing down (range known)
    commit_range: float = 6.0                # m: commit when the range is known and below this
    commit_fraction: float = 0.5             # box width / frame width: commit (range unknown)
    commit_time: float = 2.0                 # s flown blind on the last heading
    target_width: Optional[float] = None     # real size of the target in m, for the range
    v_cap: float = 20.0                      # m/s: the most an engagement entered faster keeps flying
    drag_c: float = 0.0036                   # feed-forward: tan(pitch) = drag_c * v^2 (the FPV quad:
                                             # ~19 deg at 10 m/s, ~14.5 deg at 8.3 m/s, in the sim)
    speed_kp: float = math.radians(1.5)      # extra pitch per m/s of speed error (measured speed)
    pitch_max: float = math.radians(50.0)
    blend_tau: float = 1.0                   # s: the entry attitude fades into the guidance's
    accel_max: float = 3.0                   # m/s^2 on the commanded speed
    align_zero: float = math.radians(60.0)   # no forward speed with the target this far off the nose
    climb_up_max: float = 3.0                # m/s
    climb_down_max: float = 2.0
    climb_floor_speed: float = 2.0           # vertical aiming works even while the speed is ~0
    min_alt: float = 1.0                     # m: below it, never descend
    alpha: float = 0.7                       # line-of-sight filter
    beta: float = 0.15
    stale: float = 0.4                       # s without a measurement = no box: keep straight on
    lost_timeout: float = 5.0                # s without a box before AutoFlight hands control back
                                             # (0 = never: the pilot's sticks / SB are the only way out)
    innovation_max: float = math.radians(25.0)  # the most a single box may move the line of sight
    cam_latency: float = 0.03                # s from the frame's arrival time back to its exposure


@dataclass
class Command:
    state: str                  # pursuit | commit | done | lost
    roll: float = 0.0
    pitch: float = 0.0          # MAVLink convention: nose up positive
    yaw: float = 0.0            # absolute, NED
    climb: float = 0.0          # m/s, up positive
    v: float = 0.0              # commanded horizontal speed, m/s
    range: Optional[float] = None
    az: Optional[float] = None
    el: Optional[float] = None
    yaw_err: float = 0.0


class Guidance:
    def __init__(self, cfg: Config = Config(), cam: Camera = Camera()):
        self.cfg, self.cam = cfg, cam
        self.reset()

    def reset(self, speed: Optional[float] = None, roll: Optional[float] = None,
              pitch: Optional[float] = None, climb: Optional[float] = None):
        """Start of an engagement. The entry state (ground speed, attitude, climb rate now) makes
        the first command what the pilot was flying, see the module docstring."""
        cfg = self.cfg
        self.az = self.el = None
        self.az_rate = self.el_rate = 0.0
        self.t_f = 0.0                       # time of the last measurement folded into the filter
        self.t_seen = None                   # its raw timestamp
        self.last_meas: Optional[Measurement] = None
        self.v = None if speed is None else clamp(speed, 0.0, cfg.v_cap)
        self.v_cruise = clamp(max(cfg.v_max, speed or 0.0), cfg.v_max, cfg.v_cap)
        self.entry = None if pitch is None else (roll or 0.0, pitch, climb or 0.0)
        self.g0 = self.t0 = None                 # the guidance's first command, and when
        self.t_prev = None
        self.commit_t0 = None
        self.commit = None                   # (yaw, climb) frozen at commit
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

    def _should_commit(self) -> bool:
        m = self.last_meas
        if m is None:
            return False
        rng = self.range_estimate()
        return (rng is not None and rng < self.cfg.commit_range) or \
            max(m.bw, m.bh) >= self.cfg.commit_fraction * m.fw

    # -- one step -----------------------------------------------------------------------------------
    def update(self, now: float, meas: Optional[Measurement],
               att_at: Callable[[float], Optional[Attitude]], att_now: Attitude,
               speed: Optional[float] = None, alt: Optional[float] = None) -> Command:
        cfg = self.cfg
        dt = 0.02 if self.t_prev is None else clamp(now - self.t_prev, 1e-3, 0.1)
        self.t_prev = now
        if self.v is None:
            self.v = clamp(speed or 0.0, 0.0, cfg.v_cap)
            self.v_cruise = max(self.v_cruise, self.v)
        if meas is not None and meas.healthy and meas.t != self.t_seen:
            self.t_seen = meas.t
            self._fold(meas, att_at)
        yaw_now = att_now[2]

        if self.commit_t0 is not None:
            state = "commit" if now - self.commit_t0 < cfg.commit_time else "done"
        elif self.az is None or now - self.t_f > cfg.stale:
            state = "lost"
        else:
            state = "pursuit"

        rng = None
        if state == "lost":
            # No box to steer by: straight on, last heading, last speed, altitude held.
            yaw = self.last_yaw if self.last_yaw is not None else yaw_now
            yaw_err, climb, v_goal, az, el = wrap_pi(yaw - yaw_now), 0.0, self.v, None, None
        else:
            lead = clamp(now - self.t_f, 0.0, 0.15)
            az = wrap_pi(self.az + self.az_rate * lead)
            el = clamp(self.el + self.el_rate * lead, -math.radians(70), math.radians(70))
            rng = self.range_estimate()
            if state == "pursuit" and self._should_commit():
                self.commit_t0, state = now, "commit"
                self.commit = (az, self._climb(max(self.v, cfg.climb_floor_speed), el, alt))
            if state in ("commit", "done"):
                yaw, climb = self.commit
                v_goal, yaw_err = cfg.v_through, wrap_pi(yaw - yaw_now)
            else:
                yaw, yaw_err = az, wrap_pi(az - yaw_now)
                c0 = math.cos(cfg.align_zero)
                align = clamp((math.cos(yaw_err) - c0) / (1.0 - c0), 0.0, 1.0)
                v_goal = self.v_cruise * align
                if rng is not None:
                    slow = self._slow_range()
                    v_goal = min(v_goal, max(cfg.v_through, self.v_cruise * (rng - cfg.commit_range)
                                             / max(1e-3, slow - cfg.commit_range)))
                climb = self._climb(max(self.v, cfg.climb_floor_speed), el, alt)
        step = cfg.accel_max * dt
        self.v += clamp(v_goal - self.v, -step, step)
        pitch_mag = math.atan(cfg.drag_c * self.v * self.v)
        if speed is not None:
            pitch_mag += cfg.speed_kp * clamp(self.v - speed, -4.0, 6.0)
        roll_c, pitch_c, limit = 0.0, -pitch_mag, cfg.pitch_max
        if self.entry is not None:
            # Bumpless start: begin at the attitude and climb rate the pilot had, fade to ours.
            if self.g0 is None:
                self.g0, self.t0 = (roll_c, pitch_c, climb), now
            k = math.exp(-(now - self.t0) / cfg.blend_tau)
            roll_c += (self.entry[0] - self.g0[0]) * k
            pitch_c += (self.entry[1] - self.g0[1]) * k
            climb += (self.entry[2] - self.g0[2]) * k
            limit = max(limit, abs(self.entry[1]))
            if alt is not None and alt < cfg.min_alt and climb < 0:
                climb = 0.0
        pitch_c = clamp(pitch_c, -limit, 0.5 * limit)
        self.last_yaw = yaw
        return Command(state, roll_c, pitch_c, yaw, climb, self.v, rng, az, el, yaw_err)

    def _slow_range(self) -> float:
        """Where to start slowing down for the final approach: far enough to brake from the cruise
        speed at the acceleration limit (a quad that entered at 17 m/s needs ~50 m)."""
        cfg = self.cfg
        brake = (self.v_cruise ** 2 - cfg.v_through ** 2) / (2.0 * cfg.accel_max)
        return max(cfg.slow_range, cfg.commit_range + brake + 5.0)

    def _climb(self, v: float, el: float, alt: Optional[float]) -> float:
        cfg = self.cfg
        climb = clamp(v * math.tan(el), -cfg.climb_down_max, cfg.climb_up_max)
        if alt is not None and alt < cfg.min_alt and climb < 0:
            climb = 0.0
        return climb
