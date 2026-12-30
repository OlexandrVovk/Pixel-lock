#!/usr/bin/env python3
"""Unit tests of tools/guidance.py (standard library only):  python tools/test_guidance.py"""
import math
import os
import random
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from types import SimpleNamespace  # noqa: E402

from autoflight import AutoFlight, TrackerSource  # noqa: E402
from guidance import (Camera, Config, Guidance, Measurement, dcm, euler_to_quat,  # noqa: E402
                      los_to_pixel, pixel_to_los, wrap_pi)

FW, FH = 640, 480
CAM = Camera()
D = math.radians


def level_ned_los(az, el):
    """Both are what a *world-fixed* direction is; an observer's attitude must not change them."""
    return az, el


class Geometry(unittest.TestCase):
    def test_centre_pixel_looks_30_deg_above_the_nose(self):
        az, el = pixel_to_los(FW / 2, FH / 2, FW, FH, (0.0, 0.0, D(40)), CAM)
        self.assertAlmostEqual(az, D(40), places=9)
        self.assertAlmostEqual(el, D(30), places=9)

    def test_nose_down_30_makes_the_centre_look_level(self):
        az, el = pixel_to_los(FW / 2, FH / 2, FW, FH, (0.0, D(-30), D(10)), CAM)
        self.assertAlmostEqual(el, 0.0, places=9)
        self.assertAlmostEqual(az, D(10), places=9)

    def test_pixel_right_of_centre_is_clockwise(self):
        f = CAM.focal(FW)
        az, el = pixel_to_los(FW / 2 + f * math.tan(D(10)), FH / 2, FW, FH, (0.0, D(-30), 0.0), CAM)
        self.assertAlmostEqual(az, D(10), places=2)      # level camera: ~10 deg right (small elevation skew)
        self.assertGreater(az, 0)

    def test_pixel_below_centre_looks_lower(self):
        _, el0 = pixel_to_los(FW / 2, FH / 2, FW, FH, (0, 0, 0), CAM)
        _, el1 = pixel_to_los(FW / 2, FH / 2 + 100, FW, FH, (0, 0, 0), CAM)
        self.assertLess(el1, el0)

    def test_roundtrip_pixel_los_pixel(self):
        rnd = random.Random(1)
        for _ in range(500):
            att = (rnd.uniform(-1.0, 1.0), rnd.uniform(-1.0, 1.0), rnd.uniform(-math.pi, math.pi))
            u, v = rnd.uniform(0, FW), rnd.uniform(0, FH)
            az, el = pixel_to_los(u, v, FW, FH, att, CAM)
            u2, v2 = los_to_pixel(az, el, FW, FH, att, CAM)
            self.assertAlmostEqual(u, u2, places=6)
            self.assertAlmostEqual(v, v2, places=6)

    def test_a_fixed_point_in_the_sky_gives_the_same_los_from_any_attitude(self):
        """The point of derotation: roll, pitch and yaw of the drone drop out of the line of sight."""
        rnd = random.Random(2)
        az0, el0 = D(75), D(8)
        n = 0
        for _ in range(500):
            att = (rnd.uniform(-0.8, 0.8), rnd.uniform(-0.8, 0.5), az0 + rnd.uniform(-0.9, 0.9))
            px = los_to_pixel(az0, el0, FW, FH, att, CAM)
            if px is None or not (0 <= px[0] < FW and 0 <= px[1] < FH):
                continue                                   # not in this view
            az, el = pixel_to_los(*px, FW, FH, att, CAM)
            self.assertAlmostEqual(wrap_pi(az - az0), 0.0, places=6)
            self.assertAlmostEqual(el, el0, places=6)
            n += 1
        self.assertGreater(n, 100)

    def test_focal_length(self):
        self.assertAlmostEqual(CAM.focal(640), 320 / math.tan(D(55)), places=9)
        self.assertAlmostEqual(CAM.focal(640), 224.0, delta=0.2)


class Quaternion(unittest.TestCase):
    def test_unit_length_and_known_values(self):
        rnd = random.Random(3)
        for _ in range(100):
            q = euler_to_quat(rnd.uniform(-3, 3), rnd.uniform(-1.5, 1.5), rnd.uniform(-3, 3))
            self.assertAlmostEqual(sum(c * c for c in q), 1.0, places=12)
        w, x, y, z = euler_to_quat(0, 0, D(90))
        self.assertAlmostEqual(w, math.cos(D(45)))
        self.assertAlmostEqual(z, math.sin(D(45)))
        w, x, y, z = euler_to_quat(0, D(-20), 0)             # nose down: rotation about +y by -20 deg
        self.assertAlmostEqual(y, math.sin(D(-10)))

    def test_roundtrip_with_the_standard_euler_extraction(self):
        w, x, y, z = euler_to_quat(D(10), D(-25), D(130))
        roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
        pitch = math.asin(2 * (w * y - z * x))
        yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
        self.assertAlmostEqual(roll, D(10), places=9)
        self.assertAlmostEqual(pitch, D(-25), places=9)
        self.assertAlmostEqual(yaw, D(130), places=9)


def make_measurement(t, az, el, att, bw=30.0, bh=30.0, healthy=True):
    u, v = los_to_pixel(az, el, FW, FH, att, CAM)
    return Measurement(t, u, v, bw, bh, FW, FH, healthy)


def speed_of(vel):
    return math.sqrt(sum(c * c for c in vel))


class Pursuit(unittest.TestCase):
    """Single-step behaviour of the guidance (the closed loop is below, on a point-mass quad)."""

    def setUp(self):
        self.cfg = Config(cam_latency=0.0)
        self.g = Guidance(self.cfg, CAM)
        self.att = (0.0, 0.0, D(30))
        self.at = lambda t: self.att

    def step(self, t, meas, vel=(0.0, 0.0, 0.0), alt=10.0, g=None, att=None):
        at = (lambda tt: att) if att else self.at
        return (g or self.g).update(t, meas, at, att or self.att, vel=vel, alt=alt)

    def run_for(self, seconds, az=D(35), el=0.0, vel=(0.0, 0.0, 0.0), att=None, g=None, **kw):
        cmd = None
        for k in range(int(seconds * 50)):
            t = k * 0.02
            cmd = self.step(t, make_measurement(t, az, el, att or self.att, **kw), vel=vel, att=att, g=g)
        return cmd

    def test_yaw_follows_the_azimuth_and_the_quad_leans_forward_to_go(self):
        cmd = self.run_for(1.2, vel=(3.0, 2.0, 0.0))
        self.assertEqual(cmd.state, "pursuit")
        self.assertAlmostEqual(cmd.yaw, D(35), delta=D(0.5))
        self.assertLess(cmd.pitch, 0)                                  # nose down
        self.assertGreater(cmd.v, 0)

    def test_speed_rises_at_the_acceleration_limit(self):
        speeds = []
        for k in range(100):
            t = k * 0.02
            speeds.append(self.step(t, make_measurement(t, D(30), 0.0, self.att)).v)
        self.assertAlmostEqual(speeds[-1], 6.0, delta=0.3)             # 2 s at 3 m/s^2
        self.assertLessEqual(max(b - a for a, b in zip(speeds, speeds[1:])), 3.0 * 0.02 + 1e-9)

    def test_no_speed_when_the_target_is_far_off_the_nose(self):
        cmd = self.run_for(4.0, az=D(30 + 80))
        self.assertAlmostEqual(cmd.v, 0.0, places=6)
        self.assertGreater(cmd.yaw_err, D(70))

    def test_hover_thrust_and_a_level_quad_when_there_is_nothing_to_do(self):
        cmd = None
        for k in range(150):                                           # hovering, no box ever: nothing to do
            cmd = self.step(k * 0.02, None)
        self.assertAlmostEqual(cmd.thrust, self.cfg.hover_thrust, delta=0.003)
        self.assertAlmostEqual(cmd.roll, 0.0, delta=D(1))
        self.assertAlmostEqual(cmd.pitch, 0.0, delta=D(1))

    def test_a_target_below_means_a_dive_and_above_a_climb(self):
        level = (0.0, 8.0, 0.0)
        down = self.run_for(1.5, az=D(90), el=D(-30), vel=level, att=(0.0, D(-25), D(90)))
        g2 = Guidance(self.cfg, CAM)
        up = self.run_for(1.5, az=D(90), el=D(30), vel=level, att=(0.0, D(-25), D(90)), g=g2)
        self.assertGreater(down.climb * -1, 0)                         # desired vertical speed: down
        self.assertLess(down.thrust, self.cfg.hover_thrust)            # less than hover: it falls onto the line of sight
        self.assertGreater(up.climb, 0)
        self.assertGreater(up.thrust, self.cfg.hover_thrust)

    def test_nothing_in_the_vertical_channel_is_capped_at_a_climb_rate(self):
        """The first version asked for at most -2 m/s: 8 m/s at a target 60 deg below wants -14."""
        cmd = self.run_for(1.5, az=D(90), el=D(-60), vel=(0.0, 8.0, 0.0), att=(0.0, D(-40), D(90)))
        self.assertLess(cmd.climb, -5.0)

    def test_no_descent_below_the_minimum_altitude(self):
        cmd = None
        for k in range(100):
            t = k * 0.02
            cmd = self.step(t, make_measurement(t, D(30), D(-20), self.att), vel=(0.0, 5.0, 0.0), alt=0.5)
        self.assertGreaterEqual(cmd.climb, 0.0)

    def braking_case(self, box, steps=100):
        """15 m/s towards a target 35 deg below, with a cruise speed of 4 m/s: a hard braking demand."""
        g = Guidance(self.cfg, CAM)
        att = (0.0, D(-35), D(90))
        g.reset(vel=(0.0, 15.0, 0.0))
        g.v_cruise = 4.0
        cmd = None
        for k in range(steps):
            t = k * 0.02
            cmd = g.update(t, make_measurement(t, D(90), D(-35), att, bw=box, bh=box), lambda tt: att, att,
                           vel=(0.0, 15.0, 0.0), alt=60.0)
        return cmd

    def test_far_away_the_pitch_keeps_the_target_in_the_frame(self):
        """Braking tilts the nose up, and a target well below the horizon then leaves the bottom of the
        frame (the camera looks 30 deg above the nose): the pitch window forbids it while it is far."""
        cmd = self.braking_case(box=30.0)                              # 5 % of the frame: far
        half = math.atan((FH / 2) / CAM.focal(FW)) - self.cfg.view_margin
        self.assertLessEqual(cmd.pitch, D(-35) - CAM.tilt + half + 1e-9)
        self.assertLess(cmd.pitch, D(-25))                             # still well nose down

    def test_when_braking_is_blocked_the_path_angle_still_follows_the_line_of_sight(self):
        """Slowing the 3D speed along the line of sight also slowed the descent; with the nose held
        down by the window the horizontal speed stays, so the dive must get steeper instead (the first
        thrust version arrived 5 m high from 40 m up because of this)."""
        cmd = self.braking_case(box=30.0, steps=400)                    # 15 m/s towards a target 35 deg below
        self.assertAlmostEqual(-cmd.climb, 15.0 * math.tan(D(35)), delta=0.8)   # vd = vh * tan(35 deg), ~10.5 m/s

    def test_a_target_that_vanishes_close_by_is_just_ahead_not_lost(self):
        near = Guidance(self.cfg, CAM)
        far = Guidance(self.cfg, CAM)
        out = {}
        for name, g, box in (("near", near, 120.0), ("far", far, 30.0)):
            for k in range(30):
                t = k * 0.02
                g.update(t, make_measurement(t, D(35), 0.0, self.att, bw=box, bh=box), self.at, self.att,
                         vel=(3.0, 2.0, 0.0), alt=10.0)
            out[name] = g.update(1.5, None, self.at, self.att, vel=(3.0, 2.0, 0.0), alt=10.0)   # 0.9 s without a box
        self.assertEqual(out["near"].state, "commit")                  # keeps flying along the last line of sight
        self.assertAlmostEqual(out["near"].yaw, D(35), delta=D(0.5))
        self.assertEqual(out["far"].state, "lost")                     # far away it may be a tracker failure

    def test_a_close_box_reaching_the_frame_edge_commits(self):
        g = Guidance(self.cfg, CAM)
        cmd = None
        for k in range(30):
            t = k * 0.02
            m = make_measurement(t, D(35), 0.0, self.att, bw=100.0, bh=100.0)
            m.cy = 470.0                                               # at the bottom edge of a 480 px frame
            cmd = g.update(t, m, self.at, self.att, vel=(3.0, 2.0, 0.0), alt=10.0)
        self.assertEqual(cmd.state, "commit")

    def test_no_box_means_straight_on_not_levelling_out(self):
        last = None
        for k in range(60):
            t = k * 0.02
            last = self.step(t, make_measurement(t, D(35), 0.0, self.att), vel=(5.0, 3.0, 0.0))
        self.assertEqual(self.step(1.2 + 0.2, None, vel=(5.0, 3.0, 0.0)).state, "pursuit")   # 0.2 s: still fresh
        cmd = self.step(1.2 + 0.5, None, vel=(5.0, 3.0, 0.0))
        self.assertEqual(cmd.state, "lost")
        self.assertAlmostEqual(cmd.yaw, last.yaw, places=9)           # the last heading, held
        self.assertAlmostEqual(cmd.climb, 0.0, places=6)              # level: no climb, no dive
        self.assertLess(cmd.pitch, -D(2))                             # still leaning forward: it keeps going
        later = self.step(1.2 + 3.0, None, vel=(5.0, 3.0, 0.0))
        self.assertEqual(later.state, "lost")
        self.assertAlmostEqual(later.v, cmd.v, delta=0.05)            # the same speed, for as long as it lasts

    def test_pursuit_resumes_by_itself_when_a_box_is_back(self):
        for k in range(60):
            t = k * 0.02
            self.step(t, make_measurement(t, D(35), 0.0, self.att), vel=(5.0, 3.0, 0.0))
        self.assertEqual(self.step(3.0, None, vel=(5.0, 3.0, 0.0)).state, "lost")
        cmd = self.step(3.02, make_measurement(3.02, D(40), 0.0, self.att), vel=(5.0, 3.0, 0.0))
        self.assertEqual(cmd.state, "pursuit")
        self.assertGreater(cmd.yaw, D(35))                            # and it steers at the new box

    def test_a_box_that_jumps_moves_the_line_of_sight_at_a_bounded_rate(self):
        for k in range(30):
            t = k * 0.02
            self.step(t, make_measurement(t, D(30), 0.0, self.att))
        cmd = self.step(0.6, make_measurement(0.6, D(110), 0.0, self.att))
        self.assertLess(wrap_pi(cmd.az - D(30)), D(20))               # not a whip to 110 deg in one frame
        for k in range(70):                                           # a glitch is believed after 10 frames, then it is a move
            t = 0.62 + k * 0.02
            cmd = self.step(t, make_measurement(t, D(110), 0.0, self.att))
        self.assertAlmostEqual(cmd.az, D(110), delta=D(2))            # but it gets there within 1.5 s

    def test_a_single_glitch_box_is_left_out(self):
        """The real tracker once threw a box 15 deg off the ring 8 m before it, and the commit froze it."""
        for k in range(30):
            t = k * 0.02
            self.step(t, make_measurement(t, D(30), 0.0, self.att))
        glitch = self.step(0.6, make_measurement(0.6, D(45), 0.0, self.att))
        self.assertAlmostEqual(glitch.az, D(30), delta=D(1.0))        # not followed
        back = self.step(0.62, make_measurement(0.62, D(30), 0.0, self.att))
        self.assertAlmostEqual(back.az, D(30), delta=D(1.0))

    def test_boxes_that_stay_elsewhere_are_followed_in_the_end(self):
        for k in range(30):
            t = k * 0.02
            self.step(t, make_measurement(t, D(30), 0.0, self.att))
        cmd = None
        for k in range(60):                                           # 1.2 s at the new place: it was the target
            t = 0.6 + k * 0.02
            cmd = self.step(t, make_measurement(t, D(45), 0.0, self.att))
        self.assertAlmostEqual(cmd.az, D(45), delta=D(2.0))

    def test_unhealthy_measurements_are_ignored(self):
        self.step(0.0, make_measurement(0.0, D(30), 0.0, self.att))
        for k in range(1, 40):
            t = k * 0.02
            cmd = self.step(t, make_measurement(t, D(30), 0.0, self.att, healthy=False))
        self.assertEqual(cmd.state, "lost")

    def test_the_azimuth_comes_from_the_attitude_at_the_frame_time(self):
        """Frame taken while yawed 30 deg, command computed after the drone turned on to 50 deg."""
        frame_att = (0.0, 0.0, D(30))
        meas = make_measurement(1.0, D(60), D(0), frame_att)
        g = Guidance(self.cfg, CAM)
        cmd = g.update(1.02, meas, lambda t: frame_att, (0.0, 0.0, D(50)), vel=(0.0, 0.0, 0.0), alt=10.0)
        self.assertAlmostEqual(cmd.az, D(60), delta=D(0.01))
        self.assertAlmostEqual(cmd.yaw_err, D(10), delta=D(0.01))

    def test_range_from_the_box_width(self):
        cfg = Config(cam_latency=0.0, target_width=8.0)
        g = Guidance(cfg, CAM)
        f = CAM.focal(FW)
        g.update(0.0, make_measurement(0.0, D(30), 0.0, self.att, bw=40, bh=40), self.at, self.att, vel=(0, 0, 0), alt=10.0)
        self.assertAlmostEqual(g.range_estimate(), f * 8.0 / 40, places=6)

    def test_commit_freezes_the_line_of_sight_then_reports_done(self):
        cfg = Config(cam_latency=0.0, target_width=8.0, commit_time=1.0)
        g = Guidance(cfg, CAM)
        f = CAM.focal(FW)
        states, yaws = [], []
        for k in range(600):
            t = k * 0.02
            rng = max(1.0, 30.0 - 5.0 * t)                           # closing at 5 m/s: 6 m at t = 4.8 s
            w = f * 8.0 / rng
            # the target keeps drifting to the right while committed: the command must not follow
            az = D(30) if rng > cfg.commit_range else D(30) + D(2) * (t - 4.8)
            cmd = g.update(t, make_measurement(t, az, 0.0, self.att, bw=w, bh=w), self.at, self.att,
                           vel=(4.0, 2.5, 0.0), alt=10.0)
            states.append(cmd.state)
            if cmd.state == "commit":
                yaws.append(cmd.yaw)
        self.assertIn("commit", states)
        self.assertEqual(states[-1], "done")
        self.assertTrue(states.index("commit") < states.index("done"))
        self.assertLess(max(yaws) - min(yaws), 1e-9)

    def test_known_range_slows_the_approach_down(self):
        cfg = Config(cam_latency=0.0, target_width=8.0)
        g = Guidance(cfg, CAM)
        f = CAM.focal(FW)
        for k in range(300):
            t = k * 0.02
            w = f * 8.0 / 18.0                                        # 18 m away, not yet committed (that is at 14 m)
            cmd = g.update(t, make_measurement(t, D(30), 0.0, self.att, bw=w, bh=w), self.at, self.att,
                           vel=(3.5, 2.0, 0.0), alt=10.0)
        self.assertEqual(cmd.state, "pursuit")
        self.assertAlmostEqual(cmd.v, cfg.v_through, places=6)

    def test_reset_starts_from_the_current_speed(self):
        g = Guidance(self.cfg, CAM)
        g.reset(vel=(0.0, 12.0, 0.0))
        self.assertEqual(g.v, 12.0)                                    # not cut down to v_max
        self.assertEqual(g.v_cruise, 12.0)
        g.reset(vel=(0.0, 0.0, 3.0))
        self.assertEqual((g.v, g.v_cruise), (3.0, self.cfg.v_max))     # slow entry: the normal cruise
        g.reset(vel=(30.0, 0.0, 0.0))
        self.assertEqual((g.v, g.v_cruise), (self.cfg.v_cap, self.cfg.v_cap))

    def test_entry_speed_is_kept_as_the_cruise_speed(self):
        g = Guidance(self.cfg, CAM)
        g.reset(vel=(0.0, 16.0, 0.0), roll=0.0, pitch=-0.7)
        cmd = self.run_for(4.0, az=D(90), vel=(0.0, 16.0, 0.0), att=(0.0, -0.7, D(90)), g=g)
        self.assertAlmostEqual(cmd.v, 16.0, places=6)                  # not slowed to 8 m/s

    def test_the_first_command_is_the_attitude_the_pilot_had(self):
        """The complaint: entering GUIDED_NOGPS the quad levelled itself and the target left the view."""
        g = Guidance(self.cfg, CAM)
        entry_att, vel = (0.12, -0.65), (0.0, 15.0, 3.0)
        g.reset(vel=vel, roll=entry_att[0], pitch=entry_att[1])
        att = (entry_att[0], entry_att[1], D(90))
        first = g.update(0.0, make_measurement(0.0, D(90), 0.0, att), lambda t: att, att, vel=vel, alt=30.0)
        self.assertAlmostEqual(first.roll, entry_att[0], places=9)
        self.assertAlmostEqual(first.pitch, entry_att[1], places=9)
        prev = first                                                   # ... and no step anywhere on the way on
        for k in range(1, 300):
            t = k * 0.02
            cmd = g.update(t, make_measurement(t, D(90), 0.0, att), lambda tt: att, att, vel=vel, alt=30.0)
            self.assertLess(abs(cmd.pitch - prev.pitch), D(2.0))
            self.assertLess(abs(cmd.roll - prev.roll), D(2.0))
            prev = cmd

    def test_a_pitch_beyond_the_limit_is_still_reproduced_at_entry(self):
        g = Guidance(self.cfg, CAM)
        g.reset(vel=(0.0, 16.0, 0.0), roll=0.0, pitch=-D(58))          # more than tilt_max (55 deg)
        att = (0.0, -D(58), D(90))
        first = g.update(0.0, make_measurement(0.0, D(90), D(-20), att), lambda t: att, att, vel=(0.0, 16.0, 0.0), alt=30.0)
        self.assertAlmostEqual(first.pitch, -D(58), places=9)

    def test_a_fast_entry_starts_slowing_down_earlier(self):
        g = Guidance(self.cfg, CAM)
        slow = g._slow_range()
        g.reset(vel=(0.0, 17.0, 0.0))
        self.assertGreater(g._slow_range(), 40.0)
        self.assertGreater(g._slow_range(), slow)

    def test_the_commands_stay_inside_the_limits(self):
        for el in (-70, -40, 0, 40, 70):
            for v in (0.0, 8.0, 20.0):
                g = Guidance(self.cfg, CAM)
                att = (0.0, D(-20), D(90))
                cmd = self.run_for(2.0, az=D(90), el=D(el), vel=(0.0, v, 0.0), att=att, g=g)
                self.assertLessEqual(abs(cmd.roll), self.cfg.tilt_max + 1e-9)
                self.assertLessEqual(abs(cmd.pitch), self.cfg.tilt_max + 1e-9)
                self.assertTrue(0.0 < cmd.thrust <= 1.0, cmd)


# ----------------------------------------------------------------------------------------------
# Closed loop on a point-mass quad: gravity, quadratic drag, lags in attitude and thrust, a delayed
# velocity measurement, a 30 Hz tracker. It is not the Gazebo quad, and that is the point: the same
# law must work with a model that is wrong by a good margin (hover thrust, drag, delay).
# ----------------------------------------------------------------------------------------------
class PointMassQuad:
    g = 9.81

    def __init__(self, pos, vel, att, hover=0.125, k_drag=0.040, tau_att=0.08, tau_thr=0.05):
        self.p, self.v, self.att = list(pos), list(vel), list(att)
        self.hover, self.k_drag, self.tau_att, self.tau_thr = hover, k_drag, tau_att, tau_thr
        self.thr = hover
        self.cmd = (att[0], att[1], att[2], hover)

    def step(self, dt):
        r, p, y, thr_c = self.cmd
        ka = 1 - math.exp(-dt / self.tau_att)
        self.att[0] += (r - self.att[0]) * ka
        self.att[1] += (p - self.att[1]) * ka
        self.att[2] += wrap_pi(y - self.att[2]) * ka
        self.thr += (thr_c - self.thr) * (1 - math.exp(-dt / self.tau_thr))
        a_t = self.g * (self.thr / self.hover) / max(0.1, math.cos(r) * math.cos(p))   # ArduPilot's angle boost
        R = dcm(*self.att)
        sp = speed_of(self.v)
        a = [-a_t * R[0][2] - self.k_drag * sp * self.v[0],
             -a_t * R[1][2] - self.k_drag * sp * self.v[1],
             -a_t * R[2][2] + self.g - self.k_drag * sp * self.v[2]]
        for i in range(3):
            self.v[i] += a[i] * dt
            self.p[i] += self.v[i] * dt


def fly_through(pos, vel, att, target=(0.0, 100.0, -4.7), width=7.78, hover=0.125, k_drag=0.040, vel_delay=0.10,
                t_max=40.0):
    """Fly at the target until the guidance is done, return (lateral, vertical) miss in the target's
    plane (across the east axis) or None if the quad never got there."""
    cfg = Config(target_width=width, cam_latency=0.0)
    quad = PointMassQuad(pos, vel, att, hover=hover, k_drag=k_drag)
    g = Guidance(cfg, CAM)
    hist, vhist = [], []
    dt, t, next_ctl, next_trk = 0.005, 0.0, 0.0, 0.0
    att_at = lambda tt: next(((a[1], a[2], a[3]) for a in reversed(hist[-400:]) if a[0] <= tt), (0.0, 0.0, 0.0))
    first, meas, miss, prev = True, None, None, list(quad.p)
    while t < t_max:
        hist.append((t, quad.att[0], quad.att[1], quad.att[2]))
        vhist.append((t, tuple(quad.v)))
        if t >= next_trk:
            next_trk += 1 / 30.0
            dn, de, dd = target[0] - quad.p[0], target[1] - quad.p[1], target[2] - quad.p[2]
            dist = math.sqrt(dn * dn + de * de + dd * dd)
            px = los_to_pixel(math.atan2(de, dn), math.atan2(-dd, math.hypot(dn, de)), FW, FH, tuple(quad.att), CAM)
            if px is not None and 0 <= px[0] < FW and 0 <= px[1] < FH:
                size = CAM.focal(FW) * width / dist
                meas = Measurement(t, px[0], px[1], size, size, FW, FH, True)
            else:
                meas = None                                           # out of the frame: no box
        if t >= next_ctl:
            next_ctl += 0.02
            vm = next((v for tt, v in reversed(vhist[-100:]) if tt <= t - vel_delay), tuple(quad.v))
            if first:
                g.reset(vel=vm, roll=quad.att[0], pitch=quad.att[1])
                first = False
            c = g.update(t, meas, att_at, tuple(quad.att), vel=vm, alt=-quad.p[2])
            quad.cmd = (c.roll, c.pitch, c.yaw, c.thrust)
            if c.state == "done":
                break
        quad.step(dt)
        t += dt
        if miss is None and prev[1] < target[1] <= quad.p[1]:
            k = (target[1] - prev[1]) / (quad.p[1] - prev[1])
            miss = (prev[0] + k * (quad.p[0] - prev[0]) - target[0], -(prev[2] + k * (quad.p[2] - prev[2]) - target[2]))
        prev = list(quad.p)
        if quad.p[2] > -0.05:
            break                                                     # the ground
    return miss


def level_pitch(v, k=0.040):
    return -math.atan(k * v * v / 9.81)


class ClosedLoop(unittest.TestCase):
    """The ring is 6.7 m across: about 3.1 m of radius is usable for a quad."""
    EAST = D(90)

    def check(self, miss, limit=2.0):
        self.assertIsNotNone(miss, "never reached the target's plane")
        self.assertLess(math.hypot(*miss), limit, miss)

    def test_from_40_m_up_the_quad_dives_onto_the_ring(self):
        """The first version crossed the ring 29.6 m too high from here (Gazebo, same geometry)."""
        self.check(fly_through((0, 0, -40), (0, 11, 0), (0, level_pitch(11), self.EAST), t_max=40))

    def test_from_25_m_up(self):
        self.check(fly_through((0, 0, -25), (0, 11, 0), (0, level_pitch(11), self.EAST)))

    def test_level_with_the_ring(self):
        self.check(fly_through((0, 0, -6), (0, 11, 0), (0, level_pitch(11), self.EAST)), limit=1.0)

    def test_a_sideways_drift_is_cancelled(self):
        """Heading east, but moving 8 m/s north as well: the old law had no lateral channel at all."""
        self.check(fly_through((0, 0, -15), (8, 8, 0), (0, level_pitch(11), self.EAST)), limit=1.0)

    def test_entering_a_steep_dive(self):
        self.check(fly_through((0, 0, -40), (0, 11, 11), (0, D(-45), self.EAST)))

    def test_from_a_hover(self):
        self.check(fly_through((0, 0, -30), (0, 0, 0), (0, 0, self.EAST)))

    def test_a_target_above(self):
        self.check(fly_through((0, 0, -2), (0, 11, 0), (0, level_pitch(11), self.EAST), target=(0, 100, -30)), limit=1.0)

    def test_30_m_off_the_line(self):
        self.check(fly_through((30, 0, -10), (0, 11, 0), (0, level_pitch(11), self.EAST)), limit=1.0)

    def test_entering_fast(self):
        self.check(fly_through((0, 0, -20), (0, 18, 0), (0, level_pitch(18), self.EAST)), limit=1.0)

    def test_with_a_model_that_is_wrong(self):
        """Hover thrust 12 % off, drag 30 % off, velocity 0.25 s late."""
        for hover, k, delay in ((0.140, 0.052, 0.25), (0.110, 0.028, 0.10), (0.125, 0.040, 0.25)):
            self.check(fly_through((0, 0, -40), (0, 11, 0), (0, level_pitch(11, k), self.EAST), hover=hover,
                                   k_drag=k, vel_delay=delay), limit=3.0)


class StickHandover(unittest.TestCase):
    """The pilot takes over by moving a stick; letting go right after SB is not that."""

    def setUp(self):
        self.tel = SimpleNamespace(rc=[1500, 1250, 1500, 1500] + [1500] * 14,
                                   rcmap={"RCMAP_ROLL": 1, "RCMAP_PITCH": 2, "RCMAP_YAW": 4, "RCMAP_THROTTLE": 3})
        self.af = AutoFlight(self.tel, None)
        self.af.t_engage = 100.0

    def test_releasing_the_stick_within_the_grace_period_is_not_a_takeover(self):
        self.assertFalse(self.af._sticks_moved(100.1))
        self.tel.rc[1] = 1500                                          # the pitch stick springs back
        self.assertFalse(self.af._sticks_moved(100.5))
        self.assertFalse(self.af._sticks_moved(102.0))                 # and that is the new reference

    def test_moving_a_stick_after_the_grace_period_is_a_takeover(self):
        self.assertFalse(self.af._sticks_moved(100.1))
        self.assertFalse(self.af._sticks_moved(101.5))
        self.tel.rc[0] = 1500 + 200
        self.assertTrue(self.af._sticks_moved(102.0))

    def test_small_stick_noise_is_ignored(self):
        self.af._sticks_moved(100.1)
        self.assertFalse(self.af._sticks_moved(101.5))
        self.tel.rc[0], self.tel.rc[3] = 1500 + 60, 1500 - 80
        self.assertFalse(self.af._sticks_moved(103.0))

    def test_the_throttle_stick_counts_too(self):
        self.af._sticks_moved(100.1)
        self.af._sticks_moved(101.5)
        self.tel.rc[2] = 1500 - 250
        self.assertTrue(self.af._sticks_moved(103.0))


class Refusals(unittest.TestCase):
    """What AutoFlight says when SB goes to TRACK: only what cannot be flown, never the target."""

    def setUp(self):
        self.meas = None
        self.param_sets = []
        tel = SimpleNamespace(last_hb=100.0, attitude_now=lambda: (0.0, 0.0, 0.0), rx_loss=lambda: False,
                              params={"GUID_OPTIONS": 8}, request_param=lambda n, v: self.param_sets.append((n, v)))
        src = SimpleNamespace(active=lambda: True, measurement=lambda: self.meas)
        self.af = AutoFlight(tel, src)
        self.af.t_sb = 100.0
        self.d = {"armed": True, "alt": 10.0, "speed": 12.0}

    def refusal(self, now):
        self.af.tel.last_hb = now                                  # the link is alive at whatever time we ask
        return self.af._refusal(self.d, now)

    def good(self):
        return Measurement(100.0, 320, 240, 16, 16, 640, 480, True)

    def test_there_is_no_no_target_refusal_it_waits_for_the_capture_however_long(self):
        for now in (100.5, 102.5, 130.0, 1000.0):
            self.assertEqual(self.refusal(now), "WAIT")

    def test_a_box_means_go(self):
        self.meas = self.good()
        self.assertIsNone(self.refusal(100.1))
        self.assertIsNone(self.refusal(500.0))

    def test_a_meaningless_box_waits_silently_for_a_better_one(self):
        self.meas = Measurement(100.0, 3, 3, 16, 16, 640, 480, healthy=False)
        self.assertEqual(self.refusal(100.3), "WAIT")
        self.assertEqual(self.refusal(900.0), "WAIT")

    def test_thrust_as_thrust_is_switched_on_when_the_vehicle_lacks_it(self):
        """Without GUID_OPTIONS bit 3 the thrust field is a climb rate: 0.125 would mean "descend"."""
        self.meas = self.good()
        self.af.tel.params["GUID_OPTIONS"] = 0
        self.assertEqual(self.refusal(100.5), "WAIT")                  # waits for the vehicle to confirm
        self.assertEqual(self.param_sets, [("GUID_OPTIONS", 8)])
        self.af.tel.params["GUID_OPTIONS"] = 4 | 8                     # (other bits are kept)
        self.assertIsNone(self.refusal(100.6))
        self.af.tel.params["GUID_OPTIONS"] = 4
        self.refusal(110.0)
        self.assertEqual(self.param_sets[-1], ("GUID_OPTIONS", 12))
        del self.af.tel.params["GUID_OPTIONS"]
        self.param_sets.clear()
        self.assertEqual(self.refusal(120.0), "WAIT")                  # not read yet: no guessing
        self.assertEqual(self.param_sets, [])

    def test_what_cannot_be_flown(self):
        self.meas = self.good()
        self.d["armed"] = False
        self.assertEqual(self.refusal(100.5), "NOT ARMED")
        self.d.update(armed=True, alt=0.3, speed=0.0)
        self.assertEqual(self.refusal(100.5), "ON GROUND")
        self.d.update(alt=1.0, speed=0.0)
        self.assertIsNone(self.refusal(100.5))                     # low but airborne: fine now (was refused below 2 m)
        self.d.update(alt=0.3, speed=6.0)
        self.assertIsNone(self.refusal(100.5))                     # skimming the grass at speed
        self.d.update(alt=10.0, speed=12.0)
        self.af.tel.rx_loss = lambda: True
        self.assertEqual(self.refusal(100.5), "RX LOSS")
        self.af.tel.rx_loss = lambda: False
        self.af.tel.last_hb = 90.0                                 # no heartbeat for 10 s
        self.assertEqual(self.af._refusal(self.d, 100.5), "NO LINK")


class FakeTracker:
    """What AutoFlight's TrackerSource reads from tools/target_tracker.TargetTracker."""

    def __init__(self):
        self.res, self.t = None, 0.0

    def feed(self, box, state="vit", t=None, size=(640, 480)):
        self.t = self.t + 1 / 30.0 if t is None else t
        self.res = (SimpleNamespace(box=box, state=state), size)

    session = 0

    def snapshot(self):
        return {"active": self.res is not None, "result": self.res, "t_frame": self.t,
                "session": self.session}


class TrackerHealth(unittest.TestCase):
    def setUp(self):
        self.tr = FakeTracker()
        self.src = TrackerSource(self.tr)

    def test_a_normal_box_becomes_a_measurement(self):
        self.tr.feed((300, 200, 40, 30))
        m = self.src.measurement()
        self.assertTrue(m.healthy)
        self.assertEqual((m.cx, m.cy, m.bw, m.bh, m.fw, m.fh), (320.0, 215.0, 40.0, 30.0, 640.0, 480.0))
        self.assertEqual(m.t, self.tr.t)

    def test_no_result_is_no_measurement(self):
        self.assertIsNone(self.src.measurement())

    def test_polling_the_same_frame_twice_changes_nothing(self):
        self.tr.feed((300, 200, 40, 30))
        self.assertIs(self.src.measurement(), self.src.measurement())

    def test_a_box_collapsed_into_the_corner_is_unhealthy(self):
        self.tr.feed((0, 0, 20, 20))                              # what CSRT does when the target leaves
        self.assertFalse(self.src.measurement().healthy)
        self.tr.feed((630, 470, 10, 10))
        self.assertFalse(self.src.measurement().healthy)

    def test_degenerate_boxes_are_unhealthy(self):
        self.tr.feed((300, 200, 1, 30))
        self.assertFalse(self.src.measurement().healthy)

    def test_a_box_that_jumps_is_still_the_box_the_pilot_sees(self):
        self.tr.feed((300, 200, 30, 30))
        self.assertTrue(self.src.measurement().healthy)
        for _ in range(6):                                        # 200 px in one frame, and it stays there
            self.tr.feed((500, 200, 30, 30))
            self.assertTrue(self.src.measurement().healthy)       # the guidance bounds the effect, not the health

    def test_a_new_capture_is_not_judged_against_the_previous_target(self):
        """The jump rule compares with the last healthy box. After SB out of TRACK and back, the new
        capture is at the crosshair while the old target may have ended anywhere: that is not a
        jump, it is another target."""
        self.tr.session = 1
        self.tr.feed((480, 330, 60, 60))                           # the previous target, far from the centre
        self.assertTrue(self.src.measurement().healthy)
        self.tr.session = 2                                       # SB out of TRACK and back: a new capture
        self.tr.feed((312, 232, 16, 16))                           # at the crosshair
        self.assertTrue(self.src.measurement().healthy)

    def test_csrt_hold_is_not_second_guessed(self):
        """Small targets live in csrt-hold a good part of the time; their box is fine."""
        for k in range(150):                                      # five seconds of it
            self.tr.feed((300, 200, 12, 12), "csrt-hold", t=10.0 + k / 30.0)
            self.assertTrue(self.src.measurement().healthy)


if __name__ == "__main__":
    unittest.main(verbosity=1)
