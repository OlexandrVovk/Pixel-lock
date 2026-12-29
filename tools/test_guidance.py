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
from guidance import (Camera, Config, Guidance, Measurement, climb_to_thrust, euler_to_quat,  # noqa: E402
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


class Thrust(unittest.TestCase):
    def test_climb_rate_mapping(self):
        self.assertEqual(climb_to_thrust(0.0, 5.0, 3.0), 0.5)          # exactly 0.5: hold altitude
        self.assertAlmostEqual(climb_to_thrust(5.0, 5.0, 3.0), 1.0)
        self.assertAlmostEqual(climb_to_thrust(2.5, 5.0, 3.0), 0.75)
        self.assertAlmostEqual(climb_to_thrust(-3.0, 5.0, 3.0), 0.0)
        self.assertAlmostEqual(climb_to_thrust(-1.5, 5.0, 3.0), 0.25)
        self.assertEqual(climb_to_thrust(99.0, 5.0, 3.0), 1.0)         # clamped


def make_measurement(t, az, el, att, bw=30.0, bh=30.0, healthy=True):
    u, v = los_to_pixel(az, el, FW, FH, att, CAM)
    return Measurement(t, u, v, bw, bh, FW, FH, healthy)


class Pursuit(unittest.TestCase):
    def setUp(self):
        self.cfg = Config(cam_latency=0.0)
        self.g = Guidance(self.cfg, CAM)
        self.att = (0.0, 0.0, D(30))
        self.at = lambda t: self.att

    def step(self, t, meas, speed=0.0, alt=10.0):
        return self.g.update(t, meas, self.at, self.att, speed, alt)

    def test_yaw_follows_the_azimuth_and_pitch_points_the_nose_down_to_go(self):
        t, cmd = 0.0, None
        for k in range(60):
            t = k * 0.02
            cmd = self.step(t, make_measurement(t, D(35), D(0), self.att))
        self.assertEqual(cmd.state, "pursuit")
        self.assertAlmostEqual(cmd.yaw, D(35), delta=D(0.5))
        self.assertLess(cmd.pitch, 0)                                 # nose down
        self.assertGreater(cmd.v, 0)

    def test_speed_rises_at_the_acceleration_limit(self):
        speeds = []
        for k in range(100):
            t = k * 0.02
            speeds.append(self.step(t, make_measurement(t, D(30), 0.0, self.att), speed=0.0).v)
        # 2 s at 3 m/s^2 = 6 m/s (the first step has the default dt)
        self.assertAlmostEqual(speeds[-1], 6.0, delta=0.3)
        self.assertLessEqual(max(b - a for a, b in zip(speeds, speeds[1:])), 3.0 * 0.02 + 1e-9)

    def test_no_forward_speed_when_the_target_is_far_off_the_nose(self):
        cmd = None
        for k in range(200):
            t = k * 0.02
            cmd = self.step(t, make_measurement(t, D(30 + 80), D(0), self.att))
        self.assertAlmostEqual(cmd.v, 0.0, places=6)
        self.assertGreater(cmd.yaw_err, D(70))

    def test_climb_follows_the_elevation(self):
        up = down = None
        for k in range(50):
            t = k * 0.02
            up = self.step(t, make_measurement(t, D(30), D(15), self.att))
        g = Guidance(self.cfg, CAM)
        for k in range(50):
            t = k * 0.02
            down = g.update(t, make_measurement(t, D(30), D(-15), self.att), self.at, self.att, 0.0, 10.0)
        self.assertGreater(up.climb, 0)
        self.assertLess(down.climb, 0)

    def test_no_descent_below_the_minimum_altitude(self):
        cmd = None
        for k in range(50):
            t = k * 0.02
            cmd = self.step(t, make_measurement(t, D(30), D(-20), self.att), alt=0.5)
        self.assertEqual(cmd.climb, 0.0)

    def test_no_box_means_straight_on_not_levelling_out(self):
        last = None
        for k in range(60):
            t = k * 0.02
            last = self.step(t, make_measurement(t, D(35), 0.0, self.att), speed=8.0)
        self.assertEqual(self.step(1.2 + 0.2, None, speed=8.0).state, "pursuit")    # 0.2 s: still fresh
        cmd = self.step(1.2 + 0.5, None, speed=8.0)
        self.assertEqual(cmd.state, "lost")
        self.assertAlmostEqual(cmd.yaw, last.yaw, places=9)           # the last heading, held
        self.assertEqual((cmd.roll, cmd.climb), (0.0, 0.0))           # wings level, altitude held
        self.assertLess(cmd.pitch, -D(5))                             # still nose down: no braking, no climb
        self.assertAlmostEqual(cmd.v, last.v, delta=0.05)             # the speed of the last pursuit
        later = self.step(1.2 + 3.0, None, speed=8.0)
        self.assertAlmostEqual(later.v, last.v, delta=0.05)           # and it stays that way

    def test_pursuit_resumes_by_itself_when_a_box_is_back(self):
        for k in range(60):
            t = k * 0.02
            self.step(t, make_measurement(t, D(35), 0.0, self.att), speed=8.0)
        self.assertEqual(self.step(3.0, None, speed=8.0).state, "lost")
        cmd = self.step(3.02, make_measurement(3.02, D(40), 0.0, self.att), speed=8.0)
        self.assertEqual(cmd.state, "pursuit")
        self.assertGreater(cmd.yaw, D(35))                            # and it steers at the new box

    def test_a_box_that_jumps_moves_the_line_of_sight_at_a_bounded_rate(self):
        for k in range(30):
            t = k * 0.02
            self.step(t, make_measurement(t, D(30), 0.0, self.att), speed=8.0)
        cmd = self.step(0.6, make_measurement(0.6, D(110), 0.0, self.att), speed=8.0)
        self.assertLess(wrap_pi(cmd.az - D(30)), D(20))               # not a whip to 110 deg in one frame
        for k in range(30):
            t = 0.62 + k * 0.02
            cmd = self.step(t, make_measurement(t, D(110), 0.0, self.att), speed=8.0)
        self.assertAlmostEqual(cmd.az, D(110), delta=D(2))            # but it gets there within a second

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
        cmd = g.update(1.02, meas, lambda t: frame_att, (0.0, 0.0, D(50)), 0.0, 10.0)
        self.assertAlmostEqual(cmd.az, D(60), delta=D(0.01))
        self.assertAlmostEqual(cmd.yaw_err, D(10), delta=D(0.01))

    def test_range_from_the_box_width(self):
        cfg = Config(cam_latency=0.0, target_width=8.0)
        g = Guidance(cfg, CAM)
        f = CAM.focal(FW)
        g.update(0.0, make_measurement(0.0, D(30), 0.0, self.att, bw=40, bh=40), self.at, self.att, 0.0, 10.0)
        self.assertAlmostEqual(g.range_estimate(), f * 8.0 / 40, places=6)

    def test_commit_freezes_the_heading_then_reports_done(self):
        cfg = Config(cam_latency=0.0, target_width=8.0, commit_time=1.0)
        g = Guidance(cfg, CAM)
        f = CAM.focal(FW)
        states, yaws = [], []
        for k in range(300):
            t = k * 0.02
            rng = max(1.0, 30.0 - 5.0 * t)                           # closing at 5 m/s: 6 m at t = 4.8 s
            w = f * 8.0 / rng
            # the target keeps drifting to the right while committed: the command must not follow
            az = D(30) if rng > cfg.commit_range else D(30) + D(2) * (t - 4.8)
            cmd = g.update(t, make_measurement(t, az, 0.0, self.att, bw=w, bh=w), self.at, self.att, 5.0, 10.0)
            states.append(cmd.state)
            if cmd.state == "commit":
                yaws.append(cmd.yaw)
        self.assertIn("commit", states)
        self.assertEqual(states[-1], "done")
        self.assertEqual(states.index("commit") < states.index("done"), True)
        self.assertLess(max(yaws) - min(yaws), 1e-9)

    def test_known_range_slows_the_approach_down(self):
        cfg = Config(cam_latency=0.0, target_width=8.0)
        g = Guidance(cfg, CAM)
        f = CAM.focal(FW)
        for k in range(300):
            t = k * 0.02
            w = f * 8.0 / 14.0                                        # 14 m away, not yet committed
            cmd = g.update(t, make_measurement(t, D(30), 0.0, self.att, bw=w, bh=w), self.at, self.att, 4.0, 10.0)
        self.assertEqual(cmd.state, "pursuit")
        self.assertAlmostEqual(cmd.v, cfg.v_through, places=6)

    def test_speed_feedback_adds_pitch_when_slower_than_commanded(self):
        slow = fast = None
        g1, g2 = Guidance(self.cfg, CAM), Guidance(self.cfg, CAM)
        for k in range(150):
            t = k * 0.02
            m = make_measurement(t, D(30), 0.0, self.att)
            slow = g1.update(t, m, self.at, self.att, 2.0, 10.0)
            fast = g2.update(t, m, self.at, self.att, 8.0, 10.0)
        self.assertLess(slow.pitch, fast.pitch)                       # more nose down when slow
        self.assertGreaterEqual(slow.pitch, -self.cfg.pitch_max)

    def test_reset_starts_from_the_current_speed(self):
        g = Guidance(self.cfg, CAM)
        g.reset(speed=12.0)
        self.assertEqual(g.v, 12.0)                                    # not cut down to v_max
        self.assertEqual(g.v_cruise, 12.0)
        g.reset(speed=3.0)
        self.assertEqual((g.v, g.v_cruise), (3.0, self.cfg.v_max))     # slow entry: the normal cruise
        g.reset(speed=30.0)
        self.assertEqual((g.v, g.v_cruise), (self.cfg.v_cap, self.cfg.v_cap))

    def test_entry_speed_is_kept_as_the_cruise_speed(self):
        g = Guidance(self.cfg, CAM)
        g.reset(speed=16.0, roll=0.0, pitch=-0.7, climb=0.0)
        for k in range(200):
            t = k * 0.02
            cmd = g.update(t, make_measurement(t, D(30), 0.0, self.att), self.at, self.att, 16.0, 10.0)
        self.assertAlmostEqual(cmd.v, 16.0, places=6)                  # not slowed to 8 m/s

    def test_the_first_command_is_the_attitude_the_pilot_had(self):
        """The complaint: entering GUIDED_NOGPS the quad levelled itself and the target left the view."""
        g = Guidance(self.cfg, CAM)
        entry = (0.12, -0.65, -1.5)                                    # roll, pitch (nose down), climb rate
        g.reset(speed=16.0, roll=entry[0], pitch=entry[1], climb=entry[2])
        first = g.update(0.0, make_measurement(0.0, D(30), 0.0, self.att), self.at, self.att, 16.0, 10.0)
        self.assertAlmostEqual(first.roll, entry[0], places=9)
        self.assertAlmostEqual(first.pitch, entry[1], places=9)
        self.assertAlmostEqual(first.climb, entry[2], places=9)
        # ... and it fades into the guidance's own commands, without a step anywhere on the way
        prev, cmd = first, None
        for k in range(1, 300):
            t = k * 0.02
            cmd = g.update(t, make_measurement(t, D(30), 0.0, self.att), self.at, self.att, 16.0, 10.0)
            self.assertLess(abs(cmd.pitch - prev.pitch), D(1.5))
            self.assertLess(abs(cmd.roll - prev.roll), D(1.5))
            prev = cmd
        self.assertAlmostEqual(cmd.roll, 0.0, delta=0.01)              # 6 s later: the guidance's own
        self.assertAlmostEqual(cmd.climb, 0.0, delta=0.05)

    def test_a_pitch_beyond_the_limit_is_still_reproduced_at_entry(self):
        g = Guidance(self.cfg, CAM)
        g.reset(speed=16.0, roll=0.0, pitch=-D(58), climb=0.0)         # more than pitch_max (50 deg)
        first = g.update(0.0, make_measurement(0.0, D(30), 0.0, self.att), self.at, self.att, 16.0, 10.0)
        self.assertAlmostEqual(first.pitch, -D(58), places=9)

    def test_the_pitch_model_matches_the_simulated_quad(self):
        c = self.cfg
        self.assertAlmostEqual(math.degrees(math.atan(c.drag_c * 10 ** 2)), 19.0, delta=1.5)    # ~19 deg at 10 m/s
        self.assertAlmostEqual(math.degrees(math.atan(c.drag_c * 8.3 ** 2)), 14.6, delta=1.5)   # 14.6 deg at 8.3 m/s

    def test_a_fast_entry_starts_slowing_down_earlier(self):
        g = Guidance(self.cfg, CAM)
        slow = g._slow_range()
        g.reset(speed=17.0)
        self.assertGreater(g._slow_range(), 40.0)
        self.assertGreater(g._slow_range(), slow)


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
        tel = SimpleNamespace(last_hb=100.0, attitude_now=lambda: (0.0, 0.0, 0.0), rx_loss=lambda: False)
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
