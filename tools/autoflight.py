#!/usr/bin/env python3
"""Autonomous pursuit of the tracked target, driven from the FPV view (tools/fpv_view.py).

Switch SB in TRACK (the tracker captures what is under the OSD crosshair) engages it. The rule is
that the autopilot follows the box the pilot sees: it never judges the tracker's confidence and has
no "no target" refusal; it waits for the capture and flies at whatever box there is.

  1. refuse only what cannot be flown: not armed, on the ground, no telemetry, or ArduPilot's own
     RC failsafe active (the reason goes to the OSD);
  2. ArduPilot is put into GUIDED_NOGPS (mode 20) over MAVLink, and the first attitude target
     goes out in the same breath: entering that mode ArduPilot resets its attitude target to
     *level*, so a quad flown fast and nose-down would otherwise level itself until the first
     command arrives. That command is the attitude the pilot had (guidance.py fades from it to its
     own). The vehicle's heartbeat (1 Hz) only confirms the mode afterwards;
  3. at 50 Hz, tools/guidance.py turns the tracker's box into SET_ATTITUDE_TARGET (quaternion with
     the thrust vector that steers the quad's velocity onto the line of sight: roll, pitch and
     yaw, and the thrust itself) which the telemetry thread sends (it owns the MAVLink link). That
     needs GUID_OPTIONS bit 3 on the vehicle (thrust as thrust, not as a climb rate); the layer sets
     it when it is missing. With no box (the target left the view, a
     stalled tracker) the quad flies straight on, and pursuit resumes by itself when a box is back.

Control goes back to the pilot, by putting the vehicle into the mode the flight-mode switch (SC)
selects now, when: SB leaves TRACK; any stick moves; the fly-through is done; or there has been no
box for `Config.lost_timeout` seconds (5 by default, 0 = never). If ArduPilot leaves GUIDED_NOGPS
by itself (a failsafe, or SC moved) the autopilot layer simply lets go and does not fight it. If
this program dies mid-flight, ArduPilot's GUID_TIMEOUT (0.5 s in config/fpv_quad.parm) levels the
quad.
"""
import math
import threading
import time

from guidance import Camera, Config, Guidance, Measurement, euler_to_quat

GUIDED_NOGPS = 20
GUID_THRUST_AS_THRUST = 8    # GUID_OPTIONS bit 3: SET_ATTITUDE_TARGET's thrust is thrust, not a climb rate
STICK_MOVE_US = 150          # a stick moved this far from where it was at engagement = pilot takes over
STICK_GRACE = 1.0            # s after engagement in which sticks may be released or adjusted freely
GROUND_ALT = 0.5             # m: below this and slower than GROUND_SPEED the quad is on the ground
GROUND_SPEED = 2.0           # m/s
MESSAGE_SECONDS = 3.0        # how long a refusal / hand-over reason stays on the OSD


class TrackerSource:
    """Adapts tools/target_tracker.TargetTracker to guidance.Measurement.

    The autopilot follows the box the pilot sees, so the tracker's own confidence (VitTrack's score,
    "csrt-hold") is not second-guessed: small targets live in "csrt-hold" for a good part of the time
    and their box is fine. A box is dropped only when it means nothing geometrically: degenerate,
    centred outside the frame, or collapsed into the frame's corner (what CSRT does when the target
    leaves the view)."""

    def __init__(self, tracker):
        self.tracker = tracker
        self._t = None
        self._session = None                                  # which capture the cached result belongs to
        self._meas = None

    def active(self):
        return self.tracker.snapshot()["active"]

    def measurement(self):
        s = self.tracker.snapshot()
        if not s["active"] or not s["result"] or s.get("t_frame") is None:
            self._t = self._meas = None
            return None
        if s.get("session") != self._session:                 # a new capture: a new target
            self._session = s.get("session")
            self._t = self._meas = None
        if s["t_frame"] == self._t:
            return self._meas                                 # nothing new since the last poll
        self._t = s["t_frame"]
        r, (fw, fh) = s["result"]
        x, y, w, h = r.box
        cx, cy = x + w / 2.0, y + h / 2.0
        ok = w >= 2 and h >= 2 and 0 < cx < fw and 0 < cy < fh \
            and not (x <= 1 and y <= 1) and not (x + w >= fw - 1 and y + h >= fh - 1)
        self._meas = Measurement(self._t, cx, cy, float(w), float(h), float(fw), float(fh), ok)
        return self._meas


class AutoFlight(threading.Thread):
    def __init__(self, tel, source, cam=Camera(), cfg=Config(), hz=50.0, log_path=None, enabled=True):
        super().__init__(daemon=True)
        self.tel, self.source, self.cam, self.cfg = tel, source, cam, cfg
        self.period = 1.0 / hz
        self.enabled = enabled
        self.guid = Guidance(cfg, cam)
        self.lock = threading.Lock()
        self.engaged = False
        self.confirmed = False                 # the vehicle reported GUIDED_NOGPS
        self.rearm_ok = False                  # SB has been out of TRACK since the last attempt
        self.t_sb = None                       # when SB entered TRACK
        self.t_engage = 0.0
        self.t_mode_ask = 0.0
        self.baseline = None
        self.lost_since = None
        self.t_opt_ask = 0.0
        self.msg, self.msg_until = None, 0.0
        self.last = None                       # last Command, for the OSD
        self.log = open(log_path, "w", buffering=1) if log_path else None
        if self.log:
            self.log.write("t,state,az_deg,el_deg,yaw_err_deg,v,range,cmd_pitch_deg,cmd_yaw_deg,climb,thrust,"
                           "speed,alt,roll_deg,pitch_deg,yaw_deg,box_w,box_h,box_cx,box_cy,cmd_roll_deg,vn,ve,vd\n")

    # -- for the OSD ------------------------------------------------------------------------------
    def snapshot(self):
        with self.lock:
            now = time.time()
            cmd = self.last if self.engaged else None
            return {"engaged": self.engaged, "confirmed": self.confirmed,
                    "state": cmd.state if cmd else None,
                    "v": cmd.v if cmd else None, "range": cmd.range if cmd else None,
                    "yaw_err": math.degrees(cmd.yaw_err) if cmd else None,
                    "message": self.msg if now < self.msg_until else None}

    def _say(self, text):
        with self.lock:
            self.msg, self.msg_until = text, time.time() + MESSAGE_SECONDS
        print("autoflight:", text, flush=True)

    # -- thread -----------------------------------------------------------------------------------
    def run(self):
        while True:
            t0 = time.time()
            try:
                self._tick(t0)
            except Exception as e:                            # never take the FPV view down
                if self.engaged:
                    self._end("ERROR %s" % e, restore=True)
                else:
                    self._say("ERROR %s" % e)
                time.sleep(1.0)
            time.sleep(max(0.0, self.period - (time.time() - t0)))

    def _tick(self, now):
        tel = self.tel
        d = tel.data
        sw = tel.track_switch()
        if sw != "track":
            self.rearm_ok, self.t_sb = True, None
            if self.engaged:
                self._end("SB OFF", restore=True)
            return
        if self.t_sb is None:
            self.t_sb = now
        if not self.engaged:
            if self.rearm_ok and self.enabled:
                reason = self._refusal(d, now)
                if reason == "WAIT":
                    return                                    # the tracker has not captured yet
                if reason:
                    self.rearm_ok = False
                    self._say("AUTO: " + reason)
                else:
                    self._engage(now, d)
            return
        self._fly(now, d)

    def _refusal(self, d, now):
        """Why the quad cannot be handed to the autopilot; "WAIT" = nothing to fly at yet (the
        tracker is still capturing: no message, the OSD already shows a tracker error if there is
        one), None = go. There is no refusal about the target itself."""
        tel = self.tel
        if now - tel.last_hb > 3.0 or tel.attitude_now() is None:
            return "NO LINK"
        if not d.get("armed"):
            return "NOT ARMED"
        if d.get("alt", 0.0) < GROUND_ALT and d.get("speed", 0.0) < GROUND_SPEED:
            return "ON GROUND"
        if tel.rx_loss():
            return "RX LOSS"
        opts = tel.params.get("GUID_OPTIONS")
        if opts is None:
            return "WAIT"                                     # not read from the vehicle yet
        if not int(opts) & GUID_THRUST_AS_THRUST:
            # Without bit 3 the thrust field would be read as a climb rate: a hover thrust of 0.125
            # would mean "descend". Fix the vehicle's setting (config/fpv_quad.parm has it too).
            if now - self.t_opt_ask > 2.0:
                self.t_opt_ask = now
                tel.request_param("GUID_OPTIONS", int(opts) | GUID_THRUST_AS_THRUST)
                self._say("AUTO: GUID_OPTIONS set to %d" % (int(opts) | GUID_THRUST_AS_THRUST))
            return "WAIT"
        m = self.source.measurement() if self.source.active() else None
        return None if m is not None and m.healthy else "WAIT"

    def _engage(self, now, d):
        att = self.tel.attitude_now()
        self.cfg.hover_thrust = float(self.tel.params.get("MOT_THST_HOVER", self.cfg.hover_thrust))
        self.guid.reset(vel=self.tel.velocity_now(), roll=att[0], pitch=att[1])
        self.baseline = self._sticks()
        self.engaged, self.confirmed, self.t_engage, self.lost_since = True, False, now, None
        self.t_mode_ask = now
        self.tel.request_mode(GUIDED_NOGPS)
        self._say("AUTO ENGAGED")
        self._fly(now, d)                    # the first command leaves together with the mode change

    def _fly(self, now, d):
        tel = self.tel
        if not d.get("armed"):
            return self._end("DISARMED", restore=False)
        if tel.rx_loss():
            return self._end("RX LOSS", restore=False)       # ArduPilot's failsafe has taken over
        mode = d.get("custom_mode")
        if mode == GUIDED_NOGPS:
            self.confirmed = True
        elif self.confirmed:
            return self._end("MODE CHANGED", restore=False)  # SC moved, or a failsafe: let go
        elif now - self.t_engage > 2.5:                      # the heartbeat comes once a second
            return self._end("MODE CHANGE FAILED", restore=False)
        elif now - self.t_mode_ask > 1.2:
            self.t_mode_ask = now
            tel.request_mode(GUIDED_NOGPS)
        if self._sticks_moved(now):
            return self._end("STICKS", restore=True)
        att_now = tel.attitude_now()
        if att_now is None:
            return self._end("NO LINK", restore=True)
        meas = self.source.measurement()
        vel = tel.velocity_now()
        cmd = self.guid.update(now, meas, tel.att_at, att_now, vel=vel, alt=d.get("alt"), speed=d.get("speed"))
        self.last = cmd
        if cmd.state == "lost":                               # no box: straight on, and pursuit resumes by itself
            self.lost_since = self.lost_since or now
            if self.cfg.lost_timeout > 0 and now - self.lost_since > self.cfg.lost_timeout:
                return self._end("TARGET LOST", restore=True)
        else:
            self.lost_since = None
        if cmd.state == "done":
            return self._end("DONE", restore=True)
        thrust = cmd.thrust
        tel.send_attitude_target(euler_to_quat(cmd.roll, cmd.pitch, cmd.yaw), thrust)   # ignored until the mode switch
        if self.log:
            r, p, y = att_now
            vel_s = tuple("%.2f" % c for c in vel) if vel else ("", "", "")
            self.log.write("%.3f,%s,%.2f,%.2f,%.2f,%.2f,%s,%.2f,%.2f,%.2f,%.3f,%s,%s,%.1f,%.1f,%.1f,%s,%s,%s,%s,%.2f,%s,%s,%s\n" % (
                now, cmd.state, math.degrees(cmd.az or 0), math.degrees(cmd.el or 0), math.degrees(cmd.yaw_err),
                cmd.v, "" if cmd.range is None else "%.1f" % cmd.range, math.degrees(cmd.pitch),
                math.degrees(cmd.yaw) % 360, cmd.climb, thrust, d.get("speed", ""), d.get("alt", ""),
                math.degrees(r), math.degrees(p), math.degrees(y) % 360,
                *(("%.1f" % v for v in (meas.bw, meas.bh, meas.cx, meas.cy)) if meas else ("", "", "", "")),
                math.degrees(cmd.roll), *vel_s))

    def _end(self, reason, restore):
        """Stop sending. restore: put the vehicle in the mode SC selects, i.e. hand over to the pilot."""
        self.engaged = self.confirmed = False
        self.rearm_ok = False                                 # SB out of TRACK and back to engage again
        if restore:
            mode = self.tel.switch_mode()
            self.tel.request_mode(0 if mode is None else mode)   # STABILIZE if SC is unknown
        self._say("AUTO " + reason if reason in ("DONE", "SB OFF") else "AUTO: " + reason)

    # -- pilot override -----------------------------------------------------------------------------
    def _sticks(self):
        tel = self.tel
        if not tel.rc:
            return None
        out = []
        for name in ("RCMAP_ROLL", "RCMAP_PITCH", "RCMAP_YAW", "RCMAP_THROTTLE"):
            n = tel.rcmap.get(name, 0)
            v = tel.rc[n - 1] if 1 <= n <= len(tel.rc) else 0
            if v in (0, 65535):
                return None
            out.append(v)
        return out

    def _sticks_moved(self, now):
        """The pilot takes over by moving a stick from where it was. For the first STICK_GRACE
        seconds the reference follows the sticks: flipping SB with one hand and letting go of the
        pitch stick with the other (it springs back to centre) is not a takeover."""
        now_vals = self._sticks()
        if now_vals is None:
            return False
        if self.baseline is None or now - self.t_engage < STICK_GRACE:
            self.baseline = now_vals
            return False
        return any(abs(a - b) > STICK_MOVE_US for a, b in zip(now_vals, self.baseline))
