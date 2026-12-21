#!/usr/bin/env python3
"""Restart the flight without restarting the simulation: force-disarm and put the quad back on the
launch pad (level, at rest, motors stopped).

    python tools/reset_flight.py        # in WSL, simulator venv; the FPV view does the same on key r

How ArduPilot follows the teleport depends on where its attitude and position come from:
  AHRS_EKF_TYPE 10 (simulator state; what the JSON backend selects with no_time_sync, i.e. our
      setup): it follows at once, ready to arm again in ~2 s.
  a real EKF (2, 3): it would see a jump in position and attitude it cannot explain, so ArduPilot
      is rebooted to start clean on the pad (~25 s: GPS detection plus EKF3's fixed 10 s GPS
      settling). Parameters survive the reboot (SITL drops its wipe flag).
Waits until ArduPilot is ready to arm. If the arm switch is still in the ARM position, flip it to
disarm and back: ArduPilot only arms on the switch's transition.
"""
import argparse
import sys
import time

from gz.msgs10.empty_pb2 import Empty
from gz.transport13 import Node
from pymavlink import mavutil

RESET_TOPIC = "/model/fpv_quad/reset"        # handled by FpvQuadDynamics
FORCE = 21196                                # MAV_CMD_COMPONENT_ARM_DISARM magic: disarm in flight


def needs_reboot(ahrs_ekf_type):
    """Only a simulator-fed AHRS (10) follows a teleport; unknown -> reboot to be safe."""
    return ahrs_ekf_type != 10


def start_reset(mav, sysid, compid, publisher, reboot=True):
    """Disarm, move the quad to its spawn pose, optionally reboot ArduPilot. Returns at once."""
    mav.command_long_send(sysid, compid, mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0,
                          0, FORCE, 0, 0, 0, 0, 0)
    time.sleep(0.3)                          # motors stop before the teleport
    publisher.publish(Empty())
    if reboot:
        time.sleep(0.3)
        mav.command_long_send(sysid, compid, mavutil.mavlink.MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN, 0,
                              1, 0, 0, 0, 0, 0, 0)


def read_param(conn, name, timeout=3.0):
    conn.mav.param_request_read_send(conn.target_system, conn.target_component, name.encode(), -1)
    t_end = time.time() + timeout
    while time.time() < t_end:
        msg = conn.recv_match(type="PARAM_VALUE", blocking=True, timeout=0.5)
        if msg and msg.param_id == name:
            return int(msg.param_value)
    return None


def prearm_ok(sys_status):
    return bool(sys_status.onboard_control_sensors_health
                & mavutil.mavlink.MAV_SYS_STATUS_PREARM_CHECK)


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--mavlink", default="tcp:127.0.0.1:5762",
                    help="MAVLink link to SITL (default: its second serial port, SERIAL1)")
    ap.add_argument("--timeout", type=float, default=60.0)
    args = ap.parse_args()

    conn = mavutil.mavlink_connection(args.mavlink, source_system=253, autoreconnect=True)
    if not conn.wait_heartbeat(timeout=10):
        sys.exit("no heartbeat on %s: is the simulation running?" % args.mavlink)
    reboot = needs_reboot(read_param(conn, "AHRS_EKF_TYPE"))
    node = Node()
    pub = node.advertise(RESET_TOPIC, Empty)
    time.sleep(1.0)                          # let gz discovery connect publisher and subscriber
    start_reset(conn.mav, conn.target_system, conn.target_component, pub, reboot)
    print("reset sent: quad back on the pad%s" % (", ArduPilot rebooting..." if reboot else ""),
          flush=True)

    # Without a reboot there is nothing to wait for but the pre-arm checks.
    t0, last_ask, last_msg, rebooted = time.time(), 0.0, time.time(), not reboot
    while time.time() - t0 < args.timeout:
        now = time.time()
        if now - last_ask > 2.0:             # the link restarts after the reboot: keep asking
            conn.mav.command_long_send(conn.target_system, conn.target_component,
                                       mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL, 0,
                                       mavutil.mavlink.MAVLINK_MSG_ID_SYS_STATUS, 5e5, 0, 0, 0, 0, 0)
            last_ask = now
        msg = conn.recv_match(blocking=True, timeout=0.5)
        if msg is None:
            continue
        if time.time() - last_msg > 1.5:     # the link went quiet: ArduPilot restarted
            rebooted = True
        last_msg = time.time()
        if msg.get_type() == "STATUSTEXT":
            print("  AP:", msg.text, flush=True)
        elif (msg.get_type() == "SYS_STATUS" and rebooted and time.time() - t0 > 1.5
              and prearm_ok(msg)):
            print("ready to arm (%.0f s)" % (time.time() - t0))
            return 0
    print("ArduPilot not ready after %.0f s" % args.timeout)
    return 1


if __name__ == "__main__":
    sys.exit(main())
