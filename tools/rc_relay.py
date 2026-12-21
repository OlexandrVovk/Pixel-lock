#!/usr/bin/env python3
"""RC relay with receiver-style failsafe, between the transmitter bridge and ArduPilot SITL.

    tools/rc_bridge.py (Windows) --UDP :5510--> rc_relay.py (WSL) --UDP 127.0.0.1:5501--> SITL

SITL's UDP RC input keeps feeding the last packet it received, forever: a crashed bridge or a
sleeping laptop would leave the quad flying on stale sticks. Like a real receiver, the relay
switches to failsafe output (throttle 950 us, everything else centred) when no packet arrived
for --timeout seconds; ArduPilot then runs its throttle failsafe (FS_THR_ENABLE, FS_THR_VALUE).
Started by scripts/sim.sh in `--rc tx` mode.
"""
import argparse
import socket
import struct
import sys
import time

FAILSAFE = [1500] * 16
FAILSAFE[2] = 950          # below FS_THR_VALUE (975): receiver "no signal" throttle


def addr(s):
    host, port = s.rsplit(":", 1)
    return host, int(port)


def log(msg):
    print(time.strftime("%H:%M:%S"), msg, flush=True)


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--listen", default="0.0.0.0:5510", type=addr)
    ap.add_argument("--sitl", default="127.0.0.1:5501", type=addr)
    ap.add_argument("--timeout", default=0.3, type=float, help="seconds without packets")
    args = ap.parse_args()

    rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    rx.bind(args.listen)
    rx.settimeout(0.02)
    tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    failsafe_pkt = struct.pack("<16H", *FAILSAFE)
    log("relay %s:%d -> %s:%d, failsafe after %.2f s" % (*args.listen, *args.sitl, args.timeout))

    last_rx = 0.0
    last_fs = 0.0
    in_failsafe = None
    while True:
        try:
            data, src = rx.recvfrom(64)
        except socket.timeout:
            data = None
        now = time.monotonic()
        if data is not None:
            if len(data) in (16, 32):
                tx.sendto(data, args.sitl)
                last_rx = now
                if in_failsafe is not False:
                    log("RC OK from %s:%d" % src)
                    in_failsafe = False
            else:
                log("ignored malformed packet (%d bytes) from %s:%d" % (len(data), *src))
        if now - last_rx > args.timeout:
            if in_failsafe is not True:
                log("RC FAILSAFE: no packets for %.2f s" % args.timeout)
                in_failsafe = True
            if now - last_fs >= 0.02:              # 50 Hz, like a receiver
                tx.sendto(failsafe_pkt, args.sitl)
                last_fs = now


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        sys.exit(0)
