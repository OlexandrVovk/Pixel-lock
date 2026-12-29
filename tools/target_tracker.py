#!/usr/bin/env python3
"""Target tracking for the FPV view: the Vit+CSRT hybrid tracker (cv/vit_csrt_hybrid.py, read
cv/AGENT_INSTRUCTIONS.md for how it works and its limits) on the FPV camera, in its own thread.

Frames are scaled to TRACK_WIDTH (640 px) first: the tracker was validated on 640 px wide frames
and its box sizes and thresholds refer to that; boxes are therefore in those pixels.

Every result carries `t_frame`, when its camera frame arrived in this process (wall clock): the
guidance (tools/guidance.py) rotates the target's pixel into the world with the attitude of that
moment, not of the moment the tracker finished.

Capture: a `box` = (w, h) px rectangle centred on the image centre (the OSD crosshair) on the newest
frame.
After that every `step`-th camera frame goes through update(): the camera runs at 60 Hz, so the
default step 2 gives 30 Hz. The hybrid counts frames (3 low-confidence frames before a restart, an
8-frame cooldown), so it is fed at a constant rate rather than "whenever it is free".
"""
import os
import sys
import threading
import time

import cv2
import numpy as np

ROOT = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
sys.path.insert(0, os.path.join(ROOT, "cv"))
from vit_csrt_hybrid import HybridConfig, VitCsrtHybrid  # noqa: E402

MODEL = os.path.join(ROOT, "cv", "models", "object_tracking_vittrack_2023sep.onnx")
TRACK_WIDTH = 640


def to_bgr(msg):
    """gz.msgs.Image (RGB8) -> BGR uint8 at TRACK_WIDTH, as the tracker expects."""
    rgb = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.width, 3)
    if msg.width != TRACK_WIDTH:
        size = (TRACK_WIDTH, int(round(msg.height * TRACK_WIDTH / msg.width)))
        rgb = cv2.resize(rgb, size, interpolation=cv2.INTER_AREA)
    return cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)


class TargetTracker(threading.Thread):
    """Runs the hybrid tracker on frames from a FrameSource (latest_t() -> (seq, gz Image, arrival time))."""

    def __init__(self, frames, box=(40, 40), step=2):
        super().__init__(daemon=True)
        self.frames, self.box, self.step = frames, box, step
        self.lock = threading.Lock()
        self.command = None                  # "start" | "stop", picked up by the thread
        self.active = False
        self.result = None                   # (TrackResult, (frame w, frame h))
        self.result_t = None                 # arrival time of the frame `result` was computed on
        self.session = 0                     # counts captures: a new one is a new target
        self.ms = 0.0                        # time per update, smoothed
        self.error = None
        self.hybrid = None

    def start_tracking(self):
        with self.lock:
            self.command = "start"

    def stop_tracking(self):
        with self.lock:
            self.command = "stop"

    def snapshot(self):
        with self.lock:
            return {"active": self.active, "result": self.result, "ms": self.ms, "error": self.error,
                    "box": self.box, "t_frame": self.result_t, "session": self.session}

    def run(self):
        last_seq = 0
        while True:
            with self.lock:
                command, self.command = self.command, None
            if command == "stop":
                with self.lock:
                    self.active, self.result = False, None
            elif command == "start":
                last_seq = self._capture()
            if not self.active:
                time.sleep(0.01)
                continue
            seq, msg, t_frame = self.frames.latest_t()
            if seq - last_seq < self.step:
                time.sleep(0.002)
                continue
            frame = to_bgr(msg)
            t0 = time.perf_counter()
            try:
                r = self.hybrid.update(frame)
            except Exception as e:                       # never take the FPV view down
                with self.lock:
                    self.active, self.error = False, "update: %s" % e
                continue
            ms = (time.perf_counter() - t0) * 1000
            last_seq = seq
            with self.lock:
                self.result = (r, (frame.shape[1], frame.shape[0]))
                self.result_t = t_frame
                self.ms = ms if not self.ms else 0.9 * self.ms + 0.1 * ms

    def _capture(self):
        seq, msg, t_frame = self.frames.latest_t()
        if msg is None:
            return 0
        frame = to_bgr(msg)
        h, w = frame.shape[:2]
        bw, bh = self.box
        box = (w // 2 - bw // 2, h // 2 - bh // 2, bw, bh)
        try:
            if self.hybrid is None:
                self.hybrid = VitCsrtHybrid(HybridConfig(model_path=MODEL))
            r = self.hybrid.init(frame, box)
        except Exception as e:
            with self.lock:
                self.active, self.error = False, "init: %s" % e
            return seq
        with self.lock:
            self.active, self.error, self.result = True, None, (r, (w, h))
            self.result_t = t_frame
            self.session += 1
        return seq
