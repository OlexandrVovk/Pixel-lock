from __future__ import annotations

from dataclasses import dataclass
from typing import Optional, Tuple

import cv2
import numpy as np

Box = Tuple[int, int, int, int]            # x, y, w, h  in pixels of the frame that is passed in


@dataclass
class HybridConfig:
    model_path: str                        # object_tracking_vittrack_2023sep.onnx (OpenCV Zoo)
    # --- loss handling (values fixed on a motorcycle clip, NOT tuned on the racing clip; see instructions) ---
    score_threshold: float = 0.35          # Vit score below this = "unhealthy".  Scores of small targets are naturally low (0.4-0.5).
    lost_frames: int = 3                   # unhealthy frames in a row before Vit is restarted from CSRT
    restart_cooldown: int = 8              # frames during which no further restart is allowed
    # --- optional template refresh ---
    template_update: str = "off"           # "off" | "verified"
    confident_frames: int = 5              # frames of Vit-healthy AND Vit-centre-inside-CSRT-box before a refresh is considered
    min_template_age: int = 15             # frames since the last template
    max_template_age: int = 90             # refresh anyway (if confident) after this many frames
    scale_change: Tuple[float, float] = (0.7, 1.4)   # refresh when sqrt(w*h) changed by this factor ...
    aspect_change: float = 0.35            # ... or |ln(aspect ratio ratio)| >= this
    min_box_side: float = 8.0              # never refresh from a box with sqrt(w*h) below this (tiny crops make poor templates)
    verify_frames: int = 5                 # frames the candidate template must reproduce the active track
    retry_after_reject: int = 20


@dataclass
class TrackResult:
    box: Box
    score: Optional[float]                 # Vit confidence of this frame (None on init)
    state: str
    healthy: bool
    vit_box: Box                           # raw outputs, for debugging / visualisation
    csrt_box: Box


# ---------------------------------------------------------------------------------------------------------------------------
def ensure_bgr(frame: np.ndarray) -> np.ndarray:
    """TrackerVit expects 3-channel BGR uint8 (ImageNet statistics are applied inside).  Grayscale / thermal frames are replicated."""
    if frame.ndim == 2:
        return cv2.cvtColor(frame, cv2.COLOR_GRAY2BGR)
    if frame.shape[2] == 4:
        return cv2.cvtColor(frame, cv2.COLOR_BGRA2BGR)
    return frame


class _Vit:
    def __init__(self, model_path: str):
        p = cv2.TrackerVit_Params()
        p.net = model_path
        self.t = cv2.TrackerVit_create(p)

    def init(self, frame, box: Box):
        self.t.init(frame, tuple(int(v) for v in box))

    def update(self, frame) -> Tuple[Box, float]:
        _ok, b = self.t.update(frame)          # `ok` is always True in OpenCV's implementation - only the score tells
        return tuple(int(v) for v in b), float(self.t.getTrackingScore())


class _Csrt:
    def __init__(self):
        # cv2.legacy.TrackerCSRT_create() exists in opencv-contrib builds; newer/other builds expose cv2.TrackerCSRT_create()
        create = getattr(getattr(cv2, "legacy", None), "TrackerCSRT_create", None) or getattr(cv2, "TrackerCSRT_create", None)
        if create is None:
            raise RuntimeError("TrackerCSRT not available - install opencv-contrib-python (not plain opencv-python)")
        self.t = create()

    def init(self, frame, box: Box):
        self.t.init(frame, tuple(int(v) for v in box))

    def update(self, frame) -> Box:
        _ok, b = self.t.update(frame)
        return tuple(int(round(v)) for v in b)


def _centre(b) -> Tuple[float, float]:
    return b[0] + b[2] / 2, b[1] + b[3] / 2


def _side(b) -> float:
    return float(np.sqrt(max(b[2], 1) * max(b[3], 1)))


# ---------------------------------------------------------------------------------------------------------------------------
class VitCsrtHybrid:
    def __init__(self, cfg: HybridConfig):
        if cfg.template_update not in ("off", "verified"):
            raise ValueError("template_update must be 'off' or 'verified'")
        self.cfg = cfg
        self.vit = _Vit(cfg.model_path)
        self.cand = _Vit(cfg.model_path) if cfg.template_update == "verified" else None   # second instance only when needed
        self.csrt = _Csrt()
        self._ready = False

    # ---- helpers ------------------------------------------------------------------------------------------------------
    def _clamp(self, b, size=None) -> Box:
        """box of `size` (default: b's own) centred on b's centre and kept inside the frame (TrackerVit throws on boxes outside)"""
        H, W = self._hw
        w, h = size or (b[2], b[3])
        w, h = max(4, min(w, W - 2)), max(4, min(h, H - 2))
        cx, cy = _centre(b)
        x = int(round(min(max(cx - w / 2, 0), W - w - 1)))
        y = int(round(min(max(cy - h / 2, 0), H - h - 1)))
        return (x, y, int(w), int(h))

    @staticmethod
    def _safe(trk, frame, last, with_score=True):
        """a tracker that throws (degenerate crop) counts as 'lost this frame' instead of crashing the application"""
        try:
            return trk.update(frame)
        except cv2.error:
            return (last, 0.0) if with_score else last

    @staticmethod
    def _inside(vb, cb) -> bool:
        (vx, vy), (cx, cy) = _centre(vb), _centre(cb)
        return abs(vx - cx) <= 0.6 * cb[2] and abs(vy - cy) <= 0.6 * cb[3]

    def _geometry_changed(self, vb) -> bool:
        c = self.cfg
        r = _side(vb) / _side(self._tpl_box)
        a = abs(np.log((vb[2] / max(vb[3], 1)) / (self._tpl_box[2] / max(self._tpl_box[3], 1))))
        return r <= c.scale_change[0] or r >= c.scale_change[1] or a >= c.aspect_change or self._tpl_age >= c.max_template_age

    # ---- API ----------------------------------------------------------------------------------------------------------
    def init(self, frame: np.ndarray, box: Box) -> TrackResult:
        frame = ensure_bgr(frame)
        box = tuple(int(v) for v in box)
        self._hw = frame.shape[:2]
        self.vit.init(frame, box)
        self.csrt.init(frame, box)
        self._size = (box[2], box[3])                      # last box size with which Vit was confident
        self._last_vb = self._last_cb = self._cand_last = box
        self._tpl_box, self._tpl_age = box, 0
        self._bad = self._cool = self._retry = self._conf = 0
        self._cand_on, self._cand_n, self._cand_init = False, 0, None
        self._ready = True
        return TrackResult(box, None, "init", True, box, box)

    def update(self, frame: np.ndarray) -> TrackResult:
        if not self._ready:
            raise RuntimeError("call init() first")
        c = self.cfg
        frame = ensure_bgr(frame)
        vb, vs = self._safe(self.vit, frame, self._last_vb)
        cb = self._safe(self.csrt, frame, self._last_cb, with_score=False)
        self._last_vb, self._last_cb = vb, cb

        healthy = vs >= c.score_threshold
        if healthy:
            self._size = (vb[2], vb[3])
        self._bad = 0 if healthy else self._bad + 1
        self._conf = self._conf + 1 if (healthy and self._inside(vb, cb)) else 0
        self._tpl_age += 1
        self._cool = max(0, self._cool - 1)
        self._retry = max(0, self._retry - 1)
        state = "vit" if healthy else "csrt-hold"
        out = vb if healthy else self._clamp(cb, self._size)

        if self._bad >= c.lost_frames and not self._cool:  # 1. Vit lost -> restart it on CSRT's centre
            nb = self._clamp(cb, self._size)
            self.vit.init(frame, nb)
            self._bad, self._cool, self._conf = 0, c.restart_cooldown, 0
            self._tpl_box, self._tpl_age, self._cand_on = nb, 0, False
            state, out = "REINIT-VIT<-CSRT", nb
        elif self._cand_on:                                # 2. a candidate template is being verified
            kb, ks = self._safe(self.cand, frame, self._cand_last)
            self._cand_last = kb
            same = (healthy
                    and float(np.hypot(*np.subtract(_centre(kb), _centre(vb)))) <= max(6.0, 0.75 * max(vb[2], vb[3]))
                    and 0.6 <= _side(kb) / _side(vb) <= 1.6
                    and ks >= 0.5 * vs)
            if not same:
                self._cand_on, self._retry, state = False, c.retry_after_reject, "TPL-REJECT"
            else:
                self._cand_n += 1
                state = "TPL-CAND"
                if self._cand_n >= c.verify_frames:        # adopt: the candidate becomes the active Vit
                    self.vit, self.cand = self.cand, self.vit
                    self._last_vb = kb
                    self._tpl_box, self._tpl_age, self._cand_on, self._conf = self._cand_init, 0, False, 0
                    state = "TPL-PROMOTE"
        elif c.template_update == "verified" and healthy and not self._retry:   # 3. refresh the template?
            if (self._conf >= c.confident_frames and self._tpl_age >= c.min_template_age
                    and _side(vb) >= c.min_box_side and self._geometry_changed(vb)):
                nb = self._clamp(vb)
                self.cand.init(frame, nb)
                self._cand_on, self._cand_n, self._cand_init, self._cand_last = True, 0, nb, nb
                state = "TPL-CAND"
        return TrackResult(tuple(int(v) for v in out), vs, state, healthy, vb, cb)


# ---------------------------------------------------------------------------------------------------------------------------
def _demo():
    """python vit_csrt_hybrid.py VIDEO --box x,y,w,h [--start N] [--width 640] [--model PATH] [--csv out.csv] [--video out.mp4]"""
    import argparse
    import csv
    import os

    ap = argparse.ArgumentParser()
    ap.add_argument("video")
    ap.add_argument("--box", required=True, help="x,y,w,h in pixels of the (resized) frame, e.g. 228,75,115,155")
    ap.add_argument("--start", type=int, default=0)
    ap.add_argument("--width", type=int, default=640, help="resize frames to this width (0 = native)")
    ap.add_argument("--model", default=os.path.join(os.path.dirname(os.path.abspath(__file__)), "models",
                                                    "object_tracking_vittrack_2023sep.onnx"))
    ap.add_argument("--update", default="off", choices=["off", "verified"])
    ap.add_argument("--csv")
    ap.add_argument("--video-out")
    a = ap.parse_args()
    cap = cv2.VideoCapture(a.video)
    fps = cap.get(cv2.CAP_PROP_FPS) or 30.0
    tracker = VitCsrtHybrid(HybridConfig(model_path=a.model, template_update=a.update))
    rows, vw, i = [], None, -1
    while True:
        ok, f = cap.read()
        if not ok:
            break
        i += 1
        if a.width and f.shape[1] != a.width:
            f = cv2.resize(f, (a.width, int(round(f.shape[0] * a.width / f.shape[1]))), interpolation=cv2.INTER_AREA)
        if i < a.start:
            continue
        r = tracker.init(f, tuple(int(v) for v in a.box.split(","))) if i == a.start else tracker.update(f)
        rows.append((i, *r.box, "" if r.score is None else f"{r.score:.3f}", r.state))
        if a.video_out:
            if vw is None:
                vw = cv2.VideoWriter(a.video_out, cv2.VideoWriter_fourcc(*"mp4v"), fps, (f.shape[1], f.shape[0]))
            g = f.copy()
            x, y, w, h = r.box
            cv2.rectangle(g, (x, y), (x + w, y + h), (0, 255, 255) if r.healthy else (0, 0, 255), 2)
            cv2.putText(g, f"f{i} {r.state} {'' if r.score is None else '%.2f' % r.score}", (8, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)
            vw.write(g)
    if vw:
        vw.release()
    if a.csv:
        with open(a.csv, "w", newline="") as fh:
            w = csv.writer(fh)
            w.writerow(["frame", "x", "y", "w", "h", "score", "state"])
            w.writerows(rows)
    print(f"{len(rows)} frames tracked; states: " + ", ".join(f"{s}={sum(1 for r in rows if r[-1] == s)}" for s in sorted({r[-1] for r in rows})))


if __name__ == "__main__":
    _demo()
