#!/usr/bin/env python3
"""Evaluate the target tracker against ground truth from the simulator.

    source scripts/env.sh
    python tools/track_eval.py record [--scenario suv] [--seconds 40]   # gz only, no SITL
    python tools/track_eval.py run    [--scenario suv] [--video]        # trackers on the recording

record: Gazebo (headless) renders the FPV world without the quad, seen by a fixed camera with the
FPV camera's intrinsics (640x480, 110 deg horizontal FOV) at 30 frames/s. Frames are saved as
lossless PNG. The target is a PathFollower model, so its pose at any sim time follows from its
path, speed and start offset; projecting the corners of its mesh bounds gives an exact ground
truth box for every frame (no hand labelling).

run: the hybrid tracker (cv/vit_csrt_hybrid.py), Vit alone and CSRT alone, each started either from
the tight ground truth box or "like the operator" (a square of --box px centred on the target, what
switch SB captures at the OSD crosshair). Metric "locked" as in cv/AGENT_INSTRUCTIONS.md: the box
centre within max(w, h) of the target of the true centre; plus mean IoU. Per-frame boxes go to a CSV,
so two OpenCV versions can be compared frame by frame on the same frames.

Output: ~/.fpvsim/track_eval/<scenario>/ (frames/, gt.json, results_<cv version>.json/.csv).
"""
import argparse
import csv
import glob
import json
import math
import os
import re
import subprocess
import sys
import time

import cv2
import numpy as np

ROOT = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
sys.path.insert(0, os.path.join(ROOT, "cv"))
OUT = os.path.expanduser("~/.fpvsim/track_eval")
W, H, HFOV, FPS = 640, 480, 1.92, 30

# Scenarios: target mover model, fixed camera pose (x, y, z, pitch down deg, yaw deg ENU).
SCENARIOS = {
    # The SUV's figure eight seen from its south side: distance 25-70 m, turns, scale changes.
    "suv": {"target": "fpv_suv", "camera": (110.0, 14.0, 6.0, 8.0, 90.0)},
    # Closer and lower: larger target, faster apparent motion, partly leaves the image.
    "suv_close": {"target": "fpv_suv", "camera": (110.0, 32.0, 3.0, 4.0, 90.0)},
    # The red car on the main road passing the parking lot: look-alike parked cars behind it.
    "road": {"target": "fpv_car_red", "camera": (40.0, -6.0, 5.0, 12.0, -90.0)},
}


# ------------------------------------------------------------------------------ geometry
def rot(roll, pitch, yaw):
    cr, sr, cp, sp, cy, sy = (math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch),
                              math.cos(yaw), math.sin(yaw))
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def project(points, cam):
    """World points (N,3) -> pixels for a gz camera (x forward, y left, z up) at cam pose."""
    x, y, z, pitch_down, yaw = cam
    R = rot(0.0, math.radians(pitch_down), math.radians(yaw))
    pc = (points - np.array([x, y, z])) @ R          # world -> camera frame (R^T p)
    fx = (W / 2) / math.tan(HFOV / 2)
    ok = pc[:, 0] > 0.5
    u = W / 2 - fx * pc[:, 1] / pc[:, 0]
    v = H / 2 - fx * pc[:, 2] / pc[:, 0]
    return np.stack([u, v], 1), ok


class Mover:
    """Pose of a PathFollower model at sim time t, computed exactly like plugins/PathFollower.cc."""

    def __init__(self, name):
        sdf = open(os.path.join(ROOT, "models", name, "model.sdf")).read()
        get = lambda tag: re.search(r"<%s>([^<]*)</%s>" % (tag, tag), sdf).group(1)
        self.speed, self.start, self.z = float(get("speed")), float(get("start")), float(get("z"))
        xy = [float(v) for v in get("path").split()]
        self.pts = np.array(xy).reshape(-1, 2)
        seg = np.linalg.norm(np.roll(self.pts, -1, 0) - self.pts, axis=1)
        self.cum = np.concatenate([[0.0], np.cumsum(seg)])
        self.length = self.cum[-1]
        v = np.array([[float(a) for a in l.split()[1:4]]
                      for l in open(os.path.join(ROOT, "models", name, "meshes", name + ".obj"))
                      if l.startswith("v ")])
        lo, hi = v.min(0), v.max(0)
        self.corners = np.array([[a, b, c] for a in (lo[0], hi[0]) for b in (lo[1], hi[1])
                                 for c in (lo[2], hi[2])])

    def pose(self, t):
        s = (self.start * self.length + self.speed * t) % self.length
        i = min(int(np.searchsorted(self.cum, s, side="right")) - 1, len(self.pts) - 1)
        a, b = self.pts[i], self.pts[(i + 1) % len(self.pts)]
        f = (s - self.cum[i]) / max(self.cum[i + 1] - self.cum[i], 1e-9)
        p = a + (b - a) * f
        return p[0], p[1], math.atan2(b[1] - a[1], b[0] - a[0])

    def box(self, t, cam):
        """Ground truth box (x, y, w, h) clipped to the image, and the visible fraction."""
        x, y, yaw = self.pose(t)
        c, s = math.cos(yaw), math.sin(yaw)
        world = np.array([[x + c * px - s * py, y + s * px + c * py, self.z + pz] for px, py, pz in self.corners])
        uv, ok = project(world, cam)
        if not ok.all():
            return None, 0.0
        x0, y0 = uv.min(0)
        x1, y1 = uv.max(0)
        full = (x1 - x0) * (y1 - y0)
        cx0, cy0, cx1, cy1 = max(x0, 0), max(y0, 0), min(x1, W), min(y1, H)
        if cx1 <= cx0 or cy1 <= cy0:
            return None, 0.0
        vis = (cx1 - cx0) * (cy1 - cy0) / max(full, 1e-9)
        return (cx0, cy0, cx1 - cx0, cy1 - cy0), vis


# ------------------------------------------------------------------------------ record
def record(scenario, seconds):
    from gz.msgs10.image_pb2 import Image
    from gz.transport13 import Node

    if subprocess.run(["pgrep", "-f", "^gz sim"], capture_output=True).returncode == 0:
        sys.exit("A Gazebo simulation is already running; stop it first (same world, same topics).")
    sc = SCENARIOS[scenario]
    d = os.path.join(OUT, scenario)
    fdir = os.path.join(d, "frames")
    os.makedirs(fdir, exist_ok=True)
    for f in glob.glob(os.path.join(fdir, "*.png")):
        os.remove(f)

    world = open(os.path.join(ROOT, "worlds", "fpv_field.sdf")).read()
    world = re.sub(r"\s*<!-- Quad on the pad.*?</include>", "", world, flags=re.S)
    x, y, z, pd, yaw = sc["camera"]
    cam_sdf = """
    <model name="eval_camera"><static>true</static><link name="l">
      <sensor name="cam" type="camera"><pose>%f %f %f 0 %f %f</pose>
        <always_on>1</always_on><update_rate>%d</update_rate><topic>/eval/camera</topic>
        <camera><horizontal_fov>%f</horizontal_fov>
          <image><width>%d</width><height>%d</height><format>R8G8B8</format></image>
          <clip><near>0.05</near><far>1500</far></clip></camera></sensor></link></model>
""" % (x, y, z, math.radians(pd), math.radians(yaw), FPS, HFOV, W, H)
    world = world.replace("  </world>", cam_sdf + "  </world>")
    wpath = os.path.join(d, "world.sdf")
    open(wpath, "w").write(world)

    log = open(os.path.join(d, "gz.log"), "w")
    gz = subprocess.Popen(["gz", "sim", "-s", "-r", "-v2", wpath], stdout=log, stderr=log,
                          start_new_session=True)
    stamps, frames = [], []
    node = Node()

    def cb(msg):
        if len(stamps) < seconds * FPS:
            stamps.append(msg.header.stamp.sec + msg.header.stamp.nsec * 1e-9)
            frames.append(msg)

    try:
        node.subscribe(Image, "/eval/camera", cb)
        t0 = time.time()
        while len(stamps) < seconds * FPS and time.time() - t0 < seconds * 4 + 60:
            time.sleep(0.2)
    finally:
        # gz forks into its own process groups but stays in this session (see scripts/sim.sh).
        os.kill(gz.pid, 2)
        for _ in range(60):
            if subprocess.run(["pgrep", "-s", str(gz.pid)], capture_output=True).returncode != 0:
                break
            time.sleep(0.25)
        subprocess.run(["pkill", "-KILL", "-s", str(gz.pid)], capture_output=True)

    mover = Mover(sc["target"])
    gt = []
    for i, (t, msg) in enumerate(zip(stamps, frames)):
        rgb = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width, 3)
        cv2.imwrite(os.path.join(fdir, "%05d.png" % i), cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR))
        box, vis = mover.box(t, sc["camera"])
        gt.append({"frame": i, "t": t, "box": [round(v, 1) for v in box] if box else None,
                   "visible": round(vis, 3)})
    json.dump({"scenario": scenario, **sc, "fps": FPS, "frames": gt}, open(os.path.join(d, "gt.json"), "w"),
              indent=1)
    print("recorded %d frames (sim time %.1f-%.1f s) to %s" % (len(gt), stamps[0], stamps[-1], d))


# ------------------------------------------------------------------------------ run
class _Single:
    """Vit or CSRT alone, same interface as the hybrid for scoring."""

    def __init__(self, kind, model):
        self.kind = kind
        if kind == "vit":
            p = cv2.TrackerVit_Params()
            p.net = model
            self.t = cv2.TrackerVit_create(p)
        else:
            create = getattr(getattr(cv2, "legacy", None), "TrackerCSRT_create", None) or cv2.TrackerCSRT_create
            self.t = create()

    def init(self, frame, box):
        self.t.init(frame, tuple(int(v) for v in box))

    def update(self, frame):
        try:
            _, b = self.t.update(frame)
            return tuple(int(round(v)) for v in b)
        except cv2.error:
            return None


def centre(b):
    return b[0] + b[2] / 2, b[1] + b[3] / 2


def iou(a, b):
    x0, y0 = max(a[0], b[0]), max(a[1], b[1])
    x1, y1 = min(a[0] + a[2], b[0] + b[2]), min(a[1] + a[3], b[1] + b[3])
    inter = max(0, x1 - x0) * max(0, y1 - y0)
    return inter / max(a[2] * a[3] + b[2] * b[3] - inter, 1e-9)


def run(scenario, box_px, video):
    from vit_csrt_hybrid import HybridConfig, VitCsrtHybrid

    d = os.path.join(OUT, scenario)
    gt = json.load(open(os.path.join(d, "gt.json")))["frames"]
    files = sorted(glob.glob(os.path.join(d, "frames", "*.png")))
    model = os.path.join(ROOT, "cv", "models", "object_tracking_vittrack_2023sep.onnx")
    # Start where the target is fully visible and at least 15 px.
    start = next(g["frame"] for g in gt if g["box"] and g["visible"] > 0.99 and min(g["box"][2:]) >= 15)
    g0 = gt[start]["box"]
    c0 = centre(g0)
    inits = {"tight": tuple(int(round(v)) for v in g0),
             "operator": (int(c0[0] - box_px / 2), int(c0[1] - box_px / 2), box_px, box_px)}
    rows, summary = [], {}
    frames = [cv2.imread(f) for f in files]
    for tracker_name in ("hybrid", "vit", "csrt"):
        for init_name, init_box in inits.items():
            if tracker_name == "hybrid":
                trk = VitCsrtHybrid(HybridConfig(model_path=model))
            else:
                trk = _Single(tracker_name, model)
            trk.init(frames[start], init_box)
            locked = scored = 0
            ious, times = [], []
            for i in range(start + 1, len(frames)):
                t0 = time.perf_counter()
                r = trk.update(frames[i])
                times.append(time.perf_counter() - t0)
                b = r.box if tracker_name == "hybrid" else r
                state = r.state if tracker_name == "hybrid" else ""
                g = gt[i]["box"]
                ok = None
                if g and gt[i]["visible"] > 0.5:
                    scored += 1
                    if b:
                        (bx, by), (gx, gy) = centre(b), centre(g)
                        ok = math.hypot(bx - gx, by - gy) <= max(g[2], g[3])
                        locked += ok
                        ious.append(iou(b, g))
                    else:
                        ious.append(0.0)
                rows.append([tracker_name, init_name, i] + (list(b) if b else ["", "", "", ""]) + [state, ok])
            key = "%s/%s" % (tracker_name, init_name)
            summary[key] = {"locked": locked, "scored": scored, "locked_pct": round(100 * locked / max(scored, 1), 1),
                            "mean_iou": round(float(np.mean(ious)) if ious else 0.0, 3),
                            "ms_per_frame": round(1000 * float(np.mean(times)), 1)}
            print("%-16s locked %4d/%-4d (%5.1f%%)  mean IoU %.2f  %5.1f ms/frame" % (
                key, locked, scored, summary[key]["locked_pct"], summary[key]["mean_iou"],
                summary[key]["ms_per_frame"]))
    tag = "cv" + cv2.__version__
    with open(os.path.join(d, "results_%s.csv" % tag), "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["tracker", "init", "frame", "x", "y", "w", "h", "state", "locked"])
        w.writerows(rows)
    json.dump({"opencv": cv2.__version__, "start_frame": start, "init": inits, "summary": summary},
              open(os.path.join(d, "results_%s.json" % tag), "w"), indent=1)
    print("start frame %d, init boxes %s; results in %s" % (start, inits, d))
    if video:
        write_video(d, frames, gt, rows, start, tag)


def write_video(d, frames, gt, rows, start, tag):
    """Hybrid (operator init) in colour, ground truth in white."""
    sel = {r[2]: r for r in rows if r[0] == "hybrid" and r[1] == "operator"}
    out = cv2.VideoWriter(os.path.join(d, "hybrid_operator_%s.mp4" % tag), cv2.VideoWriter_fourcc(*"mp4v"), FPS, (W, H))
    for i in range(start, len(frames)):
        f = frames[i].copy()
        if gt[i]["box"]:
            x, y, w, h = [int(v) for v in gt[i]["box"]]
            cv2.rectangle(f, (x, y), (x + w, y + h), (255, 255, 255), 1)
        r = sel.get(i)
        if r and r[3] != "":
            x, y, w, h = r[3:7]
            col = {"vit": (60, 230, 60), "csrt-hold": (0, 215, 255)}.get(r[7], (40, 40, 255))
            cv2.rectangle(f, (x, y), (x + w, y + h), col, 2)
        cv2.putText(f, "f%d %s" % (i, r[7] if r else "init"), (8, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)
        out.write(f)
    out.release()


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("command", choices=("record", "run"))
    ap.add_argument("--scenario", default="suv", choices=sorted(SCENARIOS))
    ap.add_argument("--seconds", type=float, default=40)
    ap.add_argument("--box", type=int, default=40, help="operator capture square, px")
    ap.add_argument("--video", action="store_true", help="write an annotated video of the hybrid run")
    a = ap.parse_args()
    if a.command == "record":
        record(a.scenario, a.seconds)
    else:
        run(a.scenario, a.box, a.video)


if __name__ == "__main__":
    main()
