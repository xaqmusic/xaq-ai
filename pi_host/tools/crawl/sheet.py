"""crawl sheet -- a contact sheet of the zone camera for any window of a finished experiment, each tile annotated with the
robot's own record at that instant.

    pi_host/tools/crawl.sh sheet ~/xaq_robot_runs/mission_*/e04 85 95 [--n 12] [--cols 4] [--crop x0,y0,x1,y1] [--out f.jpg]

t0 and t1 are seconds from the experiment's first brain-diag row.  Offline: it reads only what is on disk (the experiment's
robot/brain_diag.jsonl and feed.jsonl, and the tap's zone_index.jsonl with the frames it lists), so it works long after the
run.  Clocks: the diag's `t` (s) and the feed's and the zone index's `t_ms` (ms) are all the Pi's clock; that clock restarts
with the Pi, so a zone index is used only if its laptop times (`rt`) also cover the experiment's record.

Each tile: +t in the run, the leg in the air by its physical name with the stepper's phase, the attitude (nose-up and
left-up, deg), and the bus current (A) from the 50 Hz feed nearest the frame.
"""
from __future__ import annotations

import argparse
import glob
import json
import math
import os
from pathlib import Path

SIM_TO_PHYS = ["FR", "FL", "RR", "RL"]           # the stepper's legs are sim names: sim fl = physical FR, fr = FL, rl = RR, rr = RL


def _rows(p: Path):
    out = []
    with open(p) as f:
        for line in f:
            try:
                out.append(json.loads(line))
            except ValueError:
                pass
    return out


def _deg(v) -> float:
    try:
        return math.degrees(math.asin(max(-1.0, min(1.0, float(v)))))
    except (TypeError, ValueError):
        return float("nan")


def zone_frames(t0_ms: float, t1_ms: float, rt_lo: float, rt_hi: float, root: Path):
    """(t_ms, rt, path) of every zone frame on disk in [t0_ms, t1_ms] whose laptop time lies in [rt_lo, rt_hi]."""
    got = []
    for idx in sorted(glob.glob(str(root / "live_*" / "zone_index.jsonl"))):
        for z in _rows(Path(idx)):
            t, rt = z.get("t_ms"), z.get("rt")
            if t is None or rt is None or not (t0_ms <= t <= t1_ms) or not (rt_lo <= rt <= rt_hi):
                continue
            if z.get("path") and os.path.exists(z["path"]):
                got.append((float(t), float(rt), z["path"]))
    got.sort()
    return got


def main(argv: list) -> int:
    import bisect
    import cv2
    import numpy as np
    ap = argparse.ArgumentParser(prog="crawl sheet")
    ap.add_argument("exp", help="an experiment's directory (mission_*/eNN)")
    ap.add_argument("t0", type=float, help="seconds from the experiment's first diag row")
    ap.add_argument("t1", type=float)
    ap.add_argument("--n", type=int, default=12, help="tiles (0 = every frame in the window)")
    ap.add_argument("--cols", type=int, default=4)
    ap.add_argument("--tile", default="480x270")
    ap.add_argument("--crop", help="x0,y0,x1,y1 in camera pixels, before scaling")
    ap.add_argument("--root", default="~/xaq_robot_runs")
    ap.add_argument("--out")
    a = ap.parse_args(argv)
    exp = Path(os.path.expanduser(a.exp)).resolve()
    diag = [r for r in _rows(exp / "robot" / "brain_diag.jsonl") if "t" in r]
    feed = _rows(exp / "robot" / "feed.jsonl")
    if not diag:
        print(f"crawl sheet: no brain_diag rows in {exp}")
        return 1
    t_run0 = float(diag[0]["t"])
    w0, w1 = (t_run0 + a.t0) * 1000.0, (t_run0 + a.t1) * 1000.0
    # the experiment's own record was written within a day of its files; that disambiguates the Pi clock across reboots
    mt = os.path.getmtime(exp / "robot" / "brain_diag.jsonl") * 1000.0
    frames = zone_frames(w0, w1, mt - 86400e3, mt + 600e3, Path(os.path.expanduser(a.root)))
    if not frames:
        print(f"crawl sheet: no zone frames on disk for +{a.t0}..+{a.t1} s (Pi clock {w0:.0f}..{w1:.0f} ms)")
        return 1
    n = len(frames) if a.n <= 0 else min(a.n, len(frames))
    pick = [frames[round(k * (len(frames) - 1) / max(1, n - 1))] for k in range(n)]
    dt_ = [float(r["t"]) * 1000.0 for r in diag]
    ft = [float(f.get("t", 0)) for f in feed]
    tw, th = (int(x) for x in a.tile.split("x"))
    crop = [int(v) for v in a.crop.split(",")] if a.crop else None
    rows = (n + a.cols - 1) // a.cols
    sheet = np.zeros((rows * (th + 38), a.cols * tw, 3), np.uint8)
    lines_out = []
    for k, (t, rt, path) in enumerate(pick):
        img = cv2.imread(path)
        if img is None:
            continue
        if crop:
            img = img[crop[1]:crop[3], crop[0]:crop[2]]
        img = cv2.resize(img, (tw, th), interpolation=cv2.INTER_AREA)
        i = min(len(dt_) - 1, max(0, bisect.bisect_left(dt_, t)))
        if i > 0 and abs(dt_[i - 1] - t) < abs(dt_[i] - t):
            i -= 1
        m = diag[i].get("mods", {})
        ps = m.get("pose_sequencer", {}) or {}
        me = m.get("motor_epm", {}) or {}
        leg = ps.get("leg")
        phase = str(ps.get("phase", "?"))
        who = SIM_TO_PHYS[int(leg)] if isinstance(leg, (int, float)) and 0 <= int(leg) < 4 and phase not in ("idle", "shift", "settle") else "-"
        j = min(len(ft) - 1, max(0, bisect.bisect_left(ft, t))) if ft else None
        amp = float((feed[j] or {}).get("i_a", float("nan"))) if j is not None else float("nan")
        nose, left = _deg(me.get("tilt_pitch")), _deg(me.get("tilt_roll"))
        top = f"+{(t / 1000.0 - t_run0):.2f}s  {who} {phase}"
        bot = f"nose {nose:+.1f}  left {left:+.1f}  {amp:.2f} A"
        r_, c_ = divmod(k, a.cols)
        y = r_ * (th + 38)
        sheet[y:y + th, c_ * tw:(c_ + 1) * tw] = img
        cv2.putText(sheet, top, (c_ * tw + 6, y + th + 16), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1, cv2.LINE_AA)
        cv2.putText(sheet, bot, (c_ * tw + 6, y + th + 33), cv2.FONT_HERSHEY_SIMPLEX, 0.5,
                    (80, 80, 255) if amp >= 1.0 else (200, 200, 200), 1, cv2.LINE_AA)
        lines_out.append(f"{top:28s} {bot}")
    out = Path(os.path.expanduser(a.out)) if a.out else exp / "zone" / f"sheet_{a.t0:g}_{a.t1:g}.jpg"
    out.parent.mkdir(parents=True, exist_ok=True)
    cv2.imwrite(str(out), sheet, [cv2.IMWRITE_JPEG_QUALITY, 88])
    span = (frames[-1][0] - frames[0][0]) / 1000.0
    print(f"crawl sheet: {len(frames)} frames in the window ({(len(frames) - 1) / span:.1f} fps), {n} tiles -> {out}" if span > 0
          else f"crawl sheet: {n} tiles -> {out}")
    for s in lines_out:
        print("  " + s)
    return 0
