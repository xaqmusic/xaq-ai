"""The report card after every experiment (plan §10.6), built in code from the record.

Inputs: the experiment directory (spec.json, exp_end.json, robot/ = the robot's record copied back: feed.jsonl,
brain_diag.jsonl, meta.json, host.log), and the tap (camera frames, the live events).  Outputs, in the same
directory: card.json (every number) and card.md (for reading), plus frames/*.png.  The hypothesis file is never read
here: the card is what a digester gets.

Events on the card are the watchers replayed over the robot's own record (complete, whatever the wifi did), plus the
live events only the tap has (the brain's surprise, the bench frame's supply and at-limit events).
"""
from __future__ import annotations

import json
import shutil
from collections import Counter
from pathlib import Path
from typing import Callable, Optional

from .events import Watchers, level_of
from .replay import _rows, stepper_params
from .wire import PHYS_LEGS

COUNTERS = ("landings", "plans", "plan_none", "plan_skips", "hangs", "retreats", "obstacle_hits", "phase_timeouts",
            "edge_stuck", "shift_blocked", "missed", "lower_sunk", "cycles")
MAX_ALERT_FRAMES = 6
FSR_TOUCH = 20


def _pct(xs, q):
    if not xs:
        return None
    s = sorted(xs)
    return s[min(len(s) - 1, int(q * (len(s) - 1) + 0.5))]


def _sum(v):
    if isinstance(v, list):
        return sum(x for x in v if isinstance(x, (int, float)))
    return v if isinstance(v, (int, float)) else None


def summarise(robot_dir: Path, t0: float, t1: float, config: Optional[str]) -> dict:
    """Numbers over the brain's window [t0, t1] (Pi ms) from the robot's own record."""
    feed = [r for _, _, r in _rows(robot_dir / "feed.jsonl", "state") if t0 <= r.get("t", 0) <= t1]
    diag = [(t, r) for t, _, r in _rows(robot_dir / "brain_diag.jsonl", "diag") if t0 <= t <= t1]
    out: dict = {"feed_frames": len(feed), "diag_rows": len(diag), "window_s": round((t1 - t0) / 1000.0, 2)}
    i = [r["i_a"] for r in feed if isinstance(r.get("i_a"), (int, float))]
    out["current_a"] = {"mean": round(sum(i) / len(i), 3) if i else None,
                        "p95": round(_pct(i, 0.95), 3) if i else None, "max": round(max(i), 3) if i else None}
    moved = sum(1 for a, b in zip(feed, feed[1:]) if a.get("us") != b.get("us"))
    out["commands_moving_frac"] = round(moved / max(1, len(feed) - 1), 3)
    touch = [0, 0, 0, 0]
    for r in feed:
        for k, v in enumerate((r.get("fsr") or [])[:4]):
            touch[k] += 1 if isinstance(v, (int, float)) and v >= FSR_TOUCH else 0
    out["pad_touch_frac_phys"] = {PHYS_LEGS[k]: round(touch[k] / max(1, len(feed)), 3) for k in range(4)}
    out["stopped_frames"] = sum(1 for r in feed if r.get("stopped"))
    ps = [(t, (r.get("mods") or {}).get("pose_sequencer")) for t, r in diag]
    ps = [(t, p) for t, p in ps if isinstance(p, dict)]
    if ps:
        a, b = ps[0][1], ps[-1][1]
        out["stepper"] = {k: (None if _sum(b.get(k)) is None or _sum(a.get(k)) is None else _sum(b.get(k)) - _sum(a.get(k)))
                          for k in COUNTERS}
        st_a, st_b = a.get("stall") or [0], b.get("stall") or [0]
        out["stepper"]["stall_episodes"] = (st_b[0] - st_a[0]) if st_a and st_b else None
        phases = Counter(p.get("phase") for _, p in ps)
        out["stepper"]["phase_share"] = {k: round(v / len(ps), 3) for k, v in phases.most_common()}
        eng = [p.get("engage") for _, p in ps if isinstance(p.get("engage"), (int, float))]
        out["stepper"]["engage_min"] = min(eng) if eng else None
        sag = [max((x for x in (p.get("sag_now") or []) if isinstance(x, (int, float))), default=0.0) for _, p in ps]
        out["stepper"]["sag_max_mm"] = round(1000.0 * max(sag), 1) if sag else None
        oa, ob = a.get("odom"), b.get("odom")
        if isinstance(oa, list) and isinstance(ob, list) and len(oa) >= 2 and len(ob) >= 2:
            dx, dy = ob[0] - oa[0], ob[1] - oa[1]
            out["stepper"]["odom_m"] = {"dx": round(dx, 3), "dy": round(dy, 3), "dist": round((dx * dx + dy * dy) ** 0.5, 3),
                                        "note": "the stepper's own dead reckoning, not ground truth"}
    w = Watchers(stepper_params=stepper_params(config))
    evs = []
    import heapq
    merged = heapq.merge(_rows(robot_dir / "feed.jsonl", "state"), _rows(robot_dir / "brain_diag.jsonl", "diag"),
                         key=lambda x: x[0])
    for t, kind, r in merged:
        got = w.on_state(r) if kind == "state" else w.on_diag(r)
        evs += [e for e in got if t0 <= e.t_ms <= t1 + 1000.0 and e.name != "heartbeat"]
    out["events_replayed"] = [e.as_dict() | {"line": e.line()} for e in evs]
    out["event_counts"] = dict(Counter(e.name for e in evs))
    return out


def build_card(exp_dir: Path, spec: dict, end: dict, tap: Optional[Callable[[dict], Optional[dict]]] = None) -> Path:
    exp_dir = Path(exp_dir)
    robot = exp_dir / "robot"
    t_res, t_stop, t_end = end.get("t_resume_ms"), end.get("t_stop_ms"), end.get("t_end_ms")
    card: dict = {"id": spec.get("id"), "config": spec.get("config"), "walker": spec.get("walker"),
                  "scene": spec.get("scene"), "note": spec.get("note"), "duration_asked_s": spec.get("duration_s"),
                  "params": end.get("params"), "schedule_sent": end.get("schedule"), "why_ended": end.get("why"),
                  "end_pose": end.get("end"), "stand_landed": end.get("stand_landed"),
                  "external_stop": end.get("external_stop"), "engage_readback": end.get("engage_readback"),
                  "t_resume_ms": t_res, "t_stop_ms": t_stop, "t_end_ms": t_end,
                  "ran_s": None if t_res is None or t_stop is None else round((t_stop - t_res) / 1000.0, 2),
                  "copy_error": end.get("copy_error")}
    if t_res is not None and t_stop is not None and robot.exists():
        card["robot"] = summarise(robot, t_res, t_stop, spec.get("config"))
    live = []
    frames = []
    if tap is not None and t_res is not None:
        rep = tap({"verb": "events", "last": 500, "since_ms": t_res - 1000.0,
                   "levels": ["alert", "context", "count"]}) or {}
        live = [e for e in rep.get("events", []) if (t_end is None or e.get("t_ms", 0) <= t_end + 1000.0)
                and e.get("src") in ("lite", "bench", "host", "video")]
        card["live_events"] = [e.get("line") for e in live]
        fdir = exp_dir / "frames"
        fdir.mkdir(exist_ok=True)
        alerts = [e for e in (card.get("robot") or {}).get("events_replayed", []) if level_of(e["name"]) == "alert"]
        want = [("start", t_res + 500.0)] + [(a["name"], a["t_ms"]) for a in alerts[:MAX_ALERT_FRAMES]]
        want += [("stop", t_stop), ("end", t_end)]
        for label, t in want:
            if t is None:
                continue
            r = tap({"verb": "cam", "t_ms": t, "scale": 4})
            if r and r.get("ok") and r.get("path") and abs((r.get("t_ms") or 0) - t) < 1500.0:
                dst = fdir / f"{label}_{int(t)}.png"
                shutil.copyfile(r["path"], dst)
                frames.append({"label": label, "t_ms": t, "frame_t_ms": r.get("t_ms"), "path": str(dst)})
        card["frames"] = frames
        if not frames:
            card["frames_note"] = "no camera frame near these times in the tap (camera off or the tap's 30 s video ring passed)"
        zst = (tap({"verb": "status"}) or {}).get("zone")
        if zst is not None:
            zdir = exp_dir / "zone"
            z = tap({"verb": "zone_clip", "t0": t_res - 1000.0, "t1": (t_end or t_stop or t_res) + 1000.0,
                     "out_dir": str(zdir), "clock": "t_ms", "label": str(spec.get("id") or "")}) or {}
            card["zone"] = {k: z.get(k) for k in ("ok", "error", "frames", "fps_eff", "sheet", "sheet_times_s", "mp4")}
            zf = []
            for label, t in want:
                if t is None:
                    continue
                r = tap({"verb": "zone", "t_ms": t})
                if r and r.get("ok") and abs((r.get("t_ms") or 0) - t) < 1500.0:
                    dst = zdir / f"{label}_{int(t)}.jpg"
                    zdir.mkdir(exist_ok=True)
                    shutil.copyfile(r["path"], dst)
                    zf.append({"label": label, "t_ms": t, "frame_t_ms": r.get("t_ms"), "path": str(dst)})
            card["zone"]["frames_at"] = zf
    (exp_dir / "card.json").write_text(json.dumps(card, indent=1, default=str))
    (exp_dir / "card.md").write_text(render(card))
    return exp_dir / "card.md"


def render(c: dict) -> str:
    L = [f"# Experiment {c.get('id')}", ""]
    L.append(f"- config `{c.get('config')}`, walker **{c.get('walker')}**, asked {c.get('duration_asked_s')} s, "
             f"ran **{c.get('ran_s')} s**, ended: **{c.get('why_ended')}**, end pose {c.get('end_pose')}"
             + ("" if c.get("stand_landed") in (None, True) else " (the stand recall did NOT land)"))
    if c.get("scene"):
        L.append(f"- scene: {c['scene']}")
    if c.get("params"):
        L.append("- set before the run: " + ", ".join(f"{m}.{k}={v}{'' if ok else ' REFUSED'}" for m, k, v, ok in c["params"]))
    if c.get("schedule_sent"):
        L.append("- schedule: " + ", ".join(f"t={t}s {m}.{k}={v}{'' if ok else ' REFUSED'}" for t, m, k, v, ok in c["schedule_sent"]))
    if c.get("engage_readback") is not None:
        L.append(f"- the stepper's engage read back after resume: {c['engage_readback']}")
    if c.get("copy_error"):
        L.append(f"- ⚠ the robot's record did not copy back: {c['copy_error']}")
    r = c.get("robot")
    if r:
        L += ["", "## The robot's record", ""]
        cur = r["current_a"]
        L.append(f"- {r['feed_frames']} feed frames, {r['diag_rows']} diag rows over {r['window_s']} s; commands moving "
                 f"{100 * r['commands_moving_frac']:.0f}% of frames; stopped frames {r['stopped_frames']}")
        L.append(f"- bus current: mean {cur['mean']} A, p95 {cur['p95']} A, max {cur['max']} A")
        L.append("- pads at or over 20 counts (share of frames, physical legs): "
                 + ", ".join(f"{k} {v}" for k, v in r["pad_touch_frac_phys"].items()))
        s = r.get("stepper")
        if s:
            L.append("- stepper over the run: " + ", ".join(f"{k} {s[k]}" for k in COUNTERS + ("stall_episodes",)
                                                            if s.get(k) not in (None, 0)))
            L.append(f"- phases: {s.get('phase_share')}; engage min {s.get('engage_min')}; sag max {s.get('sag_max_mm')} mm")
            if s.get("odom_m"):
                o = s["odom_m"]
                L.append(f"- the stepper's own odometry: {o['dist']} m (dx {o['dx']}, dy {o['dy']}) -- dead reckoning, not ground truth")
        L.append(f"- events: {r.get('event_counts')}")
        al = [e["line"] for e in r["events_replayed"] if level_of(e["name"]) in ("alert", "context")]
        if al:
            L += ["", "```"] + al[:40] + (["... (%d more in card.json)" % (len(al) - 40)] if len(al) > 40 else []) + ["```"]
    if c.get("live_events"):
        L += ["", "## Live events only the tap saw", "", "```"] + c["live_events"][:20] + ["```"]
    if c.get("frames"):
        L += ["", "## Camera frames (the robot's forward camera)", ""]
        L += [f"- {f['label']} at t={f['t_ms'] / 1000.0:.2f} s: `{f['path']}`" for f in c["frames"]]
    elif c.get("frames_note"):
        L += ["", f"Frames: {c['frames_note']}"]
    z = c.get("zone")
    if z:
        L += ["", "## The overhead webcam (the test zone; a harness instrument, not a brain input)", ""]
        if z.get("ok"):
            L.append(f"- contact sheet ({len(z.get('sheet_times_s') or [])} frames at +{z.get('sheet_times_s')} s from "
                     f"resume): `{z.get('sheet')}`")
            L.append(f"- {z.get('frames')} frames at {z.get('fps_eff')} fps" + (f"; video `{z['mp4']}`" if z.get("mp4") else ""))
        else:
            L.append(f"- ⚠ no overhead frames: {z.get('error')}")
        L += [f"- {f['label']} at t={f['t_ms'] / 1000.0:.2f} s: `{f['path']}`" for f in z.get("frames_at") or []]
    L += ["", "Not measured yet: distance and heading over ground (needs the webcam track); the stepper's odometry above is its own estimate."]
    return "\n".join(L) + "\n"
