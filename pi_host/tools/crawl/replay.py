"""Replay a recorded dash run through the watchers: the rules are tested on runs that already happened.

    crawl replay <dashrun dir> [--events] [--config <config.json>]

A dash run directory (pi_host/log/dashrun_<stamp>/ on the Pi, pulled to ~/xaq_robot_runs/pi_log_*/) holds
feed.jsonl (benchd's 50 Hz state feed), brain_diag.jsonl (5 Hz module diag) and meta.json (the config's name).
Both clocks are the Pi's CLOCK_MONOTONIC (feed `t` in ms, diag `t` in s), so the rows are merged by time.

The report: event counts, and the stage 0 gate's comparison of the watcher's stall onsets (from the feed's current)
with the stepper's own shadow stall count (plan §7).
"""
from __future__ import annotations

import gzip
import heapq
import json
from collections import Counter
from pathlib import Path
from typing import Iterator, Optional

from .events import Watchers

CONFIG_DIR = Path(__file__).resolve().parents[3] / "godot_host/project/addons/ami_ogma/configs"


def _open(p: Path):
    if p.exists():
        return open(p, "rt")
    gz = p.with_name(p.name + ".gz")
    if gz.exists():
        return gzip.open(gz, "rt")
    return None


def _rows(path: Path, kind: str) -> Iterator[tuple]:
    f = _open(path)
    if f is None:
        return
    with f:
        for line in f:
            try:
                r = json.loads(line)
            except ValueError:
                continue
            t = r.get("t")
            if not isinstance(t, (int, float)):
                continue
            yield (float(t) * (1000.0 if kind == "diag" else 1.0), kind, r)


def stepper_params(config: Optional[str]) -> dict:
    """The PoseSequencer's params from a config file name or path ({} if none)."""
    if not config:
        return {}
    p = Path(config)
    if not p.exists():
        p = CONFIG_DIR / Path(config).name
    try:
        d = json.loads(p.read_text())
    except (OSError, ValueError):
        return {}
    mods = d.get("modules") or (d.get("graph") or {}).get("modules") or []
    for m in mods:
        if m.get("type") == "PoseSequencer":
            return m.get("params") or {}
    return {}


def replay(run_dir: Path, config: Optional[str] = None) -> tuple:
    """-> (events, the config name used)."""
    run_dir = Path(run_dir)
    if config is None:
        try:
            config = json.loads((run_dir / "meta.json").read_text()).get("config")
        except (OSError, ValueError):
            config = None
    w = Watchers(stepper_params=stepper_params(config))
    events = []
    merged = heapq.merge(_rows(run_dir / "feed.jsonl", "state"), _rows(run_dir / "brain_diag.jsonl", "diag"),
                         key=lambda x: x[0])
    next_clock = None
    for t, kind, r in merged:
        events += w.on_state(r) if kind == "state" else w.on_diag(r)
        if next_clock is None or t >= next_clock:          # the tap calls clock() about once a second
            events += w.clock(t)
            next_clock = t + 1000.0
    return events, config


def compare_stalls(events: list, window_ms: float = 400.0) -> dict:
    """Pair each shadow stall (the stepper's count, seen at 5 Hz) with the nearest watcher stall_on.  The diag row
    that shows a shadow increment arrives up to 200 ms after the onset, so the window is asymmetric in practice;
    `lags_ms` keeps the signed differences (shadow seen - watcher onset) for reading."""
    on = [e.t_ms for e in events if e.name == "stall_on"]
    sh = [e.t_ms for e in events if e.name == "stall_shadow"]
    lags, unmatched_shadow = [], 0
    used = set()
    for s in sh:
        best = None
        for k, o in enumerate(on):
            if k in used:
                continue
            d = s - o
            if -window_ms <= d <= window_ms + 200.0 and (best is None or abs(d) < abs(s - on[best])):
                best = k
        if best is None:
            unmatched_shadow += 1
        else:
            used.add(best)
            lags.append(round(s - on[best]))
    return {"watcher_onsets": len(on), "shadow_onsets": len(sh), "matched": len(lags),
            "shadow_only": unmatched_shadow, "watcher_only": len(on) - len(used), "lags_ms": lags}


def main(argv: list) -> int:
    import argparse
    ap = argparse.ArgumentParser(prog="crawl replay", description=__doc__.split("\n\n")[0])
    ap.add_argument("run_dir")
    ap.add_argument("--config", help="override the config named in meta.json")
    ap.add_argument("--events", action="store_true", help="print every event line")
    a = ap.parse_args(argv)
    events, cfg = replay(Path(a.run_dir), a.config)
    print(f"run {a.run_dir}")
    print(f"config {cfg}")
    if a.events:
        for e in events:
            print("  " + e.line())
    c = Counter(e.name for e in events)
    print("events: " + ", ".join(f"{k} {v}" for k, v in sorted(c.items())))
    print("stalls: " + json.dumps(compare_stalls(events)))
    return 0
