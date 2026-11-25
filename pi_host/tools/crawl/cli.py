"""crawl -- the live harness's command line (plan §3).  Stage 0: observation only.

    crawl tap [--host H]                 record and watch (runs until Ctrl-C); everything below asks a running tap
    crawl status                         the tap's sources, their ages, the session directory
    crawl now                            one compact frame: feed, bench, stepper, camera, the last alerts
    crawl window SRC [--last S | --t0 MS --t1 MS] [--fields a.b,c] [--every N]
                                         raw rows from the tap's 10-minute ring (SRC: state bench diag lite host)
    crawl events [--last N] [--all] [--follow [--no-digest]]
                                         recent events; --follow prints the live stream (alerts, context, digests)
                                         line by line until the tap stops -- what the Monitor tool watches.
                                         Never filter it through a shell pipe (see follow())
    crawl cam [--at MS] [--brain] [--scale K]
    crawl sheet EXP T0 T1 [--n 12] [--crop x0,y0,x1,y1]   the zone camera over a window of a finished run, each tile annotated
                                         the camera frame nearest a Pi-clock time (default: the latest) as a PNG
    crawl zone [--at MS] [--device D]    the overhead webcam's frame nearest a Pi-clock time (default: the latest) as a
                                         JPEG path; with no tap running, one frame straight from the device
    crawl mark TEXT                      a label in benchd's record and the session's
    crawl replay DASHRUN_DIR [--events]  the watchers over a recorded dash run (no tap needed)

  Missions (plan §10): short experiments the harness runs from start to finish, inside the robot's envelope.
    crawl mission [--host H] [--label L] hold the session with the robot (runs until stowed; Ctrl-C stows)
    crawl exp run SPEC.json [--hypothesis FILE] [--no-wait]
                                         one experiment: preflight, run, freeze, stand, report card (crawl/spec.py)
    crawl exp status | abort [WHY]       the session and the experiment in flight; end it now
    crawl stand | crawl stow             between experiments: the start pose again; end the session (rescue pose)

Times are the Pi's CLOCK_MONOTONIC in ms, the clock every event line shows (t=... s).
"""
from __future__ import annotations

import json
import os
import sys
import time
from pathlib import Path

import zmq

from .tap import QUERY_PORT
from .mission import MISSION_PORT


def ask(req: dict, port: int = QUERY_PORT, timeout_ms: int = 3000):
    s = zmq.Context.instance().socket(zmq.REQ)
    s.setsockopt(zmq.RCVTIMEO, timeout_ms)
    s.setsockopt(zmq.LINGER, 0)
    s.connect(f"tcp://127.0.0.1:{port}")
    try:
        s.send_json(req)
        return s.recv_json()
    except zmq.Again:
        return None
    finally:
        s.close()


def _need(rep):
    if rep is None:
        print("crawl: no tap answering on 127.0.0.1:%d -- start one with `crawl tap`" % QUERY_PORT, file=sys.stderr)
        sys.exit(2)
    if not rep.get("ok", False):
        print("crawl: " + str(rep.get("error")), file=sys.stderr)
        sys.exit(1)
    return rep


def _table(rows: list):
    if not rows:
        print("(no rows)")
        return
    keys = list(rows[0].keys())
    simple = all(not isinstance(r.get(k), (dict,)) for r in rows for k in keys)
    if not simple or len(keys) > 12:
        for r in rows:
            print(json.dumps(r, separators=(",", ":")))
        return
    def cell(v):
        if isinstance(v, float):
            return f"{v:.4g}"
        return json.dumps(v, separators=(",", ":")) if isinstance(v, list) else str(v)
    cols = [[k] + [cell(r.get(k)) for r in rows] for k in keys]
    widths = [max(len(c) for c in col) for col in cols]
    for i in range(len(rows) + 1):
        print("  ".join(col[i].ljust(w) for col, w in zip(cols, widths)))


def follow(port: int = QUERY_PORT, backlog: int = 20, digests: bool = True) -> int:
    """Print events.log as it grows.  Filtering lives HERE, not in a shell pipe after it: in blocks1 (2026-11-23) a
    `| awk ...` filter (mawk buffers a pipe's input unless run with -W interactive) held every alert for the last 14
    minutes of the run, and the experimenter answered from snapshots believing the stream was quiet."""
    rep = _need(ask({"verb": "status"}, port))
    path = Path(rep["dir"]) / "events.log"
    with open(path) as f:
        lines = f.readlines()
        for line in (lines[-backlog:] if backlog > 0 else []):
            if digests or " digest " not in line:
                print(line.rstrip(), flush=True)
        quiet_since = None
        while True:
            line = f.readline()
            if line:
                if digests or " digest " not in line:
                    print(line.rstrip(), flush=True)
                continue
            time.sleep(0.25)
            if quiet_since is None:
                quiet_since = time.time()
            if time.time() - quiet_since > 5.0:
                quiet_since = None
                if ask({"verb": "status"}, port, timeout_ms=1500) is None:
                    print("crawl events: the tap is not answering (stopped or hung) -- follow ends", flush=True)
                    return 3


def _mneed(rep):
    if rep is None:
        print("crawl: no mission answering on 127.0.0.1:%d -- start one with `crawl mission`" % MISSION_PORT,
              file=sys.stderr)
        sys.exit(2)
    if not rep.get("ok", False):
        print("crawl: " + str(rep.get("error")), file=sys.stderr)
        sys.exit(1)
    return rep


def exp_cmd(cmd: str, rest: list) -> int:
    import argparse
    if cmd in ("stand", "stow"):
        print(json.dumps(_mneed(ask({"verb": cmd}, MISSION_PORT))))
        return 0
    if not rest:
        print("crawl exp run SPEC.json | status | abort [WHY]", file=sys.stderr)
        return 2
    sub, rest = rest[0], rest[1:]
    if sub == "status":
        print(json.dumps(_mneed(ask({"verb": "status"}, MISSION_PORT)), indent=1))
        return 0
    if sub == "abort":
        print(json.dumps(_mneed(ask({"verb": "abort", "why": " ".join(rest) or "experimenter"}, MISSION_PORT))))
        return 0
    if sub != "run":
        print(f"crawl exp: unknown {sub!r}", file=sys.stderr)
        return 2
    ap = argparse.ArgumentParser(prog="crawl exp run")
    ap.add_argument("spec")
    ap.add_argument("--hypothesis", help="a file kept beside the record, never shown to a digester")
    ap.add_argument("--no-wait", action="store_true")
    ap.add_argument("--timeout", type=float, default=240.0)
    a = ap.parse_args(rest)
    spec = json.loads(Path(a.spec).read_text())
    hyp = Path(a.hypothesis).read_text() if a.hypothesis else None
    rep = _mneed(ask({"verb": "run", "spec": spec, "hypothesis": hyp}, MISSION_PORT, timeout_ms=8000))
    print(f"experiment {rep['id']} sent ({rep['preflight']}); record {rep['dir']}", flush=True)
    if a.no_wait:
        return 0
    t_end, said = time.time() + a.timeout, None
    while time.time() < t_end:
        st = ask({"verb": "status"}, MISSION_PORT, timeout_ms=2000)
        if st is None:
            print("crawl: the mission stopped answering", file=sys.stderr)
            return 3
        cur = st.get("current")
        line = f"robot {st.get('robot')}" + (f", running since t={cur['t_resume_ms'] / 1000:.2f} s" if cur and cur.get("t_resume_ms") else "")
        if cur and cur.get("abort_sent"):
            line += f", abort sent: {cur['abort_sent']}"
        if line != said:
            print(line, flush=True)
            said = line
        done = next((d for d in st.get("done", []) if d.get("id") == rep["id"]), None)
        if done:
            print(f"ended: {done.get('why')}; end pose {done.get('end')}")
            print(f"card: {done.get('card') or done.get('card_error')}")
            return 0
        time.sleep(0.5)
    print("crawl: timed out waiting for the card (the experiment may still be ending)", file=sys.stderr)
    return 3


def main(argv: list) -> int:
    if not argv or argv[0] in ("-h", "--help", "help"):
        print(__doc__)
        return 0
    cmd, rest = argv[0], argv[1:]
    if cmd == "tap":
        from .tap import main as tap_main
        return tap_main(rest)
    if cmd == "replay":
        from .replay import main as replay_main
        return replay_main(rest)
    if cmd == "sheet":
        from .sheet import main as sheet_main
        return sheet_main(rest)
    if cmd == "mission":
        from .mission import main as mission_main
        return mission_main(rest)
    if cmd in ("exp", "stand", "stow"):
        return exp_cmd(cmd, rest)
    import argparse
    if cmd == "status":
        print(json.dumps(_need(ask({"verb": "status"})), indent=1))
        return 0
    if cmd == "now":
        print(json.dumps(_need(ask({"verb": "now"})), indent=1))
        return 0
    if cmd == "window":
        ap = argparse.ArgumentParser(prog="crawl window")
        ap.add_argument("src")
        ap.add_argument("--last", type=float, default=5.0)
        ap.add_argument("--t0", type=float)
        ap.add_argument("--t1", type=float)
        ap.add_argument("--fields")
        ap.add_argument("--every", type=int, default=1)
        ap.add_argument("--max", type=int, default=2000)
        a = ap.parse_args(rest)
        req = {"verb": "window", "src": a.src, "last_s": a.last, "every": a.every, "max": a.max}
        if a.t0 is not None:
            req["t0_ms"] = a.t0
        if a.t1 is not None:
            req["t1_ms"] = a.t1
        if a.fields:
            req["fields"] = a.fields.split(",")
        rep = _need(ask(req))
        print(f"# {rep['src']}  t0={rep['t0_ms']}  t1={rep['t1_ms']}  rows={len(rep['rows'])}")
        _table(rep["rows"])
        return 0
    if cmd == "events":
        ap = argparse.ArgumentParser(prog="crawl events")
        ap.add_argument("--last", type=int, default=30)
        ap.add_argument("--all", action="store_true", help="include the count-level events")
        ap.add_argument("--follow", action="store_true")
        ap.add_argument("--no-digest", action="store_true", help="with --follow: leave out the 10 s count digests")
        a = ap.parse_args(rest)
        if a.follow:
            return follow(backlog=a.last, digests=not a.no_digest)
        levels = ["alert", "context", "count"] if a.all else ["alert", "context"]
        for e in _need(ask({"verb": "events", "last": a.last, "levels": levels}))["events"]:
            print(e["line"])
        return 0
    if cmd == "cam":
        ap = argparse.ArgumentParser(prog="crawl cam")
        ap.add_argument("--at", type=float, help="Pi-clock ms (default: the latest frame)")
        ap.add_argument("--brain", action="store_true", help="also write the brain's 32x32 input plane")
        ap.add_argument("--scale", type=int, default=4)
        a = ap.parse_args(rest)
        req = {"verb": "cam", "scale": a.scale, "brain": a.brain}
        if a.at is not None:
            req["t_ms"] = a.at
        print(json.dumps(_need(ask(req)), indent=1))
        return 0
    if cmd == "zone":
        ap = argparse.ArgumentParser(prog="crawl zone")
        ap.add_argument("--at", type=float, help="Pi-clock ms (default: the latest frame)")
        ap.add_argument("--device", default="auto", help="with no tap running: the device to read (default auto)")
        a = ap.parse_args(rest)
        rep = ask({"verb": "zone", **({"t_ms": a.at} if a.at is not None else {})}, timeout_ms=1500)
        if rep is not None:
            print(json.dumps(_need(rep), indent=1))
            return 0
        from .zone import find_device, snapshot
        dev = find_device(a.device)
        if dev is None:
            print("crawl zone: no tap answering and no zone camera found (--device)", file=sys.stderr)
            return 1
        out = Path("~/xaq_robot_runs/zone_snaps").expanduser() / f"zone_{time.strftime('%Y%m%d_%H%M%S')}.jpg"
        print(json.dumps({"ok": True, "path": str(snapshot(dev, out)), "device": dev, "tap": False}, indent=1))
        return 0
    if cmd == "mark":
        if not rest:
            print("crawl mark TEXT", file=sys.stderr)
            return 2
        print(json.dumps(_need(ask({"verb": "mark", "text": " ".join(rest)}))))
        return 0
    print(f"crawl: unknown command {cmd!r}\n" + __doc__, file=sys.stderr)
    return 2
