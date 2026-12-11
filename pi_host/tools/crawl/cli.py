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

  The reset navigator (plan 10.10; the overhead camera is a harness scaffold, never a brain input):
    crawl locate [FRAME]                 where the robot is on the floor (cm), from the latest zone frame or FRAME
    crawl locate bg FRAME FRAME FRAME... build the empty-floor background (median; the robot in different places)
    crawl locate start [--heading H]     the robot's present place becomes the start mark (H: degrees, 90 = facing the camera)
    crawl look [--out PATH]              ONE image for a monitor: the overhead frame annotated with the robot's place and
                                         heading, the target, the safe floor (green), the keep-out zones (red), the path
    crawl reset [--via X,Y;X,Y] [--to X,Y[,H]] [--heading H] [--tol CM] [--leg-max CM] [--max-steps N] [--dry]
                                         walk back to the start mark, one experiment per step, one line per step
    crawl reset turn DEG | leg CM        one step by hand (DEG clockwise from above = right; CM by the camera's scale)
    crawl reset stop                     the navigator stops after its current step (crawl exp abort ends the step now)

  The circuit (2026-11-29; crawl/circuit.py): one carried brain walks laps round the blocks, one lap per experiment,
  steered by live heading targets; laps alternate direction so the power lead untwists.
    crawl circuit lap [--lineage NAME] [--kind A|B] [--tempo 1.5] [--dry]
    crawl circuit status [--lineage NAME] | stop

  Power (2026-12-05; crawl/power.py, crawl/POWER.md; off until ~/.config/xaq_crawl/power.json enables it): the smart plug on
  the bench supply's mains cuts the whole robot.
    crawl power status                   the plug, the latch, what the watcher sees
    crawl power on [--operator-ok]       restore; after a stuck-current cut only with the operator's go-ahead
    crawl power off [--clean] [--why T]  cut now (--clean: shut the Pi down first)
    crawl power watch                    the watcher: stuck-current cut, idle cut, dead-man (runs until Ctrl-C)

Times are the Pi's CLOCK_MONOTONIC in ms, the clock every event line shows (t=... s).
"""
from __future__ import annotations

import json
import math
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
    if cmd == "circuit":
        from .circuit import main as circuit_main
        return circuit_main(rest)
    if cmd == "power":
        from .power import main as power_main
        return power_main(rest)
    if cmd in ("locate", "look", "reset"):
        return nav_cmd(cmd, rest)
    if cmd == "mark":
        if not rest:
            print("crawl mark TEXT", file=sys.stderr)
            return 2
        print(json.dumps(_need(ask({"verb": "mark", "text": " ".join(rest)}))))
        return 0
    print(f"crawl: unknown command {cmd!r}\n" + __doc__, file=sys.stderr)
    return 2

def nav_cmd(cmd: str, rest: list) -> int:
    """crawl locate / look / reset (crawl/locate.py, crawl/reset.py)."""
    import argparse
    from . import locate as L
    from . import reset as R

    def latest_frame():
        for _ in range(12):   # the camera stalls for a second now and then: retry ~6 s
            rep = ask({"verb": "zone"}, QUERY_PORT, timeout_ms=2000)
            if rep and rep.get("ok"):
                break
            time.sleep(0.5)
        if not rep or not rep.get("ok"):
            print("crawl: no zone frame (start `crawl tap` with the zone camera)", file=sys.stderr)
            sys.exit(2)
        return rep["path"]

    if cmd == "locate":
        if rest and rest[0] == "bg":
            if len(rest) < 4:
                print("crawl locate bg FRAME FRAME FRAME [...]", file=sys.stderr); return 2
            print(L.build_background(rest[1:], L.CALIB_DIR / L.load_calib().get("bg", "bg.png"))); return 0
        if rest and rest[0] == "start":
            ap = argparse.ArgumentParser(prog="crawl locate start"); ap.add_argument("--heading", type=float, default=None)
            a = ap.parse_args(rest[1:])
            loc = L.locate(latest_frame())
            if not loc.get("ok"):
                print(json.dumps(loc)); return 3
            c = json.loads(L.CALIB.read_text())
            c["start"] = {"x_cm": loc["x_cm"], "y_cm": loc["y_cm"], "heading_deg": a.heading, "set": time.strftime("%Y-%m-%d %H:%M")}
            L.CALIB.write_text(json.dumps(c, indent=1)); print(json.dumps(c["start"])); return 0
        f = rest[0] if rest else latest_frame()
        st = R.load_state()
        print(json.dumps(L.locate(f, near_px=tuple(st["p_px"]) if st.get("p_px") else None) | {"frame": f}, indent=1)); return 0

    if cmd == "look":
        ap = argparse.ArgumentParser(prog="crawl look"); ap.add_argument("--out", default=None)
        ap.add_argument("--wait", type=float, default=0.0, help="seconds to wait first (a monitor's cadence)")
        ap.add_argument("--nav-lines", type=int, default=4, help="the navigator's last lines to print")
        a = ap.parse_args(rest)
        if a.wait > 0:
            time.sleep(a.wait)
        f = latest_frame(); c = L.load_calib(); st = R.load_state()
        loc = L.locate(f, c, near_px=tuple(st["p_px"]) if st.get("p_px") else None)
        tgt = c.get("start")
        lines = []
        if loc.get("ok"):
            hd = loc.get("heading_deg") if loc.get("heading_deg") is not None else st.get("heading_deg")
            lines.append(f"robot ({loc['x_cm']:.0f}, {loc['y_cm']:.0f}) cm, heading {('%.0f' % hd) if hd is not None else '?'}"
                         + (" (markers)" if loc.get("heading_deg") is not None else " (navigator's estimate)" if hd is not None else "")
                         + ("" if loc.get("body_safe", True) else "  OUTSIDE SAFE FLOOR")
                         + (f"  (near the keep-out: {loc['keep_out_cm']:.0f} cm)" if loc.get("body_safe", True) and (loc.get("keep_out_cm") or 99) < c.get("keep_out_r_cm", 14.0) else ""))
            if tgt:
                lines.append(f"start ({tgt['x_cm']:.0f}, {tgt['y_cm']:.0f}): {math.hypot(tgt['x_cm'] - loc['x_cm'], tgt['y_cm'] - loc['y_cm']):.0f} cm away")
        else:
            lines.append(f"robot NOT FOUND: {loc.get('why')}")
        try:
            tail = [l.rstrip() for l in R.LOG.read_text().splitlines()[-a.nav_lines:]] if a.nav_lines else []
        except Exception:
            tail = []
        ms = ask({"verb": "status"}, MISSION_PORT, timeout_ms=1500)
        if ms:
            cur = ms.get("current") or {}
            rs = {"closed": "idle between steps"}.get(ms.get("robot"), ms.get("robot"))
            lines.append(f"mission: robot {rs}" + (f", step {cur.get('id')} running" if cur.get("running") else ""))
        out = a.out or str(Path(f).with_name("look_" + Path(f).name))
        L.annotate(f, out, c, loc, loc.get("heading_deg") if loc.get("heading_deg") is not None else st.get("heading_deg"), tgt, st.get("path"), "\n".join(lines))
        zoom = None
        if loc.get("ok"):   # the robot close up: a monitor cannot crop images itself
            import cv2
            im = cv2.imread(out); x0, y0, w, h = loc["box_px"]; pad = 40
            crop = im[max(0, y0 - pad):y0 + h + pad, max(0, x0 - pad):x0 + w + pad]
            zoom = str(Path(out).with_name("zoom_" + Path(out).name))
            cv2.imwrite(zoom, cv2.resize(crop, None, fx=2.5, fy=2.5, interpolation=cv2.INTER_CUBIC))
        print(json.dumps({"image": out, "zoom": zoom, "lines": lines, "navigator": tail, "loc": {k: loc.get(k) for k in ("ok", "x_cm", "y_cm", "body_safe", "keep_out_cm", "why")}}, indent=1)); return 0

    # reset
    nav = R.Nav(ask, MISSION_PORT, QUERY_PORT, out=lambda m: print(m, flush=True))
    if rest and rest[0] == "stop":
        R.STOP_FLAG.write_text(time.strftime("%H:%M:%S")); print("the navigator will stop after its current step"); return 0
    if rest and rest[0] in ("turn", "leg"):
        if len(rest) < 2:
            print("crawl reset turn DEG | leg CM", file=sys.stderr); return 2
        v = float(rest[1])
        r = nav.turn(v) if rest[0] == "turn" else nav.leg(v)
        if rest[0] == "turn" and nav.st.get("heading_deg") is not None:
            nav.st["heading_deg"] = R.wrap(nav.st["heading_deg"] + r["achieved_deg"]); R.save_state(nav.st)
        print(json.dumps(r)); return 0 if r.get("arrived") else 1
    ap = argparse.ArgumentParser(prog="crawl reset")
    ap.add_argument("--to", default=None, help="X,Y[,H] in cm (default: the calibration's start mark)")
    ap.add_argument("--via", default=None, help="waypoints X,Y;X,Y visited in order before the target")
    ap.add_argument("--via-tol", type=float, default=15.0, help="how near a waypoint counts as reached (cm)")
    ap.add_argument("--heading", type=float, default=None, help="the robot's heading now (deg), if the navigator's own is stale")
    ap.add_argument("--tol", type=float, default=8.0)
    ap.add_argument("--final-tol", type=float, default=6.0, help="how near the start heading counts as square (deg)")
    ap.add_argument("--leg-max", type=float, default=25.0)
    ap.add_argument("--max-steps", type=int, default=12)
    ap.add_argument("--dry", action="store_true")
    a = ap.parse_args(rest)
    nav.log_file = not a.dry
    c = L.load_calib()
    if a.to:
        v = [float(x) for x in a.to.split(",")]
        tgt = {"x_cm": v[0], "y_cm": v[1], "heading_deg": v[2] if len(v) > 2 else None}
    elif c.get("start"):
        tgt = dict(c["start"])
        off = c.get("reset_aim_offset_cm")   # where the reset aims relative to the mark: its +-4 cm landing error kept off
        if off:                               # the side with the hazard (2026-11-27: two runs started right drifted into the desk leg)
            tgt["x_cm"] += float(off[0]); tgt["y_cm"] += float(off[1])
    else:
        print("crawl reset: no target (no start mark: crawl locate start --heading H, or --to X,Y)", file=sys.stderr); return 2
    rc, hd = 0, a.heading
    for _plan in range(3):   # a walk off a block ends in a new place: the route is chosen again from there (rc 10)
        route = [{"x_cm": float(p.split(",")[0]), "y_cm": float(p.split(",")[1]), "heading_deg": None} for p in a.via.split(";")] if a.via else []
        if not a.via and c.get("waypoints"):   # no route given: the shortest chain of the calibration's waypoints
            here = nav.where(settle_s=0.0)
            if here.get("ok"):
                auto = nav.route(here, tgt)
                th0 = nav.cam_heading(here)
                if auto is None and th0 is not None and nav.off_block(here, th0) is not None:
                    auto = []   # standing on a block: the walk takes it off first, then the route is chosen again (rc 10)
                if auto is None and th0 is not None and (u := nav.unroute_leg(here, th0, tgt)) is not None:
                    nav.out(f"reset: no route from here; first {math.hypot(u['x_cm'] - here['x_cm'], u['y_cm'] - here['y_cm']):.0f} cm ahead, out of a block's margin")
                    if a.dry:
                        nav.out("reset: (dry) then the route would be chosen again from there"); return 0
                    ul = math.hypot(u['x_cm'] - here['x_cm'], u['y_cm'] - here['y_cm'])
                    rc = nav.go(u, None, tol_cm=0.4 * ul, leg_max_cm=a.leg_max, max_steps=2, final_tol_deg=a.final_tol)
                    if rc != 0:
                        return rc
                    continue
                if auto is None and th0 is not None and (ob := nav.off_block(here, th0, near_cm=nav.c.get("clear_cm", 13.0))) is not None:
                    # within a block's margin with no route and no clear leg ahead (2026-11-27: between the blocks' right
                    # ends): forward over the blocks until clear of them, as the experiment would have gone, then re-plan
                    nav.out(f"reset: START at ({here['x_cm']:.0f}, {here['y_cm']:.0f}) cm; no route and no clear leg: {ob:.0f} cm forward over the blocks first")
                    if a.dry:
                        nav.out("reset: (dry) then the route would be chosen again from there"); return 0
                    if nav.stop_requested():
                        nav.out("reset: STOP -- asked to stop"); return 5
                    r = nav.leg(ob); q = nav.where()
                    mv = math.hypot(q["x_cm"] - here["x_cm"], q["y_cm"] - here["y_cm"]) if q.get("ok") else 0.0
                    nav.out(f"reset:   {r['why']} | moved {mv:.0f} cm")
                    if (not r.get("arrived") and mv < 0.7 * ob) or mv < 0.3 * ob:
                        nav.out("reset: STOP -- the leg over the blocks did not arrive"); return 6
                    continue
                if auto is None:
                    nav.out(f"reset: START toward ({tgt['x_cm']:.0f}, {tgt['y_cm']:.0f})")
                    nav.out("reset: STOP -- no clear route through the waypoints"); return 7
                if auto:
                    nav.out("reset: route via " + "; ".join(f"({w['x_cm']:.0f}, {w['y_cm']:.0f})" for w in auto))
                route = auto
        for wp in route + [tgt]:
            # a waypoint is only a way past an obstacle: near enough is enough, and every turn costs ~15 cm of creep
            rc = nav.go(wp, hd, tol_cm=a.tol if wp is tgt else max(a.tol, a.via_tol), leg_max_cm=a.leg_max, max_steps=a.max_steps, dry=a.dry, final_tol_deg=a.final_tol)
            hd = None
            if rc != 0:
                break
        if rc != 10 or a.dry:
            break
    else:   # every re-plan spent without reaching the target: not a success
        nav.out("reset: STOP -- re-planned three times without reaching the target"); rc = 11
    return rc
