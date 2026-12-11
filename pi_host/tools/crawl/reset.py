"""The reset navigator: the robot walks itself back to the start mark (live harness plan 10.10), one experiment at a time.

The overhead camera says where the robot is (crawl/locate.py, a harness scaffold); the robot's heading comes from the
direction of its last straight leg as the camera saw it, carried through each turn by the stepper's own readback. Each
step is an ordinary experiment through the running mission -- a turn in place (heading_offset, until heading) or a straight
leg (until odometry) -- so every step has its card, its alerts and its abort list. Nothing here is a brain input.

    crawl reset [--to X,Y[,H]] [--heading H] [--tol CM] [--leg-max CM] [--max-steps N] [--dry]
        walks to the target (default: the calibration's start mark) and turns to its heading; one line per step
    crawl reset --stop      asks a running navigator to stop after its current step (crawl exp abort stops the step itself)

Stops on its own when: a step ends any way but "arrived"; the robot is not found; the robot or its next leg would leave the
safe floor or enter a keep-out zone; the step budget is spent. Its state (heading, odometry scale, path) is kept in
nav_state.json beside the calibration, so the next call starts from what this one learned.
"""
from __future__ import annotations

import json
import math
import time
from pathlib import Path
from typing import Optional

from . import locate as L

STATE = L.CALIB_DIR / "nav_state.json"
STOP_FLAG = L.CALIB_DIR / "nav_stop"
LOG = L.CALIB_DIR / "nav.log"   # every line the navigator prints, timestamped: what `crawl look` shows a monitor
SPECS = Path(__file__).resolve().parent / "specs"


def wrap(deg: float) -> float:
    return (deg + 180.0) % 360.0 - 180.0


def load_state() -> dict:
    try:
        return json.loads(STATE.read_text())
    except Exception:
        return {}


def save_state(st: dict):
    STATE.write_text(json.dumps(st, indent=1))


class Nav:
    def __init__(self, ask, mission_port: int, query_port: int, out=print, calib: Optional[Path] = None):
        self.ask, self.mport, self.qport = ask, mission_port, query_port

        self.log_file = calib is None   # a dry run, and a navigator on another calibration (the tests), keep out of
                                        # the arena's nav.log: a monitor reads its latest START (2026-11-27: a test's
                                        # line landed in it mid-walk)

        def say(m: str):
            out(m)
            if not self.log_file:
                return
            try:
                with LOG.open("a") as f:
                    f.write(time.strftime("%H:%M:%S ") + m + "\n")
            except Exception:
                pass
        self.out = say
        self.c = L.load_calib(calib) if calib else L.load_calib()
        self.st = load_state()

    # -- the instruments -------------------------------------------------------------------------------------------------
    def frame(self, max_age_s: float = 1.5, wait_s: float = 6.0) -> Optional[str]:
        """The latest zone frame, retried for wait_s: the camera stalls for a second now and then (2026-11-27)."""
        t_end = time.time() + wait_s
        while True:
            rep = self.ask({"verb": "zone"}, self.qport, timeout_ms=2000)
            if rep and rep.get("ok") and rep.get("age_s", 99) <= max_age_s:
                return rep["path"]
            if time.time() >= t_end:
                return None
            time.sleep(0.5)

    def where(self, settle_s: float = 1.0) -> dict:
        time.sleep(settle_s)   # the body comes to rest after the stand
        f = self.frame()
        if f is None:
            return {"ok": False, "why": "no fresh zone frame (is the tap running with the zone camera?)"}
        near = None
        if self.st.get("p_px"):
            near = tuple(self.st["p_px"])
        loc = L.locate(f, self.c, near_px=near)
        loc["frame"] = f
        return loc

    def cam_heading(self, loc: dict) -> Optional[float]:
        """The markers' heading when trustworthy: the bar's axis with its arrow (2026-11-27 markers), or two patches seen a
        plausible distance apart; never the rough tail -> centroid fallback."""
        mk = loc.get("markers") or {}
        if loc.get("heading_deg") is None:
            return None
        if mk.get("src") == "bar axis" or 4.0 <= mk.get("sep_cm", 0.0) <= 25.0 and mk.get("src") == "nose":
            return float(loc["heading_deg"])
        return None

    # -- one experiment --------------------------------------------------------------------------------------------------
    def run(self, spec: dict, hyp: str, timeout_s: float = 300.0) -> dict:
        loc = self.where(settle_s=0.0)
        if loc.get("ok") and self.over_block(loc):
            # the stepper engages only when the belly reads standing clearance (engage_min_belly_m 45 mm); over a block the
            # belly rangefinder reads the block, so it never took the legs and every step stalled (2026-11-27: two resets
            # from block 3's end, engage_timeout). Over a block the camera vouches for the stance instead.
            spec = dict(spec); spec["params"] = [q for q in spec.get("params", []) if q[1] != "engage_min_belly_m"] + [["pose_sequencer", "engage_min_belly_m", 0.0]]
            spec["note"] = spec.get("note", "") + " (over a block: the belly floor waived)"
        rep = self.ask({"verb": "run", "spec": spec, "hypothesis": hyp}, self.mport, timeout_ms=8000)
        if not rep or not rep.get("ok"):
            return {"why": f"not sent: {rep.get('error') if rep else 'no mission answering'}", "arrived": False}
        eid, t_end = rep["id"], time.time() + timeout_s
        while time.time() < t_end:
            st = self.ask({"verb": "status"}, self.mport, timeout_ms=2000)
            if st is None:
                return {"id": eid, "why": "the mission stopped answering", "arrived": False}
            done = next((d for d in st.get("done", []) if d.get("id") == eid), None)
            if done:
                end = {}
                try:
                    end = json.loads((Path(rep["dir"]) / "exp_end.json").read_text())
                except Exception:
                    pass
                why = done.get("why") or ""
                return {"id": eid, "why": why, "arrived": why.startswith("arrived"), "dir": rep["dir"],
                        "heading_err_deg": end.get("heading_err_deg"), "odom_m": end.get("odom_m")}
            time.sleep(0.5)
        return {"id": eid, "why": "timed out waiting for the card", "arrived": False}

    def _spec(self, name: str) -> dict:
        return json.loads((SPECS / name).read_text())

    def stop_requested(self, gap_s: float = 3.0) -> bool:
        """Before each step: a pause for a watching monitor (it takes ~10 s from a frame to an action) and a fresh look at
        the stop flag. 2026-11-27: a monitor's stop landed 4 s after the next step had already been sent."""
        time.sleep(gap_s)
        return STOP_FLAG.exists()

    def turn(self, delta_deg: float) -> dict:
        """A turn in place by delta (clockwise from above = right = positive)."""
        sp = self._spec("turn_right_90_flat.json")
        sp["params"] = [p for p in sp["params"] if p[1] != "heading_offset"] + [["pose_sequencer", "heading_offset", round(-math.radians(delta_deg), 4)]]
        sp["note"] = f"reset navigator: turn {delta_deg:+.0f} deg in place"
        r = self.run(sp, f"reset navigator turn {delta_deg:+.1f} deg")
        err = r.get("heading_err_deg")
        # the achieved turn: the target less what was left (err = odom - ref - offset, the stepper's frame turns the other way)
        r["achieved_deg"] = delta_deg - (err if isinstance(err, (int, float)) else 0.0)
        return r

    def leg(self, dist_cm: float) -> dict:
        sp = self._spec("walk_leg_flat.json")
        scale = self.st.get("odom_scale", 1.0)   # camera cm per odometry cm
        sp["until"] = {"odom_m": round(max(0.03, dist_cm / 100.0 / scale), 3)}
        sp["note"] = f"reset navigator: straight leg {dist_cm:.0f} cm (odometry {sp['until']['odom_m']} m at scale {scale:.2f})"
        return self.run(sp, f"reset navigator leg {dist_cm:.1f} cm")

    def back(self, dist_cm: float) -> dict:
        """A back-off: the turn spec with no turn and the hold's home dist_cm behind the body (hold_back_m), so the hold's
        own error walks the body backward. Ends once the stepper's odometry has gone most of the way (2026-11-27: every
        experiment ends at a block face, where any turn creeps onto the block)."""
        sp = self._spec("turn_right_90_flat.json")
        scale = self.st.get("odom_scale", 1.0)
        sp["params"] = [p for p in sp["params"] if p[1] != "heading_offset"] + [["pose_sequencer", "heading_offset", 0.0],
                                                                                 ["pose_sequencer", "hold_back_m", round(dist_cm / 100.0 / scale, 3)]]
        sp["until"] = {"odom_m": round(max(0.02, 0.7 * dist_cm / 100.0 / scale), 3)}
        sp["duration_s"] = 90
        sp["note"] = f"reset navigator: back off {dist_cm:.0f} cm (the hold's home behind the body; odometry {sp['until']['odom_m']} m)"
        return self.run(sp, f"reset navigator back-off {dist_cm:.1f} cm")

    def back_off(self, p: dict, th: float) -> Optional[float]:
        """The back-off that takes a robot inside an obstacle's clearance out of it, straight back along its heading: its
        length in cm, or None if it is not inside one or the line back is not clear."""
        cv2, np = L._cv()
        clear = self.c.get("clear_cm", 13.0)
        worst = 0.0
        for poly in self.c.get("obstacles_px", []):
            o = np.float32([L.px_to_cm(self.c, *q) for q in poly]).reshape(-1, 1, 2)
            worst = max(worst, clear + cv2.pointPolygonTest(o, (float(p["x_cm"]), float(p["y_cm"])), True))
        if worst <= 0.0:
            return None
        b = min(12.0, worst + 2.0)
        ex, ey = p["x_cm"] - b * math.cos(math.radians(th)), p["y_cm"] - b * math.sin(math.radians(th))
        return b if self.path_clear(p["x_cm"], p["y_cm"], ex, ey) is None else None

    def over_block(self, p: dict, near_cm: float = 6.0) -> bool:
        """The robot's centre over a block or within near_cm of one (the belly rangefinder sits under the centre)."""
        cv2, np = L._cv()
        for poly in self.c.get("obstacles_px", []):
            o = np.float32([L.px_to_cm(self.c, *q) for q in poly]).reshape(-1, 1, 2)
            if cv2.pointPolygonTest(o, (float(p["x_cm"]), float(p["y_cm"])), True) > -near_cm:
                return True
        return False

    def off_block(self, p: dict, th: float, near_cm: float = 0.0) -> Optional[float]:
        """A robot standing on a block (its centre inside an obstacle): the forward leg that walks it off -- the way the
        experiment was going; a turn on a block puts feet over its edges (2026-11-27, e37 ended on block 2). It goes on
        until the robot is clear_cm from every block, so the next turn's creep has room: between blocks 2 and 3 the gap is
        10 cm, narrower than any turn's creep, so that means over block 3 as the experiment would have. The shortest such
        leg in 5 cm steps to 50 cm that passes path_clear with the blocks ignored (the stepper climbs them), else None."""
        cv2, np = L._cv()
        obs = [np.float32([L.px_to_cm(self.c, *q) for q in poly]).reshape(-1, 1, 2) for poly in self.c.get("obstacles_px", [])]
        if not any(cv2.pointPolygonTest(o, (float(p["x_cm"]), float(p["y_cm"])), True) > -near_cm for o in obs):
            return None   # near_cm > 0: also a robot within that much of a block (the CLI's last resort when no route or leg exists)
        clear = self.c.get("clear_cm", 13.0) + 3.0   # past the router's own margin (2 cm), or it finds no route from there
        for ln in range(10, 60, 5):
            ex, ey = p["x_cm"] + ln * math.cos(math.radians(th)), p["y_cm"] + ln * math.sin(math.radians(th))
            if all(cv2.pointPolygonTest(o, (float(ex), float(ey)), True) < -clear for o in obs) \
                    and self.path_clear(p["x_cm"], p["y_cm"], ex, ey, ignore=tuple(range(len(obs)))) is None:
                return float(ln)
        return None

    def unroute_leg(self, p: dict, th: float, target: dict) -> Optional[dict]:
        """No route from here (too near a block for the router's margin): the shortest straight leg ahead, 5 to 25 cm,
        that passes path_clear and from whose end a route exists -- as a target for go() (2026-11-27: a walk off the
        blocks stopped 10 cm below block 3, inside the router's 13). None if there is none."""
        for ln in range(10, 35, 5):   # at least 10 cm: a shorter leg is inside its own arrival tolerance and never walks
            ex, ey = p["x_cm"] + ln * math.cos(math.radians(th)), p["y_cm"] + ln * math.sin(math.radians(th))
            if self.path_clear(p["x_cm"], p["y_cm"], ex, ey) is None and self.route({"x_cm": ex, "y_cm": ey}, target) is not None:
                return {"x_cm": ex, "y_cm": ey, "heading_deg": None}
        return None

    # -- the plan --------------------------------------------------------------------------------------------------------
    def path_clear(self, x0: float, y0: float, x1: float, y1: float, extra_cm: float = 0.0, face_cm: Optional[float] = None,
                   ignore: tuple = ()) -> Optional[str]:
        """None if a straight leg keeps the robot's centre clear_cm from every obstacle and on the safe floor, else why not.
        face_cm: the obstacles' test is only a hard floor of face_cm from the block itself (a turn at a block face)."""
        cv2, np = L._cv()
        obs = [np.float32([L.px_to_cm(self.c, *q) for q in poly]).reshape(-1, 1, 2) for poly in self.c.get("obstacles_px", [])]
        n = max(2, int(math.hypot(x1 - x0, y1 - y0) / 2.0) + 1)
        clear = self.c.get("clear_cm", 13.0) + extra_cm
        # a robot already inside an obstacle's clearance may still move, as long as it never gets closer than it is
        d0 = [cv2.pointPolygonTest(o, (float(x0), float(y0)), True) for o in obs]
        ko0 = L.keep_out_dist_cm(self.c, x0, y0)
        vy0 = L.cm_to_px(self.c, x0, y0, self.c.get("body_h_cm", 0.0))[1]
        end_safe = self.safe_cm(x1, y1); inside = False   # a robot outside may move if the leg comes back in and stays in
        for i in range(n + 1):
            x, y = x0 + (x1 - x0) * i / n, y0 + (y1 - y0) * i / n
            if self.safe_cm(x, y):
                inside = True
            elif inside or not end_safe:   # (2026-11-27: the first form refused every leg whose second sample was still out)
                return f"leaves the safe floor at ({x:.0f}, {y:.0f})"
            vy = L.cm_to_px(self.c, x, y, self.c.get("body_h_cm", 0.0))[1]   # the camera must keep seeing the robot
            if vy > self.c.get("view_max_px", 1e9) and vy > vy0 + 1.0:      # (2026-11-27: a robot half out of frame lost
                return f"leaves the camera's view at ({x:.0f}, {y:.0f})"     # its markers, and a monitor its judgement)
            if vy < self.c.get("view_min_px", -1e9) and vy < vy0 - 1.0:     # the top edge too: the body's top cut off by
                return f"leaves the camera's view at ({x:.0f}, {y:.0f})"     # the frame misplaced it and taught a wrong odometry scale
            ko = L.keep_out_dist_cm(self.c, x, y)
            if ko < self.c.get("keep_out_r_cm", 14.0) and ko < ko0 - 0.5:   # the bar overhead: a wide berth, never closer
                return f"comes within {max(0.0, ko):.0f} cm of the keep-out at ({x:.0f}, {y:.0f})"
            for k, o in enumerate(obs):
                if k in ignore:   # the block the robot stands on (off_block checks the leg ends off it)
                    continue
                dd = cv2.pointPolygonTest(o, (float(x), float(y)), True)   # + inside, - outside (cm)
                if (dd > -face_cm) if face_cm is not None else (dd > -clear and dd > d0[k] + 0.5):   # a hard floor / never closer than at the start
                    return f"passes within {max(0.0, -dd):.0f} cm of obstacle {k} at ({x:.0f}, {y:.0f})"
        return None

    def safe_cm(self, x: float, y: float) -> bool:
        return L.body_safe(self.c, x, y)

    def turn_creep(self, th: float, delta: float) -> tuple:
        """Where a turn in place is expected to leave the robot: the stepper creeps forward while it turns and holds
        (2026-11-27 robot: ~10-19 cm a turn), along roughly the sweep's mid heading. (dx, dy) cm, learned from the camera."""
        k = self.st.get("creep_cm_per_deg", 0.15); c0 = self.st.get("creep_cm", 6.0)
        d = c0 + k * abs(delta); mid = math.radians(th + delta / 2.0)
        return d * math.cos(mid), d * math.sin(mid)

    def pick_turn(self, p: dict, th: float, delta: float, aim: Optional[dict] = None) -> tuple:
        """The turn to make toward delta: the short way unless its creep leaves the safe floor or nears an obstacle, then the
        long way round; (delta_to_send, None) or (None, why)."""
        opts = [delta] + ([delta - math.copysign(360.0, delta)] if abs(delta) > 60.0 else [])
        whys = []
        for full in opts:
            step = max(-100.0, min(100.0, full))
            dx, dy = self.turn_creep(th, step)
            why = self.path_clear(p["x_cm"], p["y_cm"], p["x_cm"] + dx, p["y_cm"] + dy)
            if why is None:
                return step, None
            whys.append(f"{step:+.0f} deg: creep to ({p['x_cm'] + dx:.0f}, {p['y_cm'] + dy:.0f}) {why}")
        if aim is not None:
            # neither way toward the target is safe: any turn whose creep ends clear, the one ending nearest the target
            # (the next step re-plans from wherever it lands)
            best = None
            for step in (-100.0, -75.0, -50.0, -30.0, 30.0, 50.0, 75.0, 100.0):
                dx, dy = self.turn_creep(th, step); ex, ey = p["x_cm"] + dx, p["y_cm"] + dy
                if self.path_clear(p["x_cm"], p["y_cm"], ex, ey) is None:
                    dist = math.hypot(aim["x_cm"] - ex, aim["y_cm"] - ey)
                    if best is None or dist < best[0]:
                        best = (dist, step)
            if best:
                return best[1], None
        # at a block face (every stuck experiment ends at one) any turn creeps toward the block: allow the turn toward the
        # target whose creep keeps the centre face_clear_cm off the block itself -- the stepper climbs these blocks; a foot
        # brushing the face in a turn is not a safety event (2026-11-27: the hold's back-off did not move the body back)
        fc = self.c.get("face_clear_cm", 4.0)
        if fc is not None:
            for full in opts:
                step = max(-100.0, min(100.0, full))
                dx, dy = self.turn_creep(th, step)
                if self.path_clear(p["x_cm"], p["y_cm"], p["x_cm"] + dx, p["y_cm"] + dy, face_cm=fc) is None:
                    self.out(f"reset:   (a turn at a block face: {step:+.0f} deg, its creep keeps {fc:.0f} cm off the block)")
                    return step, None
        return None, "; ".join(whys)

    def route(self, p: dict, target: dict) -> Optional[list]:
        """Waypoints from the calibration's "waypoints" (cm) that take the robot from p to the target by clear straight legs:
        the shortest such chain (Dijkstra over the waypoints; a leg is an edge when path_clear passes it). [] when the
        target is reachable directly, None when no chain is."""
        import heapq
        pts = [(p["x_cm"], p["y_cm"])] + [tuple(w) for w in self.c.get("waypoints", [])] + [(target["x_cm"], target["y_cm"])]
        n, goal = len(pts), len(pts) - 1
        dist, prev, q = {0: 0.0}, {}, [(0.0, 0)]
        while q:
            d, i = heapq.heappop(q)
            if i == goal:
                break
            if d > dist.get(i, 1e18):
                continue
            for j in range(1, n):
                if j == i:
                    continue
                if self.path_clear(pts[i][0], pts[i][1], pts[j][0], pts[j][1], extra_cm=2.0) is None:   # a margin: the legs re-check
                    nd = d + math.hypot(pts[j][0] - pts[i][0], pts[j][1] - pts[i][1])
                    if nd < dist.get(j, 1e18):
                        dist[j], prev[j] = nd, i
                        heapq.heappush(q, (nd, j))
        if goal not in dist:
            return None
        chain, k = [], prev.get(goal)
        while k is not None and k != 0:
            chain.append({"x_cm": pts[k][0], "y_cm": pts[k][1], "heading_deg": None}); k = prev.get(k)
        return chain[::-1]

    def go(self, target: dict, heading: Optional[float], tol_cm: float = 8.0, leg_max_cm: float = 25.0,
           max_steps: int = 12, turn_tol_deg: float = 12.0, dry: bool = False, again: int = 1, final_tol_deg: float = 6.0) -> int:
        if again == 1:   # a re-plan keeps a monitor's stop flag
            STOP_FLAG.unlink(missing_ok=True)
        p = self.where(settle_s=0.0)
        if not p.get("ok"):   # a START line first all the same: a monitor matches each STOP to the walk it ends
            self.out(f"reset: START toward ({target['x_cm']:.0f}, {target['y_cm']:.0f})")
            self.out(f"reset: STOP -- robot not found: {p.get('why')}")
            return 3
        th = heading if heading is not None else (self.cam_heading(p) if self.cam_heading(p) is not None else self.st.get("heading_deg"))
        path = [[p["x_cm"], p["y_cm"]]]
        self.out(f"reset: START at ({p['x_cm']:.0f}, {p['y_cm']:.0f}) cm, heading {('%.0f' % th) if th is not None else 'unknown'}; "
                 f"target ({target['x_cm']:.0f}, {target['y_cm']:.0f})" + (f" facing {target['heading_deg']:.0f}" if target.get('heading_deg') is not None else ""))
        steps = 0

        def after(p_old, r, kind) -> Optional[dict]:
            nonlocal th
            q = self.where()
            if not q.get("ok"):
                self.out(f"reset: STOP -- robot lost after the {kind}: {q.get('why')}")
                return None
            mv = math.hypot(q["x_cm"] - p_old["x_cm"], q["y_cm"] - p_old["y_cm"])
            ch = self.cam_heading(q)
            if ch is not None:   # the markers say which way it faces: that wins over every estimate (a stand can unwind a turn)
                th = ch
            elif kind == "leg" and mv >= 6.0:   # no markers: the camera's direction of travel is the heading
                th = math.degrees(math.atan2(q["y_cm"] - p_old["y_cm"], q["x_cm"] - p_old["x_cm"]))
            if kind == "turn" and isinstance(r.get("achieved_deg"), (int, float)):   # the creep a turn cost, for the next prediction
                c_obs = max(0.0, mv - self.st.get("creep_cm", 6.0)) / max(20.0, abs(r["achieved_deg"]))
                self.st["creep_cm_per_deg"] = round(0.5 * self.st.get("creep_cm_per_deg", 0.15) + 0.5 * c_obs, 3)
                self.st.setdefault("creep_log", []).append([round(r["achieved_deg"], 1), round(mv, 1)])
                self.st["creep_log"] = self.st["creep_log"][-20:]
            om = r.get("odom_m")
            whole = q.get("box_px") and q["box_px"][1] > 2 and q["box_px"][1] + q["box_px"][3] < 718 and p_old.get("box_px") and p_old["box_px"][1] > 2 and p_old["box_px"][1] + p_old["box_px"][3] < 718
            if kind == "leg" and mv >= 6.0 and isinstance(om, (int, float)) and om > 0.05 and whole:   # camera cm per odometry cm,
                s = min(1.3, max(0.7, mv / (om * 100.0)))   # only from frames that see the robot whole (2026-11-27: a body cut off at the top read 1.32)
                self.st["odom_scale"] = round(0.5 * self.st.get("odom_scale", s) + 0.5 * s, 3)
            path.append([q["x_cm"], q["y_cm"]])
            self.st.update({"heading_deg": th, "p_cm": [q["x_cm"], q["y_cm"]], "p_px": [q["x_px"], q["y_px"]], "path": path[-50:], "t": time.time()})
            save_state(self.st)
            flag = "" if q.get("body_safe", True) else "  OUTSIDE THE SAFE FLOOR"
            return q | {"moved_cm": mv, "flag": flag}

        def do_back(p_old, b, why_txt) -> tuple:
            """Run a back-off of b cm: (new p, None) or (None, return code)."""
            self.out(f"reset: step {steps + 1}: back off {b:.0f} cm ({why_txt})")
            if self.stop_requested():
                self.out("reset: STOP -- asked to stop"); return None, 5
            r = self.back(b)
            q = after(p_old, r, "back")
            if q is None:
                return None, 3
            self.out(f"reset:   {r['why']} | at ({q['x_cm']:.0f}, {q['y_cm']:.0f}), moved {q['moved_cm']:.0f} cm, heading {th:.0f}{q['flag']}")
            if q["flag"] or q["moved_cm"] < 2.0:
                self.out("reset: STOP -- outside the safe floor" if q["flag"] else "reset: STOP -- the back-off did not move the robot"); return None, 6
            return q, None

        if th is None:   # no heading yet: a short probe leg and the camera's direction of travel
            if dry:
                self.out("reset: (dry) would probe 10 cm to learn the heading"); return 0
            self.out("reset: step 1: probe leg 10 cm to learn the heading")
            if self.stop_requested():
                self.out("reset: STOP -- asked to stop"); return 5
            r = self.leg(10.0); steps += 1
            q = after(p, r, "leg")
            if q is None or not r["arrived"] or q["moved_cm"] < 6.0:
                self.out(f"reset: STOP -- the probe did not settle the heading ({r['why']}; moved {q['moved_cm'] if q else 0:.0f} cm)")
                return 4
            p = q
            self.out(f"reset:   {r['why']} | at ({p['x_cm']:.0f}, {p['y_cm']:.0f}), moved {p['moved_cm']:.0f} cm, heading {th:.0f}{p['flag']}")

        while steps < max_steps:
            if STOP_FLAG.exists():
                self.out("reset: STOP -- asked to stop"); return 5
            ob = self.off_block(p, th)
            if ob is not None:
                if dry:
                    self.out(f"reset: (dry) step {steps + 1}: leg {ob:.0f} cm forward off the block")
                    self.out("reset: (dry) then the route would be chosen again from there"); return 10
                self.out(f"reset: step {steps + 1}: leg {ob:.0f} cm forward off the block (standing on it; climbing on is expected)")
                if self.stop_requested():
                    self.out("reset: STOP -- asked to stop"); return 5
                r = self.leg(ob); steps += 1
                q = after(p, r, "leg")
                if q is None:
                    return 3
                p = q
                self.out(f"reset:   {r['why']} | at ({p['x_cm']:.0f}, {p['y_cm']:.0f}), moved {p['moved_cm']:.0f} cm, heading {th:.0f}{p['flag']}")
                if (not r["arrived"] and p["moved_cm"] < 0.7 * ob) or p["flag"] or p["moved_cm"] < 0.3 * ob:   # the camera's 70 % counts (2026-11-27: 46 of 50 cm, ended on the deadline)
                    self.out("reset: STOP -- outside the safe floor" if p["flag"] else "reset: STOP -- the leg did not arrive" if not r["arrived"]
                             else f"reset: STOP -- the leg did not move the robot ({p['moved_cm']:.0f} cm of {ob:.0f})"); return 6
                self.out("reset: off the block: choosing the route again from here"); return 10
            aim = dict(target)
            if target.get("heading_deg") is not None and not target.get("plain"):
                # the final turn creeps: aim short of the mark by what it is expected to carry the robot, so the turn
                # finishes on the mark (the heading on arrival taken as the bearing of the walk there)
                b0 = math.degrees(math.atan2(target["y_cm"] - p["y_cm"], target["x_cm"] - p["x_cm"]))
                if math.hypot(target["x_cm"] - p["x_cm"], target["y_cm"] - p["y_cm"]) <= tol_cm:
                    b0 = th
                fd = wrap(target["heading_deg"] - b0)
                if abs(fd) > turn_tol_deg:
                    cx, cy = self.turn_creep(b0, max(-100.0, min(100.0, fd)))
                    aim["x_cm"], aim["y_cm"] = target["x_cm"] - cx, target["y_cm"] - cy
            # the mark straight behind and near: back onto it (two half turns would cost ~80 s and ~15 cm of creep)
            tdx, tdy = target["x_cm"] - p["x_cm"], target["y_cm"] - p["y_cm"]; td = math.hypot(tdx, tdy)
            if self.c.get("back_off", False) and tol_cm < td <= 15.0 and abs(wrap(math.degrees(math.atan2(tdy, tdx)) - th)) > 150.0 \
                    and self.path_clear(p["x_cm"], p["y_cm"], target["x_cm"], target["y_cm"]) is None:
                if dry:
                    self.out(f"reset: (dry) step {steps + 1}: back off {td:.0f} cm onto the mark"); p = p | {"x_cm": target["x_cm"], "y_cm": target["y_cm"]}; steps += 1; continue
                q, rc = do_back(p, td, "the mark is behind"); steps += 1
                if q is None:
                    return rc
                p = q
                continue
            dx, dy = aim["x_cm"] - p["x_cm"], aim["y_cm"] - p["y_cm"]; d = math.hypot(dx, dy)
            if d <= tol_cm:
                # the aim assumed a walk there facing the mark and the final turn from that bearing; arrived only if the
                # turn the robot will really make, from its real heading, also ends on the mark (2026-11-27: a robot
                # 10 cm past the mark and facing away "arrived" at an aim the 180-degree turn's creep had moved onto it)
                if target.get("heading_deg") is None:
                    break
                fd_real = wrap(target["heading_deg"] - th)
                cx, cy = self.turn_creep(th, max(-100.0, min(100.0, fd_real))) if abs(fd_real) > turn_tol_deg else (0.0, 0.0)
                if math.hypot(p["x_cm"] + cx - target["x_cm"], p["y_cm"] + cy - target["y_cm"]) <= tol_cm:
                    break
                aim = dict(target); dx, dy = aim["x_cm"] - p["x_cm"], aim["y_cm"] - p["y_cm"]; d = math.hypot(dx, dy)
            bearing = math.degrees(math.atan2(dy, dx)); delta = wrap(bearing - th)
            # far from the target a rough heading will do: the leg is checked along the heading it really has and the next
            # step re-aims from the camera, while every turn costs ~40 s and ~15 cm of creep (small ones half unwind)
            tol_here = turn_tol_deg if d < 30.0 else max(turn_tol_deg, 22.0)
            if abs(delta) > tol_here:
                cr = math.hypot(*self.turn_creep(th, max(-100.0, min(100.0, delta))))
                if d <= cr and abs(delta) > 45.0:
                    # nearer than the turn to face it would carry the robot: chasing it with turns only circles
                    # (2026-11-27: six turns at 8-15 cm, never closer); call it reached, square the heading
                    self.out(f"reset:   {d:.0f} cm off, nearer than a {delta:+.0f} deg turn creeps ({cr:.0f} cm): taken as reached")
                    break
                full = delta
                delta, why = self.pick_turn(p, th, full, aim)   # past ~100 deg the stepper's target is ambiguous: two turns
                if delta is None:
                    b = self.back_off(p, th) if self.c.get("back_off", False) else None
                    if b is None:
                        self.out(f"reset: STOP -- no safe turn toward the target: {why}"); return 7
                    if dry:
                        self.out(f"reset: (dry) step {steps + 1}: back off {b:.0f} cm"); steps += 1
                        p = p | {"x_cm": p["x_cm"] - b * math.cos(math.radians(th)), "y_cm": p["y_cm"] - b * math.sin(math.radians(th))}; continue
                    q, rc = do_back(p, b, f"no safe turn here: {why}"); steps += 1
                    if q is None:
                        return rc
                    p = q
                    continue
                if dry:
                    self.out(f"reset: (dry) step {steps + 1}: turn {delta:+.0f} deg"); th = wrap(th + delta); steps += 1; continue
                self.out(f"reset: step {steps + 1}: turn {delta:+.0f} deg toward the target ({d:.0f} cm away)")
                if self.stop_requested():
                    self.out("reset: STOP -- asked to stop"); return 5
                r = self.turn(delta); steps += 1
                th = wrap(th + r["achieved_deg"])
                q = after(p, r, "turn")
                if q is None:
                    return 3
                p = q
                self.out(f"reset:   {r['why']} | at ({p['x_cm']:.0f}, {p['y_cm']:.0f}), heading {th:.0f}{p['flag']}")
                if not r["arrived"] or p["flag"]:
                    self.out("reset: STOP -- the turn did not arrive" if not r["arrived"] else "reset: STOP -- outside the safe floor"); return 6
                continue
            ln = min(d, leg_max_cm)
            ex, ey = p["x_cm"] + ln * math.cos(math.radians(th)), p["y_cm"] + ln * math.sin(math.radians(th))
            why = self.path_clear(p["x_cm"], p["y_cm"], ex, ey)
            if why and (aim["x_cm"], aim["y_cm"]) != (target["x_cm"], target["y_cm"]) and not aim.get("plain"):
                # the creep-compensated aim lies where the robot may not go (2026-11-27: an 11 cm predicted creep lifted
                # it into the camera's top band): aim at the mark itself; the re-plan after the final turn catches a miss
                self.out(f"reset:   (the creep-compensated aim is refused: {why}; aiming at the mark itself)")
                target = dict(target, plain=True)
                continue
                self.out(f"reset: STOP -- a {ln:.0f} cm leg to ({ex:.0f}, {ey:.0f}) {why} (add a --via waypoint)"); return 7
            if dry:
                self.out(f"reset: (dry) step {steps + 1}: leg {ln:.0f} cm"); p = p | {"x_cm": ex, "y_cm": ey}; steps += 1; continue
            self.out(f"reset: step {steps + 1}: leg {ln:.0f} cm (of {d:.0f}) heading {th:.0f}")
            if self.stop_requested():
                self.out("reset: STOP -- asked to stop"); return 5
            r = self.leg(ln); steps += 1
            q = after(p, r, "leg")
            if q is None:
                return 3
            p = q
            self.out(f"reset:   {r['why']} | at ({p['x_cm']:.0f}, {p['y_cm']:.0f}), moved {p['moved_cm']:.0f} cm, heading {th:.0f}, odom scale {self.st.get('odom_scale', 1):.2f}{p['flag']}")
            if not r["arrived"] or p["flag"]:
                self.out("reset: STOP -- the leg did not arrive" if not r["arrived"] else "reset: STOP -- outside the safe floor"); return 6
        else:
            self.out(f"reset: STOP -- {max_steps} steps spent, {math.hypot(target['x_cm'] - p['x_cm'], target['y_cm'] - p['y_cm']):.0f} cm from the target"); return 8
        if target.get("heading_deg") is not None:
            # the final turn, and up to two corrections: a turn can stop short (2026-11-27: +100 asked, 84 got, DONE 20 deg off)
            for attempt in range(3):
                delta = wrap(target["heading_deg"] - th)
                if abs(delta) <= final_tol_deg or dry:   # tighter than the turns on the way: a start a few degrees off drifts
                    break                                    # into the desk leg within 40 s (2026-11-27, e07 and e14 at 85-86)
                step, why = self.pick_turn(p, th, delta)
                b = self.back_off(p, th) if step is None and self.c.get("back_off", False) else None
                if b is not None:
                    q, rc = do_back(p, b, f"no safe final turn here: {why}"); steps += 1
                    if q is None:
                        return rc
                    p = q
                    continue
                if step is None:
                    self.out(f"reset: STOP -- at the start but no safe final turn ({why})"); return 9
                self.out(f"reset: final turn {step:+.0f} deg to the start heading" + (f" (correction {attempt})" if attempt else ""))
                if self.stop_requested():
                    self.out("reset: STOP -- asked to stop"); return 5
                r = self.turn(step); steps += 1
                q = after(p, r, "turn")
                if q is None:
                    return 3
                p = q
                if not r["arrived"] or p["flag"]:
                    self.out(f"reset: STOP -- the final turn did not arrive ({r['why']})" if not r["arrived"] else "reset: STOP -- outside the safe floor"); return 6
        off = math.hypot(target["x_cm"] - p["x_cm"], target["y_cm"] - p["y_cm"])
        if not dry and off > tol_cm + 2.0 and again > 0 and max_steps - steps >= 3 and not STOP_FLAG.exists():
            # the final turns crept it off the mark (2026-11-27: 9 cm right, and the next experiment walked into the desk leg)
            self.out(f"reset: {off:.0f} cm from the mark after the final turn: once more from the camera")
            return self.go(target, None, tol_cm, leg_max_cm, max_steps - steps, turn_tol_deg, dry, again - 1, final_tol_deg)
        self.out(f"reset: DONE at ({p['x_cm']:.0f}, {p['y_cm']:.0f}) cm, heading {th:.0f}, {steps} steps")
        return 0
