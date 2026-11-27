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

        def say(m: str):
            out(m)
            try:
                with LOG.open("a") as f:
                    f.write(time.strftime("%H:%M:%S ") + m + "\n")
            except Exception:
                pass
        self.out = say
        self.c = L.load_calib(calib) if calib else L.load_calib()
        self.st = load_state()

    # -- the instruments -------------------------------------------------------------------------------------------------
    def frame(self, max_age_s: float = 1.5) -> Optional[str]:
        rep = self.ask({"verb": "zone"}, self.qport, timeout_ms=2000)
        if not rep or not rep.get("ok") or rep.get("age_s", 99) > max_age_s:
            return None
        return rep["path"]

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
        """The markers' heading when both were seen a plausible distance apart (they sit ~8-12 cm apart on the body)."""
        mk = loc.get("markers") or {}
        if loc.get("heading_deg") is None or not (4.0 <= mk.get("sep_cm", 0.0) <= 25.0):
            return None
        return float(loc["heading_deg"])

    # -- one experiment --------------------------------------------------------------------------------------------------
    def run(self, spec: dict, hyp: str, timeout_s: float = 300.0) -> dict:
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

    # -- the plan --------------------------------------------------------------------------------------------------------
    def path_clear(self, x0: float, y0: float, x1: float, y1: float) -> Optional[str]:
        """None if a straight leg keeps the robot's centre clear_cm from every obstacle and on the safe floor, else why not."""
        cv2, np = L._cv()
        obs = [np.float32([L.px_to_cm(self.c, *q) for q in poly]).reshape(-1, 1, 2) for poly in self.c.get("obstacles_px", [])]
        n = max(2, int(math.hypot(x1 - x0, y1 - y0) / 2.0) + 1)
        for i in range(n + 1):
            x, y = x0 + (x1 - x0) * i / n, y0 + (y1 - y0) * i / n
            if not self.safe_cm(x, y):
                return f"leaves the safe floor at ({x:.0f}, {y:.0f})"
            for k, o in enumerate(obs):
                dd = cv2.pointPolygonTest(o, (float(x), float(y)), True)   # + inside, - outside (cm)
                if dd > -self.c.get("clear_cm", 13.0):
                    return f"passes within {max(0.0, -dd):.0f} cm of obstacle {k} at ({x:.0f}, {y:.0f})"
        return None

    def safe_cm(self, x: float, y: float) -> bool:
        px = L.cm_to_px(self.c, x, y)
        if self.c.get("safe_px") and not L.inside_px(self.c["safe_px"], *px):
            return False
        return not any(L.inside_px(k, *px) for k in self.c.get("keep_out_px", []))

    def go(self, target: dict, heading: Optional[float], tol_cm: float = 8.0, leg_max_cm: float = 25.0,
           max_steps: int = 12, turn_tol_deg: float = 12.0, dry: bool = False) -> int:
        STOP_FLAG.unlink(missing_ok=True)
        p = self.where(settle_s=0.0)
        if not p.get("ok"):
            self.out(f"reset: STOP -- robot not found: {p.get('why')}")
            return 3
        th = heading if heading is not None else (self.cam_heading(p) if self.cam_heading(p) is not None else self.st.get("heading_deg"))
        path = [[p["x_cm"], p["y_cm"]]]
        self.out(f"reset: at ({p['x_cm']:.0f}, {p['y_cm']:.0f}) cm, heading {('%.0f' % th) if th is not None else 'unknown'}; "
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
            om = r.get("odom_m")
            if kind == "leg" and mv >= 6.0 and isinstance(om, (int, float)) and om > 0.05:   # camera cm per odometry cm
                s = mv / (om * 100.0)
                self.st["odom_scale"] = round(0.5 * self.st.get("odom_scale", s) + 0.5 * s, 3)
            path.append([q["x_cm"], q["y_cm"]])
            self.st.update({"heading_deg": th, "p_cm": [q["x_cm"], q["y_cm"]], "p_px": [q["x_px"], q["y_px"]], "path": path[-50:], "t": time.time()})
            save_state(self.st)
            flag = "" if q.get("box_in_safe", True) and not q.get("in_keep_out") else "  OUTSIDE THE SAFE FLOOR"
            return q | {"moved_cm": mv, "flag": flag}

        if th is None:   # no heading yet: a short probe leg and the camera's direction of travel
            if dry:
                self.out("reset: (dry) would probe 10 cm to learn the heading"); return 0
            self.out("reset: step 1: probe leg 10 cm to learn the heading")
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
            dx, dy = target["x_cm"] - p["x_cm"], target["y_cm"] - p["y_cm"]; d = math.hypot(dx, dy)
            if d <= tol_cm:
                break
            bearing = math.degrees(math.atan2(dy, dx)); delta = wrap(bearing - th)
            if abs(delta) > turn_tol_deg:
                delta = max(-100.0, min(100.0, delta))   # past ~100 deg the stepper's target is ambiguous: two turns
                if dry:
                    self.out(f"reset: (dry) step {steps + 1}: turn {delta:+.0f} deg"); th = wrap(th + delta); steps += 1; continue
                self.out(f"reset: step {steps + 1}: turn {delta:+.0f} deg toward the target ({d:.0f} cm away)")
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
            if why:
                self.out(f"reset: STOP -- a {ln:.0f} cm leg to ({ex:.0f}, {ey:.0f}) {why} (add a --via waypoint)"); return 7
            if dry:
                self.out(f"reset: (dry) step {steps + 1}: leg {ln:.0f} cm"); p = p | {"x_cm": ex, "y_cm": ey}; steps += 1; continue
            self.out(f"reset: step {steps + 1}: leg {ln:.0f} cm (of {d:.0f}) heading {th:.0f}")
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
            delta = wrap(target["heading_deg"] - th)
            if abs(delta) > turn_tol_deg and not dry:
                self.out(f"reset: final turn {delta:+.0f} deg to the start heading")
                r = self.turn(max(-100.0, min(100.0, delta)))
                th = wrap(th + r["achieved_deg"]); self.st["heading_deg"] = th; save_state(self.st)
                if not r["arrived"]:
                    self.out(f"reset: STOP -- the final turn did not arrive ({r['why']})"); return 6
        self.out(f"reset: DONE at ({p['x_cm']:.0f}, {p['y_cm']:.0f}) cm, heading {th:.0f}, {steps} steps")
        return 0
