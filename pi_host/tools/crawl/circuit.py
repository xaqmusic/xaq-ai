"""The circuit (2026-11-29): one carried brain walks laps round the blocks, one lap per experiment.

The learning-curve plan (operator, 2026-11-28): measure whether one brain gets better with experience. The stepper walks
a rectangle round the blocks, crossing both of them on one side, and the laps alternate direction so the power lead
untwists (lap A clockwise from above, crossing the blocks toward the camera; lap B anticlockwise, crossing them away from
it). Each lap is one experiment with the lineage's brain (`brain: carry:<lineage>`, saved every 2 min and at the end), so
the brain lives through the whole lap; the driver steers it with live parameters (the stepper's heading target and its
advance) instead of starting a new experiment, and a new brain, for each leg as the reset navigator does.

    crawl circuit lap [--lineage NAME] [--kind A|B] [--tempo 1.5] [--dry]   one lap (kind: the next one in the alternation)
    crawl circuit status                                                     the lineage's laps, the lead's twist
    crawl circuit run [--laps 2] [--max-bouts 12] [--lineage NAME]           laps without a person: a Wi-Fi gap, a dropped
                                                                             link or the cap resumes the lap (a new mission
                                                                             if needed); anything else stops
    crawl circuit stop                                                       end the lap after the driver's next look

The overhead camera says where the robot is and, from its markers, which way it faces (a harness scaffold: nothing here
is a brain input). Between camera fixes the robot's own odometry carries the position. Every turn is a turn in place (the
reset navigator's turn: advance 0, the heading hold with room, the hold), every straight is a walk with the heading
target re-aimed at a point 20 cm ahead on the leg. The lap ends standing at its start, facing down the crossing.

Ends the lap early (an abort through the mission, then the end stand and the brain's save) when: the robot leaves the safe
floor; the camera has not found it for LOST_S; a leg makes no progress for STUCK_S; a turn does not arrive in TURN_S; the
stop flag is set. A lap that hits the experiment's deadline is resumed by the next `lap` from the leg it was on.
"""
from __future__ import annotations

import json
import math
import time
from pathlib import Path
from typing import Callable, Optional

from . import locate as L
from . import reset as R

STATE = L.CALIB_DIR / "circuit_state.json"
STOP_FLAG = L.CALIB_DIR / "circuit_stop"
SPECS = Path(__file__).resolve().parent / "specs"
# The config a NEW lineage is founded on; a lineage keeps the config it was founded on (circuit_state.json "config"), and one
# founded before 2026-11-29 evening without the key runs the reset navigator's (walk_leg_flat.json). A carried brain only
# restores into the config it was saved from (the host refuses a hash mismatch), so a new config means a new lineage.
CONFIG = "picrawler_robot_circuit_lc4.json"   # for NEW lineages (2026-12-01: lc3 + the climbed raise held until a rear leg climbs; lc3 = lc2 + the stopped swing raises the next; lc2 = lc1 + stage 1); a lineage keeps its own config

# The stepper's two modes, from the reset navigator's specs (walk_leg_flat: the defaults; turn_right_90_flat: the turn).
WALK = {"advance_m": 0.015, "heading_room": 0.0, "heading_room_rad": 0.0, "hold_w": 0.0}
TURN = {"advance_m": 0.0, "heading_room": 1.0, "heading_room_rad": 0.1, "hold_w": 2.0}

# The rectangle (floor cm, the sheet's frame: x right, y toward the camera). Blocks 2 and 3 span x 12..55 at y 9..23
# and 32..46; the crossing runs down x = 33 through both, the return up the open lane at x = -15. Top lane y = -8 and
# bottom lane y = 60 keep 17 and 14 cm from the blocks and leave room for a turn's creep (10-19 cm) inside the view
# (y -20 .. 68).
GEO = {"x_cross": 28.0, "x_lane": -15.0, "y_top": -8.0, "y_bot": 60.0}   # x_cross 33 -> 28: the stepper crabs to its left
                                                                          # (image right) into the desk leg's notch at x 52
FACE = 90.0                  # the start's heading: down the crossing (lap A's first leg)
LOOK_CM = 14.0               # the walk aims at a point this far ahead on the leg (20 let the crab win, 2026-11-29)
ARRIVE_CM = 6.0              # a waypoint within this, or the leg's end passed, is reached (10 cut every corner, lap 1)
HOME_CM = 5.0                # the lap's last waypoint (the start) is reached closer: the next lap starts there
TURN_AT_DEG = 30.0           # a bearing this far off the heading is a turn in place first
TURN_OK_DEG = 8.0            # a turn has arrived when the stepper's own error is inside this ...
CAM_OK_DEG = 10.0            # ... and the camera agrees to within this; else the turn is re-aimed from the camera (lap 1:
RECHECK_MAX = 2              # the stepper's heading had drifted 16-18 deg from the camera's), at most this many times
BLOCK_NEAR_CM = 4.0          # on a block or this near one: no turn in place, steering only (lap B 2026-11-29: a realign
BLOCK_STEER_DEG = 25.0       # turn on block 2 swung 100 deg and timed out), at most this far from the present heading
LINE_CM = 6.0                # a leg's end passed counts as reached only this near the leg's line (lap 1: 9 cm off)
TURN_HOLD_S = 2.0            # ... for this long
AIM_EVERY_S = 2.0            # the walk's heading target is re-aimed at most this often ...
AIM_MIN_DEG = 4.0            # ... and only by more than this
STUCK_S = 180.0              # a leg whose best distance has not improved by 3 cm in this long ends the lap
TURN_S = 150.0               # a turn that has not arrived in this long ends the lap
HEADING_FRESH_S = 60.0       # without the markers' heading, a bout starts on the last bout's only if the camera had given that
                             # one a heading this recently (2026-12-01: circuit4 lap B's retries started on a heading 3 min past
                             # its last camera fix, ~60-80 deg wrong, and walked off the safe floor twice); else the run stops
LOST_S = 20.0                # the camera not finding the robot this long ends the lap
LOOP_S = 1.0
BOUT_S = 600.0               # the robot's cap: one lap must fit (a longer one resumes in the next experiment)
SAVE_EVERY_S = 0.0           # interval saves off (2026-11-29): the brain grew 0.6 -> 6.4 MB in a day and its save held the
                             # lock 108 ms (benchd freezes the robot at 200); the end-of-bout save runs with the robot stopped


def wrap(deg: float) -> float:
    return (deg + 180.0) % 360.0 - 180.0


def wrap_rad(a: float) -> float:
    return math.remainder(a, 2.0 * math.pi)


def route(kind: str, g: dict = GEO) -> list:
    """The lap's waypoints after the start (floor cm); both laps start and end at the start, facing FACE."""
    s = (g["x_cross"], g["y_top"])
    c1, c2, c3 = (g["x_cross"], g["y_bot"]), (g["x_lane"], g["y_bot"]), (g["x_lane"], g["y_top"])
    return [c1, c2, c3, s] if kind == "A" else [c3, c2, c1, s]


def cam_heading_from_yaw(align: float, yaw: float) -> float:
    """The camera's heading (deg, clockwise from above) of a body whose odometry yaw (rad, anticlockwise) is yaw."""
    return wrap(align - math.degrees(yaw))


def offset_for(align: float, heading_deg: float, ref: float) -> float:
    """The stepper's heading_offset (rad) that makes it hold the camera heading heading_deg."""
    return wrap_rad(math.radians(align - heading_deg) - ref)


def blend_align(align: Optional[float], sample: float, alpha: float = 0.3) -> float:
    if align is None:
        return wrap(sample)
    return wrap(align + alpha * wrap(sample - align))


def dead_reckon(p: tuple, d_odom: tuple, align: float, scale: float) -> tuple:
    """Carry a floor position by an odometry step: the odometry's x axis points along the camera heading `align`, its y
    axis (anticlockwise) along align - 90 (the camera's headings run clockwise)."""
    ux = (math.cos(math.radians(align)), math.sin(math.radians(align)))
    uy = (math.cos(math.radians(align - 90.0)), math.sin(math.radians(align - 90.0)))
    dx, dy = d_odom[0] * 100.0 * scale, d_odom[1] * 100.0 * scale
    return (p[0] + dx * ux[0] + dy * uy[0], p[1] + dx * ux[1] + dy * uy[1])


def look_ahead(p: tuple, a: tuple, b: tuple, look: float = LOOK_CM) -> tuple:
    """The point `look` cm ahead of p's projection on the leg a -> b (b itself once within reach)."""
    lx, ly = b[0] - a[0], b[1] - a[1]
    ln = math.hypot(lx, ly) or 1.0
    s = ((p[0] - a[0]) * lx + (p[1] - a[1]) * ly) / ln
    s2 = min(ln, max(0.0, s) + look)
    return (a[0] + lx * s2 / ln, a[1] + ly * s2 / ln)


def progress(p: tuple, a: tuple, b: tuple) -> float:
    """How far along the leg a -> b p has come, minus the leg's length (>= 0: the end is passed)."""
    lx, ly = b[0] - a[0], b[1] - a[1]
    ln = math.hypot(lx, ly) or 1.0
    return ((p[0] - a[0]) * lx + (p[1] - a[1]) * ly) / ln - ln


def lateral(p: tuple, a: tuple, b: tuple) -> float:
    """p's distance from the line through a and b (cm)."""
    lx, ly = b[0] - a[0], b[1] - a[1]
    ln = math.hypot(lx, ly) or 1.0
    return abs((p[0] - a[0]) * ly - (p[1] - a[1]) * lx) / ln


def bearing(p: tuple, q: tuple) -> float:
    return math.degrees(math.atan2(q[1] - p[1], q[0] - p[0]))


def turn_steps(h: float, target: float, twist_deg: float) -> list:
    """The headings a turn passes through: one step for a turn up to 120 deg (the stepper's hold takes the short way), two
    for a bigger one, turned the way that unwinds the lead (a positive twist is clockwise turning to undo anticlockwise)."""
    d = wrap(target - h)
    if abs(d) <= 120.0:
        return [wrap(target)]
    sign = -1.0 if twist_deg > 0 else 1.0 if twist_deg < 0 else (1.0 if d > 0 else -1.0)
    full = d if (d > 0) == (sign > 0) else d + 360.0 * sign
    return [wrap(h + full / 2.0), wrap(target)]


def load_state() -> dict:
    try:
        return json.loads(STATE.read_text())
    except Exception:
        return {}


def save_state(st: dict) -> None:
    tmp = STATE.with_suffix(".tmp")
    tmp.write_text(json.dumps(st, indent=1))
    tmp.replace(STATE)


class Circuit:
    def __init__(self, ask: Callable, mission_port: int, query_port: int, out=print, calib: Optional[Path] = None,
                 clock: Callable[[], float] = time.time, sleep: Callable[[float], None] = time.sleep, locate=None):
        self.ask, self.mport, self.qport, self.out = ask, mission_port, query_port, out
        self.nav = R.Nav(ask, mission_port, query_port, out=lambda m: None, calib=calib or L.CALIB)
        self.nav.log_file = False
        self.c = self.nav.c
        self.clock, self.sleep = clock, sleep
        self.locate = locate or (lambda f, near: L.locate(f, self.c, near_px=near))
        self.log_rows: list = []
        self._last: Optional[dict] = None
        self.log_path: Optional[Path] = None

    # -- the instruments ------------------------------------------------------------------------------------------------
    def look(self, near) -> dict:
        f = self.nav.frame(max_age_s=1.5, wait_s=1.0)
        if f is None:
            return {"ok": False, "why": "no zone frame"}
        loc = self.locate(f, near)
        loc["cam_heading"] = self.nav.cam_heading(loc) if loc.get("ok") else None
        return loc

    def mission(self) -> dict:
        return self.ask({"verb": "status"}, self.mport, timeout_ms=2000) or {}

    def param(self, key: str, value: float, tag: str = "") -> bool:
        rep = self.ask({"verb": "param", "module": "pose_sequencer", "key": key, "value": float(value), "tag": tag},
                       self.mport, timeout_ms=2000)
        return bool(rep and rep.get("ok"))

    def mode(self, m: dict, tag: str) -> None:
        for k, v in m.items():
            self.param(k, v, tag)

    def rec(self, **kw) -> None:
        row = {"rt": round(self.clock(), 2), **kw}
        self.log_rows.append(row)
        if self.log_path is not None:
            try:
                with open(self.log_path, "a") as f:
                    f.write(json.dumps(row) + "\n")
            except OSError:
                pass

    def say(self, m: str) -> None:
        self.out(m)
        self.rec(ev="say", text=m)

    # -- one lap -------------------------------------------------------------------------------------------------------
    def bout_spec(self, lineage: str, tempo: float, kind: str, over_block: bool, config: Optional[str] = None) -> dict:
        base = json.loads((SPECS / "walk_leg_flat.json").read_text())
        params = [["pose_sequencer", "margin_min_m", 0.01], ["pose_sequencer", "escape", 1.0],
                  ["pose_sequencer", "tempo", float(tempo)],
                  ["pose_sequencer", "heading_offset", 1e-4]]   # any non-zero target turns the heading readback on
        params += [["pose_sequencer", k, v] for k, v in WALK.items()]
        if over_block:   # the belly rangefinder reads the block, so the stepper would never take the legs (reset.py)
            params.append(["pose_sequencer", "engage_min_belly_m", 0.0])
        return {"config": config or base["config"], "walker": "stepper", "duration_s": BOUT_S, "brain": f"carry:{lineage}",
                "save_every_s": SAVE_EVERY_S, "params": params,
                # cmd_frozen (a leg's commands still 3 s) is the planner pausing in a long bout, not a fault: the circuit's own
                # stuck (STUCK_S) and turn (TURN_S) limits judge a stall (2026-11-29: a blocked shift at a corner ended lap A)
                "abort": [x for x in base["abort"] if x != "cmd_frozen"],
                "scene": f"the circuit round blocks 2 and 3: lap {kind} ({'clockwise from above, crossing toward the camera' if kind == 'A' else 'anticlockwise, crossing away from the camera'})",
                "note": "a circuit lap (crawl/circuit.py): one carried brain, steered by live heading targets; laps alternate direction to untwist the lead"}

    def run_lap(self, lineage: str = "circuit1", kind: Optional[str] = None, tempo: float = 1.5, dry: bool = False) -> dict:
        st = load_state()
        lin = st.setdefault("lineages", {}).setdefault(lineage, {"laps": [], "twist_deg": 0.0, "open": None})
        if "config" not in lin:   # founded now: on CONFIG; an older lineage (laps, no key): the navigator's config
            lin["config"] = CONFIG if not lin["laps"] else json.loads((SPECS / "walk_leg_flat.json").read_text())["config"]
        opn = lin.get("open")              # a lap left by a deadline: resume it from its leg
        if opn and kind is None:
            kind, wp_i = opn["kind"], int(opn["wp_i"])
        else:
            # the lap that unwinds the lead: A is clockwise (+360), B anticlockwise; a twist past half a turn picks the
            # lap that brings it back, else the alternation (2026-11-29: two laps' worth of drift left it at +340)
            last = lin["laps"][-1]["kind"] if lin["laps"] else "B"
            tw = lin.get("twist_deg", 0.0)
            kind = kind or ("B" if tw > 180.0 else "A" if tw < -180.0 else ("A" if last == "B" else "B"))
            wp_i = 0
        wps = route(kind)
        s = (GEO["x_cross"], GEO["y_top"])
        here = self.look(None)
        if not here.get("ok"):
            return {"ok": False, "why": f"the robot is not in view: {here.get('why')}"}
        p = (here["x_cm"], here["y_cm"])
        h0 = here.get("cam_heading")
        last = lin.get("last") or {}
        h_age0 = 0.0
        if h0 is None and last.get("h") is not None and math.hypot(p[0] - last["p"][0], p[1] - last["p"][1]) < 10.0:
            age = float(last.get("h_age_s", math.inf))   # a record from before the age was kept is not trusted
            if age > HEADING_FRESH_S:
                self.say(f"circuit: no heading from the markers, and the last bout's {last['h']:.0f} deg is "
                         f"{'of unknown age' if math.isinf(age) else f'{age:.0f} s'} past its last camera heading: not walking on it")
                return {"ok": False, "why": "no trustworthy heading: the markers give none and the last bout's is stale"}
            h0, h_age0 = last["h"], age   # the markers hidden (the body across a block, 2026-11-29): where the last bout left it
            self.say(f"circuit: no heading from the markers; the last bout's {h0:.0f} deg (it ended {math.hypot(p[0] - last['p'][0], p[1] - last['p'][1]):.0f} cm from here, {age:.0f} s past its last camera heading)")
        if h0 is None:
            return {"ok": False, "why": "no trustworthy heading from the markers"}
        self.say(f"circuit: lap {kind} ({lineage}), from ({p[0]:.0f}, {p[1]:.0f}) heading {h0:.0f}, leg {wp_i + 1} of {len(wps)}"
                 f"; the lead's twist {lin['twist_deg']:+.0f} deg")
        if dry:
            for i, w in enumerate(wps[wp_i:], start=wp_i):
                self.say(f"circuit: (dry) leg {i + 1} to ({w[0]:.0f}, {w[1]:.0f})")
            self.say(f"circuit: (dry) then face {FACE:.0f} at the start ({s[0]:.0f}, {s[1]:.0f})")
            return {"ok": True, "dry": True, "kind": kind}
        spec = self.bout_spec(lineage, tempo, kind, self.nav.over_block(here), lin["config"])
        hyp = f"circuit lap {kind}: the lineage {lineage} walks one lap round the blocks"
        rep = self.ask({"verb": "run", "spec": spec, "hypothesis": hyp}, self.mport, timeout_ms=8000)
        if not rep or not rep.get("ok"):
            return {"ok": False, "why": f"not sent: {rep.get('error') if rep else 'no mission answering'}"}
        eid = rep["id"]
        self.log_path = Path(rep["dir"]) / "circuit.jsonl"
        self.rec(ev="begin", lineage=lineage, kind=kind, wp_i=wp_i, p=p, h=h0, twist_deg=lin["twist_deg"], tempo=tempo)
        res = self._drive(eid, kind, wps, wp_i, p, h0, lin, h_age0)
        # the experiment ends (lap done or an abort): wait for its card
        t_end = self.clock() + 120.0
        done, silent_since = None, None
        while self.clock() < t_end:
            ms = self.mission()
            if not ms:                       # the mission's link is gone (it ends with it): no card will come
                silent_since = silent_since or self.clock()
                if self.clock() - silent_since > 10.0:
                    break
            done = next((d for d in ms.get("done", []) if d.get("id") == eid), None)
            if done:
                break
            self.sleep(0.5)
        end = {}
        try:
            end = json.loads((Path(rep["dir"]) / "exp_end.json").read_text())
        except Exception:
            pass
        lap = {"id": eid, "dir": rep["dir"], "kind": kind, "done": res["lap_done"], "why": res["why"],
               "exp_why": (done or {}).get("why"), "t_s": res.get("t_s"), "legs": res.get("legs"),
               "charge_As": end.get("charge_As"), "twist_deg": round(lin["twist_deg"], 1),
               "saved": [s_.get("file") for s_ in ((end.get("brain") or {}).get("saves") or []) if s_.get("ok")]}
        if self._last:
            lin["last"] = self._last
        lin["laps"].append(lap)
        lin["open"] = None if res["lap_done"] else {"kind": kind, "wp_i": res["wp_i"]}
        save_state(st)
        self.rec(ev="end", **lap)
        self.say(f"circuit: lap {kind} {'DONE' if res['lap_done'] else 'ended: ' + res['why']} | experiment {lap['exp_why']}"
                 f" | {lap['charge_As']} A s | twist {lin['twist_deg']:+.0f} deg")
        return {"ok": True, **lap}

    def _drive(self, eid: str, kind: str, wps: list, wp_i: int, p: tuple, h0: float, lin: dict, h_age0: float = 0.0) -> dict:
        t0 = self.clock()
        h_fix = t0 - h_age0              # when the camera last gave the heading estimate a heading (the start's, or the last bout's)
        # wait for the stepper to take the legs and report its heading
        nav, align = None, None
        while self.clock() - t0 < 30.0:
            cur = (self.mission().get("current") or {})
            if cur.get("id") == eid and cur.get("running") and (cur.get("nav") or {}).get("heading"):
                nav = cur["nav"]
                break
            if any(d.get("id") == eid for d in self.mission().get("done", [])):
                return {"lap_done": False, "why": "the experiment ended before the stepper reported", "wp_i": wp_i}
            self.sleep(0.3)
        if nav is None:
            self._abort("no heading readback in 30 s")
            return {"lap_done": False, "why": "no heading readback", "wp_i": wp_i}
        align = blend_align(None, h0 + math.degrees(nav["heading"][1]))
        yaw_prev, odom_prev = nav["heading"][1], nav.get("odom")
        scale = R.load_state().get("odom_scale", 1.1)
        near = None
        last_fix = self.clock()
        a_pt = p
        mode, turn_q, turn_since, turn_ok_since = "walk", [], None, None
        rechecks = 0
        self.last_target = h0
        last_aim_t, last_aim_h = 0.0, None
        best_d, best_t = math.inf, self.clock()
        legs = []
        leg_t0, leg_q0 = self.clock(), nav.get("charge_As") or 0.0
        facing = False                       # the last move: face FACE at the start
        while True:
            if STOP_FLAG.exists():
                STOP_FLAG.unlink(missing_ok=True)
                self._abort("operator stop (circuit stop)")
                return {"lap_done": False, "why": "operator stop", "wp_i": wp_i, "legs": legs, "t_s": round(self.clock() - t0, 1)}
            ms = self.mission()
            cur = ms.get("current") or {}
            if cur.get("id") != eid:
                d = next((d for d in ms.get("done", []) if d.get("id") == eid), {})
                return {"lap_done": False, "why": f"the experiment ended: {d.get('why')}", "wp_i": wp_i, "legs": legs,
                        "t_s": round(self.clock() - t0, 1)}
            nav = cur.get("nav") or nav
            hd = nav.get("heading") or [0.0, yaw_prev, 0.0]
            yaw, ref = hd[1], hd[2]
            dyaw = wrap_rad(yaw - yaw_prev)
            lin["twist_deg"] -= math.degrees(dyaw)      # the camera's sense: clockwise positive
            yaw_prev = yaw
            od = nav.get("odom")
            loc = self.look(near)
            now = self.clock()
            if loc.get("ok"):
                p = (loc["x_cm"], loc["y_cm"])
                near = (loc["x_px"], loc["y_px"])
                last_fix = now
            on_blk = self.nav.over_block({"x_cm": p[0], "y_cm": p[1]}, near_cm=BLOCK_NEAR_CM)
            if loc.get("ok"):
                if loc.get("cam_heading") is not None and not on_blk:   # on a block both headings jump: keep the last
                    align = blend_align(align, loc["cam_heading"] + math.degrees(yaw))
                    h_fix = now
                if not loc.get("body_safe", True):
                    self._abort(f"left the safe floor at ({p[0]:.0f}, {p[1]:.0f})")
                    return {"lap_done": False, "why": "left the safe floor", "wp_i": wp_i, "legs": legs, "t_s": round(now - t0, 1)}
            elif od and odom_prev:
                p = dead_reckon(p, (od[0] - odom_prev[0], od[1] - odom_prev[1]), align, scale)
            odom_prev = od or odom_prev
            if now - last_fix > LOST_S:
                self._abort(f"the camera has not found the robot for {LOST_S:.0f} s")
                return {"lap_done": False, "why": "lost", "wp_i": wp_i, "legs": legs, "t_s": round(now - t0, 1)}
            h = cam_heading_from_yaw(align, yaw)
            self._last = {"p": [round(p[0], 1), round(p[1], 1)], "h": round(h, 1), "h_age_s": round(now - h_fix, 1)}
            self.rec(t=round(now - t0, 1), p=[round(p[0], 1), round(p[1], 1)], h=round(h, 1), fix=bool(loc.get("ok")),
                     mode=mode, wp=wp_i, align=round(align, 1), twist=round(lin["twist_deg"], 1), q=nav.get("charge_As"),
                     ld=nav.get("landings"))
            if mode == "turn":
                err = math.degrees(wrap_rad(yaw - ref - hd[0]))
                if abs(err) <= TURN_OK_DEG:
                    turn_ok_since = turn_ok_since or now
                    if now - turn_ok_since >= TURN_HOLD_S:
                        if turn_q:
                            self._aim(align, turn_q.pop(0), ref, "turn")
                            turn_ok_since = None
                        elif (cam_h := loc.get("cam_heading") if loc.get("ok") else None) is not None \
                                and abs(wrap(cam_h - self.last_target)) > CAM_OK_DEG and rechecks < RECHECK_MAX:
                            # the stepper says it has arrived, the camera disagrees: its heading has drifted from the
                            # camera's -- take the camera's now and turn the rest of the way
                            rechecks += 1
                            align = blend_align(None, cam_h + math.degrees(yaw))
                            self.rec(ev="recheck", cam=round(cam_h, 1), to=round(self.last_target, 1))
                            self._aim(align, self.last_target, ref, "recheck")
                            turn_ok_since = None
                        else:
                            self.rec(ev="turn_done", h=round(h, 1), cam=loc.get("cam_heading"), s=round(now - turn_since, 1))
                            if facing:
                                self._abort("lap done")
                                legs.append({"leg": "face", "s": round(now - leg_t0, 1), "q": round((nav.get("charge_As") or 0) - leg_q0, 1)})
                                return {"lap_done": True, "why": "lap done", "wp_i": 0, "legs": legs, "t_s": round(now - t0, 1)}
                            mode = "walk"
                            self.mode(WALK, "walk")
                            a_pt = p
                            last_aim_t = 0.0
                            best_d, best_t = math.inf, now
                else:
                    turn_ok_since = None
                if now - turn_since > TURN_S:
                    self._abort(f"a turn did not arrive in {TURN_S:.0f} s")
                    return {"lap_done": False, "why": "turn timeout", "wp_i": wp_i, "legs": legs, "t_s": round(now - t0, 1)}
                self.sleep(LOOP_S)
                continue
            # walking toward wps[wp_i]
            b = wps[wp_i]
            dist = math.hypot(b[0] - p[0], b[1] - p[1])
            tol = HOME_CM if wp_i == len(wps) - 1 else ARRIVE_CM
            # a corner counts only once the robot is clear of the blocks (lap 1 turned at y 51 with a rear toe on block 3)
            clear = not self.nav.over_block({"x_cm": p[0], "y_cm": p[1]}, near_cm=self.c.get("clear_cm", 11.0))
            passed = (loc.get("ok") and progress(p, a_pt, b) >= (-1.0 if tol == HOME_CM else -2.0)
                      and math.hypot(b[0] - a_pt[0], b[1] - a_pt[1]) > 5.0 and lateral(p, a_pt, b) < LINE_CM)
            if clear and (dist < tol or passed):
                legs.append({"leg": wp_i + 1, "to": list(b), "s": round(now - leg_t0, 1),
                             "q": round((nav.get("charge_As") or 0) - leg_q0, 1), "at": [round(p[0], 1), round(p[1], 1)]})
                self.say(f"circuit: leg {wp_i + 1} reached ({p[0]:.0f}, {p[1]:.0f}) in {now - leg_t0:.0f} s, "
                         f"{(nav.get('charge_As') or 0) - leg_q0:.0f} A s")
                leg_t0, leg_q0 = now, nav.get("charge_As") or 0.0
                wp_i += 1
                if wp_i >= len(wps):
                    facing = True
                    target = FACE
                else:
                    target = bearing(p, wps[wp_i])
                    if abs(wrap(target - h)) < TURN_AT_DEG:
                        a_pt = p
                        best_d, best_t = math.inf, now
                        continue
                turn_q = turn_steps(h, target, lin["twist_deg"])
                mode, turn_since, turn_ok_since, rechecks = "turn", now, None, 0
                self.mode(TURN, "turn")
                self._aim(align, turn_q.pop(0), ref, "turn")
                self.rec(ev="turn", to=round(target, 1), steps=len(turn_q) + 1)
                self.sleep(LOOP_S)
                continue
            if dist < best_d - 3.0:
                best_d, best_t = dist, now
            elif now - best_t > STUCK_S:
                self._abort(f"no progress on leg {wp_i + 1} for {STUCK_S:.0f} s")
                return {"lap_done": False, "why": "stuck", "wp_i": wp_i, "legs": legs, "t_s": round(now - t0, 1)}
            aim = bearing(p, look_ahead(p, a_pt, b))
            if loc.get("ok") and (last_aim_h is None or (now - last_aim_t >= AIM_EVERY_S and abs(wrap(aim - last_aim_h)) > AIM_MIN_DEG)):
                if on_blk:                                     # on a block: steer, never turn in place; bounded about
                    leg_dir = bearing(a_pt, b)                 # the leg's own direction, not the heading estimate
                    aim = wrap(leg_dir + max(-BLOCK_STEER_DEG, min(BLOCK_STEER_DEG, wrap(aim - leg_dir))))   # (that ratcheted 90 deg)
                    self._aim(align, aim, ref, "walk-block")
                elif abs(wrap(aim - h)) > TURN_AT_DEG + 15.0:   # far off its line (a slide at a block): turn in place first
                    turn_q = turn_steps(h, aim, lin["twist_deg"])
                    mode, turn_since, turn_ok_since, rechecks = "turn", now, None, 0
                    self.mode(TURN, "turn")
                    self._aim(align, turn_q.pop(0), ref, "realign")
                    self.rec(ev="realign", to=round(aim, 1))
                else:
                    self._aim(align, aim, ref, "walk")
                last_aim_t, last_aim_h = now, aim
            self.sleep(LOOP_S)

    def _aim(self, align: float, heading: float, ref: float, tag: str) -> None:
        self.last_target = heading
        off = offset_for(align, heading, ref)
        if off == 0.0:
            off = 1e-4                       # 0 would turn the readback off
        self.param("heading_offset", round(off, 4), f"{tag} {heading:.0f}")
        self.rec(ev="aim", tag=tag, h=round(heading, 1), off=round(off, 4))

    def _abort(self, why: str) -> None:
        self.rec(ev="abort", why=why)
        self.ask({"verb": "abort", "why": "circuit: " + why}, self.mport, timeout_ms=2000)


# Why an experiment ended, when the lap is simply resumed by the next one (operator, 2026-11-29: "we know the gaps will
# happen and they do not damage anything"): the Wi-Fi's lease, the link, the robot's 600 s cap. Anything else -- the
# safe floor, stuck, a turn that never arrived, tilt, current, a HAT reset, a stop from outside, the operator -- ends the
# run of laps and waits for a person.
RESUMABLE = ("lease", "link lost", "deadline")
STUCK_RETRIES = 2            # a leg that made no progress is tried again this many times (a new bout re-poses the body and
                             # restarts the stepper's moment-to-moment state, the brain carried), then the run waits (operator)


def resumable(r: dict, mission_alive: bool) -> bool:
    why = r.get("exp_why") or ""
    if why.startswith(RESUMABLE):
        return True
    return not why and not mission_alive        # the link went with the mission: no card, no reason


def supervise(ask, mission_port: int, query_port: int, laps: int, lineage: str, tempo: float, max_bouts: int,
              start_mission: Callable[[], None], out=print, sleep=time.sleep, clock=time.time,
              circuit: Optional["Circuit"] = None) -> dict:
    """Laps until `laps` are done: each bout resumes the open lap; a gap, a dropped link or the cap is resumed without a
    person (a new mission when the old one's link has gone), anything else stops."""
    c = circuit or Circuit(ask, mission_port, query_port, out=out, clock=clock, sleep=sleep)

    def alive() -> bool:
        st = ask({"verb": "status"}, mission_port, timeout_ms=2000) or {}
        return bool(st.get("robot_alive"))

    def ensure_mission() -> bool:
        if alive():
            return True
        t_end = clock() + 60.0                     # an old mission whose link has gone exits by itself
        while clock() < t_end and ask({"verb": "status"}, mission_port, timeout_ms=1000):
            sleep(2.0)
        out("circuit: starting a new mission")
        start_mission()
        t_end = clock() + 150.0
        while clock() < t_end:
            if alive():
                return True
            sleep(2.0)
        return False

    done = bouts = 0
    stuck_at, stuck_n = None, 0
    while done < laps and bouts < max_bouts:
        if STOP_FLAG.exists():
            STOP_FLAG.unlink(missing_ok=True)
            return {"ok": True, "laps": done, "bouts": bouts, "why": "operator stop"}
        if not ensure_mission():
            return {"ok": False, "laps": done, "bouts": bouts, "why": "no mission came up"}
        r = c.run_lap(lineage, None, tempo)
        bouts += 1
        if not r.get("ok"):
            return {"ok": False, "laps": done, "bouts": bouts, "why": r.get("why")}
        if r.get("done"):
            done += 1
            continue
        if r.get("why") == "operator stop":
            return {"ok": True, "laps": done, "bouts": bouts, "why": "operator stop"}
        if r.get("why") == "stuck":
            st = load_state()["lineages"][lineage]
            at = (r["kind"], (st.get("open") or {}).get("wp_i"))
            stuck_n = stuck_n + 1 if at == stuck_at else 1
            stuck_at = at
            if stuck_n <= STUCK_RETRIES:
                out(f"circuit: stuck on lap {at[0]} leg {(at[1] or 0) + 1}; trying it again ({stuck_n} of {STUCK_RETRIES})")
                sleep(5.0)
                continue
            return {"ok": False, "laps": done, "bouts": bouts, "why": f"stuck on lap {at[0]} leg {(at[1] or 0) + 1} after {STUCK_RETRIES} retries"}
        if resumable(r, alive()):
            out(f"circuit: resuming lap {r['kind']} (the bout ended: {r.get('exp_why') or 'link gone'})")
            sleep(5.0)
            continue
        return {"ok": False, "laps": done, "bouts": bouts, "why": f"stopped: {r.get('why')} / {r.get('exp_why')}"}
    return {"ok": done >= laps, "laps": done, "bouts": bouts, "why": "laps done" if done >= laps else "bout budget spent"}


def main(argv: list) -> int:
    import argparse
    from .cli import MISSION_PORT, QUERY_PORT, ask
    ap = argparse.ArgumentParser(prog="crawl circuit")
    ap.add_argument("cmd", choices=["lap", "run", "status", "stop"])
    ap.add_argument("--laps", type=int, default=2, help="run: laps to complete (default 2: one each way)")
    ap.add_argument("--max-bouts", type=int, default=12, help="run: experiments at most")
    ap.add_argument("--lineage", default="circuit1")
    ap.add_argument("--kind", choices=["A", "B"], default=None)
    ap.add_argument("--tempo", type=float, default=1.5)
    ap.add_argument("--dry", action="store_true")
    a = ap.parse_args(argv)
    if a.cmd == "stop":
        STOP_FLAG.write_text(time.strftime("%H:%M:%S"))
        print("the circuit will end the lap at its next look")
        return 0
    if a.cmd == "status":
        lin = (load_state().get("lineages") or {}).get(a.lineage)
        print(json.dumps(lin, indent=1) if lin else f"no laps yet in {a.lineage}")
        return 0
    STOP_FLAG.unlink(missing_ok=True)
    if a.cmd == "run":
        if a.dry:   # the supervisor has no dry mode: refuse rather than start a real bout (2026-11-29)
            import sys
            print("crawl circuit: --dry is for 'lap' only; 'run' would move the robot", file=sys.stderr)
            return 2
        import subprocess
        sh = Path(__file__).resolve().parents[1] / "crawl.sh"
        n = {"k": 0}

        def start_mission():
            n["k"] += 1
            logf = open(Path.home() / "xaq_robot_runs" / f"circuit_mission_{time.strftime('%Y%m%d_%H%M%S')}.log", "a")
            subprocess.Popen([str(sh), "mission", "--label", f"{a.lineage}_{n['k']}"], stdout=logf, stderr=subprocess.STDOUT,
                             stdin=subprocess.DEVNULL, start_new_session=True)
        r = supervise(ask, MISSION_PORT, QUERY_PORT, a.laps, a.lineage, a.tempo, a.max_bouts, start_mission,
                      out=lambda m: print(m, flush=True))
        print(json.dumps(r))
        return 0 if r.get("ok") else 1
    c = Circuit(ask, MISSION_PORT, QUERY_PORT, out=lambda m: print(m, flush=True))
    r = c.run_lap(a.lineage, a.kind, a.tempo, a.dry)
    print(json.dumps(r, default=str))
    return 0 if r.get("ok") and (r.get("dry") or r.get("done")) else 1
