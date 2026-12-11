"""The circuit driver (crawl/circuit.py) against a simulated stepper, mission and overhead camera: no robot."""
import json
import math
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

pytest.importorskip("cv2")

from crawl import circuit as C
from crawl import reset as R


def test_turn_steps_split_a_half_turn_the_way_that_unwinds_the_lead():
    assert C.turn_steps(0.0, 90.0, 0.0) == [90.0]
    assert C.turn_steps(-90.0, 90.0, 180.0) == [-180.0, 90.0]                                       # anticlockwise
    st = C.turn_steps(-90.0, 90.0, -180.0)
    assert st == [0.0, 90.0]                                                                        # clockwise


def test_offsets_and_dead_reckoning_share_one_frame():
    align = 90.0                        # the odometry's x axis points down the crossing (camera heading 90)
    assert C.cam_heading_from_yaw(align, 0.0) == 90.0
    assert C.cam_heading_from_yaw(align, math.pi / 2) == 0.0          # anticlockwise yaw = smaller camera heading
    assert C.offset_for(align, 180.0, 0.0) == pytest.approx(-math.pi / 2)
    p = C.dead_reckon((0.0, 0.0), (0.10, 0.0), align, 1.0)            # 10 cm along odometry x = 10 cm down (+y)
    assert p == pytest.approx((0.0, 10.0), abs=1e-9)
    p = C.dead_reckon((0.0, 0.0), (0.0, 0.10), align, 1.0)            # odometry y (left of x) = camera heading 0 = +x
    assert p == pytest.approx((10.0, 0.0), abs=1e-9)


class World:
    """A stepper on the floor: walks along its heading when advancing, turns its heading toward the hold's target,
    creeps while it turns, slides a little to its left; a mission that reports its readback; a camera."""

    def __init__(self, x, y, h_cam, slide=0.08, v=0.9, odom_scale=1.1, turn_gain=1.0):
        self.x, self.y = x, y
        self.align = h_cam                 # the camera heading of odometry yaw 0
        self.yaw, self.ox, self.oy = 0.0, 0.0, 0.0     # yaw: what the odometry believes
        self.true_yaw, self.turn_gain = 0.0, turn_gain  # the body turns turn_gain times what it believes
        self.p = {"advance_m": 0.015, "heading_offset": 0.0}
        self.t, self.slide, self.v, self.scale = 0.0, slide, v, odom_scale
        self.running, self.eid, self.done, self.q = False, None, [], 0.0
        self.params, self.aborted = [], None
        self.link_down = False

    def h(self):
        return C.wrap(self.align - math.degrees(self.true_yaw))

    def step(self, dt):
        if not self.running:
            return
        target = self.p["heading_offset"]
        rate = 0.12 if self.p["advance_m"] == 0.0 else 0.05
        d = C.wrap_rad(target - self.yaw)
        dy = max(-rate * dt, min(rate * dt, d))
        self.yaw += dy
        self.true_yaw += dy * self.turn_gain
        v = self.v if self.p["advance_m"] > 0 else 0.15        # a turn creeps
        hx, hy = math.cos(math.radians(self.h())), math.sin(math.radians(self.h()))
        lx, ly = math.cos(math.radians(self.h() - 90)), math.sin(math.radians(self.h() - 90))   # the robot's left
        self.x += (v * hx + self.slide * v * lx) * dt
        self.y += (v * hy + self.slide * v * ly) * dt
        dfx, dfy = v * dt / 100.0 / self.scale, 0.0               # odometry: forward in its own heading, no slide
        self.ox += dfx * math.cos(self.yaw) - dfy * math.sin(self.yaw)
        self.oy += dfx * math.sin(self.yaw) + dfy * math.cos(self.yaw)
        self.q += 0.25 * dt

    def nav(self):
        return {"heading": [self.p["heading_offset"], self.yaw, 0.0], "odom": [self.ox, self.oy], "charge_As": round(self.q, 2),
                "landings": int(self.t / 1.6)}


@pytest.fixture
def rig(tmp_path, monkeypatch, request):
    monkeypatch.setattr(C, "STATE", tmp_path / "circuit_state.json")
    monkeypatch.setattr(C, "STOP_FLAG", tmp_path / "circuit_stop")
    monkeypatch.setattr(R, "STATE", tmp_path / "nav_state.json")
    (tmp_path / "nav_state.json").write_text(json.dumps({"odom_scale": 1.1}))
    calib = tmp_path / "zone_oh.json"     # a sheet square-on, 10 px per cm, its corner at pixel (500, 300); no obstacles
    calib.write_text(json.dumps({"corners_px": [[500, 300], [1100, 300], [1100, 900], [500, 900]], "sheet_cm": [60.0, 60.0],
                                 "safe_px": [[0, 0], [2000, 0], [2000, 2000], [0, 2000]], "obstacles_px": [], "bg": "bg.png"}))
    w = World(C.GEO["x_cross"], C.GEO["y_top"], 90.0, turn_gain=getattr(request, "param", 1.0))
    n = {"exp": 0}

    def ask(req, port, timeout_ms=0):
        v = req.get("verb")
        if port == 1:                                           # the tap
            return {"ok": True, "path": "frame.jpg", "age_s": 0.1}
        if v == "run":
            n["exp"] += 1
            w.eid = f"e{n['exp']:02d}"
            w.running, w.aborted = True, None
            w.configs = getattr(w, "configs", []) + [req["spec"]["config"]]
            for m, k, val in req["spec"]["params"]:
                if k in w.p:
                    w.p[k] = val
            d = tmp_path / w.eid
            d.mkdir()
            return {"ok": True, "id": w.eid, "dir": str(d)}
        if v == "param":
            assert w.running
            w.p[req["key"]] = req["value"]
            w.params.append((round(w.t, 1), req["key"], req["value"]))
            return {"ok": True}
        if v == "abort":
            w.aborted = req["why"]
            w.running = False
            w.done.append({"id": w.eid, "why": req["why"]})
            (tmp_path / w.eid / "exp_end.json").write_text(json.dumps({"charge_As": round(w.q, 1), "brain": {"saves": [{"ok": True, "file": "s.json"}]}}))
            return {"ok": True}
        if v == "status":
            cur = {"id": w.eid, "running": True, "nav": w.nav()} if w.running else None
            if w.link_down:
                return None
            return {"ok": True, "robot_alive": True, "current": cur, "done": list(w.done)}
        return {"ok": False}

    def locate(frame, near):
        return {"ok": True, "x_cm": w.x, "y_cm": w.y, "x_px": 500 + 10 * w.x, "y_px": 300 + 10 * w.y, "body_safe": True,
                "heading_deg": w.h(), "markers": {"src": "bar axis"}}

    def sleep(dt):
        k = max(1, int(round(dt / 0.1)))
        for _ in range(k):
            w.step(dt / k)
            w.t += dt / k

    lines = []
    c = C.Circuit(ask, 0, 1, out=lines.append, calib=calib, clock=lambda: w.t, sleep=sleep, locate=locate)
    c.ask_fn = ask
    return c, w, lines


def test_lap_a_then_lap_b_come_home_and_untwist_the_lead(rig):
    c, w, lines = rig
    r = c.run_lap("t1")
    assert r["ok"] and r["done"] and r["kind"] == "A", (r, lines[-6:])
    assert math.hypot(w.x - C.GEO["x_cross"], w.y - C.GEO["y_top"]) < 16.0          # home (a turn's creep allowed)
    assert abs(C.wrap(w.h() - C.FACE)) < 12.0                                         # facing down the crossing
    assert 300.0 < r["twist_deg"] < 420.0                                             # one clockwise lap
    assert len([l for l in r["legs"] if l["leg"] != "face"]) == 4
    assert {k for _, k, _ in w.params} >= {"heading_offset", "advance_m", "heading_room", "hold_w"}
    rows = [json.loads(l) for l in (c.log_path).read_text().splitlines()]
    assert rows[0]["ev"] == "begin" and any(r.get("ev") == "end" for r in rows[-3:])
    r2 = c.run_lap("t1")                                                             # the alternation: B
    assert r2["ok"] and r2["done"] and r2["kind"] == "B", (r2, lines[-6:])
    assert abs(r2["twist_deg"]) < 60.0                                                # unwound
    st = json.loads(C.STATE.read_text())["lineages"]["t1"]
    assert [l["kind"] for l in st["laps"]] == ["A", "B"] and st["open"] is None


def test_a_lap_cut_by_the_deadline_resumes_from_its_leg(rig, monkeypatch):
    c, w, lines = rig
    real_aim = c._aim
    calls = {"n": 0}

    def aim_then_end(*a, **k):        # the experiment ends (the robot's deadline) after the lap's first turn
        real_aim(*a, **k)
        calls["n"] += 1
        if calls["n"] == 8:
            w.running = False
            w.done.append({"id": w.eid, "why": "deadline"})
    monkeypatch.setattr(c, "_aim", aim_then_end)
    r = c.run_lap("t2")
    assert r["ok"] and not r["done"] and "deadline" in r["why"]
    st = json.loads(C.STATE.read_text())["lineages"]["t2"]
    assert st["open"]["kind"] == "A" and st["open"]["wp_i"] >= 1
    monkeypatch.setattr(c, "_aim", real_aim)
    r2 = c.run_lap("t2")
    assert r2["ok"] and r2["done"] and r2["kind"] == "A"


def test_the_stop_flag_ends_the_lap(rig):
    c, w, lines = rig
    C.STOP_FLAG.write_text("now")
    r = c.run_lap("t3")
    assert r["ok"] and not r["done"] and r["why"] == "operator stop" and w.aborted.startswith("circuit: operator stop")


@pytest.mark.parametrize("rig", [1.2], indirect=True)
def test_a_turn_the_camera_disagrees_with_is_finished_from_the_camera(rig):
    """The body turns 20 % more than its odometry believes (lap 1: 16-18 deg off at a corner): the re-check from the
    camera still brings it home facing down the crossing."""
    c, w, lines = rig
    r = c.run_lap("t4")
    assert r["ok"] and r["done"], (r, lines[-6:])
    assert abs(C.wrap(w.h() - C.FACE)) < 12.0
    rows = [json.loads(l) for l in c.log_path.read_text().splitlines()]
    assert any(x.get("ev") == "recheck" for x in rows)


def test_supervise_resumes_after_a_lease_and_a_dropped_link_then_stops_on_a_real_fault(rig):
    """Operator, 2026-11-29: the Wi-Fi gaps happen and do no harm -- resume without a person; anything else stops."""
    c, w, lines = rig
    real_aim = c._aim
    n = {"aim": 0, "missions": 0}

    def aim(*a, **k):
        real_aim(*a, **k)
        n["aim"] += 1
        if n["aim"] == 6:                      # a Wi-Fi gap: the robot's lease ends the bout
            w.running = False
            w.done.append({"id": w.eid, "why": "lease (4.0 s without a line from the laptop)"})
        if n["aim"] == 14:                     # the mission's link drops mid-bout: no card, the mission is gone
            w.running = False
            w.link_down = True
    c._aim = aim

    def start_mission():
        n["missions"] += 1
        w.link_down = False
    r = C.supervise(c.ask_fn, 0, 1, laps=2, lineage="sv", tempo=1.5, max_bouts=8, start_mission=start_mission,
                    out=lines.append, sleep=c.sleep, clock=c.clock, circuit=c)
    assert r["ok"] and r["laps"] == 2 and r["bouts"] >= 4, (r, lines[-8:])
    assert n["missions"] == 1 and any("resuming" in l for l in lines)
    st = json.loads(C.STATE.read_text())["lineages"]["sv"]
    assert [l["kind"] for l in st["laps"] if l["done"]] == ["A", "B"]

    def stuck_aim(*a, **k):                    # a real fault: the robot stopped from outside (the operator's SPACE)
        real_aim(*a, **k)
        if w.running:
            w.running = False
            w.done.append({"id": w.eid, "why": "stopped from outside: operator"})
    c._aim = stuck_aim
    r = C.supervise(c.ask_fn, 0, 1, laps=1, lineage="sv", tempo=1.5, max_bouts=8, start_mission=start_mission,
                    out=lines.append, sleep=c.sleep, clock=c.clock, circuit=c)
    assert not r["ok"] and r["bouts"] == 1 and "stopped from outside" in r["why"]


def test_on_a_block_the_driver_steers_and_never_turns_in_place(rig):
    """Lap B, 2026-11-29: a realign turn on block 2 swung 100 deg and timed out. A block across the crossing and a body
    that slides hard to its left: wherever the robot is over the block, no turn in place begins."""
    c, w, lines = rig
    c.c["obstacles_px"] = [[[700, 400], [960, 400], [960, 520], [700, 520]]]    # x 20..46, y 10..22 cm
    w.slide = 0.45
    r = c.run_lap("t5")
    rows = [json.loads(l) for l in c.log_path.read_text().splitlines()]
    last_p = None
    for x in rows:
        if "p" in x and x.get("ev") is None:
            last_p = x["p"]
        if x.get("ev") in ("turn", "realign") and last_p is not None:
            assert not (16 <= last_p[0] <= 50 and 6 <= last_p[1] <= 26), (x, last_p)
    assert any(x.get("tag") == "walk-block" for x in rows if x.get("ev") == "aim")


def test_supervise_retries_a_stuck_leg_twice_then_waits(rig, monkeypatch):
    """Operator, 2026-11-29: resume a stuck leg up to twice; the third time on the same leg, stop for a person."""
    c, w, lines = rig
    monkeypatch.setattr(C, "STUCK_S", 20.0)
    w.v = 0.0                                   # the body steps in place: every bout gets stuck on leg 1
    r = C.supervise(c.ask_fn, 0, 1, laps=1, lineage="st", tempo=1.5, max_bouts=8, start_mission=lambda: None,
                    out=lines.append, sleep=c.sleep, clock=c.clock, circuit=c)
    assert not r["ok"] and r["bouts"] == 3 and "after 2 retries" in r["why"], (r, lines[-6:])
    assert sum("trying it again" in l for l in lines) == 2


def test_a_bout_does_not_abort_on_a_planner_pause(rig):
    c, w, lines = rig
    sp = c.bout_spec("x", 1.5, "A", False)
    assert "cmd_frozen" not in sp["abort"] and {"hat_reset", "at_limit"} <= set(sp["abort"])


def test_a_lineage_keeps_the_config_it_was_founded_on(rig):
    """2026-11-29: a new lineage founds on CONFIG; an older lineage (laps, no key) keeps the navigator's config."""
    c, w, lines = rig
    C.save_state({"lineages": {"old": {"laps": [{"id": "e00", "kind": "B", "done": True}], "twist_deg": 0.0, "open": None}}})
    base = json.loads((C.SPECS / "walk_leg_flat.json").read_text())["config"]
    assert c.run_lap("new")["ok"] and c.run_lap("old")["ok"]
    assert w.configs[0] == C.CONFIG and w.configs[-1] == base and C.CONFIG != base, w.configs
    st = json.loads(C.STATE.read_text())["lineages"]
    assert st["new"]["config"] == C.CONFIG and st["old"]["config"] == base


def _cut_after_aims(c, w, monkeypatch, n_aims):
    """The experiment ends (the robot's deadline) at the n-th aim."""
    real_aim, calls = c._aim, {"n": 0}

    def aim(*a, **k):
        real_aim(*a, **k)
        calls["n"] += 1
        if calls["n"] == n_aims:
            w.running = False
            w.done.append({"id": w.eid, "why": "deadline"})
    monkeypatch.setattr(c, "_aim", aim)
    return real_aim


def test_a_resume_without_the_markers_heading_uses_the_last_bouts_only_while_it_is_fresh(rig, monkeypatch):
    """2026-12-01: circuit4 lap B's stuck retries started on the last bout's heading, 3 min past its last camera fix and
    ~60-80 deg wrong, and walked off the safe floor. A fresh last heading is still used; a stale one stops the run."""
    c, w, lines = rig
    w.hide_heading = False
    loc0 = c.locate

    def locate(frame, near):
        r = loc0(frame, near)
        return {**r, "heading_deg": None} if w.hide_heading else r
    c.locate = locate
    real_aim = _cut_after_aims(c, w, monkeypatch, 8)
    r = c.run_lap("hf")
    assert r["ok"] and not r["done"]
    last = json.loads(C.STATE.read_text())["lineages"]["hf"]["last"]
    assert last["h_age_s"] < C.HEADING_FRESH_S, last         # the markers gave headings all bout
    w.hide_heading = True
    monkeypatch.setattr(c, "_aim", real_aim)
    r2 = c.run_lap("hf")
    assert r2["ok"], (r2, lines[-4:])                          # a fresh last heading: the bout walks on it
    assert any("the last bout's" in l and "past its last camera heading)" in l for l in lines)
    # a bout that ends long after its last camera heading (the markers hidden mid-bout): the next start refuses
    st = json.loads(C.STATE.read_text())
    st["lineages"]["hf"]["open"] = {"kind": "A", "wp_i": 1}
    st["lineages"]["hf"]["last"] = {**st["lineages"]["hf"]["last"], "p": [w.x, w.y], "h_age_s": C.HEADING_FRESH_S + 100.0}
    C.STATE.write_text(json.dumps(st))
    n_exp = w.eid
    r3 = c.run_lap("hf")
    assert not r3["ok"] and "stale" in r3["why"], r3
    assert w.eid == n_exp, "no experiment was started"
    st["lineages"]["hf"]["last"].pop("h_age_s")                # a record from before the age was kept
    C.STATE.write_text(json.dumps(st))
    r4 = c.run_lap("hf")
    assert not r4["ok"] and "stale" in r4["why"], r4
