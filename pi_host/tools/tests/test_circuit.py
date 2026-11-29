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

    def __init__(self, x, y, h_cam, slide=0.08, v=0.9, odom_scale=1.1):
        self.x, self.y = x, y
        self.align = h_cam                 # the camera heading of odometry yaw 0
        self.yaw, self.ox, self.oy = 0.0, 0.0, 0.0
        self.p = {"advance_m": 0.015, "heading_offset": 0.0}
        self.t, self.slide, self.v, self.scale = 0.0, slide, v, odom_scale
        self.running, self.eid, self.done, self.q = False, None, [], 0.0
        self.params, self.aborted = [], None

    def h(self):
        return C.wrap(self.align - math.degrees(self.yaw))

    def step(self, dt):
        if not self.running:
            return
        target = self.p["heading_offset"]
        rate = 0.12 if self.p["advance_m"] == 0.0 else 0.05
        d = C.wrap_rad(target - self.yaw)
        self.yaw += max(-rate * dt, min(rate * dt, d))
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
def rig(tmp_path, monkeypatch):
    monkeypatch.setattr(C, "STATE", tmp_path / "circuit_state.json")
    monkeypatch.setattr(C, "STOP_FLAG", tmp_path / "circuit_stop")
    monkeypatch.setattr(R, "STATE", tmp_path / "nav_state.json")
    (tmp_path / "nav_state.json").write_text(json.dumps({"odom_scale": 1.1}))
    calib = tmp_path / "zone_oh.json"     # a sheet square-on, 10 px per cm, its corner at pixel (500, 300); no obstacles
    calib.write_text(json.dumps({"corners_px": [[500, 300], [1100, 300], [1100, 900], [500, 900]], "sheet_cm": [60.0, 60.0],
                                 "safe_px": [[0, 0], [2000, 0], [2000, 2000], [0, 2000]], "obstacles_px": [], "bg": "bg.png"}))
    w = World(C.GEO["x_cross"], C.GEO["y_top"], 90.0)
    n = {"exp": 0}

    def ask(req, port, timeout_ms=0):
        v = req.get("verb")
        if port == 1:                                           # the tap
            return {"ok": True, "path": "frame.jpg", "age_s": 0.1}
        if v == "run":
            n["exp"] += 1
            w.eid = f"e{n['exp']:02d}"
            w.running, w.aborted = True, None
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
            return {"ok": True, "current": cur, "done": list(w.done)}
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
