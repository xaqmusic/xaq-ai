"""Tests for exp_session -- the robot side of the harness's missions (plan §10).

Run:  .venv/bin/python -m pytest pi_host/tools/tests/test_exp_session.py -q
A fake robot (test_dash_run's, with a current and the stepper's engage) records every call, so the envelope is
checked by what reaches the robot: the order of the start, the end action, and what makes a run end.
"""
import sys
import threading
import time
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(Path(__file__).resolve().parent))
import dash_run  # noqa: E402
import exp_session  # noqa: E402
from crawl.spec import SpecError, normalise  # noqa: E402
from test_dash_run import FakeProc, FakeRobot, cfg  # noqa: E402


class Robot(FakeRobot):
    def __init__(self, tmp, **kw):
        super().__init__(tmp, **kw)
        self.i_a = 0.3
        self.engage = 1.0
        self.recall_i = None            # a current to report while a recall moves (the move guard's test)
        self.heading = None             # the stepper's [target offset, yaw, reference] once a turn target is set
        self.odom = None                # the stepper's [x, y] odometry
        self.i_after = {}               # pose name -> the current the body holds once that pose is recalled

    def handle(self, sock, verb, kw):
        if verb == "pose.recall":
            self.log(f"recall {kw.get('name')}")
            if kw.get("name") in self.i_after:           # the current a pose leaves the body holding
                self.i_a = self.i_after[kw["name"]]
        r = super().handle(sock, verb, kw)
        if verb == "status" and isinstance(r, dict):
            jam = self.recall_i is not None and self.mode == "dev" and r.get("pose_move_active")
            r["ina"] = {"ok": True, "i_a": self.recall_i if jam else self.i_a, "v": 7.6}
            if jam:
                self.pose_ticks = max(self.pose_ticks, 2)        # a jammed recall keeps moving until frozen
        if sock == "ctl" and verb == "stop":
            self.pose_ticks = 0
        return r

    def brain_call(self, verb, port=7400, **kw):
        self.log(f"brain {verb} {kw.get('id')}.{kw.get('key')}={kw.get('value')}")
        if verb == "set_param":
            return {"status": "ok"}
        if verb == "module_diag" and kw.get("id") == "pose_sequencer":
            d = {"engage": self.engage}
            if self.heading is not None:
                d["heading"] = list(self.heading)
            if self.odom is not None:
                d["odom"] = list(self.odom)
            return {"status": "ok", "diag": d}
        return {"status": "error"}

    def spawn_host(self, cfg, log_path, extra=(), die_with_parent=False):
        self.log("spawn" if die_with_parent else "spawn WITHOUT die_with_parent")
        return FakeProc(Path(log_path))


def session(tmp_path, monkeypatch, **kw):
    monkeypatch.setattr(dash_run, "LOG_DIR", tmp_path)
    monkeypatch.setattr(exp_session, "END_FILE", tmp_path / "crawl_end_run")
    robot = Robot(tmp_path, **kw)
    events = []
    c = cfg()
    s = exp_session.Session(robot, lambda d: events.append(d) or True, {c.file: c}.get, max_s=60.0,
                            ready_extra_s=0.0, poll_s=0.01)
    return robot, s, events, c


def drive(s, until, t=8.0, alive=True):
    """The main loop: renew the lease (unless told not to) and tick until `until()` or t seconds."""
    t_end = time.time() + t
    while time.time() < t_end:
        if alive:
            s.handle({"op": "alive"})
        s.tick()
        if until():
            return True
        time.sleep(0.01)
    return False


def ended(events):
    return next((e for e in events if e["ev"] == "exp_end"), None)


def test_spec_caps_and_defaults():
    sp = normalise({"config": "x.json"})
    assert sp["walker"] == "stepper" and sp["duration_s"] == 30 and sp["end"] == "stand"
    assert ["pose_sequencer", "engage", 1.0] in sp["params"] and ["pose_sequencer", "engage_follow", 0.0] in sp["params"]
    assert ["pose_sequencer", "engage_min_tick", 0.0] in sp["params"]
    for k, v in (("engage_stance", 1.0), ("engage_ramp_ticks", 1.0), ("engage_min_contacts", 0.0)):
        assert ["pose_sequencer", k, v] in sp["params"]
    for bad in ({"config": "x.json", "duration_s": 601}, {"config": "x.json", "hypothesis": "h"},
                {"config": "x.json", "schedule": [[5, "pose_sequencer", "engage", 0]]},
                {"config": "x.json", "params": [["pose_sequencer", "engage", 0.0]]}, {"config": "x"}):
        with pytest.raises(SpecError):
            normalise(bad)
    assert normalise({"config": "x.json", "duration_s": 20}, max_s=30)["duration_s"] == 20
    with pytest.raises(SpecError):
        normalise({"config": "x.json", "duration_s": 40}, max_s=30)


def test_a_run_opens_sets_the_stepper_before_resume_and_ends_at_the_deadline_in_stand(tmp_path, monkeypatch):
    robot, s, events, c = session(tmp_path, monkeypatch)
    s.handle({"op": "run", "spec": {"config": c.file, "duration_s": 1.0,
                                    "schedule": [[0.5, "pose_sequencer", "tempo", 2.0]]}})
    assert drive(s, lambda: ended(events) is not None)
    e = ended(events)
    assert e["why"] == "deadline" and e["end"] == "stand" and e["stand_landed"] is True
    assert 0.9 <= (e["t_stop_ms"] - e["t_resume_ms"]) / 1000.0 <= 1.5
    calls = robot.calls
    i_dev, i_spawn = calls.index("mode.set=dev"), calls.index("spawn")
    i_eng = calls.index("brain set_param pose_sequencer.engage=1.0")
    i_res = calls.index("resume")
    assert calls.index("pose.set") < i_dev < i_spawn < i_eng < i_res
    assert calls[:i_dev].count("pose.set") == 2       # the fold (rescue), then the start pose (operator, 2026-11-24)
    i_tempo = calls.index("brain set_param pose_sequencer.tempo=2.0")
    i_stop = calls.index("stop", i_res)
    assert i_res < i_tempo < i_stop < calls.index("pose.recall", i_stop)
    assert "limp" not in calls and s.state == "open" and robot.mode == "dev"
    assert e["schedule"] and e["schedule"][0][-1] is True
    # a second run reuses the open session: no second preflight move, no second mode change
    n_dev = calls.count("mode.set=dev")
    s.handle({"op": "run", "spec": {"config": c.file, "duration_s": 1.0}})
    assert drive(s, lambda: len([x for x in events if x["ev"] == "exp_end"]) == 2)
    assert robot.calls.count("mode.set=dev") == n_dev and robot.calls.count("spawn") == 2


def test_the_lease_freezes_a_run_when_the_laptop_goes_quiet(tmp_path, monkeypatch):
    robot, s, events, c = session(tmp_path, monkeypatch)
    s.handle({"op": "run", "spec": {"config": c.file, "duration_s": 30.0}})
    assert drive(s, lambda: s.state == "running")
    assert drive(s, lambda: ended(events) is not None, alive=False, t=7.0)
    assert ended(events)["why"].startswith("lease")


def test_the_stepper_letting_go_of_the_legs_ends_the_run(tmp_path, monkeypatch):
    robot, s, events, c = session(tmp_path, monkeypatch)
    s.handle({"op": "run", "spec": {"config": c.file, "duration_s": 30.0}})
    assert drive(s, lambda: s.state == "running")
    assert drive(s, lambda: any("has the legs" in (e.get("text") or "") for e in events), t=2.0)
    robot.engage = 0.4
    assert drive(s, lambda: ended(events) is not None, t=4.0)
    assert ended(events)["why"].startswith("engage_drop")


def test_a_stepper_that_never_takes_the_legs_ends_the_run(tmp_path, monkeypatch):
    """The first robot run (2026-11-24): on a box, toes in the air, the stepper stayed idle; it is given its take
    window, not judged at once, and the run ends with the reason."""
    monkeypatch.setattr(exp_session, "ENGAGE_TAKE_S", 0.6)
    robot, s, events, c = session(tmp_path, monkeypatch)
    robot.engage = 0.0
    s.handle({"op": "run", "spec": {"config": c.file, "duration_s": 30.0}})
    assert drive(s, lambda: s.state == "running")
    t_run = time.time()
    assert drive(s, lambda: ended(events) is not None, t=4.0)
    assert time.time() - t_run >= 0.5
    assert ended(events)["why"].startswith("engage_timeout")


def test_a_slow_take_inside_the_window_is_not_a_drop(tmp_path, monkeypatch):
    monkeypatch.setattr(exp_session, "ENGAGE_TAKE_S", 2.0)
    robot, s, events, c = session(tmp_path, monkeypatch)
    robot.engage = 0.0
    s.handle({"op": "run", "spec": {"config": c.file, "duration_s": 1.5}})
    assert drive(s, lambda: s.state == "running")
    time.sleep(0.3)
    robot.engage = 1.0                      # the ramp finishes inside the window
    assert drive(s, lambda: ended(events) is not None, t=6.0)
    assert ended(events)["why"] == "deadline"


def test_a_stop_from_outside_ends_the_run_and_does_not_move_the_robot(tmp_path, monkeypatch):
    robot, s, events, c = session(tmp_path, monkeypatch)
    s.handle({"op": "run", "spec": {"config": c.file, "duration_s": 30.0}})
    assert drive(s, lambda: s.state == "running")
    n = len(robot.calls)
    robot.stopped, robot.stop_why = True, "operator SPACE"
    assert drive(s, lambda: ended(events) is not None, t=4.0)
    e = ended(events)
    assert e["external_stop"] and e["end"] == "frozen" and "pose.recall" not in robot.calls[n:]


def test_tilt_and_current_end_the_run(tmp_path, monkeypatch):
    robot, s, events, c = session(tmp_path, monkeypatch)
    s.handle({"op": "run", "spec": {"config": c.file, "duration_s": 30.0, "i_stop_a": 2.0, "i_stop_s": 0.2}})
    assert drive(s, lambda: s.state == "running")
    robot.i_a = 2.5
    assert drive(s, lambda: ended(events) is not None, t=4.0)
    assert ended(events)["why"].startswith("current")
    robot.i_a = 0.3
    events.clear()
    s.handle({"op": "run", "spec": {"config": c.file, "duration_s": 30.0, "tilt_deg": 30}})
    assert drive(s, lambda: s.state == "running")
    robot.up_y = 0.8                                     # 37 degrees
    assert drive(s, lambda: ended(events) is not None, t=4.0)
    assert ended(events)["why"].startswith("tilt")


def test_the_move_guard_freezes_a_jammed_recall(tmp_path, monkeypatch):
    robot, s, events, c = session(tmp_path, monkeypatch)
    s.handle({"op": "run", "spec": {"config": c.file, "duration_s": 1.0}})
    robot.recall_i = 2.0
    assert drive(s, lambda: ended(events) is not None)
    e = ended(events)
    assert e["stand_landed"] is False and any(x["ev"] == "move_guard" for x in events)


def test_the_operator_end_file_and_the_abort_op(tmp_path, monkeypatch):
    robot, s, events, c = session(tmp_path, monkeypatch)
    s.handle({"op": "run", "spec": {"config": c.file, "duration_s": 30.0}})
    assert drive(s, lambda: s.state == "running")
    (tmp_path / "crawl_end_run").write_text("")
    assert drive(s, lambda: ended(events) is not None, t=4.0)
    assert ended(events)["why"] == "operator end file"
    events.clear()
    s.handle({"op": "run", "spec": {"config": c.file, "duration_s": 30.0}})
    assert drive(s, lambda: s.state == "running")
    s.handle({"op": "abort", "why": "watcher cmd_frozen"})
    assert drive(s, lambda: ended(events) is not None, t=4.0)
    assert ended(events)["why"] == "watcher cmd_frozen"


def test_a_lost_link_ends_the_run_then_stows(tmp_path, monkeypatch):
    robot, s, events, c = session(tmp_path, monkeypatch)
    s.handle({"op": "run", "spec": {"config": c.file, "duration_s": 30.0}})
    assert drive(s, lambda: s.state == "running")
    s.link_lost = True
    assert drive(s, lambda: s.state == "stowed", alive=False, t=6.0)
    assert ended(events)["why"] == "link lost"
    tail = robot.calls[robot.calls.index("pose.recall"):]
    assert "mode.set=bench" in tail and "limp" in tail and "systemctl start ogma-host" in tail


def test_requests_refused_while_busy_and_bad_specs_reported(tmp_path, monkeypatch):
    robot, s, events, c = session(tmp_path, monkeypatch)
    s.handle({"op": "run", "spec": {"config": "nope.json"}})
    assert events[-1]["ev"] == "error" and "allowlist" in events[-1]["error"]
    s.handle({"op": "run", "spec": {"config": c.file, "duration_s": 99}})
    assert events[-1]["ev"] == "error" and "duration_s" in events[-1]["error"]
    s.handle({"op": "run", "spec": {"config": c.file, "duration_s": 30.0}})
    assert drive(s, lambda: s.state == "running")
    s.handle({"op": "stand"})
    assert events[-1]["ev"] == "error" and "busy" in events[-1]["error"]
    s.handle({"op": "abort"})
    assert drive(s, lambda: ended(events) is not None and not s.busy(), t=4.0)


def test_until_heading_spec():
    sp = normalise({"config": "x.json", "until": {"heading_deg": 8}})
    assert sp["until"] == {"heading_deg": 8.0, "hold_s": 1.5}
    assert normalise({"config": "x.json"})["until"] is None
    assert normalise({"config": "x.json", "until": {"odom_m": 0.6}})["until"] == {"odom_m": 0.6}
    for bad in ({"config": "x.json", "until": {"hold_s": 1}}, {"config": "x.json", "until": {"heading_deg": 0.1}},
                {"config": "x.json", "until": {"odom_m": 0}}, {"config": "x.json", "until": {}},
                {"config": "x.json", "until": {"heading_deg": 8, "xy": 1}},
                {"config": "x.json", "walker": "rhythm", "until": {"heading_deg": 8}}):
        with pytest.raises(SpecError):
            normalise(bad)


def test_a_turn_ends_when_the_heading_has_arrived_and_held(tmp_path, monkeypatch):
    import math
    robot, s, events, c = session(tmp_path, monkeypatch)
    robot.heading = [math.pi, 0.0, 0.0]                        # target 180 deg, the body still facing its reference
    s.handle({"op": "run", "spec": {"config": c.file, "duration_s": 30.0, "until": {"heading_deg": 8, "hold_s": 0.3},
                                    "params": [["pose_sequencer", "heading_offset", math.pi]]}})
    assert drive(s, lambda: s.state == "running")
    assert not drive(s, lambda: ended(events) is not None, t=0.8)  # far from the target: no end
    robot.heading = [math.pi, -3.05, 0.0]                      # 5 deg short, across the wrap
    assert drive(s, lambda: ended(events) is not None, t=3.0)
    e = ended(events)
    assert e["why"].startswith("arrived: heading") and e["end"] == "stand" and abs(e["heading_err_deg"]) < 8


def test_a_turn_that_leaves_the_band_restarts_its_hold(tmp_path, monkeypatch):
    import math
    robot, s, events, c = session(tmp_path, monkeypatch)
    robot.heading = [math.pi / 2, math.pi / 2 - 0.05, 0.0]    # inside the band ...
    s.handle({"op": "run", "spec": {"config": c.file, "duration_s": 30.0, "until": {"heading_deg": 5, "hold_s": 1.0}}})
    assert drive(s, lambda: s.state == "running")
    for _ in range(4):                                         # ... but swinging out every 0.3 s: never held 1 s
        drive(s, lambda: False, t=0.3)
        robot.heading = [math.pi / 2, 0.0 if robot.heading[1] > 1.0 else math.pi / 2 - 0.05, 0.0]
    assert ended(events) is None


def test_a_leg_ends_when_its_odometry_has_gone_far_enough(tmp_path, monkeypatch):
    robot, s, events, c = session(tmp_path, monkeypatch)
    robot.odom = [0.30, 0.10]                                  # where the fresh brain's odometry begins (any anchor)
    s.handle({"op": "run", "spec": {"config": c.file, "duration_s": 30.0, "until": {"odom_m": 0.5}}})
    assert drive(s, lambda: any("has the legs" in (e.get("text") or "") for e in events), t=3.0)
    robot.odom = [0.60, 0.10]                                  # 0.30 m: not yet
    assert not drive(s, lambda: ended(events) is not None, t=0.6)
    robot.odom = [0.72, 0.42]                                  # past 0.50 m from the start
    assert drive(s, lambda: ended(events) is not None, t=3.0)
    e = ended(events)
    assert e["why"].startswith("arrived: odometry") and e["odom_m"] >= 0.5 and e["end"] == "stand"


class BrainRobot(Robot):
    """The fake robot with ogma_host's instance_snapshot verb, and the host flags of every spawn."""
    def __init__(self, tmp, **kw):
        super().__init__(tmp, **kw)
        self.spawn_flags = []
        self.saves = []

    def brain_call(self, verb, port=7400, **kw):
        if verb == "instance_snapshot":
            Path(kw["path"]).write_text('{"format": "ogma_brain_snapshot"}')
            self.saves.append((kw["path"], kw.get("meta"), kw.get("timeout")))
            return {"status": "ok", "bytes": 33, "tick": 100 * len(self.saves), "lock_ms": 4.0}
        return super().brain_call(verb, port, **kw)

    def spawn_host(self, cfg, log_path, extra=(), die_with_parent=False):
        self.spawn_flags.append(list(extra))
        return super().spawn_host(cfg, log_path, extra, die_with_parent)


def brain_session(tmp_path, monkeypatch):
    monkeypatch.setattr(dash_run, "LOG_DIR", tmp_path)
    monkeypatch.setattr(exp_session, "END_FILE", tmp_path / "crawl_end_run")
    robot = BrainRobot(tmp_path)
    events = []
    c = cfg()
    s = exp_session.Session(robot, lambda d: events.append(d) or True, {c.file: c}.get, max_s=60.0,
                            ready_extra_s=0.0, poll_s=0.01)
    return robot, s, events, c


def test_brain_spec_fields():
    sp = normalise({"config": "x.json"})
    assert sp["brain"] == "fresh" and sp["save_every_s"] == 0 and sp["brain_mode"] == "learned"
    sp = normalise({"config": "x.json", "brain": "carry:lap-1", "save_every_s": 60})
    assert sp["brain"] == "carry:lap-1" and sp["brain_drop"] == ["terrain_memory", "touch_memory", "prox_memory"]
    for bad in ({"config": "x.json", "brain": "carry:"}, {"config": "x.json", "brain": "carry:a/b"},
                {"config": "x.json", "brain": "keep"}, {"config": "x.json", "save_every_s": 30},
                {"config": "x.json", "brain": "carry:a", "brain_mode": "half"}):
        with pytest.raises(SpecError):
            normalise(bad)


def test_a_fresh_run_neither_loads_nor_saves_a_brain(tmp_path, monkeypatch):
    robot, s, events, c = brain_session(tmp_path, monkeypatch)
    s.handle({"op": "run", "spec": {"config": c.file, "duration_s": 1.0}})
    assert drive(s, lambda: ended(events) is not None)
    assert robot.spawn_flags == [list(c.host_flags)] and robot.saves == []
    assert ended(events)["brain"]["mode"] == "fresh"


def test_a_lineage_is_founded_saved_at_the_end_and_resumed_by_the_next_run(tmp_path, monkeypatch):
    robot, s, events, c = brain_session(tmp_path, monkeypatch)
    spec = {"config": c.file, "duration_s": 1.0, "brain": "carry:lap"}
    s.handle({"op": "run", "spec": spec})
    assert drive(s, lambda: ended(events) is not None)
    d = tmp_path / "brains" / "lap"
    assert "--restore" not in robot.spawn_flags[0]               # the first run founds the lineage with a newborn
    assert len(robot.saves) == 1 and robot.saves[0][1]["why"] == "end" and robot.saves[0][2] >= 10
    first = (d / "latest").read_text().strip()
    assert (d / first).exists() and ended(events)["brain"]["saves"][0]["ok"] is True
    s.handle({"op": "run", "spec": spec})
    assert drive(s, lambda: len([x for x in events if x["ev"] == "exp_end"]) == 2)
    f = robot.spawn_flags[1]
    assert f[f.index("--restore") + 1] == str(d / first) and f[f.index("--restore-mode") + 1] == "learned"
    assert "--restore-drop" not in f or all(m in ("terrain_memory", "touch_memory", "prox_memory")
                                            for m in f[f.index("--restore-drop") + 1].split(","))
    assert len(robot.saves) == 2 and (d / "latest").read_text().strip() != first


def test_interval_saves_during_a_carried_run(tmp_path, monkeypatch):
    robot, s, events, c = brain_session(tmp_path, monkeypatch)
    s.handle({"op": "run", "spec": {"config": c.file, "duration_s": 1.5, "brain": "carry:iv", "save_every_s": 0.4}})
    assert drive(s, lambda: ended(events) is not None)
    whys = [m["why"] for _, m, _ in robot.saves]
    assert whys.count("interval") >= 2 and whys[-1] == "end"


def test_live_params_steer_a_running_stepper_and_nav_reports_flow(tmp_path, monkeypatch):
    """The circuit driver (2026-11-29): one long run steered by live parameters, not a new brain per leg."""
    robot, s, events, c = session(tmp_path, monkeypatch)
    s.handle({"op": "param", "module": "pose_sequencer", "key": "heading_offset", "value": 0.5})
    assert events[-1]["ev"] == "error" and "only during a run" in events[-1]["error"]   # between runs: refused
    robot.odom = [0.1, 0.0]
    robot.heading = [0.0, 0.2, 0.0]
    s.handle({"op": "run", "spec": {"config": c.file, "duration_s": 30.0}})
    assert drive(s, lambda: s.state == "running")
    s.handle({"op": "param", "module": "pose_sequencer", "key": "heading_offset", "value": 0.5, "tag": "wp1"})
    s.handle({"op": "param", "module": "pose_sequencer", "key": "engage", "value": 0.0})
    s.handle({"op": "param", "module": "pose_sequencer", "key": "advance_m", "value": float("nan")})
    assert drive(s, lambda: any(e["ev"] == "param" for e in events), t=3.0)
    p = next(e for e in events if e["ev"] == "param")
    assert p["ok"] is True and p["key"] == "heading_offset" and p["value"] == 0.5 and p["tag"] == "wp1"
    assert "brain set_param pose_sequencer.heading_offset=0.5" in robot.calls
    assert "brain set_param pose_sequencer.engage=0.0" not in robot.calls      # the legs are never handed over live
    errs = [e["error"] for e in events if e["ev"] == "error"]
    assert any("hand the legs over" in x for x in errs) and any("finite" in x for x in errs)
    assert drive(s, lambda: len([e for e in events if e["ev"] == "nav"]) >= 3, t=3.0)
    nv = [e for e in events if e["ev"] == "nav"][-1]
    assert nv["odom"] == [0.1, 0.0] and nv["heading"] == [0.0, 0.2, 0.0] and nv["charge_As"] > 0.0
    s.handle({"op": "abort", "why": "bout done"})
    assert drive(s, lambda: ended(events) is not None, t=4.0)
    e = ended(events)
    assert e["live"][0][1:] == ["pose_sequencer", "heading_offset", 0.5, True] and e["charge_As"] > 0.0


def _brownout_run(tmp_path, monkeypatch, i_frozen, i_after):
    robot, s, events, c = session(tmp_path, monkeypatch)
    robot.i_after = i_after
    s.handle({"op": "run", "spec": {"config": c.file, "duration_s": 30.0}})
    assert drive(s, lambda: s.state == "running")
    robot.i_a = i_frozen
    robot.hat_resets += 1                                       # a brownout: benchd counts a HAT reset
    assert drive(s, lambda: ended(events) is not None, t=8.0)
    return robot, s, events, c, ended(events)


def test_a_brownout_holding_normal_current_stays_frozen(tmp_path, monkeypatch):
    robot, s, events, c, e = _brownout_run(tmp_path, monkeypatch, 0.4, {})
    assert e["why"] == "hat_reset" and e["end"] == "frozen" and e["brownout"]["action"] == "frozen"
    assert not any(x.startswith("recall") for x in robot.calls[robot.calls.index("resume"):])   # nothing moved


def test_a_brownout_holding_too_much_stands_and_stops_there_once_the_current_is_normal(tmp_path, monkeypatch):
    robot, s, events, c, e = _brownout_run(tmp_path, monkeypatch, 0.9, {"stand": 0.4})
    assert e["end"] == "stand" and e["brownout"]["action"] == "stand" and e["brownout"]["i_stand"] <= 0.6
    tail = robot.calls[robot.calls.index("resume"):]
    assert "recall stand" in tail and "recall rescue" not in tail and not s.needs_stand


def test_a_brownout_still_drawing_after_the_stand_folds_to_rescue_and_the_next_run_stands_first(tmp_path, monkeypatch):
    robot, s, events, c, e = _brownout_run(tmp_path, monkeypatch, 0.9, {"stand": 0.85, "rescue": 0.2})
    assert e["end"] == "frozen" and e["brownout"]["action"] == "rescue" and s.needs_stand
    tail = robot.calls[robot.calls.index("resume"):]
    assert tail.index("recall stand") < tail.index("recall rescue")
    events.clear()
    robot.i_a = 0.3
    robot.i_after = {}
    n0 = len(robot.calls)
    s.handle({"op": "run", "spec": {"config": c.file, "duration_s": 1.0}})
    assert drive(s, lambda: ended(events) is not None, t=8.0)
    nxt = robot.calls[n0:]
    assert nxt.index("recall stand") < nxt.index("spawn") and not s.needs_stand
