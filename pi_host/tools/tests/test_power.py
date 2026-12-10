"""crawl power: the plug drivers and the power manager's policy, against a fake plug, a fake robot and a fake clock.
Run:  .venv/bin/python -m pytest pi_host/tools/tests/test_power.py -q"""
import io
import json
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from crawl import power as P  # noqa: E402
from crawl.plug import FakePlug, PlugError, ShellyGen1, ShellyGen2, make_plug  # noqa: E402


class Clock:
    def __init__(self):
        self.t = 1000.0

    def __call__(self):
        return self.t


def bench_frame(**kw):
    f = {"mode": "bench", "stopped": False, "stop_why": None, "cal_ch": -1, "pose_move_active": False,
         "rescue_active": False, "deadman_ms_left": 0, "low_battery": False, "ina": {"ok": True, "i_a": 0.35}}
    f.update(kw)
    return f


def stopped_dev(i_a=3.0, **kw):
    return bench_frame(mode="dev", stopped=True, stop_why="low battery", deadman_ms_left=None,
                       ina={"ok": True, "i_a": i_a}, **kw)


class FakeRobot:
    """benchd's frame and the mission's status as the watcher sees them; every action logged in `log` (shared with the
    plug's state at the time, so the order of save / flush / shutdown against the plug's off can be asserted)."""

    def __init__(self, clock, plug, frame=None, mission=None):
        self.clock, self.plug = clock, plug
        self.frame, self.mission = frame, mission
        self.silent_since = None              # benchd's frames stop at this time (a hung Pi)
        self.log = []
        self.stand_ok, self.rescue_ok = True, True
        self.after_stand = None               # frame changes once the stand lands
        self.after_rescue = None
        self.pi_up = True
        self.move_ticks = 0

    def observe(self):
        if self.move_ticks > 0:
            self.move_ticks -= 1
            if self.move_ticks == 0 and self.frame is not None:
                self.frame = dict(self.frame, pose_move_active=False, rescue_active=False)
        if self.frame is None:
            return {"frame": None, "frame_age_s": None, "mission": self.mission}
        age = 0.05 if self.silent_since is None else self.clock() - self.silent_since
        return {"frame": self.frame, "frame_age_s": age, "mission": self.mission}

    def can_stand(self, obs):
        return (obs.get("mission") or {}).get("robot") == "open"

    def _move(self, after):
        self.frame = dict(self.frame, pose_move_active=True, **(after or {}))
        self.move_ticks = 6                  # ~3 s of pose move at 0.5 s ticks

    def stand(self, obs):
        self.log.append(("stand", self.plug.is_on))
        if self.stand_ok:
            self._move(self.after_stand)
        return self.stand_ok, "fake stand"

    def rescue(self):
        self.log.append(("rescue", self.plug.is_on))
        if self.rescue_ok:
            self._move(self.after_rescue)
        return self.rescue_ok, "fake limp"

    def save_brain(self, budget_s):
        self.log.append(("save_brain", self.plug.is_on, budget_s))
        return "no brain running"

    def flush(self, timeout_s):
        self.log.append(("flush", self.plug.is_on))
        return True

    def shutdown(self):
        self.log.append(("shutdown", self.plug.is_on))
        return True, "fake poweroff"

    def answers(self):
        return self.pi_up


class Rec:
    def __init__(self):
        self.events = []

    def __call__(self, what, **kw):
        self.events.append((what, kw))
        return {"what": what, **kw}

    def names(self):
        return [w for w, _ in self.events]


def make(tmp_path, frame=None, mission=None, **cfg_over):
    clk = Clock()
    plug = FakePlug(on=True, power_w=4.0, clock=clk)
    robot = FakeRobot(clk, plug, frame=frame, mission=mission)
    cfg = dict(P.DEFAULTS, enabled=True, plug={"kind": "fake"}, robot_host="fake")
    cfg.update(cfg_over)
    rec = Rec()
    pm = P.PowerManager(cfg, plug, robot, rec, P.Store(tmp_path / "state.json"), clock=clk)
    return pm, plug, robot, rec, clk


def run(pm, clk, seconds, dt=0.5):
    t_end = clk.t + seconds
    while clk.t < t_end:
        pm.tick()
        clk.t += dt


# ---- the stuck cut ------------------------------------------------------------------------------------------------------
def test_stuck_cut_never_fires_while_the_robot_runs(tmp_path):
    # A brain driving (dev, not STOPPED) at stall current for half a minute: the run's own guards own that, not this.
    pm, plug, robot, rec, clk = make(tmp_path, frame=bench_frame(mode="dev", stopped=False, deadman_ms_left=None,
                                                                 ina={"ok": True, "i_a": 3.0}))
    run(pm, clk, 30.0)
    assert plug.is_on and "stuck_detected" not in rec.names() and robot.log == []


def test_stuck_cut_fires_only_after_stand_and_rescue_both_failed(tmp_path):
    pm, plug, robot, rec, clk = make(tmp_path, frame=stopped_dev(3.0), mission={"robot": "open"})
    run(pm, clk, 4.5)                                    # under stuck_s: nothing yet
    assert rec.names() == [] and plug.is_on
    run(pm, clk, 40.0)
    names = rec.names()
    assert names[:5] == ["stuck_detected", "stuck_try", "stuck_try_failed", "stuck_try", "stuck_try_failed"]
    assert [e[1]["pose"] for e in rec.events if e[0] == "stuck_try"] == ["stand", "rescue"]
    assert "stuck_cut" in names and not plug.is_on
    # save and flush happened with the plug still on, and before the cut; stand and rescue before them
    assert [c[0] for c in robot.log] == ["stand", "rescue", "save_brain", "flush"]
    assert all(c[1] for c in robot.log)
    assert robot.log[2][2] == pm.cfg["save_budget_s"]
    assert plug.calls[-1] == ("off",)
    assert pm.latch["latch"] == "stuck_cut" and pm.latch["i_a"] == pytest.approx(3.0)
    cut = dict(rec.events)["stuck_cut"]
    assert cut["i_a"] == pytest.approx(3.0) and "rescue" in cut["why"]


def test_a_stand_that_clears_the_current_ends_it_without_rescue_or_cut(tmp_path):
    pm, plug, robot, rec, clk = make(tmp_path, frame=stopped_dev(3.0), mission={"robot": "open"})
    robot.after_stand = {"ina": {"ok": True, "i_a": 0.4}}
    run(pm, clk, 30.0)
    assert plug.is_on and [c[0] for c in robot.log] == ["stand"]
    assert ("stuck_cleared", {"by": "stand", "i_a": pytest.approx(0.4)}) in rec.events
    assert pm.state == "watch" and pm.latch["latch"] == "none"


def test_a_rescue_that_clears_the_current_ends_it_without_a_cut(tmp_path):
    pm, plug, robot, rec, clk = make(tmp_path, frame=stopped_dev(3.0), mission={"robot": "open"})
    robot.after_rescue = {"ina": {"ok": True, "i_a": 0.3}}
    run(pm, clk, 40.0)
    assert plug.is_on and [c[0] for c in robot.log] == ["stand", "rescue"]
    assert rec.events[-1][0] == "stuck_cleared" and rec.events[-1][1]["by"] == "rescue"


def test_with_no_mission_open_the_stand_is_skipped_and_rescue_tried(tmp_path):
    # bench mode after a stow: the stand cannot be recalled from the laptop, the rescue can
    pm, plug, robot, rec, clk = make(tmp_path, frame=bench_frame(ina={"ok": True, "i_a": 2.8}))
    run(pm, clk, 40.0)
    tries = [e[1] for e in rec.events if e[0] == "stuck_try"]
    assert tries[0]["pose"] == "stand" and tries[0]["ok"] is False and "mission" in tries[0]["detail"]
    assert tries[1]["pose"] == "rescue" and tries[1]["ok"] is True
    assert [c[0] for c in robot.log] == ["rescue", "save_brain", "flush"] and not plug.is_on


def test_a_refused_rescue_goes_straight_to_the_cut(tmp_path):
    pm, plug, robot, rec, clk = make(tmp_path, frame=bench_frame(ina={"ok": True, "i_a": 2.8}))
    robot.rescue_ok = False
    run(pm, clk, 10.0)
    assert not plug.is_on and pm.latch["latch"] == "stuck_cut"


def test_a_pose_move_a_calibration_or_a_bench_client_does_not_count_as_stuck(tmp_path):
    pm, plug, robot, rec, clk = make(tmp_path, frame=bench_frame(pose_move_active=True, ina={"ok": True, "i_a": 2.5}))
    run(pm, clk, 20.0)
    robot.frame = bench_frame(cal_ch=7, ina={"ok": True, "i_a": 2.5})
    run(pm, clk, 20.0)
    robot.frame = bench_frame(deadman_ms_left=700, ina={"ok": True, "i_a": 2.5})     # a bench tool stalling on purpose
    run(pm, clk, 20.0)
    assert plug.is_on and "stuck_detected" not in rec.names()


def test_the_robot_resuming_mid_sequence_abandons_it(tmp_path):
    pm, plug, robot, rec, clk = make(tmp_path, frame=stopped_dev(3.0), mission={"robot": "open"})
    run(pm, clk, 6.0)
    assert pm.state == "stuck_stand"
    robot.frame = dict(robot.frame, stopped=False, pose_move_active=False)
    robot.move_ticks = 0
    run(pm, clk, 5.0)
    assert pm.state == "watch" and "stuck_abandoned" in rec.names() and plug.is_on


def test_with_benchd_watchdog_on_the_laptop_is_only_the_backstop(tmp_path):
    f = stopped_dev(3.0, power_watch={"on": True, "state": "rescue"})
    pm, plug, robot, rec, clk = make(tmp_path, frame=f, mission={"robot": "open"})
    run(pm, clk, 30.0)
    assert plug.is_on and robot.log == []                 # benchd is moving the body: hands off
    run(pm, clk, 35.0)
    assert not plug.is_on and pm.latch["latch"] == "stuck_cut"
    assert [c[0] for c in robot.log] == ["save_brain", "flush"]    # cut without moving anything
    assert dict(rec.events)["stuck_detected"]["role"] == "backstop"


def test_a_plug_that_goes_off_during_benchd_sequence_is_latched_as_a_stuck_cut(tmp_path):
    pm, plug, robot, rec, clk = make(tmp_path, frame=stopped_dev(3.0, power_watch={"on": True, "state": "rescue"}))
    run(pm, clk, 2.0)
    plug.is_on = False                                     # benchd called the plug
    run(pm, clk, 2.0)
    assert pm.latch["latch"] == "stuck_cut" and pm.latch["by"] == "benchd"
    assert not pm.request_on("operator")["ok"]


def test_an_unexplained_off_is_latched_external_and_a_mission_may_not_restore_it(tmp_path):
    pm, plug, robot, rec, clk = make(tmp_path, frame=bench_frame())
    run(pm, clk, 2.0)
    plug.is_on = False
    run(pm, clk, 2.0)
    assert pm.latch["latch"] == "external_off" and "plug_off_external" in rec.names()
    assert not pm.request_on("mission")["ok"]
    assert pm.request_on("operator")["ok"] and plug.is_on


def test_a_hung_pi_with_the_plug_reading_stall_watts_is_cut(tmp_path):
    pm, plug, robot, rec, clk = make(tmp_path, frame=bench_frame(), hung_stall_w=15.0)
    run(pm, clk, 2.0)
    robot.silent_since = clk.t
    plug.power_w = 24.0
    run(pm, clk, 14.0)
    assert plug.is_on                                       # not before hung_stale_s (10) + stuck_s (5)
    run(pm, clk, 3.0)
    assert not plug.is_on and pm.latch["latch"] == "stuck_cut"
    assert robot.log == []                                  # nothing asked of a silent Pi


def test_a_hung_pi_is_not_cut_without_a_plug_meter_threshold(tmp_path):
    pm, plug, robot, rec, clk = make(tmp_path, frame=bench_frame())
    robot.silent_since = clk.t
    plug.power_w = 24.0
    run(pm, clk, 60.0)
    assert plug.is_on


def test_a_plug_that_will_not_switch_off_is_retried(tmp_path):
    pm, plug, robot, rec, clk = make(tmp_path, frame=bench_frame(ina={"ok": True, "i_a": 2.8}))
    robot.rescue_ok = False
    plug_off = plug.off
    fails = {"n": 2}

    def flaky_off():
        if fails["n"] > 0:
            fails["n"] -= 1
            raise PlugError("wifi")
        return plug_off()
    plug.off = flaky_off
    run(pm, clk, 8.0)
    assert not plug.is_on and pm.latch["latch"] == "stuck_cut" and "stuck_cut_failed" in rec.names()


# ---- restore after a cut ------------------------------------------------------------------------------------------------
def test_after_a_stuck_cut_restore_is_refused_without_the_operators_go_ahead(tmp_path):
    pm, plug, robot, rec, clk = make(tmp_path, frame=bench_frame(ina={"ok": True, "i_a": 2.8}))
    run(pm, clk, 40.0)
    assert not plug.is_on
    r = pm.request_on("operator")
    assert not r["ok"] and "--operator-ok" in r["error"] and not plug.is_on
    r = pm.request_on("mission")
    assert not r["ok"] and not plug.is_on
    # the latch outlives the watcher
    pm2 = P.PowerManager(pm.cfg, plug, robot, Rec(), P.Store(tmp_path / "state.json"), clock=clk)
    assert pm2.state == "off" and not pm2.request_on("operator")["ok"]
    r = pm2.request_on("operator", operator_ok=True)
    assert r["ok"] and plug.is_on and pm2.latch["latch"] == "none" and pm2.state == "watch"
    assert pm2.record.events[-1][0] == "restore" and pm2.record.events[-1][1]["operator_ok"] is True


def test_a_mission_restores_power_after_an_idle_cut(tmp_path):
    pm, plug, robot, rec, clk = make(tmp_path, frame=bench_frame(), idle_cut_min=1.0)
    run(pm, clk, 61.0)
    robot.pi_up = False
    run(pm, clk, 10.0)
    assert pm.latch["latch"] == "idle_cut" and not plug.is_on
    r = pm.request_on("mission")
    assert r["ok"] and plug.is_on and r["from_latch"] == "idle_cut"


def test_an_operator_off_is_restored_only_by_the_operator(tmp_path):
    pm, plug, robot, rec, clk = make(tmp_path, frame=bench_frame())
    pm.tick()
    assert pm.request_off("operator", why="leaving")["ok"] and not plug.is_on
    assert pm.latch["latch"] == "operator_off" and rec.events[-1][1]["i_a"] == pytest.approx(0.35)
    assert not pm.request_on("mission")["ok"]
    assert pm.request_on("operator")["ok"] and plug.is_on


def test_a_clean_operator_off_shuts_the_pi_down_first(tmp_path):
    pm, plug, robot, rec, clk = make(tmp_path, frame=bench_frame())
    waits = []

    def wait(s):
        waits.append(s)
        clk.t += s
        if len(waits) >= 3:
            robot.pi_up = False
    r = pm.request_off("operator", clean=True, wait=wait)
    assert r["ok"] and not plug.is_on
    assert robot.log[-1] == ("shutdown", True) and waits[-1] == pm.cfg["halt_grace_s"]


# ---- the idle cut -------------------------------------------------------------------------------------------------------
def test_an_idle_cut_shuts_the_pi_down_before_the_plug(tmp_path):
    pm, plug, robot, rec, clk = make(tmp_path, frame=bench_frame(), idle_cut_min=2.0)
    run(pm, clk, 119.0)
    assert robot.log == [] and plug.is_on
    run(pm, clk, 2.0)
    assert [c[0] for c in robot.log] == ["save_brain", "shutdown"] and plug.is_on
    assert pm.state == "idle_shutdown"
    run(pm, clk, 20.0)                                     # the Pi still answers: the plug waits
    assert plug.is_on
    robot.pi_up = False
    run(pm, clk, 3.0)
    assert plug.is_on                                      # halt_grace_s after it stopped answering
    run(pm, clk, 4.0)
    assert not plug.is_on and pm.latch["latch"] == "idle_cut"
    assert rec.names() == ["idle_shutdown", "idle_cut"]
    assert all(c[1] for c in robot.log)                    # every step ran with the power still on


def test_no_idle_cut_while_a_session_holds_the_robot_or_a_client_does(tmp_path):
    pm, plug, robot, rec, clk = make(tmp_path, frame=bench_frame(), mission={"robot": "open"}, idle_cut_min=1.0)
    run(pm, clk, 120.0)
    robot.mission = None
    robot.frame = bench_frame(mode="dev", stopped=True, deadman_ms_left=None)
    run(pm, clk, 120.0)
    robot.frame = bench_frame(deadman_ms_left=640)
    run(pm, clk, 120.0)
    assert robot.log == [] and plug.is_on
    robot.mission = {"robot": "stowed"}
    robot.frame = bench_frame()
    run(pm, clk, 61.0)
    assert [c[0] for c in robot.log] == ["save_brain", "shutdown"]


def test_an_idle_cut_whose_pi_never_stops_answering_leaves_the_plug_on(tmp_path):
    pm, plug, robot, rec, clk = make(tmp_path, frame=bench_frame(), idle_cut_min=1.0)
    run(pm, clk, 61.0 + 95.0)
    assert plug.is_on and "idle_cut_abandoned" in rec.names() and pm.state == "watch"


def test_idle_cut_off_by_default(tmp_path):
    pm, plug, robot, rec, clk = make(tmp_path, frame=bench_frame())
    run(pm, clk, 3600.0, dt=5.0)
    assert plug.is_on and robot.log == []


# ---- the dead-man -------------------------------------------------------------------------------------------------------
def test_the_deadman_is_rearmed_while_the_watcher_runs_and_fires_when_it_stops(tmp_path):
    pm, plug, robot, rec, clk = make(tmp_path, frame=bench_frame(), deadman_s=300.0, deadman_rearm_s=60.0)
    run(pm, clk, 1000.0, dt=1.0)                           # far past 300 s: re-arms keep it on
    arms = [c for c in plug.calls if c[0] == "arm_deadman"]
    assert plug.is_on and len(arms) == pytest.approx(1000 / 60, abs=1.5)
    assert ("timer_fired",) not in plug.calls
    assert plug.timer_until - clk.t >= 300.0 - 60.0 - 1.0  # the last re-arm is at most one period old
    clk.t = plug.timer_until - 1.0                         # the laptop gone: on until the plug's own timer runs out
    assert plug.state()["on"]
    clk.t += 2.0
    assert not plug.state()["on"] and ("timer_fired",) in plug.calls


def test_a_clean_watcher_exit_clears_the_deadman(tmp_path):
    pm, plug, robot, rec, clk = make(tmp_path, frame=bench_frame(), deadman_s=300.0)
    run(pm, clk, 5.0)
    pm.shutdown_watcher()
    clk.t += 1000.0
    assert plug.state()["on"] and ("disarm_deadman",) in plug.calls


def test_the_deadman_rearm_never_turns_an_off_plug_on(tmp_path):
    pm, plug, robot, rec, clk = make(tmp_path, frame=bench_frame(), deadman_s=300.0, deadman_rearm_s=60.0)
    run(pm, clk, 5.0)
    plug.is_on = False
    pm.next_rearm = clk.t                                  # a re-arm due on the very tick that finds it off
    assert plug.arm_deadman(300.0) is False and not plug.is_on
    run(pm, clk, 120.0)
    assert not plug.is_on and pm.latch["latch"] == "external_off"
    assert not any(c[0] == "on" for c in plug.calls)


def test_no_deadman_unless_configured(tmp_path):
    pm, plug, robot, rec, clk = make(tmp_path, frame=bench_frame())
    run(pm, clk, 600.0, dt=5.0)
    assert not any(c[0] == "arm_deadman" for c in plug.calls)


# ---- the record ---------------------------------------------------------------------------------------------------------
def test_events_go_to_the_running_mission_through_its_verb(tmp_path):
    asked = []

    def ask(req):
        asked.append(req)
        return {"ok": True, "dir": "/m"}
    r = P.Recorder(tmp_path / "power", tmp_path, ask, echo=lambda s: None)
    r("stuck_cut", i_a=2.9, why="test")
    assert asked[0]["verb"] == "power_event" and asked[0]["event"]["what"] == "stuck_cut"
    line = json.loads((tmp_path / "power" / "power.jsonl").read_text())
    assert line["i_a"] == 2.9 and line["mission_dir"] == "/m"


def test_with_no_mission_running_events_go_to_the_latest_mission_record(tmp_path):
    old, new = tmp_path / "mission_20261201_1", tmp_path / "mission_20261202_1"
    for d in (old, new):
        d.mkdir()
        (d / "mission.jsonl").write_text("")
    import os
    os.utime(old / "mission.jsonl", (1, 1))
    r = P.Recorder(tmp_path / "power", tmp_path, lambda req: None, echo=lambda s: None)
    r("idle_cut", pi_gone_after_s=12.0)
    assert json.loads((new / "mission.jsonl").read_text())["what"] == "idle_cut"
    assert (old / "mission.jsonl").read_text() == ""


def test_the_mission_keeps_power_events_in_its_record(tmp_path):
    from crawl.mission import Mission
    m = Mission("fake", tmp_path, port=0)
    rep = m.handle({"verb": "power_event", "event": {"ev": "power", "what": "restore", "by": "mission"}})
    m.log.close()
    assert rep["ok"] and rep["dir"] == str(m.dir)
    assert json.loads((m.dir / "mission.jsonl").read_text())["what"] == "restore"


# ---- off by default -----------------------------------------------------------------------------------------------------
def test_unconfigured_means_untouched(tmp_path):
    cfg = P.load_config(tmp_path / "absent.json")
    assert not P.configured(cfg)
    assert P.mission_gate(cfg=cfg) == (True, "power manager not configured")
    (tmp_path / "half.json").write_text(json.dumps({"enabled": True}))       # no plug: still off
    assert not P.configured(P.load_config(tmp_path / "half.json"))
    (tmp_path / "bad.json").write_text(json.dumps({"enabled": True, "plug": {"kind": "fake"}, "stuk_a": 2}))
    with pytest.raises(ValueError):
        P.load_config(tmp_path / "bad.json")


# ---- the drivers --------------------------------------------------------------------------------------------------------
class Opener:
    def __init__(self, replies):
        self.replies, self.urls = replies, []

    def __call__(self, url, timeout):
        self.urls.append(url)
        for k, v in self.replies.items():
            if k in url:
                body = v(url) if callable(v) else v
                return io.BytesIO(json.dumps(body).encode())
        raise OSError("no route")


def test_shelly2_urls_and_the_deadman_guard():
    on = {"v": True}

    def set_(url):
        was = on["v"]
        on["v"] = "on=true" in url
        return {"was_on": was}
    op = Opener({"Switch.GetStatus": lambda u: {"output": on["v"], "apower": 3.5}, "Switch.Set": set_})
    p = ShellyGen2("10.0.0.42", opener=op)
    assert p.state() == {"on": True, "power_w": 3.5, "timer_s": None}
    assert p.arm_deadman(600) is True
    assert op.urls[-1] == "http://10.0.0.42/rpc/Switch.Set?id=0&on=true&toggle_after=600.0"
    p.off()
    assert op.urls[-1] == "http://10.0.0.42/rpc/Switch.Set?id=0&on=false" and on["v"] is False
    n = len(op.urls)
    assert p.arm_deadman(600) is False                     # it was off: switched straight back off
    assert op.urls[n:] == ["http://10.0.0.42/rpc/Switch.Set?id=0&on=true&toggle_after=600.0",
                           "http://10.0.0.42/rpc/Switch.Set?id=0&on=false"] and on["v"] is False


def test_shelly1_never_arms_an_off_plug():
    op = Opener({"/meter/0": {"power": 2.0}, "turn=": {"ison": True}, "/relay/0": {"ison": False}})
    p = ShellyGen1("10.0.0.43", opener=op)
    assert p.state()["on"] is False
    assert p.arm_deadman(300) is False and not any("turn=on" in u for u in op.urls)


def test_a_plug_off_the_lan_raises_plugerror():
    p = ShellyGen2("10.0.0.44", opener=Opener({}))
    with pytest.raises(PlugError):
        p.state()
    with pytest.raises(ValueError):
        make_plug({"kind": "shelly2", "host": "http://10.0.0.44/"})
    with pytest.raises(ValueError):
        make_plug({"kind": "tapo", "host": "10.0.0.44"})
