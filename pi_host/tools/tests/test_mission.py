"""crawl mission end to end: the laptop side over a pipe to the real exp_session loop with a fake robot, and a fake
tap.  Run:  .venv/bin/python -m pytest pi_host/tools/tests/test_mission.py -q"""
import json
import shutil
import sys
import threading
import time
from pathlib import Path

import zmq

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(Path(__file__).resolve().parent))
from crawl.mission import Mission, watch_proof  # noqa: E402
from test_crawl import _free_ports  # noqa: E402
from test_dash_run import cfg  # noqa: E402

HERE = Path(__file__).resolve().parent


class FakeTap(threading.Thread):
    """status / mark / events / cam, as the tap answers them; `inject` adds an alert once the brain has the legs."""

    def __init__(self, port, tmp):
        super().__init__(daemon=True)
        self.port, self.tmp, self.events, self.run_flag, self.inject = port, tmp, [], True, None
        self.echo = True

    def run(self):
        s = zmq.Context.instance().socket(zmq.REP)
        s.setsockopt(zmq.RCVTIMEO, 200)
        s.bind(f"tcp://127.0.0.1:{self.port}")
        while self.run_flag:
            try:
                req = json.loads(s.recv())
            except zmq.Again:
                continue
            v = req.get("verb")
            if v == "status":
                rep = {"ok": True, "dir": str(self.tmp), "age_s": {"state": 0.05}}
            elif v == "mark":
                if self.echo:
                    self.events.append({"t_ms": time.monotonic() * 1000, "name": "mark", "level": "context",
                                        "src": "tap", "values": {"text": req["text"]}, "line": "mark"})
                rep = {"ok": True}
            elif v == "events":
                if self.inject and req.get("since_ms") is not None:
                    self.events.append({"t_ms": time.monotonic() * 1000 + 1, "name": self.inject, "level": "alert",
                                        "src": "state", "values": {}, "line": f"t=... {self.inject}"})
                    self.inject = None
                since = req.get("since_ms")
                rep = {"ok": True, "events": [e for e in self.events if since is None or e["t_ms"] > since]}
            else:
                rep = {"ok": False, "error": "no video"}
            s.send(json.dumps(rep).encode())
        s.close()


def setup(tmp_path):
    mport, tport = _free_ports(2)
    tap = FakeTap(tport, tmp_path / "tap")
    (tmp_path / "tap").mkdir()
    tap.start()
    robot_tmp = tmp_path / "robot"
    robot_tmp.mkdir()
    m = Mission("fake", tmp_path / "out", port=mport, tap_port=tport,
                remote_cmd=[sys.executable, str(HERE / "fake_exp_remote.py"), str(robot_tmp)],
                fetch=lambda rec, local: shutil.copytree(rec, local) and None)
    m.start()
    t_end = time.time() + 10
    while not m.robot_alive and time.time() < t_end:
        time.sleep(0.05)
    assert m.robot_alive, m.status()
    return m, tap


def wait_done(m, n=1, t=20.0):
    t_end = time.time() + t
    while time.time() < t_end:
        if len(m.done) >= n:
            return m.done[n - 1]
        time.sleep(0.05)
    raise AssertionError(f"no card: {m.status()}")


def test_a_run_end_to_end_writes_the_card_and_keeps_the_hypothesis_apart(tmp_path):
    m, tap = setup(tmp_path)
    try:
        rep = m.run_exp({"config": cfg().file, "duration_s": 1.0, "scene": "flat"}, "the stepper walks")
        assert rep["ok"], rep
        d = wait_done(m)
        assert d["end"]["why"] == "deadline" and d["end"]["end"] == "stand", d
        exp = Path(rep["dir"])
        card = json.loads((exp / "card.json").read_text())
        assert card["why_ended"] == "deadline" and card["ran_s"] >= 0.9
        assert (exp / "hypothesis.md").read_text() == "the stepper walks"
        assert "the stepper walks" not in (exp / "card.md").read_text() + (exp / "card.json").read_text()
        assert (exp / "robot" / "meta.json").exists()
        st = m.status()
        assert st["robot"] == "open" and st["current"] is None
    finally:
        m.stop(stow=True)
        tap.run_flag = False
    assert m.robot_state in ("stowed", "link closed")


def test_a_watcher_event_named_in_the_spec_aborts_the_run(tmp_path):
    m, tap = setup(tmp_path)
    try:
        tap.inject = "cmd_frozen"
        rep = m.run_exp({"config": cfg().file, "duration_s": 30.0}, None)
        assert rep["ok"], rep
        d = wait_done(m, t=15.0)
        assert d["end"]["why"].startswith("watcher:") and "cmd_frozen" in d["end"]["why"]
    finally:
        m.stop(stow=True)
        tap.run_flag = False


def test_the_preflight_refuses_when_the_watch_does_not_deliver(tmp_path):
    m, tap = setup(tmp_path)
    try:
        tap.echo = False
        rep = m.run_exp({"config": cfg().file, "duration_s": 5.0}, None)
        assert not rep["ok"] and "did not come back" in rep["error"]
        assert m.cur is None
    finally:
        m.stop(stow=True)
        tap.run_flag = False


def test_watch_proof_without_a_tap():
    ok, why = watch_proof(lambda q: None)
    assert not ok and "no tap" in why
