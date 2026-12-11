"""crawl mission -- the laptop side of the harness's missions (plan §10).

One long-running process per session.  It holds the ssh link to the robot's `exp_session.py` and the lease (a line
every 0.2 s), turns the tap's watcher events into aborts, and answers the CLI on 127.0.0.1:5651:

    crawl mission [--host H]          start it (runs until the session is stowed or Ctrl-C, which stows)
    crawl exp run SPEC.json [--hypothesis FILE] [--no-wait]
    crawl exp status | abort [WHY] | list
    crawl stand | crawl stow

Every experiment gets a directory under the session's: its spec, the hypothesis (kept apart from everything a
digester reads), the robot's record copied back, and the report card (card.py).  A run needs a tap (`crawl tap`):
the watchers and the camera frames come from it, and the preflight proves its live stream delivers before the robot
moves (blocks1: the watch was blind for 14 minutes and looked quiet).
"""
from __future__ import annotations

import json
import os
import shutil
import signal
import subprocess
import threading
import time
from pathlib import Path
from typing import Optional

import zmq

from .spec import SpecError, normalise
from .tap import QUERY_PORT as TAP_PORT

MISSION_PORT = 5651
ALIVE_S = 0.2
REMOTE_CMD = "cd ~/xaq-ai/pi_host/tools && exec python3 -u exp_session.py"


def tap_ask(req: dict, port: int = TAP_PORT, timeout_ms: int = 2000) -> Optional[dict]:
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


def watch_proof(ask=tap_ask, text: str = "preflight", timeout_s: float = 2.0) -> tuple:
    """A mark sent through the tap must come back on its event stream, and the state feed must be fresh.
    -> (ok, why)."""
    st = ask({"verb": "status"})
    if not st or not st.get("ok"):
        return False, "no tap answering (start `crawl tap` first)"
    age = (st.get("age_s") or {}).get("state")
    if age is None or age > 1.0:
        return False, f"the tap's state feed is {age} s old"
    zone = st.get("zone")
    if zone is not None and (zone.get("age_s") is None or zone["age_s"] > 1.0):
        return False, f"the tap has a zone camera and it is silent ({zone.get('age_s')} s; {zone.get('last_error')})"
    zone_note = "no zone camera" if zone is None else f"zone camera {zone['age_s']} s old"
    tag = f"{text} {time.time():.3f}"
    m = ask({"verb": "mark", "text": tag})
    if not m or not m.get("ok"):
        return False, "the tap refused the mark"
    t_end = time.time() + timeout_s
    while time.time() < t_end:
        ev = ask({"verb": "events", "last": 20, "levels": ["context"]}) or {}
        if any(e.get("name") == "mark" and (e.get("values") or {}).get("text") == tag for e in ev.get("events", [])):
            return True, f"mark echoed; state feed {age} s old; {zone_note}"
        time.sleep(0.1)
    return False, "the mark did not come back on the tap's stream"


class Mission:
    def __init__(self, host: str, out_root: Path, port: int = MISSION_PORT, tap_port: int = TAP_PORT,
                 remote_cmd: Optional[list] = None, label: str = "", fetch=None):
        self.host, self.port, self.tap_port = host, port, tap_port
        stamp = time.strftime("%Y%m%d_%H%M%S")
        self.dir = Path(out_root).expanduser() / (f"mission_{stamp}" + (f"_{label}" if label else ""))
        self.dir.mkdir(parents=True, exist_ok=False)
        self.cmd = remote_cmd or ["ssh", "-o", "ServerAliveInterval=2", "-o", "ServerAliveCountMax=8",   # 16 s: the tap (15 s) survived days where 6 s dropped thrice in an afternoon (2026-11-28); in a run the robot-side lease (1 s) still freezes it
                                  "-o", "BatchMode=yes", host, REMOTE_CMD]
        self.lk = threading.Lock()
        self.run_flag = threading.Event()
        self.run_flag.set()
        self.robot_state = "starting"
        self.robot_alive = False
        self.cur: Optional[dict] = None          # the experiment in flight: {id, spec, dir, abort, t_resume_ms}
        self.done: list = []
        self.log = open(self.dir / "mission.jsonl", "a", buffering=1)
        self.proc: Optional[subprocess.Popen] = None
        self.n = 0
        self.last_error = None
        self.tap_dir = None
        self.fetch = fetch or self._scp

    def _scp(self, rec: str, local: Path) -> Optional[str]:
        r = subprocess.run(["scp", "-q", "-r", "-o", "BatchMode=yes", f"{self.host}:{rec}", str(local)],
                           capture_output=True, text=True, timeout=120)
        return None if r.returncode == 0 else (r.stderr.strip()[-300:] or f"scp exit {r.returncode}")

    # ---- the robot link -------------------------------------------------------------------------------------------
    def _rec(self, d: dict) -> None:
        self.log.write(json.dumps({"rt": round(time.time(), 3), **d}, default=str) + "\n")

    def send(self, d: dict) -> bool:
        p = self.proc
        if p is None or p.poll() is not None:
            return False
        try:
            with self.lk:
                p.stdin.write((json.dumps(d) + "\n").encode())
                p.stdin.flush()
            return True
        except (BrokenPipeError, OSError, ValueError):
            return False

    def start(self) -> None:
        self.proc = subprocess.Popen(self.cmd, stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.PIPE)
        for fn in (self._alive_loop, self._read_loop, self._err_loop, self._abort_loop, self._serve):
            threading.Thread(target=fn, name=fn.__name__, daemon=True).start()

    def _alive_loop(self) -> None:
        while self.run_flag.is_set():
            if not self.send({"op": "alive"}) and self.proc is not None and self.proc.poll() is not None:
                break
            time.sleep(ALIVE_S)

    def _err_loop(self) -> None:
        for line in self.proc.stderr:
            self._rec({"stderr": line.decode(errors="replace").rstrip()})

    def _read_loop(self) -> None:
        for raw in self.proc.stdout:
            try:
                d = json.loads(raw)
            except ValueError:
                self._rec({"stdout": raw.decode(errors="replace").rstrip()})
                continue
            self._rec(d)
            ev = d.get("ev")
            if ev == "hello":
                self.robot_alive = True
                self.robot_state = "closed"
            elif ev == "state":
                self.robot_state = d.get("state")
            elif ev == "error":
                self.last_error = d.get("error")
                if self.cur and not self.cur.get("running") and d.get("op") == "run":
                    self.cur["error"] = d.get("error")
                    self._close_exp({"why": "refused: " + str(d.get("error"))})
            elif ev == "running" and self.cur:
                self.cur["running"] = True
                self.cur["t_resume_ms"] = d.get("t_resume_ms")
            elif ev in ("nav", "param") and self.cur:
                # the run's own reports (exp_session NAV_S) and the answers to live parameters: kept beside the record,
                # the latest of each in the status for the circuit driver
                self.cur[ev] = d
                try:
                    with open(Path(self.cur["dir"]) / "nav.jsonl", "a") as f:
                        f.write(json.dumps({"rt": round(time.time(), 3), **d}) + "\n")
                except OSError:
                    pass
            elif ev == "exp_end" and self.cur:
                self._close_exp(d)
            elif ev == "bye":
                self.robot_state = "stowed"
        self.robot_alive = False
        self.robot_state = "link closed"
        self.run_flag.clear()

    def _close_exp(self, end: dict) -> None:
        cur, self.cur = self.cur, None
        if cur is None:
            return
        cur["end"] = end
        (Path(cur["dir"]) / "exp_end.json").write_text(json.dumps(end, indent=1, default=str))
        threading.Thread(target=self._after, args=(cur,), daemon=True).start()

    def _after(self, cur: dict) -> None:
        """Copy the robot's record back and build the card (outside the reader thread: scp takes seconds)."""
        end = cur["end"]
        rec = end.get("rec_dir")
        local = Path(cur["dir"]) / "robot"
        if rec:
            try:
                err = self.fetch(rec, local)
            except Exception as e:
                err = f"{type(e).__name__}: {e}"
            if err:
                end["copy_error"] = err
        # The brains this run saved (a carried lineage, exp_session._save_brain): copied home beside the record, so a
        # lineage survives the robot's SD card and every run keeps the brain it ended with.
        b = end.get("brain") or {}
        for sv in b.get("saves") or []:
            if sv.get("ok") and sv.get("file") and b.get("dir"):
                (Path(cur["dir"]) / "brain").mkdir(exist_ok=True)
                try:
                    err = self.fetch(f"{b['dir']}/{sv['file']}", Path(cur["dir"]) / "brain" / sv["file"])
                except Exception as e:
                    err = f"{type(e).__name__}: {e}"
                if err:
                    end.setdefault("brain_copy_errors", []).append(f"{sv['file']}: {err}")
        try:
            from .card import build_card
            cur["card"] = str(build_card(Path(cur["dir"]), cur["spec"], end, tap=lambda q: tap_ask(q, self.tap_port)))
        except Exception as e:           # a card that fails must not take the session down
            cur["card_error"] = f"{type(e).__name__}: {e}"
        cur["finished"] = True
        self.done.append(cur)
        self._rec({"ev": "card", "id": cur["id"], "card": cur.get("card"), "error": cur.get("card_error")})

    def _abort_loop(self) -> None:
        """The tap's watchers end a run: any event named in the spec's `abort` list after the brain got the legs."""
        since = None
        while self.run_flag.is_set():
            cur = self.cur
            if cur and cur.get("running") and not cur.get("abort_sent"):
                if since is None:
                    since = cur.get("t_resume_ms")
                rep = tap_ask({"verb": "events", "last": 50, "since_ms": since,
                               "levels": ["alert", "context", "count"]}, self.tap_port, timeout_ms=500) or {}
                for e in rep.get("events", []):
                    since = max(since or 0, e.get("t_ms") or 0)
                    if e.get("name") in cur["spec"]["abort"]:
                        cur["abort_sent"] = e.get("line")
                        self.send({"op": "abort", "why": "watcher: " + str(e.get("line"))})
                        break
            elif not cur:
                since = None
            time.sleep(0.1)

    # ---- requests -------------------------------------------------------------------------------------------------
    def run_exp(self, spec_in: dict, hypothesis: Optional[str]) -> dict:
        if self.cur is not None:
            return {"ok": False, "error": f"experiment {self.cur['id']} is in flight"}
        if not self.robot_alive:
            return {"ok": False, "error": f"the robot session is not up ({self.robot_state}; {self.last_error})"}
        try:
            spec = normalise(spec_in)
        except SpecError as e:
            return {"ok": False, "error": f"spec: {e}"}
        self.n += 1
        spec["id"] = spec["id"] or f"e{self.n:02d}"
        ok, why = watch_proof(lambda q: tap_ask(q, self.tap_port), text=f"exp {spec['id']} preflight")
        if not ok:
            return {"ok": False, "error": "preflight: " + why}
        d = self.dir / spec["id"]
        if d.exists():
            return {"ok": False, "error": f"{d} exists: give the experiment a new id"}
        d.mkdir()
        (d / "spec.json").write_text(json.dumps(spec, indent=1))
        if hypothesis:
            (d / "hypothesis.md").write_text(hypothesis)
        st = tap_ask({"verb": "status"}, self.tap_port) or {}
        self.tap_dir = st.get("dir")
        if st.get("zone") is not None:     # every overhead frame from 2 s before the run to well after the stand
            tap_ask({"verb": "zone_record", "seconds": spec["duration_s"] + 25.0, "back_s": 2.0}, self.tap_port)
        self.cur = {"id": spec["id"], "spec": spec, "dir": str(d), "t_sent": time.time(), "preflight": why,
                    "tap_dir": self.tap_dir}
        if not self.send({"op": "run", "spec": spec}):
            self.cur = None
            return {"ok": False, "error": "the robot link is closed"}
        return {"ok": True, "id": spec["id"], "dir": str(d), "preflight": why}

    def status(self) -> dict:
        cur = self.cur
        return {"ok": True, "dir": str(self.dir), "robot": self.robot_state, "robot_alive": self.robot_alive,
                "last_error": self.last_error,
                "current": None if cur is None else {k: cur.get(k) for k in ("id", "running", "t_resume_ms", "abort_sent", "dir", "nav", "param")},
                "done": [{k: c.get(k) for k in ("id", "card", "card_error")} | {"why": c["end"].get("why"), "end": c["end"].get("end")}
                         for c in self.done]}

    def handle(self, req: dict) -> dict:
        verb = req.get("verb")
        if verb == "status":
            return self.status()
        if verb == "run":
            return self.run_exp(req.get("spec"), req.get("hypothesis"))
        if verb == "abort":
            return {"ok": self.send({"op": "abort", "why": str(req.get("why") or "experimenter")})}
        if verb == "param":
            if self.cur is None or not self.cur.get("running"):
                return {"ok": False, "error": "no experiment running"}
            return {"ok": self.send({"op": "param", "module": req.get("module"), "key": req.get("key"),
                                     "value": req.get("value"), "tag": req.get("tag")})}
        if verb in ("stand", "stow"):
            return {"ok": self.send({"op": verb})}
        if verb == "mark":
            return {"ok": self.send({"op": "mark", "text": str(req.get("text", ""))})}
        if verb == "power_event":
            # The power manager's cuts and restores (crawl/power.py), kept in this session's record beside the run.
            ev = req.get("event")
            if not isinstance(ev, dict):
                return {"ok": False, "error": "power_event: an object"}
            self._rec(ev)
            return {"ok": True, "dir": str(self.dir)}
        return {"ok": False, "error": f"unknown verb {verb!r}"}

    def _serve(self) -> None:
        s = zmq.Context.instance().socket(zmq.REP)
        s.setsockopt(zmq.RCVTIMEO, 300)
        s.setsockopt(zmq.LINGER, 0)
        s.bind(f"tcp://127.0.0.1:{self.port}")
        while self.run_flag.is_set():
            try:
                req = json.loads(s.recv())
            except zmq.Again:
                continue
            except ValueError:
                s.send_json({"ok": False, "error": "bad json"})
                continue
            try:
                rep = self.handle(req)
            except Exception as e:
                rep = {"ok": False, "error": f"{type(e).__name__}: {e}"}
            s.send(json.dumps(rep, default=str).encode())
        s.close()

    def stop(self, stow: bool = True) -> None:
        if stow and self.robot_alive:
            if self.cur is not None:
                self.send({"op": "abort", "why": "mission stopping"})
                t_end = time.time() + 15
                while self.cur is not None and time.time() < t_end:
                    time.sleep(0.1)
            self.send({"op": "stow"})
            t_end = time.time() + 60
            while self.robot_state not in ("stowed", "link closed") and time.time() < t_end:
                time.sleep(0.2)
        self.run_flag.clear()
        if self.proc is not None and self.proc.poll() is None:
            try:
                self.proc.stdin.close()
            except OSError:
                pass
            try:
                self.proc.wait(10)
            except subprocess.TimeoutExpired:
                self.proc.kill()
        self.log.close()


def main(argv: list) -> int:
    import argparse
    ap = argparse.ArgumentParser(prog="crawl mission", description="hold a mission session with the robot")
    ap.add_argument("--host", default=os.environ.get("CRAWL_HOST", "picrawler.local"))
    ap.add_argument("--out", default="~/xaq_robot_runs")
    ap.add_argument("--label", default="")
    a = ap.parse_args(argv)
    # The power manager (crawl/power.py; off unless ~/.config/xaq_crawl/power.json enables it): power back on after an idle
    # cut, and no session after a stuck cut until the operator has said so.
    from .power import mission_gate
    ok, why = mission_gate(out=lambda s: print(s, flush=True))
    if not ok:
        print(f"crawl mission: not started -- {why}", flush=True)
        return 2
    m = Mission(a.host, Path(a.out), label=a.label)
    done = threading.Event()
    signal.signal(signal.SIGINT, lambda *_: done.set())
    signal.signal(signal.SIGTERM, lambda *_: done.set())
    m.start()
    print(f"crawl mission: {m.dir}  (requests on 127.0.0.1:{m.port}; Ctrl-C stows the robot and ends)", flush=True)
    while not done.is_set() and m.run_flag.is_set():
        done.wait(0.5)
    m.stop(stow=True)
    print(f"crawl mission: ended ({m.robot_state}); record in {m.dir}", flush=True)
    return 0
