#!/usr/bin/env python3
"""exp_session -- the robot side of the harness's missions (docs/plans-and-designs/picrawler_live_harness_plan.md §10).

Runs ON THE PI, started by the laptop's `crawl mission` over ssh; speaks JSON lines: requests on stdin, events on
stdout.  One process is one session: it opens (preflight, the start pose, benchd in `dev`, STOPPED), runs short
experiments one at a time, each with a fresh brain, and stows (bench mode, rescue pose) at the end.

    stdin   {"op": "alive"}                         the lease: any line renews it
            {"op": "run", "spec": {...}}            one experiment (crawl/spec.py)
            {"op": "abort", "why": "..."}           end the running experiment now (freeze, then its end action)
            {"op": "stand"}                         between experiments: recall the start pose (guarded)
            {"op": "stow"}                          end the session: bench mode, rescue pose, the service back; exits
            {"op": "mark", "text": "..."}           a label in benchd's record
            {"op": "param", "module": m, "key": k, "value": v, "tag": t}
                                                    during a run: set one brain parameter now (the circuit driver's
                                                    steering, 2026-11-29); answered by a "param" event
            {"op": "status"}
    stdout  {"ev": "hello" | "state" | "log" | "exp_begin" | "running" | "nav" | "param" | "exp_end" | "status" | "error" | "bye", ...}

THE ENVELOPE HELD HERE, whatever the laptop does (until benchd carries it, plan §10.2):

- each run is capped at the robot's own limit (600 s since 2026-11-29, 200 from 2026-11-26, 120 from 2026-11-24, or less in pi_host/calib/mission.json), checked here again;
- the lease: during a run, no stdin line for LEASE_S freezes the robot and ends the run;
- the ssh link gone (stdin closed, SIGHUP/SIGTERM): the run ends, then the session stows;
- a stepper run whose stepper does not take the legs within ENGAGE_TAKE_S of resume is frozen (engage_timeout: the
  stepper engages only from a body it judges standing, its leg model arriving once actuation is on -- the first robot
  run, 2026-11-24, on a 70 mm box with the toes in the air, never engaged and the rhythm swung the legs meanwhile);
  once it has them, letting go (engage below 0.99: a tilt hand-back, a selection) is frozen too (engage_drop);
- tilt past the spec's limit, a bus current held past the spec's limit, a HAT reset, the brain exiting: frozen;
- after a HAT reset (a brownout) the robot stays frozen unless it holds more than BROWNOUT_HOLD_A once the HAT answers:
  then the stand, and if it still holds too much (or the stand's move guard trips), the rescue fold -- the next run
  stands it up again first (operator, 2026-11-29);
- a STOP from anyone else (the operator's SPACE or button, benchd itself) ends the run and does NOT move the robot;
- `touch pi_host/log/crawl_end_run` on the robot ends the running experiment (the operator's file switch);
- this process dying, however it dies, takes the brain with it (PR_SET_PDEATHSIG), and benchd in `dev` freezes the
  robot 200 ms after the brain goes quiet (PROTOCOL.md).

Between experiments the robot stands in `dev`, STOPPED, with no brain: benchd holds the pose and has no calibration
deadman in a brain mode (PROTOCOL.md), so nothing has to keep pinging it.  Every time is CLOCK_MONOTONIC ms, the clock
of the state feed and of the tap's event lines.
"""
from __future__ import annotations

import json
import math
import os
import queue
import signal
import sys
import threading
import time
from pathlib import Path
from typing import Callable, Optional

sys.path.insert(0, str(Path(__file__).resolve().parent))
import dash_run  # noqa: E402
from crawl.spec import ROBOT_MAX_S, STEPPER_ID, SpecError, normalise  # noqa: E402

LEASE_S = 4.0                 # 1 -> 4 s by the operator, 2026-11-29: the Wi-Fi drops 1-3.4 s now and then (two circuit bouts ended
                              # on it); a gap does no harm, the robot-side guards (tilt, current, cap, benchd) stay as they were
MOVE_I_GUARD_A = 1.0          # a stand recall is frozen when the bus current rises this much over its start ...
BROWNOUT_HOLD_A = 0.6         # after a brownout's freeze: holding more than this (normal standing ~0.3-0.5 A) means a leg is
                              # loaded where it should not be -- stand; still more after the stand: fold to rescue (operator,
                              # 2026-11-29: a rear leg caught on block 3 while the body shifted forward browned the HAT out)
BROWNOUT_HAT_WAIT_S = 15.0    # how long the HAT gets to answer again after the reset
MOVE_I_GUARD_N = 3            # ... for this many 0.1 s polls (PROTOCOL.md: a pose move can catch a leg on its cause)
NAV_S = 0.5                   # a stepper run reports where its odometry and heading are this often (the circuit driver steers on it)
ENGAGE_TAKE_S = 4.0           # the stepper must reach full engage this soon after resume (model ~0.4 s + its 1 s ramp)
MISSION_CFG = dash_run.REPO / "pi_host/calib/mission.json"
FOLD_POSE = "rescue"               # the open passes through it: it loads no leg (operator, 2026-11-24)
END_FILE = dash_run.LOG_DIR / "crawl_end_run"
# The loop modules the brain_diag recorder polls: the dash run's list (dash_run.RunController._prepare).
DIAG_TYPES = ("ProxMemory", "TofAvoidLoop", "BearingToIntent", "StuckSense", "StuckEscape", "LoadPhaseGait",
              "MotorEPMv2", "PoseSequencer", "TerrainMemory", "TouchMemory", "SupportModel", "WalkerOutage",
              "WalkerSelect", "WalkerCompetence", "StepSensitivity")   # StepSensitivity 2026-11-29


def robot_max_s() -> float:
    try:
        return min(ROBOT_MAX_S, float(json.loads(MISSION_CFG.read_text()).get("max_run_s", ROBOT_MAX_S)))
    except (OSError, ValueError, TypeError, AttributeError):
        return ROBOT_MAX_S


def mono_ms(io) -> float:
    return round(io.now() * 1000.0, 1)


class Session:
    def __init__(self, io, emit: Callable[[dict], bool], find_config: Callable[[str], object],
                 max_s: Optional[float] = None, ready_extra_s: float = 4.0, poll_s: float = 0.1):
        self.io, self._emit, self.find_config = io, emit, find_config
        self.max_s = robot_max_s() if max_s is None else max_s
        self.brains_dir = dash_run.LOG_DIR / "brains"   # the lineages of saved brains (_brain_plan)
        self.ready_extra_s, self.poll_s = ready_extra_s, poll_s
        self.state = "closed"          # closed opening open running ending stowing stowed
        self.alive_t = io.now()
        self.abort_why: Optional[str] = None
        self.link_lost = False
        self.worker: Optional[threading.Thread] = None
        self.pose = "stand"
        self.svc_was_active = False
        self.slew_now: Optional[int] = None
        self.slew_restore: Optional[int] = None
        self.inacap = None
        self.n = 0
        self._we_stop = False
        self.opened = False            # the start pose landed and benchd is in dev: the robot is ours until stowed
        self.last_exp: Optional[dict] = None
        self.needs_stand = False       # the body was folded to rescue after a brownout: stand before the next run
        self.live_q: list = []         # parameters asked for during the run, applied by the run's own loop (_watch)
        self.live_lock = threading.Lock()

    # ---- output -------------------------------------------------------------------------------------------------
    def emit(self, ev: str, **kw) -> None:
        if not self._emit({"ev": ev, "t_ms": mono_ms(self.io), **kw}):
            self.link_lost = True

    def log(self, text: str) -> None:
        self.emit("log", text=text, state=self.state)

    def set_state(self, s: str) -> None:
        self.state = s
        self.emit("state", state=s)

    # ---- requests (main thread) -----------------------------------------------------------------------------------
    def busy(self) -> bool:
        return self.worker is not None and self.worker.is_alive()

    def handle(self, msg: dict) -> None:
        self.alive_t = self.io.now()
        op = msg.get("op")
        if op == "alive":
            return
        if op == "status":
            self.emit("status", state=self.state, busy=self.busy(), max_s=self.max_s, n=self.n,
                      slew=self.slew_now, last=self.last_exp)
            return
        if op == "mark":
            r = self.io.bench.call("mark", text=str(msg.get("text", ""))[:200])
            self.emit("log", text=f"mark: {(r or {}).get('ok')}")
            return
        if op == "abort":
            if self.state in ("opening", "running"):
                self.abort_why = self.abort_why or str(msg.get("why") or "abort")
            return
        if op == "param":
            # A parameter on the running brain (2026-11-29): the circuit driver steers one long run by the stepper's
            # heading target and advance instead of a new experiment (and a new brain) per leg.  The run's own loop
            # applies it, so the brain is asked from one thread only; the legs are never handed over this way.
            mod, key = msg.get("module"), msg.get("key")
            try:
                val = float(msg.get("value"))
            except (TypeError, ValueError):
                val = float("nan")
            if self.state != "running":
                self.emit("error", op=op, error=f"param only during a run (state {self.state})")
            elif not (isinstance(mod, str) and isinstance(key, str)) or not math.isfinite(val):
                self.emit("error", op=op, error="param: module, key and a finite value")
            elif mod == STEPPER_ID and key in ("engage", "engage_follow"):
                self.emit("error", op=op, error="param may not hand the legs over")
            else:
                with self.live_lock:
                    self.live_q.append((mod, key, val, msg.get("tag")))
            return
        if self.busy():
            self.emit("error", op=op, error=f"busy ({self.state})")
            return
        if op == "run":
            try:
                spec = normalise(msg.get("spec"), max_s=self.max_s)
            except SpecError as e:
                self.emit("error", op=op, error=f"spec: {e}")
                return
            if self.state not in ("closed", "open"):
                self.emit("error", op=op, error=f"cannot run in state {self.state}")
                return
            cfg = self.find_config(spec["config"])
            if cfg is None:
                self.emit("error", op=op, error=f"config {spec['config']} is not in the launcher's allowlist here")
                return
            if self.state == "open" and spec["pose"] != self.pose:
                self.emit("error", op=op, error=f"the session stands in '{self.pose}'; a new start pose needs a new session")
                return
            self.abort_why = None
            self._start(self._experiment, spec, cfg)
            return
        if op == "stand":
            if self.state != "open":
                self.emit("error", op=op, error=f"stand only between experiments (state {self.state})")
                return
            self._start(self._stand_only)
            return
        if op == "stow":
            if self.state in ("stowed",):
                return
            self._start(self._stow)
            return
        self.emit("error", op=op, error="unknown op")

    def _start(self, fn, *args) -> None:
        def run():
            try:
                fn(*args)
            except Exception as e:             # never leave a brain driving on a crash
                self.emit("error", error=f"{fn.__name__}: {e!r}")
                self._freeze()
                self._kill_brain(getattr(self, "_host", None))
                if self.state in ("running", "ending", "opening"):
                    self.set_state("open" if self.opened else "closed")
        self.worker = threading.Thread(target=run, daemon=True)
        self.worker.start()

    def tick(self) -> None:
        """The main loop's periodic checks: the lease, the operator's end file, the link."""
        now = self.io.now()
        if self.state == "running" and now - self.alive_t > LEASE_S and not self.abort_why:
            self.abort_why = f"lease ({now - self.alive_t:.1f} s without a line from the laptop)"
        if self.state == "running" and END_FILE.exists() and not self.abort_why:
            self.abort_why = "operator end file"
            try:
                END_FILE.unlink()
            except OSError:
                pass
        if self.link_lost:
            if self.state in ("running", "opening") and not self.abort_why:
                self.abort_why = "link lost"
            if not self.busy() and self.state in ("open",):
                self.log("the link is gone: stowing")
                self._start(self._stow)

    # ---- the robot ------------------------------------------------------------------------------------------------
    def _status(self) -> dict:
        return self.io.bench.call("status") or {}

    def _freeze(self) -> None:
        self._we_stop = True
        self.io.ctl.call("stop")

    def _wait(self, cond, timeout, ping=False, abortable=True) -> Optional[bool]:
        t_end = self.io.now() + timeout
        while self.io.now() < t_end:
            if abortable and self.abort_why:
                return None
            if ping:
                self.io.bench.call("ping")
            if cond():
                return True
            self.io.sleep(self.poll_s)
        return False

    def _kill_brain(self, host) -> None:
        if host is None or host.poll() is not None:
            return
        try:
            host.send_signal(signal.SIGTERM)
            host.wait(timeout=8)
        except Exception:
            try:
                host.kill()
            except Exception:
                pass

    def _recall(self, name: str) -> bool:
        """The start pose from the control socket, in `dev` and STOPPED, with a current guard: a recall is a motion
        and can catch a leg on whatever caused the stop."""
        st = self._status()
        i0 = ((st.get("ina") or {}).get("i_a")) or 0.0
        r = self.io.ctl.call("pose.recall", name=name)
        if not r or not r.get("ok"):
            self.log(f"pose.recall {name} refused: {(r or {}).get('error', 'no reply')}")
            return False
        self._wait(lambda: bool(self._status().get("pose_move_active")), 1.0 + r.get("eta_ms", 0) / 1000.0,
                   abortable=False)
        over = 0
        t_end = self.io.now() + 30.0
        while self.io.now() < t_end:
            st = self._status()
            if not st.get("pose_move_active"):
                return True
            i = (st.get("ina") or {}).get("i_a")
            over = over + 1 if isinstance(i, (int, float)) and i - i0 > MOVE_I_GUARD_A else 0
            if over >= MOVE_I_GUARD_N:
                self._freeze()
                self.log(f"MOVE GUARD: the current rose {i - i0:.2f} A during the recall of '{name}' -- frozen where it is")
                self.emit("move_guard", pose=name, i0=i0, i=i)
                return False
            self.io.sleep(self.poll_s)
        self.log(f"the recall of '{name}' did not land in 30 s")
        return False

    def _open(self, cfg) -> bool:
        self.set_state("opening")
        bad = [c for c in dash_run.preflight(self.io, self.pose, camera="--camera" in cfg.host_flags)
               if c.blocking and not c.ok]
        if bad:
            self.log("preflight failed: " + bad[0].text)
            return False
        self.svc_was_active = self.io.unit_active("ogma-host")
        if self.svc_was_active and not self.io.systemctl("stop", "ogma-host"):
            self.log("could not stop the senses-only ogma-host service")
            return False
        rc = self.io.bench.call("ina.capture", mode="sag", seconds=3600)
        self.inacap = (rc or {}).get("file") if rc and rc.get("ok") else None
        if cfg.slew_us and not self._set_slew_bench(cfg.slew_us):
            return False
        # From wherever the robot is to the fold first, then to the start pose (operator, 2026-11-24): the fold loads no
        # leg, so it is the safe way out of an unknown pose -- after a Pi brownout the HAT holds whatever it last had (once
        # a full splay), and lifting the body straight out of that with every leg at once is the load that browns it out.
        for name in ([FOLD_POSE] if self.pose != FOLD_POSE else []) + [self.pose]:
            if not self._bench_pose(name):
                return False
        m = self.io.ctl.call("mode.set", mode="dev")
        if not m or not m.get("ok"):
            self.log(f"mode dev refused: {(m or {}).get('error', 'no reply')}")
            return False
        self.io.ctl.call("recover.pose", name=self.pose)
        self.log(f"session open: standing in '{self.pose}', benchd in dev, STOPPED"
                 + (f", fast current capture {self.inacap}" if self.inacap else ""))
        self.opened = True
        self.set_state("open")
        return True

    def _bench_pose(self, name: str) -> bool:
        us = (self.io.bench.call("pose.get", name=name) or {}).get("us")
        r = self.io.bench.call("pose.set", us=us) if us else None
        if not r or not r.get("ok"):
            self.log(f"pose.set {name} refused: {(r or {}).get('error', 'no reply')}")
            return False
        self._wait(lambda: bool(self._status().get("pose_move_active")), 1.0 + r.get("eta_ms", 0) / 1000.0, ping=True)
        if not self._wait(lambda: not self._status().get("pose_move_active"), 30.0, ping=True):
            self.log(f"the pose '{name}' did not land")
            return False
        return True

    def _set_slew_bench(self, slew: int) -> bool:
        cur = self.io.bench.call("limits.set", confirm=True)
        prev = (cur or {}).get("slew_us") if cur and cur.get("ok") else None
        if prev is None:
            self.log(f"could not read benchd's slew: {(cur or {}).get('error', 'no reply')}")
            return False
        if prev != slew:
            r = self.io.bench.call("limits.set", slew_us=slew, confirm=True)
            if not r or not r.get("ok"):
                self.log(f"slew {slew} refused: {(r or {}).get('error', 'no reply')}")
                return False
            if self.slew_restore is None:
                self.slew_restore = prev
        self.slew_now = slew
        return True

    def _ensure_slew(self, slew: Optional[int]) -> bool:
        """A config with another servo speed: benchd takes limits.set only in bench mode.  Leaving dev freezes the body
        where it stands and starts the bench deadman, so this pings until it is back in dev (STOPPED again)."""
        if not slew or slew == self.slew_now:
            return True
        self.io.ctl.call("mode.set", mode="bench")
        self.io.bench.call("ping")
        ok = self._set_slew_bench(slew)
        self.io.bench.call("ping")
        m = self.io.ctl.call("mode.set", mode="dev")
        self.io.ctl.call("recover.pose", name=self.pose)
        if not m or not m.get("ok"):
            self.log("could not return to dev after the slew change")
            return False
        self.log(f"servo slew {slew} us/tick for this config")
        return ok

    # ---- one experiment (worker thread) ---------------------------------------------------------------------------
    def _experiment(self, spec: dict, cfg) -> None:
        self.n += 1
        eid = spec["id"] or f"e{self.n:02d}"
        stamp = time.strftime("%Y%m%d_%H%M%S")
        rec = dash_run.LOG_DIR / f"dashrun_{stamp}_exp_{eid}"
        exp = {"id": eid, "rec_dir": str(rec), "config": cfg.file, "spec": spec, "params": [], "schedule": [],
               "t_begin_ms": mono_ms(self.io)}
        self.emit("exp_begin", id=eid, rec_dir=str(rec), spec=spec)
        if self.state == "closed":
            self.pose = spec["pose"]
            if not self._open(cfg):
                self._finish(exp, "open failed: " + (self.abort_why or "see the log line before"), None, None, None,
                             moved=False)
                if self.svc_was_active:
                    self.io.systemctl("start", "ogma-host")
                if self.inacap:
                    self.io.bench.call("ina.capture", mode="off")
                return
        if self.needs_stand and not self.abort_why:
            # folded to rescue by a brownout's recovery: the stepper must start from a standing body
            self.log("the body was folded to rescue after a brownout: standing it up before the run")
            if not self._recall(self.pose):
                self._finish(exp, "could not stand from the rescue fold", None, None, None, moved=False)
                return
            self.needs_stand = False
        if self.abort_why or not self._ensure_slew(cfg.slew_us):
            self._finish(exp, self.abort_why or "slew", None, None, None, moved=False)
            return
        rec.mkdir(parents=True, exist_ok=True)
        (rec / "spec.json").write_text(json.dumps(spec, indent=1))
        feed = self.io.start_feed(rec / "feed.jsonl")
        log_path = rec / "host.log"
        exp["brain"] = brain = self._brain_plan(spec, cfg)
        if brain["mode"] == "carry":
            self.log(f"brain: lineage {brain['lineage']}, " + (f"resuming {Path(brain['restore']).name} ({brain['restore_mode']}, "
                     f"fresh: {', '.join(brain['drop']) or 'none'})" if brain["restore"] else "no saved brain yet: a newborn founds it"))
        # The brain dies with this process (PR_SET_PDEATHSIG), so the envelope held here cannot be outlived by it.
        self._host = host = self.io.spawn_host(cfg.path, log_path, tuple(cfg.host_flags) + tuple(brain["flags"]),
                                               die_with_parent=True)
        try:
            ids = [m["id"] for m in json.loads(Path(cfg.path).read_text()).get("modules", [])
                   if m.get("type") in DIAG_TYPES]
        except (OSError, ValueError, KeyError):
            ids = []
        bdiag = self.io.start_brain_diag(rec / "brain_diag.jsonl", ids)

        def ready() -> bool:
            if host.poll() is not None:
                try:
                    refused = [l for l in log_path.read_text(errors="replace").splitlines() if "RESTORE REFUSED" in l]
                except OSError:
                    refused = []
                raise RuntimeError(refused[-1].strip() if refused else f"ogma_host exited during start (see {log_path})")
            try:
                return "ACTUATION ON" in log_path.read_text(errors="replace")
            except OSError:
                return False
        try:
            up = self._wait(ready, 60.0)
        except RuntimeError as e:
            self.log(str(e))
            up = False
        if up and self._wait(lambda: False, self.ready_extra_s) is None:
            up = None
        if not up:
            self._finish(exp, self.abort_why or "brain did not start", host, feed, bdiag, moved=False)
            return
        for mod, key, val in spec["params"]:
            r = self.io.brain_call("set_param", id=mod, key=key, value=float(val))
            ok = bool(r and r.get("status") == "ok")
            exp["params"].append([mod, key, val, ok])
            if not ok:
                self.log(f"set_param {mod}.{key}={val} refused: {(r or {}).get('message', 'no reply')}")
                self._finish(exp, f"param refused {mod}.{key}", host, feed, bdiag, moved=False)
                return
        st = self._status()
        if st.get("mode") != "dev" or not st.get("stopped"):
            self._finish(exp, f"not ready: mode {st.get('mode')} stopped {st.get('stopped')}", host, feed, bdiag,
                         moved=False)
            return
        self._we_stop = False
        r = self.io.ctl.call("resume")
        if not r or not r.get("ok"):
            self._finish(exp, f"resume refused: {(r or {}).get('error', 'no reply')}", host, feed, bdiag, moved=False)
            return
        with self.live_lock:
            self.live_q = []
        t_res = self.io.now()
        exp["t_resume_ms"] = round(t_res * 1000.0, 1)
        self.set_state("running")
        self.emit("running", id=eid, t_resume_ms=exp["t_resume_ms"], duration_s=spec["duration_s"])
        why = self._watch(spec, exp, host, t_res)
        self._finish(exp, why, host, feed, bdiag, moved=True)

    # ---- the brain's lineage (2026-11-28) -------------------------------------------------------------------------
    # pi_host/log/brains/<lineage>/: one file per save (ogma_host's instance_snapshot envelope) and `latest`, the name
    # of the newest, rewritten atomically after each good save.  The laptop copies the directory after each run.
    KEEP_SAVES = 30

    def _brain_plan(self, spec: dict, cfg) -> dict:
        if spec["brain"] == "fresh":
            return {"mode": "fresh", "flags": []}
        lineage = spec["brain"][len("carry:"):]
        d = self.brains_dir / lineage
        d.mkdir(parents=True, exist_ok=True)
        restore = None
        try:
            name = (d / "latest").read_text().strip()
            restore = str(d / name) if name and (d / name).exists() else None
        except OSError:
            pass
        try:
            ids = {m["id"] for m in json.loads(Path(cfg.path).read_text()).get("modules", [])}
        except (OSError, ValueError, KeyError):
            ids = set()
        drop = [m for m in spec["brain_drop"] if m in ids]   # a module this config lacks has nothing to leave fresh
        flags = []
        if restore:
            flags = ["--restore", restore, "--restore-mode", spec["brain_mode"]]
            if drop:
                flags += ["--restore-drop", ",".join(drop)]
        return {"mode": "carry", "lineage": lineage, "dir": str(d), "restore": restore, "restore_mode": spec["brain_mode"],
                "drop": drop, "flags": flags, "saves": [], "next_save": self.io.now() + (spec["save_every_s"] or 0.0)}

    def _save_brain(self, exp: dict, why: str) -> bool:
        b = exp["brain"]
        d = Path(b["dir"])
        name = f"{time.strftime('%Y%m%d_%H%M%S')}_{exp['id']}_{why}.json"
        r = self.io.brain_call("instance_snapshot", timeout=15.0, path=str(d / name),
                               meta={"lineage": b["lineage"], "exp": exp["id"], "why": why, "rec_dir": exp["rec_dir"],
                                     "restored_from": b["restore"], "config": exp["config"]})
        ok = bool(r and r.get("status") == "ok")
        rec = {"why": why, "file": name if ok else None, "ok": ok}
        if ok:
            rec.update({k: r.get(k) for k in ("bytes", "tick", "lock_ms", "serialise_ms", "write_ms")})
            tmp = d / "latest.tmp"
            tmp.write_text(name + "\n")
            os.replace(tmp, d / "latest")
            saves = sorted(p for p in d.glob("*.json"))
            for old in saves[:-self.KEEP_SAVES]:
                try:
                    old.unlink()
                except OSError:
                    pass
            self.log(f"brain saved: {name} (tick {r.get('tick')}, {r.get('bytes')} B, lock {r.get('lock_ms', 0):.0f} ms)")
        else:
            self.log(f"brain save FAILED ({why}): {(r or {}).get('message', 'no reply')}")
        b["saves"].append(rec)
        return ok

    def _watch(self, spec: dict, exp: dict, host, t_res: float) -> str:
        sched = list(spec["schedule"])
        hat0 = None
        i_over_since = None
        eng_taken = False
        eng_low = 0
        next_eng = t_res
        until = spec.get("until")
        near_since = None
        odom0 = None
        cos_tilt = math.cos(math.radians(spec["tilt_deg"]))
        charge, i_last, i_t = 0.0, None, None       # the bus charge drawn since resume (A s), from benchd's INA readings
        next_nav = t_res
        while True:
            now = self.io.now()
            t = now - t_res
            if self.abort_why:
                return self.abort_why
            if t >= spec["duration_s"]:
                return "deadline"
            while sched and sched[0][0] <= t:
                ts, mod, key, val = sched.pop(0)
                r = self.io.brain_call("set_param", id=mod, key=key, value=float(val))
                ok = bool(r and r.get("status") == "ok")
                exp["schedule"].append([round(t, 2), mod, key, val, ok])
                self.log(f"t={t:.1f}s schedule {mod}.{key}={val} {'ok' if ok else 'REFUSED'}")
            with self.live_lock:
                live, self.live_q = self.live_q, []
            for mod, key, val, tag in live:
                r = self.io.brain_call("set_param", id=mod, key=key, value=val)
                ok = bool(r and r.get("status") == "ok")
                exp.setdefault("live", []).append([round(t, 2), mod, key, val, ok])
                self.emit("param", t=round(t, 2), module=mod, key=key, value=val, ok=ok, tag=tag,
                          error=None if ok else (r or {}).get("message", "no reply"))
            if host.poll() is not None:
                return f"brain exited ({host.returncode})"
            if exp.get("brain", {}).get("mode") == "carry" and spec["save_every_s"] and now >= exp["brain"]["next_save"]:
                exp["brain"]["next_save"] = now + spec["save_every_s"]
                self._save_brain(exp, "interval")
            st = self._status()
            if st:
                hr = st.get("hat_resets")
                if isinstance(hr, (int, float)):
                    if hat0 is None:
                        hat0 = hr
                    elif hr > hat0:
                        return "hat_reset"
                if st.get("stopped") and not self._we_stop:
                    return "stopped from outside: " + str(st.get("stop_why") or "?")
                imu = st.get("imu") or {}
                up = imu.get("up_fused")
                if not imu.get("ok") or not up:
                    return "attitude lost"
                if up[1] < cos_tilt:
                    return f"tilt {math.degrees(math.acos(max(-1.0, min(1.0, up[1])))):.0f} deg"
                i = (st.get("ina") or {}).get("i_a")
                if isinstance(i, (int, float)):
                    if i_t is not None:
                        charge += i * (now - i_t)
                    i_last, i_t = i, now
                    exp["charge_As"] = round(charge, 2)
                if isinstance(i, (int, float)) and i > spec["i_stop_a"]:
                    i_over_since = now if i_over_since is None else i_over_since
                    if now - i_over_since >= spec["i_stop_s"]:
                        return f"current {i:.2f} A held {spec['i_stop_s']} s"
                else:
                    i_over_since = None
            if spec["walker"] == "stepper" and now >= next_eng:
                next_eng = now + 0.2
                d = self.io.brain_call("module_diag", id="pose_sequencer")
                dg = ((d or {}).get("diag") or {}) if (d or {}).get("status") == "ok" else {}
                eng = dg.get("engage")
                od = dg.get("odom")
                if until and "odom_m" in until and isinstance(od, list) and len(od) >= 2 and all(isinstance(x, (int, float)) for x in od[:2]):
                    if odom0 is None:                                   # the first readback: where this leg began
                        odom0 = (od[0], od[1])
                    if odom0 is not None:
                        gone = math.hypot(od[0] - odom0[0], od[1] - odom0[1])
                        exp["odom_m"] = round(gone, 3)
                        if gone >= until["odom_m"]:
                            return f"arrived: odometry {gone:.2f} m"
                hd = dg.get("heading")
                if until and "heading_deg" in until and isinstance(hd, list) and len(hd) >= 3 and all(isinstance(x, (int, float)) for x in hd[:3]):
                    err = math.degrees(math.remainder(hd[1] - hd[2] - hd[0], 2 * math.pi))   # yaw - (reference + target)
                    exp["heading_err_deg"] = round(err, 1)
                    if abs(err) <= until["heading_deg"]:
                        near_since = now if near_since is None else near_since
                        if now - near_since >= until["hold_s"]:
                            return f"arrived: heading within {abs(err):.1f} deg of the target for {until['hold_s']:g} s"
                    else:
                        near_since = None
                if now >= next_nav:
                    next_nav = now + NAV_S
                    num = lambda v, n: [round(float(x), 4) for x in v[:n]] if isinstance(v, list) and len(v) >= n and all(isinstance(x, (int, float)) for x in v[:n]) else None
                    self.emit("nav", t=round(t, 2), odom=num(od, 2), heading=num(hd, 3), engage=eng, phase=dg.get("phase"),
                              landings=dg.get("landings"), i_a=i_last, charge_As=round(charge, 2))
                if isinstance(eng, (int, float)):
                    exp["engage_readback"] = eng
                    if not eng_taken:
                        if eng >= 0.99:
                            eng_taken = True
                            exp["engaged_after_s"] = round(t, 2)
                            self.log(f"the stepper has the legs {t:.2f} s after resume")
                        elif t >= ENGAGE_TAKE_S:
                            bear = [b for b in (dg.get("bear") or []) if isinstance(b, (int, float))]
                            return (f"engage_timeout: the stepper did not take the legs in {ENGAGE_TAKE_S:.0f} s (engage "
                                    f"{eng:.2f}, phase {dg.get('phase')}, model {dg.get('model')}, toes bearing "
                                    f"{sum(1 for b in bear if b >= 0.5)}/4); the rhythm had them meanwhile")
                    else:
                        eng_low = eng_low + 1 if eng < 0.99 else 0
                        if eng_low >= 2:
                            return f"engage_drop ({eng:.2f}): the stepper let go of the legs"
            self.io.sleep(self.poll_s)

    def _finish(self, exp: dict, why: str, host, feed, bdiag, moved: bool) -> None:
        external = why.startswith("stopped from outside")
        self.set_state("ending")
        if self.opened:
            self._freeze()
        exp["t_stop_ms"] = mono_ms(self.io)
        self.io.sleep(0.5)                                   # the freeze itself, on the recording
        if host is not None and host.poll() is None and exp.get("brain", {}).get("mode") == "carry":
            # However the run ended: reset the body, not the learner.  A brain that crashed saves nothing, and the
            # lineage keeps its last save (a fatal event leaves no experience to learn from).
            self._save_brain(exp, "end")
        self._kill_brain(host)
        landed = None
        if why == "hat_reset" and self.opened:
            landed, exp["brownout"] = self._brownout_recovery()
        elif moved and exp["spec"]["end"] == "stand" and not external and self.opened:
            landed = self._recall(self.pose)
        if bdiag is not None:
            exp["diag_rows"] = bdiag.stop()
        if feed is not None:
            exp["feed_frames"] = feed.stop()
        exp.update({"why": why, "end": "frozen" if not landed else "stand", "stand_landed": landed,
                    "t_end_ms": mono_ms(self.io), "external_stop": external})
        rec = Path(exp["rec_dir"])
        if rec.exists():
            try:
                (rec / "meta.json").write_text(json.dumps({**exp, "name": "experiment " + exp["id"],
                                                           "ina_capture": self.inacap}, indent=1))
            except OSError:
                pass
        try:
            os.sync()
        except Exception:
            pass
        self.last_exp = {k: exp.get(k) for k in ("id", "why", "end", "t_resume_ms", "t_stop_ms", "rec_dir")}
        if external:
            self.log("stopped from outside: the robot is left where it froze; `crawl stand` moves it to the start pose")
        self.set_state("open" if self.opened else "closed")
        self.emit("exp_end", **{k: v for k, v in exp.items() if k != "spec"})

    def _current(self, seconds: float = 1.0) -> Optional[float]:
        """The bus current's median over `seconds` of status polls (A), or None without readings."""
        vals = []
        t_end = self.io.now() + seconds
        while True:
            i = (self._status().get("ina") or {}).get("i_a")
            if isinstance(i, (int, float)):
                vals.append(float(i))
            if self.io.now() >= t_end:
                break
            self.io.sleep(self.poll_s)
        return sorted(vals)[len(vals) // 2] if vals else None

    def _brownout_recovery(self) -> tuple:
        """After a HAT reset's freeze (operator, 2026-11-29): stay frozen if the body holds a normal standing current; above
        BROWNOUT_HOLD_A a leg is loaded where it should not be -- the stand; still above it, or the stand's move guard
        tripped, the rescue fold. -> (landed in stand: True / False / None when left frozen, a record)"""
        rec = {}
        hat_ok = self._wait(lambda: not ((self._status().get("hat") or {}).get("outage")), BROWNOUT_HAT_WAIT_S,
                            abortable=False)
        rec["hat_back"] = bool(hat_ok)
        if not hat_ok:
            self.log("brownout: the HAT did not answer again; left frozen")
            return None, rec
        self.io.sleep(0.5)
        i0 = rec["i_frozen"] = self._current(1.0)
        if i0 is None or i0 <= BROWNOUT_HOLD_A:
            self.log(f"brownout: holding {i0 if i0 is not None else '?'} A frozen (<= {BROWNOUT_HOLD_A} A): left frozen")
            rec["action"] = "frozen"
            return None, rec
        self.log(f"brownout: holding {i0:.2f} A frozen (> {BROWNOUT_HOLD_A} A): recalling the stand")
        ok = self._recall(self.pose)
        i1 = rec["i_stand"] = self._current(1.0) if ok else None
        if ok and i1 is not None and i1 <= BROWNOUT_HOLD_A:
            self.log(f"brownout: standing, {i1:.2f} A")
            rec["action"] = "stand"
            return True, rec
        self.log(f"brownout: {'the stand was frozen by its guard' if not ok else f'still {i1:.2f} A standing'}: folding to rescue")
        self._recall(FOLD_POSE)
        rec["i_rescue"] = self._current(1.0)
        rec["action"] = "rescue"
        self.needs_stand = True
        return False, rec

    def _stand_only(self) -> None:
        self._freeze()
        ok = self._recall(self.pose)
        self.emit("stand", ok=ok)

    def _stow(self) -> None:
        if not self.opened:
            self.set_state("stowed")
            return
        self.set_state("stowing")
        self._freeze()
        self.io.ctl.call("mode.set", mode="bench")
        self.io.bench.call("ping")
        if self.slew_restore is not None:
            r = self.io.bench.call("limits.set", slew_us=self.slew_restore, confirm=True)
            self.log(f"slew restored to {self.slew_restore}" if r and r.get("ok") else "could not restore the slew")
        if self.inacap:
            self.io.bench.call("ina.capture", mode="off")
        self._wait(lambda: not (self._status().get("hat") or {}).get("outage"), 20.0, ping=True, abortable=False)
        r = self.io.bench.call("limp")
        self._wait(lambda: not self._status().get("rescue_active"), 20.0, ping=True, abortable=False)
        self.log("rescue pose commanded" if r and r.get("ok") else "rescue pose: no reply")
        if self.svc_was_active:
            self.io.systemctl("start", "ogma-host")
        try:
            os.sync()
        except Exception:
            pass
        self.set_state("stowed")


def serve(s: Session, lines, out_ok: Callable[[], bool] = lambda: True) -> int:
    """The session's main loop over an iterable of request lines (stdin on the robot; a pipe in the tests)."""
    q: "queue.Queue" = queue.Queue()

    def reader():
        for line in lines:
            try:
                q.put(json.loads(line))
            except ValueError:
                q.put({"op": "alive"})
        q.put(None)                                         # EOF: the link is gone
    threading.Thread(target=reader, daemon=True).start()
    s.emit("hello", max_s=s.max_s, pid=os.getpid())
    s._q = q
    while True:
        try:
            while True:
                msg = q.get_nowait()
                if msg is None:
                    s.link_lost = True
                else:
                    s.handle(msg)
        except queue.Empty:
            pass
        s.tick()
        if s.state == "stowed" and not s.busy():
            s.emit("bye")
            return 0
        if s.link_lost and s.state == "closed" and not s.busy():
            return 0
        time.sleep(0.05)


def main() -> int:
    out_lock = threading.Lock()

    def emit(d: dict) -> bool:
        try:
            with out_lock:
                sys.stdout.write(json.dumps(d, default=str) + "\n")
                sys.stdout.flush()
            return True
        except (BrokenPipeError, OSError):
            return False

    configs = {c.file: c for c in dash_run.list_configs()}
    s = Session(dash_run.RobotIo(), emit, configs.get)

    def on_signal(*_):
        s.link_lost = True
    for sig in (signal.SIGTERM, signal.SIGHUP, signal.SIGINT):
        signal.signal(sig, on_signal)
    try:
        END_FILE.unlink()
    except OSError:
        pass
    return serve(s, sys.stdin)


if __name__ == "__main__":
    sys.exit(main())
