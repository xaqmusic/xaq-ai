"""crawl power -- the robot's power, owned by the harness (2026-12-05).  A safety layer BELOW the experiment: the brain
never sees any of it.

Why: the Robot HAT holds every servo while it is powered and has no slack state, so a robot that is frozen on a jammed leg
keeps pushing until somebody pulls the power (run e10, 2026-12-02: a 3 A jam, the lead's sag read as low battery, the run
froze, and the jammed rear-right hip2 held ~2.9 A until the operator came back -- it burned out).  A Wi-Fi smart plug on
the bench supply's mains cuts the whole robot, the Pi included (crawl/plug.py).

    crawl power status                       the plug, the latch, what the watcher sees
    crawl power on [--operator-ok]           restore power; after a stuck cut only with --operator-ok (the operator's go-ahead)
    crawl power off [--clean] [--why TEXT]   cut now (--clean: shut the Pi down first and wait until it stops answering)
    crawl power watch                        the watcher: runs until Ctrl-C (what follows is its policy)

THE POLICY (agreed with the operator, 2026-12-05):

- STUCK CUT.  The robot is NOT running (benchd in bench mode, or STOPPED in a brain mode), no pose move is in flight, and
  the bus current stays above stuck_a (1.5 A) for stuck_s (5 s).  Standing idle draws 0.2-0.5 A, walking 0.4-1.1 A, a
  leg stall 2.5-3.1 A.  First the existing ways out: the stand pose (through the mission, the one path that can recall
  it from here), then the rescue pose (benchd's `limp`); after each, settle_s and the median current again.  Still above:
  save the brain if that takes under save_budget_s, flush the Pi's disk, switch the plug off, and LATCH: power comes back
  only on the operator's go-ahead (`crawl power on --operator-ok`).
- A PI THAT HAS HUNG.  benchd's frames gone for hung_stale_s while the plug's own meter reads at least hung_stall_w for
  stuck_s: nothing can be asked of the robot, so the plug goes off at once (same latch).  Off unless hung_stall_w is set
  (measure the plug's watts with a stalled leg first: it is mains power, supply losses included).
- benchd'S OWN WATCHDOG (`ogma_benchd --power-cut-url`, off by default) is the FAST watcher on the Pi and runs the same
  stand-rescue-cut sequence there.  When its frame says it is on, this watcher is the backstop: it cuts at once if the
  robot is still stuck benchd_backstop_s after it first saw it, without moving anything (two movers on one body fight).
  A plug found off that this watcher did not switch off is latched as a stuck cut if benchd's last frame showed its
  sequence under way, else as an external off; either way only the operator turns it back on.
- IDLE CUT.  No mission session (none answering, or its robot stowed), benchd in bench mode with nothing moving and no
  client holding the servos, for idle_cut_min minutes: save the brain (normally none is alive between runs: each run saves
  at its end), shut the Pi down cleanly, wait until it stops answering (plus halt_grace_s), then switch the plug off.  A
  mission may restore power after an idle cut by itself (`crawl mission` does, and waits for the boot); after any other
  cut it refuses.
- DEAD-MAN.  When deadman_s > 0 and the plug has a timer (Shelly: toggle_after), every deadman_rearm_s the watcher
  restarts the plug's own off timer, so a laptop or Wi-Fi gone for deadman_s minutes powers the robot down; a blip of
  seconds does nothing.  The re-arm never turns an off plug on (crawl/plug.py).  A clean exit clears the timer.

Every cut, restore and attempt is an event: in power/power.jsonl beside the runs, in the running mission's record
(mission.jsonl, through the mission's `power_event` verb), or, with no mission running, appended to the latest mission's
record -- with its reason and the current reading.

EVERYTHING IS OFF until ~/.config/xaq_crawl/power.json (or $CRAWL_POWER_CONFIG) says {"enabled": true, "plug": {...}}.  The
file lives outside the repository because it holds the plug's LAN address.  See crawl/POWER.md.
"""
from __future__ import annotations

import json
import os
import socket
import subprocess
import sys
import threading
import time
from pathlib import Path
from typing import Callable, Optional

from .plug import Plug, PlugError, make_plug

CONFIG_PATH = Path(os.environ.get("CRAWL_POWER_CONFIG", "~/.config/xaq_crawl/power.json")).expanduser()
RUNS_ROOT = Path("~/xaq_robot_runs").expanduser()
POWER_PORT = 5652

DEFAULTS = {
    "enabled": False,
    "plug": None,                 # {"kind": "shelly2", "host": "10.0.0.42"} -- crawl/plug.py make_plug
    "robot_host": None,           # None: $CRAWL_HOST or picrawler.local
    "bench_rep_port": 5590,
    "bench_pub_port": 5591,
    "poll_s": 0.5,
    # stuck cut
    "stuck_a": 1.5,               # 0 = no stuck cut
    "stuck_s": 5.0,
    "settle_s": 2.0,
    "move_timeout_s": 30.0,
    "save_budget_s": 2.0,
    "flush_timeout_s": 3.0,
    "frame_stale_s": 2.0,
    "benchd_backstop_s": 60.0,
    "hung_stale_s": 10.0,
    "hung_stall_w": 0.0,          # 0 = no plug-meter cut
    # idle cut
    "idle_cut_min": 0.0,          # 0 = no idle cut
    "shutdown_wait_s": 90.0,
    "halt_grace_s": 5.0,
    "boot_wait_s": 150.0,
    # dead-man
    "deadman_s": 0.0,             # 0 = no dead-man
    "deadman_rearm_s": 60.0,
}

LATCHES = ("none", "stuck_cut", "idle_cut", "operator_off", "external_off")


def load_config(path: Optional[Path] = None) -> dict:
    p = Path(path) if path else CONFIG_PATH
    cfg = dict(DEFAULTS)
    try:
        user = json.loads(p.read_text())
    except FileNotFoundError:
        return cfg
    except (OSError, ValueError) as e:
        raise ValueError(f"{p}: {e}") from None
    if not isinstance(user, dict):
        raise ValueError(f"{p}: a JSON object")
    unknown = set(user) - set(DEFAULTS) - {"note"}
    if unknown:
        raise ValueError(f"{p}: unknown key(s) {sorted(unknown)}")
    cfg.update(user)
    if cfg["robot_host"] is None:
        cfg["robot_host"] = os.environ.get("CRAWL_HOST", "picrawler.local")
    return cfg


def configured(cfg: dict) -> bool:
    return bool(cfg.get("enabled")) and isinstance(cfg.get("plug"), dict)


# ---- the latch: survives restarts of the watcher, read by the CLI and the mission gate -----------------------------------
class Store:
    def __init__(self, path: Path):
        self.path = Path(path)

    def load(self) -> dict:
        try:
            d = json.loads(self.path.read_text())
            if isinstance(d, dict) and d.get("latch") in LATCHES:
                return d
        except (OSError, ValueError):
            pass
        return {"latch": "none"}

    def save(self, d: dict) -> None:
        self.path.parent.mkdir(parents=True, exist_ok=True)
        tmp = self.path.with_suffix(".tmp")
        tmp.write_text(json.dumps(d, indent=1))
        os.replace(tmp, self.path)


# ---- events ---------------------------------------------------------------------------------------------------------------
class Recorder:
    """power.jsonl always; the running mission's record through its verb, else the latest mission directory's."""

    def __init__(self, power_dir: Path, runs_root: Path, mission_ask: Callable[[dict], Optional[dict]],
                 echo: Callable[[str], None] = lambda s: print(s, flush=True)):
        self.power_dir, self.runs_root, self.mission_ask, self.echo = Path(power_dir), Path(runs_root), mission_ask, echo
        self.events: list = []

    def latest_mission_dir(self) -> Optional[Path]:
        try:
            ds = [d for d in self.runs_root.glob("mission_*") if (d / "mission.jsonl").exists()]
        except OSError:
            return None
        return max(ds, key=lambda d: (d / "mission.jsonl").stat().st_mtime) if ds else None

    def __call__(self, what: str, **kw) -> dict:
        d = {"rt": round(time.time(), 3), "ev": "power", "what": what, **kw}
        self.events.append(d)
        self.power_dir.mkdir(parents=True, exist_ok=True)
        rep = None
        try:
            rep = self.mission_ask({"verb": "power_event", "event": d})
        except Exception:
            rep = None
        if rep and rep.get("ok"):
            d["mission_dir"] = rep.get("dir")
        else:
            md = self.latest_mission_dir()
            if md is not None:
                d["mission_dir"] = str(md)
                try:
                    with open(md / "mission.jsonl", "a") as f:
                        f.write(json.dumps(d, default=str) + "\n")
                except OSError as e:
                    d["mission_record_error"] = str(e)
        with open(self.power_dir / "power.jsonl", "a") as f:
            f.write(json.dumps(d, default=str) + "\n")
        self.echo(f"{time.strftime('%H:%M:%S')} power {what} " + json.dumps({k: v for k, v in kw.items()}, default=str))
        return d


def _median(xs: list) -> Optional[float]:
    xs = sorted(x for x in xs if isinstance(x, (int, float)))
    return xs[len(xs) // 2] if xs else None


def frame_current(frame: Optional[dict]) -> Optional[float]:
    ina = (frame or {}).get("ina") or {}
    i = ina.get("i_a")
    return float(i) if ina.get("ok", True) and isinstance(i, (int, float)) else None


def not_running(frame: dict) -> bool:
    """benchd holds the servos with nobody driving: bench mode outside a calibration with no client holding the servos
    (a person at the dashboard owns the body, and the bench tools stall servos on purpose), or STOPPED in a brain mode."""
    if frame.get("mode") == "bench":
        client = isinstance(frame.get("deadman_ms_left"), (int, float)) and frame["deadman_ms_left"] > 0
        return (frame.get("cal_ch") if isinstance(frame.get("cal_ch"), int) else -1) < 0 and not client
    return bool(frame.get("stopped"))


def moving(frame: dict) -> bool:
    return bool(frame.get("pose_move_active") or frame.get("rescue_active"))


def benchd_watch(frame: Optional[dict]) -> dict:
    pw = (frame or {}).get("power_watch")
    return pw if isinstance(pw, dict) else {}


# ---- the policy -------------------------------------------------------------------------------------------------------
class PowerManager:
    """One tick() per poll.  Pure policy over three injected things: the plug, the robot link (RobotLink, or a fake in the
    tests) and the recorder.  States: watch, stuck_stand, stuck_rescue, cutting, idle_shutdown, off."""

    def __init__(self, cfg: dict, plug: Plug, robot, record: Callable[..., dict], store: Store,
                 clock: Callable[[], float] = time.monotonic):
        self.cfg, self.plug, self.robot, self.record, self.store, self.clock = cfg, plug, robot, record, store, clock
        self.latch = store.load()
        self.state = "off" if self.latch["latch"] != "none" else "watch"
        now = clock()
        self.last_activity = now
        self.over_since: Optional[float] = None
        self.hung_since: Optional[float] = None
        self.t_step = 0.0
        self.land_at: Optional[float] = None
        self.gone_at: Optional[float] = None
        self.i_hist: list = []            # (t, i) from fresh frames, the last ~60 s
        self.cut_why: Optional[dict] = None
        self.next_rearm = now
        self.deadman_armed = False
        self.benchd_seq = False           # benchd's last fresh frame showed its stuck sequence under way
        self.last_obs: dict = {}
        self.last_plug: Optional[dict] = None
        self.plug_err: Optional[str] = None
        self.stuck_stand_skipped: Optional[str] = None

    # ---- helpers ----------------------------------------------------------------------------------------------------
    def _set_latch(self, latch: str, **kw) -> None:
        self.latch = {"latch": latch, "since": round(time.time(), 3), **kw}
        self.store.save(self.latch)

    def _fresh(self, obs: dict) -> Optional[dict]:
        age = obs.get("frame_age_s")
        f = obs.get("frame")
        return f if f is not None and age is not None and age <= self.cfg["frame_stale_s"] else None

    def _i_since(self, t0: float) -> Optional[float]:
        return _median([i for t, i in self.i_hist if t >= t0])

    def _active(self, obs: dict, frame: Optional[dict]) -> Optional[str]:
        """Why the robot is not idle, or None."""
        m = obs.get("mission")
        if m is not None and m.get("robot") not in ("stowed", "link closed"):
            return f"mission session ({m.get('robot')})"
        if frame is not None:
            if frame.get("mode") != "bench":
                return f"benchd in {frame.get('mode')}"
            if moving(frame):
                return "a pose move"
            if isinstance(frame.get("deadman_ms_left"), (int, float)) and frame["deadman_ms_left"] > 0:
                return "a bench client holds the servos"
            if isinstance(frame.get("cal_ch"), int) and frame["cal_ch"] >= 0:
                return "a calibration"
        return None

    # ---- the tick ---------------------------------------------------------------------------------------------------
    def tick(self) -> None:
        cfg, now = self.cfg, self.clock()
        obs = self.robot.observe()
        self.last_obs = obs
        frame = self._fresh(obs)
        i = frame_current(frame) if frame else None
        if frame is not None:
            if i is not None:
                self.i_hist.append((now, i))
            self.i_hist = [(t, x) for t, x in self.i_hist if now - t <= 60.0]
            bw = benchd_watch(frame)
            self.benchd_seq = bool(bw.get("on")) and bw.get("state") not in (None, "watch")
        try:
            ps = self.plug.state()
            self.plug_err = None
        except PlugError as e:
            ps, self.plug_err = None, str(e)
        self.last_plug = ps

        if self.state == "cutting":                  # an off that has not landed yet: keep trying
            self._cut_now(self.cut_why or {"why": "retry"}, retry=True)
            return
        if ps is not None and not ps["on"]:
            if self.state != "off":
                self.state = "off"
                if self.latch["latch"] == "none":
                    by_benchd = self.benchd_seq
                    self._set_latch("stuck_cut" if by_benchd else "external_off",
                                    why="benchd's watchdog (its last frame showed its stuck sequence)" if by_benchd
                                    else "the plug went off without this watcher", i_a=i, by="benchd" if by_benchd else "unknown")
                    self.record("plug_off_external", latch=self.latch["latch"], i_a=i,
                                benchd_watch=benchd_watch(obs.get("frame")) or None)
                self.deadman_armed = False
            return
        if ps is not None and ps["on"] and self.state == "off":
            # Switched on by somebody else (the plug's own button or app): that is a person's go-ahead.
            self.record("plug_on_external", from_latch=self.latch["latch"])
            self._set_latch("none")
            self.state, self.last_activity, self.over_since = "watch", now, None

        if self.state == "idle_shutdown":
            self._tick_idle_shutdown(now)
            return
        if self.state in ("stuck_stand", "stuck_rescue"):
            self._tick_sequence(now, obs, frame)
        elif self.state == "watch":
            self._tick_watch(now, obs, frame, i, ps)
        if self.state in ("watch", "stuck_stand", "stuck_rescue") and ps is not None and ps["on"]:
            self._deadman(now)

    def _tick_watch(self, now: float, obs: dict, frame: Optional[dict], i: Optional[float], ps: Optional[dict]) -> None:
        cfg = self.cfg
        # -- stuck --
        if cfg["stuck_a"] > 0 and frame is not None:
            self.hung_since = None
            if not_running(frame) and not moving(frame) and i is not None and i > cfg["stuck_a"]:
                self.over_since = self.over_since if self.over_since is not None else now
                backstop = bool(benchd_watch(frame).get("on"))
                hold = cfg["benchd_backstop_s"] if backstop else cfg["stuck_s"]
                if now - self.over_since >= hold:
                    held = round(now - self.over_since, 1)
                    self.record("stuck_detected", i_a=i, held_s=held, mode=frame.get("mode"), stop_why=frame.get("stop_why"),
                                low_battery=frame.get("low_battery"), benchd_watch=benchd_watch(frame) or None,
                                role="backstop" if backstop else "watcher")
                    if backstop:
                        self._begin_cut({"why": f"backstop: still {i:.2f} A {held} s after benchd's watchdog saw it",
                                         "i_a": i, "held_s": held})
                    else:
                        self._try_stand(now, obs, i)
                    return
            else:
                self.over_since = None
        elif cfg["stuck_a"] > 0 and frame is None:
            self.over_since = None
            age = obs.get("frame_age_s")
            silent = age is None or age >= cfg["hung_stale_s"]
            pw = (ps or {}).get("power_w")
            if silent and cfg["hung_stall_w"] > 0 and isinstance(pw, (int, float)) and pw >= cfg["hung_stall_w"]:
                self.hung_since = self.hung_since if self.hung_since is not None else now
                if now - self.hung_since >= cfg["stuck_s"]:
                    self.record("stuck_detected", power_w=pw, frame_age_s=age, role="hung pi")
                    self._cut_now({"why": f"benchd silent {age if age is None else round(age, 1)} s and the plug reads "
                                          f"{pw:.1f} W (>= {cfg['hung_stall_w']} W) for {cfg['stuck_s']} s",
                                   "power_w": pw}, save=False, flush=False)
                    return
            else:
                self.hung_since = None
        # -- idle --
        why_active = self._active(obs, frame)
        if why_active is not None or cfg["idle_cut_min"] <= 0:
            self.last_activity = now
        elif now - self.last_activity >= cfg["idle_cut_min"] * 60.0:
            self._begin_idle_cut(now, i)

    # ---- the stuck sequence -----------------------------------------------------------------------------------------
    def _try_stand(self, now: float, obs: dict, i: Optional[float]) -> None:
        ok, why = self.robot.stand(obs) if self.robot.can_stand(obs) else (False, "no mission session open to recall it")
        self.record("stuck_try", pose="stand", ok=ok, detail=why, i_a=i)
        if ok:
            self.state, self.t_step, self.land_at = "stuck_stand", now, None
        else:
            self._try_rescue(now, i)

    def _try_rescue(self, now: float, i: Optional[float]) -> None:
        ok, why = self.robot.rescue()
        self.record("stuck_try", pose="rescue", ok=ok, detail=why, i_a=i)
        if ok:
            self.state, self.t_step, self.land_at = "stuck_rescue", now, None
        else:
            self._begin_cut({"why": f"stand did not clear it and rescue was refused ({why})", "i_a": i})

    def _tick_sequence(self, now: float, obs: dict, frame: Optional[dict]) -> None:
        cfg = self.cfg
        step = "stand" if self.state == "stuck_stand" else "rescue"
        if frame is None:
            age = obs.get("frame_age_s")
            if age is None or age >= cfg["hung_stale_s"]:
                self._begin_cut({"why": f"benchd went silent during the {step} attempt", "frame_age_s": age})
            return
        if not not_running(frame):
            self.record("stuck_abandoned", step=step, why="the robot is running again", mode=frame.get("mode"))
            self.state, self.over_since = "watch", None
            return
        if moving(frame) or now - self.t_step < 1.0:   # the move may not show in the first frame after the command
            self.land_at = None
            if now - self.t_step > cfg["move_timeout_s"]:
                self._step_failed(now, step, None, f"the {step} move did not land in {cfg['move_timeout_s']:g} s")
            return
        if self.land_at is None:
            self.land_at = now
        if now - self.land_at < cfg["settle_s"]:
            return
        i_med = self._i_since(self.land_at)
        if i_med is not None and i_med <= cfg["stuck_a"]:
            self.record("stuck_cleared", by=step, i_a=i_med)
            self.state, self.over_since = "watch", None
            return
        self._step_failed(now, step, i_med, f"still {i_med if i_med is None else round(i_med, 2)} A after the {step}")

    def _step_failed(self, now: float, step: str, i_med: Optional[float], why: str) -> None:
        self.record("stuck_try_failed", step=step, i_a=i_med, detail=why)
        if step == "stand":
            self._try_rescue(now, i_med)
        else:
            self._begin_cut({"why": f"stand and rescue did not clear it: {why}", "i_a": i_med})

    def _begin_cut(self, why: dict) -> None:
        self._cut_now(why, save=True, flush=True)

    def _cut_now(self, why: dict, save: bool = True, flush: bool = True, retry: bool = False) -> None:
        """Save the brain (inside the budget), flush the Pi's disk, switch the plug off, latch until the operator."""
        if not retry:
            if save:
                why["brain"] = self.robot.save_brain(self.cfg["save_budget_s"])
            if flush:
                why["flushed"] = self.robot.flush(self.cfg["flush_timeout_s"])
        self.cut_why = why
        try:
            self.plug.off()
        except PlugError as e:
            if self.state != "cutting":
                self.record("stuck_cut_failed", error=str(e), **why)
            self.state = "cutting"
            return
        self.state, self.deadman_armed = "off", False
        self._set_latch("stuck_cut", **{k: v for k, v in why.items() if k in ("why", "i_a", "power_w", "held_s")})
        self.record("stuck_cut", **why)

    # ---- the idle cut -----------------------------------------------------------------------------------------------
    def _begin_idle_cut(self, now: float, i: Optional[float]) -> None:
        idle_min = round((now - self.last_activity) / 60.0, 1)
        brain = self.robot.save_brain(self.cfg["save_budget_s"])
        ok, why = self.robot.shutdown()
        self.record("idle_shutdown", idle_min=idle_min, i_a=i, brain=brain, sent=ok, detail=why)
        self.state, self.t_step, self.gone_at = "idle_shutdown", now, None

    def _tick_idle_shutdown(self, now: float) -> None:
        if self.robot.answers():
            self.gone_at = None
            if now - self.t_step > self.cfg["shutdown_wait_s"]:
                self.record("idle_cut_abandoned", why=f"the Pi still answers {self.cfg['shutdown_wait_s']:g} s after the "
                                                      "shutdown: the plug stays on")
                self.state, self.last_activity = "watch", now
            return
        if self.gone_at is None:
            self.gone_at = now
        if now - self.gone_at < self.cfg["halt_grace_s"]:
            return
        try:
            self.plug.off()
        except PlugError as e:
            self.record("idle_cut_failed", error=str(e))
            return
        self.state, self.deadman_armed = "off", False
        self._set_latch("idle_cut", why="idle", pi_gone_after_s=round(self.gone_at - self.t_step, 1))
        self.record("idle_cut", pi_gone_after_s=round(self.gone_at - self.t_step, 1))

    # ---- the dead-man -----------------------------------------------------------------------------------------------
    def _deadman(self, now: float) -> None:
        s = self.cfg["deadman_s"]
        if s <= 0 or not self.plug.supports_deadman or now < self.next_rearm:
            return
        self.next_rearm = now + self.cfg["deadman_rearm_s"]
        try:
            was_on = self.plug.arm_deadman(s)
        except PlugError as e:
            self.record("deadman_rearm_failed", error=str(e))
            return
        if not was_on:
            self.record("deadman_found_off")     # the next tick latches it as an off nobody here ordered
            return
        if not self.deadman_armed:
            self.record("deadman_armed", seconds=s, rearm_s=self.cfg["deadman_rearm_s"])
        self.deadman_armed = True

    def shutdown_watcher(self) -> None:
        """A clean exit: clear the plug's timer, so the robot is not cut deadman_s after the watcher stopped on purpose."""
        if self.deadman_armed:
            try:
                self.plug.disarm_deadman()
                self.record("deadman_disarmed", why="watcher exit")
            except PlugError as e:
                self.record("deadman_disarm_failed", error=str(e))
            self.deadman_armed = False

    # ---- requests ---------------------------------------------------------------------------------------------------
    def request_on(self, by: str, operator_ok: bool = False) -> dict:
        latch = self.latch["latch"]
        if latch == "stuck_cut" and not operator_ok:
            return {"ok": False, "error": f"the plug was cut on a stuck current ({self.latch.get('why')}; "
                                          f"{self.latch.get('i_a')} A, at {time.strftime('%Y-%m-%d %H:%M:%S', time.localtime(self.latch.get('since', 0)))}): "
                                          "power comes back only on the operator's go-ahead -- look at the robot, free the "
                                          "leg, then `crawl power on --operator-ok`"}
        if by == "mission" and latch not in ("none", "idle_cut"):
            return {"ok": False, "error": f"the plug is off ({latch}: {self.latch.get('why')}); a mission restores power "
                                          "only after an idle cut -- the operator: `crawl power on`"}
        try:
            was = self.plug.state()["on"]
            if latch == "none" and was:
                return {"ok": True, "already_on": True}
            if latch == "none" and not was and by == "mission":
                return {"ok": False, "error": "the plug is off and this harness did not switch it off: the operator, "
                                              "after looking at the robot: `crawl power on`"}
            self.plug.on()
        except PlugError as e:
            return {"ok": False, "error": f"plug: {e}"}
        self.record("restore", by=by, from_latch=latch, operator_ok=operator_ok, cut_why=self.latch.get("why"))
        self._set_latch("none")
        now = self.clock()
        self.state, self.last_activity, self.over_since, self.next_rearm = "watch", now, None, now
        return {"ok": True, "from_latch": latch}

    def request_off(self, by: str, why: str = "", clean: bool = False, wait: Callable[[float], None] = time.sleep) -> dict:
        detail = {}
        if clean:
            detail["brain"] = self.robot.save_brain(self.cfg["save_budget_s"])
            ok, d = self.robot.shutdown()
            detail.update({"shutdown_sent": ok, "shutdown": d})
            t0, gone = self.clock(), None
            while self.clock() - t0 < self.cfg["shutdown_wait_s"]:
                if not self.robot.answers():
                    gone = round(self.clock() - t0, 1)
                    break
                wait(1.0)
            if gone is None:
                self.record("operator_off_refused", by=by, why=why, detail="the Pi still answers after the shutdown", **detail)
                return {"ok": False, "error": f"the Pi still answers {self.cfg['shutdown_wait_s']:g} s after the shutdown: "
                                              "plug left on (crawl power off without --clean cuts it anyway)"}
            wait(self.cfg["halt_grace_s"])
            detail["pi_gone_after_s"] = gone
        try:
            self.plug.off()
        except PlugError as e:
            return {"ok": False, "error": f"plug: {e}"}
        i = frame_current(self._fresh(self.last_obs)) if self.last_obs else None
        self.state, self.deadman_armed = "off", False
        self._set_latch("operator_off", why=why or "operator", by=by)
        self.record("operator_off", by=by, why=why, clean=clean, i_a=i, **detail)
        return {"ok": True, **detail}

    def status(self) -> dict:
        f = self.last_obs.get("frame") if self.last_obs else None
        now = self.clock()
        return {"ok": True, "plug": self.plug.describe(), "plug_state": self.last_plug, "plug_error": self.plug_err,
                "latch": self.latch, "state": self.state,
                "frame_age_s": None if not self.last_obs else self.last_obs.get("frame_age_s"),
                "robot": None if f is None else {"mode": f.get("mode"), "stopped": f.get("stopped"), "i_a": frame_current(f),
                                                 "stop_why": f.get("stop_why"), "low_battery": f.get("low_battery"),
                                                 "benchd_watch": benchd_watch(f) or None},
                "mission": None if not self.last_obs else (self.last_obs.get("mission") or {}).get("robot"),
                "stuck_over_s": None if self.over_since is None else round(now - self.over_since, 1),
                "idle_s": round(now - self.last_activity, 1),
                "idle_cut_min": self.cfg["idle_cut_min"], "stuck_a": self.cfg["stuck_a"], "stuck_s": self.cfg["stuck_s"],
                "deadman_s": self.cfg["deadman_s"], "deadman_armed": self.deadman_armed}

    def handle(self, req: dict) -> dict:
        v = req.get("verb")
        if v == "status":
            return self.status()
        if v == "on":
            return self.request_on(str(req.get("by") or "operator"), bool(req.get("operator_ok")))
        if v == "off":
            return self.request_off(str(req.get("by") or "operator"), str(req.get("why") or ""), bool(req.get("clean")))
        return {"ok": False, "error": f"unknown verb {v!r}"}


# ---- the real robot link ------------------------------------------------------------------------------------------------
def _zmq_ask(req: dict, port: int, host: str = "127.0.0.1", timeout_ms: int = 1000) -> Optional[dict]:
    import zmq
    s = zmq.Context.instance().socket(zmq.REQ)
    s.setsockopt(zmq.RCVTIMEO, timeout_ms)
    s.setsockopt(zmq.SNDTIMEO, timeout_ms)
    s.setsockopt(zmq.LINGER, 0)
    s.connect(f"tcp://{host}:{port}")
    try:
        s.send_json(req)
        return s.recv_json()
    except zmq.Again:
        return None
    finally:
        s.close()


def mission_ask(req: dict, timeout_ms: int = 600) -> Optional[dict]:
    from .mission import MISSION_PORT
    return _zmq_ask(req, MISSION_PORT, timeout_ms=timeout_ms)


class RobotLink:
    """What the watcher sees and does: benchd's 10 Hz frames (a SUB on the robot's 5591), the mission's status (local
    5651), benchd's `limp` (5590), and ssh for sync / poweroff."""

    def __init__(self, cfg: dict):
        self.cfg, self.host = cfg, cfg["robot_host"]
        self.frame: Optional[dict] = None
        self.frame_t: Optional[float] = None
        self._run = threading.Event()
        self._run.set()
        self._thr: Optional[threading.Thread] = None

    def start(self) -> "RobotLink":
        self._thr = threading.Thread(target=self._sub_loop, name="bench_sub", daemon=True)
        self._thr.start()
        return self

    def stop(self) -> None:
        self._run.clear()

    def _sub_loop(self) -> None:
        import zmq
        s = zmq.Context.instance().socket(zmq.SUB)
        s.setsockopt(zmq.CONFLATE, 1)
        s.setsockopt(zmq.SUBSCRIBE, b"bench ")
        s.setsockopt(zmq.RCVTIMEO, 500)
        s.setsockopt(zmq.LINGER, 0)
        s.setsockopt(zmq.HEARTBEAT_IVL, 1000)       # the tap's settings: a rebooted robot must not leave a dead connection
        s.setsockopt(zmq.HEARTBEAT_TIMEOUT, 3000)
        s.setsockopt(zmq.RECONNECT_IVL, 500)
        s.setsockopt(zmq.TCP_KEEPALIVE, 1)
        s.setsockopt(zmq.TCP_KEEPALIVE_IDLE, 2)
        s.setsockopt(zmq.TCP_KEEPALIVE_INTVL, 1)
        s.setsockopt(zmq.TCP_KEEPALIVE_CNT, 3)
        s.connect(f"tcp://{self.host}:{self.cfg['bench_pub_port']}")
        while self._run.is_set():
            try:
                msg = s.recv()
            except zmq.Again:
                continue
            try:
                self.frame = json.loads(msg[len(b"bench "):])
                self.frame_t = time.monotonic()
            except ValueError:
                pass
        s.close()

    def observe(self) -> dict:
        age = None if self.frame_t is None else time.monotonic() - self.frame_t
        return {"frame": self.frame, "frame_age_s": age, "mission": mission_ask({"verb": "status"})}

    def can_stand(self, obs: dict) -> bool:
        return (obs.get("mission") or {}).get("robot") == "open"

    def stand(self, obs: dict) -> tuple:
        r = mission_ask({"verb": "stand"}, timeout_ms=1500)
        return (bool(r and r.get("ok")), "mission stand" if r and r.get("ok") else f"mission refused: {r}")

    def rescue(self) -> tuple:
        r = _zmq_ask({"verb": "limp"}, self.cfg["bench_rep_port"], host=self.host, timeout_ms=1500)
        return (bool(r and r.get("ok")), f"benchd limp: {r}")

    def save_brain(self, budget_s: float) -> str:
        """A brain is alive only inside an experiment; exp_session saves it at the end of every run, however it ends.  A
        stopped robot's run is normally already ending: give it the budget to finish its save."""
        m = mission_ask({"verb": "status"})
        cur = (m or {}).get("current")
        if not cur:
            return "no brain running"
        if cur.get("running"):
            mission_ask({"verb": "abort", "why": "power manager: cutting the power"})
        t_end = time.monotonic() + budget_s
        while time.monotonic() < t_end:
            m = mission_ask({"verb": "status"}, timeout_ms=400)
            if m is not None and not m.get("current"):
                return "the run ended (its end save ran)"
            time.sleep(0.1)
        return f"the run had not ended in {budget_s:g} s: cut without waiting for its save"

    def _ssh(self, cmd: str, timeout_s: float) -> tuple:
        try:
            r = subprocess.run(["ssh", "-o", "BatchMode=yes", "-o", f"ConnectTimeout={max(1, int(timeout_s))}", self.host, cmd],
                               capture_output=True, text=True, timeout=timeout_s)
            return r.returncode, (r.stderr or r.stdout).strip()[-200:]
        except subprocess.TimeoutExpired:
            return None, "timed out"
        except OSError as e:
            return None, str(e)

    def flush(self, timeout_s: float) -> bool:
        rc, _ = self._ssh("sync", timeout_s)
        return rc == 0

    def shutdown(self) -> tuple:
        rc, out = self._ssh("sudo -n systemctl poweroff", 10.0)
        # The connection drops as the Pi goes down (rc 255): answers() is the judge, not the exit status.
        return (rc in (0, 255) or rc is None, f"ssh rc {rc} {out}".strip())

    def answers(self) -> bool:
        try:
            with socket.create_connection((self.host, 22), timeout=1.5):
                return True
        except OSError:
            return False

    def benchd_answers(self) -> bool:
        r = _zmq_ask({"verb": "ping"}, self.cfg["bench_rep_port"], host=self.host, timeout_ms=1000)
        return bool(r and r.get("ok"))


# ---- entry points ---------------------------------------------------------------------------------------------------------
def build(cfg: dict, runs_root: Optional[Path] = None, robot=None, echo=None) -> PowerManager:
    runs_root = Path(runs_root) if runs_root is not None else RUNS_ROOT     # read at call time, not at import
    power_dir = runs_root / "power"
    rec = Recorder(power_dir, runs_root, mission_ask, **({"echo": echo} if echo else {}))
    return PowerManager(cfg, make_plug(cfg["plug"]), robot if robot is not None else RobotLink(cfg),
                        rec, Store(power_dir / "state.json"))


def watcher_ask(req: dict, timeout_ms: int = 2000) -> Optional[dict]:
    return _zmq_ask(req, POWER_PORT, timeout_ms=timeout_ms)


def watch(cfg: dict) -> int:
    import signal
    import zmq
    link = RobotLink(cfg).start()
    pm = build(cfg, robot=link)
    lk = threading.Lock()
    done = threading.Event()
    signal.signal(signal.SIGINT, lambda *_: done.set())
    signal.signal(signal.SIGTERM, lambda *_: done.set())

    def serve():
        s = zmq.Context.instance().socket(zmq.REP)
        s.setsockopt(zmq.RCVTIMEO, 300)
        s.setsockopt(zmq.LINGER, 0)
        s.bind(f"tcp://127.0.0.1:{POWER_PORT}")
        while not done.is_set():
            try:
                req = s.recv_json()
            except zmq.Again:
                continue
            except ValueError:
                s.send_json({"ok": False, "error": "bad json"})
                continue
            try:
                with lk:
                    rep = pm.handle(req)
            except Exception as e:
                rep = {"ok": False, "error": f"{type(e).__name__}: {e}"}
            s.send(json.dumps(rep, default=str).encode())
        s.close()
    threading.Thread(target=serve, daemon=True).start()
    pm.record("watcher_start", plug=pm.plug.describe(), latch=pm.latch["latch"],
              settings={k: cfg[k] for k in ("stuck_a", "stuck_s", "settle_s", "benchd_backstop_s", "hung_stall_w",
                                             "idle_cut_min", "deadman_s", "deadman_rearm_s")})
    print(f"crawl power watch: {pm.plug.describe()}, robot {cfg['robot_host']}; requests on 127.0.0.1:{POWER_PORT}; "
          "Ctrl-C ends (and clears the dead-man timer)", flush=True)
    try:
        while not done.is_set():
            with lk:
                try:
                    pm.tick()
                except Exception as e:     # a bad tick must not end the safety layer
                    print(f"crawl power watch: tick error {type(e).__name__}: {e}", file=sys.stderr, flush=True)
            done.wait(cfg["poll_s"])
    finally:
        with lk:
            pm.shutdown_watcher()
            pm.record("watcher_stop", state=pm.state, latch=pm.latch["latch"])
        link.stop()
    return 0


def wait_for_boot(link: RobotLink, timeout_s: float, out: Callable[[str], None] = print) -> bool:
    t_end = time.monotonic() + timeout_s
    said = False
    while time.monotonic() < t_end:
        if link.answers() and link.benchd_answers():
            return True
        if not said:
            out(f"crawl power: waiting for the Pi to boot (up to {timeout_s:g} s)")
            said = True
        time.sleep(2.0)
    return False


def mission_gate(cfg: Optional[dict] = None, out: Callable[[str], None] = print) -> tuple:
    """Before a mission opens: power on after an idle cut (and wait for the boot); refuse after any other cut.
    -> (ok, why).  Unconfigured: (True, ...) and nothing is touched."""
    if cfg is None:
        try:
            cfg = load_config()
        except ValueError as e:          # a config that exists but cannot be read: fix it rather than run unguarded
            return False, f"power config: {e}"
    if not configured(cfg):
        return True, "power manager not configured"
    rep = watcher_ask({"verb": "on", "by": "mission"}, timeout_ms=4000)
    if rep is None:                       # no watcher: the same policy, once, here
        try:
            pm = build(cfg, robot=RobotLink(cfg), echo=out)
        except (ValueError, OSError) as e:
            return True, f"power manager config unusable ({e}): the session runs without it"
        rep = pm.request_on("mission")
    if not rep.get("ok"):
        if str(rep.get("error", "")).startswith("plug:"):
            out(f"crawl power: WARNING {rep['error']} -- the power manager cannot cut this session")
            return True, rep["error"]
        return False, rep.get("error")
    if rep.get("already_on"):
        return True, "power on"
    out(f"crawl power: power restored ({rep.get('from_latch')}); waiting for the robot")
    if not wait_for_boot(RobotLink(cfg), cfg["boot_wait_s"], out):
        return False, f"power restored but the robot did not answer within {cfg['boot_wait_s']:g} s"
    return True, "power restored, robot up"


def main(argv: list) -> int:
    import argparse
    ap = argparse.ArgumentParser(prog="crawl power", description="the robot's power (crawl/POWER.md)")
    ap.add_argument("cmd", choices=["status", "on", "off", "watch"])
    ap.add_argument("--operator-ok", action="store_true", help="on: the operator's go-ahead after a stuck cut")
    ap.add_argument("--clean", action="store_true", help="off: shut the Pi down first, cut once it stops answering")
    ap.add_argument("--why", default="", help="off: the reason, for the record")
    ap.add_argument("--config", default=None, help=f"default {CONFIG_PATH}")
    a = ap.parse_args(argv)
    try:
        cfg = load_config(Path(a.config) if a.config else None)
    except ValueError as e:
        print(f"crawl power: {e}", file=sys.stderr)
        return 2
    if not configured(cfg):
        print(f"crawl power: not configured ({CONFIG_PATH if not a.config else a.config} needs "
              '{"enabled": true, "plug": {"kind": "shelly2", "host": "..."}}; see crawl/POWER.md)', file=sys.stderr)
        return 2
    if a.cmd == "watch":
        if watcher_ask({"verb": "status"}, timeout_ms=800) is not None:
            print(f"crawl power: a watcher already answers on 127.0.0.1:{POWER_PORT}", file=sys.stderr)
            return 2
        return watch(cfg)
    req = {"status": {"verb": "status"}, "on": {"verb": "on", "by": "operator", "operator_ok": a.operator_ok},
           "off": {"verb": "off", "by": "operator", "why": a.why, "clean": a.clean}}[a.cmd]
    rep = watcher_ask(req, timeout_ms=(int(cfg["shutdown_wait_s"] + cfg["halt_grace_s"] + 15) * 1000 if a.clean else 4000))
    if rep is None:                      # no watcher running: act here, with the same policy and the same latch
        link = RobotLink(cfg)
        pm = build(cfg, robot=link)
        if a.cmd == "status":
            link.start()
            time.sleep(1.2)              # a frame or two, so the status can say what the robot draws; status never acts
            pm.last_obs = link.observe()
            try:
                pm.last_plug = pm.plug.state()
            except PlugError as e:
                pm.plug_err = str(e)
            link.stop()
            rep = pm.status() | {"watcher": False}
        else:
            rep = pm.handle(req)
    elif a.cmd == "status":
        rep = rep | {"watcher": True}
    print(json.dumps(rep, indent=1, default=str))
    return 0 if rep.get("ok") else 1
