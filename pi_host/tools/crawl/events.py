"""The watchers (plan §4): code, not language models.  Each detector turns rows into event lines.

Every row carries the Pi's CLOCK_MONOTONIC in ms (`t_ms`): the state feed's `t`, the bench frame's `t_mono_ms`,
brain_diag's `t` x 1000.  Sources stamped on the laptop (video, the EPMs' lite diag, host_sensors) are mapped onto
that clock by the tap before they reach here.  The same `Watchers` object runs live in the tap and offline in
`crawl replay` over a dash run's feed.jsonl and brain_diag.jsonl, so a rule is tested on recorded runs before it
watches a live one.

Rules use running medians and multiples of the signal's own level, not constants tuned to its scale (CLAUDE.md §5
rule 5).  The numbers are starting points to read against the first recordings (plan §8, open item 6).
"""
from __future__ import annotations

from collections import deque
from dataclasses import dataclass, field
from typing import Optional

from .wire import sim_leg_name

PHASES = ("shift", "lift", "swing", "lower")
BRAIN_MODES = ("dev", "autonomous")

# The session's STOP policy per event (plan §5.2).  Stage 0 never sends a STOP; the policy is recorded so the stage 1
# defaults can be read against how often each event fires.
DEFAULT_POLICY = {
    "stall_on": "stop", "at_limit": "stop", "sag": "stop", "no_landing": "stop",
}

# Levels decide what reaches the live stream (events.log, `crawl events --follow`, the Monitor tool).  Replaying the
# robot's runs of 2026-11-22/23 put `creep` at up to 560 and `pad_silent` at ~100 per seven-minute run: a stream of
# those buries the jam.  Alerts and context stream line by line; counts go to events.jsonl and a digest line every
# 10 s.  Everything is in events.jsonl whatever its level.
ALERT = {"stall_on", "stall_shadow", "at_limit", "sag", "no_landing", "hat_reset", "vbat_dip", "gap", "cam_dead",
         "clamped", "cmd_frozen", "zone_dead"}
CONTEXT = {"stall_off", "stopped", "resumed", "mode", "walker", "engage", "cam_back", "mark", "tap", "heartbeat",
           "cmd_thawed", "exp", "zone_back"}
# The alerts around which the tap keeps every video frame (3 s either side).  Not `gap`, `vbat_dip` or `clamped`: in the
# first live run (2026-11-23, blocks1) a phantom bench gap every 0.2 s kept the burst open for the whole run (276 MB).
BURST = {"stall_on", "stall_shadow", "sag", "no_landing", "at_limit", "hat_reset", "cam_dead", "cmd_frozen"}
# A brain that ticks while its commands stay exactly constant this long, the stepper holding the legs and nobody having
# stopped it, is frozen (blocks1, 2026-11-23: 42 s from 1146 s, plan_none / shift_blocked every tick, taken for a HAT
# fault by the operator).  Three seconds is several of the stepper's slowest phases.
FROZEN_MS = 3000.0
HEARTBEAT_MS = 30000.0


def level_of(name: str) -> str:
    return "alert" if name in ALERT else "context" if name in CONTEXT else "count"


@dataclass
class Event:
    t_ms: float                 # Pi CLOCK_MONOTONIC ms
    name: str
    src: str                    # state | bench | diag | lite | video | host | tap
    leg: Optional[int] = None   # brain order (0 fl, 1 fr, 2 rl, 3 rr) -- see wire.SIM_TO_PHYS
    values: dict = field(default_factory=dict)
    policy: str = "note"

    def line(self) -> str:
        """One human line, the format `crawl events --follow` prints and the Monitor tool watches."""
        vals = " ".join(f"{k}={_fmt(v)}" for k, v in self.values.items())
        leg = f" leg[{sim_leg_name(self.leg)}]" if self.leg is not None else ""
        pol = " STOP-POLICY" if self.policy == "stop" else ""
        return f"t={self.t_ms / 1000.0:.2f}s {self.name}{leg} {vals}{pol}".rstrip()

    @property
    def level(self) -> str:
        return level_of(self.name)

    def as_dict(self) -> dict:
        return {"t_ms": self.t_ms, "name": self.name, "level": self.level, "src": self.src, "leg": self.leg,
                "values": self.values, "policy": self.policy}


def _fmt(v) -> str:
    if isinstance(v, float):
        return f"{v:.4g}"
    if isinstance(v, (list, tuple)):
        return "[" + ",".join(_fmt(x) for x in v) + "]"
    return str(v)


def _num(x, default=0.0) -> float:
    try:
        return float(x)
    except (TypeError, ValueError):
        return default


def _total(x) -> float:
    if isinstance(x, (list, tuple)):
        return sum(_num(v) for v in x)
    return _num(x)


class StallWatch:
    """The stepper's stall rule (PoseSequencer StallSense, 2026-11-23), reimplemented on the 50 Hz state feed so the
    two can be compared (plan §7, stage 0 gate).  Filtered current (tau ticks) against its running median; ratio x
    median held `ticks` frames is a stall; it ends under half the threshold.  'Moving' here is the feed's own view: a
    brain mode, not stopped, and the commanded pulses changed in the last 5 frames.  The stepper's 'moving' is its
    phase (shift, lift, swing, lower), which the feed cannot see; that is the one deliberate difference."""

    def __init__(self, ratio=5.0, ticks=10, tau=10.0, eta=0.0005, warm=250, max_ticks=1500, still_frames=5):
        self.ratio, self.ticks, self.tau, self.eta, self.warm, self.max_ticks = ratio, ticks, tau, eta, warm, max_ticks
        self.still_frames = still_frames
        self.i_f = None
        self.med = 0.0
        self.n = 0
        self.run = 0
        self.on = False
        self.ep = 0
        self.peak = 0.0
        self.t_on = 0.0
        self.last_us = None
        self.since_move = 10 ** 9
        self.episodes = 0

    def step(self, row: dict) -> list:
        """One state-feed row -> 0, 1 or 2 events (stall_on / stall_off)."""
        out = []
        i = row.get("i_a")
        us = row.get("us")
        if us is not None:
            if self.last_us is not None and us != self.last_us:
                self.since_move = 0
            else:
                self.since_move += 1
            self.last_us = us
        if i is None:
            return out
        i = float(i)
        self.i_f = i if self.i_f is None else self.i_f + (i - self.i_f) / max(1.0, self.tau)
        t = float(row.get("t", 0))
        moving = (row.get("mode") in BRAIN_MODES and not row.get("stopped", False)
                  and self.since_move < self.still_frames)
        if not moving:
            if self.on:
                out.append(self._off(t, "not moving"))
            self.run = 0
            return out
        if self.on:
            self.peak = max(self.peak, self.i_f)
            self.ep += 1
            if self.i_f < 0.5 * self.ratio * self.med:
                out.append(self._off(t, "current back"))
            elif self.ep > self.max_ticks:
                out.append(self._off(t, "relearn"))
                self.n, self.med = 0, 0.0
            return out
        self.n += 1
        if self.n <= self.warm:
            self.med += (self.i_f - self.med) / self.n
            self.run = 0
            return out
        thr = self.ratio * self.med
        if self.i_f <= thr:
            self.med *= (1.0 + self.eta) if self.i_f > self.med else (1.0 - self.eta)
            self.run = 0
            return out
        self.run += 1
        if self.run < self.ticks:
            return out
        self.on, self.ep, self.peak, self.t_on = True, self.run, self.i_f, t
        self.episodes += 1
        out.append(Event(t, "stall_on", "state", values={
            "i_f": round(self.i_f, 3), "median": round(self.med, 3), "thr": round(thr, 3), "n": self.episodes}))
        return out

    def relearn(self):
        """Forget the median: the legs changed hands.  In blocks1 the median learned over the rhythm walker's strained
        minutes (1.05 A) was still 0.34 A fifty seconds after the hand-over, against the stepper's own 0.24 A, and the
        watcher missed the two stalls the stepper counted there.  The stepper's median learns only while it moves."""
        self.n, self.med, self.run, self.on = 0, 0.0, 0, False

    def _off(self, t, why) -> Event:
        self.on, self.run = False, 0
        return Event(t, "stall_off", "state", values={
            "dur_s": round((t - self.t_on) / 1000.0, 2), "peak": round(self.peak, 3), "why": why})


class Watchers:
    """All of plan §4's events.  Feed rows to on_state / on_bench / on_diag / on_lite / on_video / on_host and call
    clock(t_ms) now and then (for the events that fire on silence).  Every method returns a list of Events."""

    def __init__(self, stepper_params: Optional[dict] = None, policy: Optional[dict] = None,
                 camera_expected: bool = False, refractory_ms: float = 1000.0,
                 heartbeat_ms: float = HEARTBEAT_MS, frozen_ms: float = FROZEN_MS):
        p = stepper_params or {}
        ratio = _num(p.get("stall_ratio"), 0.0) or 5.0
        self.stall = StallWatch(ratio=ratio, ticks=int(_num(p.get("stall_ticks"), 10)),
                                tau=_num(p.get("stall_tau_ticks"), 10.0), eta=_num(p.get("stall_eta"), 0.0005))
        self.sag_thr = _num(p.get("sag_m"), 0.0) or 0.015
        self.policy = dict(DEFAULT_POLICY, **(policy or {}))
        self.refractory_ms = refractory_ms
        self.camera_expected = camera_expected
        self._last_fire = {}
        self._seq = {}
        # state-feed edges
        self._hat = None
        self._stopped = None
        self._mode = None
        # bench-frame edges
        self._at_limit = set()
        self._clamped_n = 0
        self._low_v = False
        self._bench_t = None
        # diag edges
        self._ps_prev = None
        self._sag_on = False
        self._land_t = None
        self._land_n = None
        self._no_land = False
        self._silent = deque()          # (t_ms, [held-silent ticks per leg])
        self._silent_on = [False] * 4
        self._walker = None
        self._engage = None
        self.leg_now = None             # the stepper's leg and phase from the latest diag, for attributing feed events
        self.phase_now = None
        # lite diag
        self._lite_n = {}
        # video
        self._video_t = None
        self._cam_dead = False
        self.t_now = 0.0
        # cmd_frozen: the commanded pulses, when they last changed, and the brain's tick count when they did
        self.frozen_ms = frozen_ms
        self._us = None
        self._us_t = None
        self._ticks = None
        self._ticks_at_us = None
        self._frozen = False
        self._sb_at_us = None
        # heartbeat: the latest of everything it reports, and the current since the last beat
        self.heartbeat_ms = heartbeat_ms
        self._beat_t = None
        self._i_sum, self._i_n, self._i_max = 0.0, 0, 0.0
        self._vbat = None
        self._landings = None
        self._seen = {"state": 0, "bench": 0, "diag": 0}

    # ---- plumbing ------------------------------------------------------------------------------------------------
    def _ev(self, ev: Event, refractory: bool = True) -> list:
        key = (ev.name, ev.leg)
        if refractory and ev.t_ms - self._last_fire.get(key, -1e18) < self.refractory_ms:
            return []
        self._last_fire[key] = ev.t_ms
        ev.policy = self.policy.get(ev.name, "note")
        return [ev]

    def _gap(self, src: str, seq, t) -> list:
        if not isinstance(seq, (int, float)):
            return []
        seq = int(seq)
        prev = self._seq.get(src)
        self._seq[src] = seq
        if prev is not None and seq > prev + 1:
            return self._ev(Event(t, "gap", src, values={"src": src, "missing": seq - prev - 1,
                                                         "from": prev, "to": seq}), refractory=False)
        return []

    # ---- the 50 Hz state feed ------------------------------------------------------------------------------------
    def on_state(self, row: dict) -> list:
        t = _num(row.get("t"))
        self.t_now = max(self.t_now, t)
        out = self._gap("state", row.get("seq"), t)
        hr = row.get("hat_resets")
        if isinstance(hr, (int, float)):
            if self._hat is not None and hr > self._hat:
                out += self._ev(Event(t, "hat_reset", "state", values={"count": int(hr)}), refractory=False)
            self._hat = hr
        st, md = bool(row.get("stopped", False)), row.get("mode")
        if self._stopped is not None and st != self._stopped:
            out += self._ev(Event(t, "stopped" if st else "resumed", "state", values={"mode": md}), refractory=False)
        if self._mode is not None and md != self._mode:
            out += self._ev(Event(t, "mode", "state", values={"from": self._mode, "to": md}), refractory=False)
        self._stopped, self._mode = st, md
        self._seen["state"] += 1
        i = row.get("i_a")
        if isinstance(i, (int, float)):
            self._i_sum += float(i)
            self._i_n += 1
            self._i_max = max(self._i_max, float(i))
        out += self._frozen_step(row.get("us"), t, st, md)
        for ev in self.stall.step(row):
            if ev.name == "stall_on":
                ev.leg = self.leg_now
                ev.values["stepper_phase"] = self.phase_now
            out += self._ev(ev, refractory=False)
        return out

    def _frozen_step(self, us, t, stopped, mode) -> list:
        """cmd_frozen / cmd_thawed from the feed's commanded pulses.  Fires only while the brain is still ticking (its
        diag tick count moved since the pulses last changed, when a diag is attached), the stepper holds the legs, the
        mode is a brain mode and nobody has stopped the robot: a stopped robot and a dead brain are their own events."""
        if us is None:
            return []
        out = []
        if self._us is None or us != self._us:
            if self._frozen:
                out += self._ev(Event(t, "cmd_thawed", "state", values={
                    "frozen_s": round((t - self._us_t) / 1000.0, 1)}), refractory=False)
                self._frozen = False
            self._us, self._us_t, self._ticks_at_us = us, t, self._ticks
            self._sb_at_us = _total((self._ps_prev or {}).get("shift_blocked"))
            return out
        if self._frozen or stopped or mode not in BRAIN_MODES:
            if stopped or mode not in BRAIN_MODES:
                self._us_t = t                        # the clock restarts when the brain gets the legs back
            return out
        engaged = self._engage is not None and self._engage >= 0.99
        ticking = self._ticks is None or self._ticks_at_us is None or self._ticks > self._ticks_at_us
        if engaged and ticking and t - self._us_t >= self.frozen_ms:
            self._frozen = True
            ps = self._ps_prev or {}
            out += self._ev(Event(t, "cmd_frozen", "state", leg=self.leg_now, values={
                "s": round((t - self._us_t) / 1000.0, 1), "phase": self.phase_now,
                "shift_blocked_d": round(_total(ps.get("shift_blocked")) - _num(self._sb_at_us), 0),
                "landings": ps.get("landings"),
                "brain_ticks_d": None if self._ticks is None or self._ticks_at_us is None
                else int(self._ticks - self._ticks_at_us)}), refractory=False)
        return out

    def heartbeat(self, t_ms: float) -> list:
        """One line every heartbeat_ms on the live stream, whatever happens: silence on the stream then means a broken
        watch, never a quiet robot (blocks1: the watch was blind for 14 minutes and looked quiet)."""
        if self._beat_t is None:
            self._beat_t = t_ms
            return []
        if t_ms - self._beat_t < self.heartbeat_ms:
            return []
        dt_s = (t_ms - self._beat_t) / 1000.0
        self._beat_t = t_ms
        rows = dict(self._seen)
        self._seen = {k: 0 for k in self._seen}
        i_mean = self._i_sum / self._i_n if self._i_n else None
        imax = self._i_max if self._i_n else None
        self._i_sum, self._i_n, self._i_max = 0.0, 0, 0.0
        return self._ev(Event(t_ms, "heartbeat", "tap", values={
            "mode": self._mode, "stopped": self._stopped, "walker": self._walker, "engage": self._engage,
            "landings": self._landings, "i_mean": None if i_mean is None else round(i_mean, 2),
            "i_max": None if imax is None else round(imax, 2), "vbat": self._vbat,
            "hz_state": round(rows["state"] / dt_s, 1), "hz_bench": round(rows["bench"] / dt_s, 1),
            "hz_diag": round(rows["diag"] / dt_s, 1), "frozen": self._frozen}), refractory=False)

    # ---- the 10 Hz bench frame -----------------------------------------------------------------------------------
    def on_bench(self, f: dict) -> list:
        t = _num(f.get("t_mono_ms"))
        self.t_now = max(self.t_now, t)
        # Loss is judged by the frame's own clock, not its seq: benchd numbers its `status` replies with the same
        # counter, so every status poll (the run controller polls) leaves a hole in the published seq (blocks1: 4584
        # "missing" frames, 9.6 Hz received, no interval over 150 ms).
        out = []
        if self._bench_t is not None and t - self._bench_t > 300.0:
            out += self._ev(Event(t, "gap", "bench", values={"src": "bench", "silent_ms": round(t - self._bench_t)}),
                            refractory=False)
        self._bench_t = t
        self._seen["bench"] += 1
        if isinstance(f.get("vbat"), (int, float)) and f.get("vbat") > 0:
            self._vbat = f.get("vbat")
        for s in f.get("servos") or []:
            ch, lim = s.get("ch"), _num(s.get("at_limit_s"))
            if lim > 1.0 and ch not in self._at_limit:
                self._at_limit.add(ch)
                out += self._ev(Event(t, "at_limit", "bench", values={"ch": ch, "s": round(lim, 2),
                                                                      "us": s.get("current_us")}), refractory=False)
            elif lim <= 0.0:
                self._at_limit.discard(ch)
        br = f.get("brain") or {}
        cm = int(_num(br.get("clamped_mask"), 0)) if isinstance(br, dict) else 0
        self._clamped_n = self._clamped_n + 1 if cm else 0
        if self._clamped_n == 5:
            chans = [c for c in range(12) if cm >> c & 1]
            out += self._ev(Event(t, "clamped", "bench", values={"channels": chans}))
        # Near benchd's own limit (it limps under 6.4 V held 1 s), re-armed above 6.7 V.  A 6.6 V threshold fired 32
        # times in blocks1: the pack sags there under every strained stride.
        v, low = f.get("vbat"), bool(f.get("low_battery", False))
        vv = v if isinstance(v, (int, float)) and v > 0 else None
        if (low or (vv is not None and vv < 6.45)) and not self._low_v:
            self._low_v = True
            out += self._ev(Event(t, "vbat_dip", "bench", values={"vbat": v, "low_battery": low}),
                            refractory=False)                   # the hysteresis already stops chatter
        elif self._low_v and not low and vv is not None and vv > 6.7:
            self._low_v = False
        return out

    # ---- the stepper's diag (brain_diag rows: {"t": s, "ticks", "mods": {...}}) ----------------------------------
    def on_diag(self, row: dict) -> list:
        t = _num(row.get("t")) * 1000.0
        self.t_now = max(self.t_now, t)
        mods = row.get("mods") or {}
        out = []
        self._seen["diag"] += 1
        if isinstance(row.get("ticks"), (int, float)):
            self._ticks = row.get("ticks")
        ws = mods.get("walker_select")
        if isinstance(ws, dict):
            inc = ws.get("incumbent")
            if self._walker is not None and inc != self._walker:
                out += self._ev(Event(t, "walker", "diag", values={"from": self._walker, "to": inc}), refractory=False)
            self._walker = inc
        ps = mods.get("pose_sequencer")
        if not isinstance(ps, dict):
            return out
        leg = ps.get("leg")
        self.leg_now = int(leg) if isinstance(leg, (int, float)) and 0 <= leg < 4 else None
        self.phase_now = ps.get("phase")
        eng = _num(ps.get("engage"))
        if self._engage is not None and eng != self._engage:
            out += self._ev(Event(t, "engage", "diag", values={"from": self._engage, "to": eng}), refractory=False)
            if (eng >= 0.99) != (self._engage >= 0.99):      # the stepper took or gave back the legs
                self.stall.relearn()
        self._engage = eng
        prev = self._ps_prev
        self._ps_prev = ps
        # sag: a planted corner falling while another leg is up (the stepper's own measure, its threshold)
        sag = ps.get("sag_now")
        if isinstance(sag, list) and sag:
            m = max(range(len(sag)), key=lambda k: _num(sag[k]))
            if _num(sag[m]) >= self.sag_thr and not self._sag_on:
                self._sag_on = True
                out += self._ev(Event(t, "sag", "diag", leg=m, values={"mm": round(_num(sag[m]) * 1000, 1),
                                                                     "lifted": sim_leg_name(self.leg_now)}))
            elif _num(sag[m]) < 0.5 * self.sag_thr:
                self._sag_on = False
        if prev is None:
            self._land_t, self._land_n = t, ps.get("landings")
            return out
        # the stepper's shadow stall count
        st, sp = ps.get("stall"), prev.get("stall")
        if isinstance(st, list) and isinstance(sp, list) and st and sp and _num(st[0]) > _num(sp[0]):
            lg = int(_num(st[6], -1)) if len(st) > 7 else -1
            ph = int(_num(st[7], -1)) if len(st) > 7 else -1
            out += self._ev(Event(t, "stall_shadow", "diag", leg=lg if 0 <= lg < 4 else None, values={
                "episodes": int(_num(st[0])), "phase": PHASES[ph] if 0 <= ph < 4 else ph,
                "i_f": round(_num(st[3]), 3), "median": round(_num(st[4]), 3)}), refractory=False)
        # per-leg counters the stepper books
        for key in ("creep", "miss_count"):
            a, b = ps.get(key), prev.get(key)
            if isinstance(a, list) and isinstance(b, list):
                for k in range(min(len(a), len(b), 4)):
                    if _num(a[k]) > _num(b[k]):
                        out += self._ev(Event(t, "creep" if key == "creep" else "missed", "diag", leg=k,
                                              values={"count": a[k]}))
        for key in ("hangs", "retreats", "obstacle_hits", "phase_timeouts", "edge_stuck", "shift_blocked"):
            if _total(ps.get(key)) > _total(prev.get(key)):
                out += self._ev(Event(t, key, "diag", leg=self.leg_now, values={"count": ps.get(key),
                                                                               "phase": self.phase_now}))
        # a held toe whose pad says "not bearing" for most of the last second
        hs = ps.get("touch_hold_silent")
        if isinstance(hs, list) and len(hs) == 4:
            self._silent.append((t, [_num(x) for x in hs]))
            while self._silent and t - self._silent[0][0] > 1000.0:
                self._silent.popleft()
            if len(self._silent) >= 2:
                t0, h0 = self._silent[0]
                span_ticks = max(1.0, (t - t0) / 20.0)
                for k in range(4):
                    frac = (hs[k] - h0[k]) / span_ticks
                    if frac >= 0.8 and not self._silent_on[k] and t - t0 >= 800.0:
                        self._silent_on[k] = True
                        out += self._ev(Event(t, "pad_silent", "diag", leg=k, values={"held_silent_frac": round(frac, 2)}))
                    elif frac < 0.2:
                        self._silent_on[k] = False
        # no landing for 5 s while the stepper holds the legs and nobody has stopped the robot
        n = ps.get("landings")
        self._landings = n
        if n != self._land_n:
            self._land_n, self._land_t, self._no_land = n, t, False
        elif eng >= 0.5 and not self._stopped and not self._no_land and t - self._land_t >= 5000.0:
            self._no_land = True
            out += self._ev(Event(t, "no_landing", "diag", leg=self.leg_now, values={
                "s": round((t - self._land_t) / 1000.0, 1), "phase": self.phase_now, "landings": n}))
        if eng < 0.5 or self._stopped:
            self._land_t = t
        return out

    # ---- the EPMs' lite diag: the brain's own surprise -------------------------------------------------------------
    def on_lite(self, module: str, d: dict, t_ms: float) -> list:
        n = self._lite_n.get(module, 0) + 1
        self._lite_n[module] = n
        last, ema = _num(d.get("last_tle")), _num(d.get("ema_tle"))
        if n < 50 or ema <= 0.0:
            return []
        # A spike against the module's own history AND past the module's own novelty bar (novelty_threshold_now, the
        # EPM's adaptive insertion gate): on the still robot the range EPM's TLE swung 4x around 0.001 under a bar
        # of 0.01, and that is not surprise.
        bar = _num(d.get("novelty_threshold_now"), 0.0)
        if last < 3.0 * ema or last < bar:
            return []
        key = ("surprise", module)                    # refractory per module, twice the usual period
        if t_ms - self._last_fire.get(key, -1e18) < 2.0 * self.refractory_ms:
            return []
        self._last_fire[key] = t_ms
        return self._ev(Event(t_ms, "surprise", "lite", values={"module": module, "tle": round(last, 4),
                                                                "ema": round(ema, 4), "x": round(last / ema, 1)}),
                        refractory=False)

    # ---- video and the host's sensor report ----------------------------------------------------------------------
    def on_video(self, hdr: dict, t_ms: float) -> list:
        # No gap check: the video socket is conflated by design, so a skipped seq is a frame the tap did not need.
        out = []
        self._video_t = t_ms
        if self._cam_dead:
            self._cam_dead = False
            out += self._ev(Event(t_ms, "cam_back", "video", values={"seq": hdr.get("seq")}), refractory=False)
        return out

    def on_host(self, sensors: dict, t_ms: float) -> list:
        cam = sensors.get("camera") if isinstance(sensors, dict) else None
        if isinstance(cam, dict) and self.camera_expected and not self._cam_dead:
            if not cam.get("up", False) or _num(cam.get("fps")) <= 0.0:
                self._cam_dead = True
                return self._ev(Event(t_ms, "cam_dead", "host", values={"up": cam.get("up"), "fps": cam.get("fps")}),
                                refractory=False)
        return []

    def clock(self, t_ms: float) -> list:
        """Silence-driven events.  Called by the tap about once a second with the Pi-clock estimate of now."""
        out = self.heartbeat(t_ms)
        if (self.camera_expected and not self._cam_dead and self._video_t is not None
                and t_ms - self._video_t > 2000.0):
            self._cam_dead = True
            out += self._ev(Event(t_ms, "cam_dead", "video", values={"silent_s": round((t_ms - self._video_t) / 1000, 1)}),
                            refractory=False)
        return out
