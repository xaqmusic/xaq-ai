"""The experiment spec (plan §10.1): what the experimenter asks for, checked the same way on the laptop and the robot.

Pure Python, no numpy or zmq: the robot's exp_session imports it with the system python3.

    {
      "config":     "<file in the launcher's allowlist>",         required
      "walker":     "stepper" | "rhythm",                         default stepper: the stepper owns the legs from tick 0
      "duration_s": 30,                                           1 .. the robot's cap (600 unless pi_host/calib/mission.json says less)
      "pose":       "stand",                                      the start pose and the pose the run returns to
      "params":     [["pose_sequencer", "tempo", 1.0], ...],      set while STOPPED, before the brain gets the legs
      "schedule":   [[20.0, "pose_sequencer", "tempo", 2.0], ...],sent at t seconds after the brain got the legs
      "end":        "stand" | "frozen",                           default stand
      "tilt_deg":   45,                                           freeze past this tilt (the dash's own guard is 80)
      "i_stop_a":   3.0,  "i_stop_s": 0.5,                        freeze on a bus current held this high this long
      "abort":      ["cmd_frozen", ...],                          laptop-side watcher events that end the run
      "until":      {"heading_deg": 8, "hold_s": 1.5},           end early ("arrived") once the stepper's heading readback is
                                                                  within heading_deg of its turn target for hold_s (a turn in place),
                    {"odom_m": 0.6}                               or once its own odometry has gone this far from where it began
                                                                  (one leg of the loop); either or both, the first to arrive ends it
      "brain":      "fresh" | "carry:<lineage>",                  default fresh (a newborn brain).  carry: load the lineage's latest
                                                                  saved brain at the start (none yet = a newborn that founds it) and
                                                                  save it at the end, however the run ends, while the brain lives
      "brain_mode": "learned" | "exact",                          default learned: each module's persist.episode is not loaded (the
                                                                  body was moved since the save); exact continues the saved episode
      "brain_drop": ["terrain_memory", ...],                      modules left fresh on a carry; default the maps (TerrainMemory,
                                                                  TouchMemory, ProxMemory: they live in the last run's odometry frame)
      "save_every_s": 0,                                          also save every N s during the run (0 = only at the end; the save
                                                                  holds the brain's lock, so measure it on the robot before using it)
      "scene":      "block 35 mm at 20 cm, robot square to it",   free text, for the record
      "note":       "..."                                         free text
    }

The hypothesis is NOT part of the spec: `crawl exp run --hypothesis FILE` keeps it beside the record, where the
digesters do not read it (plan §2).
"""
from __future__ import annotations

ROBOT_MAX_S = 600.0          # the robot's own cap; pi_host/calib/mission.json {"max_run_s": N} may only lower it.  200 -> 600 s by the operator, 2026-11-29 (ten-minute circuit bouts with one carried brain: flat-ground stepping draws little, the spikes come at a ledge).  60 -> 120 s by the operator, 2026-11-24 (the stepper crossed block 2 over two 60 s runs; one run tests it whole); 120 -> 200 s, 2026-11-26 (three 10 mm + escape runs ended by the deadline straddling block 2: what follows it was unseen)
DEFAULT_ABORT = ["cmd_frozen", "stall_on", "at_limit", "hat_reset", "vbat_dip", "gap", "zone_dead"]
STEPPER_ID = "pose_sequencer"
KEYS = {"id", "config", "walker", "duration_s", "pose", "params", "schedule", "end", "tilt_deg", "i_stop_a",
        "i_stop_s", "abort", "until", "scene", "note", "brain", "brain_mode", "brain_drop", "save_every_s"}
MAP_MODULES = ["terrain_memory", "touch_memory", "prox_memory"]   # brain_drop's default: odometry-frame maps


class SpecError(ValueError):
    pass


def _num(v, name, lo, hi) -> float:
    try:
        f = float(v)
    except (TypeError, ValueError):
        raise SpecError(f"{name} must be a number, got {v!r}")
    if not lo <= f <= hi:
        raise SpecError(f"{name} {f} outside {lo} .. {hi}")
    return f


def normalise(spec: dict, max_s: float = ROBOT_MAX_S) -> dict:
    """-> a complete spec with every default filled in, or SpecError naming the first problem."""
    if not isinstance(spec, dict):
        raise SpecError("the spec must be a JSON object")
    unknown = set(spec) - KEYS
    if unknown:
        raise SpecError(f"unknown field(s) {sorted(unknown)} (a hypothesis goes in its own file)")
    cfg = spec.get("config")
    if not isinstance(cfg, str) or not cfg.endswith(".json"):
        raise SpecError("config: a config file name (*.json) from the launcher's allowlist")
    walker = spec.get("walker", "stepper")
    if walker not in ("stepper", "rhythm"):
        raise SpecError("walker: 'stepper' or 'rhythm'")
    out = {
        "id": str(spec.get("id", "")),
        "config": cfg,
        "walker": walker,
        "duration_s": _num(spec.get("duration_s", 30), "duration_s", 1.0, max_s),
        "pose": str(spec.get("pose", "stand")),
        "end": spec.get("end", "stand"),
        "tilt_deg": _num(spec.get("tilt_deg", 45), "tilt_deg", 10.0, 80.0),
        "i_stop_a": _num(spec.get("i_stop_a", 3.0), "i_stop_a", 0.5, 6.0),
        "i_stop_s": _num(spec.get("i_stop_s", 0.5), "i_stop_s", 0.1, 5.0),
        "abort": list(spec.get("abort", DEFAULT_ABORT)),
        "scene": str(spec.get("scene", "")),
        "note": str(spec.get("note", "")),
    }
    if out["end"] not in ("stand", "frozen"):
        raise SpecError("end: 'stand' or 'frozen'")
    # The brain's lineage (2026-11-28): learning over experience needs one brain kept across runs.
    brain = spec.get("brain", "fresh")
    if brain != "fresh":
        name = brain[6:] if isinstance(brain, str) and brain.startswith("carry:") else ""
        if not (1 <= len(name) <= 40 and all(c.isalnum() or c in "_-" for c in name)):
            raise SpecError("brain: 'fresh' or 'carry:<lineage>' (letters, digits, _ and -, up to 40)")
    out["brain"] = brain
    out["brain_mode"] = spec.get("brain_mode", "learned")
    if out["brain_mode"] not in ("learned", "exact"):
        raise SpecError("brain_mode: 'learned' or 'exact'")
    drop = spec.get("brain_drop", MAP_MODULES)
    if not (isinstance(drop, list) and all(isinstance(d, str) for d in drop)):
        raise SpecError("brain_drop: a list of module ids")
    out["brain_drop"] = list(drop)
    out["save_every_s"] = _num(spec.get("save_every_s", 0), "save_every_s", 0.0, 600.0)
    if out["save_every_s"] and brain == "fresh":
        raise SpecError("save_every_s saves a lineage: it needs brain 'carry:<lineage>'")
    params = []
    for p in spec.get("params", []) or []:
        if not (isinstance(p, (list, tuple)) and len(p) == 3 and isinstance(p[0], str) and isinstance(p[1], str)):
            raise SpecError(f"params entries are [module, key, value], got {p!r}")
        params.append([p[0], p[1], _num(p[2], f"params {p[0]}.{p[1]}", -1e6, 1e6)])
    if walker == "stepper":
        # The stepper owns the legs from the first tick and nothing hands them back to the rhythm: engage 1, and
        # engage_follow 0 so the walker selection (if the config carries one) stays in shadow.  engage_min_tick 0: the
        # rhythm's 200-tick warm-up only feeds the hand-back pose, and the brain's ticks advance only while it actuates,
        # so the warm-up was 4 s of the rhythm walking after every resume (the robot, 2026-11-24, e02).
        # engage_stance 1, engage_ramp_ticks 1, engage_min_contacts 0: the stepper takes the legs on its first tick, at
        # full level, holding the stand the body is in (its own toes, feet_xz).  The rhythm's first commands swing all
        # four hips together at the slew cap; on the floor they browned out the Pi 2.5 s after resume while the ramp was
        # at 0.16 and the toe-load estimate was still counting up to three (floor1 e01, 2026-11-24).  The session has
        # just put the body in stand; the stepper's upright and belly checks still apply.  Operator: the robot begins
        # life as a stepper and goes to the walker only when confident.
        have = {(m, k) for m, k, _ in params}
        for k, v in (("engage", 1.0), ("engage_follow", 0.0), ("engage_min_tick", 0.0), ("engage_stance", 1.0),
                     ("engage_ramp_ticks", 1.0), ("engage_min_contacts", 0.0)):
            if (STEPPER_ID, k) not in have:
                params.append([STEPPER_ID, k, v])
        if any(m == STEPPER_ID and k == "engage" and v < 0.99 for m, k, v in params):
            raise SpecError("walker 'stepper' with pose_sequencer.engage below 1: say walker 'rhythm' instead")
    out["params"] = params
    sched = []
    for s in spec.get("schedule", []) or []:
        if not (isinstance(s, (list, tuple)) and len(s) == 4 and isinstance(s[1], str) and isinstance(s[2], str)):
            raise SpecError(f"schedule entries are [t_s, module, key, value], got {s!r}")
        t = _num(s[0], "schedule t_s", 0.0, out["duration_s"])
        if walker == "stepper" and s[1] == STEPPER_ID and s[2] in ("engage", "engage_follow"):
            raise SpecError("the schedule may not hand the legs over in a stepper experiment")
        sched.append([t, s[1], s[2], _num(s[3], f"schedule {s[1]}.{s[2]}", -1e6, 1e6)])
    out["schedule"] = sorted(sched, key=lambda s: s[0])
    until = spec.get("until")
    if until is not None:
        if (not isinstance(until, dict) or set(until) - {"heading_deg", "hold_s", "odom_m"}
                or not ({"heading_deg", "odom_m"} & set(until))):
            raise SpecError("until: {\"heading_deg\": N, \"hold_s\": S} and/or {\"odom_m\": M}")
        if walker != "stepper":
            raise SpecError("until reads the stepper's heading and odometry: walker 'stepper' only")
        u = {}
        if "heading_deg" in until:
            u["heading_deg"] = _num(until["heading_deg"], "until heading_deg", 1.0, 90.0)
            u["hold_s"] = _num(until.get("hold_s", 1.5), "until hold_s", 0.0, 30.0)
        elif "hold_s" in until:
            raise SpecError("until hold_s belongs to heading_deg")
        if "odom_m" in until:
            u["odom_m"] = _num(until["odom_m"], "until odom_m", 0.01, 5.0)
        until = u
    out["until"] = until
    for a in out["abort"]:
        if not isinstance(a, str):
            raise SpecError("abort: a list of event names")
    return out
