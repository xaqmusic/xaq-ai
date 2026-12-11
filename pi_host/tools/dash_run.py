"""dash_run — run a brain config on the robot from picrawler_dash (ON THE PI only).

The sequence, and why each step is where it is:

  pick     a config from the Godot launcher's own allowlist (launcher.gd), tagged
           ROBOT-FAITHFUL when its body_env says the sim fed it only inputs the robot can
           publish (HONEST_JOINTS).  Anything else runs partly blind on hardware.
  confirm  preflight checks, start pose, the servo lag benchd will apply.
  COUNTDOWN 10 s, abortable by any key.  NOTHING is sent to the robot before it ends: the
           countdown is the operator's chance to make sure the robot is placed and clear.
  prepare  stop the senses-only ogma-host service (it holds the inspector port) -> pose the
           robot in bench mode, pinging so the bench deadman stays quiet -> benchd to `dev`
           (which latches STOP) -> start ogma_host --actuate.  ⚠ ogma_host starts AFTER the
           mode change, so the brain is paused from its first tick: brain_run/arm.sh started
           it in bench mode, where it ticked ~12 s with its commands ignored.
  run      resume.  The run is AUTONOMOUS (operator, 2026-10-03): benchd recovers a HAT reset
           by itself — disarm, wait for the HAT, re-arm one channel at a time and RAMP to the
           run's start pose (benchd `recover.pose`; restoring the saved pulses brought back a
           hip1 pinned at its limit, and the robot circled), resume — and the
           dashboard shows a warning each time.  A tilt guard (80 deg, the operator's limit)
           STOPs the robot; benchd handles a lost brain stream (hold, then rescue) and low
           battery.  Pause -> HAT off -> move the robot -> HAT on -> SPACE resumes (benchd
           re-arms first).  SPACE is
           the dashboard's STOP/resume, on its own socket, independent of this thread.
  reset    R: stop -> benchd `pose.recall` of the start pose (control socket, STOPPED only).
           The body goes home; the brain stays paused, not reset, and SPACE resumes it once
           the pose has landed — the robot version of the sim's body reset after a fall.
  end      stop -> SIGTERM ogma_host -> bench mode -> rescue pose -> restart ogma-host.

Port doc SPEC §1.1, as amended by the operator 2026-10-03: the brain may be started from
this Pi-local console, through benchd's LOOPBACK control socket.  Nothing on the network,
the laptop's Godot dashboard included, has a path to start a brain or set the run mode —
and this module refuses to run unless the control socket answers on 127.0.0.1.
"""
from __future__ import annotations

import json
import math
import os
import re
import signal
import subprocess
import threading
import time
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Callable, Optional

try:
    import zmq
except ImportError:  # the monitoring dash degrades without it; running needs it
    zmq = None

REPO = Path(__file__).resolve().parents[2]
CONFIG_DIR = REPO / "godot_host/project/addons/ami_ogma/configs"
LAUNCHER_GD = REPO / "godot_host/project/scripts/launcher.gd"
# SERVO SPEED (2026-10-10).  A config declares its servo speed for the sim in body_env
# (OGMA_PICRAWLER_MAX_SERVO_SPEED, rad/s).  On the robot the same speed is benchd's brain slew, in
# us per 50 Hz tick at the MEASURED us/rad, so one number drives both.  P-e·h0's 3.668 rad/s is
# the deployed 40 us/tick.  The slew is a brownout lever, so it is set only for the run (in bench
# mode, before the brain mode: benchd refuses limits.set while the brain holds the servos) and the
# previous value is restored at cleanup.
TICK_HZ = 50.0
try:
    US_PER_RAD = float(json.loads((REPO / "pi_host/calib/sensors.json").read_text())["servo"]["us_per_rad"])
except (OSError, ValueError, KeyError):
    US_PER_RAD = 545.2
OGMA_HOST = REPO / "pi_host/build/ogma_host"
LOG_DIR = REPO / "pi_host/log"

COUNTDOWN_S = 10.0
TILT_LIMIT_DEG = 80.0                         # operator, 2026-10-03: 60 was too tight
TILT_LIMIT_UP_Y = math.cos(math.radians(TILT_LIMIT_DEG))
BENCH_PORT, CTL_PORT, CMD_PORT = 5590, 5593, 5594
BRAIN_PORT = 7400                             # ogma_host's inspector control port
SPEED_STEP_RAD_S = 0.25                       # the live servo-speed keys' step
PERIOD_STEP_TICKS = 5                         # the live LPG-period keys' step
PERIOD_MIN, PERIOD_MAX = 20, 120

# ---- PACE, a meta-control (operator, 2026-10-31): one slider for "a faster or slower gait", until a pace error
# learns it.  pace p in [0, 1] moves the LPG period over the span the 2026-10-26 speed map swept (90 -> 30 ticks:
# 4.9 -> 7.0 cm/s at stroke 1.0 in the sim) and moves the stroke with it, as a fraction of the config's own stroke,
# so the config's point is exactly reproduced at its own pace.  Servo speed stays its own control (a hardware and
# brownout matter).  The same mapping lives in the sim's tuning panel (motor_epm_panel.gd).
PACE_PERIOD_SLOW, PACE_PERIOD_FAST = 90.0, 30.0
PACE_STROKE_SLOPE = 0.5                             # stroke = stroke_cfg * (1 + slope * (p - p_cfg))
PACE_STROKE_MIN, PACE_STROKE_MAX = 0.4, 1.2
PACE_STEP = 0.1


def pace_from_period(period: float) -> float:
    """The pace at which the period mapping gives this period, clamped to [0, 1]."""
    p = (PACE_PERIOD_SLOW - float(period)) / (PACE_PERIOD_SLOW - PACE_PERIOD_FAST)
    return min(1.0, max(0.0, p))


def pace_targets(p: float, period_cfg: float, stroke_cfg: float) -> tuple[float, float]:
    """(period_ticks, stroke_gain) for pace p, given the config's own period and stroke."""
    p = min(1.0, max(0.0, p))
    period = round(PACE_PERIOD_SLOW - (PACE_PERIOD_SLOW - PACE_PERIOD_FAST) * p)
    stroke = stroke_cfg * (1.0 + PACE_STROKE_SLOPE * (p - pace_from_period(period_cfg)))
    return float(min(PERIOD_MAX, max(PERIOD_MIN, period))), float(min(PACE_STROKE_MAX, max(PACE_STROKE_MIN, stroke)))
LIVE_SLEW_MIN, LIVE_SLEW_MAX = 20, 60               # benchd's slew.set band (kLiveSlewMin/Max)


# ---- LIVE BRAIN PARAMETERS (operator, 2026-10-23: "make all parameters like this dynamically adjustable so higher
# level brain loops can leverage them").  One row per knob the dash can turn through ogma_host's set_param, live
# during a run or set for the next one.  A param listed here must be HotMutable AND re-read every tick by its
# module (hip2_tuck_target is not: it is read once at rest capture).  `requires` = a config param that must be
# > 0 for the knob to exist (the target height means nothing with the learner off).
@dataclass(frozen=True)
class Tunable:
    name: str
    label: str
    module_type: str
    key: str
    step: float
    lo: float
    hi: float
    unit: str
    scale: float = 1.0                      # display = value * scale
    default: Optional[float] = None         # the module's default, when the config does not set it
    requires: Optional[str] = None
    sign: float = 1.0                       # param = sign * value (the lift is a magnitude; hip2 up is negative)
    pair_key: Optional[str] = None          # a second param moved in proportion, at the config's own ratio


TUNABLES = {
    "period": Tunable("period", "LPG period", "LoadPhaseGait", "period_ticks", PERIOD_STEP_TICKS,
                      PERIOD_MIN, PERIOD_MAX, "ticks", default=70.0),
    # The hip stroke's amplitude (the forward push), also the second handle of the pace meta-control.
    "stroke": Tunable("stroke", "stroke", "MotorEPMv2", "stroke_gain", 0.05, PACE_STROKE_MIN, PACE_STROKE_MAX, "",
                      default=0.7),
    "height": Tunable("height", "belly target", "MotorEPMv2", "tuck_learn_target_m", 0.005, 0.030, 0.100, "mm",
                      scale=1000.0, default=0.065, requires="tuck_learn_rate",
                      # a config with the learned stance press moves its target with the height learner's (one belly
                      # target, two learners); a config without press_target_m is not paired
                      pair_key="press_target_m"),
    # Swing lift (operator, 2026-10-23: swinging toes brush the floor): the femur half of the phase-shaped swing
    # lift, as a magnitude, with the knee half moved at the config's knee/femur ratio.  Read every tick.
    "lift": Tunable("lift", "swing lift", "MotorEPMv2", "leg_phase_lift_hip2", 0.05, 0.0, 0.9, "",
                    sign=-1.0, pair_key="leg_phase_lift_knee"),
    # Rear swing lift as a multiple of the front (operator 2026-10-25: rear legs bind on bars).  1 = off.
    "rlift": Tunable("rlift", "rear lift ×", "MotorEPMv2", "leg_phase_lift_rear_mult", 0.1, 0.5, 3.0, "", default=1.0),
    # The per-leg swing-lift learner's rate (plan 7.29): 0 = off, so the bench can A/B it within a run.
    "slearn": Tunable("slearn", "lift learner", "MotorEPMv2", "swing_learn_rate", 0.005, 0.0, 0.03, "",
                      requires="swing_learn_rising"),
    # ---- THE STEPPER (2026-11-21, the port of the two-walker stack).  All three are HotMutable and read every tick.
    # The stepper's tempo: its five rates as a multiple of the config's (operator 2026-11-21: "moving the tempo slider
    # does not, by itself, cause instability ... that can be deployed as a lever on the real robot").
    "tempo": Tunable("tempo", "stepper tempo", "PoseSequencer", "tempo", 0.1, 0.5, 3.0, "", default=1.0),
    # Who has the legs, by hand: 0 = the rhythm, 1 = the stepper.  With the selection on it overwrites this every tick.
    "legs": Tunable("legs", "legs", "PoseSequencer", "engage", 1.0, 0.0, 1.0, "", default=0.0),
    # The automatic selection's authority over the legs: 0 = by hand (the row above), 1 = the selection decides.
    "auto": Tunable("auto", "selection", "PoseSequencer", "engage_follow", 1.0, 0.0, 1.0, "", default=0.0),
}


def fmt_tunable(t: Tunable, v: Optional[float]) -> str:
    if v is None:
        return "—"
    if t.name == "period":
        return f"{v:.0f} ticks = {v / TICK_HZ:.2f} s/stride"
    if t.name == "lift":
        return f"{v:.2f}"
    if t.name == "slearn":
        return "off" if v <= 0 else f"{v:.3f}"
    if t.name == "rlift":
        return f"{v:.1f}"
    if t.name == "stroke":
        return f"{v:.2f}"
    if t.name == "tempo":
        return f"×{v:.1f}"
    if t.name == "legs":
        return "the stepper" if v >= 0.5 else "the rhythm"
    if t.name == "auto":
        return "automatic" if v >= 0.5 else "by hand"
    return f"{v * t.scale:.0f} {t.unit}"
VBAT_WARN = 7.0                               # limp is 6.4 sustained; belly-up draws ~1.5 A


# --------------------------------------------------------------------------- configs

@dataclass
class ConfigEntry:
    file: str
    path: Path
    name: str
    faithful: bool
    phase: str = ""
    speed_rad_s: Optional[float] = None    # body_env OGMA_PICRAWLER_MAX_SERVO_SPEED
    slew_us: Optional[int] = None          # the same speed as benchd's brain slew (us per tick)
    # S1 of the MicroDuck port: the senses the config switches on in the sim, as ogma_host
    # flags, so one config publishes the same channels on both.  body_env
    # OGMA_PICRAWLER_ULTRASONIC -> --range, _CAMERA_ROBOT -> --camera, _ODOM -> --odom
    # (--odom-scale from _ODOM_SCALE), _HONEST_VEL_EGO -> --vel-ego, _CMD_FK_SOURCE -> --cmd-fk,
    # _US_DEADZONE -> --range-deadzone, _FSR_CONTACT_COUNTS -> --fsr-contact.
    host_flags: tuple = ()
    # The LoadPhaseGait module's id and its configured period (ticks), for the live period keys.
    lpg_id: Optional[str] = None
    lpg_period: Optional[float] = None
    # name -> (module id, configured value) for every TUNABLES row this config has.
    tunables: dict = field(default_factory=dict)


def short_name(file: str) -> str:
    """The config's short name: the last '__' segment of its file stem (robot_p1, robot_p1_swl, hip2p030 ...), the
    name the ledger and the analysis use; the friendly metadata name rides beside it."""
    stem = file[:-5] if file.endswith(".json") else file
    return stem.split("__")[-1]


def allowlist(launcher_gd: Path = LAUNCHER_GD) -> list[str]:
    """The picrawler allowlist exactly as the Godot launcher shows it."""
    files, inside = [], False
    for line in launcher_gd.read_text().splitlines():
        if "_PICRAWLER_CONFIG_ALLOWLIST" in line and "[" in line:
            inside = True
            continue
        if inside:
            if line.strip().startswith("]"):
                break
            m = re.match(r'\s*"([^"]+\.json)"', line)
            if m:
                files.append(m.group(1))
    return files


# ---- the last run started from the dash (operator, 2026-10-23): the USR button repeats it ----
def last_run_path() -> Path:
    return LOG_DIR / "last_run.json"


def save_last_run(cfg: "ConfigEntry", pose: str, slew_us: Optional[int], lpg_period: Optional[float],
                  tune: Optional[dict]) -> None:
    """What the button needs to start the same run without the dash: the config FILE (looked up in the
    launcher's allowlist again at press time), the start pose and the operator's speed/period/knobs."""
    try:
        last_run_path().write_text(json.dumps({"file": cfg.file, "name": cfg.name, "pose": pose,
                                               "slew_us": slew_us, "lpg_period": lpg_period,
                                               "tune": dict(tune or {}), "saved": time.strftime("%Y-%m-%d %H:%M:%S")},
                                              indent=1))
    except OSError:
        pass


def load_last_run() -> Optional[dict]:
    try:
        d = json.loads(last_run_path().read_text())
        return d if isinstance(d, dict) and d.get("file") else None
    except (OSError, ValueError):
        return None


def config_tunables(doc: dict) -> dict:
    """{name: (module id, configured value)} for the TUNABLES rows present in a config."""
    out = {}
    mods = doc.get("modules", []) if isinstance(doc.get("modules"), list) else []
    for t in TUNABLES.values():
        for mod in mods:
            if not (isinstance(mod, dict) and mod.get("type") == t.module_type):
                continue
            params = mod.get("params") or {}
            try:
                if t.requires and not float(params.get(t.requires, 0) or 0) > 0:
                    break
                v = float(params[t.key]) if t.key in params else t.default
                if v is None:
                    break
                v = v * t.sign
                if t.pair_key and t.pair_key in params:   # (module id, value, pair/value ratio); a zero lift has no knob
                    if not v > 0:
                        break
                    out[t.name] = (str(mod.get("id", "")), v, float(params.get(t.pair_key, 0.0)) / v)
                    break
                if t.pair_key and t.name == "lift":       # the lift's knee half is part of the knob: no knee, no knob
                    break
            except (TypeError, ValueError):
                break
            out[t.name] = (str(mod.get("id", "")), v)
            break
    return out


def list_configs(config_dir: Path = CONFIG_DIR, launcher_gd: Path = LAUNCHER_GD) -> list[ConfigEntry]:
    out = []
    for f in allowlist(launcher_gd):
        p = config_dir / f
        try:
            doc = json.loads(p.read_text())
            md = doc.get("metadata", {})
        except (OSError, ValueError):
            continue                                    # listed but absent: not offered
        lpg_id, lpg_period = None, None
        for mod in doc.get("modules", []) if isinstance(doc.get("modules"), list) else []:
            if isinstance(mod, dict) and mod.get("type") == "LoadPhaseGait":
                lpg_id = str(mod.get("id", "")) or None
                try:
                    lpg_period = float((mod.get("params") or {}).get("period_ticks", 70))
                except (TypeError, ValueError):
                    lpg_period = None
                break
        be = md.get("body_env") or {}
        try:
            spd = float(be["OGMA_PICRAWLER_MAX_SERVO_SPEED"])
        except (KeyError, ValueError):
            spd = None
        flags: list[str] = []
        if str(be.get("OGMA_PICRAWLER_ULTRASONIC", "")) == "1":
            flags.append("--range")
            dz = str(be.get("OGMA_PICRAWLER_US_DEADZONE", "")).strip()
            if dz not in ("", "0", "0.0"):
                flags += ["--range-deadzone", dz]   # leg-occlusion deadzone (2026-10-25), as the sim reads it
        if str(be.get("OGMA_PICRAWLER_CAMERA_ROBOT", "")) == "1":
            flags.append("--camera")
            # The camera preview for the Godot bench dashboard's POV panel (operator 2026-10-27): the senses-only
            # service publishes it with --video on control port + 2 (7402); the run's ogma_host replaces that service
            # on the same ports, so without --video the dashboard went dark while the brain drove.  One frame copy per
            # camera frame, sent ZMQ_DONTWAIT and conflated: no wait in the tick.  Instrument only; the brain is unchanged.
            flags.append("--video")
        if str(be.get("OGMA_PICRAWLER_ODOM", "")) == "1":
            flags += ["--odom", "--odom-scale", str(be.get("OGMA_PICRAWLER_ODOM_SCALE", "2.0"))]
        if str(be.get("OGMA_PICRAWLER_HONEST_VEL_EGO", "")) == "1":
            flags.append("--vel-ego")
        if str(be.get("OGMA_PICRAWLER_FEET_JAC", "")) == "1":
            flags.append("--feet-jac")         # per-leg lift gains for the kinematics-aware press (2026-10-26)
        if str(be.get("OGMA_PICRAWLER_FEET_XZ", "")) == "1":
            flags.append("--feet-xz")          # toe positions for the support-gated lift-off (2026-10-26)
        if str(be.get("OGMA_PICRAWLER_CMD_FK_SOURCE", "")) == "1":
            flags.append("--cmd-fk")           # the commanded-FK corner sensor (gait audit 2026-10-13)
        if str(be.get("OGMA_PICRAWLER_TOE_Y", "")) == "1":
            flags.append("--toe-y")            # the calibrated toe tip's height for the touch modules (2026-11-02)
        if str(be.get("OGMA_PICRAWLER_LEG_MODEL", "")) == "1":
            flags.append("--leg-model")        # the body's leg model for the stepper's kinematics (2026-11-21)
        fc = str(be.get("OGMA_PICRAWLER_FSR_CONTACT_COUNTS", "")).strip()
        if fc not in ("", "200"):
            flags += ["--fsr-contact", fc]     # the count at which a foot is published as touching (2026-11-22); 200 = the host's default
        out.append(ConfigEntry(file=f, path=p, name=str(md.get("name", f)),
                               faithful=str(be.get("OGMA_PICRAWLER_HONEST_JOINTS", "")) == "1",
                               phase=str(md.get("phase_tag", "")), speed_rad_s=spd,
                               slew_us=int(round(spd * US_PER_RAD / TICK_HZ)) if spd else None,
                               host_flags=tuple(flags), lpg_id=lpg_id, lpg_period=lpg_period,
                               tunables=config_tunables(doc)))
    # Robot-faithful first; otherwise the launcher's own order.
    return sorted(out, key=lambda c: not c.faithful)


# --------------------------------------------------------------------------- I/O

class Rpc:
    """One ZMQ REQ socket with a timeout; recreated after any failure (a REQ that missed
    its reply is stuck by protocol).  Returns None instead of raising."""

    def __init__(self, port: int, host: str = "127.0.0.1", timeout_ms: int = 1000):
        self.port, self.host, self.timeout_ms = port, host, timeout_ms
        self._ctx = zmq.Context.instance() if zmq else None
        self._s = None

    def call(self, verb: str, **kw: Any) -> Optional[dict]:
        if not zmq:
            return None
        try:
            if self._s is None:
                s = self._ctx.socket(zmq.REQ)
                s.setsockopt(zmq.RCVTIMEO, self.timeout_ms)
                s.setsockopt(zmq.SNDTIMEO, self.timeout_ms)
                s.setsockopt(zmq.LINGER, 0)
                s.connect(f"tcp://{self.host}:{self.port}")
                self._s = s
            self._s.send_string(json.dumps({"verb": verb, **kw}))
            return json.loads(self._s.recv_string())
        except Exception:
            self.close()
            return None

    def close(self) -> None:
        if self._s is not None:
            self._s.close(0)
            self._s = None


class RobotIo:
    """Everything the controller does to the world.  Tests substitute a fake."""

    def __init__(self) -> None:
        self.bench = Rpc(BENCH_PORT)
        self.ctl = Rpc(CTL_PORT)            # loopback-only by benchd's bind address

    def new_ctl(self) -> "Rpc":
        """A second control socket, for the UI thread (REQ sockets are single-threaded)."""
        return Rpc(CTL_PORT)

    def brain_call(self, verb: str, port: int = BRAIN_PORT, timeout: float = 1.5, **kw: Any) -> Optional[dict]:
        """One request to ogma_host's inspector control port (newline JSON over TCP), on a fresh
        connection so the UI thread never shares a socket with the brain-diag poller.  `timeout` is not
        sent: a whole-brain save (instance_snapshot) takes longer than a diag read."""
        import socket
        try:
            with socket.create_connection(("127.0.0.1", port), timeout=timeout) as sock:
                sock.sendall((json.dumps({"verb": verb, **kw}) + "\n").encode())
                buf = b""
                while b"\n" not in buf:
                    c = sock.recv(65536)
                    if not c:
                        return None
                    buf += c
                return json.loads(buf.partition(b"\n")[0].decode())
        except (OSError, ValueError):
            return None

    def systemctl(self, action: str, unit: str) -> bool:
        r = subprocess.run(["sudo", "-n", "systemctl", action, unit],
                           stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=30)
        return r.returncode == 0

    def unit_active(self, unit: str) -> bool:
        r = subprocess.run(["systemctl", "is-active", "--quiet", unit], timeout=10)
        return r.returncode == 0

    def can_sudo(self) -> bool:
        return subprocess.run(["sudo", "-n", "true"], stdout=subprocess.DEVNULL,
                              stderr=subprocess.DEVNULL, timeout=10).returncode == 0

    # ---- run recording: the mic and the 50 Hz state feed, on CLOCK_MONOTONIC --------------
    def start_audio(self, path: Path):
        """arecord on the robot's USB mic (the device ogma_host's AudioCapture uses).  Returns
        a handle with stop() -> seconds recorded, or None if the mic could not be opened."""
        p = subprocess.Popen(["arecord", "-q", "-D", "plughw:CARD=Device,DEV=0", "-c", "1", "-f", "S16_LE",
                              "-r", "48000", str(path)], stderr=subprocess.PIPE)
        time.sleep(0.3)
        if p.poll() is not None:                      # exited at once: busy or absent
            return None

        class H:
            def stop(self_inner) -> float:
                p.send_signal(signal.SIGINT)          # arecord finalises the WAV header on SIGINT
                try:
                    p.wait(5)
                except subprocess.TimeoutExpired:
                    p.kill()
                return max(0.0, (path.stat().st_size - 44) / (2 * 48000)) if path.exists() else 0.0
        return H()

    def start_feed(self, path: Path):
        """benchd's 50 Hz state feed -> JSONL.  Returns a handle with stop() -> frames."""
        if not zmq:
            return None
        run = threading.Event(); run.set()
        count = [0]
        f = open(path, "w")

        def loop():
            sub = zmq.Context.instance().socket(zmq.SUB)
            sub.setsockopt(zmq.RCVTIMEO, 300); sub.setsockopt_string(zmq.SUBSCRIBE, "state ")
            sub.connect("tcp://127.0.0.1:5592")
            while run.is_set():
                try:
                    m = sub.recv_string()
                except zmq.Again:
                    continue
                f.write(m[6:] + "\n"); count[0] += 1
            sub.close(0)
        t = threading.Thread(target=loop, daemon=True); t.start()

        class H:
            def stop(self_inner) -> int:
                run.clear(); t.join(2); f.close()
                return count[0]
        return H()

    def host_exists(self) -> bool:
        return OGMA_HOST.exists()

    # ---- the brain's own state: the loop modules' diagnostics, 5 Hz, from the host's control port
    def start_brain_diag(self, path: Path, module_ids: list, port: int = 7400):
        """Polls ogma_host's control port (`module_diag`) for the given module ids every 200 ms
        and writes one JSON row per poll: {"t": monotonic s, "ticks": brain ticks, "mods": {id: diag}}.
        Returns a handle with stop() -> rows.  Exists because two floor runs of S3b (2026-10-12)
        had to be diagnosed from the servo pulses: nothing recorded what the loops were saying."""
        if not module_ids:
            return None
        import socket
        run = threading.Event(); run.set()
        count = [0]
        f = open(path, "w")

        def loop():
            sock = None; buf = b""
            def call(verb, **kw):
                nonlocal sock, buf
                if sock is None:
                    sock = socket.create_connection(("127.0.0.1", port), timeout=2.0); buf = b""
                sock.sendall((json.dumps({"verb": verb, **kw}) + "\n").encode())
                while b"\n" not in buf:
                    c = sock.recv(65536)
                    if not c:
                        raise OSError("control socket closed")
                    buf += c
                line, _, buf = buf.partition(b"\n")
                return json.loads(line.decode())
            while run.is_set():
                t0 = time.monotonic()
                try:
                    p = call("ping")
                    row = {"t": round(t0, 3), "ticks": p.get("ticks"), "mods": {}}
                    for mid in module_ids:
                        r = call("module_diag", id=mid)
                        # MotorEPMv2's diag is hundreds of keys; keep the gait-lever slice
                        # (leg phase, level gate, corner integrator, clearance, attitude).
                        if isinstance(r, dict) and mid == "motor_epm" and isinstance(r.get("diag"), dict):
                            keep = ("leg_phase", "level", "stroke_level", "tilt", "corner_err",
                                    "lift_scale", "clear_ema", "foot_y_cmd", "sc_off", "sag", "swing_frac",
                                    "hk_share", "clip_", "pre_", "c_mass", "amp_leg", "tle_leg",   # per-leg loop state
                                    "stuck_score", "stuck_gate_in", "current_",                                 # the push gates' inputs
                                    "tuck_", "belly_", "conf_", "selfcol_", "swing_", "track_",                                     # learned stance height, handover, keep-out
                                    "press_", "reach_", "hk_", "kin_")                                                                                     # the learned stance press (per leg) and its deficit
                            r = dict(r, diag={k: v for k, v in r["diag"].items() if k.startswith(keep)})
                        elif isinstance(r, dict) and isinstance(r.get("diag"), dict):
                            # The memories list their voxels (hundreds of rows) in every view; the log keeps the
                            # scalars and the short arrays (the last landings, the per-leg state), not the map.
                            r = dict(r, diag={k: v for k, v in r["diag"].items()
                                              if not (isinstance(v, list) and len(v) > 64)})
                        if r.get("status") == "ok":
                            row["mods"][mid] = r.get("diag", {})
                    f.write(json.dumps(row) + "\n"); f.flush(); count[0] += 1
                except (OSError, ValueError):
                    if sock is not None:
                        try: sock.close()
                        except OSError: pass
                    sock = None
                time.sleep(max(0.0, 0.2 - (time.monotonic() - t0)))
            if sock is not None:
                try: sock.close()
                except OSError: pass
            f.close()
        t = threading.Thread(target=loop, daemon=True); t.start()

        class H:
            def stop(self_inner) -> int:
                run.clear(); t.join(3)
                return count[0]
        return H()

    def spawn_host(self, cfg: Path, log_path: Path, extra: tuple = (), die_with_parent: bool = False):
        LOG_DIR.mkdir(parents=True, exist_ok=True)
        lf = open(log_path, "w")
        pre = None
        if die_with_parent:
            # exp_session (2026-11-23): the brain gets SIGTERM if the process that started it dies, however it dies,
            # and benchd in `dev` freezes the robot 200 ms after the brain goes quiet.  The dash keeps the default.
            def pre():
                import ctypes
                ctypes.CDLL("libc.so.6", use_errno=True).prctl(1, signal.SIGTERM)     # PR_SET_PDEATHSIG
        # Own session: Ctrl-C in the dashboard must not reach the brain mid-run; the end
        # sequence stops it deliberately.
        return subprocess.Popen(
            [str(OGMA_HOST), "--config", str(cfg), "--imu", "--brain-inputs",
             "--actuate", f"tcp://127.0.0.1:{CMD_PORT}", "--listen", "0.0.0.0", "--rt",
             "--dump-inputs", "50", "--dump-actions", *extra],
            cwd=str(REPO), stdout=lf, stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL,
            start_new_session=True, preexec_fn=pre)

    def now(self) -> float:
        return time.monotonic()

    def sleep(self, s: float) -> None:
        time.sleep(s)


# --------------------------------------------------------------------------- preflight

@dataclass
class Check:
    ok: bool
    text: str
    blocking: bool = True


def preflight(io, pose: str, camera: bool = False) -> list[Check]:
    out: list[Check] = []
    ctl = io.ctl.call("mode.get")
    out.append(Check(ctl is not None and ctl.get("ok", False),
                     "benchd control socket answers on 127.0.0.1 (run ON the robot)"
                     if ctl else "no benchd control socket on 127.0.0.1:5593 — run this on the robot, "
                     "with benchd started with --ctl-port (pi_host/systemd/ogma-benchd.service)"))
    st = io.bench.call("status")
    ok = st is not None and st.get("ok", True)
    out.append(Check(ok, "benchd reachable" if ok else "benchd unreachable on :5590"))
    if not ok:
        return out
    out.append(Check(st.get("brain") is not None,
                     "benchd has the brain command path (--cmd-port)" if st.get("brain") is not None
                     else "benchd has NO brain command path — needs --state-pub 5592 --cmd-port 5594 --ctl-port 5593"))
    out.append(Check(st.get("mode") == "bench",
                     f"benchd in bench mode" if st.get("mode") == "bench"
                     else f"benchd is in '{st.get('mode')}' mode — another run may be live"))
    out.append(Check(not st.get("stopped"),
                     "benchd not STOPPED" if not st.get("stopped")
                     else f"benchd is STOPPED ({st.get('stop_why')}) — SPACE in monitoring resumes, then R re-checks"))
    imu = st.get("imu") or {}
    out.append(Check(bool(imu.get("ok")) and bool(imu.get("up_fused")),
                     "benchd has attitude (the tilt guard can see)" if imu.get("ok")
                     else "benchd has no IMU — the tilt guard would be blind; sudo systemctl restart ogma-benchd"))
    vb = float(st.get("vbat", 0.0))
    out.append(Check(not st.get("low_battery") and vb > 6.4,
                     f"battery {vb:.2f} V" + (" — LOW: belly-up draws ~1.5 A, limp is 6.4 V" if vb < VBAT_WARN else ""),
                     blocking=bool(st.get("low_battery")) or vb <= 6.4))
    lag = st.get("servo_lag_alpha")
    out.append(Check(True, f"servo output lag in brain modes: set by benchd --servo-lag-alpha "
                           f"(frame reports {lag} now; it applies once in dev)", blocking=False))
    poses = (io.bench.call("pose.list") or {}).get("poses", [])
    out.append(Check(pose in poses, f"start pose '{pose}' saved" if pose in poses
                     else f"no saved pose '{pose}'"))
    out.append(Check(io.host_exists(), "ogma_host built" if io.host_exists()
                     else f"{OGMA_HOST} missing — build with PI_HOST_BUILD_BRAIN=ON"))
    out.append(Check(io.can_sudo(), "passwordless sudo (to stop/start the ogma-host service)"
                     if io.can_sudo() else "sudo -n fails — cannot stop the ogma-host service"))
    if camera:
        out.append(camera_check(io))
    return out


def camera_check(io) -> Check:
    """For a config that runs the camera: is the senses-only service's camera delivering frames NOW?  From
    2026-11-22 a loose ribbon left eight runs with 0 frames while the host said "camera=up" (live harness plan
    §4.1).  The senses service holds the camera until the run's host replaces it, so its host_sensors report is the
    camera the run will get.  Not blocking: the stepper does not need vision, but a run without it should be chosen."""
    r = io.brain_call("host_sensors")
    cam = (r or {}).get("camera") if isinstance(r, dict) else None
    if not isinstance(cam, dict):
        return Check(False, "camera: no report from the senses service on :7400 (is ogma-host running?)",
                     blocking=False)
    fps = float(cam.get("fps") or 0.0)
    if cam.get("up") and fps > 0.0:
        return Check(True, f"camera delivering frames ({fps:.1f} fps)", blocking=False)
    return Check(False, f"camera NOT delivering frames (up={cam.get('up')}, {fps:.1f} fps) — "
                        "check the ribbon (power off), reboot, rpicam-hello --list-cameras", blocking=False)


# --------------------------------------------------------------------------- controller

@dataclass
class RunState:
    phase: str = "idle"           # idle countdown prepare running ending done aborted
    detail: str = ""
    countdown_left: float = 0.0
    started_at: float = 0.0       # monotonic, when the brain got the servos
    events: list = field(default_factory=list)
    log_path: Optional[Path] = None
    hat_resets: int = 0           # HAT outages seen during this run
    hat_warning: str = ""         # the latest, shown persistently on the run panel
    recovering: bool = False
    belly_mm: Optional[float] = None
    tilt_deg: Optional[float] = None
    vbat: Optional[float] = None
    stopped: Optional[bool] = None
    slew_us: Optional[int] = None         # the brain's live servo slew (benchd), when known
    lpg_period: Optional[float] = None    # the live LoadPhaseGait period, when set or known
    tuned: dict = field(default_factory=dict)   # TUNABLES name -> live value
    synced: Optional[bool] = None         # the end-of-run flush to the SD card: None = not yet, True = safe to power off


class RunController:
    def __init__(self, io, cfg: ConfigEntry, pose: str = "stand",
                 countdown_s: float = COUNTDOWN_S, ready_extra_s: float = 4.0,
                 run_mode: str = "autonomous", slew_us: Optional[int] = None,
                 lpg_period: Optional[float] = None, tune: Optional[dict] = None):
        self.io, self.cfg, self.pose, self.run_mode = io, cfg, pose, run_mode
        # The operator's speed and period from the dash (set between runs or carried over from the last
        # one), else the config's.  The period is hot-patched once the brain is up, before RESUME.
        self.slew_target: Optional[int] = slew_us or cfg.slew_us
        self.period_target: Optional[float] = lpg_period if lpg_period is not None else cfg.lpg_period
        # Every other TUNABLES row: the operator's value for this run, else the config's.
        self.tune_targets: dict = {n: v for n, v in (tune or {}).items() if n in cfg.tunables and n != "period"}
        # Set once the run's tunables have been sent to the brain (just before RESUME).  Until then a key press only
        # changes the target that will be sent; after, it goes live.  (2026-10-24: presses during "prepare" reached
        # the brain, then the start step overwrote the dash's record with the config's value — the TUNE line showed
        # 0.30 for a minute while the motor ran 0.40.)
        self._tune_applied = False
        self.countdown_s, self.ready_extra_s = countdown_s, ready_extra_s
        self.st = RunState()
        self._abort = threading.Event()        # before the brain has the servos: abort
        self._end = threading.Event()          # operator asked to end the run
        self._host = None
        self._svc_was_active = False
        self._slew_restore: Optional[int] = None
        self._thread: Optional[threading.Thread] = None
        self.resets = 0
        # The end sequence runs exactly once, from whichever thread gets there first: the
        # controller after E, or the dashboard's fallback if the controller does not respond.
        self._cleanup_lock = threading.Lock()
        self._cleanup_started = False
        # ⚠ EVERY STEP IS WRITTEN TO DISK.  The first dash-launched run (2026-10-03) ignored E
        # and nothing recorded what the controller was doing, so it could not be diagnosed.
        stamp = time.strftime('%Y%m%d_%H%M%S')
        self.events_path = LOG_DIR / f"dashrun_{stamp}.events"
        # RUN RECORDING (operator, 2026-10-04: "record the audio during our tests"): the mic and
        # the 50 Hz state feed, on the same clock as the events, for the stall witnesses and
        # the sim's servo sounds.  Short single-joint probe taps did not sound like the brain.
        self.record = True
        # AUDIO OFF (operator, 2026-10-26: "we do not need to be recording audio ... we will work on audio later"):
        # a 48 kHz WAV is ~6 MB a minute of SD writes during the run, and SD write stalls were what froze benchd's
        # servo loop that day.  The feed, brain_diag and the current capture still record.  True brings it back
        # (and the three sync taps that align it).
        self.record_audio = False
        self.rec_dir = LOG_DIR / f"dashrun_{stamp}"
        self._audio = None
        self._feed = None
        self._bdiag = None
        self._inacap = None

    # ---- operator actions (UI thread) ----
    def start(self) -> None:
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def abort(self) -> None:
        self._abort.set()

    def end(self) -> None:
        self._end.set()
        self._abort.set()
        self._ev("E pressed: end requested")

    def mark(self, label: str) -> str:
        """The operator's eye on the recording (2026-10-27): one key stamps what the robot is doing
        NOW into events.jsonl (kind "mark", on the feed's monotonic clock) and the events file.
        The stride odometry cannot see a slipping body, so the labelled episodes are the truth
        the logs are read against."""
        self._ev_rec("mark", label=label)
        self._ev(f"mark: {label}")
        return f"marked {label}"

    # ---- live tuning (operator, 2026-10-23): servo speed and the LPG period during a run ----
    def nudge_speed(self, steps: int) -> str:
        """Servo speed +/- SPEED_STEP_RAD_S, as benchd's brain slew (slew.set: allowed in the brain
        modes, banded by benchd).  The pre-run slew is restored at the end, as for the config's."""
        cur = self.st.slew_us or self.slew_target or (self.io.bench.call("slew.set", confirm=True) or {}).get("slew_us")
        if not cur:
            return "servo speed: benchd's slew unknown"
        spd = cur * TICK_HZ / US_PER_RAD + steps * SPEED_STEP_RAD_S
        want = int(round(spd * US_PER_RAD / TICK_HZ))
        r = self.io.bench.call("slew.set", slew_us=want, confirm=True)
        if not r or not r.get("ok"):
            msg = f"servo speed {spd:.2f} rad/s refused: {(r or {}).get('error', 'no reply')}"
            self._ev(msg)
            return msg
        if self._slew_restore is None and r.get("was") is not None and r["was"] != want:
            self._slew_restore = int(r["was"])       # put back whatever ran before this run
        self.st.slew_us = want
        self.slew_target = want                      # a press before the run's own slew.set is not undone by it
        msg = f"servo speed {want * TICK_HZ / US_PER_RAD:.2f} rad/s = slew {want} us/tick (was {r.get('was')})"
        self._ev(msg)
        return msg

    def nudge_period(self, steps: int) -> str:
        """LoadPhaseGait period +/- PERIOD_STEP_TICKS ticks, hot-patched through ogma_host's set_param."""
        if not self.cfg.lpg_id:
            return "LPG period: this config has no LoadPhaseGait"
        cur = self.st.lpg_period if self.st.lpg_period is not None else self.period_target
        if cur is None:
            return "LPG period: unknown"
        want = float(min(PERIOD_MAX, max(PERIOD_MIN, cur + steps * PERIOD_STEP_TICKS)))
        if not self._tune_applied:
            self.period_target = want
            self.st.lpg_period = want
            msg = f"LPG period {want:.0f} ticks for this run (sent when the brain takes over; was {cur:.0f})"
            self._ev(msg)
            return msg
        r = self.io.brain_call("set_param", id=self.cfg.lpg_id, key="period_ticks", value=want)
        if not r or r.get("status") != "ok":
            msg = f"LPG period {want:.0f} refused: {(r or {}).get('message', 'no reply from ogma_host')}"
            self._ev(msg)
            return msg
        self.st.lpg_period = want
        msg = f"LPG period {want:.0f} ticks = {want / TICK_HZ:.2f} s per stride (was {cur:.0f})"
        self._ev(msg)
        return msg

    def nudge_pace(self, steps: int) -> str:
        """PACE -/+ PACE_STEP: one meta-control that moves the LPG period (90 -> 30 ticks over pace 0 -> 1) and the
        stroke with it (pace_targets), so a faster or slower gait can be tried live before a pace error learns it."""
        if not self.cfg.lpg_id or self.cfg.lpg_period is None:
            return "pace: this config has no LoadPhaseGait"
        if "stroke" not in self.cfg.tunables:
            return "pace: this config has no stroke_gain"
        cur_period = self.st.lpg_period if self.st.lpg_period is not None else self.period_target
        if cur_period is None:
            cur_period = self.cfg.lpg_period
        p = round((pace_from_period(cur_period) + steps * PACE_STEP) / PACE_STEP) * PACE_STEP
        p = min(1.0, max(0.0, p))
        period, stroke = pace_targets(p, self.cfg.lpg_period, self.cfg.tunables["stroke"][1])
        if not self._tune_applied:
            self.period_target = period
            self.st.lpg_period = period
            self.tune_targets["stroke"] = stroke
            self.st.tuned["stroke"] = stroke
            msg = f"pace {p:.1f}: period {period:.0f} ticks, stroke {stroke:.2f} for this run (sent when the brain takes over)"
            self._ev(msg)
            return msg
        r = self.io.brain_call("set_param", id=self.cfg.lpg_id, key="period_ticks", value=period)
        if r and r.get("status") == "ok":
            self.st.lpg_period = period
            r = self._send_tunable("stroke", stroke)
        if not r or r.get("status") != "ok":
            msg = f"pace {p:.1f} refused: {(r or {}).get('message', 'no reply from ogma_host')}"
            self._ev(msg)
            return msg
        self.st.tuned["stroke"] = stroke
        msg = f"pace {p:.1f}: period {period:.0f} ticks = {period / TICK_HZ:.2f} s/stride, stroke {stroke:.2f}"
        self._ev(msg)
        return msg

    def _send_tunable(self, name: str, value: float) -> Optional[dict]:
        """set_param for one TUNABLES row (and its paired param), returning the first failure or the last reply."""
        t = TUNABLES[name]
        entry = self.cfg.tunables[name]
        r = self.io.brain_call("set_param", id=entry[0], key=t.key, value=float(t.sign * value))
        if t.pair_key and len(entry) > 2 and r and r.get("status") == "ok":
            r = self.io.brain_call("set_param", id=entry[0], key=t.pair_key, value=float(entry[2] * value))
        return r

    def nudge(self, name: str, steps: int) -> str:
        """Any TUNABLES row -/+ its step, hot-patched through ogma_host's set_param."""
        if name == "period":
            return self.nudge_period(steps)
        t = TUNABLES[name]
        if name not in self.cfg.tunables:
            return f"{t.label}: not in this config" + (f" ({t.requires} is off)" if t.requires else "")
        cfg_v = self.cfg.tunables[name][1]
        cur = self.st.tuned.get(name, self.tune_targets.get(name, cfg_v))
        if cur is None:
            return f"{t.label}: unknown"
        want = float(min(t.hi, max(t.lo, round((cur + steps * t.step) / t.step) * t.step)))
        if not self._tune_applied:
            self.tune_targets[name] = want
            self.st.tuned[name] = want
            msg = f"{t.label} {fmt_tunable(t, want)} for this run (sent when the brain takes over; was {fmt_tunable(t, cur)})"
            self._ev(msg)
            return msg
        r = self._send_tunable(name, want)
        if not r or r.get("status") != "ok":
            msg = f"{t.label} {fmt_tunable(t, want)} refused: {(r or {}).get('message', 'no reply from ogma_host')}"
            self._ev(msg)
            return msg
        self.st.tuned[name] = want
        msg = f"{t.label} {fmt_tunable(t, want)} (was {fmt_tunable(t, cur)})"
        self._ev(msg)
        return msg

    def ending_started(self) -> bool:
        return self._cleanup_started

    def end_now(self) -> None:
        """Run the end sequence in the CALLER's thread — the dashboard's fallback when the
        controller has not started it after E.  A no-op if it already ran or is running."""
        self._end.set(); self._abort.set()
        self._ev("end sequence run by the dashboard (controller did not respond)")
        self._cleanup()

    def reset(self) -> bool:
        """R: freeze, then move back to the start pose; stays STOPPED.  Called from the UI
        thread, so it uses its own socket rather than the controller's."""
        if self.st.phase not in ("running", "prepare") or not self.st.started_at:
            self._ev("reset: only once the brain has the servos (E ends a run that has not started)")
            return False
        rpc = self.io.new_ctl()
        rpc.call("stop")
        r = rpc.call("pose.recall", name=self.pose)
        rpc.close()
        if r and r.get("ok"):
            self.resets += 1
            self._ev(f"RESET #{self.resets}: moving to '{self.pose}' — STOPPED, brain paused (not reset). "
                     "SPACE resumes once it lands")
            return True
        self._ev(f"reset refused: {(r or {}).get('error', 'no reply')}")
        return False

    def busy(self) -> bool:
        return self.st.phase in ("countdown", "prepare", "running", "ending")

    def join(self, timeout: float = None) -> None:
        if self._thread:
            self._thread.join(timeout)

    # ---- the sequence (controller thread) ----
    def _ev(self, text: str) -> None:
        self.st.detail = text
        self.st.events.append((round(self.io.now(), 2), text))
        try:
            with open(self.events_path, "a") as f:
                f.write(f"{time.strftime('%H:%M:%S')} [{self.st.phase}] {text}\n")
        except OSError:
            pass                                  # a full disk must not stop a STOP

    def _flush_to_disk(self) -> None:
        """Push every written file out to the SD card before the run reports done.

        ⚠ THE OPERATOR POWERS THE PI OFF AFTER EVERY RUN (to move it to the bench supply).  Linux keeps written data
        in memory for up to ~30 s before it reaches the card, so a power-off right after a run loses it: 2026-10-26,
        powered off ~4 s after the end, that run's meta.json was 0 bytes and its events file and host log were cut off.
        os.sync() returns once the kernel has written everything — this run's files, benchd's and ogma_host's logs.
        Only what is written AFTER it (benchd's idle telemetry) is at risk, and that is not the run."""
        t0 = time.monotonic()
        try:
            os.sync()
            self.st.synced = True
            msg = f"✓ all files written to the SD card ({time.monotonic() - t0:.1f} s) — SAFE TO POWER OFF"
        except Exception as e:                    # never let the flush break the end sequence
            self.st.synced = False
            msg = f"⚠ flush to the SD card failed ({e!r}) — wait 30 s before powering off"
        detail = self.st.detail                   # the run panel shows the flush on its own line; keep the reason
        self._ev(msg)
        self.st.detail = detail
        try:
            os.sync()   # the message line itself (2026-10-27: written after the first sync, it was the one line lost)
        except Exception:
            pass

    def _run(self) -> None:
        try:
            if not self._countdown():
                self.st.phase = "aborted"
                self._ev("aborted during the countdown — nothing was sent to the robot")
                return
            moved = self._prepare()
            if moved is None:                     # aborted before anything moved
                self.st.phase = "aborted"
                self._flush_to_disk()             # the prepare may have started a recording
                return
            if moved:
                self._running()
        except Exception as e:                    # never leave a brain driving on a crash
            self._ev(f"controller error: {e!r}")
        if self.st.phase not in ("aborted",):
            self._cleanup()

    def _countdown(self) -> bool:
        self.st.phase = "countdown"
        t_end = self.io.now() + self.countdown_s
        while True:
            left = t_end - self.io.now()
            self.st.countdown_left = max(0.0, left)
            if self._abort.is_set():
                return False
            if left <= 0:
                return True
            self.io.sleep(0.05)

    def _wait(self, cond: Callable[[], bool], timeout: float, ping: bool = False,
              abortable: bool = True) -> Optional[bool]:
        """Poll cond until true; None if aborted, False on timeout.  ⚠ The END sequence must
        pass abortable=False: E sets the abort flag, so its waits used to return at once —
        the rescue never got to land with the deadman pinged, and benchd's deadman fired a
        second rescue on every run."""
        t_end = self.io.now() + timeout
        while self.io.now() < t_end:
            if abortable and self._abort.is_set():
                return None
            if ping:
                self.io.bench.call("ping")        # bench deadman: a controlling client
            if cond():
                return True
            self.io.sleep(0.2)
        return False

    def _status(self) -> dict:
        return self.io.bench.call("status") or {}

    def _prepare(self) -> Optional[bool]:
        """Returns None if aborted before anything moved, False if the run could not start
        (cleanup still runs), True when the brain has the servos."""
        self.st.phase = "prepare"
        bad = [c for c in preflight(self.io, self.pose, camera="--camera" in self.cfg.host_flags)
               if c.blocking and not c.ok]
        if bad:
            self._ev("preflight failed: " + bad[0].text)
            return None
        if self._abort.is_set():
            return None
        self._svc_was_active = self.io.unit_active("ogma-host")
        if self._svc_was_active:
            self._ev("stopping the senses-only ogma-host service")
            if not self.io.systemctl("stop", "ogma-host"):
                self._ev("could not stop ogma-host — not starting")
                return False
        # ---- recording starts the moment the mic is free, so the pose move is on it too ----
        if self.record:
            try:
                self.rec_dir.mkdir(parents=True, exist_ok=True)
                self._feed = self.io.start_feed(self.rec_dir / "feed.jsonl")
                if self.record_audio:
                    self._ev_rec("audio_start_request")
                    self._audio = self.io.start_audio(self.rec_dir / "audio.wav")
                    self._ev_rec("audio_started" if self._audio else "audio_FAILED")
                    self._ev(f"recording audio + 50 Hz feed -> {self.rec_dir}" if self._audio
                             else "⚠ could not open the mic — recording the feed only")
                else:
                    self._ev(f"recording the 50 Hz feed -> {self.rec_dir} (audio off)")
                # Fast current + pack voltage (~940 Hz, benchd ina.capture sag): the 140 ms
                # telemetry average cannot see what browns the HAT out.
                rc = self.io.bench.call("ina.capture", mode="sag", seconds=3600)
                self._inacap = (rc or {}).get("file") if rc and rc.get("ok") else None
                self._ev_rec("ina_capture_start", file=self._inacap)
                if not self._inacap:
                    self._ev(f"⚠ fast current capture not started: {(rc or {}).get('error', 'no reply')}")
            except Exception as e:
                self._ev(f"⚠ recording not started: {e!r}")
        # ---- pose: the first motion ----
        us = (self.io.bench.call("pose.get", name=self.pose) or {}).get("us")
        r = self.io.bench.call("pose.set", us=us) if us else None
        if not r or not r.get("ok"):
            self._ev(f"pose.set {self.pose} refused: {(r or {}).get('error', 'no reply')}")
            return False
        self._ev(f"moving to '{self.pose}' (staggered, slow)")
        started = self._wait(lambda: bool(self._status().get("pose_move_active")),
                             min(3.0, 1.0 + r.get("eta_ms", 0) / 1000.0), ping=True)
        if started is None:
            return False
        landed = self._wait(lambda: not self._status().get("pose_move_active"), 30.0, ping=True)
        if not landed:
            self._ev("pose did not land" if landed is False else "aborted while posing")
            return False
        if self.record and self._audio is not None:
            if self._sync_taps(us) is None:
                return False
        # ---- the config's servo speed, as benchd's brain slew (bench mode only) ----
        if self.slew_target:
            cur = self.io.bench.call("limits.set", confirm=True)        # no fields: reports the current values
            prev = (cur or {}).get("slew_us") if cur and cur.get("ok") else None
            if prev is None:
                self._ev(f"could not read benchd's slew: {(cur or {}).get('error', 'no reply')} — not starting")
                return False
            if prev != self.slew_target:
                r = self.io.bench.call("limits.set", slew_us=self.slew_target, confirm=True)
                if not r or not r.get("ok"):
                    self._ev(f"servo slew {self.slew_target} us/tick refused: {(r or {}).get('error', 'no reply')}")
                    return False
                self._slew_restore = prev
            self.st.slew_us = self.slew_target
            self._ev(f"servo speed {self.slew_target * TICK_HZ / US_PER_RAD:.2f} rad/s = benchd slew {self.slew_target} us/tick"
                     + (f" (was {prev}; restored at the end)" if prev != self.slew_target else ""))
        # ---- brain mode, latched STOP, then the brain ----
        m = self.io.ctl.call("mode.set", mode=self.run_mode)
        if not m or not m.get("ok"):
            self._ev(f"mode {self.run_mode} refused: {(m or {}).get('error', 'no reply')}")
            return False
        rp = self.io.ctl.call("recover.pose", name=self.pose)
        if not rp or not rp.get("ok"):
            self._ev(f"⚠ could not set the HAT-recovery pose: {(rp or {}).get('error', 'no reply')} — "
                     "a reset would restore the saved pulses instead")
        self._ev(f"benchd in {self.run_mode}, STOPPED, HAT recovery → '{self.pose}'; starting the brain (paused until resume)")
        stamp = time.strftime("%Y%m%d_%H%M%S")
        self.st.log_path = LOG_DIR / f"dashrun_{stamp}_{Path(self.cfg.file).stem[-40:]}.log"
        if self.cfg.host_flags:
            self._ev("senses from body_env: " + " ".join(self.cfg.host_flags))
        self._host = self.io.spawn_host(self.cfg.path, self.st.log_path, self.cfg.host_flags)
        if self.record:
            # The loop modules present in this config, by type: what the reflex layer is saying.
            try:
                mods = json.loads(self.cfg.path.read_text()).get("modules", [])
                ids = [m["id"] for m in mods if m.get("type") in
                       ("ProxMemory", "TofAvoidLoop", "BearingToIntent", "StuckSense", "StuckEscape",
                        "LoadPhaseGait", "MotorEPMv2",    # 2026-10-13: the gait levers' own state, read from the module
                        # 2026-11-22: the stepper's side.  The first stepper run on the robot recorded none of it and
                        # had to be read from the pulses and the pads: what the sequence believed about each toe
                        # (bear, creep, missed landings), the terrain memory's datum and the selection's evidence.
                        "PoseSequencer", "TerrainMemory", "TouchMemory", "SupportModel",
                        "WalkerOutage", "WalkerSelect", "WalkerCompetence",
                        "StepSensitivity")]   # 2026-11-29: does a step still change anything (the step loop's boredom)
            except (OSError, ValueError, KeyError):
                ids = []
            self._bdiag = self.io.start_brain_diag(self.rec_dir / "brain_diag.jsonl", ids)
            if self._bdiag is not None:
                self._ev("recording the loop modules' state: " + ", ".join(ids))

        def ready() -> bool:
            if self._host.poll() is not None:
                raise RuntimeError("ogma_host exited during start — see " + str(self.st.log_path))
            try:
                return "ACTUATION ON" in self.st.log_path.read_text(errors="replace")
            except OSError:
                return False
        ok = self._wait(ready, 60.0)
        if not ok:
            self._ev("ogma_host did not come up" if ok is False else "aborted while the brain started")
            return False
        # The IMU's gyro bias seeds from the first still window; the robot is frozen now.
        if self._wait(lambda: False, self.ready_extra_s) is None:
            return False
        # The operator's LPG period, if it is not the config's: hot-patched while the robot is still frozen.
        if self.cfg.lpg_id and self.period_target is not None and self.period_target != self.cfg.lpg_period:
            r = self.io.brain_call("set_param", id=self.cfg.lpg_id, key="period_ticks", value=float(self.period_target))
            if r and r.get("status") == "ok":
                self.st.lpg_period = float(self.period_target)
                self._ev(f"LPG period {self.period_target:.0f} ticks (config {self.cfg.lpg_period:.0f})")
            else:
                self._ev(f"LPG period {self.period_target:.0f} refused: {(r or {}).get('message', 'no reply')} — running the config's")
        elif self.cfg.lpg_period is not None:
            self.st.lpg_period = self.cfg.lpg_period
        for name, entry in self.cfg.tunables.items():
            if name == "period":
                continue
            t, cfg_v = TUNABLES[name], entry[1]
            want = self.tune_targets.get(name)
            if want is not None and want != cfg_v:
                r = self._send_tunable(name, float(want))
                ok = bool(r and r.get("status") == "ok")
                self.st.tuned[name] = float(want) if ok else cfg_v
                self._ev(f"{t.label} {fmt_tunable(t, want)} (config {fmt_tunable(t, cfg_v)})" if ok
                         else f"{t.label} {fmt_tunable(t, want)} refused — running the config's")
            else:
                self.st.tuned[name] = cfg_v
        self._tune_applied = True
        r = self.io.ctl.call("resume")
        if not r or not r.get("ok"):
            self._ev(f"resume refused: {(r or {}).get('error', 'no reply')}")
            return False
        self.st.started_at = self.io.now()
        self.st.phase = "running"
        self._ev(f"RUNNING {self.cfg.name[:50]}")
        return True

    def _running(self) -> None:
        hat0 = None
        rec_prev = None
        while not self._end.is_set():
            f = self._status()
            if f:
                # HAT outages: benchd disarms, waits for the HAT, re-arms one channel at a time
                # and (autonomous, the reset's own stop) resumes.  Say so every time.
                hr, hat = f.get("hat_resets"), (f.get("hat") or {})
                self.st.recovering = bool(hat.get("recovering"))
                if hr is not None:
                    if hat0 is None:
                        hat0 = hr
                    elif hr > hat0:
                        self.st.hat_resets += hr - hat0
                        hat0 = hr
                        auto = f.get("stopped") and f.get("stop_why") == "HAT reset" and hat.get("recover_resume")
                        self.st.hat_warning = (f"⚠ HAT RESET #{self.st.hat_resets} at {time.strftime('%H:%M:%S')} — "
                                               + (f"auto-recovering: re-arming one servo at a time, back to '{self.pose}', then the run continues"
                                                  if auto else f"servos disarmed; SPACE returns to '{self.pose}' and resumes, E ends"))
                        self._ev(self.st.hat_warning)
                    if rec_prev and not self.st.recovering and not f.get("stopped"):
                        self._ev(f"recovered from HAT reset #{self.st.hat_resets} — run continues")
                        self.st.hat_warning = f"⚠ {self.st.hat_resets} HAT reset(s) this run, last recovered at {time.strftime('%H:%M:%S')}"
                    rec_prev = self.st.recovering
                    if hat.get("outage") and f.get("stopped") and f.get("stop_why") == "HAT reset" \
                            and not hat.get("recover_resume") and "backed off" not in self.st.hat_warning \
                            and hat.get("outages_60s", 0) > 3:
                        self.st.hat_warning = "⚠ HAT reset 3+ times in 60 s — auto-recovery backed off. SPACE re-arms and resumes"
                        self._ev(self.st.hat_warning)
                imu = f.get("imu") or {}
                tof = f.get("tof") or {}
                up = imu.get("up_fused")
                self.st.stopped = bool(f.get("stopped"))
                self.st.vbat = f.get("vbat")
                self.st.belly_mm = tof.get("m", 0) * 1000.0 if tof.get("valid") else None
                # Pack voltage and belly once a second into the recording (2026-10-24): the robot's belly fell 63 ->
                # ~36 mm over a run with the femur at its limit, and whether that is the servos giving way or the
                # pack sagging was unanswerable — the feed carries the servo rail, not the pack.
                now_m = time.monotonic()
                if now_m - getattr(self, "_last_power_rec", 0.0) >= 1.0:
                    self._last_power_rec = now_m
                    self._ev_rec("power", vbat=f.get("vbat"), low_battery=f.get("low_battery"), belly_mm=self.st.belly_mm)
                if not imu.get("ok") or not up:
                    self.st.tilt_deg = None
                    if not f.get("stopped"):
                        self.io.ctl.call("stop")
                        self._ev("attitude lost — STOPPED (the tilt guard cannot see). SPACE resumes, E ends")
                else:
                    self.st.tilt_deg = math.degrees(math.acos(max(-1.0, min(1.0, up[1]))))
                    if up[1] < TILT_LIMIT_UP_Y and not f.get("stopped"):
                        self.io.ctl.call("stop")
                        self._ev(f"tilt guard: {self.st.tilt_deg:.0f}° > {TILT_LIMIT_DEG:.0f}° — STOPPED. "
                                 "SPACE resumes, E ends")
            if self._host is not None and self._host.poll() is not None and "brain exited" not in self.st.detail:
                self._ev(f"brain exited (code {self._host.returncode}) — benchd freezes the robot; E ends")
            self.io.sleep(0.2)

    # ---- run recording helpers ----
    def _ev_rec(self, kind: str, **kw) -> None:
        """A machine-readable event on CLOCK_MONOTONIC for the recording's alignment."""
        try:
            self.rec_dir.mkdir(parents=True, exist_ok=True)
            with open(self.rec_dir / "events.jsonl", "a") as f:
                f.write(json.dumps({"mono_ms": round(time.monotonic() * 1000.0, 2), "kind": kind, **kw}) + "\n")
        except OSError:
            pass

    SYNC_PHYS_LEG, SYNC_JOINT, SYNC_US, SYNC_N = "FR", "hip1", 150, 3

    def _sync_taps(self, pose_us) -> Optional[bool]:
        """Three audible hip1 taps, timestamped: the audio is aligned to the commands by
        measurement (motion whines in 4-8 kHz, stall_probe #1), not by arecord's latency."""
        try:
            smap = json.loads((REPO / "pi_host/calib/servo_map.json").read_text())
            sim = {"FL": "fr", "FR": "fl", "RL": "rr", "RR": "rl"}[self.SYNC_PHYS_LEG]
            ch = next(s["ch"] for s in smap["servos"] if s.get("sim_leg") == sim and s.get("joint") == self.SYNC_JOINT)
        except (OSError, StopIteration, ValueError, KeyError):
            self._ev("⚠ sync taps skipped: no servo map entry")
            return True
        base = int(pose_us[ch])
        for k in range(self.SYNC_N):
            for to in (base + self.SYNC_US, base):
                r = self.io.bench.call("servo.set", ch=ch, us=to)
                if not r or not r.get("ok"):
                    self._ev(f"⚠ sync tap refused: {(r or {}).get('error', 'no reply')}")
                    return True
                self._ev_rec("sync_tap", ch=ch, to_us=to, base_us=base, k=k)
                if self._wait(lambda: False, 0.35, ping=True) is None:
                    return None
        self._ev(f"{self.SYNC_N} sync taps on {self.SYNC_PHYS_LEG} {self.SYNC_JOINT} recorded")
        return True

    def _stop_recording(self) -> None:
        secs = frames = 0
        if self._audio is not None:
            secs = self._audio.stop(); self._audio = None
            self._ev_rec("audio_stop")
        if self._feed is not None:
            frames = self._feed.stop(); self._feed = None
        if self._bdiag is not None:
            rows = self._bdiag.stop(); self._bdiag = None
            self._ev(f"brain_diag.jsonl: {rows} rows")
        if self._inacap:
            self.io.bench.call("ina.capture", mode="off")
            self._ev_rec("ina_capture_stop", file=self._inacap)
        if self.record and self.rec_dir.exists():
            meta = {"config": self.cfg.file, "name": self.cfg.name, "pose": self.pose, "run_mode": self.run_mode,
                    "audio": ({"device": "plughw:CARD=Device,DEV=0", "rate": 48000, "seconds": round(secs, 1)} if self.record_audio else None),
                    "feed_frames": frames, "hat_resets": self.st.hat_resets,
                    "ina_capture": self._inacap,
                    "brain_seconds": round(self.io.now() - self.st.started_at, 1) if self.st.started_at else 0.0,
                    "sync": {"leg": self.SYNC_PHYS_LEG, "joint": self.SYNC_JOINT, "us": self.SYNC_US, "n": self.SYNC_N}}
            try:
                (self.rec_dir / "meta.json").write_text(json.dumps(meta, indent=1))
            except OSError:
                pass
            audio_ok = secs > 1 or not self.record_audio      # audio off is not a channel that failed
            self._ev((f"recorded {secs:.0f} s of audio, " if self.record_audio else "audio off, ")
                     + f"{frames} feed frames -> {self.rec_dir}"
                     + ("" if audio_ok and frames > 0 else "  ⚠ A CHANNEL RECORDED NOTHING"))

    def _cleanup(self) -> None:
        with self._cleanup_lock:
            if self._cleanup_started:
                return
            self._cleanup_started = True
        self.st.phase = "ending"
        self._ev("ending: stop, brain off, bench mode, rescue pose")
        self.io.ctl.call("stop")
        if self._host is not None and self._host.poll() is None:
            try:
                self._host.send_signal(signal.SIGTERM)
                self._host.wait(timeout=8)
            except Exception:
                try:
                    self._host.kill()
                except Exception:
                    pass
        self.io.ctl.call("mode.set", mode="bench")
        if self._slew_restore is not None:
            r = self.io.bench.call("limits.set", slew_us=self._slew_restore, confirm=True)
            self._ev(f"servo slew restored to {self._slew_restore} us/tick" if r and r.get("ok")
                     else f"⚠ could not restore the servo slew to {self._slew_restore}: {(r or {}).get('error', 'no reply')}")
            if r and r.get("ok"):
                self._slew_restore = None
        # The rescue pose needs a live HAT; after an outage, wait for it rather than sending
        # a pose into the void (the operator may be switching it back on).
        self._wait(lambda: not (self._status().get("hat") or {}).get("outage"), 20.0, ping=True, abortable=False)
        r = self.io.bench.call("limp")
        self._ev("rescue pose commanded" if r and r.get("ok") else "rescue pose: no reply")
        self._wait(lambda: not self._status().get("rescue_active"), 20.0, ping=True, abortable=False)
        self._stop_recording()                 # after the rescue landed: the end is on the recording
        if self._svc_was_active:
            ok = self.io.systemctl("start", "ogma-host")
            self._ev("ogma-host service restarted" if ok else "⚠ could not restart ogma-host")
        self._flush_to_disk()
        dur = self.io.now() - self.st.started_at if self.st.started_at else 0.0
        self.st.phase = "done"
        self._ev(f"done — brain drove {dur:.0f} s; log {self.st.log_path}")
