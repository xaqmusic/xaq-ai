"""crawl tap -- record every stream off the robot, run the watchers, answer queries.  ON THE LAPTOP.

    crawl tap [--host picrawler.local] [--out ~/xaq_robot_runs] [--diag ssh|off] [--lite-hz 10]

Stage 0 of the live harness (docs/plans-and-designs/picrawler_live_harness_plan.md §3, §7).  It commands nothing.

Sources, each on its own thread:
  state   benchd 5592, 50 Hz, every frame (no conflate)        -> state.jsonl, the stall watcher
  bench   benchd 5591, 10 Hz, every frame                      -> bench.jsonl, at_limit / clamped / vbat
  video   ogma_host 7402, conflated, ~15 fps                   -> a 30 s ring in memory; video.bin at 2 Hz, at full rate
                                                                  for 3 s either side of every alert
  diag    the dash's brain_diag.jsonl, tailed over ssh         -> diag.jsonl, the stepper's events.  Tailing the file the
                                                                  dash already writes puts no second poller on ogma_host's
                                                                  control thread (plan §3).  Follows each new dash run.
  lite    ogma_host 7401, the EPMs' diag_lite at --lite-hz     -> lite.jsonl, the brain's own surprise
  host    ogma_host 7400 host_sensors, 1 Hz                    -> host.jsonl, cam_dead
  zone    the laptop's overhead webcam (--zone, crawl/zone.py)  -> zone/*.jpg at 1 Hz, every frame (10 fps) inside a
                                                                  record window (an experiment; 3 s either side of a
                                                                  burst alert); zone_dead.  A harness instrument only:
                                                                  nothing of it reaches the robot
The session directory gets events.jsonl (every event), events.log (alerts and context line by line, a digest of the
counts every 10 s; what `crawl events --follow` and the Monitor tool read) and meta.json.  The .jsonl files are
gzipped when the tap exits.

Clocks.  Every row keeps the laptop's receive time (`rt`, epoch ms).  The Pi's CLOCK_MONOTONIC comes with the state
feed (`t`), the bench frame (`t_mono_ms`) and the diag rows (`t` s); the offset between the two clocks is the minimum
of (rt - t) over the last 30 s of state rows (the least-delayed frame), and sources without a Pi stamp (video,
lite, host) are mapped onto the Pi clock with it (`t_ms`).

Queries: ZMQ REP on tcp://127.0.0.1:5650, one JSON object each way (crawl/cli.py speaks it).
"""
from __future__ import annotations

import gzip
import json
import os
import shutil
import signal
import socket
import struct
import subprocess
import threading
import time
from collections import Counter, deque
from pathlib import Path
from typing import Optional

import zmq

from . import wire
from .events import BURST, Event, Watchers
from .zone import ZONE_DEAD_S, ZoneCam, find_device

QUERY_PORT = 5650
RING_S = 600.0            # rows kept in memory per source
VIDEO_RING_S = 30.0
VIDEO_KEEP_HZ = 2.0
BURST_MS = 3000.0
DIGEST_S = 10.0

REMOTE_TAIL = r"""
cur=""; pid=""
trap 'kill $pid 2>/dev/null; exit 0' PIPE HUP TERM EXIT
while true; do
  d=$(ls -td ~/xaq-ai/pi_host/log/dashrun_*/ 2>/dev/null | head -1)
  if [ -n "$d" ] && [ "$d" != "$cur" ]; then
    [ -n "$pid" ] && kill $pid 2>/dev/null
    cur=$d; echo "#DIR $d" || exit 0
    tail -n 0 -F "$d/brain_diag.jsonl" 2>/dev/null & pid=$!
  fi
  echo "#HB" || exit 0
  sleep 1
done
"""


def now_ms() -> float:
    return time.time() * 1000.0


def get_path(row, path: str):
    """'mods.pose_sequencer.phase' -> row['mods']['pose_sequencer']['phase']; list indices allowed ('fsr.1')."""
    cur = row
    for part in path.split("."):
        if isinstance(cur, dict):
            cur = cur.get(part)
        elif isinstance(cur, list):
            try:
                cur = cur[int(part)]
            except (ValueError, IndexError):
                return None
        else:
            return None
    return cur


class JsonLineClient:
    """ogma_host's inspector control: newline-delimited JSON over TCP.  Reconnects on any failure."""

    def __init__(self, host: str, port: int, timeout: float = 2.0):
        self.host, self.port, self.timeout = host, port, timeout
        self.sock: Optional[socket.socket] = None
        self.buf = b""
        self.connects = 0

    def call(self, verb: str, **kw) -> Optional[dict]:
        try:
            if self.sock is None:
                self.sock = socket.create_connection((self.host, self.port), timeout=self.timeout)
                self.buf = b""
                self.connects += 1
            self.sock.sendall((json.dumps({"verb": verb, **kw}) + "\n").encode())
            while b"\n" not in self.buf:
                c = self.sock.recv(1 << 20)
                if not c:
                    raise OSError("closed")
                self.buf += c
            line, _, self.buf = self.buf.partition(b"\n")
            return json.loads(line)
        except (OSError, ValueError):
            self.close()
            return None

    def close(self):
        if self.sock is not None:
            try:
                self.sock.close()
            except OSError:
                pass
        self.sock = None


class Tap:
    def __init__(self, host: str, out_root: Path, diag: str = "ssh", lite_hz: float = 10.0,
                 query_port: int = QUERY_PORT, ports: Optional[dict] = None, label: str = "",
                 zone: Optional[str] = None, zone_opener=None):
        self.host = host
        self.ports = dict(wire.PORTS, **(ports or {}))
        self.diag_mode, self.lite_hz, self.query_port = diag, lite_hz, query_port
        stamp = time.strftime("%Y%m%d_%H%M%S")
        self.dir = Path(out_root).expanduser() / (f"live_{stamp}" + (f"_{label}" if label else ""))
        self.dir.mkdir(parents=True, exist_ok=False)
        self.lk = threading.RLock()
        self.run = threading.Event()
        self.run.set()
        self.ctx = zmq.Context.instance()
        self.watchers = Watchers()
        self.rings = {k: deque() for k in ("state", "bench", "diag", "lite", "host")}
        self.counts = Counter()
        self.last_rt = {}
        self.events = deque(maxlen=20000)
        self.offsets = deque()           # (rt, rt - t_pi) from state rows
        self.offset: Optional[float] = None
        self.video = deque()             # (t_ms or None, rt, hdr, raw msg)
        self.video_kept_rt = 0.0
        self.video_written = deque(maxlen=4096)
        self.burst_until_rt = 0.0
        self.diag_dir: Optional[str] = None
        self.lite_subs = {}              # sub_id -> module id
        self.host_ticks = None
        self.camera_seen = False
        self.digest = Counter()
        self.digest_rt = now_ms()
        self.t0 = now_ms()
        self.files = {}
        for k in ("state", "bench", "diag", "lite", "host", "events", "video_index"):
            self.files[k] = open(self.dir / f"{k}.jsonl", "w")
        self.log = open(self.dir / "events.log", "w", buffering=1)
        self.vbin = open(self.dir / "video.bin", "wb")
        self.threads = []
        self.zone = ZoneCam(zone, self.dir, to_pi=self.to_pi, opener=zone_opener) if zone else None
        self.zone_dead = False
        self._meta({"started": time.strftime("%Y-%m-%d %H:%M:%S"), "host": host, "ports": self.ports,
                    "diag": diag, "lite_hz": lite_hz, "commit": _git_commit(), "zone": zone})

    # ---- bookkeeping --------------------------------------------------------------------------------------------
    def _meta(self, extra: dict):
        p = self.dir / "meta.json"
        m = json.loads(p.read_text()) if p.exists() else {}
        m.update(extra)
        p.write_text(json.dumps(m, indent=1))

    def pi_now(self) -> Optional[float]:
        return None if self.offset is None else now_ms() - self.offset

    def to_pi(self, rt: float) -> Optional[float]:
        return None if self.offset is None else rt - self.offset

    def _keep(self, src: str, t_ms: Optional[float], rt: float, row: dict):
        ring = self.rings[src]
        ring.append((t_ms, rt, row))
        while ring and rt - ring[0][1] > RING_S * 1000.0:
            ring.popleft()
        self.counts[src] += 1
        self.last_rt[src] = rt
        rec = {"rt": round(rt, 1), "t_ms": t_ms, **row} if src in ("state", "bench", "diag") else \
            {"rt": round(rt, 1), "t_ms": t_ms, "row": row}
        self.files[src].write(json.dumps(rec, separators=(",", ":")) + "\n")

    def emit(self, events: list):
        for e in events:
            self.events.append(e)
            self.files["events"].write(json.dumps(e.as_dict(), separators=(",", ":")) + "\n")
            if e.level == "count":
                self.digest[e.name] += 1
            else:
                self.log.write(e.line() + "\n")
            if e.name in BURST:
                self.burst_until_rt = max(self.burst_until_rt, now_ms() + BURST_MS)
                self._flush_video_window(e.t_ms)
                if self.zone is not None:
                    self.zone.record(BURST_MS / 1000.0, back_s=BURST_MS / 1000.0)

    def _digest(self):
        rt = now_ms()
        if rt - self.digest_rt < DIGEST_S * 1000.0:
            return
        if self.digest:
            pn = self.pi_now()
            t = f"t={pn / 1000.0:.2f}s " if pn is not None else ""
            self.log.write(f"{t}digest {int(DIGEST_S)}s: " +
                           ", ".join(f"{k} {v}" for k, v in sorted(self.digest.items())) + "\n")
            self.digest.clear()
        self.digest_rt = rt

    # ---- video storage ------------------------------------------------------------------------------------------
    def _write_frame(self, t_ms, rt, hdr, msg):
        seq = hdr.get("seq")
        if seq in self.video_written:
            return
        self.video_written.append(seq)
        off = self.vbin.tell()
        self.vbin.write(struct.pack("<I", len(msg)) + msg)
        self.files["video_index"].write(json.dumps({"rt": round(rt, 1), "t_ms": t_ms, "seq": seq,
                                                    "off": off, "len": len(msg) + 4}) + "\n")

    def _flush_video_window(self, t_ms: Optional[float]):
        if t_ms is None:
            return
        for vt, vrt, hdr, msg in list(self.video):
            if vt is not None and t_ms - BURST_MS <= vt <= t_ms + BURST_MS:
                self._write_frame(vt, vrt, hdr, msg)

    # ---- source threads -----------------------------------------------------------------------------------------
    def _sub(self, port: int, topic: bytes, conflate: bool = False):
        s = self.ctx.socket(zmq.SUB)
        if conflate:
            s.setsockopt(zmq.CONFLATE, 1)
        s.setsockopt(zmq.SUBSCRIBE, topic)
        s.setsockopt(zmq.RCVTIMEO, 500)
        s.setsockopt(zmq.LINGER, 0)
        # A SUB never sends, so a robot that reboots leaves it on a dead TCP connection for good (2026-11-24: the Pi
        # browned out mid-run and the tap's state, bench and video feeds stayed 600 s stale after it was back).  ZMTP
        # heartbeats drop a silent connection in 3 s and ZMQ redials; TCP keepalive is the second net.
        s.setsockopt(zmq.HEARTBEAT_IVL, 1000)
        s.setsockopt(zmq.HEARTBEAT_TIMEOUT, 3000)
        s.setsockopt(zmq.RECONNECT_IVL, 500)
        s.setsockopt(zmq.TCP_KEEPALIVE, 1)
        s.setsockopt(zmq.TCP_KEEPALIVE_IDLE, 2)
        s.setsockopt(zmq.TCP_KEEPALIVE_INTVL, 1)
        s.setsockopt(zmq.TCP_KEEPALIVE_CNT, 3)
        s.connect(f"tcp://{self.host}:{port}")
        return s

    def _state_loop(self):
        s = self._sub(self.ports["state"], b"state")
        while self.run.is_set():
            try:
                msg = s.recv()
            except zmq.Again:
                continue
            row = wire.parse_prefixed(msg, b"state")
            if row is None:
                continue
            rt = now_ms()
            t = row.get("t")
            with self.lk:
                if isinstance(t, (int, float)):
                    self.offsets.append((rt, rt - t))
                    while self.offsets and rt - self.offsets[0][0] > 30000.0:
                        self.offsets.popleft()
                    self.offset = min(o for _, o in self.offsets)
                self._keep("state", t, rt, row)
                self.emit(self.watchers.on_state(row))
        s.close()

    def _bench_loop(self):
        s = self._sub(self.ports["bench"], b"bench")
        while self.run.is_set():
            try:
                msg = s.recv()
            except zmq.Again:
                continue
            row = wire.parse_prefixed(msg, b"bench")
            if row is None:
                continue
            with self.lk:
                self._keep("bench", row.get("t_mono_ms"), now_ms(), row)
                self.emit(self.watchers.on_bench(row))
        s.close()

    def _video_loop(self):
        s = self._sub(self.ports["video"], b"video", conflate=True)
        while self.run.is_set():
            try:
                msg = s.recv()
            except zmq.Again:
                continue
            p = wire.parse_video(msg)
            if p is None:
                continue
            hdr, _ = p
            rt = now_ms()
            with self.lk:
                t = self.to_pi(rt)
                self.camera_seen = True
                self.watchers.camera_expected = True
                self.video.append((t, rt, hdr, msg))
                while self.video and rt - self.video[0][1] > VIDEO_RING_S * 1000.0:
                    self.video.popleft()
                self.counts["video"] += 1
                self.last_rt["video"] = rt
                if rt <= self.burst_until_rt or rt - self.video_kept_rt >= 1000.0 / VIDEO_KEEP_HZ:
                    if rt > self.burst_until_rt:
                        self.video_kept_rt = rt
                    self._write_frame(t, rt, hdr, msg)
                if t is not None:
                    self.emit(self.watchers.on_video(hdr, t))
        s.close()

    def _diag_loop(self):
        if self.diag_mode != "ssh":
            return
        while self.run.is_set():
            try:
                p = subprocess.Popen(["ssh", "-o", "BatchMode=yes", "-o", "ConnectTimeout=5",
                                      "-o", "ServerAliveInterval=5", self.host, "bash -s"],
                                     stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL)
            except OSError:
                time.sleep(5)
                continue
            p.stdin.write(REMOTE_TAIL.encode())
            p.stdin.close()
            self._diag_proc = p
            for line in p.stdout:
                if not self.run.is_set():
                    break
                if line.startswith(b"#"):
                    if line.startswith(b"#DIR "):
                        d = line[5:].decode(errors="replace").strip()
                        with self.lk:
                            self.diag_dir = d
                            self.emit([Event(self.pi_now() or 0.0, "tap", "tap", values={"diag": d})])
                            self.watchers._ps_prev = None      # a new run: the stepper's counters restart
                            self._meta({"diag_dirs": json.loads((self.dir / "meta.json").read_text())
                                        .get("diag_dirs", []) + [d]})
                    continue
                try:
                    row = json.loads(line)
                except ValueError:
                    continue
                t = row.get("t")
                with self.lk:
                    self._keep("diag", float(t) * 1000.0 if isinstance(t, (int, float)) else None, now_ms(), row)
                    self.emit(self.watchers.on_diag(row))
            p.kill()
            p.wait()
            if self.run.is_set():
                time.sleep(3)

    def _host_loop(self):
        ctl = JsonLineClient(self.host, self.ports["inspect"])
        sub = self.ctx.socket(zmq.SUB)
        sub.setsockopt(zmq.SUBSCRIBE, b"diag.")
        sub.setsockopt(zmq.RCVTIMEO, 100)
        sub.setsockopt(zmq.LINGER, 0)
        sub.connect(f"tcp://{self.host}:{self.ports['diag']}")
        next_poll = 0.0
        lite_done = False                # subscribed (or found no EPMs) on this host process
        while self.run.is_set():
            rt = now_ms()
            if rt >= next_poll:
                next_poll = rt + 1000.0
                r = ctl.call("host_sensors")
                if r is not None:
                    with self.lk:
                        t = self.to_pi(rt)
                        self._keep("host", t, rt, r)
                        if isinstance(r.get("camera"), dict) and r["camera"].get("up"):
                            self.watchers.camera_expected = True
                        if t is not None:
                            self.emit(self.watchers.on_host(r, t))
                ping = ctl.call("ping") if r is not None else None
                ticks = ping.get("ticks") if isinstance(ping, dict) else None
                # Subscriptions live in the host process, not in this connection: a reconnect to the SAME host
                # must not subscribe again (each extra one is another fan-out on its tick thread).  Subscribe when
                # there are none, when the host restarted (its tick count went backwards: the dash replaces the
                # senses service with the run's host and back), or when our subscriptions have gone quiet for 5 s.
                restarted = isinstance(ticks, int) and self.host_ticks is not None and ticks < self.host_ticks
                quiet = (self.lite_subs and rt - self.last_rt.get("lite", rt) > 5000.0
                         and isinstance(ticks, int) and ticks != self.host_ticks)
                if isinstance(ticks, int):
                    self.host_ticks = ticks
                if ping is not None and (not lite_done or restarted or quiet):
                    if self.lite_subs and not restarted:
                        for sid in list(self.lite_subs):
                            ctl.call("unsubscribe", sub_id=sid)
                    self._subscribe_lite(ctl)
                    self.last_rt["lite"] = rt
                    lite_done = True
            try:
                parts = sub.recv_multipart()
            except zmq.Again:
                continue
            try:
                j = json.loads(parts[-1])
            except ValueError:
                continue
            mod = self.lite_subs.get(j.get("sub_id"))
            if mod is None:
                continue
            snap = j.get("snapshot") if isinstance(j.get("snapshot"), dict) else {}
            rt = now_ms()
            with self.lk:
                t = self.to_pi(rt)
                self._keep("lite", t, rt, {"module": mod, **snap})
                if t is not None:
                    self.emit(self.watchers.on_lite(mod, snap, t))
        for sid in list(self.lite_subs):
            ctl.call("unsubscribe", sub_id=sid)
        ctl.close()
        sub.close()

    def _subscribe_lite(self, ctl: JsonLineClient):
        mods = ctl.call("list_modules")
        subs = {}
        for m in (mods or {}).get("modules", []):
            if m.get("type") in ("EPM", "MotorEPMv2"):
                r = ctl.call("module_subscribe_diag", id=m["id"], topic="lite", hz=self.lite_hz)
                if r and r.get("status") == "ok":
                    subs[r["sub_id"]] = m["id"]
        with self.lk:
            self.lite_subs = subs
            self.emit([Event(self.pi_now() or 0.0, "tap", "tap",
                             values={"lite_subscribed": sorted(subs.values())})])

    def _clock_loop(self):
        while self.run.is_set():
            time.sleep(1.0)
            with self.lk:
                pn = self.pi_now()
                if pn is not None:
                    self.emit(self.watchers.clock(pn))
                self._zone_watch(pn)
                self._digest()
                for f in self.files.values():
                    f.flush()
                self.vbin.flush()

    def _zone_watch(self, pn: Optional[float]):
        """zone_dead once the overhead camera, having delivered, is silent ZONE_DEAD_S; zone_back when it returns."""
        if self.zone is None or self.zone.last_rt is None:
            return
        age = (now_ms() - self.zone.last_rt) / 1000.0
        if age > ZONE_DEAD_S and not self.zone_dead:
            self.zone_dead = True
            self.emit([Event(pn or 0.0, "zone_dead", "zone", values={"age_s": round(age, 2),
                                                                    "error": self.zone.last_error})])
        elif age <= ZONE_DEAD_S and self.zone_dead:
            self.zone_dead = False
            self.emit([Event(pn or 0.0, "zone_back", "zone", values={"age_s": round(age, 2)})])

    # ---- queries ------------------------------------------------------------------------------------------------
    def _query_loop(self):
        s = self.ctx.socket(zmq.REP)
        s.setsockopt(zmq.RCVTIMEO, 500)
        s.setsockopt(zmq.LINGER, 0)
        s.bind(f"tcp://127.0.0.1:{self.query_port}")
        while self.run.is_set():
            try:
                req = json.loads(s.recv())
            except zmq.Again:
                continue
            except ValueError:
                s.send_json({"ok": False, "error": "bad json"})
                continue
            try:
                rep = self.handle(req)
            except Exception as e:      # a query must never take the recorder down
                rep = {"ok": False, "error": f"{type(e).__name__}: {e}"}
            s.send(json.dumps(rep, default=str).encode())
        s.close()

    def handle(self, req: dict) -> dict:
        verb = req.get("verb")
        with self.lk:
            if verb == "status":
                rt = now_ms()
                return {"ok": True, "dir": str(self.dir), "uptime_s": round((rt - self.t0) / 1000, 1),
                        "counts": dict(self.counts),
                        "age_s": {k: round((rt - v) / 1000, 2) for k, v in self.last_rt.items()},
                        "pi_now_s": None if self.pi_now() is None else round(self.pi_now() / 1000, 2),
                        "offset_ms": self.offset, "diag_dir": self.diag_dir,
                        "lite": sorted(self.lite_subs.values()), "events": len(self.events),
                        "zone": None if self.zone is None else self.zone.status()}
            if verb == "now":
                return {"ok": True, **self._now()}
            if verb == "window":
                return self._window(req)
            if verb == "events":
                since = req.get("since_ms")
                levels = set(req.get("levels") or ("alert", "context", "count"))
                n = int(req.get("last", 50))
                ev = [e for e in self.events if e.level in levels and (since is None or e.t_ms > since)]
                return {"ok": True, "events": [e.as_dict() | {"line": e.line()} for e in ev[-n:]]}
            if verb == "cam":
                return self._cam(req)
        if verb == "mark":
            return self._mark(str(req.get("text", ""))[:200])
        if verb in ("zone", "zone_record", "zone_clip"):
            if self.zone is None:
                return {"ok": False, "error": "no zone camera (crawl tap --zone DEVICE)"}
            if verb == "zone":
                return self.zone.near(t_ms=req.get("t_ms"), rt=req.get("rt"))
            if verb == "zone_record":
                return self.zone.record(float(req.get("seconds", 60.0)), back_s=float(req.get("back_s", 2.0)))
            return self.zone.clip(float(req["t0"]), float(req["t1"]), Path(req["out_dir"]),
                                  clock=req.get("clock", "t_ms"), label=str(req.get("label", "")))
        return {"ok": False, "error": f"unknown verb {verb!r}"}

    def _latest(self, src: str):
        r = self.rings[src]
        return r[-1] if r else (None, None, None)

    def _now(self) -> dict:
        rt = now_ms()
        out = {"pi_now_s": None if self.pi_now() is None else round(self.pi_now() / 1000, 2)}
        t, srt, st = self._latest("state")
        if st:
            out["state"] = {"age_s": round((rt - srt) / 1000, 2), "mode": st.get("mode"), "stopped": st.get("stopped"),
                            "i_a": st.get("i_a"), "fsr_phys_FL_FR_RL_RR": st.get("fsr"), "tof_m": st.get("tof_m"),
                            "hat_resets": st.get("hat_resets"), "stall_on": self.watchers.stall.on,
                            "stall_median_a": round(self.watchers.stall.med, 3)}
        t, brt, bf = self._latest("bench")
        if bf:
            out["bench"] = {"age_s": round((rt - brt) / 1000, 2), "vbat": bf.get("vbat"),
                            "low_battery": bf.get("low_battery"),
                            "at_limit": [s.get("ch") for s in bf.get("servos") or [] if (s.get("at_limit_s") or 0) > 0]}
        t, drt, d = self._latest("diag")
        if d:
            ps = (d.get("mods") or {}).get("pose_sequencer") or {}
            ws = (d.get("mods") or {}).get("walker_select") or {}
            out["stepper"] = {"age_s": round((rt - drt) / 1000, 2), "engage": ps.get("engage"),
                              "leg": wire.sim_leg_name(ps.get("leg")) if isinstance(ps.get("leg"), int) else None,
                              "phase": ps.get("phase"), "landings": ps.get("landings"), "sag_now": ps.get("sag_now"),
                              "bear_sim_order": ps.get("bear"), "creep": ps.get("creep"),
                              "walker": ws.get("incumbent")}
        t, hrt, h = self._latest("host")
        if h and isinstance(h.get("camera"), dict):
            out["camera"] = {k: h["camera"].get(k) for k in ("up", "fps", "dropped", "mean_level")}
        out["video_age_s"] = round((rt - self.last_rt["video"]) / 1000, 2) if "video" in self.last_rt else None
        if self.zone is not None:
            out["zone"] = self.zone.status()
        out["recent_alerts"] = [e.line() for e in list(self.events) if e.level == "alert"][-5:]
        return out

    def _window(self, req: dict) -> dict:
        src = req.get("src", "state")
        if src not in self.rings:
            return {"ok": False, "error": f"src must be one of {sorted(self.rings)}"}
        pn = self.pi_now()
        t1 = req.get("t1_ms", pn)
        t0 = req.get("t0_ms")
        if t0 is None and t1 is not None:
            t0 = t1 - 1000.0 * float(req.get("last_s", 5.0))
        fields = req.get("fields")
        every = max(1, int(req.get("every", 1)))
        rows = []
        for k, (t, rt, row) in enumerate(r for r in self.rings[src] if r[0] is not None and t0 <= r[0] <= t1):
            if k % every:
                continue
            rows.append({"t_ms": t, **({f: get_path(row, f) for f in fields} if fields else row)})
            if len(rows) >= int(req.get("max", 2000)):
                break
        return {"ok": True, "src": src, "t0_ms": t0, "t1_ms": t1, "rows": rows}

    def _cam(self, req: dict) -> dict:
        if not self.video:
            return {"ok": False, "error": "no video frame received (is ogma_host running with --video?)"}
        at = req.get("t_ms")
        if at is None:
            vt, vrt, hdr, msg = self.video[-1]
        else:
            vt, vrt, hdr, msg = min(self.video, key=lambda v: abs((v[0] or 0) - at))
        _, body = wire.parse_video(msg)
        cam = self.dir / "cam"
        cam.mkdir(exist_ok=True)
        name = f"cam_{int(vt) if vt is not None else int(vrt)}_{hdr.get('seq')}"
        view = cam / f"{name}.png"
        view.write_bytes(wire.png_bytes(wire.video_rgb(hdr, body), scale=int(req.get("scale", 4))))
        out = {"ok": True, "path": str(view), "t_ms": vt, "seq": hdr.get("seq"), "age_s": round((now_ms() - vrt) / 1000, 2),
               "src": hdr.get("src")}
        if req.get("brain"):
            bp = cam / f"{name}_brain.png"
            bp.write_bytes(wire.png_bytes(wire.video_brain(hdr, body), scale=8))
            out["brain_path"] = str(bp)
        return out

    def _mark(self, text: str) -> dict:
        if not text:
            return {"ok": False, "error": "mark needs text"}
        rep = None
        s = self.ctx.socket(zmq.REQ)
        s.setsockopt(zmq.RCVTIMEO, 1500)
        # A REQ's send blocks for ever while its peer is unreachable: one mark sent while the Pi was down (a brownout,
        # 2026-11-24) hung the tap's query thread, and every later query with it.
        s.setsockopt(zmq.SNDTIMEO, 1500)
        s.setsockopt(zmq.IMMEDIATE, 1)
        s.setsockopt(zmq.LINGER, 0)
        s.connect(f"tcp://{self.host}:{self.ports['verbs']}")
        try:
            s.send_json({"verb": "mark", "text": text})
            rep = s.recv_json()
        except zmq.Again:
            rep = None
        finally:
            s.close()
        with self.lk:
            self.emit([Event(self.pi_now() or 0.0, "mark", "tap", values={"text": text,
                                                                          "benchd": bool(rep and rep.get("ok"))})])
        return {"ok": True, "benchd": rep}

    # ---- lifecycle ----------------------------------------------------------------------------------------------
    def start(self):
        for fn in (self._state_loop, self._bench_loop, self._video_loop, self._diag_loop, self._host_loop,
                   self._clock_loop, self._query_loop):
            th = threading.Thread(target=fn, name=fn.__name__, daemon=True)
            th.start()
            self.threads.append(th)
        if self.zone is not None:
            self.zone.start()
        with self.lk:
            self.emit([Event(0.0, "tap", "tap", values={"dir": str(self.dir), "host": self.host,
                                                        "zone": None if self.zone is None else self.zone.device})])

    def stop(self):
        self.run.clear()
        if self.zone is not None:
            self.zone.stop()
        p = getattr(self, "_diag_proc", None)
        if p is not None:
            p.kill()
        for th in self.threads:
            th.join(timeout=3)
        with self.lk:
            self._meta({"stopped": time.strftime("%Y-%m-%d %H:%M:%S"), "counts": dict(self.counts)})
            for f in self.files.values():
                f.close()
            self.log.close()
            self.vbin.close()
            for k in list(self.files):
                src = self.dir / f"{k}.jsonl"
                with open(src, "rb") as fi, gzip.open(str(src) + ".gz", "wb") as fo:
                    shutil.copyfileobj(fi, fo)
                if os.path.getsize(str(src) + ".gz") > 0 or os.path.getsize(src) == 0:
                    src.unlink()      # the copy is home and complete (gzip closed above) before the original goes


def _git_commit() -> Optional[str]:
    try:
        return subprocess.run(["git", "rev-parse", "--short", "HEAD"], capture_output=True, text=True,
                              cwd=Path(__file__).resolve().parent, timeout=5).stdout.strip() or None
    except (OSError, subprocess.SubprocessError):
        return None


def main(argv: list) -> int:
    import argparse
    ap = argparse.ArgumentParser(prog="crawl tap", description="record the robot's streams and run the watchers")
    ap.add_argument("--host", default=os.environ.get("CRAWL_HOST", "picrawler.local"))
    ap.add_argument("--out", default="~/xaq_robot_runs")
    ap.add_argument("--label", default="")
    ap.add_argument("--diag", choices=("ssh", "off"), default="ssh")
    ap.add_argument("--lite-hz", type=float, default=10.0)
    ap.add_argument("--query-port", type=int, default=QUERY_PORT)
    ap.add_argument("--zone", default="auto",
                    help="the overhead webcam: a device path or index, 'off', or 'auto' ($CRAWL_ZONE_CAM, else the "
                         "first Logitech by id)")
    a = ap.parse_args(argv)
    zone = find_device(a.zone)
    tap = Tap(a.host, Path(a.out), diag=a.diag, lite_hz=a.lite_hz, query_port=a.query_port, label=a.label,
              zone=zone)
    done = threading.Event()
    signal.signal(signal.SIGINT, lambda *_: done.set())
    signal.signal(signal.SIGTERM, lambda *_: done.set())
    tap.start()
    print(f"crawl tap: recording to {tap.dir}  (queries on 127.0.0.1:{a.query_port}; Ctrl-C to stop)", flush=True)
    print(f"crawl tap: live events in {tap.dir / 'events.log'}", flush=True)
    print(f"crawl tap: zone camera {zone or 'off'}", flush=True)
    done.wait()
    tap.stop()
    print(f"crawl tap: stopped; record in {tap.dir}", flush=True)
    return 0
