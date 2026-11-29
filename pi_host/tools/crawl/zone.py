"""The zone camera: the laptop's overhead webcam on the test zone (plan §10.5).  ON THE LAPTOP.

A harness instrument, never a brain input: what the webcam sees reaches the record, the report card and (later) the
harness's own safety checks, and nothing of it is sent to the robot.  Ground truth for the experimenter is exactly what
the brain may not have (CLAUDE.md §5.2).

    capture   the device at 1280x720 MJPG, a frame taken every 1/ZONE_FPS s     -> a ring of JPEGs in memory (ZONE_RING_S)
    disk      zone/z_<rt>_<seq>.jpg at ZONE_RECORD_HZ while a record window is   -> zone_index.jsonl (rt, t_ms, seq, path)
              open (an experiment, or 3 s either side of a burst alert), at ZONE_KEEP_HZ outside (0: none), and any
              frame asked for (`zone`, the navigator's looks)
    clip      the frames of a window as a contact sheet (one image an agent can read) and an H.264 mp4 in real time
              (for the operator; imageio-ffmpeg's ffmpeg, else OpenCV's MPEG-4)

A frame every 500 ms in a record window, not every frame (operator, 2026-11-29): a 10-minute lap at 15 fps was ~9 000
JPEGs, and the tap's folder had reached 40 GB in two days.

Clocks: `rt` is the laptop's epoch ms at the read; `t_ms` is that mapped onto the Pi's clock by the tap's offset (None
before the tap has a state feed).  The webcam's own latency (~0.1 s) is not removed.

The device: --zone DEVICE, else $CRAWL_ZONE_CAM, else the first Logitech by id (/dev/v4l/by-id/usb-046d_*-index0), the
camera the operator pointed at the zone on 2026-11-24.  The laptop's own camera is never picked by `auto`.
"""
from __future__ import annotations

import glob
import json
import os
import threading
import time
from collections import deque
from pathlib import Path
from typing import Callable, Optional

ZONE_FPS = 15.0
ZONE_KEEP_HZ = 0.0             # outside a record window: nothing on disk (operator, 2026-11-29; it was 1 Hz, ~5 GB a day)
ZONE_RECORD_HZ = 2.0           # in a record window: a frame every 500 ms (operator, 2026-11-29; it was every frame)
CLIP_CRF = 28                  # the clip's H.264 quality (lower = better and bigger)
ZONE_RING_S = 120.0
ZONE_DEAD_S = 2.0
SIZE = (1280, 720)
QUALITY = 80
SHEET_N = 12
SHEET_COLS = 4
SHEET_TILE = (480, 270)


def now_ms() -> float:
    return time.time() * 1000.0


def find_device(spec: Optional[str]) -> Optional[str]:
    """'off' -> None; a path or an index -> itself; 'auto' -> $CRAWL_ZONE_CAM, else the first Logitech by id."""
    if spec in (None, "", "off", "none"):
        return None
    if spec != "auto":
        return spec
    env = os.environ.get("CRAWL_ZONE_CAM")
    if env:
        return None if env in ("off", "none") else env
    found = sorted(glob.glob("/dev/v4l/by-id/usb-046d_*-video-index0"))
    return found[0] if found else None


def _cv2_opener(device: str):
    import cv2
    dev = int(device) if str(device).isdigit() else device
    cap = cv2.VideoCapture(dev, cv2.CAP_V4L2)
    if not cap.isOpened():
        return None
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, SIZE[0])
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, SIZE[1])
    cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
    cap.set(cv2.CAP_PROP_FPS, 30)
    # the camera's own JPEG, undecoded: a decode and re-encode per frame in this process held the record to 7.4 fps of the
    # 10 asked (2026-11-25), while the camera itself delivers 30 at 1280x720 MJPG
    cap.set(cv2.CAP_PROP_CONVERT_RGB, 0)
    return cap


class ZoneCam:
    def __init__(self, device: str, out_dir: Path, to_pi: Callable[[float], Optional[float]] = lambda rt: None,
                 fps: float = ZONE_FPS, keep_hz: float = ZONE_KEEP_HZ, ring_s: float = ZONE_RING_S,
                 opener: Optional[Callable] = None, record_hz: float = ZONE_RECORD_HZ):
        self.device = device
        self.dir = Path(out_dir) / "zone"
        self.dir.mkdir(parents=True, exist_ok=True)
        self.index = open(Path(out_dir) / "zone_index.jsonl", "a", buffering=1)
        self.to_pi, self.fps, self.keep_hz, self.ring_s, self.record_hz = to_pi, fps, keep_hz, ring_s, record_hz
        self.opener = opener or _cv2_opener
        self.lk = threading.Lock()
        self.ring = deque()              # dicts: seq, rt, t_ms, jpg, path
        self.written = deque(maxlen=200000)   # (rt, t_ms, seq, path) of every frame on disk
        self.record_until_rt = 0.0
        self.kept_rt = 0.0
        self.taken_rt = 0.0
        self.last_rt: Optional[float] = None
        self.seq = 0
        self.errors = 0
        self.opened = False
        self.last_error: Optional[str] = None
        self.run = threading.Event()
        self.th: Optional[threading.Thread] = None

    # ---- capture ------------------------------------------------------------------------------------------------
    def start(self):
        self.run.set()
        self.th = threading.Thread(target=self._loop, name="zone", daemon=True)
        self.th.start()

    def stop(self):
        self.run.clear()
        if self.th is not None:
            self.th.join(timeout=3)
        self.index.close()

    def _loop(self):
        import cv2
        import numpy as np
        cap = None
        while self.run.is_set():
            if cap is None:
                try:
                    cap = self.opener(self.device)
                except Exception as e:      # a missing camera must never take the tap down
                    cap, self.last_error = None, f"{type(e).__name__}: {e}"
                self.opened = cap is not None
                if cap is None:
                    self.last_error = self.last_error or f"cannot open {self.device}"
                    time.sleep(2.0)
                    continue
            ok, frame = cap.read()
            if not ok or frame is None:
                self.errors += 1
                self.last_error = "read failed"
                try:
                    cap.release()
                except Exception:
                    pass
                cap, self.opened = None, False
                time.sleep(1.0)
                continue
            rt = now_ms()
            period = 1000.0 / self.fps
            if rt < self.taken_rt + period - 0.5 * (1000.0 / 30.0):
                continue                    # the read drains the driver's queue at its own rate; we keep ZONE_FPS
            # a fixed schedule, not "since the last take": the gap-based gate skipped two frames in three whenever the
            # camera ran a little under 30 fps (11.6 fps of 15, 2026-11-25)
            self.taken_rt = rt if rt - self.taken_rt > 2.0 * period else self.taken_rt + period
            if frame.ndim <= 2 and (frame.ndim == 1 or 1 in frame.shape) and frame.dtype == np.uint8:
                buf = frame.tobytes()            # the camera's MJPEG frame as it came (CONVERT_RGB 0)
                if buf[:2] == b"\xff\xd8":
                    self._take(rt, buf)
                    continue
            ok, jpg = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, QUALITY])
            if not ok:
                self.errors += 1
                continue
            self._take(rt, jpg.tobytes())
        if cap is not None:
            cap.release()
        self.opened = False

    def _take(self, rt: float, jpg: bytes):
        with self.lk:
            self.seq += 1
            fr = {"seq": self.seq, "rt": rt, "t_ms": self.to_pi(rt), "jpg": jpg, "path": None}
            self.ring.append(fr)
            while self.ring and rt - self.ring[0]["rt"] > self.ring_s * 1000.0:
                self.ring.popleft()
            self.last_rt = rt
            if rt - self.kept_rt >= self._period(rt):
                self.kept_rt = rt
                self._write(fr)

    def _period(self, rt: float) -> float:
        """The spacing kept on disk at rt (ms): ZONE_RECORD_HZ in a record window, ZONE_KEEP_HZ outside, less half a
        capture period so a 15 fps stream lands on every 7th-8th frame rather than drifting to every 8th-9th."""
        hz = self.record_hz if rt <= self.record_until_rt else self.keep_hz
        return 1000.0 / hz - 0.5 * 1000.0 / self.fps if hz > 0 else float("inf")

    def _thin_write(self, frames) -> None:
        """Write the ring frames among `frames` (in time order) that keep the record spacing from the last kept."""
        last = None
        for fr in frames:
            if fr["path"]:
                last = fr["rt"]
            elif last is None or fr["rt"] - last >= 1000.0 / self.record_hz - 0.5 * 1000.0 / self.fps:
                self._write(fr)
                last = fr["rt"]

    def _write(self, fr: dict):
        if fr["path"]:
            return
        p = self.dir / f"z_{int(fr['rt'])}_{fr['seq']}.jpg"
        p.write_bytes(fr["jpg"])
        fr["path"] = str(p)
        self.written.append((fr["rt"], fr["t_ms"], fr["seq"], fr["path"]))
        self.index.write(json.dumps({"rt": round(fr["rt"], 1), "t_ms": fr["t_ms"], "seq": fr["seq"],
                                     "path": fr["path"]}) + "\n")

    # ---- windows ------------------------------------------------------------------------------------------------
    def record(self, seconds: float, back_s: float = 0.0) -> dict:
        """Keep a frame every 1/record_hz s from back_s ago (what the ring still has) until seconds from now."""
        rt = now_ms()
        with self.lk:
            self.record_until_rt = max(self.record_until_rt, rt + 1000.0 * seconds)
            self._thin_write([fr for fr in self.ring if fr["rt"] >= rt - 1000.0 * back_s])
            return {"ok": True, "until_rt": self.record_until_rt, "hz": self.record_hz}

    def _frames(self, t0: float, t1: float, clock: str) -> list:
        """The frames in [t0, t1] on `clock` ('t_ms' Pi or 'rt' laptop) on disk, writing ring frames at the record
        spacing where the window has none."""
        key = 1 if clock == "t_ms" else 0
        with self.lk:
            self._thin_write([fr for fr in self.ring if fr[clock] is not None and t0 <= fr[clock] <= t1])
            got = {w[2]: w for w in self.written if w[key] is not None and t0 <= w[key] <= t1}
        return [got[k] for k in sorted(got)]

    def near(self, t_ms: Optional[float] = None, rt: Optional[float] = None) -> dict:
        """The frame nearest a time (Pi clock, else laptop clock; default the latest), written to disk."""
        with self.lk:
            if not self.ring and not self.written:
                return {"ok": False, "error": f"no zone frame yet ({self.last_error or 'starting'})"}
            if t_ms is None and rt is None:
                fr = self.ring[-1] if self.ring else None
                if fr is not None:
                    self._write(fr)
                    w = (fr["rt"], fr["t_ms"], fr["seq"], fr["path"])
                else:
                    w = self.written[-1]
            else:
                key, at = (1, t_ms) if t_ms is not None else (0, rt)
                cands = [(f["rt"], f["t_ms"], f["seq"], None, f) for f in self.ring] + [w + (None,) for w in self.written]
                cands = [c for c in cands if c[key] is not None]
                if not cands:
                    return {"ok": False, "error": "no zone frame on that clock (no Pi offset yet?)"}
                c = min(cands, key=lambda c: abs(c[key] - at))
                if c[4] is not None:
                    self._write(c[4])
                    w = (c[0], c[1], c[2], c[4]["path"])
                else:
                    w = c[:4]
        return {"ok": True, "path": w[3], "rt": w[0], "t_ms": w[1], "seq": w[2],
                "age_s": round((now_ms() - w[0]) / 1000.0, 2)}

    def clip(self, t0: float, t1: float, out_dir: Path, clock: str = "t_ms", label: str = "",
             n_sheet: int = SHEET_N, mp4: bool = True) -> dict:
        """The window's frames as a contact sheet (sheet.jpg) and a video (clip.mp4) in out_dir."""
        import cv2
        import numpy as np
        frames = self._frames(t0, t1, clock)
        out_dir = Path(out_dir)
        out_dir.mkdir(parents=True, exist_ok=True)
        rep: dict = {"ok": True, "frames": len(frames), "t0": t0, "t1": t1, "clock": clock}
        if not frames:
            rep.update(ok=False, error="no zone frames in that window")
            return rep
        span = (frames[-1][0] - frames[0][0]) / 1000.0
        rep["fps_eff"] = round((len(frames) - 1) / span, 2) if span > 0 else None
        key = 1 if clock == "t_ms" else 0
        n = min(n_sheet, len(frames))
        pick = [frames[round(k * (len(frames) - 1) / max(1, n - 1))] for k in range(n)]
        tw, th = SHEET_TILE
        rows = (n + SHEET_COLS - 1) // SHEET_COLS
        sheet = np.zeros((rows * th, SHEET_COLS * tw, 3), np.uint8)
        for k, w in enumerate(pick):
            img = cv2.imread(w[3])
            if img is None:
                continue
            img = cv2.resize(img, (tw, th), interpolation=cv2.INTER_AREA)
            dt = (w[key] - t0) / 1000.0 if w[key] is not None else (w[0] - frames[0][0]) / 1000.0
            text = f"{label} +{dt:.1f}s".strip()
            cv2.rectangle(img, (0, 0), (8 + 11 * len(text), 24), (0, 0, 0), -1)
            cv2.putText(img, text, (4, 17), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 1, cv2.LINE_AA)
            r, c = divmod(k, SHEET_COLS)
            sheet[r * th:(r + 1) * th, c * tw:(c + 1) * tw] = img
        sp = out_dir / "sheet.jpg"
        cv2.imwrite(str(sp), sheet, [cv2.IMWRITE_JPEG_QUALITY, 85])
        rep["sheet"] = str(sp)
        rep["sheet_times_s"] = [round(((w[key] - t0) if w[key] is not None else (w[0] - frames[0][0])) / 1000.0, 2)
                                for w in pick]
        if mp4 and (vp := self._mp4_ffmpeg(frames, out_dir)) is not None:
            rep["mp4"], rep["mp4_codec"] = str(vp), "h264"
        elif mp4:
            first = cv2.imread(frames[0][3])
            if first is not None:
                h, wd = first.shape[:2]
                vp = out_dir / "clip.mp4"
                vw = cv2.VideoWriter(str(vp), cv2.VideoWriter_fourcc(*"mp4v"), float(rep["fps_eff"] or self.fps),
                                     (wd, h))
                if vw.isOpened():
                    for w in frames:
                        img = cv2.imread(w[3])
                        if img is not None and img.shape[:2] == (h, wd):
                            vw.write(img)
                    vw.release()
                    rep["mp4"], rep["mp4_codec"] = str(vp), "mp4v"
        return rep

    @staticmethod
    def _mp4_ffmpeg(frames: list, out_dir: Path) -> Optional[Path]:
        """The frames concatenated into an H.264 clip.mp4 in real time (each frame shown until the next was taken), or
        None when no ffmpeg is at hand or it fails (the caller falls back to OpenCV)."""
        import subprocess
        try:
            import imageio_ffmpeg
            exe = imageio_ffmpeg.get_ffmpeg_exe()
        except Exception:
            return None
        lst = out_dir / "clip_frames.txt"
        vp = out_dir / "clip.mp4"
        try:
            with open(lst, "w") as f:
                for k, w in enumerate(frames):
                    f.write(f"file '{Path(w[3]).resolve()}'\n")
                    if k + 1 < len(frames):
                        f.write(f"duration {max(0.02, (frames[k + 1][0] - w[0]) / 1000.0):.3f}\n")
                f.write(f"file '{Path(frames[-1][3]).resolve()}'\n")   # the concat demuxer drops the last duration
            r = subprocess.run([exe, "-y", "-loglevel", "error", "-f", "concat", "-safe", "0", "-i", str(lst),
                                "-vsync", "vfr", "-c:v", "libx264", "-preset", "medium", "-crf", str(CLIP_CRF),
                                "-pix_fmt", "yuv420p", "-movflags", "+faststart", str(vp)],
                               capture_output=True, text=True, timeout=600)
            ok = r.returncode == 0 and vp.exists() and vp.stat().st_size > 0
        except Exception:
            ok = False
        finally:
            lst.unlink(missing_ok=True)
        return vp if ok else None

    def status(self) -> dict:
        rt = now_ms()
        return {"device": self.device, "opened": self.opened, "frames": self.seq, "written": len(self.written),
                "age_s": None if self.last_rt is None else round((rt - self.last_rt) / 1000.0, 2),
                "errors": self.errors, "last_error": self.last_error,
                "recording": rt <= self.record_until_rt}


def snapshot(device: str, out: Path) -> Path:
    """One frame straight from the device (no tap running), a few frames in so the exposure has settled."""
    import cv2
    cap = _cv2_opener(device)
    if cap is None:
        raise RuntimeError(f"cannot open {device}")
    try:
        frame = None
        for _ in range(15):
            ok, f = cap.read()
            if ok:
                frame = f
        if frame is None:
            raise RuntimeError(f"no frame from {device}")
    finally:
        cap.release()
    out = Path(out)
    out.parent.mkdir(parents=True, exist_ok=True)
    buf = frame.tobytes()
    if (frame.ndim == 1 or 1 in frame.shape) and buf[:2] == b"\xff\xd8":
        out.write_bytes(buf)    # the camera's own JPEG (the opener sets CONVERT_RGB 0); imwrite made it a 1-pixel strip
    else:
        cv2.imwrite(str(out), frame, [cv2.IMWRITE_JPEG_QUALITY, 90])
    return out
