"""The robot's wire formats, as the harness reads them.  No sockets here: parsing, decoding, and the leg names.

Sources (pi_host/PROTOCOL.md, pi_host/src/ogma_host.cpp):
  bench   tcp://<pi>:5591  "bench " + JSON, 10 Hz        benchd's telemetry frame (t_mono_ms, Pi CLOCK_MONOTONIC)
  state   tcp://<pi>:5592  "state " + JSON, 50 Hz        benchd's state feed (t, Pi CLOCK_MONOTONIC ms)
  verbs   tcp://<pi>:5590  REQ/REP JSON                  benchd's calibration channel (stage 0 uses `mark`, `status`)
  inspect tcp://<pi>:7400  newline JSON                  ogma_host's inspector control (host_sensors, list_modules, ...)
  diag    tcp://<pi>:7401  ZMQ PUB                       ogma_host's diag fan-out (topic "lite" for the EPMs)
  video   tcp://<pi>:7402  "video " + JSON header + "\n" + planes, conflated, one frame per message
"""
from __future__ import annotations

import json
import struct
import zlib
from typing import Optional

PORTS = {"verbs": 5590, "bench": 5591, "state": 5592, "inspect": 7400, "diag": 7401, "video": 7402}

# ---- the legs -------------------------------------------------------------------------------------------------
# The leg-naming mirror (docs/plans-and-designs/picrawler_sim2real_port.md): the brain's leg names are the
# simulator's, and sim "fl" is the PHYSICAL front-right.  The stepper's leg index is in the brain's order
# (0 fl, 1 fr, 2 rl, 3 rr); benchd's fsr[4] is in PHYSICAL order (A0-A3 = FL, FR, RL, RR).
SIM_LEGS = ("fl", "fr", "rl", "rr")
PHYS_LEGS = ("FL", "FR", "RL", "RR")
SIM_TO_PHYS = {"fl": "FR", "fr": "FL", "rl": "RR", "rr": "RL"}


def sim_leg_name(i: int) -> str:
    """'sim fl = phys FR' for a brain-order leg index; '-' for none."""
    if not isinstance(i, int) or not 0 <= i < 4:
        return "-"
    s = SIM_LEGS[i]
    return f"sim {s} = phys {SIM_TO_PHYS[s]}"


def phys_index_of_sim(i: int) -> int:
    """The fsr[] index (physical order) of a brain-order leg index."""
    return PHYS_LEGS.index(SIM_TO_PHYS[SIM_LEGS[i]])


# ---- topic-prefixed JSON (bench, state) ------------------------------------------------------------------------
def parse_prefixed(msg: bytes, topic: bytes) -> Optional[dict]:
    """b'bench {...}' -> dict; None if the topic does not match or the JSON is bad."""
    pre = topic + b" "
    if not msg.startswith(pre):
        return None
    try:
        return json.loads(msg[len(pre):])
    except (ValueError, UnicodeDecodeError):
        return None


# ---- video ------------------------------------------------------------------------------------------------------
def parse_video(msg: bytes) -> Optional[tuple]:
    """b'video {hdr}\\n<planes>' -> (header dict, body bytes); None if malformed.

    Every plane's geometry travels in the header (ogma_host's comment: the camera reader broke once on an assumed
    geometry), so nothing here assumes a size."""
    if not msg.startswith(b"video "):
        return None
    i = msg.find(b"\n")
    if i < 0:
        return None
    try:
        hdr = json.loads(msg[6:i])
    except (ValueError, UnicodeDecodeError):
        return None
    return hdr, msg[i + 1:]


def _plane(body: bytes, spec: dict):
    import numpy as np
    w, h, off = int(spec["w"]), int(spec["h"]), int(spec["off"])
    if w <= 0 or h <= 0 or off < 0 or off + w * h > len(body):
        raise ValueError(f"plane {w}x{h}@{off} does not fit a {len(body)}-byte body")
    return np.frombuffer(body, np.uint8, w * h, off).reshape(h, w)


def video_rgb(hdr: dict, body: bytes):
    """The camera's preview plane as an HxWx3 uint8 array (YUV420 -> RGB, BT.601), or HxW for an L8 frame."""
    import numpy as np
    y = _plane(body, hdr["view"]).astype(np.float32)
    if hdr.get("fmt") != "YUV420" or "view_u" not in hdr:
        return y.astype(np.uint8)
    u = _plane(body, hdr["view_u"]).astype(np.float32) - 128.0
    v = _plane(body, hdr["view_v"]).astype(np.float32) - 128.0
    fy, fx = y.shape[0] // u.shape[0], y.shape[1] // u.shape[1]
    u = np.repeat(np.repeat(u, fy, 0), fx, 1)[: y.shape[0], : y.shape[1]]
    v = np.repeat(np.repeat(v, fy, 0), fx, 1)[: y.shape[0], : y.shape[1]]
    rgb = np.stack([y + 1.402 * v, y - 0.344136 * u - 0.714136 * v, y + 1.772 * u], -1)
    return np.clip(rgb, 0, 255).astype(np.uint8)


def video_brain(hdr: dict, body: bytes):
    """The brain's own input plane (32x32 luma, centre-cropped): what the retinal EPM actually sees."""
    return _plane(body, hdr["brain"])


def png_bytes(img, scale: int = 1) -> bytes:
    """A PNG of an HxW (grey) or HxWx3 (RGB) uint8 array, enlarged by an integer nearest-neighbour `scale`.
    Written by hand so the harness needs only numpy (the laptop's venv has no PIL)."""
    import numpy as np
    a = np.ascontiguousarray(img, dtype=np.uint8)
    if scale > 1:
        a = np.repeat(np.repeat(a, scale, 0), scale, 1)
    h, w = a.shape[:2]
    colour = 2 if a.ndim == 3 else 0
    raw = b"".join(b"\x00" + a[r].tobytes() for r in range(h))

    def chunk(tag: bytes, data: bytes) -> bytes:
        return struct.pack(">I", len(data)) + tag + data + struct.pack(">I", zlib.crc32(tag + data) & 0xFFFFFFFF)

    return (b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", struct.pack(">IIBBBBB", w, h, 8, colour, 0, 0, 0))
            + chunk(b"IDAT", zlib.compress(raw, 6)) + chunk(b"IEND", b""))
