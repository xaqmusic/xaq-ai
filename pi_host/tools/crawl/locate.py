"""The overhead locator: where the robot stands on the floor, from the zone camera (a harness scaffold, never a brain input).

The zone camera looks down on the arena. A calibration file maps its pixels to a floor frame in centimetres and names the
safe floor, the keep-out zones and the start mark; a background image of the empty floor lets the robot be found as what
differs from it. The robot's place is the centroid of that difference, mapped to the floor. Heading is NOT read from the
image (the robot is a tangle of wires from above): the reset navigator takes it from the stepper's own readback and from
the direction of each straight leg as the camera sees it.

    calib json  {"corners_px": [[x,y] TL, TR, BR, BL of the sheet], "sheet_cm": [w, h], "safe_px": [[x,y]...],
                 "keep_out_px": [[[x,y]...], ...], "start": {"x_cm", "y_cm", "heading_deg"} | null, "bg": "bg.png"}
    floor frame  origin at the sheet's top-left corner as the camera sees it; x to the right of the image, y toward the
                 camera (down the image), cm.  Heading in degrees, clockwise as seen from above, 0 = +x, 90 = +y (toward
                 the camera); a right turn of the robot increases it.

The body stands ~10 cm above the floor, so its centroid projects a few cm off its true place; the start mark is measured the
same way, so returning to it cancels the bias. The position is good to a few cm on the sheet and a short extrapolation off it.
"""
from __future__ import annotations

import json
import math
from pathlib import Path
from typing import Optional

CALIB_DIR = Path.home() / "xaq_robot_runs" / "zone_calib" / "oh"
CALIB = CALIB_DIR / "zone_oh.json"


def _cv():
    import cv2
    import numpy as np
    return cv2, np


def load_calib(path: Path = CALIB) -> dict:
    cv2, np = _cv()
    c = json.loads(Path(path).read_text())
    w, h = c["sheet_cm"]
    src = np.float32(c["corners_px"]); dst = np.float32([[0, 0], [w, 0], [w, h], [0, h]])
    c["_H"] = cv2.getPerspectiveTransform(src, dst)          # px -> cm
    c["_Hinv"] = cv2.getPerspectiveTransform(dst, src)       # cm -> px
    c["_dir"] = Path(path).parent
    return c


def px_to_cm(c: dict, x: float, y: float) -> tuple:
    cv2, np = _cv()
    p = cv2.perspectiveTransform(np.float32([[[x, y]]]), c["_H"])[0, 0]
    return float(p[0]), float(p[1])


def cm_to_px(c: dict, x: float, y: float) -> tuple:
    cv2, np = _cv()
    p = cv2.perspectiveTransform(np.float32([[[x, y]]]), c["_Hinv"])[0, 0]
    return float(p[0]), float(p[1])


def inside_px(poly, x: float, y: float) -> bool:
    cv2, np = _cv()
    return cv2.pointPolygonTest(np.float32(poly).reshape(-1, 1, 2), (float(x), float(y)), False) >= 0


def build_background(frames: list, out: Path) -> Path:
    """The empty floor: the per-pixel median of frames with the robot in different places (each pixel must be free of the
    robot in most of them -- three places a body-width apart are enough)."""
    cv2, np = _cv()
    ims = [cv2.imread(str(f)) for f in frames]
    ims = [i for i in ims if i is not None]
    if len(ims) < 3:
        raise ValueError("a background needs at least 3 readable frames")
    bg = np.median(np.stack(ims), axis=0).astype(np.uint8)
    cv2.imwrite(str(out), bg)
    return Path(out)


def locate(frame_path, c: Optional[dict] = None, near_px: Optional[tuple] = None) -> dict:
    """The robot's place in one frame: {ok, x_px, y_px, x_cm, y_cm, area_px, in_safe, in_keep_out, why}."""
    cv2, np = _cv()
    c = c or load_calib()
    im = cv2.imread(str(frame_path))
    if im is None:
        return {"ok": False, "why": f"cannot read {frame_path}"}
    bgp = c["_dir"] / c.get("bg", "bg.png")
    bg = cv2.imread(str(bgp))
    if bg is None:
        return {"ok": False, "why": f"no background at {bgp} (crawl locate bg FRAME FRAME FRAME)"}
    if bg.shape != im.shape:
        return {"ok": False, "why": f"background {bg.shape} and frame {im.shape} differ"}
    a = cv2.GaussianBlur(cv2.cvtColor(im, cv2.COLOR_BGR2LAB), (5, 5), 0).astype(np.int16)
    b = cv2.GaussianBlur(cv2.cvtColor(bg, cv2.COLOR_BGR2LAB), (5, 5), 0).astype(np.int16)
    d = np.abs(a - b); score = d[:, :, 0] + 2 * (d[:, :, 1] + d[:, :, 2])   # colour counts double: shadows mostly change L
    m = (score > c.get("diff_thr", 40)).astype(np.uint8) * 255
    m = cv2.morphologyEx(m, cv2.MORPH_OPEN, np.ones((7, 7), np.uint8))     # the hanging lead and noise are thin
    m = cv2.morphologyEx(m, cv2.MORPH_CLOSE, np.ones((25, 25), np.uint8))  # the legs and body join into one blob
    n, lab, stats, cents = cv2.connectedComponentsWithStats(m)
    best, best_s = None, -1.0
    for i in range(1, n):
        area = stats[i, cv2.CC_STAT_AREA]
        if area < c.get("min_area_px", 1500):
            continue
        s = float(area)
        if near_px is not None:   # prefer the blob near where the robot was
            s /= 1.0 + math.hypot(cents[i][0] - near_px[0], cents[i][1] - near_px[1]) / 150.0
        if s > best_s:
            best, best_s = i, s
    if best is None:
        return {"ok": False, "why": "no robot-sized difference from the background"}
    ys, xs = np.nonzero(lab == best)
    x_px, y_px = float(xs.mean()), float(ys.mean())
    x_cm, y_cm = px_to_cm(c, x_px, y_px)
    keep = any(inside_px(k, x_px, y_px) for k in c.get("keep_out_px", []))
    x0, y0, w, h = (int(stats[best, k]) for k in (cv2.CC_STAT_LEFT, cv2.CC_STAT_TOP, cv2.CC_STAT_WIDTH, cv2.CC_STAT_HEIGHT))
    # the blob's extent against the safe floor: a toe can cross the line before the centroid does
    corners_safe = all(inside_px(c["safe_px"], x, y) for x, y in ((x0, y0), (x0 + w, y0), (x0, y0 + h), (x0 + w, y0 + h))) if c.get("safe_px") else True
    head = heading_from_markers(im, c, (x0, y0, w, h))
    return {"ok": True, "x_px": round(x_px, 1), "y_px": round(y_px, 1), "x_cm": round(x_cm, 1), "y_cm": round(y_cm, 1),
            "heading_deg": head.get("heading_deg"), "markers": head,
            "area_px": int(stats[best, cv2.CC_STAT_AREA]), "box_px": [x0, y0, w, h],
            "in_safe": inside_px(c["safe_px"], x_px, y_px) if c.get("safe_px") else True, "box_in_safe": corners_safe,
            "in_keep_out": keep, "why": None}


def heading_from_markers(im, c: dict, box) -> dict:
    """The robot's heading from two coloured patches on its top (calib "markers": {"nose": [[h,s,v lo], [h,s,v hi]],
    "tail": [...]}, OpenCV HSV, hue 0-179): the direction tail -> nose on the floor. Both patches stand at the same height,
    so the camera's tilt shifts them alike and the direction survives the parallax. {} when no markers are configured."""
    cv2, np = _cv()
    mk = c.get("markers")
    if not mk:
        return {}
    x0, y0, w, h = box; pad = 30
    xa, ya = max(0, x0 - pad), max(0, y0 - pad)
    roi = im[ya:y0 + h + pad, xa:x0 + w + pad]
    hsv = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)
    found = {}
    for name in ("nose", "tail"):
        rng = mk.get(name)
        if not rng:
            continue
        m = np.zeros(hsv.shape[:2], np.uint8)
        for lo, hi in ([rng] if isinstance(rng[0][0], (int, float)) else rng):   # one range, or several (a red wraps hue 0)
            m |= cv2.inRange(hsv, tuple(lo), tuple(hi))
        m = cv2.morphologyEx(m, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
        n, lab, st, ce = cv2.connectedComponentsWithStats(m)
        if n < 2:
            continue
        k = 1 + int(np.argmax(st[1:, cv2.CC_STAT_AREA]))
        if st[k, cv2.CC_STAT_AREA] < mk.get("min_area_px", 30):
            continue
        found[name] = (float(ce[k][0] + xa), float(ce[k][1] + ya), int(st[k, cv2.CC_STAT_AREA]))
    out = {k: [round(v[0], 1), round(v[1], 1), v[2]] for k, v in found.items()}
    if "nose" in found and "tail" in found:
        nx, ny = px_to_cm(c, found["nose"][0], found["nose"][1]); tx, ty = px_to_cm(c, found["tail"][0], found["tail"][1])
        out["heading_deg"] = round(math.degrees(math.atan2(ny - ty, nx - tx)), 1)
        out["sep_cm"] = round(math.hypot(nx - tx, ny - ty), 1)
    return out


def annotate(frame_path, out_path, c: Optional[dict] = None, loc: Optional[dict] = None, heading_deg: Optional[float] = None,
             target: Optional[dict] = None, path_cm: Optional[list] = None, text: str = "") -> Path:
    """The overhead frame with the safe floor (green), keep-out (red), the target (cyan), the robot's place and heading
    (yellow) and its path so far -- the one image a monitor reads."""
    cv2, np = _cv()
    c = c or load_calib()
    im = cv2.imread(str(frame_path))
    if c.get("safe_px"):
        cv2.polylines(im, [np.int32(c["safe_px"])], True, (0, 200, 0), 2)
    for k in c.get("keep_out_px", []):
        cv2.polylines(im, [np.int32(k)], True, (0, 0, 255), 2)
    def arrow(x_cm, y_cm, hd, col, ln=12.0):
        p = cm_to_px(c, x_cm, y_cm); q = cm_to_px(c, x_cm + ln * math.cos(math.radians(hd)), y_cm + ln * math.sin(math.radians(hd)))
        cv2.arrowedLine(im, (int(p[0]), int(p[1])), (int(q[0]), int(q[1])), col, 3, tipLength=0.3)
    if path_cm:
        pts = np.int32([cm_to_px(c, x, y) for x, y in path_cm])
        cv2.polylines(im, [pts], False, (255, 0, 255), 2)
    if target:
        p = cm_to_px(c, target["x_cm"], target["y_cm"])
        cv2.circle(im, (int(p[0]), int(p[1])), 14, (255, 255, 0), 2)
        if target.get("heading_deg") is not None:
            arrow(target["x_cm"], target["y_cm"], target["heading_deg"], (255, 255, 0))
    if loc and loc.get("ok"):
        x0, y0, w, h = loc["box_px"]
        cv2.rectangle(im, (x0, y0), (x0 + w, y0 + h), (0, 255, 255), 1)
        cv2.circle(im, (int(loc["x_px"]), int(loc["y_px"])), 6, (0, 255, 255), -1)
        if heading_deg is not None:
            arrow(loc["x_cm"], loc["y_cm"], heading_deg, (0, 255, 255))
    if text:
        for i, line in enumerate(text.split("\n")):
            cv2.putText(im, line, (10, 30 + 26 * i), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 0), 4)
            cv2.putText(im, line, (10, 30 + 26 * i), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)
    cv2.imwrite(str(out_path), im)
    return Path(out_path)
