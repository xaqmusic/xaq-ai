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
    c["_H"] = cv2.getPerspectiveTransform(src, dst)          # px -> cm, on the floor
    c["_Hinv"] = cv2.getPerspectiveTransform(dst, src)       # cm -> px, on the floor
    c["_dir"] = Path(path).parent
    if c.get("focal_px"):
        # the camera's pose from the sheet's corners (a pinhole, the principal point at the image centre): a point h cm
        # above the floor maps through its own homography, so a body's place is read at the body's height, not the
        # floor's (2026-11-27: at the back of the arena a 6 cm-high centroid read ~8 cm farther from the camera)
        f = float(c["focal_px"]); cx, cy = c.get("principal_px", [640.0, 360.0])
        K = np.float64([[f, 0, cx], [0, f, cy], [0, 0, 1]])
        obj = np.float64([[0, 0, 0], [w, 0, 0], [w, h, 0], [0, h, 0]])
        ok, rv, tv = cv2.solvePnP(obj, np.float64(c["corners_px"]), K, None, flags=cv2.SOLVEPNP_IPPE)
        ok, rv, tv = cv2.solvePnP(obj, np.float64(c["corners_px"]), K, None, rv, tv, True)
        R, _ = cv2.Rodrigues(rv)
        c["_K"], c["_R"], c["_t"] = K, R, tv.ravel()
        c["_cam_cm"] = (-R.T @ tv).ravel()       # floor frame; z < 0 is above the floor (x right, y toward the camera)
    return c


def _H_at(c: dict, h_cm: float):
    """(px -> cm, cm -> px) homographies for the plane h_cm above the floor."""
    np = _cv()[1]
    if not h_cm or "_K" not in c:
        return c["_H"], c["_Hinv"]
    key = ("_Hh", round(float(h_cm), 2))
    if key not in c:
        R, t = c["_R"], c["_t"]
        Hinv = c["_K"] @ np.column_stack([R[:, 0], R[:, 1], t - float(h_cm) * R[:, 2]])   # z = -h is h above the floor
        c[key] = (np.linalg.inv(Hinv), Hinv)
    return c[key]


def px_to_cm(c: dict, x: float, y: float, h_cm: float = 0.0) -> tuple:
    """A pixel to the floor frame, for a point h_cm above the floor (0: on it)."""
    np = _cv()[1]
    H = _H_at(c, h_cm)[0]
    p = H @ np.float64([x, y, 1.0])
    return float(p[0] / p[2]), float(p[1] / p[2])


def cm_to_px(c: dict, x: float, y: float, h_cm: float = 0.0) -> tuple:
    np = _cv()[1]
    Hinv = _H_at(c, h_cm)[1]
    p = Hinv @ np.float64([x, y, 1.0])
    return float(p[0] / p[2]), float(p[1] / p[2])


def keep_out_dist_cm(c: dict, x_cm: float, y_cm: float) -> float:
    """The floor distance from (x_cm, y_cm) to the nearest keep-out (negative inside one); +inf with none."""
    cv2, np = _cv()
    best = float("inf")
    for k in c.get("keep_out_px", []):
        poly = np.float32([px_to_cm(c, *q) for q in k]).reshape(-1, 1, 2)
        best = min(best, -cv2.pointPolygonTest(poly, (float(x_cm), float(y_cm)), True))
    return best


def body_safe(c: dict, x_cm: float, y_cm: float, keep_out_margin_cm: Optional[float] = None) -> bool:
    """The robot centred at (x_cm, y_cm) on the floor: its body (body_r_cm) on the safe floor and clear of every keep-out by
    keep_out_margin_cm (default: the body's radius). The one safety test, the navigator's and the monitor's, on the floor:
    an image box at the back of the arena reaches past the line through perspective alone."""
    r = c.get("body_r_cm", 8.0)
    for ux, uy in [(0.0, 0.0)] + [(math.cos(a), math.sin(a)) for a in [i * math.pi / 4 for i in range(8)]]:
        if c.get("safe_px") and not inside_px(c["safe_px"], *cm_to_px(c, x_cm + r * ux, y_cm + r * uy)):
            return False
    return keep_out_dist_cm(c, x_cm, y_cm) >= (r if keep_out_margin_cm is None else keep_out_margin_cm)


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
    d = a - b
    # the room's light drifts (auto-exposure, a lamp, the door): remove the slow, large-scale part of the difference -- a
    # median over ~1/8-scale cells, so a robot-sized blob barely moves it -- before thresholding (2026-11-27: a brighter
    # right side read as a robot-sized blob at the frame's edge)
    hh, ww = d.shape[:2]
    for ch in range(3):
        sm = cv2.resize(d[:, :, ch].astype(np.float32), (ww // 8, hh // 8), interpolation=cv2.INTER_AREA)
        sm = cv2.medianBlur(np.clip(sm + 128, 0, 255).astype(np.uint8), 9).astype(np.int16) - 128
        d[:, :, ch] -= cv2.resize(sm, (ww, hh), interpolation=cv2.INTER_LINEAR).astype(np.int16)
    d = np.abs(d); score = d[:, :, 0] + 2 * (d[:, :, 1] + d[:, :, 2])   # colour counts double: shadows mostly change L
    m = (score > c.get("diff_thr", 40)).astype(np.uint8) * 255
    if c.get("safe_px"):   # only the arena: the room around it changes (a drawer opened, a person passing) -- 2026-11-27
        roi = np.zeros(m.shape, np.uint8); cv2.fillPoly(roi, [np.int32(c["safe_px"])], 255)
        roi = cv2.dilate(roi, np.ones((2 * c.get("search_pad_px", 60) + 1,) * 2, np.uint8))
        m &= roi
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
    bh = c.get("body_h_cm", 0.0)
    x_cm, y_cm = px_to_cm(c, x_px, y_px, bh)
    fx_px, fy_px = cm_to_px(c, x_cm, y_cm)   # the floor under the body: what the floor polygons are tested against
    keep = any(inside_px(k, fx_px, fy_px) for k in c.get("keep_out_px", []))
    x0, y0, w, h = (int(stats[best, k]) for k in (cv2.CC_STAT_LEFT, cv2.CC_STAT_TOP, cv2.CC_STAT_WIDTH, cv2.CC_STAT_HEIGHT))
    # the blob's extent against the safe floor: a toe can cross the line before the centroid does
    corners_safe = all(inside_px(c["safe_px"], x, y) for x, y in ((x0, y0), (x0 + w, y0), (x0, y0 + h), (x0 + w, y0 + h))) if c.get("safe_px") else True
    head = heading_from_markers(im, c, (x0, y0, w, h), centroid_px=(x_px, y_px))
    return {"ok": True, "x_px": round(x_px, 1), "y_px": round(y_px, 1), "x_cm": round(x_cm, 1), "y_cm": round(y_cm, 1),
            "heading_deg": head.get("heading_deg"), "markers": head,
            "area_px": int(stats[best, cv2.CC_STAT_AREA]), "box_px": [x0, y0, w, h],
            "in_safe": inside_px(c["safe_px"], fx_px, fy_px) if c.get("safe_px") else True, "box_in_safe": corners_safe,
            "body_safe": body_safe(c, x_cm, y_cm),
            "keep_out_cm": round(keep_out_dist_cm(c, x_cm, y_cm), 1) if c.get("keep_out_px") else None,
            "in_keep_out": keep, "why": None}


def heading_from_markers(im, c: dict, box, centroid_px: Optional[tuple] = None) -> dict:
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
    cands = {}
    for name in ("nose", "tail"):
        rng = mk.get(name)
        if not rng:
            continue
        m = np.zeros(hsv.shape[:2], np.uint8)
        for lo, hi in ([rng] if isinstance(rng[0][0], (int, float)) else rng):   # one range, or several (a red wraps hue 0)
            m |= cv2.inRange(hsv, tuple(lo), tuple(hi))
        m = cv2.morphologyEx(m, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
        n, lab, st, ce = cv2.connectedComponentsWithStats(m)
        cands[name] = sorted(((float(ce[k][0] + xa), float(ce[k][1] + ya), int(st[k, cv2.CC_STAT_AREA])) for k in range(1, n)
                              if st[k, cv2.CC_STAT_AREA] >= mk.get("min_area_px", 30)), key=lambda t: -t[2])
    mh = mk.get("marker_h_cm", 0.0)
    if mk.get("mode") == "bar_axis":
        return _bar_axis_heading(c, mk, hsv, xa, ya)
    if mk.get("nose_union_px") and cands.get("tail") and "nose" in mk:
        # the arrow in front of the bar (2026-11-27 markers): every nose-coloured pixel within nose_union_px of the bar's
        # centre, merged -- wires split the arrow into pieces
        t0 = cands["tail"][0]
        m = np.zeros(hsv.shape[:2], np.uint8)
        rng = mk["nose"]
        for lo, hi in ([rng] if isinstance(rng[0][0], (int, float)) else rng):
            m |= cv2.inRange(hsv, tuple(lo), tuple(hi))
        ys, xs = np.nonzero(m)
        xs = xs + xa; ys = ys + ya
        near = (xs - t0[0]) ** 2 + (ys - t0[1]) ** 2 <= mk["nose_union_px"] ** 2
        if near.sum() >= mk.get("min_area_px", 30):
            cands["nose"] = [(float(xs[near].mean()), float(ys[near].mean()), int(near.sum()))]
        else:
            cands["nose"] = []
    def floor(pt, hh):
        return px_to_cm(c, pt[0], pt[1], hh)
    out = {}
    # 1. nose and tail: two patches at about the same height, so the parallax cancels; the pair must be a body-plausible
    #    distance apart (the servo labels share the pink's hues, a wire can too)
    lo_cm, hi_cm = mk.get("sep_cm", [7.0, 14.0])
    pair = None
    for nz in cands.get("nose", [])[:2]:
        for t in cands.get("tail", []):
            d = math.hypot(*(a - b for a, b in zip(floor(nz, mh), floor(t, mh))))
            if lo_cm <= d <= hi_cm:
                pair = (nz, t, mh, mh, "nose"); break
        if pair:
            break
    # 2. no nose (the blue nose disc stands upright and is seen edge-on when the robot faces sideways): the tail patch on the rear
    #    boom -> the body blob's centroid, each at its own height. Rougher: the centroid moves with the legs (~+-15 deg)
    if pair is None and centroid_px is not None and cands.get("tail") and mk.get("tail_to_centroid", True):
        th, bh = mk.get("tail_h_cm", mh), c.get("body_h_cm", 0.0)
        lo2, hi2 = mk.get("tail_centroid_cm", [3.0, 13.0])
        for t in cands["tail"]:
            d = math.hypot(*(a - b for a, b in zip(floor(centroid_px, bh), floor(t, th))))
            if lo2 <= d <= hi2:
                pair = ((float(centroid_px[0]), float(centroid_px[1]), 0), t, bh, th, "tail->centroid (rough)"); break
    for k, v in (("nose", cands.get("nose")), ("tail", cands.get("tail"))):
        if v:
            out[k] = [round(v[0][0], 1), round(v[0][1], 1), v[0][2]]
    if pair:
        nz, t, hn, ht, src = pair
        nx, ny = floor(nz, hn); tx, ty = floor(t, ht)
        out.update({"nose": [round(nz[0], 1), round(nz[1], 1), nz[2]], "tail": [round(t[0], 1), round(t[1], 1), t[2]],
                    # + the markers' mounting offset (the arrow sits off the bar's centre line; operator-checked 2026-11-27)
                    "heading_deg": round((math.degrees(math.atan2(ny - ty, nx - tx)) + (mk.get("heading_offset_deg", 0.0) if src == "nose" else 0.0) + 180.0) % 360.0 - 180.0, 1),
                    "sep_cm": round(math.hypot(nx - tx, ny - ty), 1), "src": src})
    return out


def _mask(cv2, np, hsv, rng):
    m = np.zeros(hsv.shape[:2], np.uint8)
    for lo, hi in ([rng] if isinstance(rng[0][0], (int, float)) else rng):
        m |= cv2.inRange(hsv, tuple(lo), tuple(hi))
    return m


def _bar_axis_heading(c: dict, mk: dict, hsv, xa: int, ya: int) -> dict:
    """The heading from a bar along the body (calib markers "bar") with an arrow at its front end ("arrow"): the bar's
    long axis on the floor at marker_h_cm (its pixels projected, their principal direction), the arrow choosing which end
    is the front. The arrow's colour drifts with the viewing angle; it only has to fall nearer one end."""
    cv2, np = _cv()
    mh = mk.get("marker_h_cm", 0.0)
    m = cv2.morphologyEx(_mask(cv2, np, hsv, mk["bar"]), cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    n, lab, st, ce = cv2.connectedComponentsWithStats(m)
    if n < 2:
        return {}
    k = 1 + int(np.argmax(st[1:, cv2.CC_STAT_AREA]))
    if st[k, cv2.CC_STAT_AREA] < mk.get("min_area_px", 30):
        return {}
    ys, xs = np.nonzero(lab == k)
    H = _H_at(c, mh)[0]
    P = np.column_stack([xs + xa, ys + ya, np.ones(len(xs))]) @ H.T
    P = P[:, :2] / P[:, 2:3]
    mu = P.mean(axis=0); X = P - mu
    w, V = np.linalg.eigh(X.T @ X / len(X))
    u = V[:, 1]; elong = float(np.sqrt(w[1] / max(w[0], 1e-9)))
    out = {"bar": [round(float(ce[k][0]), 1), round(float(ce[k][1]), 1), int(st[k, cv2.CC_STAT_AREA])],
           "bar_cm": [round(float(mu[0]), 1), round(float(mu[1]), 1)], "elong": round(elong, 2)}
    if elong < mk.get("min_elong", 1.8):
        return out | {"why": "bar not elongated (seen end-on or occluded)"}
    am = _mask(cv2, np, hsv, mk["arrow"])
    ays, axs = np.nonzero(am)
    if len(axs):
        A = np.column_stack([axs + xa, ays + ya, np.ones(len(axs))]) @ H.T
        A = A[:, :2] / A[:, 2:3]
        near = np.hypot(A[:, 0] - mu[0], A[:, 1] - mu[1]) <= mk.get("arrow_r_cm", 7.0)
        if near.sum() >= mk.get("arrow_min_px", 8):
            proj = (A[near] - mu) @ u
            sgn = 1.0 if np.median(proj) > 0 else -1.0
            hd = math.degrees(math.atan2(sgn * u[1], sgn * u[0])) + mk.get("heading_offset_deg", 0.0)
            return out | {"heading_deg": round((hd + 180.0) % 360.0 - 180.0, 1), "src": "bar axis",
                          "arrow_px": int(near.sum()), "arrow_side": round(float(np.median(proj)), 1)}
    ax = math.degrees(math.atan2(u[1], u[0]))
    return out | {"axis_deg": round((ax + 180.0) % 360.0 - 180.0, 1), "why": "no arrow: the axis without its front"}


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
    bh = c.get("body_h_cm", 0.0)   # robot places (its own, the target, its path) are read at the body's height
    def arrow(x_cm, y_cm, hd, col, ln=12.0):
        p = cm_to_px(c, x_cm, y_cm, bh); q = cm_to_px(c, x_cm + ln * math.cos(math.radians(hd)), y_cm + ln * math.sin(math.radians(hd)), bh)
        cv2.arrowedLine(im, (int(p[0]), int(p[1])), (int(q[0]), int(q[1])), col, 3, tipLength=0.3)
    if path_cm:
        pts = np.int32([cm_to_px(c, x, y, bh) for x, y in path_cm])
        cv2.polylines(im, [pts], False, (255, 0, 255), 2)
    if target:
        p = cm_to_px(c, target["x_cm"], target["y_cm"], bh)
        cv2.circle(im, (int(p[0]), int(p[1])), 14, (255, 255, 0), 2)
        if target.get("heading_deg") is not None:
            arrow(target["x_cm"], target["y_cm"], target["heading_deg"], (255, 255, 0))
    if loc and loc.get("ok"):
        x0, y0, w, h = loc["box_px"]
        cv2.rectangle(im, (x0, y0), (x0 + w, y0 + h), (0, 255, 255), 1)
        # the footprint on the floor (body_r_cm around the floor point under the body): what the safety test uses, and
        # what to compare with the floor lines -- the robot's top projects farther from the camera than its feet
        r = c.get("body_r_cm", 8.0)
        ring = np.int32([cm_to_px(c, loc["x_cm"] + r * math.cos(t), loc["y_cm"] + r * math.sin(t)) for t in np.linspace(0, 2 * math.pi, 37)])
        for i in range(0, 36, 2):
            cv2.line(im, tuple(ring[i]), tuple(ring[i + 1]), (0, 255, 255), 2)
        cv2.circle(im, (int(loc["x_px"]), int(loc["y_px"])), 6, (0, 255, 255), -1)
        if heading_deg is not None:
            arrow(loc["x_cm"], loc["y_cm"], heading_deg, (0, 255, 255))
    if text:   # in a band above the picture: written over it, the text hid a robot at the back wall (2026-11-27)
        lines = text.split("\n")
        band = np.zeros((14 + 26 * len(lines), im.shape[1], 3), np.uint8)
        for i, line in enumerate(lines):
            cv2.putText(band, line, (10, 26 + 26 * i), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)
        im = np.vstack([band, im])
    cv2.imwrite(str(out_path), im)
    return Path(out_path)
