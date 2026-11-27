"""The reset navigator's geometry (crawl/reset.py, crawl/locate.py) on a synthetic calibration: no robot, no camera."""
import json
import math

import numpy as np
import pytest

cv2 = pytest.importorskip("cv2")

from crawl import locate as L
from crawl import reset as R


@pytest.fixture
def calib(tmp_path):
    # a sheet seen square-on: 10 px per cm, its top-left corner at pixel (100, 100)
    c = {"corners_px": [[100, 100], [700, 100], [700, 700], [100, 700]], "sheet_cm": [60.0, 60.0],
         "safe_px": [[0, 0], [1000, 0], [1000, 1000], [0, 1000]], "keep_out_px": [[[0, 0], [1000, 0], [1000, 40], [0, 40]]],
         "obstacles_px": [[[300, 300], [500, 300], [500, 400], [300, 400]]], "clear_cm": 10.0, "keep_out_r_cm": 8.0, "bg": "bg.png",
         "markers": {"nose": [[100, 150, 100], [130, 255, 255]], "tail": [[140, 150, 100], [170, 255, 255]]}}
    p = tmp_path / "zone_oh.json"; p.write_text(json.dumps(c))
    return p


def test_pixels_and_centimetres_round_trip(calib):
    c = L.load_calib(calib)
    assert L.px_to_cm(c, 100, 100) == pytest.approx((0.0, 0.0), abs=1e-3)
    assert L.px_to_cm(c, 400, 250) == pytest.approx((30.0, 15.0), abs=1e-3)
    assert L.cm_to_px(c, 30.0, 15.0) == pytest.approx((400.0, 250.0), abs=1e-3)


def test_a_leg_is_refused_when_it_passes_an_obstacle_or_leaves_the_safe_floor(calib):
    n = R.Nav(None, 0, 0, out=lambda m: None, calib=calib)
    # the obstacle spans x 20..40, y 20..30 cm
    assert n.path_clear(0, 5, 0, 50) is None                      # well clear to its left
    assert "safe floor" in n.path_clear(0, -3, 0, -3)             # centre 3 cm below the strip: the body (8 cm) is in it
    assert "obstacle" in n.path_clear(0, 25, 50, 25)              # straight through it
    assert "obstacle" in n.path_clear(12, 5, 12, 50)              # 8 cm from its edge: inside the 10 cm clearance
    assert "safe floor" in n.path_clear(0, 0, 0, -10)             # into the keep-out strip (y < -6 cm)
    assert n.path_clear(0, -5, 0, 10) is None                     # starting out (body over the strip): back in, and stays in
    assert "safe floor" in n.path_clear(0, -5, 0, -3)             # out, and still out at the end


def test_wrap_and_the_turn_sign():
    assert R.wrap(190) == pytest.approx(-170)
    assert R.wrap(-190) == pytest.approx(170)
    # a right turn (clockwise from above, positive) is a negative heading_offset for the stepper


def test_turn_sends_a_negative_offset_for_a_right_turn_and_reads_back_the_achieved_angle(calib, monkeypatch):
    n = R.Nav(None, 0, 0, out=lambda m: None, calib=calib)
    sent = {}
    def fake_run(spec, hyp, timeout_s=300.0):
        sent["offset"] = [p for p in spec["params"] if p[1] == "heading_offset"][0][2]
        return {"why": "arrived: heading within 5.0 deg", "arrived": True, "heading_err_deg": 5.0}
    monkeypatch.setattr(n, "run", fake_run)
    r = n.turn(60.0)
    assert sent["offset"] == pytest.approx(-math.radians(60.0), abs=1e-4)
    assert r["achieved_deg"] == pytest.approx(55.0)   # the stepper stopped 5 deg short of the target


def test_markers_give_the_heading_from_tail_to_nose(calib):
    c = L.load_calib(calib)
    im = np.full((800, 800, 3), 120, np.uint8)
    cv2.circle(im, (300, 300), 8, (255, 128, 0), -1)   # BGR blue-ish -> the nose range (hue ~105)
    cv2.circle(im, (300, 200), 8, (200, 0, 255), -1)   # magenta -> the tail range (hue ~155)
    out = L.heading_from_markers(im, c, (250, 150, 100, 200))
    assert out["heading_deg"] == pytest.approx(90.0, abs=2.0)   # tail above the nose: facing +y (toward the camera)
    assert out["sep_cm"] == pytest.approx(10.0, abs=0.5)


@pytest.mark.parametrize("front_deg", [90.0, -30.0, 180.0])
def test_the_bar_along_the_body_gives_the_heading_and_the_arrow_gives_its_front(calib, front_deg):
    c = L.load_calib(calib)
    c["markers"] = {"mode": "bar_axis", "bar": [[100, 120, 80], [125, 255, 255]], "arrow": [[140, 120, 80], [170, 255, 255]],
                    "min_area_px": 30}
    im = np.full((800, 800, 3), 120, np.uint8)
    u = (math.cos(math.radians(front_deg)), math.sin(math.radians(front_deg)))   # 10 px per cm, square-on
    cx, cy = 400, 400
    cv2.line(im, (int(cx - 50 * u[0]), int(cy - 50 * u[1])), (int(cx + 50 * u[0]), int(cy + 50 * u[1])), (255, 128, 0), 14)
    cv2.circle(im, (int(cx + 62 * u[0]), int(cy + 62 * u[1])), 6, (200, 0, 255), -1)   # the arrow at the front end
    out = L.heading_from_markers(im, c, (300, 300, 200, 200))
    assert out["src"] == "bar axis"
    assert ((out["heading_deg"] - front_deg + 180) % 360 - 180) == pytest.approx(0.0, abs=2.0)


def test_the_keep_out_gets_a_wider_berth_than_the_safe_floor(calib):
    c = L.load_calib(calib)
    # the strip ends at y = -6 cm
    assert L.body_safe(c, 30.0, 10.0)               # 16 cm from it
    assert L.body_safe(c, 30.0, 6.0)                # 12 cm: the body (8 cm) is clear of it ...
    assert not L.body_safe(c, 30.0, 6.0, 14.0)      # ... but inside the 14 cm berth
    n = R.Nav(None, 0, 0, out=lambda m: None, calib=calib); n.c["keep_out_r_cm"] = 14.0
    assert n.path_clear(30, 6, 45, 6) is None       # along the strip from inside the berth: never closer, allowed
    assert "keep-out" in n.path_clear(30, 10, 30, 4) # toward it: refused


def test_back_off_leaves_an_obstacle_clearance_straight_back_and_sends_the_hold_home_behind(calib, monkeypatch):
    n = R.Nav(None, 0, 0, out=lambda m: None, calib=calib)
    n.st = {"odom_scale": 1.0}; n.c["back_off"] = True
    # the obstacle spans x 20..40, y 20..30 cm; a robot at (30, 14) facing +y (90) is 6 cm from its face, inside 10 cm
    b = n.back_off({"x_cm": 30.0, "y_cm": 14.0}, 90.0)
    assert b == pytest.approx(6.0, abs=0.01)          # 10 - 6 + 2 cm margin
    assert n.back_off({"x_cm": 30.0, "y_cm": 5.0}, 90.0) is None   # already clear: no back-off
    assert n.back_off({"x_cm": 30.0, "y_cm": 14.0}, 0.0) is not None   # facing +x: straight back is -x, along the face, never closer
    sent = {}
    monkeypatch.setattr(n, "run", lambda spec, hyp, timeout_s=300.0: sent.update(spec=spec) or {"why": "arrived", "arrived": True})
    n.back(6.0)
    pr = {p[1]: p[2] for p in sent["spec"]["params"]}
    assert pr["hold_back_m"] == pytest.approx(0.06) and pr["heading_offset"] == 0.0 and pr["hold_w"] > 0
    assert sent["spec"]["until"]["odom_m"] == pytest.approx(0.042)


def test_at_a_block_face_a_turn_is_allowed_if_its_creep_keeps_the_centre_off_the_block(calib):
    n = R.Nav(None, 0, 0, out=lambda m: None, calib=calib)
    n.st = {"creep_cm": 3.0, "creep_cm_per_deg": 0.042}
    p = {"x_cm": 30.0, "y_cm": 11.0}   # 9 cm above the block's top face (y 20), facing it (+y = 90)
    n.c["face_clear_cm"] = None
    step, why = n.pick_turn(p, 90.0, 180.0, aim={"x_cm": 30.0, "y_cm": 0.0})
    assert step is None and "obstacle" in why      # every turn's creep heads toward the block: refused as before
    n.c["face_clear_cm"] = 4.0
    step, why = n.pick_turn(p, 90.0, 180.0, aim={"x_cm": 30.0, "y_cm": 0.0})
    assert step is not None and abs(step) == 100.0  # the turn toward the target, its creep ending > 4 cm from the block
    n.c["face_clear_cm"] = 6.5
    assert n.pick_turn(p, 90.0, 180.0, aim={"x_cm": 30.0, "y_cm": 0.0})[0] is None   # a floor the creep would cross


def test_a_robot_on_a_block_walks_forward_off_it(calib):
    n = R.Nav(None, 0, 0, out=lambda m: None, calib=calib)
    # the block spans x 20..40, y 20..30; a robot on it at (30, 24) facing +y walks off the far side (y > 30 + 4)
    ln = n.off_block({"x_cm": 30.0, "y_cm": 24.0}, 90.0)
    assert ln == 20.0                                   # it must end clear_cm (10) past the block's far edge (y 30): y 44
    assert n.off_block({"x_cm": 30.0, "y_cm": 10.0}, 90.0) is None   # not on a block


def test_over_a_block_the_steps_waive_the_stepper_belly_floor(calib, monkeypatch):
    # 2026-11-27: the stepper engages only on a belly clearance of 45 mm; over a block the belly rangefinder reads the block,
    # so two resets from block 3's end never had the legs (engage_timeout). Over a block the run sends engage_min_belly_m 0.
    n = R.Nav(None, 0, 0, out=lambda m: None, calib=calib)
    assert n.over_block({"x_cm": 30.0, "y_cm": 25.0})       # inside the obstacle (x 20..40, y 20..30)
    assert n.over_block({"x_cm": 30.0, "y_cm": 34.0})       # 4 cm off its edge: the centre's error covers it
    assert not n.over_block({"x_cm": 30.0, "y_cm": 40.0})   # 10 cm off: the belly sees the floor
    sent = []
    n.ask = lambda msg, port, timeout_ms=0: (sent.append(msg), None)[1]
    for at, waived in (((30.0, 25.0), True), ((0.0, 50.0), False)):
        monkeypatch.setattr(n, "where", lambda settle_s=1.0, at=at: {"ok": True, "x_cm": at[0], "y_cm": at[1]})
        sent.clear(); n.run({"params": [["pose_sequencer", "escape", 1.0]]}, "t")
        ps = sent[0]["spec"]["params"]
        assert (["pose_sequencer", "engage_min_belly_m", 0.0] in ps) == waived
        assert ["pose_sequencer", "escape", 1.0] in ps
