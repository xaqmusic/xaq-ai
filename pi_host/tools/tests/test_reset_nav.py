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
         "obstacles_px": [[[300, 300], [500, 300], [500, 400], [300, 400]]], "clear_cm": 10.0, "bg": "bg.png",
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
    assert n.path_clear(0, 0, 0, 50) is None                      # well clear to its left
    assert "obstacle" in n.path_clear(0, 25, 50, 25)              # straight through it
    assert "obstacle" in n.path_clear(12, 0, 12, 50)              # 8 cm from its edge: inside the 10 cm clearance
    assert "safe floor" in n.path_clear(0, 0, 0, -10)             # into the keep-out strip (y < -6 cm)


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
