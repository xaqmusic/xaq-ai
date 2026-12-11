"""The zone camera (crawl/zone.py) over a fake capture device: the ring, the keep rate, record windows, the nearest
frame, the clip (contact sheet + mp4), zone_dead/zone_back in the tap, the preflight refusal, and the card."""
import json
import sys
import time
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
cv2 = pytest.importorskip("cv2")

from crawl.zone import ZoneCam, find_device, now_ms  # noqa: E402


class Src:
    def __init__(self):
        self.dead = False
        self.opens = 0


class FakeCap:
    def __init__(self, src):
        self.src, self.k = src, 0

    def read(self):
        time.sleep(0.02)                       # a 50 fps driver
        if self.src.dead:
            return False, None
        self.k += 1
        img = np.zeros((72, 128, 3), np.uint8)
        x = (self.k * 3) % 120
        img[30:40, x:x + 8] = 255
        return True, img

    def release(self):
        pass


def opener_for(src):
    def op(dev):
        if src.dead:
            return None
        src.opens += 1
        return FakeCap(src)
    return op


def test_find_device(monkeypatch):
    assert find_device("off") is None and find_device(None) is None
    assert find_device("/dev/video9") == "/dev/video9"
    monkeypatch.setenv("CRAWL_ZONE_CAM", "/dev/video7")
    assert find_device("auto") == "/dev/video7"
    monkeypatch.setenv("CRAWL_ZONE_CAM", "off")
    assert find_device("auto") is None


def test_ring_keep_rate_record_near_and_clip(tmp_path):
    src = Src()
    z = ZoneCam("fake", tmp_path, to_pi=lambda rt: rt - 1000.0, fps=20.0, keep_hz=2.0, opener=opener_for(src),
                record_hz=10.0)
    z.start()
    try:
        time.sleep(1.6)
        st = z.status()
        assert st["opened"] and st["frames"] >= 20 and st["age_s"] < 0.5
        assert 2 <= st["written"] <= 5                       # 2 Hz on disk outside a record window
        t_rec = now_ms()
        z.record(1.0, back_s=0.5)                             # 10 Hz from 0.5 s back, and 1 s ahead (not every 20 fps frame)
        time.sleep(1.2)
        w = z.status()["written"]
        assert st["written"] + 10 <= w <= st["written"] + 19
        n = z.near()
        assert n["ok"] and Path(n["path"]).exists() and n["age_s"] < 0.5
        at = t_rec - 1000.0                                   # on the Pi clock
        n2 = z.near(t_ms=at)
        assert n2["ok"] and abs(n2["t_ms"] - at) < 100.0
        c = z.clip(t_rec - 500.0, t_rec + 1000.0, tmp_path / "clip", clock="rt", label="e01")
        assert c["ok"] and c["frames"] >= 10 and 7 <= c["fps_eff"] <= 13
        sheet = cv2.imread(c["sheet"])
        assert sheet.shape == (3 * 270, 4 * 480, 3) and len(c["sheet_times_s"]) == 12
        assert Path(c["mp4"]).stat().st_size > 1000 and c["mp4_codec"] in ("h264", "mp4v")
        v = cv2.VideoCapture(c["mp4"])
        assert int(v.get(cv2.CAP_PROP_FRAME_COUNT)) >= c["frames"] - 1          # every kept frame is in the clip
        v.release()
        idx = [json.loads(line) for line in (tmp_path / "zone_index.jsonl").read_text().splitlines()]
        assert len(idx) == z.status()["written"] and all(Path(r["path"]).exists() for r in idx)
    finally:
        z.stop()


def test_a_missing_camera_is_reported_and_reopened(tmp_path):
    src = Src()
    src.dead = True
    z = ZoneCam("fake", tmp_path, opener=opener_for(src))
    z.start()
    try:
        time.sleep(0.3)
        st = z.status()
        assert not st["opened"] and st["frames"] == 0 and "cannot open" in st["last_error"]
        assert not z.near()["ok"]
        src.dead = False
        time.sleep(2.6)                                       # the retry is every 2 s
        assert z.status()["opened"] and z.status()["frames"] > 0
    finally:
        z.stop()


def test_tap_zone_dead_and_back(tmp_path):
    from crawl import cli
    from crawl.tap import Tap
    from test_crawl import _free_ports
    ports = _free_ports(7)
    src = Src()
    tap = Tap("127.0.0.1", tmp_path, diag="off", query_port=ports[6], zone="fake", zone_opener=opener_for(src),
              ports={"state": ports[0], "bench": ports[1], "video": ports[2], "diag": ports[3], "inspect": ports[4],
                     "verbs": ports[5]})
    tap.start()
    try:
        time.sleep(1.0)
        st = cli.ask({"verb": "status"}, port=ports[6])
        assert st["zone"]["opened"] and st["zone"]["age_s"] < 0.5
        z = cli.ask({"verb": "zone"}, port=ports[6])
        assert z["ok"] and Path(z["path"]).exists()
        src.dead = True
        time.sleep(3.6)                                       # 2 s of silence, then the 1 s clock
        ev = cli.ask({"verb": "events", "levels": ["alert", "context"]}, port=ports[6])["events"]
        assert [e["name"] for e in ev if e["name"].startswith("zone")] == ["zone_dead"]
        src.dead = False
        time.sleep(3.5)
        ev = cli.ask({"verb": "events", "levels": ["alert", "context"]}, port=ports[6])["events"]
        assert [e["name"] for e in ev if e["name"].startswith("zone")] == ["zone_dead", "zone_back"]
        assert "zone_dead" in (tap.dir / "events.log").read_text()
    finally:
        tap.stop()
    assert (tap.dir / "zone").is_dir() and any((tap.dir / "zone").iterdir())


def test_preflight_refuses_a_silent_zone_camera():
    from crawl.mission import watch_proof
    marks = []

    def ask(age):
        def f(q):
            if q["verb"] == "status":
                return {"ok": True, "age_s": {"state": 0.05},
                        "zone": None if age is None else {"age_s": age, "last_error": "read failed"}}
            if q["verb"] == "mark":
                marks.append(q["text"])
                return {"ok": True}
            return {"ok": True, "events": [{"name": "mark", "values": {"text": marks[-1]}}]}
        return f
    ok, why = watch_proof(ask(3.0))
    assert not ok and "zone camera" in why and "silent" in why
    ok, why = watch_proof(ask(0.1))
    assert ok and "zone camera 0.1 s old" in why
    ok, why = watch_proof(ask(None))
    assert ok and "no zone camera" in why


def test_card_carries_the_overhead_sheet_and_frames(tmp_path):
    from crawl.card import build_card
    src = Src()
    z = ZoneCam("fake", tmp_path / "tap", to_pi=lambda rt: rt, fps=20.0, opener=opener_for(src))
    z.start()
    try:
        z.record(10.0)
        t_res = now_ms()
        time.sleep(1.5)
        t_stop = now_ms()
        time.sleep(0.5)
        t_end = now_ms()

        def tap(q):
            v = q["verb"]
            if v == "status":
                return {"ok": True, "zone": z.status()}
            if v == "zone_clip":
                return z.clip(q["t0"], q["t1"], Path(q["out_dir"]), clock=q["clock"], label=q["label"])
            if v == "zone":
                return z.near(t_ms=q.get("t_ms"))
            if v == "events":
                return {"ok": True, "events": []}
            return None
        exp = tmp_path / "e01"
        exp.mkdir()
        md = build_card(exp, {"id": "e01", "config": "x.json", "walker": "stepper", "duration_s": 2},
                        {"why": "deadline", "t_resume_ms": t_res, "t_stop_ms": t_stop, "t_end_ms": t_end,
                         "end": "stand"}, tap=tap)
    finally:
        z.stop()
    card = json.loads((exp / "card.json").read_text())
    # a frame every 500 ms in the run's window (operator, 2026-11-29), not every 20 fps frame
    assert card["zone"]["ok"] and 4 <= card["zone"]["frames"] <= 9 and Path(card["zone"]["sheet"]).exists()
    assert card["zone"]["fps_eff"] is None or 1.5 <= card["zone"]["fps_eff"] <= 2.6
    assert {f["label"] for f in card["zone"]["frames_at"]} == {"start", "stop", "end"}
    text = md.read_text()
    assert "overhead webcam" in text and "sheet.jpg" in text


def test_nothing_reaches_the_disk_outside_a_run_by_default(tmp_path):
    src = Src()
    z = ZoneCam("fake", tmp_path, fps=20.0, opener=opener_for(src))     # the defaults: frames only during runs
    z.start()
    try:
        time.sleep(1.2)
        assert z.status()["frames"] >= 15 and z.status()["written"] == 0
        n = z.near()                                                     # a frame asked for is still written
        assert n["ok"] and Path(n["path"]).exists() and z.status()["written"] == 1
        z.record(1.0)
        time.sleep(1.2)
        assert 2 <= z.status()["written"] <= 5                           # 2 Hz inside the window
    finally:
        z.stop()
