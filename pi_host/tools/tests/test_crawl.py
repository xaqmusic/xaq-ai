"""Tests for crawl -- the live harness's laptop side (stage 0).

Run:  .venv/bin/python -m pytest pi_host/tools/tests/test_crawl.py -q
The watchers are tested on synthetic rows shaped like the robot's; the tap is tested end to end against fake
benchd / ogma_host publishers on localhost, so a test fails if the tap records less than it was sent.
"""
import json
import socket
import sys
import threading
import time
import zlib
from pathlib import Path

import numpy as np
import pytest
import zmq

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from crawl import wire  # noqa: E402
from crawl.events import StallWatch, Watchers, level_of  # noqa: E402
from crawl.replay import compare_stalls  # noqa: E402
from crawl.events import Event  # noqa: E402


# ---- legs ---------------------------------------------------------------------------------------------------------
def test_leg_mirror():
    assert wire.SIM_TO_PHYS == {"fl": "FR", "fr": "FL", "rl": "RR", "rr": "RL"}
    assert wire.sim_leg_name(0) == "sim fl = phys FR"
    assert [wire.phys_index_of_sim(i) for i in range(4)] == [1, 0, 3, 2]
    assert wire.sim_leg_name(None) == "-"


# ---- video ---------------------------------------------------------------------------------------------------------
def _video_msg(seq=1, w=8, h=6, y=100, u=128, v=128):
    brain = bytes([7]) * 16
    yp, up, vp = bytes([y]) * (w * h), bytes([u]) * (w * h // 4), bytes([v]) * (w * h // 4)
    hdr = {"seq": seq, "tick": 10, "brain": {"w": 4, "h": 4, "off": 0},
           "view": {"w": w, "h": h, "off": 16}, "view_u": {"w": w // 2, "h": h // 2, "off": 16 + w * h},
           "view_v": {"w": w // 2, "h": h // 2, "off": 16 + w * h + w * h // 4}, "src": {"w": 256, "h": 192},
           "fmt": "YUV420"}
    return b"video " + json.dumps(hdr).encode() + b"\n" + brain + yp + up + vp


def test_video_decode_grey_and_red():
    hdr, body = wire.parse_video(_video_msg())
    rgb = wire.video_rgb(hdr, body)
    assert rgb.shape == (6, 8, 3) and (rgb == 100).all()          # neutral chroma -> grey at the luma
    hdr, body = wire.parse_video(_video_msg(v=200))
    px = wire.video_rgb(hdr, body)[0, 0]
    assert px[0] > px[1] and px[0] > px[2]                        # V up -> red
    assert wire.video_brain(hdr, body).shape == (4, 4)


def test_video_rejects_a_plane_that_does_not_fit():
    hdr, body = wire.parse_video(_video_msg())
    hdr["view"]["w"] = 1000
    with pytest.raises(ValueError):
        wire.video_rgb(hdr, body)
    assert wire.parse_video(b"video {bad\n") is None
    assert wire.parse_video(b"bench {}") is None


def test_png_is_valid():
    img = np.arange(12, dtype=np.uint8).reshape(3, 4)
    png = wire.png_bytes(img, scale=2)
    assert png[:8] == b"\x89PNG\r\n\x1a\n"
    i = png.index(b"IDAT")
    n = int.from_bytes(png[i - 4:i], "big")
    raw = zlib.decompress(png[i + 4:i + 4 + n])
    assert len(raw) == 6 * (1 + 8)                                # 6 rows of filter byte + 8 grey pixels
    assert raw[1:3] == bytes([0, 0]) and raw[3] == 1              # each pixel doubled


# ---- the stall watcher -------------------------------------------------------------------------------------------
def _feed(n, i_a, t0=0, mode="autonomous", stopped=False, seq0=0, moving=True):
    rows = []
    for k in range(n):
        us = [1500 + (k % 2 if moving else 0)] + [1500] * 11
        rows.append({"t": t0 + 20 * k, "seq": seq0 + k, "i_a": i_a(k) if callable(i_a) else i_a, "us": us,
                     "mode": mode, "stopped": stopped, "hat_resets": 0})
    return rows


def test_stall_fires_after_warmup_ratio_and_ticks_and_ends_under_half():
    w = StallWatch(ratio=5.0, ticks=10, tau=1.0)                  # tau 1: no filter, so the arithmetic is exact
    ev = []
    for r in _feed(300, 0.3):
        ev += w.step(r)
    assert ev == [] and abs(w.med - 0.3) < 1e-3      # the sign estimator steps by eta even on a constant input
    for r in _feed(9, 2.0, t0=6000, seq0=300):                    # 9 ticks over 5x median: not yet
        ev += w.step(r)
    assert ev == []
    for r in _feed(1, 2.0, t0=6180, seq0=309):
        ev += w.step(r)
    assert [e.name for e in ev] == ["stall_on"] and ev[0].values["thr"] == pytest.approx(1.5, abs=1e-3)
    ev = []
    for r in _feed(5, 0.8, t0=6200, seq0=310):                    # 0.8 > half of 1.5: still on
        ev += w.step(r)
    assert ev == []
    for r in _feed(1, 0.7, t0=6300, seq0=315):
        ev += w.step(r)
    assert [e.name for e in ev] == ["stall_off"] and ev[0].values["why"] == "current back"


def test_stall_ignores_bench_mode_stopped_and_still_legs():
    for kw in ({"mode": "bench"}, {"stopped": True}, {"moving": False}):
        w = StallWatch(ratio=5.0, ticks=10, tau=1.0)
        ev = []
        for r in _feed(300, 0.3, **kw) + _feed(50, 3.0, t0=6000, seq0=300, **kw):
            ev += w.step(r)
        assert ev == [], kw


def test_stall_on_carries_the_steppers_leg_and_phase():
    w = Watchers(stepper_params={"stall_ratio": 5.0})
    w.on_diag({"t": 0.0, "mods": {"pose_sequencer": {"leg": 2, "phase": "swing", "engage": 1.0, "landings": 0}}})
    ev = []
    for r in _feed(300, 0.3) + _feed(30, 3.0, t0=6000, seq0=300):
        ev += w.on_state(r)
    on = [e for e in ev if e.name == "stall_on"]
    assert len(on) == 1 and on[0].leg == 2 and on[0].values["stepper_phase"] == "swing"
    assert on[0].policy == "stop" and on[0].level == "alert"
    assert "sim rl = phys RR" in on[0].line()


# ---- the other watchers --------------------------------------------------------------------------------------------
def test_gap_hat_reset_and_stop_transitions():
    w = Watchers()
    rows = _feed(3, 0.3)
    rows[2]["seq"] = 10
    rows[2]["hat_resets"] = 1
    rows[2]["stopped"] = True
    ev = []
    for r in rows:
        ev += w.on_state(r)
    names = [e.name for e in ev]
    assert "gap" in names and "hat_reset" in names and "stopped" in names
    gap = next(e for e in ev if e.name == "gap")
    assert gap.values["missing"] == 8                    # seq 1 -> 10


def _ps(**kw):
    base = {"leg": 0, "phase": "lift", "engage": 1.0, "landings": 5, "stall": [0] * 10, "creep": [0, 0, 0, 0],
            "miss_count": [0, 0, 0, 0], "sag_now": [0.0, 0.0, 0.0, 0.0], "touch_hold_silent": [0, 0, 0, 0]}
    base.update(kw)
    return base


def test_stepper_counters_sag_and_shadow_stall():
    w = Watchers(stepper_params={"sag_m": 0.015})
    ev = w.on_diag({"t": 1.0, "mods": {"pose_sequencer": _ps()}})
    ev += w.on_diag({"t": 1.2, "mods": {"pose_sequencer": _ps(
        creep=[0, 1, 0, 0], sag_now=[0.0, 0.0, 0.02, 0.0], stall=[1, 10, 1, 1.5, 0.3, 1.6, 3, 2, 0, 1])}})
    by = {e.name: e for e in ev}
    assert by["creep"].leg == 1
    assert by["sag"].leg == 2 and by["sag"].values["mm"] == 20.0
    assert by["stall_shadow"].leg == 3 and by["stall_shadow"].values["phase"] == "swing"
    # the sag re-arms only after falling under half the threshold
    ev = w.on_diag({"t": 1.4, "mods": {"pose_sequencer": _ps(sag_now=[0.0, 0.0, 0.012, 0.0])}})
    assert not [e for e in ev if e.name == "sag"]


def test_no_landing_fires_once_and_not_while_stopped():
    w = Watchers()
    ev = []
    for k in range(40):                                           # 8 s at 5 Hz, landings frozen
        ev += w.on_diag({"t": 0.2 * k, "mods": {"pose_sequencer": _ps()}})
    assert [e.name for e in ev].count("no_landing") == 1
    w = Watchers()
    w.on_state(_feed(1, 0.3, stopped=True)[0])
    ev = []
    for k in range(40):
        ev += w.on_diag({"t": 0.2 * k, "mods": {"pose_sequencer": _ps()}})
    assert "no_landing" not in [e.name for e in ev]


def test_pad_silent_needs_most_of_a_second():
    w = Watchers()
    ev = []
    for k in range(8):                                            # leg 1 held silent every tick for 1.4 s
        ev += w.on_diag({"t": 0.2 * k, "mods": {"pose_sequencer": _ps(touch_hold_silent=[0, 10 * k, 0, 0])}})
    ps = [e for e in ev if e.name == "pad_silent"]
    assert len(ps) == 1 and ps[0].leg == 1 and ps[0].level == "count"


def test_surprise_needs_history_and_a_spike():
    w = Watchers()
    ev = []
    for k in range(60):
        ev += w.on_lite("epm_vision", {"last_tle": 0.1, "ema_tle": 0.1}, 100.0 * k)
    assert ev == []
    ev = w.on_lite("epm_vision", {"last_tle": 0.5, "ema_tle": 0.1}, 7000.0)
    assert [e.name for e in ev] == ["surprise"] and ev[0].values["x"] == 5.0
    assert w.on_lite("epm_vision", {"last_tle": 0.5, "ema_tle": 0.1}, 7500.0) == []   # refractory
    # under the module's own novelty bar it is not surprise, however large the ratio
    assert w.on_lite("epm_vision", {"last_tle": 0.5, "ema_tle": 0.1, "novelty_threshold_now": 0.6}, 20000.0) == []


def test_cam_dead_on_silence_and_back():
    w = Watchers(camera_expected=True)
    w.on_video({"seq": 1}, 1000.0)
    assert w.clock(2500.0) == []
    ev = w.clock(3100.0)
    assert [e.name for e in ev] == ["cam_dead"] and ev[0].level == "alert"
    assert w.clock(5000.0) == []                                 # once per outage
    assert [e.name for e in w.on_video({"seq": 2}, 5100.0)] == ["cam_back"]


def test_at_limit_clamped_vbat():
    w = Watchers()
    f = {"t_mono_ms": 0, "seq": 1, "vbat": 7.5, "servos": [{"ch": 3, "at_limit_s": 1.5, "current_us": 2100}],
         "brain": {"clamped_mask": 0b101}}
    ev = []
    for k in range(6):
        f = dict(f, t_mono_ms=100 * k, seq=1 + k)
        ev += w.on_bench(f)
    names = [e.name for e in ev]
    assert names.count("at_limit") == 1 and names.count("clamped") == 1
    assert next(e for e in ev if e.name == "clamped").values["channels"] == [0, 2]
    ev = w.on_bench(dict(f, t_mono_ms=600, seq=7, vbat=6.4))
    assert [e.name for e in ev] == ["vbat_dip"]


def test_levels():
    assert level_of("stall_on") == "alert" and level_of("stopped") == "context" and level_of("creep") == "count"


def test_compare_stalls_pairs_within_the_window():
    ev = [Event(1000, "stall_on", "state"), Event(1150, "stall_shadow", "diag"),
          Event(5000, "stall_on", "state"), Event(9000, "stall_shadow", "diag")]
    c = compare_stalls(ev)
    assert c["matched"] == 1 and c["lags_ms"] == [150] and c["shadow_only"] == 1 and c["watcher_only"] == 1


# ---- the tap, end to end against fake publishers ------------------------------------------------------------------
def _free_ports(n):
    socks, ports = [], []
    for _ in range(n):
        s = socket.socket()
        s.bind(("127.0.0.1", 0))
        socks.append(s)
        ports.append(s.getsockname()[1])
    for s in socks:
        s.close()
    return ports


class FakeInspector(threading.Thread):
    """ogma_host's inspector control: host_sensors, ping, list_modules, module_subscribe_diag, unsubscribe."""

    def __init__(self, port):
        super().__init__(daemon=True)
        self.srv = socket.socket()
        self.srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.srv.bind(("127.0.0.1", port))
        self.srv.listen(4)
        self.srv.settimeout(0.2)
        self.stop = threading.Event()
        self.subs = []

    def run(self):
        while not self.stop.is_set():
            try:
                c, _ = self.srv.accept()
            except socket.timeout:
                continue
            threading.Thread(target=self.serve, args=(c,), daemon=True).start()

    def serve(self, c):
        f = c.makefile("rwb")
        for line in f:
            req = json.loads(line)
            v = req["verb"]
            if v == "host_sensors":
                rep = {"status": "ok", "camera": {"up": True, "fps": 15.0, "dropped": 0, "mean_level": 100.0}}
            elif v == "ping":
                rep = {"status": "ok", "ticks": 100}
            elif v == "list_modules":
                rep = {"status": "ok", "modules": [{"id": "epm_vision", "type": "EPM"}, {"id": "x", "type": "Clock"}]}
            elif v == "module_subscribe_diag":
                self.subs.append(req["id"])
                rep = {"status": "ok", "sub_id": 7, "diag_port": 0, "topic_prefix": "diag.7."}
            else:
                rep = {"status": "ok"}
            f.write((json.dumps(rep) + "\n").encode())
            f.flush()


def test_tap_records_what_it_is_sent(tmp_path):
    from crawl.tap import Tap
    from crawl import cli
    p_state, p_bench, p_video, p_diag, p_insp, p_verbs, p_query = _free_ports(7)
    ctx = zmq.Context.instance()
    pubs = {}
    for name, port in (("state", p_state), ("bench", p_bench), ("video", p_video), ("diag", p_diag)):
        s = ctx.socket(zmq.PUB)
        s.bind(f"tcp://127.0.0.1:{port}")
        pubs[name] = s
    insp = FakeInspector(p_insp)
    insp.start()
    tap = Tap("127.0.0.1", tmp_path, diag="off", query_port=p_query,
              ports={"state": p_state, "bench": p_bench, "video": p_video, "diag": p_diag, "inspect": p_insp,
                     "verbs": p_verbs})
    tap.start()
    try:
        time.sleep(1.5)                                           # slow joiners: SUBs connect, the tap subscribes lite
        assert insp.subs == ["epm_vision"]                        # EPMs only
        tap_ctl_restarts = len(insp.subs)
        t0 = 100000
        for k in range(100):
            row = {"t": t0 + 20 * k, "seq": k, "i_a": 0.3, "us": [1500] * 12, "mode": "bench", "stopped": False,
                   "hat_resets": 0, "fsr": [1, 2, 3, 4]}
            if k == 60:
                row["seq"] = 70                                   # a gap of 10 frames
            pubs["state"].send(b"state " + json.dumps(row).encode())
            if k % 5 == 0:
                pubs["bench"].send(b"bench " + json.dumps({"t_mono_ms": t0 + 20 * k, "seq": k // 5, "vbat": 7.6,
                                                           "servos": []}).encode())
            if k % 4 == 0:
                pubs["video"].send(_video_msg(seq=k))
            if k % 10 == 0:
                pubs["diag"].send_multipart([b"diag.7.", json.dumps(
                    {"sub_id": 7, "snapshot": {"last_tle": 0.1, "ema_tle": 0.1}}).encode()])
            time.sleep(0.005)
        time.sleep(1.2)
        st = cli.ask({"verb": "status"}, port=p_query)
        assert st["ok"] and st["counts"]["state"] == 100 and st["counts"]["bench"] == 20
        assert st["counts"].get("video", 0) >= 1 and st["counts"].get("lite", 0) >= 1
        assert st["lite"] == ["epm_vision"]
        assert st["offset_ms"] is not None
        win = cli.ask({"verb": "window", "src": "state", "t0_ms": t0, "t1_ms": t0 + 400, "fields": ["i_a", "fsr.2"]},
                      port=p_query)
        assert len(win["rows"]) == 21 and win["rows"][0] == {"t_ms": t0, "i_a": 0.3, "fsr.2": 3}
        ev = cli.ask({"verb": "events", "levels": ["alert"]}, port=p_query)["events"]
        assert any(e["name"] == "gap" and e["values"]["missing"] == 10 for e in ev)
        cam = cli.ask({"verb": "cam", "brain": True}, port=p_query)
        assert cam["ok"] and Path(cam["path"]).read_bytes()[:4] == b"\x89PNG" and Path(cam["brain_path"]).exists()
        now = cli.ask({"verb": "now"}, port=p_query)
        assert now["state"]["fsr_phys_FL_FR_RL_RR"] == [1, 2, 3, 4] and now["camera"]["fps"] == 15.0
        mk = cli.ask({"verb": "mark", "text": "hello"}, port=p_query)
        assert mk["ok"] and mk["benchd"] is None                  # no benchd here: the mark still lands in the session
        time.sleep(2.5)                                           # more host polls on the same host process
        assert len(insp.subs) == tap_ctl_restarts                 # no resubscription without a restart
        log = (tap.dir / "events.log").read_text()
        assert "gap" in log and "mark" in log
    finally:
        tap.stop()
        insp.stop.set()
        for s in pubs.values():
            s.close(0)
    files = sorted(p.name for p in tap.dir.iterdir())
    assert "state.jsonl.gz" in files and "state.jsonl" not in files and "video.bin" in files
    import gzip
    with gzip.open(tap.dir / "state.jsonl.gz", "rt") as f:
        rows = [json.loads(line) for line in f]
    assert len(rows) == 100 and all("rt" in r and "t_ms" in r for r in rows)
    meta = json.loads((tap.dir / "meta.json").read_text())
    assert meta["counts"]["state"] == 100


# ---- fixes from the first live run (blocks1, 2026-11-23) ----------------------------------------------------------
def test_bench_loss_is_judged_by_time_not_seq():
    w = Watchers()
    ev = []
    for k, (seq, t) in enumerate([(1, 0), (3, 100), (5, 200), (6, 300)]):     # status polls skip seqs: no loss
        ev += w.on_bench({"t_mono_ms": t, "seq": seq, "vbat": 7.5, "servos": []})
    assert ev == []
    ev = w.on_bench({"t_mono_ms": 800, "seq": 7, "vbat": 7.5, "servos": []})  # 500 ms of silence: a loss
    assert [e.name for e in ev] == ["gap"] and ev[0].values["silent_ms"] == 500


def test_vbat_warns_near_the_limit_with_hysteresis():
    w = Watchers()
    vs = [7.5, 6.55, 6.44, 6.5, 6.43, 6.65, 6.75, 6.42]
    names = [e.name for k, v in enumerate(vs) for e in w.on_bench({"t_mono_ms": 100 * k, "vbat": v, "servos": []})]
    assert names == ["vbat_dip", "vbat_dip"]                                    # 6.44, then re-armed above 6.7 -> 6.42


def test_stall_median_relearns_when_the_legs_change_hands():
    w = Watchers(stepper_params={"stall_ratio": 5.0})
    w.on_diag({"t": 0.0, "mods": {"pose_sequencer": _ps(engage=0.0)}})
    for r in _feed(400, 1.0):                                                   # the walker's strained current
        w.on_state(r)
    assert w.stall.med > 0.9
    w.on_diag({"t": 9.0, "mods": {"pose_sequencer": _ps(engage=1.0)}})          # the stepper takes the legs
    assert w.stall.n == 0 and w.stall.med == 0.0
    ev = []
    for r in _feed(300, 0.25, t0=10000, seq0=400) + _feed(40, 2.0, t0=16000, seq0=700):
        ev += w.on_state(r)
    assert [e.name for e in ev if e.name == "stall_on"] == ["stall_on"]         # 2 A > 5 x ~0.26 A; 5 x 1 A before


def test_bursts_skip_gaps_and_supply_events():
    from crawl.events import BURST
    assert "stall_on" in BURST and "sag" in BURST
    assert not {"gap", "vbat_dip", "clamped"} & BURST


def test_follow_filters_digests_itself_and_streams_without_a_pipe(tmp_path, monkeypatch, capsys):
    from crawl import cli
    log = tmp_path / "events.log"
    log.write_text("t=1.00s tap dir=x\nt=2.00s digest 10s: surprise 1\nt=3.00s sag leg[sim fl = phys FR] mm=20\n")
    calls = {"n": 0}

    def fake_ask(req, port=0, timeout_ms=0):
        calls["n"] += 1
        return {"ok": True, "dir": str(tmp_path)} if calls["n"] == 1 else None   # the tap "stops" after the backlog
    monkeypatch.setattr(cli, "ask", fake_ask)
    monkeypatch.setattr(cli.time, "sleep", lambda s: None)
    t = [0.0]
    monkeypatch.setattr(cli.time, "time", lambda: t.__setitem__(0, t[0] + 1.0) or t[0])
    assert cli.follow(backlog=10, digests=False) == 3
    out = capsys.readouterr().out
    assert "sag" in out and "tap dir" in out and "digest" not in out


# ---- cmd_frozen and the heartbeat (2026-11-23, after blocks1) ----------------------------------------------------
def _frozen_run(w, n, t0=0, ticking=True, engaged=True, stopped=False, still_from=0):
    """n feed rows at 50 Hz whose commands stop changing at row still_from, with a 5 Hz diag beside them."""
    ev = []
    for k in range(n):
        t = t0 + 20 * k
        if k % 10 == 0:
            ev += w.on_diag({"t": t / 1000.0, "ticks": (k if ticking else 0),
                             "mods": {"pose_sequencer": _ps(engage=1.0 if engaged else 0.0, phase="shift",
                                                            shift_blocked=[k, 0, 0, 0])}})
        us = [1500 + (k if k < still_from else still_from)] + [1500] * 11
        ev += w.on_state({"t": t, "seq": k, "i_a": 0.3, "us": us, "mode": "autonomous", "stopped": stopped,
                          "hat_resets": 0})
    return ev


def test_cmd_frozen_fires_once_after_three_seconds_and_thaws():
    w = Watchers()
    ev = _frozen_run(w, 400, still_from=50)            # still from 1.0 s; 4.0 s is three seconds later
    fr = [e for e in ev if e.name == "cmd_frozen"]
    assert len(fr) == 1 and 3990 <= fr[0].t_ms <= 4100 and fr[0].level == "alert"
    assert fr[0].values["brain_ticks_d"] > 0 and fr[0].values["shift_blocked_d"] > 0
    us = [1600] + [1500] * 11
    th = w.on_state({"t": 9000, "seq": 400, "i_a": 0.3, "us": us, "mode": "autonomous", "stopped": False})
    assert [e.name for e in th] == ["cmd_thawed"] and th[0].values["frozen_s"] >= 7.9


def test_cmd_frozen_not_when_stopped_walker_or_brain_dead():
    for kw in ({"stopped": True}, {"engaged": False}, {"ticking": False}):
        w = Watchers()
        assert not [e for e in _frozen_run(w, 400, still_from=50, **kw) if e.name == "cmd_frozen"], kw


def test_heartbeat_every_period_with_rates():
    w = Watchers(heartbeat_ms=5000.0)
    out = []
    for k in range(600):                                # 12 s of feed, the clock called once a second
        t = 20 * k
        out += w.on_state({"t": t, "seq": k, "i_a": 0.5, "us": [1500 + k % 2] + [1500] * 11, "mode": "dev",
                           "stopped": False})
        if k % 50 == 0:
            out += w.clock(t)
    hb = [e for e in out if e.name == "heartbeat"]
    assert len(hb) == 2 and hb[0].level == "context"
    assert hb[0].values["hz_state"] == pytest.approx(50, abs=1) and hb[0].values["i_mean"] == 0.5
