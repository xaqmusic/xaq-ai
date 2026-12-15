"""PendulumCartBrain dashboard — the pendulum-cart bench's stage P4 brain (2026-12-11)

The brain learns two rules from the step count and the encoder: how the pole's reading changes given the cart's
acceleration, and how the cart answers a command.  Each rule is a linear rule fitted by recursive least squares, which
is a Gaussian belief over the rule's weights: a mean and a spread per weight, the spread shrinking as readings arrive.
It then chooses commands by rolling candidate sequences through those rules and summing the error of its prior (the
pole up and still, the cart off the rail's ends), each term divided by its own spread.

snapshot (diag_snapshot): driver_name, babble_left_s, learned, has_spread, angle_deg, rate, cart_m, cart_v,
pole_names / pole_w / pole_sd, prediction_deg, last_error_deg, innovation_sd_deg, cart_w, cart_gain_true,
term_names / terms / spreads / terms_scaled, term_angle / term_rate / term_cart, plan_angle_deg / plan_cart_m /
plan_command, plan_cost, candidate_mean, candidate_max, horizon (the look-ahead in use), horizon_fixed, reach_rms_deg,
reach_level_deg, reach_windows, block, candidates, tick_dt, travel.

Panels:
  * The pole rule as a belief: each weight with a bar of two standard deviations, drawn relative to that weight's own
    largest size so far (the weights differ by orders of magnitude).  Watch the bars close while it babbles.
  * The plan it just chose: the pole's angle its own rules predict over the look-ahead, and the commands.  The band
    round the angle is how wrong the rule's forecasts that far ahead have been over recent windows (rms, plan §11.14).
  * How far the rule sees: that error against the distance ahead, the level at which the look-ahead ends, and the
    look-ahead in use.
  * One-tick prediction error against the spread it has seen; the three scaled error terms.
  * Readout.
"""
from __future__ import annotations

import numpy as np
import pyqtgraph as pg
from PyQt6.QtCore import Qt, QTimer
from PyQt6.QtWidgets import QLabel, QSplitter, QVBoxLayout, QWidget

from ._kv_readout import AMBER, GREEN, GREY, Banner, KVReadout, num
from ._multi_series import MultiSeriesPlot, Series

_BLUE = (74, 144, 217)
_YELLOW = (255, 210, 0)
_GREEN = (27, 175, 122)
_RED = (224, 85, 85)

# short axis labels for the pole rule's inputs (the module sends the long names)
_SHORT = {"1": "1", "last change": "Δ", "accel ahead": "a+", "sin": "sin", "cos": "cos", "accel ahead x sin": "a+·sin",
          "accel ahead x cos": "a+·cos", "own prior": "prior", "accel behind": "a−", "accel behind x sin": "a−·sin",
          "accel behind x cos": "a−·cos"}


class _RuleView(QWidget):
    """The pole rule's weights as a belief: mean and two standard deviations, each on its own scale."""

    def __init__(self, parent: QWidget | None = None):
        super().__init__(parent)
        layout = QVBoxLayout(self)
        layout.setContentsMargins(2, 2, 2, 2)
        self._banner = Banner("—")
        layout.addWidget(self._banner)
        self._plot = pg.PlotWidget(title="pole rule: belief over each weight (mean, bar = 2 sd; each relative to its own largest size so far)")
        self._plot.setBackground("k")
        self._plot.setYRange(-1.6, 1.6)
        self._plot.showGrid(y=True, alpha=0.2)
        self._bars = pg.BarGraphItem(x=[0], height=[0], width=0.6, brush=pg.mkBrush(*_BLUE))
        self._err = pg.ErrorBarItem(x=np.zeros(1), y=np.zeros(1), top=0, bottom=0, beam=0.3, pen=pg.mkPen(*_YELLOW, width=2))
        self._plot.addItem(self._bars)
        self._plot.addItem(self._err)
        self._plot.addItem(pg.InfiniteLine(pos=0, angle=0, pen=pg.mkPen(90, 90, 90)))
        layout.addWidget(self._plot, 1)
        key = QLabel("1: constant · Δ: the last change of the reading · a+ / a−: the cart's acceleration over the tick ahead / behind · "
                     "sin, cos: of the pole's angle · prior: the rule's own earlier prediction")
        key.setStyleSheet("color:#999; font-size:11px;")
        key.setWordWrap(True)
        layout.addWidget(key)
        self._scale: np.ndarray | None = None
        self._names: list[str] = []
        self._latest = None
        self._dirty = False
        self._timer = QTimer(self)
        self._timer.setInterval(150)
        self._timer.timeout.connect(self._flush)
        self._timer.start()

    def update_payload(self, snapshot: dict) -> None:
        if isinstance(snapshot, dict):
            self._latest = snapshot
            self._dirty = True

    def _flush(self) -> None:
        if not self._dirty or self._latest is None:
            return
        self._dirty = False
        s = self._latest
        driver = s.get("driver_name", "watching")
        learned = int(num(s, "learned"))
        if driver == "babble":
            left = num(s, "babble_left_s")
            self._banner.set(f"MOVING AT RANDOM, learning — {learned} readings" + (f" · {left:.0f} s left, then it acts" if left > 0 else ""), AMBER)
        elif driver == "brain":
            self._banner.set(f"CHOOSING its own commands — {learned} readings learned · plan error {num(s, 'plan_cost'):.3g}", GREEN)
        else:
            self._banner.set(f"watching (an instrument drives) — {learned} readings learned", GREY)
        w = np.asarray(s.get("pole_w") or [], dtype=float)
        sd = np.asarray(s.get("pole_sd") or [], dtype=float)
        names = list(s.get("pole_names") or [])
        if len(w) == 0 or len(sd) != len(w):
            return
        if learned < 5:                                             # a new run: forget the old scales
            self._scale = None
        mag = np.abs(w)
        self._scale = mag.copy() if self._scale is None or len(self._scale) != len(w) else np.maximum(self._scale, mag)
        sc = np.where(self._scale > 0, self._scale, 1.0)
        x = np.arange(len(w))
        self._bars.setOpts(x=x, height=w / sc, width=0.6)
        bar = np.clip(2.0 * sd / sc, 0, 3.0)
        self._err.setData(x=x, y=w / sc, top=bar, bottom=bar, beam=0.3)
        if names != self._names:
            self._names = names
            self._plot.getAxis("bottom").setTicks([[(i, _SHORT.get(n, n)) for i, n in enumerate(names)]])
            self._plot.setXRange(-0.7, len(w) - 0.3)


class _PlanView(QWidget):
    """What the brain's own rules predict for the plan it chose."""

    def __init__(self, parent: QWidget | None = None):
        super().__init__(parent)
        layout = QVBoxLayout(self)
        layout.setContentsMargins(2, 2, 2, 2)
        split = QSplitter(Qt.Orientation.Vertical)
        self._angle = pg.PlotWidget(title="the plan: predicted pole angle (deg from upright) · band: recent error of such forecasts")
        self._angle.setBackground("k")
        self._angle.showGrid(x=True, y=True, alpha=0.2)
        self._angle.setLabel("bottom", "seconds ahead")
        self._angle.getAxis("bottom").enableAutoSIPrefix(False)
        self._angle.addItem(pg.LinearRegionItem(values=(-10, 10), orientation="horizontal", movable=False,
                                                brush=pg.mkBrush(27, 175, 122, 35), pen=pg.mkPen(None)))
        self._angle.addItem(pg.InfiniteLine(pos=0, angle=0, pen=pg.mkPen(90, 90, 90)))
        # the band: the plan, plus and minus the rms error of the rule's forecasts that far ahead
        self._a_hi = self._angle.plot([], [], pen=pg.mkPen(255, 210, 0, 90))
        self._a_lo = self._angle.plot([], [], pen=pg.mkPen(255, 210, 0, 90))
        self._a_band = pg.FillBetweenItem(self._a_hi, self._a_lo, brush=pg.mkBrush(255, 210, 0, 45))
        self._angle.addItem(self._a_band)
        self._a_curve = self._angle.plot([], [], pen=pg.mkPen(*_YELLOW, width=2))
        self._a_now = pg.ScatterPlotItem(symbol="o", size=9, brush=pg.mkBrush(255, 255, 255), pen=None)
        self._angle.addItem(self._a_now)
        split.addWidget(self._angle)
        self._cmd = pg.PlotWidget(title="its commands (blue, m/s²) and where they take the cart (green, cm)")
        self._cmd.setBackground("k")
        self._cmd.showGrid(x=True, y=True, alpha=0.2)
        self._cmd.setLabel("bottom", "seconds ahead")
        self._cmd.getAxis("bottom").enableAutoSIPrefix(False)
        self._u_curve = self._cmd.plot([], [], pen=pg.mkPen(*_BLUE, width=2), stepMode="left")
        self._x_curve = self._cmd.plot([], [], pen=pg.mkPen(*_GREEN, width=2))
        self._cmd.addItem(pg.InfiniteLine(pos=0, angle=0, pen=pg.mkPen(90, 90, 90)))
        split.addWidget(self._cmd)
        self._reach = pg.PlotWidget(title="how far the rule sees")
        self._reach.setBackground("k")
        self._reach.showGrid(x=True, y=True, alpha=0.2)
        self._reach.setLabel("bottom", "seconds ahead")
        self._reach.setLabel("left", "forecast error, deg rms")
        self._reach.getAxis("bottom").enableAutoSIPrefix(False)
        self._r_curve = self._reach.plot([], [], pen=pg.mkPen(*_YELLOW, width=2))
        self._r_level = pg.InfiniteLine(pos=0, angle=0, pen=pg.mkPen(*_RED, width=1, style=Qt.PenStyle.DashLine))
        self._r_now = pg.InfiniteLine(pos=0, angle=90, pen=pg.mkPen(255, 255, 255, width=2))
        self._reach.addItem(self._r_level)
        self._reach.addItem(self._r_now)
        split.addWidget(self._reach)
        split.setSizes([300, 180, 220])
        layout.addWidget(split, 1)
        self._latest = None
        self._dirty = False
        self._timer = QTimer(self)
        self._timer.setInterval(100)
        self._timer.timeout.connect(self._flush)
        self._timer.start()

    def update_payload(self, snapshot: dict) -> None:
        if isinstance(snapshot, dict):
            self._latest = snapshot
            self._dirty = True

    def _flush(self) -> None:
        if not self._dirty or self._latest is None:
            return
        self._dirty = False
        s = self._latest
        dt = num(s, "tick_dt", 0.02)
        a = np.asarray(s.get("plan_angle_deg") or [], dtype=float)
        u = np.asarray(s.get("plan_command") or [], dtype=float)
        x = np.asarray(s.get("plan_cart_m") or [], dtype=float)
        # how far the rule sees: drawn whoever drives, once the probe has windows
        r = np.asarray(s.get("reach_rms_deg") or [], dtype=float)
        h = int(num(s, "horizon"))
        level = num(s, "reach_level_deg")
        self._r_curve.setData(dt * np.arange(1, len(r) + 1), r)
        self._r_now.setPos(dt * h)
        self._r_level.setVisible(level > 0)
        self._r_level.setPos(level)
        at = f"{r[h - 1]:.1f} deg there" if 0 < h <= len(r) else "no windows yet"
        how = f"where the error reaches {level:.0f} deg (red)" if level > 0 else "fixed"
        self._reach.setTitle(f"look-ahead {h} ticks = {dt * h:.2f} s (white), {how} · {at}")
        self._reach.setYRange(0.0, max(40.0, 2.5 * level), padding=0)
        if len(r):
            self._reach.setXRange(0.0, dt * len(r), padding=0)
        if s.get("driver_name") != "brain" or len(a) == 0:
            self._a_hi.setData([], [])
            self._a_lo.setData([], [])
            self._a_curve.setData([], [])
            self._u_curve.setData([], [])
            self._x_curve.setData([], [])
            self._a_now.setData(x=[0.0], y=[num(s, "angle_deg")])
            return
        t = dt * np.arange(1, len(a) + 1)
        self._a_curve.setData(np.concatenate([[0.0], t]), np.concatenate([[num(s, "angle_deg")], a]))
        self._a_now.setData(x=[0.0], y=[num(s, "angle_deg")])
        n = min(len(a), len(r))
        if n > 0:
            self._a_hi.setData(np.concatenate([[0.0], t[:n]]), np.concatenate([[num(s, "angle_deg")], a[:n] + r[:n]]))
            self._a_lo.setData(np.concatenate([[0.0], t[:n]]), np.concatenate([[num(s, "angle_deg")], a[:n] - r[:n]]))
        else:
            self._a_hi.setData([], [])
            self._a_lo.setData([], [])
        self._u_curve.setData(dt * np.arange(len(u)), u)
        self._x_curve.setData(t[: len(x)], 100.0 * x)


def _rows(s: dict):
    cw = s.get("cart_w") or [0, 0, 0]
    sp = s.get("spreads") or [1, 1, 1]
    tm = s.get("terms_scaled") or [0, 0, 0]
    gain_true = num(s, "cart_gain_true", 4e-4)
    rows = [
        ("driver", str(s.get("driver_name", "—"))),
        ("readings learned from", f"{int(num(s, 'learned'))}"),
        ("angle · rate", f"{num(s, 'angle_deg'):+.1f} deg · {num(s, 'rate'):+.2f} rad/s"),
        ("cart", f"{100 * num(s, 'cart_m'):+.1f} cm · {num(s, 'cart_v'):+.2f} m/s"),
        ("one-tick error", f"{num(s, 'last_error_deg'):+.3f} deg"),
        ("its spread", f"{num(s, 'innovation_sd_deg'):.3f} deg  (step 0.15)"),
        ("cart gain", f"{float(cw[2]):.2e}  (rig {gain_true:.2e})"),
        ("cart carry", f"{float(cw[1]):.4f}  (rig 1)"),
        ("term: angle", f"{float(tm[0]):.4f}  (spread {float(sp[0]):.3f})"),
        ("term: rate", f"{float(tm[1]):.4f}  (spread {float(sp[1]):.1f})"),
        ("term: cart", f"{float(tm[2]):.4f}  (spread {float(sp[2]):.4f})"),
        ("spreads taken", "yes" if s.get("has_spread") else "NOT YET"),
        ("plan error", f"{num(s, 'plan_cost'):.3g}  (field {num(s, 'candidate_mean'):.3g})"),
        ("candidates", f"{int(num(s, 'candidates'))}"),
        ("look-ahead", f"{int(num(s, 'horizon'))} ticks, blocks of {int(num(s, 'block'))}"
                       + (f", reach {num(s, 'reach_level_deg'):.0f} deg" + (f", {int(num(s, 'reach_left_out'))} windows left out" if num(s, 'reach_spike') > 0 else "") if num(s, 'reach_level_deg') > 0 else ", fixed")),
    ]
    return rows


class PendulumCartBrainInspector(QWidget):
    def __init__(self, module_id: str, module_type: str, parent: QWidget | None = None):
        super().__init__(parent)
        self.module_id = module_id
        self.module_type = module_type
        outer = QVBoxLayout(self)
        outer.setContentsMargins(4, 4, 4, 4)
        header = QLabel(f"{module_id}  ({module_type})")
        header.setStyleSheet("color:#ddd; font-weight:bold;")
        outer.addWidget(header)
        self._rule = _RuleView()
        self._plan = _PlanView()
        self._readout = KVReadout(_rows)
        self._errors = MultiSeriesPlot(
            [
                Series("last_error_deg", "one-tick prediction error (deg)", _YELLOW, width=1.5),
                Series("innovation_sd_deg", "spread of those errors (deg)", _RED, width=2.0),
            ],
            title="How well the pole rule predicts the next reading",
            y_label="degrees",
        )
        self._terms = MultiSeriesPlot(
            [
                Series("term_angle", "angle: 1 − cos", _YELLOW, width=1.5),
                Series("term_rate", "rate squared", _BLUE, width=1.5),
                Series("term_cart", "cart off centre", _GREEN, width=1.5),
            ],
            title="The prior's error now, each term divided by its own spread",
            y_label="scaled error",
        )
        top = QSplitter(Qt.Orientation.Horizontal)
        top.addWidget(self._rule)
        top.addWidget(self._readout)
        top.setSizes([760, 400])
        mid = QSplitter(Qt.Orientation.Horizontal)
        mid.addWidget(self._plan)
        right = QSplitter(Qt.Orientation.Vertical)
        right.addWidget(self._errors)
        right.addWidget(self._terms)
        mid.addWidget(right)
        mid.setSizes([580, 580])
        v = QSplitter(Qt.Orientation.Vertical)
        v.addWidget(top)
        v.addWidget(mid)
        v.setSizes([360, 520])
        outer.addWidget(v, 1)

    def update_payload(self, tick_id: int, snapshot: dict) -> None:
        if not isinstance(snapshot, dict):
            return
        self._rule.update_payload(snapshot)
        self._plan.update_payload(snapshot)
        self._readout.update_payload(snapshot)
        self._errors.update_payload(snapshot)
        self._terms.update_payload(snapshot)
