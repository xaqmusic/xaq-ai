"""The action-conditioned generator and the selection that reads it (2026-12-18, pendulum cart plan §11.22 to §11.28)

ActionGenerator — a model of what each setting of one handle does to a few outcomes: per outcome a quadratic in the
setting (in its logarithm when action_log), fitted by recursive least squares.  snapshot: samples, scored, skipped,
models, node, n, weights (T rows of 3), P (3 x 3, flat), s2 (T), extremum (T), mse / mse_mean_baseline /
mse_persistence / nis (T each), last_action, last_pred, last_outcome, action_log, target_log, forget, and recent: the
last 240 samples, each [setting, the outcomes (T), what was predicted of them (T)].

PosteriorSelector — after each sample it draws one hypothesis from that model and moves the setting toward the
hypothesis's best.  snapshot: enabled, setting, drawn_best, mean_best, admissible, grid, choices, draws, agreement,
step, step_limit, width, width_from_primary, lo, hi, secondary_sign, tolerance, min_step_octaves, max_step_octaves,
and history: the last 240 choices, each [setting, drawn best, the mean model's best, width, step].

Both are generic bus modules: nothing here names the pendulum cart.  A setting is in the handle's own units.
"""
from __future__ import annotations

import numpy as np
import pyqtgraph as pg
from PyQt6.QtCore import Qt, QTimer
from PyQt6.QtWidgets import QLabel, QSplitter, QVBoxLayout, QWidget

from ._kv_readout import AMBER, GREEN, GREY, RED, Banner, KVReadout, num
from ._multi_series import MultiSeriesPlot, Series

_BLUE = (74, 144, 217)
_YELLOW = (255, 210, 0)
_GREEN = (27, 175, 122)
_RED = (224, 85, 85)
_GREY = (120, 120, 120)
_ORANGE = (240, 140, 50)


class _Timed(QWidget):
    """Redraws from the latest snapshot on a timer, so a fast stream does not redraw every tick."""

    def __init__(self, ms: int = 250, parent: QWidget | None = None):
        super().__init__(parent)
        self._latest = None
        self._dirty = False
        self._timer = QTimer(self)
        self._timer.setInterval(ms)
        self._timer.timeout.connect(self._tick)
        self._timer.start()

    def update_payload(self, snapshot: dict) -> None:
        if isinstance(snapshot, dict):
            self._latest = snapshot
            self._dirty = True

    def _tick(self) -> None:
        if self._dirty and self._latest is not None:
            self._dirty = False
            try:
                self._flush(self._latest)
            except Exception:                      # a malformed snapshot never takes the panel down
                pass

    def _flush(self, s: dict) -> None:
        raise NotImplementedError


def _x_of(setting, log_action: bool):
    """The model's regressor for a setting (its natural logarithm when the model is in the logarithm)."""
    return np.log(np.maximum(np.asarray(setting, dtype=float), 1e-12)) if log_action else np.asarray(setting, dtype=float)


class _CurveView(_Timed):
    """One outcome against the setting: the samples, the model's mean, and one standard deviation of that mean."""

    def __init__(self, target: int, parent: QWidget | None = None):
        super().__init__(parent=parent)
        self._t = target
        layout = QVBoxLayout(self)
        layout.setContentsMargins(2, 2, 2, 2)
        self._plot = pg.PlotWidget(title="—")
        self._plot.setBackground("k")
        self._plot.showGrid(x=True, y=True, alpha=0.2)
        self._plot.getAxis("bottom").enableAutoSIPrefix(False)
        self._plot.getAxis("left").enableAutoSIPrefix(False)
        self._lo = self._plot.plot([], [], pen=pg.mkPen(*_BLUE, width=1, style=Qt.PenStyle.DotLine))
        self._hi = self._plot.plot([], [], pen=pg.mkPen(*_BLUE, width=1, style=Qt.PenStyle.DotLine))
        self._band = pg.FillBetweenItem(self._lo, self._hi, brush=pg.mkBrush(*_BLUE, 45))
        self._plot.addItem(self._band)
        self._mean = self._plot.plot([], [], pen=pg.mkPen(*_BLUE, width=2))
        # points drawn through plot(), so they follow the plot's log axis (a ScatterPlotItem added by hand does not)
        self._old = self._plot.plot([], [], pen=None, symbol="o", symbolSize=5, symbolBrush=pg.mkBrush(*_GREY, 150), symbolPen=None)
        self._new = self._plot.plot([], [], pen=None, symbol="o", symbolSize=7, symbolBrush=pg.mkBrush(*_YELLOW), symbolPen=None)
        self._last = self._plot.plot([], [], pen=None, symbol="o", symbolSize=15, symbolBrush=None, symbolPen=pg.mkPen(255, 255, 255, width=2))
        self._ext = pg.InfiniteLine(pos=0, angle=90, pen=pg.mkPen(*_GREEN, width=1, style=Qt.PenStyle.DashLine))
        self._plot.addItem(self._ext)
        layout.addWidget(self._plot, 1)
        self._is_log = None

    def _flush(self, s: dict) -> None:
        t = self._t
        rec = s.get("recent") or []
        w = s.get("weights") or []
        if t >= len(w) or not rec:
            self._plot.setTitle(f"outcome {t}: no sample yet")
            return
        lg = bool(s.get("action_log", True))
        tlog = list(s.get("target_log") or [])
        ylog = bool(tlog[t]) if t < len(tlog) else False
        T = len(w)
        r = np.asarray([row for row in rec if len(row) >= 1 + 2 * T], dtype=float)
        if len(r) == 0:
            return
        u, y = r[:, 0], r[:, 1 + t]
        if lg != self._is_log:
            self._is_log = lg
            self._plot.setLogMode(x=lg, y=False)
            self._plot.setLabel("bottom", "the setting" + (" (log axis)" if lg else ""))
        out = (lambda v: np.exp(v)) if ylog else (lambda v: v)
        # the curve over the settings tried, half an octave beyond each end
        lo, hi = float(u.min()), float(u.max())
        if lg:
            grid = np.exp(np.linspace(np.log(lo) - 0.35, np.log(hi) + 0.35, 80))
        else:
            pad = 0.1 * max(1e-9, hi - lo)
            grid = np.linspace(lo - pad, hi + pad, 80)
        x = _x_of(grid, lg)
        F = np.stack([np.ones_like(x), x, x * x], axis=1)
        wt = np.asarray(w[t], dtype=float)
        mean = F @ wt
        P = np.asarray(s.get("P") or [0.0] * 9, dtype=float).reshape(3, 3)
        s2 = list(s.get("s2") or [])
        var = np.maximum(0.0, np.einsum("ij,jk,ik->i", F, P, F)) * (float(s2[t]) if t < len(s2) else 0.0)
        sd = np.sqrt(var)
        self._mean.setData(grid, out(mean))
        self._lo.setData(grid, out(mean - sd))
        self._hi.setData(grid, out(mean + sd))
        k = max(1, len(u) // 4)                     # the newest quarter stands out
        self._old.setData(u[:-k], out(y[:-k]))
        self._new.setData(u[-k:], out(y[-k:]))
        self._last.setData([u[-1]], [out(y[-1])])
        # the view follows the samples, not the band: far from the data the band runs off any scale
        yo = out(y)
        span = max(1e-6, float(yo.max() - yo.min()))
        self._plot.setYRange(float(yo.min()) - 0.35 * span, float(yo.max()) + 0.35 * span, padding=0)
        self._plot.setXRange(float(np.log10(grid[0])) if lg else float(grid[0]), float(np.log10(grid[-1])) if lg else float(grid[-1]), padding=0)
        ext = list(s.get("extremum") or [])
        e = float(ext[t]) if t < len(ext) else 0.0
        inside = e > 0 and (lo / 4.0 <= e <= hi * 4.0 if lg else True)
        self._ext.setVisible(bool(inside))
        if inside:
            self._ext.setPos(np.log10(e) if lg else e)
        mse = list(s.get("mse") or [])
        base = list(s.get("mse_mean_baseline") or [])
        grade = "not graded yet"
        if t < len(mse) and t < len(base) and float(base[t]) > 0 and num(s, "scored") >= 5:
            ratio = float(mse[t]) / float(base[t])
            grade = f"error {ratio:.2f} x the usual-value guess ({'better' if ratio < 1 else 'no better'})"
        self._plot.setTitle(f"outcome {t}{', modelled in its logarithm,' if ylog else ''} against the setting · {grade}")


def _gen_rows(s: dict):
    rows = [
        ("samples learned", f"{int(num(s, 'samples'))}  ({int(num(s, 'skipped'))} skipped)"),
        ("graded", f"{int(num(s, 'scored'))} forecasts"),
        ("models", f"{int(num(s, 'models'))}" + ("  (one for every situation)" if int(num(s, 'node', -1)) < 0 else f"  (now in node {int(num(s, 'node', -1))})")),
        ("forgetting", f"{num(s, 'forget', 1.0):.3f}" + ("  (none)" if num(s, 'forget', 1.0) >= 1.0 else f"  (the last ~{1.0 / max(1e-6, 1.0 - num(s, 'forget', 1.0)):.0f} samples)")),
        ("last setting", f"{num(s, 'last_action'):.4g}"),
    ]
    mse = list(s.get("mse") or [])
    base = list(s.get("mse_mean_baseline") or [])
    pers = list(s.get("mse_persistence") or [])
    nis = list(s.get("nis") or [])
    pred = list(s.get("last_pred") or [])
    got = list(s.get("last_outcome") or [])
    ext = list(s.get("extremum") or [])
    wts = list(s.get("weights") or [])
    for t in range(len(mse)):
        rows.append(("", ""))
        rows.append((f"outcome {t}", f"forecast {float(pred[t]):+.3f}, came out {float(got[t]):+.3f}" if t < len(pred) and t < len(got) else "—"))
        rows.append(("  squared error", f"{float(mse[t]):.4f}"))
        rows.append(("  guessing the usual", f"{float(base[t]):.4f}" if t < len(base) else "—"))
        rows.append(("  repeating the last", f"{float(pers[t]):.4f}" if t < len(pers) else "—"))
        rows.append(("  NIS", f"{float(nis[t]):.2f}  (1 = spread right)" if t < len(nis) else "—"))
        if t < len(ext) and t < len(wts):
            kind = "lowest" if float(wts[t][2]) > 0 else "highest"
            rows.append((f"  curve's {kind} at", f"setting {float(ext[t]):.4g}" if float(ext[t]) > 0 else "flat"))
    return rows


class ActionGeneratorInspector(QWidget):
    def __init__(self, module_id: str, module_type: str, parent: QWidget | None = None):
        super().__init__(parent)
        outer = QVBoxLayout(self)
        outer.setContentsMargins(4, 4, 4, 4)
        header = QLabel(f"{module_id}  ({module_type})")
        header.setStyleSheet("color:#ddd; font-weight:bold;")
        outer.addWidget(header)
        self._curves = [_CurveView(0), _CurveView(1)]
        self._readout = KVReadout(_gen_rows)
        key = QLabel("yellow: the newest quarter of the samples · grey: older ones · ring: the last · blue: the model's mean and one "
                     "standard deviation of it · green dashes: where the curve turns")
        key.setStyleSheet("color:#999; font-size:11px;")
        key.setWordWrap(True)
        left = QSplitter(Qt.Orientation.Vertical)
        for c in self._curves:
            left.addWidget(c)
        left.setSizes([430, 430])
        h = QSplitter(Qt.Orientation.Horizontal)
        h.addWidget(left)
        h.addWidget(self._readout)
        h.setSizes([740, 420])
        outer.addWidget(h, 1)
        outer.addWidget(key)

    def update_payload(self, tick_id: int, snapshot: dict) -> None:
        if not isinstance(snapshot, dict):
            return
        for c in self._curves:
            c.update_payload(snapshot)
        self._readout.update_payload(snapshot)


class _PathView(_Timed):
    """The setting choice by choice, with what the drawn hypothesis and the mean model each called best."""

    def __init__(self, parent: QWidget | None = None):
        super().__init__(parent=parent)
        layout = QVBoxLayout(self)
        layout.setContentsMargins(2, 2, 2, 2)
        self._plot = pg.PlotWidget(title="the setting, choice by choice")
        self._plot.setBackground("k")
        self._plot.showGrid(x=True, y=True, alpha=0.2)
        self._plot.setLogMode(x=False, y=True)
        self._plot.setLabel("left", "the setting (log axis)")
        self._plot.setLabel("bottom", "choices ago (0 = the last)")
        self._plot.getAxis("left").enableAutoSIPrefix(False)
        self._drawn = self._plot.plot([], [], pen=None, symbol="o", symbolSize=5, symbolBrush=pg.mkBrush(*_GREY, 170), symbolPen=None)
        self._mean = self._plot.plot([], [], pen=pg.mkPen(*_BLUE, width=2))
        self._set = self._plot.plot([], [], pen=pg.mkPen(*_YELLOW, width=2.5))
        self._lo = pg.InfiniteLine(pos=0, angle=0, pen=pg.mkPen(*_RED, width=1, style=Qt.PenStyle.DashLine))
        self._hi = pg.InfiniteLine(pos=0, angle=0, pen=pg.mkPen(*_RED, width=1, style=Qt.PenStyle.DashLine))
        self._plot.addItem(self._lo)
        self._plot.addItem(self._hi)
        layout.addWidget(self._plot, 1)
        key = QLabel("yellow: the setting in force · grey dots: the best setting under the hypothesis drawn at that choice · "
                     "blue: the best setting under the mean model (no draw) · red dashes: the ends of the search")
        key.setStyleSheet("color:#999; font-size:11px;")
        key.setWordWrap(True)
        layout.addWidget(key)

    def _flush(self, s: dict) -> None:
        h = np.asarray([row for row in (s.get("history") or []) if len(row) >= 3], dtype=float)
        lo, hi = num(s, "lo"), num(s, "hi")
        if lo > 0 and hi > 0:
            self._lo.setPos(np.log10(lo))
            self._hi.setPos(np.log10(hi))
        if len(h) == 0:
            return
        x = np.arange(-len(h) + 1, 1, dtype=float)
        pos = lambda v: np.maximum(v, 1e-12)
        self._set.setData(x, pos(h[:, 0]))
        self._drawn.setData(x, pos(h[:, 1]))
        self._mean.setData(x, pos(h[:, 2]))
        if lo > 0 and hi > 0:
            self._plot.setYRange(np.log10(lo) - 0.15, np.log10(hi) + 0.15, padding=0)


def _sel_rows(s: dict):
    on = bool(s.get("enabled"))
    wrong = num(s, "secondary_sign", -1.0) > 0
    width_on = bool(s.get("width_from_primary"))
    return [
        ("the lever", "ON: it writes the setting" if on else "OFF: it only reports"),
        ("second outcome", "CLIMBED (wrong sign, the control)" if wrong else "descended"),
        ("setting in force", f"{num(s, 'setting'):.4g}"),
        ("drawn hypothesis's best", f"{num(s, 'drawn_best'):.4g}"),
        ("mean model's best", f"{num(s, 'mean_best'):.4g}"),
        ("settings that hold", f"{int(num(s, 'admissible'))} of {int(num(s, 'grid'))} under the draw"),
        ("", ""),
        ("last step", f"{num(s, 'step'):+.3f} octaves"),
        ("largest step allowed", f"{num(s, 'step_limit'):.3f} octaves"),
        ("the hold's shortfall", f"{100.0 * num(s, 'width'):.0f} %" + ("  (sets the step)" if width_on else "  (not used)")),
        ("step range", f"{num(s, 'min_step_octaves'):.3f} to {num(s, 'max_step_octaves', 1.0):.3f} octaves" if width_on else f"up to {num(s, 'max_step_octaves', 1.0):.3f} octaves"),
        ("", ""),
        ("search", f"{num(s, 'lo'):.4g} to {num(s, 'hi'):.4g}"),
        ("choices made", f"{int(num(s, 'choices'))}"),
        ("draws a choice", f"{int(num(s, 'draws', 1))}" + (f"  (agreement {num(s, 'agreement'):.2f})" if num(s, 'draws', 1) > 1 else "")),
        ("models it could not read", f"{int(num(s, 'bad_models'))}"),
    ]


class PosteriorSelectorInspector(QWidget):
    def __init__(self, module_id: str, module_type: str, parent: QWidget | None = None):
        super().__init__(parent)
        outer = QVBoxLayout(self)
        outer.setContentsMargins(4, 4, 4, 4)
        header = QLabel(f"{module_id}  ({module_type})")
        header.setStyleSheet("color:#ddd; font-weight:bold;")
        outer.addWidget(header)
        self._banner = Banner()
        outer.addWidget(self._banner)
        self._path = _PathView()
        self._readout = KVReadout(_sel_rows)
        self._series = MultiSeriesPlot(
            [
                Series("step_limit", "the largest step allowed", _GREEN, width=1.5),
                Series("step", "the step taken", _YELLOW, width=1.5),
                Series("width", "the hold's shortfall (0 to 1)", _ORANGE, width=1.5),
            ],
            title="The step, in octaves, and the hold's shortfall that sets its width",
            y_label="octaves · share",
        )
        self._series._plot.getAxis("left").enableAutoSIPrefix(False)
        top = QSplitter(Qt.Orientation.Horizontal)
        top.addWidget(self._path)
        top.addWidget(self._readout)
        top.setSizes([740, 420])
        v = QSplitter(Qt.Orientation.Vertical)
        v.addWidget(top)
        v.addWidget(self._series)
        v.setSizes([520, 340])
        outer.addWidget(v, 1)

    def update_payload(self, tick_id: int, snapshot: dict) -> None:
        if not isinstance(snapshot, dict):
            return
        on = bool(snapshot.get("enabled"))
        wrong = num(snapshot, "secondary_sign", -1.0) > 0
        if not on:
            self._banner.set("OFF — reporting only", GREY)
        elif wrong:
            self._banner.set(f"ON, WRONG SIGN (the control) — setting {num(snapshot, 'setting'):.4g}", RED)
        elif num(snapshot, "width") > 0.5:
            self._banner.set(f"ON — the hold is failing, searching wide — setting {num(snapshot, 'setting'):.4g}", AMBER)
        else:
            self._banner.set(f"ON — setting {num(snapshot, 'setting'):.4g}", GREEN)
        self._path.update_payload(snapshot)
        self._readout.update_payload(snapshot)
        self._series.update_payload(snapshot)
