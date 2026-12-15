"""The pendulum cart's stage P7 instruments (2026-12-14, plan §11.17)

PendulumCartMeta — the observation of the second EPM: what the first level publishes about its own knowing, fused into
one vector a tick.  snapshot: names, raw, scaled, mean, sd, ticks, and the scalars rate / rule_surprise / epm_surprise /
belief_surprise / belief_entropy.

PendulumCartReachByNode — the brain's forecast error kept per node of the second EPM.  snapshot: winner, node_ids,
node_windows, node_lookahead (from the windows with no spike of the pole rule's surprise), node_lookahead_all (from every
window), node_alive, winner_curve_deg, winner_curve_all_deg, lookahead_here, lookahead_here_all, lookahead_pooled,
lookahead_pooled_all, lookahead_in_use, windows_with_spike_pct, windows_filed, level_deg, tick_dt.
"""
from __future__ import annotations

import numpy as np
import pyqtgraph as pg
from PyQt6.QtCore import Qt, QTimer
from PyQt6.QtWidgets import QLabel, QSplitter, QVBoxLayout, QWidget

from ._kv_readout import KVReadout, num
from ._multi_series import MultiSeriesPlot, Series

_BLUE = (74, 144, 217)
_YELLOW = (255, 210, 0)
_GREEN = (27, 175, 122)
_RED = (224, 85, 85)
_GREY = (120, 120, 120)


class _Timed(QWidget):
    """Redraws from the latest snapshot on a timer, so a fast stream does not redraw every tick."""

    def __init__(self, ms: int = 150, parent: QWidget | None = None):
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
            self._flush(self._latest)

    def _flush(self, s: dict) -> None:
        raise NotImplementedError


class _VectorView(_Timed):
    def __init__(self, parent: QWidget | None = None):
        super().__init__(parent=parent)
        layout = QVBoxLayout(self)
        layout.setContentsMargins(2, 2, 2, 2)
        self._plot = pg.PlotWidget(title="what the second EPM is shown this tick (each scalar in units of its own usual spread, held within 4)")
        self._plot.setBackground("k")
        self._plot.setYRange(-2.2, 2.2)
        self._plot.showGrid(y=True, alpha=0.2)
        self._bars = pg.BarGraphItem(x=[0], height=[0], width=0.6, brush=pg.mkBrush(*_BLUE))
        self._plot.addItem(self._bars)
        self._plot.addItem(pg.InfiniteLine(pos=0, angle=0, pen=pg.mkPen(90, 90, 90)))
        layout.addWidget(self._plot, 1)
        self._names: list[str] = []

    def _flush(self, s: dict) -> None:
        v = np.asarray(s.get("scaled") or [], dtype=float)
        names = list(s.get("names") or [])
        if len(v) == 0:
            return
        self._bars.setOpts(x=np.arange(len(v)), height=v, width=0.6)
        if names != self._names:
            self._names = names
            self._plot.getAxis("bottom").setTicks([[(i, n) for i, n in enumerate(names)]])
            self._plot.setXRange(-0.7, len(v) - 0.3)


def _meta_rows(s: dict):
    names = list(s.get("names") or [])
    raw = list(s.get("raw") or [])
    mean = list(s.get("mean") or [])
    sd = list(s.get("sd") or [])
    rows = [("ticks", f"{int(num(s, 'ticks'))}")]
    for i, n in enumerate(names):
        if i < len(raw) and i < len(mean) and i < len(sd):
            rows.append((n, f"{float(raw[i]):+.3f}  (usual {float(mean[i]):+.3f} ± {float(sd[i]):.3f})" if i >= 2 else f"{float(raw[i]):+.3f}"))
    return rows


class PendulumCartMetaInspector(QWidget):
    def __init__(self, module_id: str, module_type: str, parent: QWidget | None = None):
        super().__init__(parent)
        outer = QVBoxLayout(self)
        outer.setContentsMargins(4, 4, 4, 4)
        header = QLabel(f"{module_id}  ({module_type})")
        header.setStyleSheet("color:#ddd; font-weight:bold;")
        outer.addWidget(header)
        self._vec = _VectorView()
        self._readout = KVReadout(_meta_rows)
        self._series = MultiSeriesPlot(
            [
                Series("rule_surprise", "the pole rule's surprise", _YELLOW, width=1.5),
                Series("epm_surprise", "the pole EPM's surprise", _BLUE, width=1.5),
                Series("belief_surprise", "the belief's surprise", _GREEN, width=1.5),
            ],
            title="Surprise, each in its own spreads (a tap shows in the rule's within a tick: it stands at the top, 2)",
            y_label="scaled",
        )
        top = QSplitter(Qt.Orientation.Horizontal)
        top.addWidget(self._vec)
        top.addWidget(self._readout)
        top.setSizes([760, 400])
        v = QSplitter(Qt.Orientation.Vertical)
        v.addWidget(top)
        v.addWidget(self._series)
        v.setSizes([420, 420])
        outer.addWidget(v, 1)

    def update_payload(self, tick_id: int, snapshot: dict) -> None:
        if not isinstance(snapshot, dict):
            return
        self._vec.update_payload(snapshot)
        self._readout.update_payload(snapshot)
        self._series.update_payload(snapshot)


class _NodesView(_Timed):
    """The look-ahead each node's own curve gives, nodes ordered by how many windows they hold."""

    def __init__(self, parent: QWidget | None = None):
        super().__init__(ms=250, parent=parent)
        layout = QVBoxLayout(self)
        layout.setContentsMargins(2, 2, 2, 2)
        self._plot = pg.PlotWidget(title="—")
        self._plot.setBackground("k")
        self._plot.showGrid(y=True, alpha=0.2)
        self._plot.setLabel("left", "look-ahead, ticks")
        self._plot.setLabel("bottom", "nodes of the second EPM, most windows first")
        self._plot.setYRange(0, 66)
        self._all = pg.ScatterPlotItem(symbol="o", size=6, brush=pg.mkBrush(*_GREY), pen=None)
        self._quiet = pg.ScatterPlotItem(symbol="o", size=8, brush=pg.mkBrush(*_YELLOW), pen=None)
        self._here = pg.ScatterPlotItem(symbol="o", size=15, brush=None, pen=pg.mkPen(255, 255, 255, width=2))
        self._use = pg.InfiniteLine(pos=0, angle=0, pen=pg.mkPen(*_GREEN, width=2))
        for it in (self._use, self._all, self._quiet, self._here):
            self._plot.addItem(it)
        layout.addWidget(self._plot, 1)
        key = QLabel("yellow: from the node's windows with no spike of the pole rule's surprise · grey: from all its windows · "
                     "ring: the node the brain is in · green line: the look-ahead the brain is using · nodes with too few windows are left out")
        key.setStyleSheet("color:#999; font-size:11px;")
        key.setWordWrap(True)
        layout.addWidget(key)

    def _flush(self, s: dict) -> None:
        ids = np.asarray(s.get("node_ids") or [], dtype=int)
        n = np.asarray(s.get("node_windows") or [], dtype=float)
        k = np.asarray(s.get("node_lookahead") or [], dtype=float)
        ka = np.asarray(s.get("node_lookahead_all") or [], dtype=float)
        if len(ids) == 0 or not (len(n) == len(k) == len(ka) == len(ids)):
            return
        order = np.argsort(-n)
        x = np.arange(len(ids))
        kq, kall = k[order], ka[order]
        self._quiet.setData(x=x[kq > 0], y=kq[kq > 0])
        self._all.setData(x=x[kall > 0], y=kall[kall > 0])
        self._use.setPos(num(s, "lookahead_in_use"))
        w = int(num(s, "winner", -1))
        at = np.where(ids[order] == w)[0]
        if len(at) and kq[at[0]] > 0:
            self._here.setData(x=[float(at[0])], y=[float(kq[at[0]])])
        else:
            self._here.setData(x=[], y=[])
        self._plot.setTitle(f"the look-ahead each node's own forecast error gives, at {num(s, 'level_deg'):.0f} deg · {len(ids)} nodes, {int((kq > 0).sum())} with enough windows")


class _CurveView(_Timed):
    def __init__(self, parent: QWidget | None = None):
        super().__init__(ms=250, parent=parent)
        layout = QVBoxLayout(self)
        layout.setContentsMargins(2, 2, 2, 2)
        self._plot = pg.PlotWidget(title="the forecast error of the node the brain is in")
        self._plot.setBackground("k")
        self._plot.showGrid(x=True, y=True, alpha=0.2)
        self._plot.setLabel("bottom", "seconds ahead")
        self._plot.setLabel("left", "forecast error, deg rms")
        self._plot.getAxis("bottom").enableAutoSIPrefix(False)
        self._plot.setYRange(0, 45, padding=0)
        self._all = self._plot.plot([], [], pen=pg.mkPen(*_GREY, width=2))
        self._quiet = self._plot.plot([], [], pen=pg.mkPen(*_YELLOW, width=2))
        self._level = pg.InfiniteLine(pos=17, angle=0, pen=pg.mkPen(*_RED, width=1, style=Qt.PenStyle.DashLine))
        self._plot.addItem(self._level)
        layout.addWidget(self._plot, 1)

    def _flush(self, s: dict) -> None:
        dt = num(s, "tick_dt", 0.02)
        c = np.asarray(s.get("winner_curve_deg") or [], dtype=float)
        ca = np.asarray(s.get("winner_curve_all_deg") or [], dtype=float)
        self._quiet.setData(dt * np.arange(1, len(c) + 1), c)
        self._all.setData(dt * np.arange(1, len(ca) + 1), ca)
        self._level.setPos(num(s, "level_deg", 17.0))
        if len(ca):
            self._plot.setXRange(0, dt * len(ca), padding=0)
        self._plot.setTitle(f"node {int(num(s, 'winner', -1))}: its forecast error (yellow: spike-free windows, grey: all) · the level (red)")


def _reach_rows(s: dict):
    def k(key: str) -> str:
        v = int(num(s, key))
        return f"{v} ticks" if v > 0 else "too few windows"
    return [
        ("the brain is using", f"{int(num(s, 'lookahead_in_use'))} ticks"),
        ("this node would give", k("lookahead_here")),
        ("  from all its windows", k("lookahead_here_all")),
        ("every node pooled", k("lookahead_pooled")),
        ("  from all windows", k("lookahead_pooled_all")),
        ("windows holding a spike", f"{num(s, 'windows_with_spike_pct'):.1f} %"),
        ("node now", f"{int(num(s, 'winner', -1))}"),
        ("nodes seen", f"{int(num(s, 'nodes'))}  ({int(num(s, 'nodes_with_lookahead'))} with enough windows)"),
        ("windows filed", f"{int(num(s, 'windows_filed'))}"),
        ("level", f"{num(s, 'level_deg'):.0f} deg rms"),
    ]


class PendulumCartReachByNodeInspector(QWidget):
    def __init__(self, module_id: str, module_type: str, parent: QWidget | None = None):
        super().__init__(parent)
        outer = QVBoxLayout(self)
        outer.setContentsMargins(4, 4, 4, 4)
        header = QLabel(f"{module_id}  ({module_type})")
        header.setStyleSheet("color:#ddd; font-weight:bold;")
        outer.addWidget(header)
        self._nodes = _NodesView()
        self._curve = _CurveView()
        self._readout = KVReadout(_reach_rows)
        self._series = MultiSeriesPlot(
            [
                Series("lookahead_in_use", "the brain is using", _GREEN, width=2.0),
                Series("lookahead_here", "this node would give", _YELLOW, width=1.5),
                Series("lookahead_pooled", "every node pooled, spike-free", _BLUE, width=1.5),
                Series("lookahead_pooled_all", "every node pooled, all windows", _GREY, width=1.5),
            ],
            title="Look-ahead over time: in use, and what the instrument would give",
            y_label="ticks",
        )
        top = QSplitter(Qt.Orientation.Horizontal)
        top.addWidget(self._nodes)
        top.addWidget(self._readout)
        top.setSizes([800, 360])
        bottom = QSplitter(Qt.Orientation.Horizontal)
        bottom.addWidget(self._curve)
        bottom.addWidget(self._series)
        bottom.setSizes([520, 640])
        v = QSplitter(Qt.Orientation.Vertical)
        v.addWidget(top)
        v.addWidget(bottom)
        v.setSizes([460, 440])
        outer.addWidget(v, 1)

    def update_payload(self, tick_id: int, snapshot: dict) -> None:
        if not isinstance(snapshot, dict):
            return
        self._nodes.update_payload(snapshot)
        self._curve.update_payload(snapshot)
        self._readout.update_payload(snapshot)
        self._series.update_payload(snapshot)
