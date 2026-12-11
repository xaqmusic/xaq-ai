"""BeliefFilter dashboard — a belief over an EPM's nodes, corrected by each observation (2026-12-11)

A BeliefFilter keeps a probability for every node of one EPM.  Each tick it PREDICTS (the belief is pushed through the
transitions it has counted between nodes) and CORRECTS (each node's probability is multiplied by how well that node's
head explains the new observation).  A head is a Gaussian per node: the mean and spread of the observations seen while
that node won.  The check that the filter states the right amount of doubt is the NIS: the squared error of its
prediction divided by the variance it stated, which reads 1 when the two agree.

snapshot (diag_snapshot): nodes, map_node, map_prob, entropy, surprise, agree_with_epm, nis, nis_ema, nis_mean,
head_nis_mean, map_switches, winner_switches; and with the module's `diag_detail: true`, per node: ids, belief, mu, var,
visits; plus winner, obs, est, dim.

Panels:
  * The belief over the vocabulary.  With a 2-D observation each node is drawn at its head's mean, its area the
    probability, its cross the head's spread; the most probable node, the EPM's own winner, the observation and the
    filter's estimate are marked.  With any other dimension this panel is the bar chart alone.
  * The belief as bars, one per node.
  * NIS, entropy and the top probability over time.
  * Readout.
"""
from __future__ import annotations

import math

import numpy as np
import pyqtgraph as pg
from PyQt6.QtCore import Qt, QTimer
from PyQt6.QtWidgets import QLabel, QSplitter, QVBoxLayout, QWidget

from ._kv_readout import AMBER, GREEN, GREY, Banner, KVReadout, num
from ._multi_series import MultiSeriesPlot, Series

_BLUE = (74, 144, 217)
_YELLOW = (255, 210, 0)
_GREEN = (27, 175, 122)


class _BeliefView(QWidget):
    def __init__(self, parent: QWidget | None = None):
        super().__init__(parent)
        layout = QVBoxLayout(self)
        layout.setContentsMargins(2, 2, 2, 2)
        self._banner = Banner("—")
        layout.addWidget(self._banner)
        split = QSplitter(Qt.Orientation.Vertical)
        self._map = pg.PlotWidget(title="belief over the vocabulary (each node at its head's mean; area = probability)")
        self._map.setBackground("k")
        self._map.setAspectLocked(True)
        self._map.showGrid(x=True, y=True, alpha=0.15)
        self._spread = pg.ErrorBarItem(x=np.zeros(1), y=np.zeros(1), left=0, right=0, top=0, bottom=0, beam=0.0,
                                       pen=pg.mkPen(110, 110, 110))
        self._map.addItem(self._spread)
        self._nodes = pg.ScatterPlotItem(pxMode=True)
        self._map.addItem(self._nodes)
        self._win = pg.ScatterPlotItem(symbol="o", size=26, pen=pg.mkPen(*_GREEN, width=2), brush=None)
        self._top = pg.ScatterPlotItem(symbol="o", size=34, pen=pg.mkPen(*_YELLOW, width=2), brush=None)
        self._obs = pg.ScatterPlotItem(symbol="+", size=16, pen=pg.mkPen(255, 255, 255, width=2))
        self._est = pg.ScatterPlotItem(symbol="x", size=12, pen=pg.mkPen(90, 220, 235, width=2))
        for it in (self._win, self._top, self._obs, self._est):
            self._map.addItem(it)
        split.addWidget(self._map)
        self._bars_plot = pg.PlotWidget(title="belief per node (yellow: most probable; green tick: the EPM's winner)")
        self._bars_plot.setBackground("k")
        self._bars_plot.setYRange(0, 1)
        self._bars_plot.setLabel("bottom", "node (in the order the filter met them)")
        self._bars = pg.BarGraphItem(x=[0], height=[0], width=0.8, brush=pg.mkBrush(*_BLUE))
        self._bars_plot.addItem(self._bars)
        self._win_line = pg.InfiniteLine(angle=90, pen=pg.mkPen(*_GREEN, width=1, style=Qt.PenStyle.DashLine))
        self._bars_plot.addItem(self._win_line)
        split.addWidget(self._bars_plot)
        split.setSizes([420, 180])
        layout.addWidget(split, 1)
        self._legend = QLabel("yellow ring: most probable node · green ring: the EPM's winner · white +: the observation · "
                              "cyan x: the filter's estimate · grey cross: a head's spread (1 sd)")
        self._legend.setStyleSheet("color:#999; font-size:11px;")
        self._legend.setWordWrap(True)
        layout.addWidget(self._legend)
        self._latest = None
        self._dirty = False
        self._timer = QTimer(self)
        self._timer.setInterval(120)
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
        belief = s.get("belief")
        if not isinstance(belief, list):
            self._banner.set("scalars only — set the module's diag_detail: true to draw the belief", GREY)
            return
        b = np.asarray(belief, dtype=float)
        n = len(b)
        ids = s.get("ids") or list(range(n))
        top = int(np.argmax(b)) if n else -1
        winner_id = s.get("winner", -1)
        win = ids.index(winner_id) if winner_id in ids else -1
        agree = top == win and top >= 0
        nis = num(s, "nis_ema")
        self._banner.set(
            f"{n} nodes · most probable p = {b[top]:.2f}" + (" · agrees with the EPM's winner" if agree else " · DIFFERS from the EPM's winner")
            + f" · NIS {nis:.2f}" if n else "no nodes yet", GREEN if agree else AMBER)
        brushes = [pg.mkBrush(*(_YELLOW if i == top else _BLUE)) for i in range(n)]
        self._bars.setOpts(x=np.arange(n), height=b, width=0.8, brushes=brushes)
        self._bars_plot.setXRange(-1, max(n, 1))
        self._win_line.setValue(win if win >= 0 else -5)
        mu = s.get("mu") or []
        if int(num(s, "dim")) != 2 or len(mu) != n or n == 0:
            self._map.setTitle("belief over the vocabulary (drawn only for a 2-D observation)")
            return
        m = np.asarray(mu, dtype=float)
        var = np.asarray(s.get("var") or np.zeros((n, 2)), dtype=float)
        sd = np.sqrt(np.clip(var, 0, None))
        self._spread.setData(x=m[:, 0], y=m[:, 1], left=sd[:, 0], right=sd[:, 0], top=sd[:, 1], bottom=sd[:, 1], beam=0.0)
        sizes = 6.0 + 38.0 * np.sqrt(np.clip(b, 0, 1))                       # area tracks probability
        alpha = (70 + 185 * np.clip(b / max(b.max(), 1e-9), 0, 1)).astype(int)
        self._nodes.setData(x=m[:, 0], y=m[:, 1], size=sizes, pen=pg.mkPen(20, 20, 20),
                            brush=[pg.mkBrush(_BLUE[0], _BLUE[1], _BLUE[2], int(a)) for a in alpha])
        self._top.setData(x=[m[top, 0]], y=[m[top, 1]])
        self._win.setData(x=[m[win, 0]] if win >= 0 else [], y=[m[win, 1]] if win >= 0 else [])
        obs, est = s.get("obs") or [], s.get("est") or []
        self._obs.setData(x=[obs[0]] if len(obs) == 2 else [], y=[obs[1]] if len(obs) == 2 else [])
        self._est.setData(x=[est[0]] if len(est) == 2 else [], y=[est[1]] if len(est) == 2 else [])


def _rows(s: dict):
    nis_mean = num(s, "nis_mean")
    verdict = "consistent" if 0.7 <= nis_mean <= 1.4 else ("too much doubt stated" if nis_mean < 0.7 else "too little doubt stated")
    return [
        ("nodes", f"{int(num(s, 'nodes'))}"),
        ("top node", f"{int(num(s, 'map_node', -1))}   p = {num(s, 'map_prob'):.3f}"),
        ("entropy", f"{num(s, 'entropy'):.3f} nats"),
        ("surprise", f"{num(s, 'surprise'):.3f}"),
        ("NIS now · running", f"{num(s, 'nis'):.2f} · {num(s, 'nis_ema'):.2f}"),
        ("NIS mean", f"{nis_mean:.3f}"),
        ("  reading", verdict),
        ("NIS, heads alone", f"{num(s, 'head_nis_mean'):.3f}"),
        ("agrees with EPM", f"{100 * num(s, 'agree_with_epm'):.1f} %"),
        ("switches", f"belief {int(num(s, 'map_switches'))} · EPM winner {int(num(s, 'winner_switches'))}"),
        ("ticks · corrected", f"{int(num(s, 'ticks'))} · {int(num(s, 'corrected'))}"),
    ]


class BeliefFilterInspector(QWidget):
    def __init__(self, module_id: str, module_type: str, parent: QWidget | None = None):
        super().__init__(parent)
        self.module_id = module_id
        self.module_type = module_type
        outer = QVBoxLayout(self)
        outer.setContentsMargins(4, 4, 4, 4)
        header = QLabel(f"{module_id}  ({module_type})")
        header.setStyleSheet("color:#ddd; font-weight:bold;")
        outer.addWidget(header)
        self._belief = _BeliefView()
        self._readout = KVReadout(_rows)
        self._series = MultiSeriesPlot(
            [
                Series("nis_ema", "NIS, running (1 = consistent)", _YELLOW, width=2.0),
                Series("map_prob", "top probability", _BLUE, width=1.5),
                Series("entropy", "entropy (nats)", (200, 120, 200), width=1.2),
                Series("surprise", "surprise", (224, 85, 85), width=1.0),
            ],
            title="Consistency and sharpness over time",
            y_label="value",
        )
        top = QSplitter(Qt.Orientation.Horizontal)
        top.addWidget(self._belief)
        top.addWidget(self._readout)
        top.setSizes([680, 360])
        v = QSplitter(Qt.Orientation.Vertical)
        v.addWidget(top)
        v.addWidget(self._series)
        v.setSizes([640, 240])
        outer.addWidget(v, 1)

    def update_payload(self, tick_id: int, snapshot: dict) -> None:
        if not isinstance(snapshot, dict):
            return
        self._belief.update_payload(snapshot)
        self._readout.update_payload(snapshot)
        self._series.update_payload(snapshot)
