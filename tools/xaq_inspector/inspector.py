"""Main window: module list on the left, focused inspector on the right.

Architecture:
  - ControlClient owns the TCP request/reply socket (low-rate verbs).
  - DiagSubscriber owns the ZMQ SUB socket (high-rate streaming).
  - One subscription per module currently being inspected; clicking a
    different module unsubscribes the old one and creates a new one.
  - Diag callbacks fire on the SUB thread; we marshal them to the GUI
    thread via a Qt signal so widget updates run on the main thread.

Connection failures are surfaced as status-bar errors but never crash
the app — the inspector is a viewer, not a controller, so it should
degrade gracefully when the brain process isn't around.
"""
from __future__ import annotations

import argparse
import sys
import threading
from typing import Optional

from PyQt6.QtCore import Qt, pyqtSignal, QObject, QSettings, QTimer
from PyQt6.QtGui import QAction, QGuiApplication
from PyQt6.QtWidgets import (
    QApplication, QMainWindow, QListWidget, QListWidgetItem, QSplitter,
    QStackedWidget, QStatusBar, QVBoxLayout, QWidget, QLabel,
    QPushButton, QHBoxLayout, QSpinBox, QMessageBox, QLineEdit, QComboBox,
)

from .transport import ControlClient, DiagSubscriber, DiagPayload


_DEFAULT_HOST = "127.0.0.1"


def parse_endpoint(text: str, default_host: str, default_port: int) -> tuple[str, int]:
    """Accept "host", "host:port", or "" — the field is a convenience, not a form.

    A field is never allowed to fail: an unparseable port falls back to the default
    rather than raising, because the cost of a typo should be connecting to the wrong
    port and seeing it in the status bar, not a dialog in the middle of debugging.
    """
    text = (text or "").strip()
    if not text:
        return default_host, default_port
    if ":" in text:
        host, _, port_s = text.rpartition(":")
        host = host.strip() or default_host
        try:
            return host, int(port_s)
        except ValueError:
            return host, default_port
    return text, default_port
from .widgets import widget_for, wrap_with_description


# ---------------------------------------------------------------------------
# Bridge: SUB-thread → GUI-thread
# ---------------------------------------------------------------------------
# Qt signals are thread-safe across the moc dispatch boundary; we use this
# as the sole hand-off point between DiagSubscriber's worker thread and
# the inspector window.

class PayloadBridge(QObject):
    payload = pyqtSignal(object)  # DiagPayload
    connected = pyqtSignal(int, object, object)  # attempt number, list_modules reply or None, error or None


class InspectorWindow(QMainWindow):
    def __init__(self, control_host: str, control_port: int,
                 diag_host: str, diag_port: int):
        super().__init__()
        self.setWindowTitle("xaq inspector")
        # Size against the AVAILABLE screen, not a hardcoded 1280x800.  Qt sizes in
        # LOGICAL pixels, so on a 1920x1080 display at 150% desktop scaling the whole
        # logical desktop is only 1280x720 — the old fixed size asked for exactly the
        # full logical width, which put the window's right edge on the screen boundary
        # where it cannot be grabbed.  The window then resized vertically but not
        # horizontally, which is precisely the reported symptom.
        scr = QGuiApplication.primaryScreen()
        if scr is not None:
            av = scr.availableGeometry()
            w = max(640, min(1280, int(av.width() * 0.88)))
            h = max(480, min(800, int(av.height() * 0.88)))
            self.resize(w, h)
            self.move(av.left() + (av.width() - w) // 2,
                      av.top() + (av.height() - h) // 2)
        else:
            self.resize(1280, 800)
        # Never let content pin the window wide: it must always be shrinkable.
        self.setMinimumSize(560, 400)

        # QoL: the last endpoints are remembered, so the common case is launching with
        # no arguments at all.  An explicit CLI flag still wins for this run and is then
        # saved, which keeps scripted launches authoritative without stranding the value.
        self._settings = QSettings("xaq", "xaq_inspector")
        if control_host == _DEFAULT_HOST:
            control_host = str(self._settings.value("control_host", control_host))
            control_port = int(self._settings.value("control_port", control_port))
        if diag_host == _DEFAULT_HOST:
            diag_host = str(self._settings.value("diag_host", diag_host))
            diag_port = int(self._settings.value("diag_port", diag_port))

        self.control = ControlClient(control_host, control_port)
        self.diag    = DiagSubscriber(diag_host, diag_port)

        # state
        self._modules: list[dict] = []
        self._current_sub_id: Optional[int] = None
        self._current_topic_prefix: Optional[str] = None
        self._current_module_id: Optional[str] = None
        self._current_widget = None  # the live widget in the right pane

        self._bridge = PayloadBridge()
        self._bridge.payload.connect(self._on_payload_main_thread)
        self._bridge.connected.connect(self._on_connect_result)
        self._connect_attempt = 0
        self._connecting = False

        self._build_ui()
        self._wire_diag()
        self._refresh_modules()

    # ----- UI construction -----

    def _build_ui(self) -> None:
        split = QSplitter()
        split.setOrientation(Qt.Orientation.Horizontal)

        # Left: module list + controls
        left = QWidget()
        left_layout = QVBoxLayout(left)
        left_layout.setContentsMargins(6, 6, 6, 6)

        header = QLabel("Modules")
        header.setStyleSheet("color:#fff; font-weight:bold; font-size: 13px;")
        left_layout.addWidget(header)
        self._modules_header = header

        self._list = QListWidget()
        self._list.itemActivated.connect(self._on_module_activated)
        self._list.itemClicked.connect(self._on_module_activated)
        left_layout.addWidget(self._list, 1)

        # Where the brain is.  Two fields rather than one because control and diag can
        # legitimately differ (an ssh tunnel forwarding only one, say), and each accepts
        # "host" or "host:port" so the ports stay overridable without four widgets.
        for label, attr, host, port in (
            ("control", "_ctl_edit", self.control.host, self.control.port),
            ("diag",    "_diag_edit", self.diag.host,   self.diag.port),
        ):
            row = QHBoxLayout()
            lab = QLabel(label)
            lab.setMinimumWidth(46)
            row.addWidget(lab)
            edit = QLineEdit(f"{host}:{port}")
            edit.setPlaceholderText("host or host:port")
            edit.returnPressed.connect(self._refresh_modules)   # Enter = connect
            row.addWidget(edit, 1)
            setattr(self, attr, edit)
            left_layout.addLayout(row)

        # Which brain (2026-10-02).  The duck's MuJoCo host runs up to three brains, each serving its own pair of
        # ports from the base (OGMA_INSPECTOR_PORT, default 7400): the walker / intent brain at +0, the head brain at +2,
        # the stop's stand brain at +4 (diag = control + 1).  Picking one re-points both fields and reconnects.
        brain_row = QHBoxLayout()
        lab = QLabel("brain")
        lab.setMinimumWidth(46)
        brain_row.addWidget(lab)
        self._brain = QComboBox()
        for name, off in (("intent / walker  (+0)", 0), ("head  (+2)", 2), ("stand  (+4)", 4)):
            self._brain.addItem(name, off)
        self._brain.setToolTip("the duck host's brains: control port = base + offset, diag = control + 1")
        # a remembered endpoint at 7402 / 7404 reopens on that brain; any other port is the base itself
        off = int(self.control.port) - 7400
        self._brain_offset = off if off in (0, 2, 4) else 0
        self._brain.setCurrentIndex({0: 0, 2: 1, 4: 2}[self._brain_offset])
        self._brain.activated.connect(self._on_brain_picked)
        brain_row.addWidget(self._brain, 1)
        left_layout.addLayout(brain_row)

        # Subscribe rate selector
        rate_row = QHBoxLayout()
        rate_row.addWidget(QLabel("hz:"))
        self._hz = QSpinBox()
        self._hz.setRange(1, 60)
        self._hz.setValue(30)
        rate_row.addWidget(self._hz)
        rate_row.addStretch(1)
        refresh_btn = QPushButton("Connect / Refresh")
        refresh_btn.setToolTip("Apply the host fields and re-list the brain's modules")
        refresh_btn.clicked.connect(self._refresh_modules)
        self._refresh_btn = refresh_btn
        # The brain builder (or the Godot panel) can add and remove modules
        # while this window is open: poll the host's graph version and
        # re-list on change, keeping the current subscription when its
        # module survived.
        self._graph_version = None
        self._version_timer = QTimer(self)
        self._version_timer.setInterval(2000)
        self._version_timer.timeout.connect(self._sync_list_if_changed)
        self._version_timer.start()
        rate_row.addWidget(refresh_btn)
        left_layout.addLayout(rate_row)

        split.addWidget(left)

        # Right: stacked widget with one card per inspected module
        self._right = QStackedWidget()
        self._placeholder = QLabel(
            "Click a module to subscribe to its live diag stream."
        )
        self._placeholder.setAlignment(Qt.AlignmentFlag.AlignCenter)
        self._placeholder.setStyleSheet("color:#888; font-size: 14px;")
        self._right.addWidget(self._placeholder)
        split.addWidget(self._right)

        split.setSizes([max(180, self.width() // 5), self.width() - max(180, self.width() // 5)])
        self.setCentralWidget(split)

        self.setStatusBar(QStatusBar())
        self._set_status("idle")

        # Window-level dark styling (per-widget overrides in the cards).
        self.setStyleSheet("""
            QMainWindow { background: #1a1c20; }
            QListWidget { background: #181a1d; color: #ddd; border: 1px solid #2a2d33; }
            QListWidget::item:selected { background: #2a4060; }
            QLabel { color: #ddd; }
            QSpinBox { background: #222; color: #ddd; border: 1px solid #444; }
            QPushButton { background: #2a4060; color: #fff; padding: 4px 12px;
                          border: 1px solid #345; border-radius: 3px; }
            QPushButton:hover { background: #345070; }
        """)

        quit_action = QAction("Quit", self)
        quit_action.setShortcut("Ctrl+Q")
        quit_action.triggered.connect(self.close)
        self.addAction(quit_action)

    def _wire_diag(self) -> None:
        # Bridge from worker thread → GUI signal.
        self.diag.start(lambda p: self._bridge.payload.emit(p))

    # ----- module list / subscription -----

    def _on_brain_picked(self, _index: int) -> None:
        """Re-point both fields at the picked brain's ports (keeping the host and the base) and reconnect."""
        c_host, c_port = parse_endpoint(self._ctl_edit.text(), _DEFAULT_HOST, 7400)
        d_host, _ = parse_endpoint(self._diag_edit.text(), _DEFAULT_HOST, 7401)
        old_off = getattr(self, "_brain_offset", 0)
        base = c_port - old_off
        off = int(self._brain.currentData() or 0)
        self._brain_offset = off
        self._ctl_edit.setText(f"{c_host}:{base + off}")
        self._diag_edit.setText(f"{d_host}:{base + off + 1}")
        self._refresh_modules()

    def _refresh_modules(self) -> None:
        # Force a fresh control-socket connection on every refresh.
        # When Godot relaunches, the prior TCP socket is dead but
        # ControlClient.connect() is idempotent — we'd reuse the stale
        # socket and the next call() would fail.  reconnect() drops
        # any existing socket and opens a new one, so the user can
        # leave the inspector window open across Godot restarts and
        # just hit Refresh.
        # Apply whatever is in the host fields first, so Refresh doubles as Connect:
        # one button, and changing a field then hitting it does the obvious thing.
        c_host, c_port = parse_endpoint(self._ctl_edit.text(), _DEFAULT_HOST, 7400)
        d_host, d_port = parse_endpoint(self._diag_edit.text(), _DEFAULT_HOST, 7401)
        self.control.set_endpoint(c_host, c_port)
        self.diag.set_endpoint(d_host, d_port)
        self._settings.setValue("control_host", c_host)
        self._settings.setValue("control_port", c_port)
        self._settings.setValue("diag_host", d_host)
        self._settings.setValue("diag_port", d_port)
        # Connect may have re-pointed us at a DIFFERENT brain, whose graph version is
        # unrelated to the one we were tracking.  Drop the baseline so the next poll
        # re-establishes it silently instead of reporting a live edit that never
        # happened — and overwriting the endpoint the operator just asked to see.
        self._graph_version = None
        # Dial on a worker thread.  A host that is down (the robot switched off, the last
        # endpoint remembered from another day) takes seconds to fail, and the window must
        # stay usable meanwhile: the fields remain editable and the status line reports it.
        if self._connecting:
            return
        self._connecting = True
        self._connect_attempt += 1
        attempt = self._connect_attempt
        self._refresh_btn.setEnabled(False)
        self._set_status(f"connecting to {c_host}:{c_port} …")
        self._endpoints = (c_host, c_port, d_host, d_port)

        def dial() -> None:
            try:
                self.control.reconnect()
                resp = self.control.call("list_modules")
                self._bridge.connected.emit(attempt, resp, None)
            except Exception as e:
                self._bridge.connected.emit(attempt, None, e)

        threading.Thread(target=dial, name="InspectorConnect", daemon=True).start()

    def _on_connect_result(self, attempt: int, resp, error) -> None:
        if attempt != self._connect_attempt:
            return
        self._connecting = False
        self._refresh_btn.setEnabled(True)
        c_host, c_port, d_host, d_port = self._endpoints
        if error is not None:
            self.control.close()
            self._set_status(f"not connected — {c_host}:{c_port} did not answer ({error}). "
                             "Edit the fields and press Connect.")
            return
        if resp.get("status") != "ok":
            self._set_status(f"list_modules: {resp}")
            return
        # Tear down any prior subscription state — sub_id from the
        # previous Godot instance is meaningless to the new one, and
        # the active widget is showing stale data.  User re-clicks a
        # module to subscribe in the new instance.
        prior_module_id = self._current_module_id
        self._current_sub_id = None
        self._current_topic_prefix = None
        self._current_module_id = None
        if self._current_widget is not None:
            self._right.removeWidget(self._current_widget)
            self._current_widget.deleteLater()
            self._current_widget = None
            self._right.setCurrentWidget(self._placeholder)
        self._modules = list(resp.get("modules", []))
        brain = resp.get("brain")
        self._modules_header.setText(f"Modules — {brain} brain" if brain else "Modules")
        self._list.clear()
        for m in self._modules:
            item = QListWidgetItem(f"{m.get('id')}   ({m.get('type')})")
            item.setData(Qt.ItemDataRole.UserRole, m)
            self._list.addItem(item)
            # Auto-restore selection if the same module id exists in
            # the new instance (typical re-launch case: same config).
            if prior_module_id is not None and m.get("id") == prior_module_id:
                self._list.setCurrentItem(item)
        self._set_status(f"{len(self._modules)} modules — control {c_host}:{c_port}, diag {d_host}:{d_port}")

    def _sync_list_if_changed(self) -> None:
        """Re-list the modules when the host's graph version moved (a live
        edit from the brain builder).  Hosts without the verb answer with
        an error and are left alone."""
        if not self.control.connected:
            return
        try:
            resp = self.control.call("graph_version")
        except Exception as e:
            self._set_status(f"connection lost ({e}) — press Connect to retry")
            return
        if resp.get("status") != "ok":
            return
        version = resp.get("graph_version")
        if version == self._graph_version:
            return
        first = self._graph_version is None
        self._graph_version = version
        if first:
            return
        try:
            listing = self.control.call("list_modules")
        except Exception as e:
            self._set_status(f"control error: {e}")
            return
        if listing.get("status") != "ok":
            return
        modules = list(listing.get("modules", []))
        ids = {m.get("id") for m in modules}
        self._modules = modules
        self._list.clear()
        current_item = None
        for m in modules:
            item = QListWidgetItem(f"{m.get('id')}   ({m.get('type')})")
            item.setData(Qt.ItemDataRole.UserRole, m)
            self._list.addItem(item)
            if m.get("id") == self._current_module_id:
                current_item = item
        if self._current_module_id is not None and self._current_module_id not in ids:
            # The module we were watching was removed on the host.
            self._current_sub_id = None
            self._current_topic_prefix = None
            self._current_module_id = None
            if self._current_widget is not None:
                self._right.removeWidget(self._current_widget)
                self._current_widget.deleteLater()
                self._current_widget = None
                self._right.setCurrentWidget(self._placeholder)
            self._set_status(f"{len(modules)} modules (graph v{version}; the watched module was removed)")
            return
        if current_item is not None:
            self._list.blockSignals(True)
            self._list.setCurrentItem(current_item)
            self._list.blockSignals(False)
        self._set_status(f"{len(modules)} modules (graph v{version})")

    def _on_module_activated(self, item: QListWidgetItem) -> None:
        m = item.data(Qt.ItemDataRole.UserRole) or {}
        module_id   = str(m.get("id", ""))
        module_type = str(m.get("type", ""))
        if not module_id:
            return
        self._switch_to(module_id, module_type)

    def _switch_to(self, module_id: str, module_type: str) -> None:
        # Tear down prior subscription.
        if self._current_sub_id is not None:
            try:
                self.control.call("unsubscribe", sub_id=self._current_sub_id)
            except Exception:
                pass
            if self._current_topic_prefix is not None:
                self.diag.remove_prefix(self._current_topic_prefix)
        # Detach prior widget.
        if self._current_widget is not None:
            self._right.removeWidget(self._current_widget)
            self._current_widget.deleteLater()
            self._current_widget = None

        # Subscribe new.
        try:
            resp = self.control.call(
                "module_subscribe_diag",
                id=module_id,
                topic="",
                hz=int(self._hz.value()),
            )
        except Exception as e:
            self._set_status(f"subscribe error: {e}")
            return
        if resp.get("status") != "ok":
            self._set_status(f"subscribe: {resp}")
            return
        sub_id = int(resp.get("sub_id", -1))
        topic_prefix = str(resp.get("topic_prefix", ""))
        self._current_sub_id = sub_id
        self._current_topic_prefix = topic_prefix
        self._current_module_id = module_id
        self.diag.add_prefix(topic_prefix)

        widget_cls = widget_for(module_type)
        inner = widget_cls(module_id, module_type, parent=self)
        # Decorate every module widget with its educational description panel
        # (layman summary + exact formulas). The card forwards update_payload.
        self._current_widget = wrap_with_description(inner, module_type, parent=self)
        self._right.addWidget(self._current_widget)
        self._right.setCurrentWidget(self._current_widget)
        self._set_status(
            f"subscribed sub_id={sub_id}  prefix={topic_prefix}  hz={self._hz.value()}"
        )

    def _on_payload_main_thread(self, p: DiagPayload) -> None:
        if self._current_widget is None:
            return
        if p.module_id != self._current_module_id:
            return
        if hasattr(self._current_widget, "update_payload"):
            self._current_widget.update_payload(p.tick_id, p.snapshot)

    # ----- shutdown -----

    def closeEvent(self, e):
        try:
            if self._current_sub_id is not None:
                self.control.call("unsubscribe", sub_id=self._current_sub_id)
        except Exception:
            pass
        self.diag.stop()
        self.control.close()
        super().closeEvent(e)

    def _set_status(self, msg: str) -> None:
        self.statusBar().showMessage(msg)


def main() -> None:
    p = argparse.ArgumentParser(description="xaq inspector sidecar")
    p.add_argument("--control-host", default=_DEFAULT_HOST)
    p.add_argument("--control-port", type=int, default=7400)
    p.add_argument("--diag-host",    default=_DEFAULT_HOST)
    p.add_argument("--diag-port",    type=int, default=7401)
    args = p.parse_args()

    app = QApplication(sys.argv)
    win = InspectorWindow(
        control_host=args.control_host, control_port=args.control_port,
        diag_host=args.diag_host,       diag_port=args.diag_port,
    )
    win.show()
    sys.exit(app.exec())


if __name__ == "__main__":
    main()
