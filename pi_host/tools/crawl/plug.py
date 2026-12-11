"""The smart plug on the bench supply's mains (2026-12-05): on, off, state and a dead-man, over its LOCAL web interface only.

The plug cuts the whole robot, the Pi included: the HAT holds every servo while it is powered and has no slack state, so
switching the mains is the only way to make a jammed leg let go (run e10, 2026-12-02: a frozen end held a jammed rear-right
hip2 at ~2.9 A until the operator came back, and burned the servo out).  crawl/power.py decides when; this file only talks
to the plug.

Pure standard library (urllib), so the Pi's system python3 can import it too.  No cloud account and no vendor cloud API:
every request goes to the plug's own address on the LAN.

    kind "shelly2"   Shelly Gen2/Gen3/Gen4 (Plus Plug S, Plug S Gen3, ...): /rpc/Switch.GetStatus, /rpc/Switch.Set.
                     The dead-man is Switch.Set's toggle_after; apower (W) is the plug's own meter.
    kind "shelly1"   Shelly Gen1 (Plug S, Plug): /relay/0, /relay/0?turn=on&timer=N, /meter/0.
    kind "fake"      in memory, for the tests and for a dry run of the watcher (FakePlug).

The dead-man re-arm turns the plug ON with a timer, and a re-arm that met a plug somebody else had switched off would
power the robot back up.  So arm_deadman() is guarded here, where no caller can forget it: Gen2 reports `was_on` and a
plug that was off is switched straight back off; Gen1 reports nothing, so its state is read first and an off plug is left
alone (a few-ms window remains on Gen1).
"""
from __future__ import annotations

import json
import time
import urllib.error
import urllib.parse
import urllib.request
from typing import Callable, Optional


class PlugError(RuntimeError):
    """The plug did not answer, or answered something unexpected."""


class Plug:
    kind = "?"
    supports_deadman = False
    has_meter = False

    def state(self) -> dict:
        """-> {"on": bool, "power_w": float | None, "timer_s": float | None (seconds left on a dead-man timer)}"""
        raise NotImplementedError

    def on(self) -> dict:
        """Switch on with no timer (clears a dead-man)."""
        raise NotImplementedError

    def off(self) -> dict:
        raise NotImplementedError

    def arm_deadman(self, seconds: float) -> bool:
        """(Re)start the plug's own off timer, ONLY if the plug is on.  -> whether it was on.  False means the plug was found
        off and has been left (or put back) off: the caller must treat it as an off it did not order."""
        return self.state()["on"]

    def disarm_deadman(self) -> bool:
        """Clear the timer, leaving an on plug on and an off plug off.  -> whether it was on."""
        return self.state()["on"]

    def describe(self) -> str:
        return self.kind


class _Http(Plug):
    def __init__(self, host: str, timeout_s: float = 3.0, user: Optional[str] = None, password: Optional[str] = None,
                 opener=None):
        if not host or "/" in host:
            raise ValueError("plug host: a LAN address or name, e.g. 10.0.0.42 (no scheme, no path)")
        self.host, self.timeout_s = host, float(timeout_s)
        self.base = f"http://{host}"
        if opener is not None:
            self._open = opener
        else:
            handlers = []
            if password:
                pm = urllib.request.HTTPPasswordMgrWithDefaultRealm()
                pm.add_password(None, self.base, user or "admin", password)
                handlers += [urllib.request.HTTPDigestAuthHandler(pm), urllib.request.HTTPBasicAuthHandler(pm)]
            self._open = urllib.request.build_opener(*handlers).open

    def _get(self, path: str, **query) -> dict:
        q = urllib.parse.urlencode({k: v for k, v in query.items() if v is not None})
        url = f"{self.base}{path}" + (f"?{q}" if q else "")
        try:
            with self._open(url, timeout=self.timeout_s) as r:
                body = r.read()
        except (urllib.error.URLError, OSError, ValueError) as e:
            raise PlugError(f"{self.kind} {self.host}{path}: {e}") from None
        try:
            d = json.loads(body)
        except ValueError:
            raise PlugError(f"{self.kind} {self.host}{path}: not JSON: {body[:120]!r}") from None
        if not isinstance(d, dict):
            raise PlugError(f"{self.kind} {self.host}{path}: unexpected reply {d!r}")
        return d

    def describe(self) -> str:
        return f"{self.kind} at {self.host}"


class ShellyGen2(_Http):
    kind = "shelly2"
    supports_deadman = True

    def __init__(self, host: str, switch_id: int = 0, **kw):
        super().__init__(host, **kw)
        self.id = int(switch_id)
        self.has_meter = True        # the Plus Plug S and its successors meter; a plug without one reports no apower

    @staticmethod
    def _b(v: bool) -> str:
        return "true" if v else "false"

    def state(self) -> dict:
        d = self._get("/rpc/Switch.GetStatus", id=self.id)
        if "output" not in d:
            raise PlugError(f"shelly2 {self.host}: Switch.GetStatus has no 'output': {d}")
        left = None
        if d.get("timer_started_at") is not None and d.get("timer_duration") is not None:
            left = max(0.0, float(d["timer_started_at"]) + float(d["timer_duration"]) - time.time())
        pw = d.get("apower")
        return {"on": bool(d["output"]), "power_w": float(pw) if isinstance(pw, (int, float)) else None, "timer_s": left}

    def _set(self, on: bool, toggle_after: Optional[float] = None) -> dict:
        return self._get("/rpc/Switch.Set", id=self.id, on=self._b(on),
                         toggle_after=None if toggle_after is None else round(float(toggle_after), 1))

    def on(self) -> dict:
        return self._set(True)

    def off(self) -> dict:
        return self._set(False)

    def arm_deadman(self, seconds: float) -> bool:
        r = self._set(True, toggle_after=seconds)
        if r.get("was_on") is False:
            self._set(False)          # it was off: this re-arm switched it on -- put it straight back
            return False
        return True

    def disarm_deadman(self) -> bool:
        r = self._set(True)
        if r.get("was_on") is False:
            self._set(False)
            return False
        return True


class ShellyGen1(_Http):
    kind = "shelly1"
    supports_deadman = True

    def __init__(self, host: str, relay: int = 0, meter: bool = True, **kw):
        super().__init__(host, **kw)
        self.relay = int(relay)
        self.has_meter = bool(meter)

    def state(self) -> dict:
        d = self._get(f"/relay/{self.relay}")
        if "ison" not in d:
            raise PlugError(f"shelly1 {self.host}: /relay/{self.relay} has no 'ison': {d}")
        pw = None
        if self.has_meter:
            try:
                pw = self._get(f"/meter/{self.relay}").get("power")
            except PlugError:
                pw = None
        left = d.get("timer_remaining") if d.get("has_timer") else None
        return {"on": bool(d["ison"]), "power_w": float(pw) if isinstance(pw, (int, float)) else None,
                "timer_s": float(left) if isinstance(left, (int, float)) else None}

    def on(self) -> dict:
        return self._get(f"/relay/{self.relay}", turn="on")

    def off(self) -> dict:
        return self._get(f"/relay/{self.relay}", turn="off")

    def arm_deadman(self, seconds: float) -> bool:
        if not self.state()["on"]:
            return False
        self._get(f"/relay/{self.relay}", turn="on", timer=int(round(seconds)))
        return True

    def disarm_deadman(self) -> bool:
        if not self.state()["on"]:
            return False
        self._get(f"/relay/{self.relay}", turn="on")
        return True


class FakePlug(Plug):
    """In memory.  `clock` drives the dead-man timer; `fail` makes every call raise (a plug off the Wi-Fi)."""
    kind = "fake"
    supports_deadman = True
    has_meter = True

    def __init__(self, on: bool = True, power_w: Optional[float] = 3.0, clock: Callable[[], float] = time.monotonic,
                 deadman: bool = True):
        self.is_on, self.power_w, self.clock = on, power_w, clock
        self.supports_deadman = deadman
        self.timer_until: Optional[float] = None
        self.fail = False
        self.calls: list = []

    def _tick(self) -> None:
        if self.timer_until is not None and self.clock() >= self.timer_until:
            self.is_on, self.timer_until = not self.is_on, None
            self.calls.append(("timer_fired",))

    def _check(self, what: str) -> None:
        if self.fail:
            self.calls.append((what, "FAILED"))
            raise PlugError(f"fake plug: {what} failed")

    def state(self) -> dict:
        self._check("state")
        self._tick()
        left = None if self.timer_until is None else max(0.0, self.timer_until - self.clock())
        return {"on": self.is_on, "power_w": self.power_w if self.is_on else 0.0, "timer_s": left}

    def on(self) -> dict:
        self._check("on")
        self._tick()
        was, self.is_on, self.timer_until = self.is_on, True, None
        self.calls.append(("on",))
        return {"was_on": was}

    def off(self) -> dict:
        self._check("off")
        self._tick()
        was, self.is_on, self.timer_until = self.is_on, False, None
        self.calls.append(("off",))
        return {"was_on": was}

    def arm_deadman(self, seconds: float) -> bool:
        self._check("arm_deadman")
        self._tick()
        if not self.is_on:
            self.calls.append(("arm_deadman", seconds, "found off"))
            return False
        self.timer_until = self.clock() + float(seconds)
        self.calls.append(("arm_deadman", seconds))
        return True

    def disarm_deadman(self) -> bool:
        self._check("disarm_deadman")
        self._tick()
        self.timer_until = None
        self.calls.append(("disarm_deadman",))
        return self.is_on


def make_plug(cfg: dict, clock: Callable[[], float] = time.monotonic) -> Plug:
    """From the power config's "plug" object: {"kind": "shelly2", "host": "10.0.0.42", "id": 0, "timeout_s": 3,
    "user": ..., "password": ...}."""
    if not isinstance(cfg, dict):
        raise ValueError("plug: an object with at least 'kind'")
    kind = cfg.get("kind")
    auth = {"timeout_s": cfg.get("timeout_s", 3.0), "user": cfg.get("user"), "password": cfg.get("password")}
    if kind == "shelly2":
        return ShellyGen2(cfg.get("host", ""), switch_id=cfg.get("id", 0), **auth)
    if kind == "shelly1":
        return ShellyGen1(cfg.get("host", ""), relay=cfg.get("id", 0), meter=cfg.get("meter", True), **auth)
    if kind == "fake":
        return FakePlug(on=cfg.get("on", True), power_w=cfg.get("power_w", 3.0), clock=clock)
    raise ValueError(f"plug kind {kind!r}: shelly2, shelly1 or fake")
