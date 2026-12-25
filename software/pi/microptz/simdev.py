"""Simulated RP2040 for running the web app on a PC (--sim).

Speaks the same line protocol as the firmware through a pyserial-like object, so the real Link code is
exercised. Motion uses the same trapezoidal profiles as ptz_core.c with a small tracking lag; the
closed loop itself is tested by firmware/test/host_test.c, not here."""
from __future__ import annotations

import math
import queue
import threading
import time

from .link import checksum, split_checksum

DT = 0.005


class _Prof:
    def __init__(self, x=0.0):
        self.x = self.xt = x
        self.v = 0.0
        self.vmax = 30.0
        self.amax = 60.0

    def step(self, dt, velmode, vcmd, lo, hi):
        lim = False
        dist = self.xt - self.x
        if velmode:
            vdes = max(-self.vmax, min(self.vmax, vcmd))
        else:
            if abs(dist) < 1e-4 and abs(self.v) <= self.amax * dt:
                self.x, self.v = self.xt, 0.0
                return True, False
            vdes = math.copysign(min(self.vmax, math.sqrt(2 * self.amax * abs(dist))), dist)
        dv = max(-self.amax * dt, min(self.amax * dt, vdes - self.v))
        self.v += dv
        nx = self.x + self.v * dt
        if not velmode and ((dist > 0 and nx > self.xt) or (dist < 0 and nx < self.xt)):
            nx, self.v = self.xt, 0.0
        if nx < lo or nx > hi:
            nx, self.v, lim = min(hi, max(lo, nx)), 0.0, True
        self.x = nx
        return (not velmode and self.x == self.xt and self.v == 0.0), lim


class SimDevice:
    def __init__(self, pan=0.0, tilt=0.0):
        self.cfg = {"vmax": 30.0, "amax": 60.0, "pmin": -170.0, "pmax": 170.0, "tmin": -20.0, "tmax": 75.0,
                    "hold": 1.0, "sleep_ms": 2000.0}
        self.prof = [_Prof(pan), _Prof(tilt)]
        self.pos = [pan, tilt]                     # "measured" (lags the reference)
        self.mode = "Z"
        self.flags = 0x00
        self.vel = [0.0, 0.0]
        self.vel_age = 0.0
        self.idle = 0.0
        self.stream_hz = 0
        self._last_stream = 0.0
        self._lock = threading.Lock()
        self._out: queue.Queue[bytes] = queue.Queue()
        self._inbuf = b""
        self._closed = False
        threading.Thread(target=self._run, name="sim-device", daemon=True).start()

    # ------------------------------------------------------------------ pyserial-like API
    def write(self, data: bytes):
        self._inbuf += data
        while b"\n" in self._inbuf:
            line, self._inbuf = self._inbuf.split(b"\n", 1)
            with self._lock:
                reply = self._handle(line.decode("ascii", "replace").strip())
            self._send(reply)
        return len(data)

    def readline(self) -> bytes:
        try:
            return self._out.get(timeout=0.1)
        except queue.Empty:
            return b""

    def close(self):
        self._closed = True

    def _send(self, body: str):
        self._out.put(f"{body}*{checksum(body)}\n".encode("ascii"))

    # ------------------------------------------------------------------ device behaviour
    @property
    def pan(self):
        return self.pos[0]

    @property
    def tilt(self):
        return self.pos[1]

    def state_line(self):
        return "S %.2f %.2f %.2f %.2f %d %d %s %02X" % (
            self.pos[0], self.pos[1], self.prof[0].xt, self.prof[1].xt,
            int(abs(self.prof[0].v) * 3), int(abs(self.prof[1].v) * 3), self.mode, self.flags)

    def _from_rest(self):
        if self.mode in "ZI":
            for i in range(2):
                self.prof[i].x = self.prof[i].xt = self.pos[i]
                self.prof[i].v = 0.0
        self.flags &= ~0x20

    def _stop(self):
        if self.mode not in "MV":
            return
        lo = (self.cfg["pmin"], self.cfg["tmin"])
        hi = (self.cfg["pmax"], self.cfg["tmax"])
        for i, p in enumerate(self.prof):
            p.xt = min(hi[i], max(lo[i], p.x + p.v * abs(p.v) / (2 * self.cfg["amax"])))
            p.amax = self.cfg["amax"]
            p.vmax = max(abs(p.v), 0.2)
            self.vel[i] = 0.0
        self.mode = "M"

    def _handle(self, line: str) -> str:
        body, ok = split_checksum(line)
        if not ok:
            return "ERR CSUM"
        t = body.split()
        if not t:
            return "ERR EMPTY"
        c = t[0].upper()
        try:
            if c == "PING":
                return "OK PONG"
            if c == "VER?":
                return "OK VER microptz-fw 0.2.0-sim"
            if c == "STATE?":
                return self.state_line()
            if c in ("GOTO", "VEL"):
                a, b = float(t[1]), float(t[2])
                if self.flags & 0x1F:
                    return "ERR FAULT"
                if c == "GOTO":
                    if not (self.cfg["pmin"] - 0.01 <= a <= self.cfg["pmax"] + 0.01 and
                            self.cfg["tmin"] - 0.01 <= b <= self.cfg["tmax"] + 0.01):
                        return "ERR LIMIT"
                    self._from_rest()
                    v = float(t[3]) if len(t) > 3 else self.cfg["vmax"]
                    d = [abs(a - self.prof[0].x), abs(b - self.prof[1].x)]
                    m = max(1e-3, *d)
                    for i, tgt in enumerate((a, b)):
                        self.prof[i].xt = tgt
                        self.prof[i].vmax = max(v * d[i] / m, 0.2)
                        self.prof[i].amax = max(self.cfg["amax"] * d[i] / m, 0.5)
                    self.mode = "M"
                else:
                    if self.mode != "V":
                        self._from_rest()
                        for p in self.prof:
                            p.vmax, p.amax = self.cfg["vmax"], self.cfg["amax"]
                    self.vel = [a, b]
                    self.vel_age = 0.0
                    self.mode = "V"
                return "OK"
            if c == "STOP":
                self._stop()
                return "OK"
            if c == "SLEEP":
                if self.mode != "F":
                    self._from_rest()
                    self.mode = "Z"
                return "OK"
            if c == "CLEAR":
                self.flags = 0
                self.mode = "Z"
                return "OK"
            if c == "STREAM":
                self.stream_hz = max(0, min(50, int(float(t[1]))))
                return "OK"
            if c == "CAL":
                which = t[1].upper()
                if which == "PAN0":
                    self.pos[0] = 0.0
                elif which == "TILT0":
                    self.pos[1] = 0.0
                else:
                    return "ERR ARG"
                self._from_rest()
                self.mode = "Z"
                return "OK"
            if c in ("CFG", "CFG?"):
                k = t[1].lower()
                if c == "CFG?":
                    return "OK CFG %s %g" % (k, self.cfg.get(k, 0.0))
                if k in ("tmin", "tmax") and not -20.0 <= float(t[2]) <= 75.0:
                    return "ERR LIMIT"
                self.cfg[k] = float(t[2])
                return "OK"
            if c in ("SAVE", "REBOOT"):
                return "OK"
        except (IndexError, ValueError):
            return "ERR ARG"
        return "ERR CMD"

    def _run(self):
        nxt = time.monotonic()
        while not self._closed:
            nxt += DT
            time.sleep(max(0.0, nxt - time.monotonic()))
            with self._lock:
                self._tick(DT)
                now = time.monotonic()
                if self.stream_hz and now - self._last_stream >= 1.0 / self.stream_hz:
                    self._last_stream = now
                    self._send(self.state_line())

    def _tick(self, dt):
        if self.mode == "V":
            self.vel_age += dt
            if self.vel_age > 0.3:                          # joystick watchdog, as on the device
                self._stop()
        done = True
        if self.mode in "MV":
            vm = self.mode == "V"
            d0, l0 = self.prof[0].step(dt, vm, self.vel[0], self.cfg["pmin"], self.cfg["pmax"])
            d1, l1 = self.prof[1].step(dt, vm, self.vel[1], self.cfg["tmin"], self.cfg["tmax"])
            done = d0 and d1
            if l0 or l1:
                self.flags |= 0x20
        if self.mode in "MV":
            k = min(1.0, dt / 0.05)
            for i in range(2):
                self.pos[i] += (self.prof[i].x - self.pos[i]) * k
            if self.mode == "M" and done and all(abs(self.prof[i].x - self.pos[i]) < 0.05 for i in range(2)):
                self.mode, self.idle = "I", 0.0
        elif self.mode == "I":
            self.idle += dt
            if self.idle * 1000 > self.cfg["sleep_ms"]:
                self.mode = "Z"
