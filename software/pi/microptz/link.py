"""Serial link to the RP2040 firmware (protocol: software/PROTOCOL.md)."""
from __future__ import annotations

import logging
import queue
import threading
import time
from collections import deque
from dataclasses import dataclass, field

log = logging.getLogger("microptz.link")

MODES = {"I": "idle", "M": "move", "V": "vel", "Z": "sleep", "F": "fault"}
FLAG_NAMES = {0x01: "driver_fault", 0x02: "stall_pan", 0x04: "stall_tilt", 0x08: "sensor_pan",
              0x10: "sensor_tilt", 0x20: "limit", 0x40: "not_calibrated"}


def checksum(body: str) -> str:
    x = 0
    for b in body.encode("ascii"):
        x ^= b
    return "%02X" % x


def split_checksum(line: str) -> tuple[str, bool]:
    """Returns (body, ok). Lines without a checksum are accepted."""
    if len(line) >= 3 and line[-3] == "*":
        body = line[:-3]
        return body, checksum(body) == line[-2:].upper()
    return line, True


@dataclass
class DeviceState:
    pan: float = 0.0
    tilt: float = 0.0
    target_pan: float = 0.0
    target_tilt: float = 0.0
    i_pan: int = 0
    i_tilt: int = 0
    mode: str = "sleep"
    flags: int = 0
    stamp: float = 0.0

    @property
    def flag_names(self) -> list[str]:
        return [n for b, n in FLAG_NAMES.items() if self.flags & b]

    @classmethod
    def parse(cls, body: str) -> "DeviceState | None":
        p = body.split()
        if len(p) != 9 or p[0] != "S":
            return None
        try:
            return cls(float(p[1]), float(p[2]), float(p[3]), float(p[4]), int(p[5]), int(p[6]),
                       MODES.get(p[7], p[7]), int(p[8], 16), time.monotonic())
        except ValueError:
            return None


class DeviceError(RuntimeError):
    pass


@dataclass
class Link:
    """Owns the port. A reader thread keeps `state` fresh from the STREAM lines; `request` sends one
    command and waits for its OK/ERR reply (commands are serialised by a lock)."""
    open_port: object                      # callable returning a pyserial-like object
    stream_hz: int = 20
    state: DeviceState = field(default_factory=DeviceState)
    version: str = ""

    def __post_init__(self):
        self._port = None
        self._replies: queue.Queue[str] = queue.Queue()
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, name="ptz-link", daemon=True)
        self.history: deque[DeviceState] = deque(maxlen=100)        # ~5 s at 20 Hz, for the tracker

    # ------------------------------------------------------------------ lifecycle
    def start(self):
        self._thread.start()

    def close(self):
        self._stop.set()
        self._thread.join(timeout=2)
        if self._port:
            try:
                self._port.close()
            except Exception:
                pass

    @property
    def connected(self) -> bool:
        return self._port is not None and time.monotonic() - self.state.stamp < 1.0

    def _run(self):
        while not self._stop.is_set():
            if self._port is None:
                try:
                    self._port = self.open_port()
                    threading.Thread(target=self._handshake, daemon=True).start()
                except Exception as e:                       # port missing: retry
                    log.warning("serial open failed: %s", e)
                    self._stop.wait(2.0)
                    continue
            try:
                raw = self._port.readline()
            except Exception as e:
                log.warning("serial read failed: %s", e)
                self._port = None
                continue
            if not raw:
                continue
            line = raw.decode("ascii", "replace").strip()
            body, ok = split_checksum(line)
            if not ok:
                log.debug("checksum error: %r", line)
                continue
            if body.startswith("S "):
                st = DeviceState.parse(body)
                if st:
                    self.state = st
                    self.history.append(st)
            elif body.startswith("OK") or body.startswith("ERR"):
                self._replies.put(body)

    def _handshake(self):
        time.sleep(0.1)
        try:
            self.version = self.request("VER?").split()[-1]
            self.request(f"STREAM {self.stream_hz}")
            log.info("device firmware %s", self.version)
        except Exception as e:
            log.warning("handshake failed: %s", e)

    # ------------------------------------------------------------------ pose history (tracking)
    def pose_at(self, t: float) -> tuple[float, float]:
        """Pan/tilt at monotonic time t, interpolated from the state stream."""
        h = list(self.history)
        if not h:
            return self.state.pan, self.state.tilt
        if t >= h[-1].stamp:
            return h[-1].pan, h[-1].tilt
        if t <= h[0].stamp:
            return h[0].pan, h[0].tilt
        for a, b in zip(h, h[1:]):
            if a.stamp <= t <= b.stamp:
                f = (t - a.stamp) / max(1e-6, b.stamp - a.stamp)
                return a.pan + (b.pan - a.pan) * f, a.tilt + (b.tilt - a.tilt) * f
        return h[-1].pan, h[-1].tilt

    def still_for(self, sec: float) -> bool:
        """True when the head has not been moving for the last `sec` seconds."""
        now = time.monotonic()
        h = list(self.history)
        if not h or now - h[-1].stamp > 0.5 or h[0].stamp > now - sec:
            return False
        recent = [s for s in h if s.stamp >= now - sec]
        return all(s.mode in ("idle", "sleep") for s in recent) and \
            max(s.pan for s in recent) - min(s.pan for s in recent) < 0.3 and \
            max(s.tilt for s in recent) - min(s.tilt for s in recent) < 0.3

    # ------------------------------------------------------------------ commands
    def request(self, body: str, timeout: float = 0.5) -> str:
        with self._lock:
            port = self._port
            if port is None:
                raise DeviceError("not connected")
            while not self._replies.empty():                 # drop stale replies
                self._replies.get_nowait()
            port.write(f"{body}*{checksum(body)}\n".encode("ascii"))
            try:
                reply = self._replies.get(timeout=timeout)
            except queue.Empty:
                raise DeviceError(f"no reply to {body.split()[0]}")
        if reply.startswith("ERR"):
            raise DeviceError(reply[4:] or "ERR")
        return reply

    def goto(self, pan: float, tilt: float, speed: float | None = None):
        self.request(f"GOTO {pan:.2f} {tilt:.2f}" + (f" {speed:.1f}" if speed else ""))

    def vel(self, pan_rate: float, tilt_rate: float):
        self.request(f"VEL {pan_rate:.2f} {tilt_rate:.2f}")

    def stop(self):
        self.request("STOP")

    def sleep(self):
        self.request("SLEEP")

    def clear(self):
        self.request("CLEAR")

    def cal(self, what: str):
        self.request(f"CAL {what}")

    def save(self):
        self.request("SAVE", timeout=1.5)

    def cfg_get(self, key: str) -> float:
        return float(self.request(f"CFG? {key}").split()[-1])

    def cfg_set(self, key: str, value: float):
        self.request(f"CFG {key} {value:g}")


def serial_opener(port: str, baud: int):
    def _open():
        import serial                                         # pyserial
        return serial.Serial(port, baud, timeout=0.1)
    return _open
