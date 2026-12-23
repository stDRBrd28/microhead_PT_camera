"""Video sources.

ProxyCamera: forwards ustreamer's MJPEG (bound to 127.0.0.1) so that video goes through the same login
             as the controls and can be cut off in privacy mode.
SimCamera:   renders a synthetic room panorama cropped at the simulated pan/tilt (PC demo, --sim)."""
from __future__ import annotations

import asyncio
import io
import math
import threading
import time

from fastapi import Request
from fastapi.responses import Response, StreamingResponse


class ProxyCamera:
    def __init__(self, stream_url: str, snapshot_url: str):
        self.stream_url = stream_url
        self.snapshot_url = snapshot_url
        self._seq, self._jpg, self._t = 0, b"", 0.0
        self._reader = None
        self._stop_reader = threading.Event()
        self._users: set[str] = set()

    async def response(self, request: Request, cut) -> Response:
        import httpx
        client = httpx.AsyncClient(timeout=httpx.Timeout(10.0, read=None))
        try:
            r = await client.send(client.build_request("GET", self.stream_url), stream=True)
        except httpx.HTTPError as e:
            await client.aclose()
            return Response(f"camera unavailable: {e}", status_code=502)
        if r.status_code != 200:
            await r.aclose()
            await client.aclose()
            return Response("camera unavailable", status_code=502)

        async def gen():
            try:
                async for chunk in r.aiter_raw():
                    if cut() or await request.is_disconnected():
                        break
                    yield chunk
            finally:
                await r.aclose()
                await client.aclose()

        return StreamingResponse(gen(), media_type=r.headers.get("content-type", "multipart/x-mixed-replace"),
                                 headers={"Cache-Control": "no-store"})

    async def snapshot(self) -> bytes:
        import httpx
        async with httpx.AsyncClient(timeout=5.0) as c:
            r = await c.get(self.snapshot_url)
            r.raise_for_status()
            return r.content

    # ---------------------------------------------------------------- frames for the tracker
    def latest(self):
        """(sequence number, JPEG bytes, monotonic receive time) of the newest frame."""
        return self._seq, self._jpg, self._t

    def acquire(self, user: str):
        """Start pulling frames for `user` (tracker, recorder...). The reader runs while anyone needs it."""
        self._users.add(user)
        if self._reader and self._reader.is_alive() and not self._stop_reader.is_set():
            return
        if self._reader and self._reader.is_alive():
            self._reader.join(timeout=12)                 # an old reader is still winding down
        self._stop_reader.clear()
        self._reader = threading.Thread(target=self._read_frames, name="frame-reader", daemon=True)
        self._reader.start()

    def release(self, user: str):
        self._users.discard(user)
        if not self._users:
            self._stop_reader.set()

    def _read_frames(self):
        import httpx
        while not self._stop_reader.is_set():
            try:
                with httpx.stream("GET", self.stream_url, timeout=httpx.Timeout(5.0, read=10.0)) as r:
                    buf = b""
                    for chunk in r.iter_raw():
                        if self._stop_reader.is_set():
                            return
                        buf += chunk
                        while True:                          # cut complete JPEGs out of the multipart stream
                            a = buf.find(b"\xff\xd8")
                            b = buf.find(b"\xff\xd9", a + 2) if a >= 0 else -1
                            if a < 0 or b < 0:
                                break
                            self._jpg, self._t = buf[a:b + 2], time.monotonic()
                            self._seq += 1
                            buf = buf[b + 2:]
                        if len(buf) > 4_000_000:
                            buf = b""
            except Exception as e:
                if not self._stop_reader.is_set():
                    print("frame reader:", e)
                    time.sleep(1.0)

    def close(self):
        self._users.clear()
        self._stop_reader.set()


# ---------------------------------------------------------------------------------------------- simulator
PX = 12                     # panorama pixels per degree
PAN_EXT = 220               # panorama covers pan -220..220 (wraps past +-180 for the edge of the view)
TILT_EXT = 100              # ...and tilt -100..100 (75 deg plus half the picture)


class SimCamera:
    def __init__(self, device, hfov: float, vfov: float, size=(960, 540), fps: float = 12.0):
        self.dev, self.hfov, self.vfov, self.size, self.fps = device, hfov, vfov, size, fps
        self.frame = b""
        self.seq = 0
        self.t_frame = 0.0
        self.ceiling = self.flipped = False     # how the simulated camera is really mounted (tests change these)
        self._stop = False
        self._pano = self._make_panorama()
        threading.Thread(target=self._run, name="sim-camera", daemon=True).start()

    # ---------------------------------------------------------------- scene
    @staticmethod
    def _font(size):
        from PIL import ImageFont
        try:
            return ImageFont.load_default(size=size)
        except TypeError:                                   # Pillow < 10.1
            return ImageFont.load_default()

    def _make_panorama(self):
        from PIL import Image, ImageDraw
        w360, h = 360 * PX, 2 * TILT_EXT * PX
        img = Image.new("RGB", (w360, h))
        d = ImageDraw.Draw(img)

        def X(pan):                                         # pan -180..180 -> x
            return int((pan + 180) * PX)

        def Y(tilt):
            return int((TILT_EXT - tilt) * PX)

        floor = -12
        for y in range(h):                                  # wall gradient, wooden floor
            t = min(1.0, max(0.0, (60 - (TILT_EXT - y / PX)) / 120))      # shaded between 60 and -60 deg
            if y < Y(floor):
                c = (int(226 - 30 * t), int(219 - 34 * t), int(200 - 40 * t))
            else:
                c = (int(150 - 40 * t), int(105 - 30 * t), int(70 - 20 * t))
            d.line([(0, y), (w360, y)], fill=c)
        for p in range(-180, 180, 5):                       # floor boards
            d.line([(X(p), Y(floor)), (X(p), h)], fill=(120, 84, 55), width=2)
        d.line([(0, Y(floor)), (w360, Y(floor))], fill=(90, 60, 40), width=6)
        for p in range(-180, 180, 10):
            d.line([(X(p), Y(55)), (X(p), Y(50))], fill=(150, 140, 120), width=2)
        f = self._font(40)
        for p in range(-180, 180, 30):
            d.text((X(p), Y(47)), f"{p}°", fill=(120, 110, 95), font=f, anchor="mm")
        # window
        d.rectangle([X(-75), Y(28), X(-40), Y(-2)], fill=(170, 210, 240), outline=(250, 250, 250), width=14)
        d.line([(X(-57.5), Y(28)), (X(-57.5), Y(-2))], fill=(250, 250, 250), width=10)
        d.ellipse([X(-70), Y(24), X(-62), Y(18)], fill=(255, 255, 255))
        # door
        d.rectangle([X(100), Y(30), X(125), Y(floor)], fill=(140, 95, 60), outline=(100, 65, 40), width=8)
        d.ellipse([X(121), Y(8), X(123), Y(6)], fill=(230, 200, 90))
        # bookshelf
        d.rectangle([X(40), Y(22), X(66), Y(floor)], fill=(110, 80, 55))
        cols = [(200, 60, 60), (60, 120, 200), (230, 190, 70), (80, 160, 90), (150, 90, 170)]
        for row, ty in enumerate((20, 10, 0)):
            for k in range(11):
                p0 = 41.5 + k * 2.2
                d.rectangle([X(p0), Y(ty), X(p0 + 1.8), Y(ty - 7.5)], fill=cols[(k + row) % 5])
        # sofa and clock
        d.rounded_rectangle([X(-22), Y(2), X(22), Y(floor)], radius=40, fill=(50, 110, 120))
        d.rounded_rectangle([X(-25), Y(-2), X(-18), Y(floor)], radius=30, fill=(40, 95, 105))
        d.rounded_rectangle([X(18), Y(-2), X(25), Y(floor)], radius=30, fill=(40, 95, 105))
        d.ellipse([X(-4), Y(26), X(4), Y(18)], fill=(250, 250, 245), outline=(60, 60, 60), width=6)
        d.line([(X(0), Y(22)), (X(0), Y(24.5))], fill=(30, 30, 30), width=5)
        d.line([(X(0), Y(22)), (X(2.2), Y(22))], fill=(30, 30, 30), width=5)
        # plant, TV, desk
        d.rectangle([X(-125), Y(-4), X(-115), Y(floor)], fill=(170, 90, 60))
        for k, (dp, dt) in enumerate(((-4, 6), (3, 8), (0, 12), (-2, 3), (4, 2))):
            d.ellipse([X(-120 + dp - 5), Y(dt + 4), X(-120 + dp + 5), Y(dt - 4)], fill=(60, 140 + 10 * k, 70))
        d.rectangle([X(155), Y(10), X(178), Y(-4)], fill=(25, 25, 30), outline=(60, 60, 60), width=6)
        d.rectangle([X(150), Y(-4), X(180), Y(floor)], fill=(160, 130, 100))
        d.rectangle([X(-170), Y(-2), X(-140), Y(-4)], fill=(150, 120, 90))
        d.rectangle([X(-168), Y(-4), X(-166), Y(floor)], fill=(120, 90, 60))
        d.rectangle([X(-144), Y(-4), X(-142), Y(floor)], fill=(120, 90, 60))
        d.text((X(-155), Y(2)), "DESK", fill=(90, 70, 50), font=f, anchor="mm")

        # extend past +-180 so that the view can wrap
        ext = Image.new("RGB", ((2 * PAN_EXT) * PX, h))
        pad = (PAN_EXT - 180) * PX
        ext.paste(img.crop((w360 - pad, 0, w360, h)), (0, 0))
        ext.paste(img, (pad, 0))
        ext.paste(img.crop((0, 0, pad, h)), (pad + w360, 0))
        return ext

    def _render(self, pan, tilt, now, upside_down=False):
        from PIL import ImageDraw
        cw, ch = self.hfov * PX, self.vfov * PX
        cx, cy = (pan + PAN_EXT) * PX, (TILT_EXT - tilt) * PX
        box = (cx - cw / 2, cy - ch / 2, cx + cw / 2, cy + ch / 2)
        img = self._pano.crop(tuple(int(round(v)) for v in box)).resize(self.size)
        d = ImageDraw.Draw(img)
        sx, sy = self.size[0] / cw, self.size[1] / ch

        def to_img(p, t):
            return ((p + PAN_EXT) * PX - box[0]) * sx, ((TILT_EXT - t) * PX - box[1]) * sy

        # a person walking slowly between the sofa and the bookshelf (target for tracking later)
        wp = 10 + 45 * math.sin(2 * math.pi * now / 40.0)
        x0, y_head = to_img(wp, 9)
        x1, y_feet = to_img(wp + 6, -12)
        r = (x1 - x0) / 2
        d.ellipse([x0 + r * 0.5, y_head - r * 0.9, x0 + r * 1.5, y_head + r * 0.1], fill=(235, 190, 150))
        d.rounded_rectangle([x0 + r * 0.3, y_head + r * 0.2, x0 + r * 1.7, y_feet - r * 1.6], radius=max(1, r * 0.3),
                            fill=(230, 120, 40))
        d.rectangle([x0 + r * 0.45, y_feet - r * 1.7, x0 + r * 0.95, y_feet], fill=(50, 60, 90))
        d.rectangle([x0 + r * 1.05, y_feet - r * 1.7, x0 + r * 1.55, y_feet], fill=(50, 60, 90))
        d.text((self.size[0] - 12, 12), "SIMULATED CAMERA", fill=(255, 255, 255), font=self._font(18), anchor="ra")
        if upside_down:
            img = img.rotate(180)
        buf = io.BytesIO()
        img.save(buf, "JPEG", quality=75)
        return buf.getvalue()

    def _run(self):
        nxt = time.monotonic()
        while not self._stop:
            nxt += 1.0 / self.fps
            try:
                t = time.monotonic()
                s = -1.0 if self.ceiling else 1.0
                self.frame = self._render(s * self.dev.pan, s * self.dev.tilt, time.time(),
                                          upside_down=self.ceiling != self.flipped)
                self.t_frame = t
                self.seq += 1
            except Exception as e:                           # keep the demo alive
                print("sim camera:", e)
            time.sleep(max(0.0, nxt - time.monotonic()))

    # ---------------------------------------------------------------- HTTP
    async def response(self, request: Request, cut) -> Response:
        async def gen():
            last = -1
            while not cut() and not await request.is_disconnected():
                if self.seq != last and self.frame:
                    last, jpg = self.seq, self.frame
                    yield (b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: " + str(len(jpg)).encode() +
                           b"\r\n\r\n" + jpg + b"\r\n")
                await asyncio.sleep(0.02)

        return StreamingResponse(gen(), media_type="multipart/x-mixed-replace; boundary=frame",
                                 headers={"Cache-Control": "no-store"})

    async def snapshot(self) -> bytes:
        return self.frame

    def latest(self):
        return self.seq, self.frame, self.t_frame

    def acquire(self, user: str):
        pass

    def release(self, user: str):
        pass

    def close(self):
        self._stop = True
