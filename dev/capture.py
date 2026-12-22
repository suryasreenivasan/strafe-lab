"""Take screenshots (and GIF frames) of the real page in headless Microsoft Edge.

    python dev/capture.py shot  URL out.png [--size 1440x900] [--js "code"] [--full]
    python dev/capture.py gif   URL out.gif [--size 1280x820] [--js "setup"] --step "code" --frames 80
                               [--clip "#world-wrap"] [--max-height 900] [--fps 12] [--width 720]

Talks to Edge over the Chrome DevTools Protocol with a tiny WebSocket client,
so it needs only the Python standard library (plus ffmpeg for GIFs). `--js`
runs once after load, `--step` runs before each GIF frame; both may use
`await` and the page's `StrafeLab.app` helper object.
"""
import argparse
import base64
import json
import os
import pathlib
import shutil
import socket
import struct
import subprocess
import sys
import tempfile
import time
import urllib.request

EDGE = os.environ.get("BROWSER", r"C:\Program Files (x86)\Microsoft\Edge\Application\msedge.exe")


class WebSocket:
    def __init__(self, url):
        host_port, path = url[len("ws://"):].split("/", 1)
        host, port = host_port.split(":")
        self.sock = socket.create_connection((host, int(port)), timeout=120)
        key = base64.b64encode(os.urandom(16)).decode()
        self.sock.sendall((f"GET /{path} HTTP/1.1\r\nHost: {host_port}\r\nUpgrade: websocket\r\n"
                           f"Connection: Upgrade\r\nSec-WebSocket-Key: {key}\r\nSec-WebSocket-Version: 13\r\n\r\n").encode())
        buf = b""
        while b"\r\n\r\n" not in buf:
            buf += self.sock.recv(4096)
        head, self.buf = buf.split(b"\r\n\r\n", 1)
        if b" 101 " not in head.split(b"\r\n")[0]:
            raise RuntimeError(head.decode(errors="replace"))

    def _take(self, n):
        while len(self.buf) < n:
            chunk = self.sock.recv(1 << 20)
            if not chunk:
                raise EOFError("socket closed")
            self.buf += chunk
        out, self.buf = self.buf[:n], self.buf[n:]
        return out

    def send(self, text):
        data = text.encode()
        head = bytearray([0x81])
        n = len(data)
        if n < 126:
            head.append(0x80 | n)
        elif n < 65536:
            head.append(0x80 | 126)
            head += struct.pack(">H", n)
        else:
            head.append(0x80 | 127)
            head += struct.pack(">Q", n)
        mask = os.urandom(4)
        masked = bytes(b ^ mask[i % 4] for i, b in enumerate(data))
        self.sock.sendall(bytes(head) + mask + masked)

    def recv(self):
        parts = []
        while True:
            b1, b2 = self._take(2)
            n = b2 & 0x7F
            if n == 126:
                n = struct.unpack(">H", self._take(2))[0]
            elif n == 127:
                n = struct.unpack(">Q", self._take(8))[0]
            if b2 & 0x80:
                self._take(4)  # servers don't mask, but be safe
            payload = self._take(n)
            op = b1 & 0x0F
            if op == 8:
                raise EOFError("closed by browser")
            if op in (9, 10):  # ping / pong
                continue
            parts.append(payload)
            if b1 & 0x80:
                return b"".join(parts).decode()


class Browser:
    def __init__(self, width, height):
        self.profile = tempfile.mkdtemp(prefix="strafe-edge-")
        # Port 0 lets Edge pick a free port; it writes the one it chose to DevToolsActivePort.
        self.proc = subprocess.Popen(
            [EDGE, "--headless=new", "--remote-debugging-port=0", f"--user-data-dir={self.profile}",
             "--no-first-run", "--hide-scrollbars", "--force-device-scale-factor=1",
             f"--window-size={width},{height}", "about:blank"],
            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        port_file = pathlib.Path(self.profile) / "DevToolsActivePort"
        for _ in range(150):
            try:
                self.port = int(port_file.read_text().split()[0])
                tabs = json.load(urllib.request.urlopen(f"http://127.0.0.1:{self.port}/json"))
                page = next(t for t in tabs if t["type"] == "page")
                break
            except Exception:
                time.sleep(0.1)
        else:
            self.proc.kill()
            raise RuntimeError("Edge did not start")
        self.ws = WebSocket(page["webSocketDebuggerUrl"])
        self.id = 0
        self.call("Page.enable")
        self.call("Emulation.setDeviceMetricsOverride", width=width, height=height, deviceScaleFactor=1, mobile=False)

    def call(self, method, **params):
        self.id += 1
        my = self.id
        self.ws.send(json.dumps({"id": my, "method": method, "params": params}))
        while True:
            msg = json.loads(self.ws.recv())
            if msg.get("id") == my:
                if "error" in msg:
                    raise RuntimeError(f"{method}: {msg['error']}")
                return msg.get("result", {})

    def js(self, code):
        res = self.call("Runtime.evaluate", expression=f"(async () => {{ {code} }})()", awaitPromise=True, returnByValue=True)
        if res.get("exceptionDetails"):
            raise RuntimeError(json.dumps(res["exceptionDetails"])[:800])
        return res.get("result", {}).get("value")

    def goto(self, url):
        self.call("Page.navigate", url=url)
        for _ in range(200):
            if self.js("return location.href !== 'about:blank' && document.readyState") == "complete":
                break
            time.sleep(0.05)
        time.sleep(0.4)

    def shot(self, path, clip_selector=None, full=False, max_height=None):
        params = {"format": "png"}
        if clip_selector:
            r = self.js(f"const r = document.querySelector({json.dumps(clip_selector)}).getBoundingClientRect();"
                        "return [r.left + scrollX, r.top + scrollY, r.width, r.height];")
            h = min(r[3], max_height) if max_height else r[3]
            params["clip"] = {"x": r[0], "y": r[1], "width": r[2], "height": h, "scale": 1}
            params["captureBeyondViewport"] = True
        elif full:
            h = self.js("return document.documentElement.scrollHeight")
            w = self.js("return document.documentElement.clientWidth")
            params["clip"] = {"x": 0, "y": 0, "width": w, "height": h, "scale": 1}
            params["captureBeyondViewport"] = True
        data = self.call("Page.captureScreenshot", **params)["data"]
        pathlib.Path(path).write_bytes(base64.b64decode(data))

    def close(self):
        try:
            self.call("Browser.close")
        except Exception:
            pass
        try:
            self.proc.wait(timeout=10)
        except subprocess.TimeoutExpired:
            if os.name == "nt":  # take Edge's helper processes down too
                subprocess.run(["taskkill", "/F", "/T", "/PID", str(self.proc.pid)], capture_output=True)
            else:
                self.proc.kill()
        time.sleep(0.3)
        shutil.rmtree(self.profile, ignore_errors=True)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("mode", choices=["shot", "gif"])
    ap.add_argument("url")
    ap.add_argument("out")
    ap.add_argument("--size", default="1440x900")
    ap.add_argument("--js", default="")
    ap.add_argument("--step", default="")
    ap.add_argument("--frames", type=int, default=60)
    ap.add_argument("--clip", default=None)
    ap.add_argument("--full", action="store_true")
    ap.add_argument("--max-height", type=int, default=None, help="cut the --clip area to this many pixels")
    ap.add_argument("--fps", type=int, default=12)
    ap.add_argument("--width", type=int, default=720)
    a = ap.parse_args()
    w, h = map(int, a.size.lower().split("x"))
    b = Browser(w, h)
    try:
        b.goto(a.url)
        if a.js:
            print("setup:", b.js(a.js))
        if a.mode == "shot":
            b.shot(a.out, a.clip, a.full, a.max_height)
            print("saved", a.out)
            return
        frames = pathlib.Path(tempfile.mkdtemp(prefix="strafe-frames-"))
        for i in range(a.frames):
            if a.step:
                b.js(a.step)
            b.shot(frames / f"f{i:04d}.png", a.clip, max_height=a.max_height)
        pal = frames / "palette.png"
        vf = f"fps={a.fps},scale={a.width}:-1:flags=lanczos"
        subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-framerate", str(a.fps), "-i", str(frames / "f%04d.png"),
                        "-vf", vf + ",palettegen=max_colors=128:stats_mode=diff", str(pal)], check=True)
        subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-framerate", str(a.fps), "-i", str(frames / "f%04d.png"),
                        "-i", str(pal), "-lavfi", vf + "[x];[x][1:v]paletteuse=dither=bayer:bayer_scale=4:diff_mode=rectangle",
                        "-loop", "0", a.out], check=True)
        shutil.rmtree(frames, ignore_errors=True)
        print("saved", a.out, os.path.getsize(a.out) // 1024, "KB")
    finally:
        b.close()


if __name__ == "__main__":
    sys.exit(main())
