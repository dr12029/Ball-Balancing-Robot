# src/ballbot/runtime/webstream.py
"""
Live video + control panel for the ball-balancing runtime, served over Wi-Fi.

Open  http://<pi-ip>:8080  in any browser on the same network to get:
  - the live tracked camera view (MJPEG, works in every browser, no plugins)
  - live status (ball position, tilt, loop rate)
  - buttons for the same controls as the keyboard keys in the OpenCV window
  - the runtime's console output

Only the Python standard library and OpenCV are used (no Flask needed).

The runtime (main.py) supplies four callbacks:
  get_frame()  -> BGR image (np.ndarray) to stream, or None
  get_mask()   -> grayscale/BGR mask image, or None
  get_status() -> dict (JSON serialisable)
  on_command(cmd: str) -> dict (JSON serialisable)
"""

from __future__ import annotations

import collections
import json
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse

import cv2

BOUNDARY = "ballbotframe"


# ---------------------------------------------------------------------------
# Console capture (so print() output is visible on the laptop too)
# ---------------------------------------------------------------------------

class ConsoleTee:
    """Wraps sys.stdout: everything still goes to the terminal/log file,
    and complete lines are also kept in a ring buffer for the web page."""

    def __init__(self, wrapped, maxlen: int = 400):
        self._wrapped = wrapped
        self._lock = threading.Lock()
        self._lines: collections.deque[tuple[int, str]] = collections.deque(maxlen=maxlen)
        self._next_id = 1
        self._partial = ""

    def write(self, s):
        n = self._wrapped.write(s)
        try:
            with self._lock:
                self._partial += s
                while "\n" in self._partial:
                    line, self._partial = self._partial.split("\n", 1)
                    line = line.rstrip("\r")
                    if line.strip():
                        self._lines.append((self._next_id, line))
                        self._next_id += 1
        except Exception:
            pass
        return n

    def flush(self):
        self._wrapped.flush()

    def lines_since(self, since: int) -> tuple[int, list[str]]:
        with self._lock:
            out = [text for (i, text) in self._lines if i > since]
            last = self._next_id - 1
        return last, out

    def __getattr__(self, name):
        return getattr(self._wrapped, name)


def install_console_tee() -> ConsoleTee:
    if isinstance(sys.stdout, ConsoleTee):
        return sys.stdout
    tee = ConsoleTee(sys.stdout)
    sys.stdout = tee
    return tee


# ---------------------------------------------------------------------------
# JPEG producer (one encoder shared by all viewers)
# ---------------------------------------------------------------------------

class _JpegChannel:
    """Encodes the latest image to JPEG at a fixed rate, but only while
    someone is watching, so the control loop is not slowed down for nothing."""

    def __init__(self, name, source, fps, quality, is_running):
        self.name = name
        self.source = source
        self.period = 1.0 / max(1.0, float(fps))
        self.quality = int(quality)
        self.is_running = is_running

        self.cond = threading.Condition()
        self.jpeg: bytes | None = None
        self.frame_id = 0
        self.viewers = 0
        self.fps = 0.0

    def add_viewer(self, delta: int):
        with self.cond:
            self.viewers = max(0, self.viewers + delta)

    def encode_once(self) -> bytes | None:
        img = self.source()
        if img is None:
            return None
        ok, buf = cv2.imencode(".jpg", img, [int(cv2.IMWRITE_JPEG_QUALITY), self.quality])
        return buf.tobytes() if ok else None

    def run(self):
        last_t = time.perf_counter()
        while self.is_running():
            t0 = time.perf_counter()
            if self.viewers > 0:
                try:
                    data = self.encode_once()
                except Exception as e:  # never let the stream kill the robot
                    print(f"[WEB] {self.name} encode error: {e}", flush=True)
                    data = None
                if data is not None:
                    with self.cond:
                        self.jpeg = data
                        self.frame_id += 1
                        self.cond.notify_all()
                    now = time.perf_counter()
                    inst = 1.0 / max(1e-6, now - last_t)
                    self.fps = inst if self.fps == 0 else 0.8 * self.fps + 0.2 * inst
                    last_t = now
            else:
                self.fps = 0.0
            dt = time.perf_counter() - t0
            time.sleep(max(0.002, self.period - dt))

    def wait_next(self, last_id: int, timeout: float = 1.0):
        with self.cond:
            if self.frame_id == last_id:
                self.cond.wait(timeout)
            return self.frame_id, self.jpeg


# ---------------------------------------------------------------------------
# HTTP server
# ---------------------------------------------------------------------------

class WebStream:
    def __init__(
        self,
        get_frame,
        get_mask,
        get_status,
        on_command,
        console: ConsoleTee | None = None,
        host: str = "0.0.0.0",
        port: int = 8080,
        fps: float = 15,
        quality: int = 80,
    ):
        self.get_status = get_status
        self.on_command = on_command
        self.console = console
        self.host = host
        self.port = port
        self._running = False
        self._server: ThreadingHTTPServer | None = None

        alive = lambda: self._running
        self.video = _JpegChannel("video", get_frame, fps, quality, alive)
        self.mask = _JpegChannel("mask", get_mask, min(fps, 10), quality, alive)

    # -- lifecycle --------------------------------------------------------
    def start(self):
        self._running = True
        stream = self

        class Handler(_Handler):
            pass

        Handler.stream = stream
        self._server = ThreadingHTTPServer((self.host, self.port), Handler)
        self._server.daemon_threads = True

        threading.Thread(target=self.video.run, name="web-video", daemon=True).start()
        threading.Thread(target=self.mask.run, name="web-mask", daemon=True).start()
        threading.Thread(target=self._server.serve_forever, name="web-http", daemon=True).start()

    def stop(self):
        self._running = False
        for ch in (self.video, self.mask):
            with ch.cond:
                ch.cond.notify_all()
        if self._server is not None:
            try:
                self._server.shutdown()
                self._server.server_close()
            except Exception:
                pass
            self._server = None

    @property
    def running(self) -> bool:
        return self._running

    def stream_fps(self) -> float:
        return round(self.video.fps, 1)

    def viewers(self) -> int:
        return self.video.viewers


class _Handler(BaseHTTPRequestHandler):
    stream: WebStream = None  # set per-server in WebStream.start()
    server_version = "BallbotWeb/1.0"
    protocol_version = "HTTP/1.0"  # one response per connection; simplest for MJPEG

    # silence default per-request logging (it would flood the console)
    def log_message(self, fmt, *args):
        pass

    # -- helpers ------------------------------------------------------------
    def _send(self, code: int, body: bytes, ctype: str, extra: dict | None = None):
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        for k, v in (extra or {}).items():
            self.send_header(k, v)
        self.end_headers()
        self.wfile.write(body)

    def _json(self, obj, code: int = 200):
        self._send(code, json.dumps(obj).encode(), "application/json")

    def _mjpeg(self, ch: _JpegChannel):
        self.send_response(200)
        self.send_header("Content-Type", f"multipart/x-mixed-replace; boundary={BOUNDARY}")
        self.send_header("Cache-Control", "no-cache, no-store, must-revalidate")
        self.send_header("Pragma", "no-cache")
        self.send_header("Connection", "close")
        self.end_headers()

        ch.add_viewer(+1)
        last_id = -1
        try:
            while self.stream.running:
                frame_id, jpeg = ch.wait_next(last_id, timeout=1.0)
                if jpeg is None or frame_id == last_id:
                    continue
                last_id = frame_id
                self.wfile.write(
                    f"--{BOUNDARY}\r\nContent-Type: image/jpeg\r\nContent-Length: {len(jpeg)}\r\n\r\n".encode()
                )
                self.wfile.write(jpeg)
                self.wfile.write(b"\r\n")
        except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError, OSError):
            pass  # viewer closed the tab
        finally:
            ch.add_viewer(-1)

    # -- routes -------------------------------------------------------------
    def do_GET(self):
        url = urlparse(self.path)
        path = url.path
        try:
            if path in ("/", "/index.html"):
                self._send(200, INDEX_HTML.encode("utf-8"), "text/html; charset=utf-8")
            elif path == "/stream.mjpg":
                self._mjpeg(self.stream.video)
            elif path == "/mask.mjpg":
                self._mjpeg(self.stream.mask)
            elif path == "/snapshot.jpg":
                jpeg = self.stream.video.encode_once()
                if jpeg is None:
                    self._json({"ok": False, "err": "no frame yet"}, 503)
                else:
                    name = time.strftime("ballbot_%Y%m%d_%H%M%S.jpg")
                    self._send(200, jpeg, "image/jpeg",
                               {"Content-Disposition": f'attachment; filename="{name}"'})
            elif path == "/status":
                st = dict(self.stream.get_status())
                st["stream_fps"] = self.stream.stream_fps()
                st["viewers"] = self.stream.viewers()
                self._json(st)
            elif path == "/log":
                since = int(parse_qs(url.query).get("since", ["0"])[0] or 0)
                if self.stream.console is None:
                    self._json({"last": 0, "lines": []})
                else:
                    last, lines = self.stream.console.lines_since(since)
                    self._json({"last": last, "lines": lines})
            elif path == "/favicon.ico":
                self._send(204, b"", "image/x-icon")
            else:
                self._json({"ok": False, "err": "not found"}, 404)
        except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError):
            pass

    def do_POST(self):
        url = urlparse(self.path)
        try:
            if url.path != "/cmd":
                self._json({"ok": False, "err": "not found"}, 404)
                return
            n = int(self.headers.get("Content-Length") or 0)
            raw = self.rfile.read(n) if n > 0 else b"{}"
            try:
                data = json.loads(raw or b"{}")
            except Exception:
                data = {}
            cmd = str(data.get("cmd", "")).strip().lower()
            try:
                result = self.stream.on_command(cmd) or {}
            except Exception as e:
                result = {"ok": False, "err": str(e)}
            self._json(result)
        except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError):
            pass


# ---------------------------------------------------------------------------
# Web page (self-contained: no internet / CDN needed)
# ---------------------------------------------------------------------------

INDEX_HTML = r"""<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Ball Balancing Robot — Live</title>
<style>
  :root{
    --bg:#0f1115; --panel:#171a21; --line:#262b36; --text:#e7e9ee; --muted:#8a91a1;
    --ok:#33c27f; --warn:#f0b429; --bad:#ef5350; --accent:#4c8dff;
  }
  *{box-sizing:border-box}
  html,body{margin:0;background:var(--bg);color:var(--text);
    font:14px/1.4 system-ui,-apple-system,"Segoe UI",Roboto,Arial,sans-serif}
  header{display:flex;align-items:center;gap:12px;padding:10px 16px;border-bottom:1px solid var(--line)}
  header h1{font-size:16px;margin:0;font-weight:600}
  .pill{padding:2px 10px;border-radius:999px;font-size:12px;font-weight:600;border:1px solid var(--line)}
  .pill.ok{color:var(--ok);border-color:var(--ok)} .pill.bad{color:var(--bad);border-color:var(--bad)}
  .pill.warn{color:var(--warn);border-color:var(--warn)}
  .spacer{flex:1}
  main{display:grid;grid-template-columns:minmax(0,1fr) 320px;gap:16px;padding:16px;max-width:1400px;margin:0 auto}
  @media (max-width:900px){main{grid-template-columns:1fr}}
  .card{background:var(--panel);border:1px solid var(--line);border-radius:10px;padding:12px}
  .video-wrap{position:relative;background:#000;border-radius:8px;overflow:hidden;display:flex;justify-content:center}
  #video{width:100%;height:auto;display:block;max-height:78vh;object-fit:contain}
  #video-msg{position:absolute;inset:0;display:flex;align-items:center;justify-content:center;color:var(--muted)}
  #mask-card{display:none;margin-top:12px}
  #mask{width:100%;max-width:420px;image-rendering:pixelated;border-radius:6px;background:#000}
  h2{font-size:12px;text-transform:uppercase;letter-spacing:.06em;color:var(--muted);margin:0 0 8px}
  .stats{display:grid;grid-template-columns:1fr 1fr;gap:8px}
  .stat{background:#11141a;border:1px solid var(--line);border-radius:8px;padding:8px}
  .stat .k{font-size:11px;color:var(--muted)} .stat .v{font-size:18px;font-weight:600;font-variant-numeric:tabular-nums}
  .btns{display:grid;grid-template-columns:1fr 1fr;gap:8px}
  button{background:#1f2430;color:var(--text);border:1px solid var(--line);border-radius:8px;
    padding:9px 10px;font:inherit;cursor:pointer;text-align:left}
  button:hover{border-color:var(--accent)}
  button.on{background:#183a2a;border-color:var(--ok)}
  button .key{float:right;color:var(--muted);font-size:11px;border:1px solid var(--line);border-radius:4px;padding:0 5px}
  button.big{grid-column:1/-1;font-size:16px;padding:12px;text-align:center;font-weight:600}
  button.danger{border-color:#5a2a2a;color:#ffb4b4} button.danger.armed{background:#5a1f1f;color:#fff;border-color:var(--bad)}
  .row{display:flex;gap:8px;margin-top:8px} .row button{flex:1;text-align:center}
  #log{height:180px;overflow:auto;background:#0b0d11;border:1px solid var(--line);border-radius:8px;
    padding:8px;font:12px/1.35 ui-monospace,SFMono-Regular,Consolas,monospace;white-space:pre-wrap;color:#c9d1d9}
  .side{display:flex;flex-direction:column;gap:16px}
  .muted{color:var(--muted);font-size:12px}
</style>
</head>
<body>
<header>
  <h1>Ball Balancing Robot</h1>
  <span id="conn" class="pill warn">connecting…</span>
  <span id="mode" class="pill">—</span>
  <span class="spacer"></span>
  <span class="muted" id="fps">— fps</span>
</header>

<main>
  <section>
    <div class="card">
      <div class="video-wrap">
        <img id="video" alt="Live camera">
        <div id="video-msg">Waiting for camera…</div>
      </div>
      <div class="row">
        <button onclick="snapshot()">Save snapshot</button>
        <button onclick="fullscreen()">Fullscreen <span class="key">F</span></button>
      </div>
    </div>
    <div class="card" id="mask-card">
      <h2>Detection mask</h2>
      <img id="mask" alt="Mask">
    </div>
  </section>

  <aside class="side">
    <div class="card">
      <h2>Live status</h2>
      <div class="stats">
        <div class="stat"><div class="k">Ball detected</div><div class="v" id="s-valid">—</div></div>
        <div class="stat"><div class="k">Ball position (px)</div><div class="v" id="s-pos">—</div></div>
        <div class="stat"><div class="k">Error from target</div><div class="v" id="s-err">—</div></div>
        <div class="stat"><div class="k">Platform tilt θ</div><div class="v" id="s-theta">—</div></div>
        <div class="stat"><div class="k">Tilt direction φ</div><div class="v" id="s-phi">—</div></div>
        <div class="stat"><div class="k">Control loop</div><div class="v" id="s-loop">—</div></div>
      </div>
    </div>

    <div class="card">
      <h2>Controls</h2>
      <div class="btns">
        <button class="big" id="b-balance" onclick="cmd('balance')">—</button>
        <button id="b-overlay" onclick="cmd('overlay')">Overlay <span class="key">O</span></button>
        <button id="b-help" onclick="cmd('help')">Key legend <span class="key">H</span></button>
        <button id="b-master" onclick="cmd('master')">Debug master <span class="key">T</span></button>
        <button id="b-mask" onclick="cmd('mask')">Mask view <span class="key">M</span></button>
        <button id="b-cam" onclick="cmd('cam')">Camera log <span class="key">C</span></button>
        <button id="b-ctrl" onclick="cmd('ctrl')">Servo log <span class="key">R</span></button>
        <button id="b-pid" onclick="cmd('pid')">PID log <span class="key">P</span></button>
        <button id="b-quit" class="danger" onclick="quitClick()">Stop runtime <span class="key">Q</span></button>
      </div>
      <p class="muted" style="margin:8px 0 0">Space = pause/resume balancing. Stop runtime disarms the servos and ends the program.</p>
    </div>

    <div class="card">
      <h2>Console</h2>
      <div id="log"></div>
    </div>
  </aside>
</main>

<script>
(() => {
  const $ = (id) => document.getElementById(id);
  const video = $("video"), videoMsg = $("video-msg");
  const mask = $("mask"), maskCard = $("mask-card");
  let connected = false, maskOn = false, logSince = 0, quitArmedUntil = 0;

  // ---- video (auto-reconnect) ----
  function startVideo() {
    video.src = "/stream.mjpg?t=" + Date.now();
  }
  video.onload = () => { videoMsg.style.display = "none"; };
  video.onerror = () => {
    videoMsg.style.display = "flex";
    videoMsg.textContent = "Video disconnected — retrying…";
    setTimeout(startVideo, 1500);
  };
  startVideo();

  function setMask(on) {
    if (on === maskOn) return;
    maskOn = on;
    maskCard.style.display = on ? "block" : "none";
    mask.src = on ? "/mask.mjpg?t=" + Date.now() : "";
  }

  // ---- status polling ----
  const fmt = (v, d = 1) => (typeof v === "number" && isFinite(v)) ? v.toFixed(d) : "—";
  function setOn(id, on) { $(id).classList.toggle("on", !!on); }

  async function poll() {
    try {
      const r = await fetch("/status", { cache: "no-store" });
      const s = await r.json();
      if (!connected) { connected = true; startVideo(); }
      $("conn").textContent = "connected"; $("conn").className = "pill ok";

      if (!s.running) {
        $("mode").textContent = "STOPPED"; $("mode").className = "pill bad";
      } else if (s.balancing) {
        $("mode").textContent = "BALANCING"; $("mode").className = "pill ok";
      } else {
        $("mode").textContent = "PAUSED (level)"; $("mode").className = "pill warn";
      }

      $("s-valid").textContent = s.valid ? "Yes" : "No";
      $("s-valid").style.color = s.valid ? "var(--ok)" : "var(--bad)";
      $("s-pos").textContent = `${fmt(s.x,0)}, ${fmt(s.y,0)}`;
      $("s-err").textContent = fmt(s.err_px, 1) + " px";
      $("s-theta").textContent = fmt(s.theta, 2) + "°";
      $("s-phi").textContent = fmt(s.phi, 0) + "°";
      $("s-loop").textContent = fmt(s.loop_hz, 0) + " Hz";
      $("fps").textContent = `video ${fmt(s.stream_fps,0)} fps · ${s.viewers||0} viewer(s)`;

      $("b-balance").textContent = s.balancing ? "Pause balancing (hold level)  [Space]" : "Resume balancing  [Space]";
      $("b-balance").classList.toggle("on", !s.balancing);
      const d = s.debug || {};
      setOn("b-overlay", d.overlay); setOn("b-help", d.help); setOn("b-master", d.master);
      setOn("b-mask", d.cam_mask); setOn("b-cam", d.cam); setOn("b-ctrl", d.ctrl); setOn("b-pid", d.pid);
      setMask(!!(d.master && d.cam_mask));
    } catch (e) {
      connected = false;
      $("conn").textContent = "disconnected"; $("conn").className = "pill bad";
    }
  }
  setInterval(poll, 300); poll();

  // ---- console log ----
  async function pollLog() {
    try {
      const r = await fetch("/log?since=" + logSince, { cache: "no-store" });
      const j = await r.json();
      if (j.lines && j.lines.length) {
        const el = $("log");
        const atBottom = el.scrollTop + el.clientHeight >= el.scrollHeight - 5;
        el.textContent += j.lines.join("\n") + "\n";
        if (el.textContent.length > 40000) el.textContent = el.textContent.slice(-30000);
        if (atBottom) el.scrollTop = el.scrollHeight;
      }
      if (typeof j.last === "number") logSince = j.last;
    } catch (e) {}
  }
  setInterval(pollLog, 1000); pollLog();

  // ---- commands ----
  window.cmd = async (c) => {
    try {
      const r = await fetch("/cmd", { method: "POST", headers: { "Content-Type": "application/json" },
                                     body: JSON.stringify({ cmd: c }) });
      await r.json();
    } catch (e) {}
    poll();
  };

  window.quitClick = () => {
    const b = $("b-quit");
    if (Date.now() < quitArmedUntil) {
      quitArmedUntil = 0; b.classList.remove("armed");
      b.firstChild.textContent = "Stop runtime ";
      cmd("quit");
    } else {
      quitArmedUntil = Date.now() + 3000; b.classList.add("armed");
      b.firstChild.textContent = "Click again to stop ";
      setTimeout(() => { if (Date.now() >= quitArmedUntil) { b.classList.remove("armed"); b.firstChild.textContent = "Stop runtime "; } }, 3100);
    }
  };

  window.snapshot = () => { window.location.href = "/snapshot.jpg"; };
  window.fullscreen = () => {
    const el = document.querySelector(".video-wrap");
    if (document.fullscreenElement) document.exitFullscreen(); else if (el.requestFullscreen) el.requestFullscreen();
  };

  // ---- keyboard shortcuts (same keys as the OpenCV window) ----
  const keymap = { o: "overlay", h: "help", t: "master", m: "mask", c: "cam", r: "ctrl", p: "pid", " ": "balance" };
  document.addEventListener("keydown", (e) => {
    if (e.ctrlKey || e.metaKey || e.altKey) return;
    const k = e.key.toLowerCase();
    if (k === "q") { quitClick(); return; }
    if (k === "f") { fullscreen(); return; }
    if (keymap[k]) { e.preventDefault(); cmd(keymap[k]); }
  });
})();
</script>
</body>
</html>
"""
