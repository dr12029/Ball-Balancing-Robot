# runtime/main.py (rewrite: fixed imports, correct init order, PID JSON only, live debug toggles)

import threading
import time
import cv2
import signal
import numpy as np
import os
import json
from pathlib import Path
from dataclasses import dataclass

from .camera import Camera
from .controller import RobotController
from .robotKinematics import RobotKinematics
from .PID import PIDcontroller
from .debug_overlay import draw_legend
from .webstream import WebStream, install_console_tee
from .netinfo import stream_urls

#-----------------------------
# FOR HEADLESS
#-----------------------------
HEADLESS = (os.environ.get("DISPLAY") is None) or (os.environ.get("SSH_CONNECTION") is not None)
# Optional override:
# export BALLBOT_HEADLESS=0 to force GUI
if os.environ.get("BALLBOT_HEADLESS") == "0":
    HEADLESS = False
if os.environ.get("BALLBOT_HEADLESS") == "1":
    HEADLESS = True

#-----------------------------
# WEB VIDEO STREAM (view + control from a laptop on the same Wi-Fi)
#-----------------------------
# Open http://<pi-ip>:8080 in a browser. Works in headless/SSH mode too.
#   BALLBOT_WEB=0           disable the web stream
#   BALLBOT_WEB_PORT=8080   port to listen on
#   BALLBOT_WEB_FPS=15      max video frame rate sent to the browser
#   BALLBOT_WEB_SCALE=3     upscale factor for the 200x150 camera image
#   BALLBOT_WEB_QUALITY=80  JPEG quality (lower = less Wi-Fi bandwidth)
WEB_ENABLED = os.environ.get("BALLBOT_WEB", "1") != "0"
WEB_PORT = int(os.environ.get("BALLBOT_WEB_PORT", "8080"))
WEB_FPS = float(os.environ.get("BALLBOT_WEB_FPS", "15"))
WEB_SCALE = max(1, int(os.environ.get("BALLBOT_WEB_SCALE", "3")))
WEB_QUALITY = int(os.environ.get("BALLBOT_WEB_QUALITY", "80"))

# Mirror print() output to the web page console (still goes to terminal/log as before)
console = install_console_tee() if WEB_ENABLED else None

# ----------------------------
# Debug flags + monitor
# ----------------------------

@dataclass
class DebugFlags:
    master: bool = False
    cam: bool = False
    cam_mask: bool = False
    ctrl: bool = False
    pid: bool = False
    help: bool = False
    overlay: bool = True


class DebugMonitor:
    def __init__(self):
        self.last_loop_print = 0.0
        self.last_pid_print = 0.0
        self.last_valid = None

    def loop_update(self, *, valid, x, y, elapsed_ms, sleep_ms, period_s=2.0):
        now = time.time()

        # Print immediately on validity changes
        if self.last_valid is None or valid != self.last_valid:
            print(f"[VISION] valid={valid} x={x} y={y}", flush=True)
            self.last_valid = valid
            self.last_loop_print = now
            return

        # Periodic heartbeat
        if now - self.last_loop_print >= period_s:
            print(
                f"[LOOP] valid={valid} x={x} y={y} elapsed={elapsed_ms:.1f}ms sleep={sleep_ms:.1f}ms",
                flush=True,
            )
            self.last_loop_print = now

    def pid_update(self, *, theta, phi, valid, period_s=0.5):
        now = time.time()
        if now - self.last_pid_print >= period_s:
            print(f"[PID] theta={theta:.2f} phi={phi:.1f} valid={valid}", flush=True)
            self.last_pid_print = now


dbg = DebugFlags()
mon = DebugMonitor()


# ----------------------------
# Camera & PID config (JSON) loader
# ----------------------------

REPO_ROOT = Path(__file__).resolve().parents[3]
PID_DEFAULTS = {"kp": 0.0063, "ki": 0.00005, "kd": 0.006025, "alpha": 0.65, "beta": 0.3}
PID_PATH = os.getenv("BALLBOT_PID", str(REPO_ROOT / "config" / "pid.json"))

CAM_DEFAULTS = {"target_x": 104.0, "target_y": 80.0}
CAM_PATH = os.getenv("BALLBOT_CAM", str(REPO_ROOT / "config" / "camera.json"))


def load_pid(path: str, defaults: dict) -> dict:
    p = Path(path)
    if not p.exists():
        print(f"[PID] file not found: {p} — using defaults", flush=True)
        return defaults.copy()
    try:
        data = json.loads(p.read_text())
        out = defaults.copy()
        for k in defaults.keys():
            if k in data:
                out[k] = float(data[k])
        return out
    except Exception as e:
        print(f"[PID] failed to read {p}: {e} — using defaults", flush=True)
        return defaults.copy()


def load_cam(path: str, defaults: dict) -> dict:
    p = Path(path)
    if not p.exists():
        return defaults.copy()
    try:
        data = json.loads(p.read_text())
        out = defaults.copy()
        for k in defaults.keys():
            if k in data:
                out[k] = float(data[k])
        return out
    except Exception as e:
        return defaults.copy()


# ----------------------------
# Initialize subsystems (order matters)
# ----------------------------

cam = Camera()
model = RobotKinematics()
robot = RobotController(model)   # calibration.json auto-loads inside controller
robot.arm()

pid_cfg = load_pid(PID_PATH, PID_DEFAULTS)
kp, ki, kd = pid_cfg["kp"], pid_cfg["ki"], pid_cfg["kd"]
alpha, beta = pid_cfg["alpha"], pid_cfg["beta"]

cam_cfg = load_cam(CAM_PATH, CAM_DEFAULTS)
x_t, y_t = (cam_cfg["target_x"], cam_cfg["target_y"])
x, y = x_t, y_t

print(f"[PID] kp={kp} ki={ki} kd={kd} alpha={alpha} beta={beta}", flush=True)
print(f"[CAM] Target setpoint: ({x_t}, {y_t})", flush=True)

PID = PIDcontroller(
    kp, ki, kd, alpha, beta,
    max_theta=model.maxtheta,
    conversion="tanh",
    camera_rotation_deg=cam_cfg.get("camera_rotation_deg", 0.0)
)

# Ensure subsystems start quiet (foreground keys toggle these)
cam.debug = False
cam.debug_mask = False
robot.debug = False


# ----------------------------
# Shared state / threads
# ----------------------------

latest_frame = None
frame_lock = threading.Lock()

preview_frame = None
preview_lock = threading.Lock()

running = True
mask_windows_open = False

# Live values for the web status panel
balancing = True          # False = hold the platform level (pause from the web page / Space)
last_valid = False
last_theta = 0.0
last_phi = 0.0
loop_hz = 0.0
start_time = time.time()


def _reset_pid_state():
    PID.prev_out_x = PID.prev_out_y = 0.0
    PID.prev_err_x = PID.prev_err_y = 0.0
    PID.sum_err_x = PID.sum_err_y = 0.0
    PID.last_time = None


def update_robot_pos(x_t, y_t, x, y, valid):
    global last_theta, last_phi
    if balancing:
        theta, phi = PID.pid((x_t, y_t), (x, y), valid=valid)
    else:
        theta, phi = 0.0, 0.0   # paused: hold platform level
    robot.Goto_N_time_spherical(theta, phi, 8.26)
    last_theta, last_phi = theta, phi

    if dbg.master and dbg.pid:
        mon.pid_update(theta=theta, phi=phi, valid=valid)


def capture():
    global latest_frame
    hz = 60
    period = 1.0 / hz

    while running:
        t0 = time.perf_counter()
        frame = cam.take_picture()
        with frame_lock:
            latest_frame = frame
        dt = time.perf_counter() - t0
        sleep_time = period - dt
        if sleep_time > 0:
            time.sleep(sleep_time)


def process():
    global x, y, preview_frame, last_valid, loop_hz
    hz = 50
    period = 1.0 / hz
    preview_div = 3  # ~16 fps preview (monitor + web stream)
    count = 0
    prev_start = None

    while running:
        loop_start = time.perf_counter()

        with frame_lock:
            frame_copy = None if latest_frame is None else latest_frame.copy()

        if frame_copy is None:
            time.sleep(0.001)
            continue

        # Vision
        x, y, valid = cam.coordinate(frame_copy)
        last_valid = valid

        # Control
        update_robot_pos(x_t, y_t, x, y, valid)

        # Loop rate (smoothed) for the status panel
        if prev_start is not None:
            inst = 1.0 / max(1e-6, loop_start - prev_start)
            loop_hz = inst if loop_hz == 0 else 0.9 * loop_hz + 0.1 * inst
        prev_start = loop_start

        elapsed = time.perf_counter() - loop_start
        sleep_time = period - elapsed

        # Preview handoff
        count += 1
        if count % preview_div == 0:
            with preview_lock:
                preview_frame = frame_copy.copy()

        # Loop debug
        if dbg.master and dbg.cam:
            mon.loop_update(
                valid=valid,
                x=x, y=y,
                elapsed_ms=elapsed * 1000,
                sleep_ms=max(sleep_time, 0) * 1000,
                period_s=2.0,
            )

        if sleep_time > 0:
            time.sleep(sleep_time)


# ----------------------------
# Commands (shared by keyboard in the OpenCV window and the web page)
# ----------------------------

DEBUG_SUBCMDS = ("cam", "mask", "ctrl", "pid")
KEYMAP = {
    ord("q"): "quit", ord("h"): "help", ord("o"): "overlay", ord("t"): "master",
    ord("c"): "cam", ord("m"): "mask", ord("r"): "ctrl", ord("p"): "pid",
    ord(" "): "balance",
}


def apply_command(cmd: str) -> dict:
    """Apply one control command. Returns a small dict for the web API."""
    global running, balancing

    if cmd == "quit":
        print("[INFO] Stop requested.", flush=True)
        running = False
        return {"ok": True}

    if cmd == "balance":
        balancing = not balancing
        if balancing:
            _reset_pid_state()   # start fresh, no stale integral/derivative
        print(f"[CTRL] balancing={'ON' if balancing else 'PAUSED (level)'}", flush=True)
        return {"ok": True, "balancing": balancing}

    if cmd == "help":
        dbg.help = not dbg.help
        print(f"[DEBUG] help={'ON' if dbg.help else 'OFF'}", flush=True)
    elif cmd == "overlay":
        dbg.overlay = not dbg.overlay
        print(f"[DEBUG] overlay={'ON' if dbg.overlay else 'OFF'}", flush=True)
    elif cmd == "master":
        dbg.master = not dbg.master
        print(f"[DEBUG] master={'ON' if dbg.master else 'OFF'}", flush=True)
        if not dbg.master:
            dbg.cam = dbg.cam_mask = dbg.ctrl = dbg.pid = False
            dbg.help = False
            cam.debug = cam.debug_mask = False
            robot.debug = False
    elif cmd in DEBUG_SUBCMDS:
        if not dbg.master:            # web buttons switch master on automatically
            dbg.master = True
            print("[DEBUG] master=ON", flush=True)
        if cmd == "cam":
            dbg.cam = not dbg.cam
            cam.debug = dbg.cam
        elif cmd == "mask":
            dbg.cam_mask = not dbg.cam_mask
            cam.debug_mask = dbg.cam_mask
        elif cmd == "ctrl":
            dbg.ctrl = not dbg.ctrl
            robot.debug = dbg.ctrl
        elif cmd == "pid":
            dbg.pid = not dbg.pid
        print(f"[DEBUG] {cmd}={'ON' if getattr(dbg, 'cam_mask' if cmd == 'mask' else cmd) else 'OFF'}", flush=True)
    else:
        return {"ok": False, "err": f"unknown command: {cmd!r}"}

    return {"ok": True}


# ----------------------------
# Web stream helpers
# ----------------------------

def _to_bgr(img):
    """Picamera2 'RGB888' arrays are already in OpenCV's BGR byte order.
    The USB backend converts BGR->RGB in take_picture(), so convert it back."""
    if img.ndim == 2:
        return cv2.cvtColor(img, cv2.COLOR_GRAY2BGR)
    if cam.backend == "usb":
        return cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
    return img.copy()


def render_web_frame():
    """Annotated, upscaled frame for the browser (does not touch the monitor preview)."""
    with preview_lock:
        pf = None if preview_frame is None else preview_frame.copy()
    if pf is None:
        return None

    S = WEB_SCALE
    img = _to_bgr(pf)
    if S > 1:
        img = cv2.resize(img, None, fx=S, fy=S, interpolation=cv2.INTER_LINEAR)

    def P(px, py):
        return int(round(px * S)), int(round(py * S))

    # Platform boundary used by the detector
    cv2.circle(img, P(cam.center_x, cam.center_y), int(cam.platform_radius * S), (90, 90, 90), 1, cv2.LINE_AA)

    # Target set-point (green)
    tx, ty = P(x_t, y_t)
    cv2.circle(img, (tx, ty), 4 * S, (0, 220, 0), 1, cv2.LINE_AA)
    cv2.drawMarker(img, (tx, ty), (0, 220, 0), cv2.MARKER_CROSS, 6 * S, 1, cv2.LINE_AA)

    # Ball (red crosshair when detected, grey when lost)
    bx, by = P(x, y)
    col = (0, 0, 255) if last_valid else (150, 150, 150)
    cv2.line(img, (bx - 10 * S, by), (bx + 10 * S, by), col, 2, cv2.LINE_AA)
    cv2.line(img, (bx, by - 10 * S), (bx, by + 10 * S), col, 2, cv2.LINE_AA)
    if last_valid:
        cv2.line(img, (tx, ty), (bx, by), (0, 200, 255), 1, cv2.LINE_AA)

    h, w = img.shape[:2]
    label = "BALANCING" if balancing else "PAUSED - LEVEL"
    if not last_valid:
        label += " | NO BALL"
    cv2.putText(img, label, (8, h - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1, cv2.LINE_AA)

    if dbg.overlay and (dbg.master or dbg.help):
        draw_legend(img, dbg)
    return img


def render_web_mask():
    if not (dbg.master and dbg.cam_mask):
        return None
    m = getattr(cam, "_dbg_mask", None)
    if m is None:
        return None
    return cv2.resize(m, None, fx=2, fy=2, interpolation=cv2.INTER_NEAREST)


def web_status() -> dict:
    vx, vy = float(x), float(y)
    return {
        "running": running,
        "balancing": balancing,
        "valid": bool(last_valid),
        "x": vx, "y": vy,
        "target_x": float(x_t), "target_y": float(y_t),
        "err_px": float(np.hypot(vx - x_t, vy - y_t)),
        "theta": float(last_theta), "phi": float(last_phi),
        "loop_hz": float(loop_hz),
        "uptime_s": round(time.time() - start_time, 1),
        "headless": HEADLESS,
        "camera_backend": cam.backend,
        "debug": {
            "master": dbg.master, "help": dbg.help, "overlay": dbg.overlay,
            "cam": dbg.cam, "cam_mask": dbg.cam_mask, "ctrl": dbg.ctrl, "pid": dbg.pid,
        },
    }


# ----------------------------
# Shutdown handling
# ----------------------------

def _request_shutdown(signum, frame):
    global running
    print(f"\n[INFO] Signal {signum} received. Shutting down...", flush=True)
    running = False


signal.signal(signal.SIGTERM, _request_shutdown)
signal.signal(signal.SIGINT, _request_shutdown)


# ----------------------------
# Run
# ----------------------------

threading.Thread(target=capture, daemon=True).start()
threading.Thread(target=process, daemon=True).start()
time.sleep(0.5)

web = None
if WEB_ENABLED:
    try:
        web = WebStream(
            get_frame=render_web_frame,
            get_mask=render_web_mask,
            get_status=web_status,
            on_command=apply_command,
            console=console,
            port=WEB_PORT,
            fps=WEB_FPS,
            quality=WEB_QUALITY,
        )
        web.start()
    except OSError as e:
        print(f"[WEB] Could not start web stream on port {WEB_PORT}: {e}", flush=True)
        web = None

print("=" * 60)
print("[INFO] Robot running. Keys: q=quit  t=master  h=help  o=overlay  space=pause", flush=True)
print("[INFO] When master ON: c=camera  m=mask  r=controller  p=pid", flush=True)
if web is not None:
    print("[WEB] Live video + controls — open on a laptop on the same Wi-Fi:", flush=True)
    for u in stream_urls(WEB_PORT):
        print(f"[WEB]   {u}", flush=True)
print("=" * 60, flush=True)

try:
    while running:
        # --- Only do OpenCV preview + key polling if GUI is available ---
        if not HEADLESS:
            with preview_lock:
                pf = None if preview_frame is None else preview_frame.copy()

            if pf is not None:
                cam.display_draw(pf, (x, y))
                if dbg.overlay and (dbg.master or dbg.help):
                    draw_legend(pf, dbg)
                cv2.imshow("Tracked Output", pf)

            key = cv2.waitKey(1) & 0xFF

            # mask windows logic only makes sense with GUI
            want_mask = (dbg.master and dbg.cam_mask)
            if want_mask:
                if not mask_windows_open:
                    cv2.namedWindow("mask_dilated", cv2.WINDOW_NORMAL)
                    cv2.namedWindow("grey", cv2.WINDOW_NORMAL)
                    mask_windows_open = True

                m = getattr(cam, "_dbg_mask", None)
                g = getattr(cam, "_dbg_gray", None)
                if m is not None:
                    cv2.imshow("mask_dilated", m)
                if g is not None:
                    cv2.imshow("grey", g)
            else:
                if mask_windows_open:
                    cv2.destroyWindow("mask_dilated")
                    cv2.destroyWindow("grey")
                    mask_windows_open = False

            # handle keys (same commands as the web page buttons)
            cmd = KEYMAP.get(key)
            if cmd in DEBUG_SUBCMDS and not dbg.master:
                cmd = None   # keyboard keeps the old rule: c/m/r/p only work with master ON
            if cmd == "quit":
                break
            if cmd:
                apply_command(cmd)

        else:
            # Headless mode: no imshow / no waitKey.
            # Keep the robot running; the web page (if enabled) is the viewer.
            time.sleep(0.25)

except KeyboardInterrupt:
    print("\n[INFO] Ctrl+C received. Exiting...", flush=True)


finally:
    running = False
    time.sleep(0.05)
    if web is not None:
        web.stop()
    if not HEADLESS:
        try:
            cv2.destroyAllWindows()
        except Exception:
            pass
    robot.disarm()
    cam.terminate()
    print("[INFO] Robot disarmed. Camera closed. Bye.", flush=True)
