"""Connect the car to the web dashboard (web/, Flask). Runs on the Raspberry Pi.

1. Camera video for the browser: http://<pi>:8000/stream.mjpg (MJPEG, from common/framebus.py)
2. Car -> web: heartbeat (action, water), status log, fire events with before/after photos, water log.
   The car state comes from stm32/run.py (shared value "car", parsed from the STM32 text).
3. Web -> car: GET /api/command (start/stop/return/resume) -> shared value "web_cmd" -> stm32/run.py.

The web server or its DB may be down: then this keeps the video running and retries quietly.

usage: webbridge/run.py [--server http://IP:5000]
"""

from __future__ import annotations

import argparse
import json
import signal
import sys
import threading
import time
import tomllib
import urllib.error
import urllib.request
import uuid
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import cv2

from common.framebus import read_frame
from common.valuebus import read_value, write_value

CONFIG_PATH = Path(__file__).resolve().parent / "config.toml"
CAR_MAX_AGE_S = 3.0      # older "car" value = stm32/run.py or the board is gone
FRAME_MAX_AGE_S = 2.0
LOOP_S = 0.1


def load_config(path: Path = CONFIG_PATH) -> dict:
    return tomllib.loads(path.read_text(encoding="utf-8"))


def log(message: str) -> None:
    print(f"[web] {message}", file=sys.stderr, flush=True)


# ---------------- video ----------------

class JpegCache:
    """Encode the newest camera frame once, however many browsers watch."""

    def __init__(self, width: int, quality: int) -> None:
        self.width, self.quality = width, quality
        self.lock = threading.Lock()
        self.captured_ns = None
        self.jpeg = None

    def latest(self) -> tuple[int | None, bytes | None]:
        with self.lock:
            frame = read_frame(FRAME_MAX_AGE_S, after_ns=self.captured_ns)
            if frame is not None:
                image = frame.image
                height, width = image.shape[:2]
                if width > self.width:
                    image = cv2.resize(image, (self.width, round(height * self.width / width)),
                                       interpolation=cv2.INTER_AREA)
                ok, data = cv2.imencode(".jpg", image, [cv2.IMWRITE_JPEG_QUALITY, self.quality])
                if ok:
                    self.captured_ns, self.jpeg = frame.captured_ns, data.tobytes()
            return self.captured_ns, self.jpeg


def make_handler(cache: JpegCache, fps: float, stopping: threading.Event):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *_):  # no line per request
            pass

        def do_GET(self):
            path = self.path.split("?")[0]
            if path == "/stream.mjpg":
                self.stream()
            elif path == "/snapshot.jpg":
                _, jpeg = cache.latest()
                if jpeg is None:
                    self.send_error(503, "no camera frame")
                    return
                self.send_response(200)
                self.send_header("Content-Type", "image/jpeg")
                self.send_header("Content-Length", str(len(jpeg)))
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                self.wfile.write(jpeg)
            elif path == "/":
                body = b'<html><body style="margin:0;background:#111"><img src="/stream.mjpg" style="width:100%"></body></html>'
                self.send_response(200)
                self.send_header("Content-Type", "text/html")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)
            else:
                self.send_error(404)

        def stream(self):
            self.send_response(200)
            self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
            self.send_header("Cache-Control", "no-store")
            self.send_header("Access-Control-Allow-Origin", "*")
            self.end_headers()
            sent_ns = None
            try:
                while not stopping.is_set():
                    captured_ns, jpeg = cache.latest()
                    if jpeg is not None and captured_ns != sent_ns:
                        sent_ns = captured_ns
                        self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: "
                                         + str(len(jpeg)).encode() + b"\r\n\r\n" + jpeg + b"\r\n")
                    time.sleep(1.0 / fps)
            except (BrokenPipeError, ConnectionResetError):
                pass  # the browser closed the page

    return Handler


# ---------------- web API ----------------

class Api:
    def __init__(self, server: str, device_id: int, timeout_s: float) -> None:
        self.server = server.rstrip("/")
        self.device_id = device_id
        self.timeout_s = timeout_s

    def call(self, method: str, path: str, data: dict | None = None,
             image: bytes | None = None) -> dict:
        data = {"device_id": self.device_id, **(data or {})}
        if image is None:
            body = json.dumps(data).encode()
            content_type = "application/json"
        else:  # multipart form with the photo (web/api.py reads request.form + request.files)
            boundary = uuid.uuid4().hex
            parts = []
            for key, value in data.items():
                if value is not None:
                    parts.append(f'--{boundary}\r\nContent-Disposition: form-data; name="{key}"\r\n\r\n'
                                 f"{value}\r\n".encode())
            parts.append(f'--{boundary}\r\nContent-Disposition: form-data; name="image"; filename="car.jpg"\r\n'
                         f"Content-Type: image/jpeg\r\n\r\n".encode() + image + b"\r\n")
            parts.append(f"--{boundary}--\r\n".encode())
            body = b"".join(parts)
            content_type = f"multipart/form-data; boundary={boundary}"
        request = urllib.request.Request(self.server + path, data=body if method != "GET" else None,
                                         method=method, headers={"Content-Type": content_type})
        try:
            with urllib.request.urlopen(request, timeout=self.timeout_s) as response:
                return json.loads(response.read() or b"{}")
        except urllib.error.HTTPError as error:
            detail = error.read().decode("utf-8", errors="replace")[:200]
            raise RuntimeError(f"{method} {path} -> {error.code} {detail}") from None


class Bridge:
    """Turns car events into web API calls and web commands into STM32 commands."""

    def __init__(self, api: Api, commands: dict, cache: JpegCache) -> None:
        self.api = api
        self.commands = commands
        self.cache = cache
        self.last_seq = None      # car events already handled
        self.event_id = None      # web fire_log id of the fire being handled
        self.cmd_seq = int(time.time())  # new each start, so stm32/run.py never skips a command
        self.last_error = None

    def report(self, error: Exception | None) -> None:
        text = str(error) if error else None
        if text != self.last_error:
            log(f"web error: {text}" if text else "web connected")
            self.last_error = text

    def photo(self) -> bytes | None:
        return self.cache.latest()[1]

    def heartbeat(self, car: dict) -> None:
        self.api.call("POST", "/api/heartbeat",
                      {"action": car["action"], "water_level": car.get("water_percent")})

    def poll_command(self) -> None:
        command = self.api.call("GET", "/api/command").get("command")
        if not command:
            return
        text = self.commands.get(command)
        if not text:
            log(f"command {command!r} has no STM32 command (config.toml [commands])")
            return
        self.cmd_seq += 1
        write_value("web_cmd", {"seq": self.cmd_seq, "text": text}, time.monotonic_ns())
        log(f"command {command} -> STM32 {text!r}")

    def status(self, level: str, code: str, message: str) -> None:
        self.api.call("POST", "/api/status", {"level": level, "code": code, "message": message})

    def water(self, percent, action: str | None) -> None:
        self.api.call("POST", "/api/water", {"water_level": percent, "action": action})

    def handle(self, event: dict, car: dict) -> None:
        kind = event["kind"]
        log(f"car event: {kind}")
        if kind == "mission_start":
            self.status("normal", "PATROL_START", "자율 순찰 시작")
            self.water(car.get("water_percent"), None)
        elif kind == "mission_off":
            self.status("normal", "MISSION_OFF", f"자율 주행 종료 ({event.get('reason', '')})")
        elif kind == "fire_found":
            photo = self.photo()
            if photo is None:
                self.status("warning", "FIRE_DETECTED", "화재 감지 (사진 없음)")
                return
            self.event_id = self.api.call("POST", "/api/fire", {}, image=photo).get("event_id")
            self.status("warning", "FIRE_DETECTED", f"화재 감지 (event #{self.event_id})")
        elif kind == "spray" and self.event_id:
            self.api.call("POST", f"/api/fire/{self.event_id}/spray",
                          {"duration_ms": event.get("duration_ms")})
        elif kind in ("fire_out", "fire_failed"):
            done = kind == "fire_out"
            if self.event_id:
                photo = self.photo()
                if photo is not None:
                    self.api.call("POST", f"/api/fire/{self.event_id}/image", {}, image=photo)
                self.api.call("PUT", f"/api/fire/{self.event_id}",
                              {"status": "extinguished" if done else "failed"})
            self.water(car.get("water_percent"), None)  # water left after the sprays
            if done:
                self.status("normal", "FIRE_EXTINGUISHED", f"진화 완료 (event #{self.event_id})")
            else:
                self.status("error", "FIRE_FAILED", f"3번 뿌려도 꺼지지 않음 (event #{self.event_id})")
            self.event_id = None
        elif kind == "water_empty":
            self.water(0, "low")
            self.status("warning", "WATER_LOW", "물 부족 → 기지로 귀소")
            self.water(0, "homing")
        elif kind == "refilled":
            self.water(100, "refilled")
            self.status("normal", "REFILL_DONE", "급수 완료")
        elif kind == "link_lost":
            self.status("warning", "PI_LINK_LOST", "라즈베리파이 연결 끊김 → 일시 정지")
        elif kind == "link_back":
            self.status("normal", "PI_LINK_BACK", "라즈베리파이 연결 복구 → 재개")

    def new_events(self, car: dict) -> list[dict]:
        events = car.get("events", [])
        newest = events[-1]["seq"] if events else 0
        if self.last_seq is None or newest < self.last_seq:  # first look, or stm32/run.py restarted
            self.last_seq = newest
            return []
        fresh = [e for e in events if e["seq"] > self.last_seq]
        self.last_seq = newest
        return fresh

    def step(self, car: dict | None, do_heartbeat: bool, do_command: bool) -> None:
        try:
            called = False
            if car is not None:
                for event in self.new_events(car):
                    self.handle(event, car)
                    called = True
                if do_heartbeat:
                    self.heartbeat(car)
                    called = True
            if do_command:
                self.poll_command()
                called = True
            if called:
                self.report(None)
        except (OSError, RuntimeError, ValueError) as error:  # server down, DB down, bad reply
            self.report(error)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--server", help="web server, e.g. http://192.168.0.10:5000 (default: config.toml)")
    args = parser.parse_args()
    config = load_config()
    stopping = threading.Event()
    signal.signal(signal.SIGTERM, lambda *_: stopping.set())
    signal.signal(signal.SIGINT, lambda *_: stopping.set())

    cache = JpegCache(config["jpeg_width"], config["jpeg_quality"])
    httpd = ThreadingHTTPServer(("0.0.0.0", config["mjpeg_port"]),
                                make_handler(cache, config["mjpeg_fps"], stopping))
    httpd.daemon_threads = True
    threading.Thread(target=httpd.serve_forever, daemon=True).start()
    server = args.server or config["server_url"]
    log(f"video http://<this pi>:{config['mjpeg_port']}/stream.mjpg | web server {server}")

    bridge = Bridge(Api(server, config["device_id"], config["http_timeout_s"]), config["commands"], cache)
    next_heartbeat = next_command = time.monotonic()
    while not stopping.is_set():
        now = time.monotonic()
        do_heartbeat = now >= next_heartbeat
        do_command = now >= next_command
        if do_heartbeat:
            next_heartbeat = now + config["heartbeat_s"]
        if do_command:
            next_command = now + config["command_poll_s"]
        car = read_value("car", CAR_MAX_AGE_S)  # None: no board, so no heartbeat (web shows offline)
        if car is not None or do_command:
            bridge.step(car, do_heartbeat, do_command)
        time.sleep(LOOP_S)
    httpd.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
