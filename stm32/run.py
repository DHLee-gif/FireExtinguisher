"""STM32 link process: new line / LiDAR / fire packets -> STM32 over USB serial (Nucleo ST-LINK).

The STM32 decides how to drive; this process only forwards packets (docs/stm32_link.md).
It never exits because the board is missing: it keeps retrying the port, so the other
processes are not stopped by main.py. Text the STM32 prints is shown here with [stm32].

Web dashboard (webbridge/run.py): the text the STM32 prints is also read into the shared value
"car" (stm32/carstate.py), "?" is sent every status_poll_s so the state stays right, and a
command the web leaves in the shared value "web_cmd" (e.g. "M 1") is written to the board.

usage: stm32/run.py [--port DEV] [--show SECONDS]
  --show 1   every second send "P" so the STM32 prints the packets it received (for testing)
"""

from __future__ import annotations

import argparse
import glob
import signal
import sys
import time
import tomllib
from pathlib import Path

import serial

from carstate import CarState
from common.valuebus import DEFAULT_FOLDER, read_value, write_value
from link import PacketPicker

CONFIG_PATH = Path(__file__).resolve().parent / "config.toml"
RETRY_S = 1.0
STATS_S = 10.0
POLL_S = 0.005  # Line packets come at 15 Hz; checking every 5 ms adds at most 5 ms of delay.
CAR_WRITE_S = 0.5   # how often the "car" value is refreshed for the web
WEB_CMD_S = 0.1     # how often to look for a command from the web
WEB_CMD_MAX_AGE_S = 10.0  # an older web command is not sent (it was meant for another moment)
QUIET_S = 0.5       # after our own "?", hide its reply lines from the screen (still parsed)


def load_config(path: Path = CONFIG_PATH) -> dict:
    return tomllib.loads(path.read_text(encoding="utf-8"))


def find_port(setting: str) -> str | None:
    """"auto": the Nucleo's ST-LINK by its stable name, else the first ttyACM."""
    if setting != "auto":
        return setting
    for pattern in ("/dev/serial/by-id/*STLink*", "/dev/serial/by-id/*STM32*", "/dev/ttyACM*"):
        found = sorted(glob.glob(pattern))
        if found:
            return found[0]
    return None


class Console:
    """Print what the STM32 sends, one line at a time, and give each line to on_line."""

    def __init__(self, on_line=None) -> None:
        self.buffer = b""
        self.on_line = on_line
        self.quiet_until = 0.0  # replies to our own "?" are not printed until then

    def feed(self, data: bytes) -> None:
        self.buffer += data
        *lines, self.buffer = self.buffer.replace(b"\r", b"").split(b"\n")
        for line in lines:
            text = line.decode("utf-8", errors="replace").strip()
            if not text or text == ">":
                continue
            if self.on_line is not None:
                self.on_line(text)
            if time.monotonic() < self.quiet_until and not text.startswith(("[M]", "STOP", "OK", "ERR")):
                continue
            print(f"[stm32] {text}", file=sys.stderr)


def new_web_command(last_seq):
    """(seq, text) of a web command not sent yet, else (last_seq, None)."""
    command = read_value("web_cmd", WEB_CMD_MAX_AGE_S)
    if not command or command.get("seq") == last_seq:
        return last_seq, None
    return command.get("seq"), str(command.get("text", "")).strip() or None


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--port", help="serial device (default: config.toml port)")
    parser.add_argument("--show", type=float, default=0.0, help="send P every SECONDS (0 = off)")
    args = parser.parse_args()
    config = load_config()
    stopping = False

    def request_stop(*_):
        nonlocal stopping
        stopping = True

    signal.signal(signal.SIGTERM, request_stop)
    signal.signal(signal.SIGINT, request_stop)

    picker = PacketPicker(DEFAULT_FOLDER, config["sources"], config["max_delay_ms"])
    car = CarState()
    console = Console(on_line=car.feed_line)
    status_poll_s = float(config.get("status_poll_s", 3.0))
    web_seq, _ = new_web_command(None)  # a command left from before this start is not sent
    port = None
    next_try = next_stats = next_show = time.monotonic()
    next_car = next_web = next_poll = time.monotonic()
    warned = False
    while not stopping:
        now = time.monotonic()
        if port is None:
            if now < next_try:
                time.sleep(POLL_S)
                continue
            next_try = now + RETRY_S
            device = find_port(args.port or config["port"])
            try:
                if device is None:
                    raise serial.SerialException("no STM32 serial device")
                port = serial.Serial(device, config["baud"], timeout=0, write_timeout=0.1)
            except serial.SerialException as error:
                if not warned:
                    print(f"[stm32] waiting for the board: {error}", file=sys.stderr)
                    warned = True
                continue
            print(f"[stm32] connected {device} {config['baud']} bps", file=sys.stderr)
            warned = False
            picker.poll()  # Skip what piled up while disconnected: send only new packets.
            continue
        try:
            for packet in picker.poll():
                port.write(packet)
            if args.show and now >= next_show:
                next_show = now + args.show
                port.write(b"P\r\n")
            if status_poll_s > 0 and now >= next_poll:  # keeps the web state right (mission, water)
                next_poll = now + status_poll_s
                port.write(b"?\r\n")
                console.quiet_until = now + QUIET_S
            if now >= next_web:
                next_web = now + WEB_CMD_S
                web_seq, text = new_web_command(web_seq)
                if text:
                    print(f"[stm32] web -> {text}", file=sys.stderr)
                    port.write(text.encode("ascii", errors="ignore") + b"\r\n")
            waiting = port.in_waiting
            if waiting:
                console.feed(port.read(waiting))
        except (serial.SerialException, OSError) as error:  # Unplugged: retry, keep the rest running.
            print(f"[stm32] lost the port: {error}", file=sys.stderr)
            port.close()
            port = None
            continue
        if now >= next_car:
            next_car = now + CAR_WRITE_S
            write_value("car", car.snapshot(), time.monotonic_ns())
        if now >= next_stats:
            next_stats = now + STATS_S
            print(f"[stm32] {picker.stats.text()}", file=sys.stderr)
        time.sleep(POLL_S)
    if port is not None:
        port.close()
    print(f"[stm32] stopped: {picker.stats.text()}", file=sys.stderr)
    return 0


if __name__ == "__main__":
    sys.exit(main())
