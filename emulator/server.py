#!/usr/bin/env python3
"""Local HTTP launcher + Virtual Freenove Hexapod V3 TCP Protocol Bridge.

Usage:
    python emulator/server.py
    python emulator/server.py --http-port 8080 --tcp-port 65535
    python emulator/server.py --no-browser --no-tcp

Once running, you can also connect existing Freenove tools to the 3D emulator:
    python tools/live_stats.py --host 127.0.0.1
"""

from __future__ import annotations

import argparse
import functools
import http.server
import json
import os
import socket
import socketserver
import sys
import threading
import time
import webbrowser
from pathlib import Path

# Freenove binary protocol constants (from FNHROrders.h)
TRANS_START = 128
TRANS_END = 129

REQ_ECHO = 0
RESP_ECHO = 1
REQ_SUPPLY_VOLTAGE = 10
RESP_SUPPLY_VOLTAGE = 11
REQ_TELEMETRY = 12
RESP_TELEMETRY = 13
REQ_CHANGE_IO = 20
ORDER_START = 21
REQ_ACTION_GROUP = 22
ORDER_DONE = 23
REQ_MOVE_LEG = 30
REQ_CALIBRATE = 32

REQ_INSTALL_STATE = 64
REQ_CALIBRATE_STATE = 66
REQ_BOOT_STATE = 68
REQ_CALIBRATE_VERIFY = 70

REQ_CRAWL_FORWARD = 80
REQ_CRAWL_BACKWARD = 82
REQ_CRAWL_LEFT = 84
REQ_CRAWL_RIGHT = 86
REQ_TURN_LEFT = 88
REQ_TURN_RIGHT = 90
REQ_ACTIVE_MODE = 92
REQ_SLEEP_MODE = 94
REQ_SWITCH_MODE = 96

REQ_CRAWL = 110
REQ_CHANGE_BODY_HEIGHT = 112
REQ_MOVE_BODY = 114
REQ_ROTATE_BODY = 116
REQ_TWIST_BODY = 118

SIMPLE_BLOCKING_MAP = {
    REQ_INSTALL_STATE: "installState",
    REQ_CALIBRATE_STATE: "calibrateState",
    REQ_BOOT_STATE: "resetAndSleep",
    REQ_CALIBRATE_VERIFY: "calibrateState",
    REQ_CRAWL_FORWARD: "crawlForward",
    REQ_CRAWL_BACKWARD: "crawlBackward",
    REQ_CRAWL_LEFT: "crawlLeft",
    REQ_CRAWL_RIGHT: "crawlRight",
    REQ_TURN_LEFT: "turnLeft",
    REQ_TURN_RIGHT: "turnRight",
    REQ_ACTIVE_MODE: "activeMode",
    REQ_SLEEP_MODE: "sleepMode",
    REQ_SWITCH_MODE: "switchMode",
}


def clamp_int(value: float, lo: int, hi: int) -> int:
    iv = int(round(value))
    return lo if iv < lo else hi if iv > hi else iv


class EmulatorBridgeState:
    """Thread-safe shared state between the HTTP API and TCP protocol server."""

    def __init__(self, tcp_port: int | None) -> None:
        self.tcp_port = tcp_port
        self.lock = threading.Lock()
        self.last_browser_sync = 0.0
        self.telemetry = {
            "voltage": 7.95,
            "powerOn": 1,
            "state": 2,       # Boot
            "activeMode": 0,  # Sleep
            "bodyLift": 25,
            "legZ": [0, 0, 0, 0, 0, 0],
            "u3": 5.05,
            "u4": 5.04,
            "railFault": 0,
            "busy": False,
        }
        self._next_cmd_id = 1
        self._pending_commands: list[dict] = []
        self._done_events: dict[int, threading.Event] = {}

    def browser_connected(self) -> bool:
        with self.lock:
            return (time.monotonic() - self.last_browser_sync) < 2.0

    def update_from_browser(self, payload: dict) -> list[dict]:
        with self.lock:
            self.last_browser_sync = time.monotonic()
            for k in (
                "voltage", "powerOn", "state", "activeMode",
                "bodyLift", "legZ", "u3", "u4", "railFault", "busy",
            ):
                if k in payload:
                    self.telemetry[k] = payload[k]
            cmds = self._pending_commands
            self._pending_commands = []
            return cmds

    def enqueue_for_browser(
        self, cmd_type: str, params: dict | None = None, wait_done: bool = False
    ) -> tuple[int | None, threading.Event | None]:
        with self.lock:
            if (time.monotonic() - self.last_browser_sync) >= 2.0:
                return None, None
            cmd_id = self._next_cmd_id
            self._next_cmd_id += 1
            ev = threading.Event() if wait_done else None
            if ev is not None:
                self._done_events[cmd_id] = ev
            self._pending_commands.append({
                "id": cmd_id,
                "type": cmd_type,
                "params": params or {},
            })
            return cmd_id, ev

    def mark_done(self, cmd_id: int) -> None:
        with self.lock:
            ev = self._done_events.pop(cmd_id, None)
            if ev is not None:
                ev.set()

    def clear_done_event(self, cmd_id: int | None) -> None:
        if cmd_id is None:
            return
        with self.lock:
            self._done_events.pop(cmd_id, None)

    def build_telemetry_frame(self) -> bytes:
        with self.lock:
            t = dict(self.telemetry)
            leg_z = list(t.get("legZ", [0] * 6))[:6]
        while len(leg_z) < 6:
            leg_z.append(0)
        v_int = clamp_int(float(t.get("voltage", 7.95)) * 100.0, 0, 16383)
        u3_int = clamp_int(float(t.get("u3", 5.05)) * 100.0, 0, 16383)
        u4_int = clamp_int(float(t.get("u4", 5.04)) * 100.0, 0, 16383)
        payload = [
            TRANS_START,
            RESP_TELEMETRY,
            v_int // 128,
            v_int % 128,
            1 if t.get("powerOn", 1) else 0,
            clamp_int(t.get("state", 2), 0, 127),
            1 if t.get("activeMode", 0) else 0,
            clamp_int(t.get("bodyLift", 25), 0, 127),
            *[clamp_int(z + 64, 0, 127) for z in leg_z],
            u3_int // 128,
            u3_int % 128,
            u4_int // 128,
            u4_int % 128,
            int(t.get("railFault", 0)) & 0x03,
            TRANS_END,
        ]
        return bytes(payload)

    def build_voltage_frame(self) -> bytes:
        with self.lock:
            v_int = clamp_int(float(self.telemetry.get("voltage", 7.95)) * 100.0, 0, 16383)
        return bytes([TRANS_START, RESP_SUPPLY_VOLTAGE, v_int // 128, v_int % 128, TRANS_END])


def make_http_handler(bridge: EmulatorBridgeState, directory: str):
    class EmulatorHTTPHandler(http.server.SimpleHTTPRequestHandler):
        def __init__(self, *args, **kwargs):
            super().__init__(*args, directory=directory, **kwargs)

        def log_message(self, format: str, *args) -> None:
            # Keep terminal output quiet unless debugging
            pass

        def _send_json(self, obj: dict, status: int = 200) -> None:
            body = json.dumps(obj).encode("utf-8")
            self.send_response(status)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self) -> None:
            path = self.path.split("?", 1)[0]
            if path == "/api/info":
                self._send_json({"ok": True, "tcpPort": bridge.tcp_port})
                return
            super().do_GET()

        def do_POST(self) -> None:
            path = self.path.split("?", 1)[0]
            try:
                length = int(self.headers.get("Content-Length", "0"))
            except ValueError:
                self._send_json({"error": "invalid content-length"}, status=400)
                return
            if length < 0 or length > 1_048_576:
                self._send_json({"error": "invalid content-length"}, status=400)
                return
            raw = self.rfile.read(length) if length > 0 else b"{}"
            try:
                data = json.loads(raw.decode("utf-8"))
            except (UnicodeDecodeError, json.JSONDecodeError):
                self._send_json({"error": "invalid json"}, status=400)
                return

            if path == "/api/sync":
                commands = bridge.update_from_browser(data)
                self._send_json({"commands": commands})
                return
            if path == "/api/done":
                cmd_id = data.get("id")
                if isinstance(cmd_id, int):
                    bridge.mark_done(cmd_id)
                self._send_json({"ok": True})
                return
            self._send_json({"error": "not found"}, status=404)

    return EmulatorHTTPHandler


class VirtualHexapodTCPServer(socketserver.ThreadingTCPServer):
    allow_reuse_address = True
    daemon_threads = True

    def __init__(self, server_address, bridge: EmulatorBridgeState):
        self.bridge = bridge
        super().__init__(server_address, VirtualHexapodTCPHandler)


class VirtualHexapodTCPHandler(socketserver.BaseRequestHandler):
    def handle(self) -> None:
        bridge: EmulatorBridgeState = self.server.bridge  # type: ignore[attr-defined]
        buf = bytearray()
        self.request.settimeout(1.0)
        while True:
            try:
                chunk = self.request.recv(128)
            except socket.timeout:
                continue
            except OSError:
                break
            if not chunk:
                break
            buf.extend(chunk)
            while True:
                start = buf.find(bytes([TRANS_START]))
                if start == -1:
                    buf.clear()
                    break
                end = buf.find(bytes([TRANS_END]), start + 1)
                if end == -1:
                    if start > 0:
                        del buf[:start]
                    break
                frame = bytes(buf[start + 1 : end])
                del buf[: end + 1]
                if frame:
                    self._handle_frame(frame, bridge)

    def _send(self, data: bytes) -> None:
        try:
            self.request.sendall(data)
        except OSError:
            pass

    def _handle_frame(self, frame: bytes, bridge: EmulatorBridgeState) -> None:
        order = frame[0]

        if order == REQ_ECHO:
            self._send(bytes([TRANS_START, RESP_ECHO, TRANS_END]))
            return
        if order == REQ_SUPPLY_VOLTAGE:
            self._send(bridge.build_voltage_frame())
            return
        if order == REQ_TELEMETRY:
            self._send(bridge.build_telemetry_frame())
            return
        if order == REQ_CHANGE_IO:
            self._send(bytes([TRANS_START, ORDER_DONE, TRANS_END]))
            return
        if order == REQ_ACTION_GROUP and len(frame) >= 2:
            bridge.enqueue_for_browser("setActionGroup", {"group": frame[1]})
            self._send(bytes([TRANS_START, ORDER_DONE, TRANS_END]))
            return
        if order == REQ_MOVE_LEG and len(frame) >= 5:
            bridge.enqueue_for_browser(
                "moveLeg",
                {"leg": frame[1], "dx": frame[2] - 64, "dy": frame[3] - 64, "dz": frame[4] - 64},
            )
            self._send(bytes([TRANS_START, ORDER_DONE, TRANS_END]))
            return
        if order == REQ_CALIBRATE:
            self._send(bytes([TRANS_START, ORDER_DONE, TRANS_END]))
            return

        # Blocking orders: reply orderStart immediately, wait for browser completion (if connected), then reply orderDone
        cmd_type = None
        params: dict = {}

        if order in SIMPLE_BLOCKING_MAP:
            cmd_type = SIMPLE_BLOCKING_MAP[order]
        elif order == REQ_CRAWL and len(frame) >= 4:
            cmd_type = "crawl"
            params = {"x": frame[1] - 64, "y": frame[2] - 64, "angle": frame[3] - 64}
        elif order == REQ_CHANGE_BODY_HEIGHT and len(frame) >= 2:
            cmd_type = "changeBodyHeight"
            params = {"height": frame[1] - 64}
        elif order == REQ_MOVE_BODY and len(frame) >= 4:
            cmd_type = "moveBody"
            params = {"x": frame[1] - 64, "y": frame[2] - 64, "z": frame[3] - 64}
        elif order == REQ_ROTATE_BODY and len(frame) >= 4:
            cmd_type = "rotateBody"
            params = {"x": frame[1] - 64, "y": frame[2] - 64, "z": frame[3] - 64}
        elif order == REQ_TWIST_BODY and len(frame) >= 7:
            cmd_type = "twistBody"
            params = {
                "xMove": frame[1] - 64,
                "yMove": frame[2] - 64,
                "zMove": frame[3] - 64,
                "xRotate": frame[4] - 64,
                "yRotate": frame[5] - 64,
                "zRotate": frame[6] - 64,
            }

        if cmd_type is not None:
            self._send(bytes([TRANS_START, ORDER_START, TRANS_END]))
            cmd_id, ev = bridge.enqueue_for_browser(cmd_type, params, wait_done=True)
            try:
                if ev is not None:
                    ev.wait(timeout=8.0)
            finally:
                bridge.clear_done_event(cmd_id)
            self._send(bytes([TRANS_START, ORDER_DONE, TRANS_END]))


def create_servers(
    host: str = "127.0.0.1",
    http_port: int = 8080,
    tcp_port: int | None = 65535,
    directory: str | None = None,
):
    emu_dir = directory or str(Path(__file__).resolve().parent)
    bridge = EmulatorBridgeState(tcp_port=tcp_port)

    handler_cls = make_http_handler(bridge, emu_dir)
    http_server_obj = http.server.ThreadingHTTPServer((host, http_port), handler_cls)

    tcp_server_obj = None
    if tcp_port is not None:
        tcp_server_obj = VirtualHexapodTCPServer((host, tcp_port), bridge)
        bridge.tcp_port = tcp_server_obj.server_address[1]

    return http_server_obj, tcp_server_obj, bridge


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Freenove Hexapod V3 3D Emulator Server")
    parser.add_argument("--host", default="127.0.0.1", help="Bind address (default: 127.0.0.1)")
    parser.add_argument("--http-port", type=int, default=8080, help="HTTP port for 3D UI (default: 8080)")
    parser.add_argument("--tcp-port", type=int, default=65535, help="Virtual hexapod TCP port (default: 65535)")
    parser.add_argument("--no-tcp", action="store_true", help="Disable virtual TCP protocol bridge")
    parser.add_argument("--no-browser", action="store_true", help="Do not auto-open browser")
    args = parser.parse_args(argv)

    tcp_port = None if args.no_tcp else args.tcp_port
    try:
        http_srv, tcp_srv, _ = create_servers(args.host, args.http_port, tcp_port)
    except OSError as exc:
        print(f"Failed to start server: {exc}", file=sys.stderr)
        return 1

    http_thread = threading.Thread(target=http_srv.serve_forever, daemon=True)
    http_thread.start()

    tcp_thread = None
    if tcp_srv is not None:
        tcp_thread = threading.Thread(target=tcp_srv.serve_forever, daemon=True)
        tcp_thread.start()

    url = f"http://{args.host}:{http_srv.server_address[1]}/"
    print(f"Freenove Hexapod V3 3D Emulator running at {url}")
    if tcp_srv is not None:
        print(f"Virtual Freenove TCP protocol listening on {args.host}:{tcp_srv.server_address[1]}")
        print(f"  Tip: python tools/live_stats.py --host {args.host}")
    print("Press Ctrl+C to stop.")

    if not args.no_browser:
        webbrowser.open(url)

    try:
        while True:
            time.sleep(0.5)
    except KeyboardInterrupt:
        print("\nShutting down emulator...")
    finally:
        http_srv.shutdown()
        http_srv.server_close()
        if tcp_srv is not None:
            tcp_srv.shutdown()
            tcp_srv.server_close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
