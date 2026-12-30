#!/usr/bin/env python3
"""Switch Pro Controller & Samsung Note 9 Web Bridge for Freenove Hexapod V3.

Zero external dependencies (Python standard library only).
Serves a responsive Gamepad + Touch + Live Telemetry HUD for both Windows PC
and Android (Samsung Note 9) browsers, bridging commands to the hexapod over
TCP port 65535 (real robot on NERV Wi-Fi, SoftAP 192.168.4.1, or 3D emulator).

Usage:
    python tools/switch_pro_controller.py                     # Auto-discover robot on LAN
    python tools/switch_pro_controller.py --serial COM4       # Use Freenove Remote as RF24 USB dongle
    python tools/switch_pro_controller.py --host 127.0.0.1    # Connect to 3D emulator
    python tools/switch_pro_controller.py --host 192.168.4.1  # Connect to robot SoftAP
"""

from __future__ import annotations

import argparse
import concurrent.futures
import ctypes
import ctypes.wintypes as wintypes
import http.server
import json
import os
import select
import signal
import socket
import socketserver
import threading
import time
import webbrowser
from pathlib import Path

TRANS_START = 128
TRANS_END = 129

REQ_ECHO = 0
RESP_ECHO = 1
REQ_TELEMETRY = 12
RESP_TELEMETRY = 13
ORDER_START = 21
REQ_ACTION_GROUP = 22
ORDER_DONE = 23

REQ_BOOT_STATE = 68
REQ_ACTIVE_MODE = 92
REQ_SLEEP_MODE = 94
REQ_SWITCH_MODE = 96

REQ_CRAWL = 110
REQ_CHANGE_BODY_HEIGHT = 112
REQ_TWIST_BODY = 118
REQ_CLIMB_POSE = 120

HEXAPOD_PORT = 65535
ROBOT_STATES = {0: "Install", 1: "Calibrate", 2: "Boot", 3: "Action"}
UI_PATH = Path(__file__).with_name("switch_pro_ui.html")
EMULATOR_DIR = Path(__file__).resolve().parent.parent / "emulator"
EMULATOR_ALLOWED = {"kinematics.js", "renderer3d.js"}


def clamp_int(v: float, lo: int, hi: int) -> int:
    iv = int(round(v))
    return lo if iv < lo else hi if iv > hi else iv


def get_local_ip() -> str:
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        s.connect(("8.8.8.8", 80))
        return s.getsockname()[0]
    except OSError:
        return "127.0.0.1"
    finally:
        s.close()


def probe_host(ip: str, timeout: float = 0.8) -> str | None:
    s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    s.settimeout(timeout)
    try:
        s.connect((ip, HEXAPOD_PORT))
        s.sendall(bytes([TRANS_START, REQ_ECHO, TRANS_END]))
        data = s.recv(16)
        if len(data) >= 3 and data[0] == TRANS_START and data[1] == RESP_ECHO:
            return ip
    except OSError:
        return None
    finally:
        s.close()
    return None


def discover_hexapod() -> str | None:
    local_ip = get_local_ip()
    prefix = ".".join(local_ip.split(".")[:3])
    candidates = ["127.0.0.1"] + [f"{prefix}.{i}" for i in range(1, 255)]
    if prefix != "192.168.4":
        candidates.append("192.168.4.1")
    with concurrent.futures.ThreadPoolExecutor(max_workers=128) as ex:
        for hit in ex.map(probe_host, candidates):
            if hit:
                return hit
    return None


class _DCB(ctypes.Structure):
    _fields_ = [
        ("DCBlength", wintypes.DWORD),
        ("BaudRate", wintypes.DWORD),
        ("fFlags", wintypes.DWORD),
        ("wReserved", wintypes.WORD),
        ("XonLim", wintypes.WORD),
        ("XoffLim", wintypes.WORD),
        ("ByteSize", wintypes.BYTE),
        ("Parity", wintypes.BYTE),
        ("StopBits", wintypes.BYTE),
        ("XonChar", ctypes.c_char),
        ("XoffChar", ctypes.c_char),
        ("ErrorChar", ctypes.c_char),
        ("EofChar", ctypes.c_char),
        ("EvtChar", ctypes.c_char),
        ("wReserved1", wintypes.WORD),
    ]


class _COMMTIMEOUTS(ctypes.Structure):
    _fields_ = [
        ("ReadIntervalTimeout", wintypes.DWORD),
        ("ReadTotalTimeoutMultiplier", wintypes.DWORD),
        ("ReadTotalTimeoutConstant", wintypes.DWORD),
        ("WriteTotalTimeoutMultiplier", wintypes.DWORD),
        ("WriteTotalTimeoutConstant", wintypes.DWORD),
    ]


class WinSerialPort:
    """Zero-dependency Windows COM port wrapper via kernel32.dll (falls back to pyserial on POSIX)."""

    def __init__(self, port: str, baud: int = 115200) -> None:
        self.port = port.upper()
        self.baud = baud
        self._handle = None
        self._pyser = None
        if os.name == "nt":
            k32 = ctypes.windll.kernel32
            dev = f"\\\\.\\{self.port}"
            h = k32.CreateFileW(dev, 0xC0000000, 0, None, 3, 0, None)
            if h == wintypes.HANDLE(-1).value or h == -1:
                raise OSError(f"Cannot open {self.port} (err={ctypes.GetLastError()})")
            try:
                dcb = _DCB()
                dcb.DCBlength = ctypes.sizeof(_DCB)
                if not k32.GetCommState(h, ctypes.byref(dcb)):
                    raise OSError(f"GetCommState failed ({ctypes.GetLastError()})")
                dcb.BaudRate = baud
                dcb.ByteSize = 8
                dcb.Parity = 0
                dcb.StopBits = 0
                dcb.fFlags = 0x0001  # fBinary=1, DTR/RTS off
                if not k32.SetCommState(h, ctypes.byref(dcb)):
                    raise OSError(f"SetCommState failed ({ctypes.GetLastError()})")
                to = _COMMTIMEOUTS(10, 0, 35, 0, 100)
                k32.SetCommTimeouts(h, ctypes.byref(to))
                k32.PurgeComm(h, 0x000F)
                self._handle = h
            except Exception:
                k32.CloseHandle(h)
                raise
        else:
            import serial  # type: ignore
            self._pyser = serial.Serial(port, baud, timeout=0.035)

    def write(self, data: bytes) -> None:
        if self._pyser is not None:
            self._pyser.write(data)
            return
        k32 = ctypes.windll.kernel32
        written = wintypes.DWORD(0)
        if not k32.WriteFile(self._handle, data, len(data), ctypes.byref(written), None):
            raise OSError(f"WriteFile failed ({ctypes.GetLastError()})")

    def read(self, n: int = 32) -> bytes:
        if self._pyser is not None:
            return self._pyser.read(n)
        k32 = ctypes.windll.kernel32
        buf = ctypes.create_string_buffer(n)
        got = wintypes.DWORD(0)
        if not k32.ReadFile(self._handle, buf, n, ctypes.byref(got), None):
            raise OSError(f"ReadFile failed ({ctypes.GetLastError()})")
        return buf.raw[: got.value]

    def close(self) -> None:
        if self._pyser is not None:
            try:
                self._pyser.close()
            except Exception:
                pass
            self._pyser = None
        elif self._handle is not None:
            ctypes.windll.kernel32.CloseHandle(self._handle)
            self._handle = None


def list_serial_ports() -> list[str]:
    """List available serial COM ports with zero external dependencies."""
    ports: list[str] = []
    if os.name == "nt":
        import winreg
        try:
            with winreg.OpenKey(winreg.HKEY_LOCAL_MACHINE, r"HARDWARE\DEVICEMAP\SERIALCOMM") as key:
                idx = 0
                while True:
                    try:
                        _, val, _ = winreg.EnumValue(key, idx)
                        if isinstance(val, str) and val.upper().startswith("COM"):
                            ports.append(val.upper())
                        idx += 1
                    except OSError:
                        break
        except OSError:
            pass
    else:
        for p in Path("/dev").glob("ttyUSB*"):
            ports.append(str(p))
        for p in Path("/dev").glob("ttyACM*"):
            ports.append(str(p))
    return sorted(set(ports), key=lambda p: (len(p), p))


def discover_rf24_dongle(client: HexapodClient | None = None) -> tuple[str | None, bool, list[str]]:
    """Probe COM ports for a Freenove Remote running the USB-to-RF24 dongle bridge."""
    if client is not None:
        with client.lock:
            if client.ser is not None:
                client._close_locked()

    ports = list_serial_ports()
    fallback_port: str | None = None
    echo_req = bytes([TRANS_START, REQ_ECHO, TRANS_END])
    ack_ok = bytes([TRANS_START, RESP_ECHO, TRANS_END])
    ack_no = bytes([TRANS_START, REQ_ECHO, TRANS_END])

    for port in ports:
        ser: WinSerialPort | None = None
        try:
            ser = WinSerialPort(port, 115200)
            time.sleep(1.8)  # Arduino Uno bootloader window
            for _ in range(3):
                ser.write(echo_req)
                resp = ser.read(16)
                if ack_ok in resp:
                    return port, True, ports
                if ack_no in resp:
                    fallback_port = fallback_port or port
                    break
                time.sleep(0.05)
        except OSError:
            continue
        finally:
            if ser is not None:
                ser.close()

    return fallback_port, False, ports


def parse_rf24_port(host: str | None) -> str | None:
    if not host:
        return None
    h = host.strip().upper()
    if h.startswith("RF24:"):
        p = h.split(":", 1)[1].strip()
        return p or None
    if h.startswith("COM") and h[3:].isdigit():
        return h
    return None


class HexapodClient:
    """Thread-safe persistent TCP or RF24 USB-Dongle client for the Freenove Hexapod V3."""

    def __init__(self, host: str | None) -> None:
        self.lock = threading.Lock()
        self.host: str | None = host
        self.sock: socket.socket | None = None
        self.ser: WinSerialPort | None = None
        self.rf24_ack = False
        self.connected = False
        self.busy = False
        self.busy_since = 0.0
        self.rx_buf = bytearray()
        self.last_error = ""
        self.gait = 1
        self.cmd_seq = 0
        self.cmd_log: list[dict] = []
        # Live stick target for zero-gap continuous walking (failsafe expires after 0.35s)
        self.stick_target: tuple[int, int, int] = (0, 0, 0)
        self.stick_updated_at = 0.0
        self.stick_active = False
        self.telemetry: dict = {
            "voltage": 0.0,
            "powerOn": False,
            "state": "Disconnected",
            "mode": "Sleep",
            "bodyLift": 25,
            "legZ": [0, 0, 0, 0, 0, 0],
            "u3": None,
            "u4": None,
            "railFault": 0,
            "updatedAt": 0.0,
        }
        self._stop = False
        self._thread = threading.Thread(target=self._io_loop, daemon=True)
        self._thread.start()

    def set_host(self, host: str | None) -> None:
        with self.lock:
            self.host = host.strip() if host else None
            self._close_locked()
            self.last_error = ""

    def connect_now(self, host: str | None) -> tuple[bool, str]:
        with self.lock:
            self.host = host.strip() if host else None
            self._close_locked()
            self.last_error = ""
            if not self.host:
                self.last_error = "No host specified"
                return False, self.last_error
            ok = self._ensure_connected_locked()
            return ok, ("" if ok else (self.last_error or f"Could not connect to {self.host}:{HEXAPOD_PORT}"))

    def close(self) -> None:
        with self.lock:
            self._stop = True
            self.stick_active = False
            self.stick_target = (0, 0, 0)
            self._close_locked()

    def _record_cmd_locked(self, cmd: dict) -> None:
        self.cmd_seq += 1
        entry = {"seq": self.cmd_seq}
        entry.update(cmd)
        self.cmd_log.append(entry)
        if len(self.cmd_log) > 40:
            del self.cmd_log[:-40]

    def _close_locked(self) -> None:
        if self.sock is not None:
            try:
                self.sock.close()
            except OSError:
                pass
            self.sock = None
        if self.ser is not None:
            self.ser.close()
            self.ser = None
        self.rf24_ack = False
        self.connected = False
        self.busy = False
        self.rx_buf.clear()

    def _ensure_connected_locked(self) -> bool:
        if self.connected and (self.sock is not None or self.ser is not None):
            return True
        if not self.host:
            return False
        com_port = parse_rf24_port(self.host)
        if com_port:
            try:
                self.ser = WinSerialPort(com_port, 115200)
                time.sleep(1.8)  # Wait for Arduino Uno bootloader on initial COM open
                self.connected = True
                self.busy = False
                self.last_error = ""
                return True
            except OSError as exc:
                self.last_error = str(exc)
                return False
        s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        s.settimeout(1.5)
        try:
            s.connect((self.host, HEXAPOD_PORT))
            s.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            s.setblocking(False)
            self.sock = s
            self.connected = True
            self.busy = False
            self.last_error = ""
            return True
        except OSError as exc:
            s.close()
            self.last_error = str(exc)
            return False

    def _rf24_tx_locked(self, frame: bytes) -> bool:
        if self.ser is None:
            return False
        try:
            self.ser.write(frame)
            resp = self.ser.read(8)
            if bytes([TRANS_START, RESP_ECHO, TRANS_END]) in resp:
                self.rf24_ack = True
            elif bytes([TRANS_START, REQ_ECHO, TRANS_END]) in resp:
                self.rf24_ack = False
            self.telemetry["powerOn"] = self.rf24_ack
            self.telemetry["state"] = "RF24 Link" if self.rf24_ack else "No RF24 ACK"
            self.telemetry["mode"] = "2.4GHz" if self.rf24_ack else "--"
            self.telemetry["updatedAt"] = time.time()
            return True
        except OSError as exc:
            self.last_error = str(exc)
            self._close_locked()
            return False

    def _parse_frames_locked(self) -> None:
        while True:
            start = self.rx_buf.find(bytes([TRANS_START]))
            if start == -1:
                self.rx_buf.clear()
                return
            if start > 0:
                del self.rx_buf[:start]
            end = self.rx_buf.find(bytes([TRANS_END]), 1)
            if end == -1:
                return
            payload = bytes(self.rx_buf[1:end])
            del self.rx_buf[: end + 1]
            if not payload:
                continue
            code = payload[0]
            if code == ORDER_START:
                self.busy = True
                self.busy_since = time.monotonic()
            elif code == ORDER_DONE:
                self.busy = False
            elif code == RESP_TELEMETRY and len(payload) >= 13:
                self.telemetry = {
                    "voltage": round((payload[1] * 128 + payload[2]) / 100.0, 2),
                    "powerOn": bool(payload[3]),
                    "state": ROBOT_STATES.get(payload[4], f"State({payload[4]})"),
                    "mode": "Active" if payload[5] else "Sleep",
                    "bodyLift": int(payload[6]),
                    "legZ": [int(payload[7 + i]) - 64 for i in range(6)],
                    "u3": round((payload[13] * 128 + payload[14]) / 100.0, 2) if len(payload) >= 18 else None,
                    "u4": round((payload[15] * 128 + payload[16]) / 100.0, 2) if len(payload) >= 18 else None,
                    "railFault": int(payload[17]) if len(payload) >= 18 else 0,
                    "updatedAt": time.time(),
                }

    def _io_loop(self) -> None:
        last_poll = 0.0
        while not self._stop:
            with self.lock:
                if not self.connected:
                    self._ensure_connected_locked()
                sock = self.sock
                ser = self.ser

            if ser is not None:
                now = time.monotonic()
                with self.lock:
                    if self.ser is ser:
                        if self.stick_active and (now - self.stick_updated_at) <= 0.35:
                            x, y, ang = self.stick_target
                            if self._rf24_tx_locked(bytes([TRANS_START, REQ_CRAWL, 64 + x, 64 + y, 64 + ang, TRANS_END])):
                                self._record_cmd_locked({"type": "crawl", "x": x, "y": y, "angle": ang})
                            last_poll = now
                        else:
                            if self.stick_active:
                                self.stick_active = False
                                self._rf24_tx_locked(bytes([TRANS_START, REQ_CRAWL, 64, 64, 64, TRANS_END]))
                            if (now - last_poll) >= 0.6:
                                self._rf24_tx_locked(bytes([TRANS_START, REQ_ECHO, TRANS_END]))
                                last_poll = now
                time.sleep(0.045)
                continue

            if sock is None:
                time.sleep(0.2)
                continue

            # Wait up to 8ms for incoming bytes WITHOUT holding self.lock
            try:
                readable, _, _ = select.select([sock], [], [], 0.008)
            except (OSError, ValueError):
                with self.lock:
                    self._close_locked()
                continue

            now = time.monotonic()
            with self.lock:
                if self.sock is not sock:
                    continue
                if readable:
                    try:
                        chunk = sock.recv(512)
                        if not chunk:
                            self._close_locked()
                            continue
                        self.rx_buf.extend(chunk)
                        self._parse_frames_locked()
                    except BlockingIOError:
                        pass
                    except OSError as exc:
                        self.last_error = str(exc)
                        self._close_locked()
                        continue

                if self.busy and (now - self.busy_since) > 1.5:
                    self.busy = False

                # Only send when the robot is NOT busy — prevents overflowing
                # the Mega 2560's 64-byte Serial2 (ESP8266) RX buffer!
                if self.connected and not self.busy:
                    sent_move = False
                    if self.stick_active:
                        if (now - self.stick_updated_at) <= 0.35:
                            x, y, ang = self.stick_target
                            if x != 0 or y != 0 or ang != 0:
                                frame = bytes([TRANS_START, REQ_CRAWL, 64 + x, 64 + y, 64 + ang, TRANS_END])
                                try:
                                    sock.sendall(frame)
                                    self.busy = True
                                    self.busy_since = now
                                    sent_move = True
                                    self._record_cmd_locked({"type": "crawl", "x": x, "y": y, "angle": ang})
                                except OSError as exc:
                                    self.last_error = str(exc)
                                    self._close_locked()
                                    continue
                            else:
                                self.stick_active = False
                        else:
                            self.stick_active = False

                    # Poll telemetry ONLY when idle (or every 1.5s between steps), never while busy
                    poll_interval = 1.5 if self.stick_active else 0.5
                    if not sent_move and self.connected and (now - last_poll) >= poll_interval:
                        try:
                            sock.sendall(bytes([TRANS_START, REQ_TELEMETRY, TRANS_END]))
                            last_poll = now
                        except OSError as exc:
                            self.last_error = str(exc)
                            self._close_locked()

    def send_command(self, cmd: dict) -> dict:
        ctype = cmd.get("type", "")
        frame: bytes | None = None
        blocking = True

        if ctype == "crawl":
            x = clamp_int(cmd.get("x", 0), -60, 60)
            y = clamp_int(cmd.get("y", 0), -60, 60)
            angle = clamp_int(cmd.get("angle", 0), -25, 25)
            with self.lock:
                self.stick_target = (x, y, angle)
                self.stick_updated_at = time.monotonic()
                self.stick_active = (x != 0 or y != 0 or angle != 0)
                if not self._ensure_connected_locked():
                    return {"ok": False, "error": self.last_error or "Not connected"}
                if self.ser is not None:
                    ok = self._rf24_tx_locked(bytes([TRANS_START, REQ_CRAWL, 64 + x, 64 + y, 64 + angle, TRANS_END]))
                    if ok:
                        self._record_cmd_locked({"type": "crawl", "x": x, "y": y, "angle": angle})
                    return {"ok": ok, "rf24Ack": self.rf24_ack, "error": self.last_error}
                if self.sock is None:
                    return {"ok": False, "error": self.last_error or "Not connected"}
                if not self.busy and self.stick_active:
                    try:
                        self.sock.sendall(bytes([TRANS_START, REQ_CRAWL, 64 + x, 64 + y, 64 + angle, TRANS_END]))
                        self.busy = True
                        self.busy_since = time.monotonic()
                        self._record_cmd_locked({"type": "crawl", "x": x, "y": y, "angle": angle})
                    except OSError as exc:
                        self.last_error = str(exc)
                        self._close_locked()
                        return {"ok": False, "error": str(exc)}
                return {"ok": True, "busy": self.busy}
        elif ctype == "height":
            # Firmware ChangeBodyHeight(extra) computes bodyLift = defaultBodyLift (25) + extra (0..35)
            h = clamp_int(cmd.get("height", 25), 25, 60)
            extra = clamp_int(h - 25, 0, 35)
            frame = bytes([TRANS_START, REQ_CHANGE_BODY_HEIGHT, 64 + extra, TRANS_END])
        elif ctype == "twist":
            xm = clamp_int(cmd.get("xm", 0), -30, 30)
            ym = clamp_int(cmd.get("ym", 0), -30, 30)
            zm = clamp_int(cmd.get("zm", 0), -30, 30)
            xr = clamp_int(cmd.get("xr", 0), -15, 15)
            yr = clamp_int(cmd.get("yr", 0), -15, 15)
            zr = clamp_int(cmd.get("zr", 0), -15, 15)
            frame = bytes([
                TRANS_START, REQ_TWIST_BODY,
                64 + xm, 64 + ym, 64 + zm,
                64 + xr, 64 + yr, 64 + zr,
                TRANS_END,
            ])
        elif ctype == "climb":
            d = clamp_int(cmd.get("dir", 0), -1, 1)
            frame = bytes([TRANS_START, REQ_CLIMB_POSE, 64 + d, TRANS_END])
        elif ctype == "gait":
            g = clamp_int(cmd.get("group", 1), 1, 3)
            self.gait = g
            frame = bytes([TRANS_START, REQ_ACTION_GROUP, g, TRANS_END])
            blocking = False
        elif ctype == "active":
            frame = bytes([TRANS_START, REQ_ACTIVE_MODE, TRANS_END])
        elif ctype == "sleep":
            frame = bytes([TRANS_START, REQ_SLEEP_MODE, TRANS_END])
        elif ctype == "switch":
            frame = bytes([TRANS_START, REQ_SWITCH_MODE, TRANS_END])
        elif ctype == "reset":
            frame = bytes([TRANS_START, REQ_BOOT_STATE, TRANS_END])
        else:
            return {"ok": False, "error": f"Unknown command type: {ctype}"}

        with self.lock:
            if not self._ensure_connected_locked():
                return {"ok": False, "error": self.last_error or "Not connected"}
            if self.ser is not None:
                ok = self._rf24_tx_locked(frame)
                if ok:
                    self._record_cmd_locked(cmd)
                return {"ok": ok, "rf24Ack": self.rf24_ack, "error": self.last_error}
            if self.sock is None:
                return {"ok": False, "error": self.last_error or "Not connected"}
            if blocking and self.busy:
                return {"ok": True, "skipped": True, "busy": True}
            try:
                self.sock.sendall(frame)
                if blocking:
                    self.busy = True
                    self.busy_since = time.monotonic()
                self._record_cmd_locked(cmd)
                return {"ok": True, "busy": self.busy}
            except OSError as exc:
                self.last_error = str(exc)
                self._close_locked()
                return {"ok": False, "error": str(exc)}

    def status(self) -> dict:
        with self.lock:
            is_rf24 = self.ser is not None
            return {
                "host": self.host,
                "transport": "rf24" if is_rf24 else "tcp",
                "connected": (self.connected and self.rf24_ack) if is_rf24 else self.connected,
                "busy": self.busy,
                "gait": self.gait,
                "error": ("" if self.rf24_ack else (self.last_error or "RF24 dongle open — waiting for robot ACK")) if is_rf24 else self.last_error,
                "telemetry": self.telemetry,
                "cmdLog": list(self.cmd_log),
            }


class NativeWindowsGamepad:
    """Zero-dependency Windows winmm.dll reader for Switch Pro / HID gamepads.

    Works reliably even when embedded browsers or non-HTTPS LAN pages block
    navigator.getGamepads(). Directly drives HexapodClient and exposes live
    stick/button state to the web UI via /api/status.
    """

    class _JOYINFOEX(ctypes.Structure):
        _fields_ = [
            ("dwSize", ctypes.c_uint32),
            ("dwFlags", ctypes.c_uint32),
            ("dwXpos", ctypes.c_uint32),
            ("dwYpos", ctypes.c_uint32),
            ("dwZpos", ctypes.c_uint32),
            ("dwRpos", ctypes.c_uint32),
            ("dwUpos", ctypes.c_uint32),
            ("dwVpos", ctypes.c_uint32),
            ("dwButtons", ctypes.c_uint32),
            ("dwButtonNumber", ctypes.c_uint32),
            ("dwPOV", ctypes.c_uint32),
            ("dwReserved1", ctypes.c_uint32),
            ("dwReserved2", ctypes.c_uint32),
        ]

    def __init__(self, client: HexapodClient) -> None:
        self.client = client
        self.lock = threading.Lock()
        self.deadzone = 0.14
        self.precision = False
        self.target_height = 25
        self.invert: dict[str, bool] = {"lx": False, "ly": False, "rx": False, "ry": False}
        self._stop = False
        self._force_rescan = False
        self._prev_btns = 0
        self._prev_pov = 65535
        self._last_cmd = 0.0
        self._last_crawl = (0, 0, 0)
        self._state: dict = {
            "connected": False,
            "name": "",
            "lx": 0.0,
            "ly": 0.0,
            "rx": 0.0,
            "ry": 0.0,
            "twistHeld": False,
            "precision": False,
            "buttons": 0,
            "pov": 65535,
        }
        self._thread: threading.Thread | None = None
        if os.name == "nt":
            self._thread = threading.Thread(target=self._poll_loop, daemon=True)
            self._thread.start()

    def close(self) -> None:
        self._stop = True

    def get_state(self) -> dict:
        with self.lock:
            st = dict(self._state)
            st["invert"] = dict(self.invert)
            return st

    def set_config(self, cfg: dict) -> dict:
        with self.lock:
            inv = cfg.get("invert")
            if isinstance(inv, dict):
                for k in ("lx", "ly", "rx", "ry"):
                    if k in inv:
                        self.invert[k] = bool(inv[k])
            if "deadzone" in cfg:
                try:
                    self.deadzone = max(0.02, min(0.45, float(cfg["deadzone"])))
                except (TypeError, ValueError):
                    pass
            if "precision" in cfg:
                self.precision = bool(cfg["precision"])
        return self.get_state()

    @staticmethod
    def _norm(raw: int, dz: float) -> float:
        v = (raw - 32767.5) / 32767.5
        if abs(v) < dz:
            return 0.0
        sign = 1.0 if v > 0 else -1.0
        return max(-1.0, min(1.0, sign * ((abs(v) - dz) / (1.0 - dz))))

    @staticmethod
    def _lock_switch_pro_player_led() -> bool:
        """Send Nintendo Switch Pro HID subcommand 0x30 (Player 1 LED solid ON)
        so the controller stops 'searching' (chasing LEDs) and stays awake on Bluetooth.
        """
        if os.name != "nt":
            return False
        try:
            setupapi = ctypes.windll.setupapi
            hid = ctypes.windll.hid
            k32 = ctypes.windll.kernel32

            class _GUID(ctypes.Structure):
                _fields_ = [
                    ("Data1", wintypes.DWORD),
                    ("Data2", wintypes.WORD),
                    ("Data3", wintypes.WORD),
                    ("Data4", ctypes.c_ubyte * 8),
                ]

            class _SP_DEV_IF_DATA(ctypes.Structure):
                _fields_ = [
                    ("cbSize", wintypes.DWORD),
                    ("InterfaceClassGuid", _GUID),
                    ("Flags", wintypes.DWORD),
                    ("Reserved", ctypes.c_void_p),
                ]

            class _HIDD_ATTR(ctypes.Structure):
                _fields_ = [
                    ("Size", ctypes.c_ulong),
                    ("VendorID", ctypes.c_ushort),
                    ("ProductID", ctypes.c_ushort),
                    ("VersionNumber", ctypes.c_ushort),
                ]

            class _OVERLAPPED(ctypes.Structure):
                _fields_ = [
                    ("Internal", ctypes.c_void_p),
                    ("InternalHigh", ctypes.c_void_p),
                    ("Offset", wintypes.DWORD),
                    ("OffsetHigh", wintypes.DWORD),
                    ("hEvent", ctypes.c_void_p),
                ]

            setupapi.SetupDiGetClassDevsW.restype = ctypes.c_void_p
            setupapi.SetupDiGetClassDevsW.argtypes = [ctypes.POINTER(_GUID), wintypes.LPCWSTR, wintypes.HWND, wintypes.DWORD]
            setupapi.SetupDiEnumDeviceInterfaces.argtypes = [ctypes.c_void_p, ctypes.c_void_p, ctypes.POINTER(_GUID), wintypes.DWORD, ctypes.POINTER(_SP_DEV_IF_DATA)]
            setupapi.SetupDiGetDeviceInterfaceDetailW.argtypes = [ctypes.c_void_p, ctypes.POINTER(_SP_DEV_IF_DATA), ctypes.c_void_p, wintypes.DWORD, ctypes.POINTER(wintypes.DWORD), ctypes.c_void_p]
            setupapi.SetupDiDestroyDeviceInfoList.argtypes = [ctypes.c_void_p]
            k32.CreateFileW.restype = ctypes.c_void_p
            k32.CreateFileW.argtypes = [wintypes.LPCWSTR, wintypes.DWORD, wintypes.DWORD, ctypes.c_void_p, wintypes.DWORD, wintypes.DWORD, ctypes.c_void_p]
            k32.WriteFile.argtypes = [ctypes.c_void_p, ctypes.c_void_p, wintypes.DWORD, ctypes.POINTER(wintypes.DWORD), ctypes.POINTER(_OVERLAPPED)]
            k32.CreateEventW.restype = ctypes.c_void_p
            k32.CreateEventW.argtypes = [ctypes.c_void_p, wintypes.BOOL, wintypes.BOOL, wintypes.LPCWSTR]
            k32.WaitForSingleObject.argtypes = [ctypes.c_void_p, wintypes.DWORD]
            k32.CancelIo.argtypes = [ctypes.c_void_p]
            k32.CloseHandle.argtypes = [ctypes.c_void_p]
            hid.HidD_GetAttributes.argtypes = [ctypes.c_void_p, ctypes.POINTER(_HIDD_ATTR)]

            guid = _GUID()
            hid.HidD_GetHidGuid(ctypes.byref(guid))
            hdev = setupapi.SetupDiGetClassDevsW(ctypes.byref(guid), None, None, 0x12)
            if not hdev or hdev == ctypes.c_void_p(-1).value:
                return False

            locked = False
            try:
                idx = 0
                cb_detail = 8 if ctypes.sizeof(ctypes.c_void_p) == 8 else 6
                while True:
                    ifd = _SP_DEV_IF_DATA(cbSize=ctypes.sizeof(_SP_DEV_IF_DATA))
                    if not setupapi.SetupDiEnumDeviceInterfaces(hdev, None, ctypes.byref(guid), idx, ctypes.byref(ifd)):
                        break
                    idx += 1
                    buf = ctypes.create_string_buffer(1024)
                    ctypes.cast(buf, ctypes.POINTER(wintypes.DWORD))[0] = cb_detail
                    req = wintypes.DWORD()
                    if not setupapi.SetupDiGetDeviceInterfaceDetailW(hdev, ctypes.byref(ifd), buf, 1024, ctypes.byref(req), None):
                        continue
                    path = ctypes.wstring_at(ctypes.addressof(buf) + 4)
                    # Open with FILE_FLAG_OVERLAPPED (0x40000000) so WriteFile never blocks indefinitely
                    handle = k32.CreateFileW(path, 0xC0000000, 3, None, 3, 0x40000000, None)
                    if not handle or handle == ctypes.c_void_p(-1).value:
                        continue
                    try:
                        attr = _HIDD_ATTR(Size=ctypes.sizeof(_HIDD_ATTR))
                        if hid.HidD_GetAttributes(handle, ctypes.byref(attr)) and attr.VendorID == 0x057E and attr.ProductID == 0x2009:
                            # Send standard report mode (0x03 0x30) then Set Player 1 LED (0x30 0x01)
                            # with incrementing 4-bit packet counters so Switch Pro wakes & locks P1.
                            rumble = bytes([0x00, 0x01, 0x40, 0x40, 0x00, 0x01, 0x40, 0x40])
                            cmds = [(0, 0x03, 0x30), (1, 0x30, 0x01)]
                            for seq, subcmd, arg in cmds:
                                pkt = bytearray(49)
                                pkt[0] = 0x01
                                pkt[1] = seq & 0x0F
                                pkt[2:10] = rumble
                                pkt[10] = subcmd
                                pkt[11] = arg
                                written = wintypes.DWORD()
                                raw = (ctypes.c_ubyte * len(pkt)).from_buffer(pkt)
                                ev = k32.CreateEventW(None, True, False, None)
                                ov = _OVERLAPPED(hEvent=ev)
                                try:
                                    ok = k32.WriteFile(handle, raw, len(pkt), ctypes.byref(written), ctypes.byref(ov))
                                    if not ok:
                                        err = k32.GetLastError()
                                        if err == 997:  # ERROR_IO_PENDING
                                            if k32.WaitForSingleObject(ev, 400) == 0:
                                                locked = True
                                            else:
                                                k32.CancelIo(handle)
                                    else:
                                        locked = True
                                finally:
                                    if ev:
                                        k32.CloseHandle(ev)
                                time.sleep(0.05)
                            if locked:
                                break
                    finally:
                        k32.CloseHandle(handle)
            finally:
                setupapi.SetupDiDestroyDeviceInfoList(hdev)
            return locked
        except Exception:
            return False

    @staticmethod
    def _bounce_windows_bt_hid() -> tuple[bool, str]:
        """Bounce Windows Bluetooth HID service on the paired Pro Controller
        without deleting the pairing, clearing stale L2CAP/Player-1 state.
        """
        if os.name != "nt":
            return False, "Windows only"
        try:
            bt = ctypes.windll.BluetoothAPIs

            class _GUID(ctypes.Structure):
                _fields_ = [
                    ("Data1", wintypes.DWORD),
                    ("Data2", wintypes.WORD),
                    ("Data3", wintypes.WORD),
                    ("Data4", ctypes.c_ubyte * 8),
                ]

            class _SYSTEMTIME(ctypes.Structure):
                _fields_ = [
                    ("wYear", wintypes.WORD),
                    ("wMonth", wintypes.WORD),
                    ("wDayOfWeek", wintypes.WORD),
                    ("wDay", wintypes.WORD),
                    ("wHour", wintypes.WORD),
                    ("wMinute", wintypes.WORD),
                    ("wSecond", wintypes.WORD),
                    ("wMilliseconds", wintypes.WORD),
                ]

            class _BT_SEARCH(ctypes.Structure):
                _fields_ = [
                    ("dwSize", wintypes.DWORD),
                    ("fReturnAuthenticated", wintypes.BOOL),
                    ("fReturnRemembered", wintypes.BOOL),
                    ("fReturnUnknown", wintypes.BOOL),
                    ("fReturnConnected", wintypes.BOOL),
                    ("fIssueInquiry", wintypes.BOOL),
                    ("cTimeoutMultiplier", ctypes.c_ubyte),
                    ("hRadio", ctypes.c_void_p),
                ]

            class _BT_DEV_INFO(ctypes.Structure):
                _fields_ = [
                    ("dwSize", wintypes.DWORD),
                    ("Address", ctypes.c_uint64),
                    ("ulClassofDevice", wintypes.ULONG),
                    ("fConnected", wintypes.BOOL),
                    ("fRemembered", wintypes.BOOL),
                    ("fAuthenticated", wintypes.BOOL),
                    ("stLastSeen", _SYSTEMTIME),
                    ("stLastUsed", _SYSTEMTIME),
                    ("szName", ctypes.c_wchar * 248),
                ]

            bt.BluetoothFindFirstDevice.restype = ctypes.c_void_p
            bt.BluetoothFindFirstDevice.argtypes = [ctypes.POINTER(_BT_SEARCH), ctypes.POINTER(_BT_DEV_INFO)]
            bt.BluetoothFindNextDevice.argtypes = [ctypes.c_void_p, ctypes.POINTER(_BT_DEV_INFO)]
            bt.BluetoothFindDeviceClose.argtypes = [ctypes.c_void_p]
            bt.BluetoothSetServiceState.restype = wintypes.DWORD
            bt.BluetoothSetServiceState.argtypes = [ctypes.c_void_p, ctypes.POINTER(_BT_DEV_INFO), ctypes.POINTER(_GUID), wintypes.DWORD]

            # HumanInterfaceDeviceServiceClass_UUID {00001124-0000-1000-8000-00805F9B34FB}
            hid_uuid = _GUID(
                0x00001124, 0x0000, 0x1000,
                (ctypes.c_ubyte * 8)(0x80, 0x00, 0x00, 0x80, 0x5F, 0x9B, 0x34, 0xFB),
            )
            sp = _BT_SEARCH(
                dwSize=ctypes.sizeof(_BT_SEARCH),
                fReturnAuthenticated=1,
                fReturnRemembered=1,
                fReturnConnected=1,
            )
            di = _BT_DEV_INFO(dwSize=ctypes.sizeof(_BT_DEV_INFO))
            h = bt.BluetoothFindFirstDevice(ctypes.byref(sp), ctypes.byref(di))
            if not h:
                return False, "No paired Pro Controller found in Windows Bluetooth"

            found_name = ""
            rc_off = rc_on = -1
            try:
                while True:
                    name = di.szName or ""
                    if "pro controller" in name.lower() or "nintendo" in name.lower():
                        found_name = name
                        rc_off = bt.BluetoothSetServiceState(None, ctypes.byref(di), ctypes.byref(hid_uuid), 0)
                        time.sleep(0.35)
                        rc_on = bt.BluetoothSetServiceState(None, ctypes.byref(di), ctypes.byref(hid_uuid), 1)
                        break
                    if not bt.BluetoothFindNextDevice(h, ctypes.byref(di)):
                        break
            finally:
                bt.BluetoothFindDeviceClose(h)

            if not found_name:
                return False, "Pro Controller not found in paired Windows Bluetooth devices"
            if rc_on == 0:
                return True, f"Reset Windows Bluetooth HID for {found_name}"
            return False, f"Windows BT HID service returned code {rc_on} (off={rc_off})"
        except Exception as exc:
            return False, f"BT HID reset error: {exc}"

    def reset_player1(self) -> dict:
        """Reset Windows BT HID + winmm table + send Switch Pro Player 1 LED lock."""
        if os.name != "nt":
            return {"ok": False, "message": "Player 1 reset is supported on Windows only"}
        bt_ok, bt_msg = self._bounce_windows_bt_hid()
        try:
            ctypes.windll.winmm.joyConfigChanged(0)
        except Exception:
            pass
        self._force_rescan = True
        time.sleep(0.25)
        led_ok = self._lock_switch_pro_player_led()
        if led_ok:
            return {"ok": True, "btReset": bt_ok, "ledLocked": True, "message": "Player 1 locked! Controller ready."}
        if bt_ok:
            return {"ok": True, "btReset": True, "ledLocked": False, "message": "Windows BT HID reset — press Home or A on controller now."}
        return {"ok": False, "btReset": False, "ledLocked": False, "message": bt_msg}

    def unpair_bluetooth(self) -> dict:
        """Remove stale Pro Controller Bluetooth bond via BluetoothRemoveDevice
        and open Windows Bluetooth settings for fast 1-click re-pairing.
        """
        if os.name != "nt":
            return {"ok": False, "message": "Bluetooth unpair is supported on Windows only"}
        try:
            bt = ctypes.windll.BluetoothAPIs

            class _SYSTEMTIME(ctypes.Structure):
                _fields_ = [
                    ("wYear", wintypes.WORD),
                    ("wMonth", wintypes.WORD),
                    ("wDayOfWeek", wintypes.WORD),
                    ("wDay", wintypes.WORD),
                    ("wHour", wintypes.WORD),
                    ("wMinute", wintypes.WORD),
                    ("wSecond", wintypes.WORD),
                    ("wMilliseconds", wintypes.WORD),
                ]

            class _BT_SEARCH(ctypes.Structure):
                _fields_ = [
                    ("dwSize", wintypes.DWORD),
                    ("fReturnAuthenticated", wintypes.BOOL),
                    ("fReturnRemembered", wintypes.BOOL),
                    ("fReturnUnknown", wintypes.BOOL),
                    ("fReturnConnected", wintypes.BOOL),
                    ("fIssueInquiry", wintypes.BOOL),
                    ("cTimeoutMultiplier", ctypes.c_ubyte),
                    ("hRadio", ctypes.c_void_p),
                ]

            class _BT_DEV_INFO(ctypes.Structure):
                _fields_ = [
                    ("dwSize", wintypes.DWORD),
                    ("Address", ctypes.c_uint64),
                    ("ulClassofDevice", ctypes.c_ulong),
                    ("fConnected", wintypes.BOOL),
                    ("fRemembered", wintypes.BOOL),
                    ("fAuthenticated", wintypes.BOOL),
                    ("stLastSeen", _SYSTEMTIME),
                    ("stLastUsed", _SYSTEMTIME),
                    ("szName", ctypes.c_wchar * 248),
                ]

            bt.BluetoothFindFirstDevice.restype = ctypes.c_void_p
            bt.BluetoothFindFirstDevice.argtypes = [ctypes.POINTER(_BT_SEARCH), ctypes.POINTER(_BT_DEV_INFO)]
            bt.BluetoothFindNextDevice.argtypes = [ctypes.c_void_p, ctypes.POINTER(_BT_DEV_INFO)]
            bt.BluetoothFindDeviceClose.argtypes = [ctypes.c_void_p]
            bt.BluetoothRemoveDevice.restype = wintypes.DWORD
            bt.BluetoothRemoveDevice.argtypes = [ctypes.POINTER(ctypes.c_uint64)]

            sp = _BT_SEARCH(
                dwSize=ctypes.sizeof(_BT_SEARCH),
                fReturnAuthenticated=1,
                fReturnRemembered=1,
                fReturnConnected=1,
            )
            di = _BT_DEV_INFO(dwSize=ctypes.sizeof(_BT_DEV_INFO))
            h = bt.BluetoothFindFirstDevice(ctypes.byref(sp), ctypes.byref(di))
            removed: list[str] = []
            if h:
                try:
                    while True:
                        name = di.szName or ""
                        if "pro controller" in name.lower() or "nintendo" in name.lower():
                            addr = ctypes.c_uint64(di.Address)
                            rc = bt.BluetoothRemoveDevice(ctypes.byref(addr))
                            if rc == 0:
                                removed.append(name)
                        if not bt.BluetoothFindNextDevice(h, ctypes.byref(di)):
                            break
                finally:
                    bt.BluetoothFindDeviceClose(h)

            try:
                ctypes.windll.winmm.joyConfigChanged(0)
            except Exception:
                pass
            self._force_rescan = True

            try:
                os.startfile("ms-settings:bluetooth")
            except Exception:
                pass

            if removed:
                return {
                    "ok": True,
                    "removed": removed,
                    "message": f"Forgot {', '.join(removed)} & opened Bluetooth Settings — hold Sync (3s) and pair Pro Controller.",
                }
            return {
                "ok": True,
                "removed": [],
                "message": "No paired Pro Controller found — opened Bluetooth Settings. Hold Sync (3s) to pair.",
            }
        except Exception as exc:
            return {"ok": False, "message": f"Unpair error: {exc}"}

    def _poll_loop(self) -> None:
        winmm = ctypes.windll.winmm
        num_devs = winmm.joyGetNumDevs()
        ji = self._JOYINFOEX()
        ji.dwSize = ctypes.sizeof(self._JOYINFOEX)
        ji.dwFlags = 0xFF  # JOY_RETURNALL
        active_id: int | None = None
        led_locked = False
        miss_count = 0

        while not self._stop:
            if self._force_rescan:
                self._force_rescan = False
                active_id = None
                led_locked = False
            found = False
            ids = [active_id] if active_id is not None else list(range(num_devs))
            for idx in ids:
                if winmm.joyGetPosEx(idx, ctypes.byref(ji)) == 0:
                    active_id = idx
                    found = True
                    break

            if not found:
                active_id = None
                led_locked = False
                miss_count += 1
                # Refresh Windows winmm joystick table every ~1.5s so hot-plugged
                # or freshly re-paired Bluetooth controllers appear without restarting.
                if miss_count % 6 == 0:
                    try:
                        winmm.joyConfigChanged(0)
                    except Exception:
                        pass
                with self.lock:
                    was_conn = self._state["connected"]
                    self._state["connected"] = False
                    self._state["name"] = ""
                    self._state["lx"] = self._state["ly"] = self._state["rx"] = self._state["ry"] = 0.0
                    self._state["twistHeld"] = False
                if was_conn:
                    self.client.send_command({"type": "crawl", "x": 0, "y": 0, "angle": 0})
                    self._last_crawl = (0, 0, 0)
                time.sleep(0.25)
                continue

            miss_count = 0

            if not led_locked:
                led_locked = True
                threading.Thread(target=self._lock_switch_pro_player_led, daemon=True).start()

            with self.lock:
                dz = self.deadzone
                inv = dict(self.invert)
            lx = self._norm(ji.dwXpos, dz) * (-1.0 if inv["lx"] else 1.0)
            ly = self._norm(ji.dwYpos, dz) * (-1.0 if inv["ly"] else 1.0)
            # Windows HID Switch Pro maps Right Stick X -> dwUpos, Right Stick Y -> dwRpos
            rx = self._norm(ji.dwUpos, dz) * (-1.0 if inv["rx"] else 1.0)
            ry = self._norm(ji.dwRpos, dz) * (-1.0 if inv["ry"] else 1.0)
            btns = int(ji.dwButtons)
            pov = int(ji.dwPOV)
            just_btns = btns & (~self._prev_btns)
            pov_changed = pov != self._prev_pov
            self._prev_btns = btns
            self._prev_pov = pov

            twist_held = bool(btns & (1 << 4))  # L bumper
            climb_held = bool(btns & (1 << 5))  # R bumper

            # Button edges (Switch Pro Windows HID: B=0, A=1, Y=2, X=3, L=4, R=5, ZL=6, ZR=7, -=8, +=9)
            if just_btns & (1 << 1):  # A -> Wake
                self.client.send_command({"type": "active"})
            if just_btns & (1 << 0):  # B -> Sleep
                self.client.send_command({"type": "sleep"})
            if just_btns & (1 << 3):  # X -> Center
                self.target_height = 25
                self.client.send_command({"type": "twist", "xm": 0, "ym": 0, "zm": 0, "xr": 0, "yr": 0, "zr": 0})
                self.client.send_command({"type": "height", "height": 25})
            if just_btns & (1 << 9):  # + -> Reset
                self.client.send_command({"type": "reset"})
            if just_btns & (1 << 8):  # - -> Toggle Precision
                self.precision = not self.precision

            # D-Pad POV (0=Up Tripod, 9000/27000=R/L Ripple, 18000=Down Wave)
            if pov_changed and pov != 65535:
                if pov == 0:
                    self.client.send_command({"type": "gait", "group": 1})
                elif pov in (9000, 27000):
                    self.client.send_command({"type": "gait", "group": 2})
                elif pov == 18000:
                    self.client.send_command({"type": "gait", "group": 3})

            now = time.monotonic()
            scale = 0.55 if self.precision else 1.0

            # ZL (bit 6) lowers height, ZR (bit 7) raises height (25..55 mm total bodyLift)
            if not twist_held and (btns & ((1 << 6) | (1 << 7))) and (now - self._last_cmd) > 0.12:
                delta = (1 if (btns & (1 << 7)) else 0) - (1 if (btns & (1 << 6)) else 0)
                if delta != 0:
                    self.target_height = clamp_int(self.target_height + delta * 3, 25, 55)
                    self.client.send_command({"type": "height", "height": self.target_height})
                    self._last_cmd = now

            if climb_held:
                if (now - self._last_cmd) > 0.35:
                    if ly > 0.45:
                        self.client.send_command({"type": "climb", "dir": -1})
                        self._last_cmd = now
                    elif ly < -0.45:
                        self.client.send_command({"type": "climb", "dir": 1})
                        self._last_cmd = now
            elif twist_held:
                if (now - self._last_cmd) > 0.05:
                    xm = clamp_int(lx * 25 * scale, -30, 30)
                    ym = clamp_int(-ly * 25 * scale, -30, 30)
                    xr = clamp_int(-ry * 12 * scale, -15, 15)
                    yr = clamp_int(rx * 12 * scale, -15, 15)
                    self.client.send_command({"type": "twist", "xm": xm, "ym": ym, "zm": 0, "xr": xr, "yr": yr, "zr": 0})
                    self._last_cmd = now
            else:
                # FNHRBasic.cpp: +X = CrawlLeft, -X = CrawlRight
                cx = clamp_int(-lx * 60 * scale, -60, 60)
                cy = clamp_int(-ly * 60 * scale, -60, 60)
                ang = clamp_int(rx * 25 * scale, -25, 25)
                active = abs(cx) > 3 or abs(cy) > 3 or abs(ang) > 2
                cur = (cx, cy, ang) if active else (0, 0, 0)
                was_active = self._last_crawl != (0, 0, 0)
                changed = (
                    abs(cur[0] - self._last_crawl[0]) >= 3
                    or abs(cur[1] - self._last_crawl[1]) >= 3
                    or abs(cur[2] - self._last_crawl[2]) >= 2
                    or (active != was_active)
                )
                if (changed and (now - self._last_cmd) > 0.035) or (active and (now - self._last_cmd) > 0.12):
                    self._last_crawl = cur
                    self.client.send_command({"type": "crawl", "x": cur[0], "y": cur[1], "angle": cur[2]})
                    self._last_cmd = now

            with self.lock:
                self._state = {
                    "connected": True,
                    "name": f"Switch Pro / HID #{active_id}",
                    "lx": round(lx, 3),
                    "ly": round(ly, 3),
                    "rx": round(rx, 3),
                    "ry": round(ry, 3),
                    "twistHeld": twist_held,
                    "precision": self.precision,
                    "buttons": btns,
                    "pov": pov,
                }

            time.sleep(0.02)


def make_handler(client: HexapodClient, gamepad: NativeWindowsGamepad):
    class BridgeHandler(http.server.BaseHTTPRequestHandler):
        def log_message(self, fmt: str, *args) -> None:
            return

        def _send_json(self, obj: dict, code: int = 200) -> None:
            body = json.dumps(obj).encode("utf-8")
            self.send_response(code)
            self.send_header("Content-Type", "application/json; charset=utf-8")
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self) -> None:
            if self.path in ("/", "/index.html"):
                html = UI_PATH.read_bytes()
                self.send_response(200)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Content-Length", str(len(html)))
                self.end_headers()
                self.wfile.write(html)
            elif self.path == "/api/status":
                st = client.status()
                st["gamepad"] = gamepad.get_state()
                self._send_json(st)
            elif self.path.startswith("/emulator/"):
                fname = self.path.split("/emulator/", 1)[1].split("?", 1)[0]
                if fname in EMULATOR_ALLOWED and (EMULATOR_DIR / fname).is_file():
                    js = (EMULATOR_DIR / fname).read_bytes()
                    self.send_response(200)
                    self.send_header("Content-Type", "application/javascript; charset=utf-8")
                    self.send_header("Content-Length", str(len(js)))
                    self.send_header("Cache-Control", "no-store")
                    self.end_headers()
                    self.wfile.write(js)
                else:
                    self.send_error(404)
            else:
                self.send_error(404)

        def do_POST(self) -> None:
            try:
                length = int(self.headers.get("Content-Length", "0"))
            except ValueError:
                self._send_json({"ok": False, "error": "Invalid Content-Length"}, 400)
                return
            if length < 0 or length > 16384:
                self._send_json({"ok": False, "error": "Payload too large"}, 413)
                return
            raw = self.rfile.read(length) if length > 0 else b"{}"
            try:
                data = json.loads(raw.decode("utf-8"))
            except json.JSONDecodeError:
                self._send_json({"ok": False, "error": "Invalid JSON"}, 400)
                return

            if self.path == "/api/cmd":
                self._send_json(client.send_command(data))
            elif self.path == "/api/gamepad/reset":
                self._send_json(gamepad.reset_player1())
            elif self.path == "/api/gamepad/unpair":
                self._send_json(gamepad.unpair_bluetooth())
            elif self.path == "/api/gamepad":
                self._send_json({"ok": True, "gamepad": gamepad.set_config(data)})
            elif self.path == "/api/connect":
                host = str(data.get("host", "")).strip()
                if host == "auto_rf24":
                    port, has_ack, scanned = discover_rf24_dongle(client)
                    if port:
                        rf_host = f"RF24:{port}"
                        ok, err = client.connect_now(rf_host)
                        if ok:
                            with client.lock:
                                client.rf24_ack = has_ack
                            self._send_json({
                                "ok": True,
                                "host": rf_host,
                                "connected": True,
                                "rf24Ack": has_ack,
                                "message": (
                                    f"RF24 dongle linked on {port} (robot ACK OK)"
                                    if has_ack
                                    else f"RF24 dongle found on {port} — waiting for robot power/ACK"
                                ),
                            })
                        else:
                            self._send_json({"ok": False, "host": rf_host, "connected": False, "error": err})
                    else:
                        scanned_str = ", ".join(scanned) if scanned else "none"
                        err_msg = f"No RF24 USB dongle found (scanned COM ports: {scanned_str}). Plug in the flashed Remote and retry."
                        with client.lock:
                            client.last_error = err_msg
                        self._send_json({"ok": False, "connected": False, "error": err_msg})
                elif host == "auto":
                    found = discover_hexapod()
                    if found:
                        ok, err = client.connect_now(found)
                        if ok:
                            self._send_json({"ok": True, "host": found, "connected": True})
                        else:
                            self._send_json({"ok": False, "host": found, "connected": False, "error": err})
                    else:
                        with client.lock:
                            client.last_error = "Not found on LAN, 192.168.4.1, or 127.0.0.1"
                        self._send_json({"ok": False, "connected": False, "error": "Hexapod not found on LAN (port 65535). Check power/Wi-Fi or start the 3D emulator."})
                else:
                    ok, err = client.connect_now(host)
                    if ok:
                        self._send_json({"ok": True, "host": host.strip(), "connected": True})
                    else:
                        self._send_json({"ok": False, "host": host.strip(), "connected": False, "error": err})
            else:
                self.send_error(404)

    return BridgeHandler


class ThreadingHTTPServer(socketserver.ThreadingMixIn, http.server.HTTPServer):
    daemon_threads = True
    allow_reuse_address = True


def main() -> int:
    parser = argparse.ArgumentParser(description="Switch Pro & Note 9 Web Controller for Freenove Hexapod V3")
    parser.add_argument("--host", help="Hexapod IP (e.g. 127.0.0.1 for emulator, 192.168.4.1 for SoftAP, or omit to auto-discover)")
    parser.add_argument("--serial", help="Use Freenove Remote on COM port as a low-latency nRF24L01+ USB dongle (e.g. COM4)")
    parser.add_argument("--port", type=int, default=8085, help="Web UI port (default: 8085)")
    parser.add_argument("--no-browser", action="store_true", help="Do not open PC browser automatically")
    args = parser.parse_args()

    target = f"RF24:{args.serial.strip().upper()}" if args.serial else args.host
    if not target:
        print("Scanning LAN for Freenove Hexapod V3 (port 65535)...")
        target = discover_hexapod()
        if target:
            print(f"Found hexapod at {target}:{HEXAPOD_PORT}")
        else:
            print("Hexapod not found yet — enter an IP, click Auto Wi-Fi, or type COM4 for RF24 USB Dongle in the web UI.")

    client = HexapodClient(target)
    gamepad = NativeWindowsGamepad(client)
    server = ThreadingHTTPServer(("0.0.0.0", args.port), make_handler(client, gamepad))
    lan_ip = get_local_ip()

    print("\nFreenove Hexapod V3 — Switch Pro & Note 9 Controller Bridge", flush=True)
    print(f"  PC Browser:     http://localhost:{args.port}", flush=True)
    print(f"  Samsung Note 9: http://{lan_ip}:{args.port}", flush=True)
    print(f"  Target Robot:   {target or '(not set)'}:{HEXAPOD_PORT}", flush=True)
    print("  Press Ctrl+C to stop.\n", flush=True)

    def _handle_signal(signum, _frame) -> None:
        threading.Thread(target=server.shutdown, daemon=True).start()

    for sig in (signal.SIGINT, signal.SIGTERM):
        try:
            signal.signal(sig, _handle_signal)
        except (ValueError, OSError):
            pass

    if not args.no_browser:
        webbrowser.open(f"http://localhost:{args.port}")

    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()
        gamepad.close()
        client.close()
        print("\nStopped.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
