#!/usr/bin/env python3
"""Switch Pro Controller & Samsung Note 9 Web Bridge for Freenove Hexapod V3.

Zero external dependencies (Python standard library only).
Serves a responsive Gamepad + Touch + Live Telemetry HUD for both Windows PC
and Android (Samsung Note 9) browsers, bridging commands to the hexapod over
TCP port 65535 (real robot on NERV Wi-Fi, SoftAP 192.168.4.1, or 3D emulator).

Usage:
    python tools/switch_pro_controller.py                     # Auto-discover robot on LAN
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


class HexapodClient:
    """Thread-safe persistent TCP client for the Freenove Hexapod V3."""

    def __init__(self, host: str | None) -> None:
        self.lock = threading.Lock()
        self.host: str | None = host
        self.sock: socket.socket | None = None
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
        self.connected = False
        self.busy = False
        self.rx_buf.clear()

    def _ensure_connected_locked(self) -> bool:
        if self.connected and self.sock is not None:
            return True
        if not self.host:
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
                if not self._ensure_connected_locked() or self.sock is None:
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
            h = clamp_int(cmd.get("height", 25), 0, 45)
            frame = bytes([TRANS_START, REQ_CHANGE_BODY_HEIGHT, 64 + h, TRANS_END])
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
            if not self._ensure_connected_locked() or self.sock is None:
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
            return {
                "host": self.host,
                "connected": self.connected,
                "busy": self.busy,
                "gait": self.gait,
                "error": self.last_error,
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
                            # Report 0x01: neutral rumble (8 bytes) + subcmd 0x30 (Set Player LEDs) + 0x01 (LED 1 ON)
                            pkt = bytearray(49)
                            pkt[0] = 0x01
                            pkt[1] = 0x00
                            pkt[2:10] = bytes([0x00, 0x01, 0x40, 0x40, 0x00, 0x01, 0x40, 0x40])
                            pkt[10] = 0x30
                            pkt[11] = 0x01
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
                            if locked:
                                break
                    finally:
                        k32.CloseHandle(handle)
            finally:
                setupapi.SetupDiDestroyDeviceInfoList(hdev)
            return locked
        except Exception:
            return False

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

            # ZL (bit 6) lowers height, ZR (bit 7) raises height
            if not twist_held and (btns & ((1 << 6) | (1 << 7))) and (now - self._last_cmd) > 0.12:
                delta = (1 if (btns & (1 << 7)) else 0) - (1 if (btns & (1 << 6)) else 0)
                if delta != 0:
                    self.target_height = clamp_int(self.target_height + delta * 3, 0, 45)
                    self.client.send_command({"type": "height", "height": self.target_height})
                    self._last_cmd = now

            if twist_held:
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
            elif self.path == "/api/gamepad":
                self._send_json({"ok": True, "gamepad": gamepad.set_config(data)})
            elif self.path == "/api/connect":
                host = data.get("host", "")
                if host == "auto":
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
    parser.add_argument("--port", type=int, default=8085, help="Web UI port (default: 8085)")
    parser.add_argument("--no-browser", action="store_true", help="Do not open PC browser automatically")
    args = parser.parse_args()

    target = args.host
    if not target:
        print("Scanning LAN for Freenove Hexapod V3 (port 65535)...")
        target = discover_hexapod()
        if target:
            print(f"Found hexapod at {target}:{HEXAPOD_PORT}")
        else:
            print("Hexapod not found yet — you can enter an IP or click Auto-Discover in the web UI.")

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
