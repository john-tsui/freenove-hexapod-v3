#!/usr/bin/env python3
"""Live Wi-Fi telemetry monitor for the Freenove Hexapod Robot V3.

Usage:
    python tools/live_stats.py                # Auto-discover hexapod on LAN (port 65535)
    python tools/live_stats.py --host 192.168.1.42
    python tools/live_stats.py --host 192.168.4.1   # Fallback SoftAP mode
"""

import argparse
import concurrent.futures
import socket
import sys
import time

TRANS_START = 128
TRANS_END = 129
REQ_ECHO = 0
RESP_ECHO = 1
REQ_TELEMETRY = 12
RESP_TELEMETRY = 13
PORT = 65535

ROBOT_STATES = {0: "Install", 1: "Calibrate", 2: "Boot", 3: "Action"}


def get_local_prefix() -> str:
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        s.connect(("8.8.8.8", 80))
        local_ip = s.getsockname()[0]
    except OSError:
        local_ip = "192.168.1.1"
    finally:
        s.close()
    parts = local_ip.split(".")
    return ".".join(parts[:3])


def probe_host(ip: str, timeout: float = 0.35) -> str | None:
    s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    s.settimeout(timeout)
    try:
        s.connect((ip, PORT))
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
    prefix = get_local_prefix()
    print(f"Scanning {prefix}.1-254 on port {PORT} for hexapod...")
    candidates = [f"{prefix}.{i}" for i in range(1, 255)]
    if prefix != "192.168.4":
        candidates.append("192.168.4.1")
    with concurrent.futures.ThreadPoolExecutor(max_workers=64) as ex:
        for result in ex.map(probe_host, candidates):
            if result:
                return result
    return None


def read_frame(sock: socket.socket) -> bytes | None:
    buf = bytearray()
    deadline = time.monotonic() + 1.0
    while time.monotonic() < deadline:
        try:
            chunk = sock.recv(64)
            if not chunk:
                return None
            buf.extend(chunk)
            start = buf.find(bytes([TRANS_START]))
            if start != -1:
                end = buf.find(bytes([TRANS_END]), start + 1)
                if end != -1:
                    return bytes(buf[start + 1 : end])
        except socket.timeout:
            return None
    return None


def parse_telemetry(payload: bytes) -> dict | None:
    if len(payload) < 13 or payload[0] != RESP_TELEMETRY:
        return None
    voltage = (payload[1] * 128 + payload[2]) / 100.0
    power_on = bool(payload[3])
    state = ROBOT_STATES.get(payload[4], f"Unknown({payload[4]})")
    mode = "Active" if payload[5] else "Sleep"
    body_lift = payload[6]
    leg_z = [payload[7 + i] - 64 for i in range(6)]
    u3 = (payload[13] * 128 + payload[14]) / 100.0 if len(payload) >= 18 else None
    u4 = (payload[15] * 128 + payload[16]) / 100.0 if len(payload) >= 18 else None
    rail_fault = payload[17] if len(payload) >= 18 else 0
    return {
        "voltage": voltage,
        "power_on": power_on,
        "state": state,
        "mode": mode,
        "body_lift": body_lift,
        "leg_z": leg_z,
        "u3": u3,
        "u4": u4,
        "rail_fault": rail_fault,
    }


def main() -> int:
    parser = argparse.ArgumentParser(description="Live Wi-Fi stats for Freenove Hexapod V3")
    parser.add_argument("--host", help="Hexapod IP address (auto-discovers if omitted)")
    parser.add_argument("--interval", type=float, default=0.5, help="Poll interval in seconds")
    args = parser.parse_args()

    host = args.host or discover_hexapod()
    if not host:
        print("Could not find hexapod on the network. Is it powered on and joined to Wi-Fi?")
        return 1

    print(f"Connecting to hexapod at {host}:{PORT} (Ctrl+C to quit)...")
    while True:
        sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        sock.settimeout(2.0)
        try:
            sock.connect((host, PORT))
            print(f"Connected to {host}:{PORT}\n")
            while True:
                sock.sendall(bytes([TRANS_START, REQ_TELEMETRY, TRANS_END]))
                frame = read_frame(sock)
                if frame:
                    stats = parse_telemetry(frame)
                    if stats:
                        pwr = "ON " if stats["power_on"] else "OFF"
                        legs = " ".join(f"L{i+1}:{z:+3d}" for i, z in enumerate(stats["leg_z"]))
                        rails = ""
                        if stats["u3"] is not None and stats["u4"] is not None:
                            rails = f" | U3(L):{stats['u3']:4.2f}V U4(R):{stats['u4']:4.2f}V"
                        alert = ""
                        if stats["rail_fault"]:
                            sides = []
                            if stats["rail_fault"] & 1:
                                sides.append("LEFT(L1-3)")
                            if stats["rail_fault"] & 2:
                                sides.append("RIGHT(L4-6)")
                            alert = f"  *** STALL/SAG: {'+'.join(sides)} ***"
                        ts = time.strftime("%H:%M:%S")
                        print(
                            f"[{ts}] Batt: {stats['voltage']:5.2f}V{rails} | Servos: {pwr} | "
                            f"{stats['state']:9s} ({stats['mode']:6s}) | H:{stats['body_lift']:2d}mm | {legs}{alert}",
                            flush=True,
                        )
                time.sleep(args.interval)
        except KeyboardInterrupt:
            print("\nStopped.")
            return 0
        except OSError as exc:
            print(f"Connection lost ({exc}); retrying in 2s...", flush=True)
            time.sleep(2.0)
        finally:
            sock.close()


if __name__ == "__main__":
    sys.exit(main())
