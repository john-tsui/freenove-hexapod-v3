import http.client
import json
import socket
import sys
import threading
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "emulator"))

import server as emu_server
from tools import live_stats


class TestEmulatorServer(unittest.TestCase):
    def setUp(self) -> None:
        self.http_srv, self.tcp_srv, self.bridge = emu_server.create_servers(
            host="127.0.0.1", http_port=0, tcp_port=0
        )
        self.http_port = self.http_srv.server_address[1]
        self.tcp_port = self.tcp_srv.server_address[1]

        self.http_thread = threading.Thread(target=self.http_srv.serve_forever, daemon=True)
        self.tcp_thread = threading.Thread(target=self.tcp_srv.serve_forever, daemon=True)
        self.http_thread.start()
        self.tcp_thread.start()

    def tearDown(self) -> None:
        self.http_srv.shutdown()
        self.http_srv.server_close()
        self.tcp_srv.shutdown()
        self.tcp_srv.server_close()

    def _http_get(self, path: str) -> bytes:
        conn = http.client.HTTPConnection("127.0.0.1", self.http_port, timeout=2)
        try:
            conn.request("GET", path)
            resp = conn.getresponse()
            self.assertEqual(resp.status, 200)
            return resp.read()
        finally:
            conn.close()

    def _http_post_json(self, path: str, body: dict) -> dict:
        conn = http.client.HTTPConnection("127.0.0.1", self.http_port, timeout=2)
        try:
            data = json.dumps(body).encode("utf-8")
            conn.request("POST", path, body=data, headers={"Content-Type": "application/json"})
            resp = conn.getresponse()
            self.assertEqual(resp.status, 200)
            return json.loads(resp.read().decode("utf-8"))
        finally:
            conn.close()

    def test_http_serves_assets_and_info(self) -> None:
        html = self._http_get("/index.html").decode("utf-8")
        self.assertIn("Freenove Hexapod V3", html)
        info = json.loads(self._http_get("/api/info").decode("utf-8"))
        self.assertTrue(info["ok"])
        self.assertEqual(info["tcpPort"], self.tcp_port)

    def test_tcp_echo_voltage_and_telemetry_compat_with_live_stats(self) -> None:
        # Simulate browser posting live telemetry
        self._http_post_json(
            "/api/sync",
            {
                "voltage": 8.12,
                "powerOn": 1,
                "state": 3,
                "activeMode": 1,
                "bodyLift": 35,
                "legZ": [-35, -35, -35, 0, -35, -35],
                "u3": 5.02,
                "u4": 5.01,
                "railFault": 0,
            },
        )

        with socket.create_connection(("127.0.0.1", self.tcp_port), timeout=2) as sock:
            sock.settimeout(2.0)

            # Echo
            sock.sendall(bytes([emu_server.TRANS_START, emu_server.REQ_ECHO, emu_server.TRANS_END]))
            frame = live_stats.read_frame(sock)
            self.assertEqual(frame, bytes([emu_server.RESP_ECHO]))

            # Supply voltage
            sock.sendall(bytes([emu_server.TRANS_START, emu_server.REQ_SUPPLY_VOLTAGE, emu_server.TRANS_END]))
            v_frame = live_stats.read_frame(sock)
            self.assertIsNotNone(v_frame)
            self.assertEqual(v_frame[0], emu_server.RESP_SUPPLY_VOLTAGE)
            voltage = (v_frame[1] * 128 + v_frame[2]) / 100.0
            self.assertAlmostEqual(voltage, 8.12, places=2)

            # Telemetry parsed directly by tools/live_stats.py
            sock.sendall(bytes([emu_server.TRANS_START, emu_server.REQ_TELEMETRY, emu_server.TRANS_END]))
            t_frame = live_stats.read_frame(sock)
            self.assertIsNotNone(t_frame)
            parsed = live_stats.parse_telemetry(t_frame)
            self.assertIsNotNone(parsed)
            self.assertAlmostEqual(parsed["voltage"], 8.12, places=2)
            self.assertEqual(parsed["state"], "Action")
            self.assertEqual(parsed["mode"], "Active")
            self.assertEqual(parsed["body_lift"], 35)
            self.assertEqual(parsed["leg_z"], [-35, -35, -35, 0, -35, -35])
            self.assertAlmostEqual(parsed["u3"], 5.02, places=2)
            self.assertAlmostEqual(parsed["u4"], 5.01, places=2)

    def test_tcp_blocking_order_bridges_to_browser_and_completes(self) -> None:
        # Mark browser connected
        self._http_post_json("/api/sync", {"state": 3, "activeMode": 1})

        results: list[bytes | None] = []

        def tcp_client() -> None:
            with socket.create_connection(("127.0.0.1", self.tcp_port), timeout=3) as sock:
                sock.settimeout(3.0)
                sock.sendall(bytes([emu_server.TRANS_START, emu_server.REQ_CRAWL_FORWARD, emu_server.TRANS_END]))
                results.append(live_stats.read_frame(sock))  # orderStart
                results.append(live_stats.read_frame(sock))  # orderDone

        t = threading.Thread(target=tcp_client)
        t.start()

        # Poll /api/sync until command arrives, then acknowledge via /api/done
        received = []
        for _ in range(30):
            sync_resp = self._http_post_json("/api/sync", {"state": 3, "activeMode": 1})
            if sync_resp["commands"]:
                received.extend(sync_resp["commands"])
                break
            threading.Event().wait(0.05)

        self.assertEqual(len(received), 1)
        self.assertEqual(received[0]["type"], "crawlForward")
        self._http_post_json("/api/done", {"id": received[0]["id"]})

        t.join(timeout=3)
        self.assertEqual(results, [bytes([emu_server.ORDER_START]), bytes([emu_server.ORDER_DONE])])

    def test_tcp_blocking_order_without_browser_does_not_leak_events_or_queue(self) -> None:
        with socket.create_connection(("127.0.0.1", self.tcp_port), timeout=2) as sock:
            sock.settimeout(2.0)
            sock.sendall(bytes([emu_server.TRANS_START, emu_server.REQ_CRAWL_FORWARD, emu_server.TRANS_END]))
            self.assertEqual(live_stats.read_frame(sock), bytes([emu_server.ORDER_START]))
            self.assertEqual(live_stats.read_frame(sock), bytes([emu_server.ORDER_DONE]))

        self.assertEqual(len(self.bridge._done_events), 0)
        self.assertEqual(len(self.bridge._pending_commands), 0)


if __name__ == "__main__":
    unittest.main()
