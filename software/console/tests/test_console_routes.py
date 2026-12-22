"""Smoke tests for modularized MK-VI V3.4 console HTTP routes, static assets, and WebSocket."""

import os
import sys
import unittest
from unittest import mock

from fastapi.testclient import TestClient

TESTS_DIR = os.path.dirname(os.path.abspath(__file__))
APP_DIR = os.path.dirname(TESTS_DIR)
if APP_DIR not in sys.path:
    sys.path.insert(0, APP_DIR)

import server as srv  # noqa: E402

JS_LOAD_ORDER = [
    "i18n.js",
    "servo_dock.js",
    "api.js",
    "ui_controls.js",
    "motion.js",
    "render3d.js",
    "gamepad.js",
    "plan2d.js",
    "state_sync.js",
]


class TestConsoleRoutes(unittest.TestCase):
    def setUp(self) -> None:
        self._p_start = mock.patch.object(srv.ctrl.ps5, "start")
        self._p_stop = mock.patch.object(srv.ctrl.ps5, "stop")
        self._p_start.start()
        self._p_stop.start()
        self.client_cm = TestClient(srv.app)
        self.client = self.client_cm.__enter__()

    def tearDown(self) -> None:
        self.client_cm.__exit__(None, None, None)
        self._p_stop.stop()
        self._p_start.stop()

    def test_index_and_static_assets(self) -> None:
        r = self.client.get("/")
        self.assertEqual(r.status_code, 200)
        html = r.text
        self.assertIn("/static/css/console.css", html)

        # Verify all 9 JS scripts are referenced in exact load order
        positions = []
        for name in JS_LOAD_ORDER:
            tag = f"/static/js/{name}"
            pos = html.find(tag)
            self.assertGreater(pos, -1, f"Missing script tag for {tag}")
            positions.append(pos)
        self.assertEqual(positions, sorted(positions), "JS script tags are out of order")

        # Verify CSS & all JS assets serve 200 with real content
        css = self.client.get("/static/css/console.css")
        self.assertEqual(css.status_code, 200)
        self.assertGreater(len(css.text), 500)
        for name in JS_LOAD_ORDER:
            js = self.client.get(f"/static/js/{name}")
            self.assertEqual(js.status_code, 200, f"Failed to fetch {name}")
            self.assertGreater(len(js.text), 500, f"Unexpectedly small JS file: {name}")

    def test_core_and_mesh_get_endpoints(self) -> None:
        for ep in ("/api/state", "/api/ports", "/api/config", "/api/meshes", "/api/servo/diagnose"):
            r = self.client.get(ep)
            self.assertEqual(r.status_code, 200, f"GET {ep} failed: {r.status_code}")

        meshes = self.client.get("/api/meshes").json()
        part_ids = {item["id"] for item in meshes.get("parts", [])}
        self.assertTrue({"01A", "01C", "08"}.issubset(part_ids))

        for pid in ("01A", "01C", "08"):
            mr = self.client.get(f"/api/meshes/{pid}")
            self.assertEqual(mr.status_code, 200, f"GET /api/meshes/{pid} failed")
            self.assertGreater(len(mr.content), 84)

    def test_motion_plotter_physics_and_safety_endpoints(self) -> None:
        r = self.client.post("/api/preset/ready")
        self.assertEqual(r.status_code, 200)
        self.assertTrue(r.json().get("ok"))

        r = self.client.post("/api/tool", json={"tool": "gripper"})
        self.assertEqual(r.status_code, 200)
        self.assertTrue(r.json().get("ok"))

        r = self.client.post("/api/ik", json={"x": 172, "y": 0, "z": 40, "move": False})
        self.assertEqual(r.status_code, 200)
        self.assertTrue(r.json().get("ok"))

        r = self.client.post("/api/plotter/preview", json={"mode": "text", "content": "MK6"})
        self.assertEqual(r.status_code, 200)
        self.assertTrue(r.json().get("ok"))

        r = self.client.post("/api/physics/spawn", json={"material": "wood"})
        self.assertEqual(r.status_code, 200)
        self.assertTrue(r.json().get("ok"))

        r = self.client.post("/api/physics/reset")
        self.assertEqual(r.status_code, 200)
        self.assertTrue(r.json().get("ok"))

        r = self.client.post("/api/estop")
        self.assertEqual(r.status_code, 200)
        self.assertTrue(r.json().get("ok"))

        r = self.client.post("/api/torque", json={"enabled": True})
        self.assertEqual(r.status_code, 200)
        self.assertTrue(r.json().get("ok"))

    def test_websocket_initial_state_and_commands(self) -> None:
        with self.client.websocket_connect("/ws") as ws:
            init = ws.receive_json()
            for key in ("angles", "telemetry", "fk", "physics", "config"):
                self.assertIn(key, init, f"Missing WS initial field: {key}")

            ws.send_json({"type": "preset", "name": "ready"})
            ws.send_json({"type": "jog_step", "dx": 2.0, "dy": 0.0, "dz": 0.0})
            follow = ws.receive_json()
            self.assertIsInstance(follow, dict)

    def test_gripper_cal_routes_and_slider_order(self) -> None:
        html = self.client.get("/").text
        idx_close = html.find('data-i18n="gripClose"')
        idx_slider = html.find('id="gripSlider"')
        idx_open = html.find('data-i18n="gripOpen"')
        self.assertGreater(idx_close, -1)
        self.assertGreater(idx_slider, idx_close, "Close (0%) button must sit left of gripSlider")
        self.assertGreater(idx_open, idx_slider, "Open (100%) button must sit right of gripSlider")

        r = self.client.post("/api/gripper/cal/begin")
        self.assertEqual(r.status_code, 200)
        self.assertTrue(r.json().get("ok"))

        r = self.client.post("/api/gripper/cal/nudge", json={"delta_deg": -3.0})
        self.assertEqual(r.status_code, 200)
        self.assertTrue(r.json().get("ok"))

        r = self.client.post("/api/gripper/cal/mark", json={"point": "open"})
        self.assertEqual(r.status_code, 200)
        self.assertTrue(r.json().get("ok"))

        r = self.client.post("/api/gripper/cal/cancel")
        self.assertEqual(r.status_code, 200)
        self.assertTrue(r.json().get("ok"))


if __name__ == "__main__":
    unittest.main(verbosity=2)
