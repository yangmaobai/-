#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Unit & HTTP API tests for standalone turntable_web (runs on PC without hardware)."""

import importlib.util
import json
from http.server import ThreadingHTTPServer
from pathlib import Path
import tempfile
import threading
import unittest
from urllib.request import Request, urlopen

_SPEC = importlib.util.spec_from_file_location(
    "turntable_web_main", Path(__file__).resolve().with_name("main.py")
)
tw = importlib.util.module_from_spec(_SPEC)
_SPEC.loader.exec_module(tw)


class TestMotionMath(unittest.TestCase):
    def test_f1_ramp_and_move_matches_firmware(self):
        # 8 RPM, accel=180 -> ramp = ceil(8 * 76 * 50 / 1000) = ceil(30.4) = 31 ms
        self.assertEqual(tw.f1_ramp_ms(8, 180), 31)
        # 1 slot = 8533 counts at 8 RPM: cruise = ceil(8533*60000 / (51200*8)) = 1250 ms
        # total = 1250 + 31 = 1281 ms; + 450 ms settle = 1731 ms
        self.assertEqual(tw.f1_move_ms(8533, 8, 180), 1281)
        self.assertEqual(tw.predict_turn_ms(1, 8, 180, 450), 1731)
        # 5 slots = 42667 counts at 8 RPM: cruise = ceil(42667*60000 / (51200*8)) = 6251 ms
        # total = 6251 + 31 + 450 = 6732 ms
        self.assertEqual(tw.predict_turn_ms(5, 8, 180, 450), 6732)

    def test_faster_rpm_reduces_predicted_time(self):
        t_slow = tw.predict_turn_ms(5, 8, 180, 450)
        t_fast = tw.predict_turn_ms(5, 20, 160, 300)
        self.assertLess(t_fast, t_slow * 0.45)

    def test_triangular_profile_short_move(self):
        # Very low accel + high rpm triggers triangular profile (cruise < ramp)
        t = tw.f1_move_ms(2000, 60, 10)
        self.assertGreater(t, 0)


class TestTurntableController(unittest.TestCase):
    def setUp(self):
        self.tmpdir = tempfile.TemporaryDirectory()
        self.preset = Path(self.tmpdir.name) / "preset.json"
        self.sim = tw.SimStm32Transport(time_scale=0.0, support_tp_query=False)
        self.ctrl = tw.TurntableTuner(self.sim, preset_path=self.preset, sim_mode=True)

    def tearDown(self):
        self.ctrl.cleanup()
        self.tmpdir.cleanup()

    def test_initial_connection_and_defaults(self):
        st = self.ctrl.state()
        self.assertTrue(st["alive"])
        self.assertEqual(st["slot"], 0)
        self.assertEqual(st["mode"], 2)
        self.assertEqual(st["rpm"], 8)
        self.assertEqual(st["accel"], 180)
        self.assertFalse(st["brake_en"])
        self.assertEqual(st["brake_ms"], 450)
        self.assertFalse(st["tp_query_supported"])

    def test_apply_motion_sends_tp_and_tb(self):
        ok, msg = self.ctrl.run_op("apply_motion", {
            "rpm": 18, "accel": 170, "brake_en": False, "brake_ms": 300
        })
        self.assertTrue(ok, msg)
        self.assertEqual(self.sim.rpm, 18)
        self.assertEqual(self.sim.accel, 170)
        self.assertEqual(self.sim.brake_en, 0)
        self.assertEqual(self.sim.brake_ms, 300)
        self.assertTrue(self.ctrl.state()["rpm_synced"])

    def test_apply_motion_rejects_unsafe_rpm(self):
        ok, _ = self.ctrl.run_op("apply_motion", {"rpm": 150, "accel": 180, "brake_en": False, "brake_ms": 300})
        self.assertFalse(ok)
        self.assertEqual(self.sim.rpm, 8)

    def test_zero_origin_tmode2_resets_slot_to_zero(self):
        ok, _ = self.ctrl.run_op("ts", {"slot": 3})
        self.assertTrue(ok)
        self.assertEqual(self.ctrl.state()["slot"], 3)

        ok, _ = self.ctrl.run_op("zero_origin", {})
        self.assertTrue(ok)
        self.assertEqual(self.ctrl.state()["slot"], 0)
        self.assertEqual(self.ctrl.state()["mode"], 2)
        self.assertEqual(self.sim.tt_abs, 0)

    def test_rt_negative_wraps_forward_in_mode2(self):
        ok, _ = self.ctrl.run_op("rt", {"slots": -1})
        self.assertTrue(ok)
        st = self.ctrl.state()
        self.assertEqual(st["slot"], 5)
        rec = st["measurements"][0]
        self.assertEqual(rec["eff_slots"], 5)
        self.assertEqual(rec["deg"], 300)
        self.assertTrue(rec["ok"])

    def test_bench_angles_records_four_steps(self):
        self.ctrl.run_op("apply_motion", {"rpm": 20, "accel": 160, "brake_en": False, "brake_ms": 300})
        ok, msg = self.ctrl.run_op("bench_angles", {"pause_ms": 150})
        self.assertTrue(ok, msg)
        meas = self.ctrl.state()["measurements"]
        self.assertEqual(len(meas), 4)
        # Reversed order (newest first) -> 300, 180, 120, 60
        self.assertEqual([m["deg"] for m in meas], [300, 180, 120, 60])

    def test_estop_blocks_motion_until_resume(self):
        ok, _ = self.ctrl.run_op("estop", {})
        self.assertTrue(ok)
        self.assertTrue(self.ctrl.state()["estop"])
        ok, _ = self.ctrl.run_op("rt", {"slots": 1})
        self.assertFalse(ok)
        ok, _ = self.ctrl.run_op("resume", {})
        self.assertTrue(ok)
        ok, _ = self.ctrl.run_op("rt", {"slots": 1})
        self.assertTrue(ok)
        self.assertEqual(self.ctrl.state()["slot"], 1)

    def test_save_and_reload_preset(self):
        self.ctrl.run_op("apply_motion", {"rpm": 22, "accel": 165, "brake_en": False, "brake_ms": 280})
        ok, _ = self.ctrl.run_op("save_preset", {"note": "sweet spot"})
        self.assertTrue(ok)
        self.assertTrue(self.preset.exists())
        loaded = json.loads(self.preset.read_text(encoding="utf-8"))
        self.assertEqual(loaded["rpm"], 22)
        self.assertEqual(loaded["accel"], 165)
        self.assertEqual(loaded["brake_ms"], 280)

    def test_tp_query_supported_sim(self):
        sim2 = tw.SimStm32Transport(time_scale=0.0, support_tp_query=True)
        sim2.rpm = 18
        sim2.accel = 160
        ctrl2 = tw.TurntableTuner(sim2, preset_path=self.preset, sim_mode=True)
        try:
            st = ctrl2.state()
            self.assertTrue(st["tp_query_supported"])
            self.assertTrue(st["rpm_synced"])
            self.assertEqual(st["rpm"], 18)
            self.assertEqual(st["accel"], 160)
        finally:
            ctrl2.cleanup()


class TestHttpServer(unittest.TestCase):
    def setUp(self):
        self.tmpdir = tempfile.TemporaryDirectory()
        self.sim = tw.SimStm32Transport(time_scale=0.0)
        self.ctrl = tw.TurntableTuner(self.sim, preset_path=Path(self.tmpdir.name) / "p.json", sim_mode=True)
        self.server_ref = [None]
        self.srv = ThreadingHTTPServer(("127.0.0.1", 0), tw.make_handler(self.ctrl, self.server_ref))
        self.server_ref[0] = self.srv
        self.port = self.srv.server_address[1]
        self.th = threading.Thread(target=self.srv.serve_forever, daemon=True)
        self.th.start()

    def tearDown(self):
        self.srv.shutdown()
        self.srv.server_close()
        self.ctrl.cleanup()
        self.tmpdir.cleanup()

    def test_get_index_and_state_and_post_op(self):
        with urlopen("http://127.0.0.1:%d/" % self.port) as resp:
            html = resp.read().decode("utf-8")
            self.assertEqual(resp.status, 200)
            self.assertIn("转台调速与定位测试台", html)

        with urlopen("http://127.0.0.1:%d/api/state" % self.port) as resp:
            st = json.loads(resp.read().decode("utf-8"))
            self.assertTrue(st["alive"])
            self.assertEqual(st["slot"], 0)

        body = json.dumps({"op": "apply_motion", "args": {"rpm": 16, "accel": 175, "brake_en": False, "brake_ms": 300}}).encode("utf-8")
        req = Request("http://127.0.0.1:%d/api/op" % self.port, data=body, headers={"Content-Type": "application/json"}, method="POST")
        with urlopen(req) as resp:
            res = json.loads(resp.read().decode("utf-8"))
            self.assertTrue(res["ok"])
            self.assertEqual(res["state"]["rpm"], 16)
            self.assertEqual(res["state"]["brake_ms"], 300)

        body2 = json.dumps({"op": "ts", "args": {"slot": 2}}).encode("utf-8")
        req2 = Request("http://127.0.0.1:%d/api/op" % self.port, data=body2, headers={"Content-Type": "application/json"}, method="POST")
        with urlopen(req2) as resp:
            res2 = json.loads(resp.read().decode("utf-8"))
            self.assertTrue(res2["ok"])
            self.assertEqual(res2["state"]["slot"], 2)


if __name__ == "__main__":
    unittest.main(verbosity=2)
