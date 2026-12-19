"""calib_web 的操作逻辑（web_ops）：用假 STM32 走一遍标定，并检查和 calib_points 一样的保护。"""

import filecmp
import json
import math
import sys
import tempfile
import unittest
from pathlib import Path

APPS = Path(__file__).resolve().parents[2] / "maixcam" / "apps"
sys.path.insert(0, str(APPS / "calib_web"))

import web_ops as wo  # noqa: E402
from stm32_link import Stm32Link  # noqa: E402

T = (2.1, 0.35, 120.0, -0.05, 1.2, 60.0, 0.0002, 0.0021, 1.0)


def mm_to_px(x, y):
    w = T[6] * x + T[7] * y + T[8]
    return ((T[0] * x + T[1] * y + T[2]) / w, (T[3] * x + T[4] * y + T[5]) / w)


class Clock:
    def __init__(self):
        self.t = 0

    def now(self):
        return self.t

    def sleep(self, ms):
        self.t += ms


class FakeStm32:
    def __init__(self):
        self.x10 = self.y10 = 0
        self.sent = []
        self.link = None
        self.zq = None

    def read(self, n):
        return b""

    def write(self, data):
        line = data.decode().strip()
        self.sent.append(line)
        r = "OK"
        if line == "PS":
            r = "POS,%d,%d,0" % (self.x10, self.y10)
        elif line == "SQ":
            r = "SV,0,1500,0"
        elif line == "ZQ":
            if self.zq is None:
                return
            r = self.zq
        elif line.startswith("GX,"):
            _, x, y = line.split(",")
            self.x10, self.y10, r = int(x), int(y), "DONE"
        elif line.startswith(("JX", "JY")):
            d = int(line[2:])
            if line[1] == "X":
                self.x10 += d
            else:
                self.y10 += d
            r = "DONE"
        self.link.feed((r + "\n").encode())


class FakePhoto:
    def __init__(self, dots):
        self.dots = dots

    def save(self, path):
        Path(path).write_bytes(b"jpg")

    def gray(self, x0, y0, w, h):
        return bytes(30 if any(math.hypot(x + x0 - a, y + y0 - b) <= 5 for a, b in self.dots) else 210
                     for y in range(h) for x in range(w))


class WebOpsTest(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.clock = Clock()
        self.dev = FakeStm32()
        self.link = Stm32Link(self.dev, self.clock.now, self.clock.sleep, start_thread=False)
        self.dev.link = self.link
        self.targets = [(x, y) for y in (-40, 20, 80) for x in (20, 95, 170)]
        dots = [mm_to_px(x, y) for x, y in self.targets]
        self.ops = wo.Ops(self.link, lambda: FakePhoto(dots), self.tmp.name, sleep_ms=self.clock.sleep)
        self.ops.init()

    def tearDown(self):
        self.tmp.cleanup()

    def test_copies_match_calib_points(self):
        for name in ("calib_math.py", "lift_math.py", "stm32_link.py"):
            self.assertTrue(filecmp.cmp(APPS / "calib_web" / name, APPS / "calib_points" / name, shallow=False), name)

    def test_full_calibration(self):
        o = self.ops
        with self.assertRaises(wo.OpError):
            o.run("rec", {})                                   # 没有停靠点
        self.dev.x10, self.dev.y10 = 1900, 800
        self.link.query_pos()
        o.run("park", {})
        o.run("lift", {"to": "top"})
        self.assertEqual(self.dev.sent[-1], "SP2,1700")
        o.run("safe", {})
        for i, (x, y) in enumerate(self.targets):
            o.run("go_park", {})
            self.dev.x10, self.dev.y10 = x * 10, y * 10
            if i == 0:
                with self.assertRaises(wo.OpError):            # 指尖没降下去
                    o.run("rec", {})
            o.run("lift", {"to": "bottom"})
            o.run("rec", {})
            self.assertEqual((self.dev.x10, self.dev.y10), (1900, 800))   # 拍照时在停靠点
            px, py = mm_to_px(x, y)
            o.run("tap", {"x": px + 4, "y": py - 3})
            self.assertAlmostEqual(o.st["refined"][0], px, delta=0.6)
            if i == 1:
                o.run("tap", {"x": mm_to_px(*self.targets[0])[0], "y": mm_to_px(*self.targets[0])[1]})
                with self.assertRaises(wo.OpError):            # 同一个圆点
                    o.run("confirm", {})
                o.run("tap", {"x": px, "y": py})
            o.run("confirm", {})
        d = json.loads((Path(self.tmp.name) / "machine_calib.json").read_text(encoding="utf-8"))
        self.assertEqual(len(d["points"]), 9)
        self.assertLess(d["fit"]["loo_max_mm"], 0.5)
        self.assertTrue(all(p["lift_us"] == 1100 for p in d["points"]))
        with self.assertRaises(wo.OpError):
            o.run("drop", {})                                  # 还在停靠点
        self.dev.x10, self.dev.y10 = 1500, 850
        self.link.query_pos()
        o.run("drop", {})
        o.run("lift", {"to": "bottom"})
        o.run("lift", {"delta": 100})
        o.run("lift", {"delta": 50})
        o.run("pick", {})
        self.assertEqual(o.d["lift_pick_us"], 1250)
        qx, qy = mm_to_px(60, 50)
        o.run("test", {"x": qx, "y": qy})
        self.assertLess(abs(self.dev.x10 - 600), 10)
        self.assertEqual(self.dev.sent[-1], "SP2,1250")
        s = json.dumps(o.state())
        self.assertIn("loo_rms_mm", s)

    def test_jog_limits(self):
        with self.assertRaises(wo.OpError):
            self.ops.run("jog", {"axis": "X", "d10": 500})
        self.ops.run("jog", {"axis": "Y", "d10": -20})
        self.assertIn("JY-20", self.dev.sent)

    def test_go_home_lifts_first(self):
        self.ops.d["lift_safe_us"] = 1600
        self.ops.st["lift"] = 1300
        self.dev.x10, self.dev.y10 = 800, 300
        self.link.query_pos()
        n = len(self.dev.sent)
        self.ops.run("go_home", {})
        tail = [c for c in self.dev.sent[n:] if c.startswith(("SP2", "GX"))]
        self.assertEqual(tail, ["SP2,1600", "GX,0,0"])
        self.assertEqual((self.dev.x10, self.dev.y10), (0, 0))
        self.ops.run("limit", {"values": ["10", "150", "-40", "60"]})
        with self.assertRaises(wo.OpError):
            self.ops.run("go_home", {})                 # 零点不在限位内就不走

    def test_exit_home_lifts_then_homes_on_old_firmware(self):
        self.ops.d["lift_safe_us"] = 1600
        self.ops.st["lift"] = 1300
        self.dev.x10, self.dev.y10 = 800, 300
        n = len(self.dev.sent)
        self.assertTrue(self.ops.exit_home())
        tail = [c for c in self.dev.sent[n:] if c.startswith(("SP2", "GX"))]
        self.assertEqual(tail, ["SP2,1600", "GX,0,0"])
        self.assertEqual((self.dev.x10, self.dev.y10), (0, 0))

    def test_exit_home_skips_when_already_at_zero(self):
        self.ops.d["lift_safe_us"] = 1600
        self.dev.x10 = self.dev.y10 = 0
        n = len(self.dev.sent)
        self.assertFalse(self.ops.exit_home())
        tail = [c for c in self.dev.sent[n:] if c.startswith(("SP2", "GX"))]
        self.assertEqual(tail, [])

    def test_exit_home_respects_zq_on_hardened_firmware(self):
        self.ops.d["lift_safe_us"] = 1600
        self.dev.x10, self.dev.y10 = 500, 200
        self.dev.zq = "ZQ,0"
        n = len(self.dev.sent)
        self.assertFalse(self.ops.exit_home())
        self.assertEqual([c for c in self.dev.sent[n:] if c.startswith(("SP2", "GX"))], [])

        self.dev.zq = "ZQ,1"
        n = len(self.dev.sent)
        self.assertTrue(self.ops.exit_home())
        self.assertEqual([c for c in self.dev.sent[n:] if c.startswith(("SP2", "GX"))], ["SP2,1600", "GX,0,0"])

    def test_exit_home_skips_when_estop_and_checks_limits(self):
        self.ops.d["lift_safe_us"] = 1600
        self.dev.x10, self.dev.y10 = 500, 200
        self.link.stopped = True
        n = len(self.dev.sent)
        self.assertFalse(self.ops.exit_home())
        self.assertEqual([c for c in self.dev.sent[n:] if c.startswith(("SP2", "GX"))], [])

        self.link.stopped = False
        self.ops.run("limit", {"values": ["10", "150", "-40", "60"]})
        with self.assertRaises(wo.OpError):
            self.ops.exit_home()

    def test_grip_open_width_is_adjustable_and_saved(self):
        self.ops.run("grip", {"open": True})
        self.assertEqual(self.dev.sent[-1].split(",")[0], "SP3")
        self.assertTrue(self.dev.sent[-1].endswith(",%d" % wo.GRIP_OPEN_US) or any(
            c == "SP3,%d" % wo.GRIP_OPEN_US for c in self.dev.sent))
        for _ in range(3):
            self.ops.run("grip_adj", {"delta": 20})
        self.assertEqual(self.ops.st["grip"], wo.GRIP_OPEN_US + 60)
        self.ops.run("grip_save", {})
        self.assertEqual(json.load(open(self.ops.data_path))["grip_open_us"], wo.GRIP_OPEN_US + 60)
        self.assertEqual(self.ops.state()["grip_open_us"], wo.GRIP_OPEN_US + 60)
        self.ops.run("grip", {"open": False})
        self.ops.run("grip", {"open": True})
        self.assertEqual(self.ops.st["grip"], wo.GRIP_OPEN_US + 60)       # 之后「张开」用保存的值
        for _ in range(40):
            self.ops.run("grip_adj", {"delta": 100})
        self.assertEqual(self.ops.st["grip"], wo.GRIP_OPEN_MAX_US)        # 不超范围
        self.ops.run("grip", {"open": False})
        self.ops.st["grip"] = wo.GRIP_OPEN_MIN_US - 1
        with self.assertRaises(wo.OpError):
            self.ops.run("grip_save", {})                                # 超出允许脉宽范围不能保存

    def test_separate_pick_height_for_40mm_and_20mm(self):
        self.ops.run("lift", {"to": "top"})
        self.ops.run("safe", {})
        self.ops.run("grip_save_slot", {"size": 40, "kind": "pick", "value": 1240})
        self.ops.run("grip_save_slot", {"size": 20, "kind": "pick", "value": 1060})
        st = self.ops.state()
        self.assertEqual(st["grip_by_size"]["40"]["pick"], 1240)
        self.assertEqual(st["grip_by_size"]["20"]["pick"], 1060)
        self.assertEqual(st["pick_us"], 1240)
        self.assertLessEqual(st["lift_lo"], 1060)
        self.ops.run("lift", {"to": "pick", "size": 40})
        self.assertEqual(self.ops.st["lift"], 1240)
        self.ops.run("lift", {"to": "pick", "size": 20})
        self.assertEqual(self.ops.st["lift"], 1060)
        with self.assertRaises(wo.OpError):
            self.ops.run("grip_save_slot", {"size": 20, "kind": "pick", "value": st["safe_us"]})

    def test_large_cone_pick_and_close_preset(self):
        self.ops.run("lift", {"to": "top"})
        self.ops.run("safe", {})
        self.ops.run("grip_save_slot", {"size": 40, "kind": "pick", "value": 1400})
        self.ops.run("grip_save_slot", {"size": "cone", "kind": "pick", "value": 1280})
        self.ops.run("grip_save_slot", {"size": "cone", "kind": "close", "value": 1250})
        st = self.ops.state()
        self.assertEqual(st["grip_by_size"]["40"]["pick"], 1400)
        self.assertEqual(st["grip_by_size"]["40"]["cone_pick"], 1280)
        self.assertEqual(st["grip_by_size"]["40"]["cone_close"], 1250)
        self.ops.run("lift", {"to": "pick", "size": "cone"})
        self.assertEqual(self.ops.st["lift"], 1280)
        self.ops.run("grip", {"size": "cone", "open": False})
        self.assertEqual(self.ops.st["grip"], 1250)
        saved = json.loads((Path(self.tmp.name) / "machine_calib.json").read_text(encoding="utf-8"))
        self.assertEqual(saved["grip_by_size"]["40"]["cone_pick"], 1280)
        self.assertEqual(saved["grip_by_size"]["40"]["cone_close"], 1250)

    def test_user_xy_limits(self):
        self.assertIn("SL,0,1930,-500,900", self.dev.sent)          # init 下发当前限位
        self.dev.x10, self.dev.y10 = 1500, 600
        self.link.query_pos()
        self.ops.run("limit", {"which": "xmax"})
        self.ops.run("limit", {"which": "ymax"})
        self.assertIn("SL,0,1500,-500,600", self.dev.sent)
        st = self.ops.state()
        self.assertEqual(st["limits"], [0, 150, -50, 60])
        self.assertTrue(st["user_limits"])
        with self.assertRaises(wo.OpError):
            self.ops.run("jog", {"axis": "X", "d10": 20})            # 越过新 X 最大
        with self.assertRaises(wo.OpError):
            self.ops.go_safe_then(1600, 0)                          # 自动移动也拦
        self.ops.run("limit", {"values": ["5", "180.5", "-40", "85"]})
        self.assertIn("SL,50,1805,-400,850", self.dev.sent)
        saved = json.loads((Path(self.tmp.name) / "machine_calib.json").read_text(encoding="utf-8"))
        self.assertEqual(saved["user_limits"], [50, 1805, -400, 850])
        for bad in (["0", "10", "0", "100"], ["0", "400", "0", "100"], ["a", "1", "2", "3"], ["1", "2"]):
            with self.assertRaises(wo.OpError):
                self.ops.run("limit", {"values": bad})
        self.ops.d.update({"park_x10": 1900, "park_y10": 800, "lift_safe_us": 1700})
        self.ops.bc["corners"] = [[300, -300], [1600, 700]]
        with self.assertRaises(wo.OpError):
            self.ops.run("bc_dry", {})                              # 停靠点 X 190 超出 180.5，出发前就拒绝
        self.assertEqual(self.ops.bc["state"], "idle")
        self.ops.run("limit", {"reset": True})
        self.assertIsNone(self.ops.d["user_limits"])
        self.assertIn("SL,0,1930,-500,900", self.dev.sent[-3:])


class BlockWorld(FakeStm32):
    """跟踪升降/夹爪：在抓取高度张开 = 块放下；在抓取高度闭合且块在 10 mm 内 = 夹起。
    块在夹爪里的偏心（off）夹起时保留、不会自动居中（最坏情况），放下时再加上 slip。"""

    GRAB_R10 = 100

    def __init__(self, pick_us, slip=None, every=(0, 0)):
        super().__init__()
        self.lift = 1700
        self.pick_us = pick_us
        self.block = None          # 托盘上的块 (x10, y10)；None = 在夹爪里
        self.off = (0, 0)          # 块在夹爪里的偏心
        self.slip = slip or {}     # 第 n 次放下时块被碰歪多少 (dx10, dy10)
        self.every = every         # 每次放下都偏这么多（放块偏移会累积的情况）
        self.drops = 0
        self.miss = 0

    def write(self, data):
        line = data.decode().strip()
        if line.startswith("SP2,"):
            self.lift = int(line.split(",")[1])
        elif line.startswith("SP3,") and self.lift == self.pick_us:
            us = int(line.split(",")[1])
            if us == wo.GRIP_OPEN_US and self.block is None:
                self.drops += 1
                dx, dy = self.slip.get(self.drops, (0, 0))
                self.block = (self.x10 + self.off[0] + dx + self.every[0],
                              self.y10 + self.off[1] + dy + self.every[1])
            elif us == wo.GRIP_CLOSE_US and self.block is not None:
                ox, oy = self.block[0] - self.x10, self.block[1] - self.y10
                if math.hypot(ox, oy) <= self.GRAB_R10:
                    self.off, self.block = (ox, oy), None
                else:
                    self.miss += 1

        super().write(data)

    def hand_back(self):
        """人把块放回夹爪正中。"""
        self.block, self.off = None, (0, 0)


class BlockPhoto:
    W, H = 640, 480

    def __init__(self, block_px):
        self.c = block_px

    def save(self, path):
        Path(path).write_bytes(b"jpg")

    def _px(self, x, y):
        if self.c and abs(x - self.c[0]) <= 18 and abs(y - self.c[1]) <= 18:
            return (200, 30, 30)
        return (120, 120, 110)

    def rgb(self, x0, y0, w, h):
        return bytes(v for y in range(y0, y0 + h) for x in range(x0, x0 + w) for v in self._px(x + 0.5, y + 0.5))

    def rgb_small(self, sw, sh):
        k = self.W / sw
        return bytes(v for y in range(sh) for x in range(sw) for v in self._px((x + 0.5) * k, (y + 0.5) * k))


class EdgeBgPhoto(BlockPhoto):
    """背景照：停靠点的夹爪夹着块，右边缘露出一块蓝色。"""

    def _px(self, x, y):
        if x > 600 and 190 < y < 310:
            return (30, 30, 200)
        return super()._px(x, y)


class BlockDetectTest(unittest.TestCase):
    def test_ignores_gripper_block_at_image_edge_in_background(self):
        import block_detect as bd
        res = bd.find_block(EdgeBgPhoto(None), BlockPhoto((300.0, 200.0)))
        self.assertIsNotNone(res)
        self.assertAlmostEqual(res[0], 300.0, delta=1.0)
        self.assertAlmostEqual(res[1], 200.0, delta=1.0)


class BlockCalTest(unittest.TestCase):
    def run_bc(self, slip=None, every=(0, 0), on_pause=None):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        clock = Clock()
        dev = BlockWorld(1350, slip, every)
        link = Stm32Link(dev, clock.now, clock.sleep, start_thread=False)
        dev.link = link

        def grab():
            return BlockPhoto(None if dev.block is None else mm_to_px(dev.block[0] / 10.0, dev.block[1] / 10.0))
        o = wo.Ops(link, grab, tmp.name, sleep_ms=clock.sleep)
        o.init()
        o.d.update({"park_x10": 1900, "park_y10": 800, "lift_safe_us": 1700, "lift_pick_us": 1350,
                    "points": [{"id": 1, "machine_x10": 0, "machine_y10": 0, "pixel": [1, 1]}]})
        o.st["lift"] = 1700
        with self.assertRaises(wo.OpError):
            o.run("bc_start", {})                       # 没设区域角
        dev.x10, dev.y10 = 300, -300
        link.query_pos()
        o.run("bc_corner", {"idx": 0})
        dev.x10, dev.y10 = 1600, 700
        link.query_pos()
        o.run("bc_corner", {"idx": 1})
        with self.assertRaises(wo.OpError):
            o.run("bc_start", {})                       # 夹爪没夹块
        o.run("grip", {"open": False})
        o.run("bc_start", {})
        with self.assertRaises(wo.OpError):
            o.run("jog", {"axis": "X", "d10": 20})      # 进行中不许别的操作
        n = 0
        while True:
            busy = o.bc_tick()
            if o.bc["state"] == "paused":
                self.assertIsNotNone(on_pause, o.bc["msg"])
                on_pause(o, dev)
                o.run("bc_pause", {})
                continue
            if not busy:
                break
            n += 1
            self.assertLess(n, 500)
        return o, dev, tmp

    def test_block_calibration_fits_and_keeps_dot_backup(self):
        o, dev, tmp = self.run_bc()
        self.assertEqual(o.bc["state"], "done", o.bc["msg"])
        self.assertIsNone(dev.block)                    # 最后块又在夹爪里
        self.assertEqual((dev.x10, dev.y10), (1900, 800))
        d = json.loads((Path(tmp.name) / "machine_calib.json").read_text(encoding="utf-8"))
        self.assertEqual(d["fit"]["method"], "block40")
        self.assertEqual(len(d["points"]), 16)
        self.assertLess(d["fit"]["fit_rms_mm"], 0.5)
        self.assertLess(d["fit"]["loo_max_mm"], 1.5)            # 角点外推 + 像素量化
        self.assertEqual(d["dot_points_backup"][0]["id"], 1)
        # 移动前总是先升到安全高度
        sent = dev.sent
        for i, c in enumerate(sent):
            if c.startswith("GX,"):
                lifts = [x for x in sent[:i] if x.startswith("SP2,")]
                self.assertEqual(lifts[-1], "SP2,1700")

    def test_bumped_block_is_dropped_as_outlier(self):
        o, dev, tmp = self.run_bc(slip={6: (90, 0)})   # 第 6 次放下时块被碰歪 9 mm
        self.assertEqual(o.bc["state"], "done", o.bc["msg"])
        self.assertIn(6, o.d["fit"]["dropped"])
        self.assertLess(o.d["fit"]["loo_max_mm"], 1.5)

    def test_drift_does_not_accumulate(self):
        # 每次放下都往 +Y 偏 1.5 mm：只回原放置点夹的话 16 次累积 24 mm，后面就夹不起来
        o, dev, tmp = self.run_bc(every=(0, 15))
        self.assertEqual(o.bc["state"], "done", o.bc["msg"])
        self.assertEqual(dev.miss, 0)
        self.assertLess(abs(dev.off[1]), 40)
        self.assertTrue([r for r in o.bc["results"] if r.get("fix_mm")])

    def test_big_slip_pauses_after_photo_and_user_hands_back(self):
        seen = []

        def hand_back(o, dev):
            seen.append(o.bc["i"])
            self.assertIn("偏了", o.bc["msg"])
            dev.hand_back()
            o.run("grip", {"open": False})               # 暂停时允许按「闭合」
            with self.assertRaises(wo.OpError):
                o.run("jog", {"axis": "X", "d10": 20})
        o, dev, tmp = self.run_bc(slip={7: (0, 200)}, on_pause=hand_back)
        self.assertEqual(seen, [7])
        self.assertEqual(o.bc["state"], "done", o.bc["msg"])
        self.assertIn(7, o.d["fit"]["dropped"])
        self.assertLess(o.d["fit"]["loo_max_mm"], 1.5)

    def test_manual_pause_then_nudge_block_rephotographs(self):
        o_ref = {}

        def nudge(o, dev):
            self.assertIn("照片已拍", o.bc["msg"])
            r = o.bc["results"][-1]
            self.assertIsNotNone(r["px"])                # 人动块之前的数据点保留
            dev.block = (r["x10"] + 30, r["y10"] - 20)   # 人把块挪了一下，夹爪仍张开
            o_ref["n"] = len(o.bc["results"])

        def once(o, dev, done=[]):
            nudge(o, dev)
            done.append(1)

        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        orig = wo.Ops.bc_regrip_target
        calls = {"n": 0}

        def wrapped(self_, r):
            calls["n"] += 1
            if calls["n"] == 3:
                self_.bc["pause_req"] = True             # 模拟第 3 点进行中按了「暂停」
            return orig(self_, r)
        wo.Ops.bc_regrip_target = wrapped
        self.addCleanup(setattr, wo.Ops, "bc_regrip_target", orig)
        o, dev, _ = self.run_bc(on_pause=once)
        self.assertEqual(o.bc["state"], "done", o.bc["msg"])
        self.assertEqual(dev.miss, 0)

    def test_manual_marks_refit_and_survive_restart(self):
        o, dev, tmp = self.run_bc(slip={6: (0, 200)}, on_pause=lambda o, dev: (dev.hand_back(),
                                                                          o.run("grip", {"open": False})))
        self.assertEqual(o.bc["state"], "done", o.bc["msg"])
        r3 = o.bc["results"][2]
        auto = list(r3["auto_px"])
        o.run("bc_mark", {"id": 3, "x": auto[0] + 3, "y": auto[1] - 2})
        st = o.state()["bc"]["results"][2]
        self.assertTrue(st["manual"])
        self.assertEqual(st["px"], [round(auto[0] + 3, 2), round(auto[1] - 2, 2)])
        with self.assertRaises(wo.OpError):
            o.run("bc_mark", {"id": 6, "x": 100, "y": 100})       # 滑太多的点不许标
        with self.assertRaises(wo.OpError):
            o.run("bc_mark", {"id": 3, "x": -5, "y": 100})
        o.run("bc_refit", {})
        self.assertEqual(o.d["fit"]["method"], "block40")
        o.run("bc_auto", {"id": 3})
        self.assertFalse(o.state()["bc"]["results"][2]["manual"])
        o.run("bc_mark", {"id": 4, "x": 200, "y": 100})
        # 重开 app：上次的照片和标点还在，可以继续改、重新拟合
        o2 = wo.Ops(o.link, lambda: None, tmp.name, sleep_ms=lambda ms: None)
        o2.init()
        self.assertEqual(o2.bc["state"], "loaded")
        self.assertEqual(o2.bc["results"][3]["px"], [200.0, 100.0])
        o2.run("bc_auto", {"id": 4})
        o2.d.update({"park_x10": 1900, "park_y10": 800})
        o2.run("bc_refit", {})
        self.assertLess(o2.d["fit"]["loo_max_mm"], 1.5)

    def test_dry_run_visits_corners_then_park_without_releasing(self):
        clock = Clock()
        dev = BlockWorld(1350)
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        link = Stm32Link(dev, clock.now, clock.sleep, start_thread=False)
        dev.link = link
        o = wo.Ops(link, lambda: BlockPhoto(None), tmp.name, sleep_ms=clock.sleep)
        o.init()
        o.d.update({"park_x10": 1900, "park_y10": 800, "lift_safe_us": 1700, "lift_pick_us": 1350})
        o.bc["corners"] = [[300, -300], [1600, 700]]
        o.run("bc_dry", {})
        while o.bc_tick():
            pass
        gx = [c for c in dev.sent if c.startswith("GX,")]
        self.assertEqual(gx, ["GX,300,-300", "GX,1600,-300", "GX,1600,700", "GX,300,700", "GX,1900,800"])
        self.assertFalse([c for c in dev.sent if c.startswith("SP3,")])
        self.assertEqual(o.bc["state"], "idle")

    def test_stop_lifts_to_safe(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        clock = Clock()
        dev = BlockWorld(1350)
        link = Stm32Link(dev, clock.now, clock.sleep, start_thread=False)
        dev.link = link
        o = wo.Ops(link, lambda: BlockPhoto(None), tmp.name, sleep_ms=clock.sleep)
        o.init()
        o.d.update({"park_x10": 1900, "park_y10": 800, "lift_safe_us": 1700, "lift_pick_us": 1350})
        o.bc["corners"] = [[300, -300], [1600, 700]]
        o.run("grip", {"open": False})
        o.run("bc_start", {})
        for _ in range(2):
            o.bc_tick()
        o.st["lift"] = 1350
        o.run("bc_stop", {})
        self.assertEqual(o.bc["state"], "stopped")
        self.assertEqual(dev.sent[-1], "SP2,1700")


if __name__ == "__main__":
    unittest.main()


class RealDataRefitTest(unittest.TestCase):
    """12-06 第二轮放块标定实测数据（16 点）：链式估位在夹回重放之后的点错 13~23 mm，
    网页拟合只剩 10 点、留一 3.2 mm。逐点二选一（mixed）应把好点救回来。"""

    # id: 放置点, 链式估计 block10, 手点像素, 自动像素
    D = {1: ((600, -440), (600.0, -440.0), (517.33, 307.33), (500.42, 336.97)),
         2: ((1720, -440), (1720.0, -440.0), (95.33, 321.33), (106.59, 351.02)),
         3: ((600, 760), (607.8, 746.6), (428.67, 49.33), (426.22, 87.91)),
         4: ((1720, 760), (1744.2, 749.1), (144.67, 52.0), (157.71, 88.54)),
         5: ((973, -440), (1025.8, -437.1), (348.0, 307.33), (347.74, 347.79)),
         6: ((1347, -440), (1429.3, -428.4), None, (223.75, 351.8)),
         7: ((1720, -40), (1698.5, -134.3), None, (132.86, 236.59)),
         8: ((1347, -40), (1287.5, -171.5), (239.33, 201.33), (241.41, 234.58)),
         9: ((973, -40), (953.6, -42.7), (368.0, 208.0), (366.75, 233.74)),
         10: ((600, -40), (600.7, -73.4), (478.0, 204.0), (467.01, 232.26)),
         11: ((600, 360), (600.3, 334.8), (445.33, 114.67), (438.61, 152.23)),
         12: ((973, 360), (957.7, 363.8), (352.0, 116.0), (351.12, 151.94)),
         13: ((1347, 360), (1346.3, 349.7), (246.0, 119.33), (247.81, 151.52)),
         14: ((1720, 360), (1724.8, 342.0), None, (146.97, 154.04)),
         15: ((1347, 760), (1285.0, 588.3), None, (248.68, 88.40)),
         16: ((973, 760), (935.7, 533.4), (344.0, 49.33), (347.47, 87.14))}

    def results(self):
        return [{"id": i, "x10": v[0][0], "y10": v[0][1], "block10": list(v[1]), "px": v[2], "auto_px": v[3]}
                for i, v in self.D.items()]

    def test_mixed_positions_rescue_points_after_regrip(self):
        rs = self.results()
        best = wo.Ops._bc_best(wo.Ops, rs, "px", [], True)
        fit, good, dropped, name, mach = best
        self.assertEqual(name, "mixed")
        self.assertLess(fit["loo_rms_mm"], 3.0)                       # 网页原来 3.21
        self.assertIn(8, [r["id"] for r in good])
        self.assertIn(16, [r["id"] for r in good])
        self.assertEqual(mach[16], (973, 760))                        # 链式估计错了，用放置点
        self.assertEqual(mach[5], (1025.8, -437.1))                   # 链式估计对，用链式
        auto = wo.Ops._bc_best(wo.Ops, [dict(r, px=r["auto_px"]) for r in rs], "px", [], True)
        self.assertLess(auto[0]["loo_rms_mm"], 2.8)                   # 网页原来 3.48
        self.assertGreaterEqual(len(auto[1]), 14)
