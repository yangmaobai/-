"""pick_place app: pure logic (pick_logic) and a smoke run against fake maix + fake STM32."""

import filecmp
import importlib
import json
import math
import sys
import tempfile
import time as _time
import types
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
APP_DIR = ROOT / "maixcam" / "apps" / "pick_place"
W, H = 640, 480
BG_RGB = (190, 185, 175)
# fake world: gantry mm -> pixel
T = (2.0, 0.2, 140.0, -0.1, 2.0, 80.0, 0.0001, 0.0015, 1.0)


def mm_to_px(x, y):
    w = T[6] * x + T[7] * y + T[8]
    return ((T[0] * x + T[1] * y + T[2]) / w, (T[3] * x + T[4] * y + T[5]) / w)


def render(blocks, w, h):
    """RGB888 bytes; blocks are dicts with px, py (full-res), r (full-res px), rgb."""
    s = W / w
    out = bytearray(BG_RGB * (w * h))
    for b in blocks:
        cx, cy, r = b["px"] / s, b["py"] / s, b["r"] / s
        for y in range(max(0, int(cy - r)), min(h, int(cy + r) + 1)):
            for x in range(max(0, int(cx - r)), min(w, int(cx + r) + 1)):
                if (x + 0.5 - cx) ** 2 + (y + 0.5 - cy) ** 2 <= r * r:
                    out[3 * (y * w + x):3 * (y * w + x) + 3] = bytes(b["rgb"])
    return bytes(out)


class LogicTest(unittest.TestCase):
    def setUp(self):
        sys.path.insert(0, str(APP_DIR))
        for m in ("pick_logic", "calib_math", "lift_math"):
            sys.modules.pop(m, None)
        self.pl = importlib.import_module("pick_logic")

    def tearDown(self):
        sys.path.remove(str(APP_DIR))

    def test_shared_modules_match_calib_points(self):
        for name in ("calib_math.py", "stm32_link.py", "lift_math.py"):
            self.assertTrue(filecmp.cmp(APP_DIR / name, ROOT / "maixcam/apps/calib_points" / name, shallow=False),
                            name + " drifted from calib_points copy")

    def test_detect_blobs_finds_blocks_of_any_colour(self):
        w, h = 160, 120
        bg = render([], w, h)
        blocks = [{"px": 200, "py": 150, "r": 40, "rgb": (220, 30, 30)},
                  {"px": 450, "py": 300, "r": 16, "rgb": (240, 240, 235)},   # 25% white block
                  {"px": 500, "py": 100, "r": 24, "rgb": (20, 20, 20)}]
        blobs = self.pl.detect_blobs(bg, render(blocks, w, h), w, h, scale=4, min_area=8)
        self.assertEqual(len(blobs), 3)
        self.assertGreater(blobs[0]["area"], blobs[-1]["area"])
        for b in blocks:
            near = self.pl.nearest_blob(blobs, b["px"], b["py"], 6)
            self.assertIsNotNone(near, b)
        self.assertEqual(self.pl.color_name(blobs[0]["rgb"]), "red")
        self.assertEqual(self.pl.color_name((20, 20, 20)), "black")
        self.assertEqual(self.pl.color_name((40, 90, 220)), "blue")

    def test_detect_ignores_noise_and_small_specks(self):
        w, h = 160, 120
        bg = bytearray(render([], w, h))
        cur = bytearray(bg)
        for i in range(0, len(cur), 7):
            cur[i] = min(255, cur[i] + 20)       # sensor noise below threshold
        cur[3 * (50 * w + 50)] = 0               # 1-pixel speck
        self.assertEqual(self.pl.detect_blobs(bytes(bg), bytes(cur), w, h, min_area=8), [])

    def test_uses_auto_fit_for_block40(self):
        ident = [1, 0, 0, 0, 1, 0, 0, 0, 1]
        shift = [1, 0, 5, 0, 1, 0, 0, 0, 1]
        cal = {"fit": {"matrix": ident, "method": "block40"}, "fit_auto": {"matrix": shift}}
        self.assertEqual(self.pl.pixel_to_machine10(cal, 10, 20), (150, 200))
        cal["fit"]["method"] = None                     # 之后又做了对点标定：fit_auto 作废
        self.assertEqual(self.pl.pixel_to_machine10(cal, 10, 20), (100, 200))

    def test_limits_cover_recorded_positions(self):
        cal = {"park_x10": 1900, "park_y10": 800, "drop_x10": -150, "drop_y10": 360,
               "points": [{"machine_x10": 100, "machine_y10": -450}]}
        lim = self.pl.limits_for(cal)
        self.assertEqual(lim, (-200, 1950, -500, 900))
        self.assertTrue(self.pl.in_limits(lim, -150, 360))
        self.assertFalse(self.pl.in_limits(None, -150, 360))
        cal["drop_x10"] = 500
        cal["park_x10"] = 1800
        self.assertIsNone(self.pl.limits_for(cal))
        cal["user_limits"] = [50, 1805, -400, 850]                  # 网页里用户设的限位优先
        self.assertEqual(self.pl.limits_for(cal), (50, 1805, -400, 850))
        cal["user_limits"] = [0, 1930, -500, 900]
        self.assertIsNone(self.pl.limits_for(cal))

    def test_pick_plan_travels_high_and_lowers_only_over_target(self):
        cal = {"lift_safe_us": 1600, "lift_pick_us": 1350, "drop_x10": 50, "drop_y10": 60,
               "park_x10": 1900, "park_y10": 800}
        steps = self.pl.pick_plan(cal, (700, 300), 1900, 1300, slot=2)
        kinds = [s[0] for s in steps]
        lift = None
        for s in steps:
            if s[0] == "lift":
                lift = s[1]
            if s[0] in ("move", "turn"):
                self.assertEqual(lift, 1600, s)    # never moves while lowered
        self.assertIn(("move", 700, 300), steps)
        self.assertIn(("turn", 2), steps)
        i_low = steps.index(("lift", 1350))
        self.assertEqual(steps[i_low - 1], ("move", 700, 300))
        self.assertLess(steps.index(("grip", 1300)), steps.index(("move", 50, 60)))
        self.assertEqual(steps[-1], ("move", 1900, 800))
        self.assertEqual(kinds.count("grip"), 3)


def lift_calib(lm):
    """升降标定（与 LIFT CAL 页写入的格式相同），真实参数 z0=126 mm, beta0=22 deg, k=0.1 deg/us。"""
    pts = [(u, round(lm.model((126.0, 22.0, 0.1), u), 1)) for u in (1360, 1440, 1520, 1600, 1680)]
    return lm.summarise(pts)


class LiftBySizeTest(unittest.TestCase):
    def setUp(self):
        sys.path.insert(0, str(APP_DIR))
        for m in ("pick_logic", "calib_math", "lift_math"):
            sys.modules.pop(m, None)
        self.pl = importlib.import_module("pick_logic")
        self.lm = importlib.import_module("lift_math")
        cm = importlib.import_module("calib_math")
        mm = [(x, y) for y in (-40, 20, 80) for x in (20, 95, 170)]
        self.calib = {"fit": cm.summarise([mm_to_px(x, y) for x, y in mm], mm), "lift_pick_us": 1400}

    def tearDown(self):
        sys.path.remove(str(APP_DIR))

    def blob(self, mx, my, d_mm):
        """在 (mx, my) 处、托盘平面直径 d_mm 的圆形物块对应的检测框面积。"""
        px, py = mm_to_px(mx, my)
        qx, qy = mm_to_px(mx + 1, my)
        rx, ry = mm_to_px(mx, my + 1)
        px_per_mm2 = abs((qx - px) * (ry - py) - (qy - py) * (rx - px))
        return {"cx": px, "cy": py, "area": math.pi * (d_mm / 2) ** 2 * px_per_mm2}

    def test_footprint_and_size_class(self):
        for d in (20, 40):
            f = self.pl.footprint_mm(self.calib, self.blob(95, 20, d))
            self.assertAlmostEqual(f, d, delta=0.5)
            self.assertEqual(self.pl.size_class_mm(f), d)
        self.assertEqual(self.pl.size_class_mm(24.0), 20)
        self.assertEqual(self.pl.size_class_mm(34.9), 20)
        self.assertEqual(self.pl.size_class_mm(35.0), 40)
        self.assertEqual(self.pl.size_class_mm(80), 40)

    def test_size_20_matrix_fallback_and_override(self):
        cal = json.loads(json.dumps(self.calib))
        self.assertEqual(self.pl.pixel_to_machine10(cal, 320, 240, size_mm=20),
                         self.pl.pixel_to_machine10(cal, 320, 240, size_mm=40))
        m40 = self.pl.fit_matrix(cal, size_mm=40)
        m20 = list(m40)
        m20[2] += 8.0
        m20[5] += 12.0
        cal["fit_20"] = {"matrix": m20, "method": "block20"}
        cal["fit_auto_20"] = {"matrix": m20}
        p40 = self.pl.pixel_to_machine10(cal, 320, 240, size_mm=40)
        p20 = self.pl.pixel_to_machine10(cal, 320, 240, size_mm=20)
        self.assertNotEqual(p40, p20)

    def test_without_lift_calibration_uses_fixed_pick_height(self):
        us, info = self.pl.pick_lift_us(self.calib, self.blob(95, 20, 30))
        self.assertEqual((us, info["mode"]), (1400, "fixed"))
        self.calib["lift"] = dict(lift_calib(self.lm), ok=False)
        self.assertEqual(self.pl.pick_lift_us(self.calib, self.blob(95, 20, 30))[0], 1400)
        self.calib["lift"]["ok"] = True
        self.assertEqual(self.pl.pick_lift_us(self.calib, None)[0], 1400)   # 点空白处：没有检测框

    def test_grip_height_follows_block_size_within_safe_range(self):
        self.calib["lift"] = lift = lift_calib(self.lm)
        self.assertTrue(lift["ok"])
        prev = None
        for d, want in ((20, 8.0), (40, 16.0)):
            us, info = self.pl.pick_lift_us(self.calib, self.blob(95, 20, d))
            self.assertEqual(info["size_mm"], d)
            self.assertTrue(lift["us_safe_min"] <= us <= lift["us_safe_max"])
            tip = self.lm.model((126.0, 22.0, 0.1), us)
            self.assertAlmostEqual(tip, want, delta=0.6)            # 指尖真的到了目标高度
            if prev is not None:
                self.assertGreater(tip, prev)
            prev = tip

    def test_change_fraction(self):
        a = bytes([10, 20, 30] * 100)
        self.assertEqual(self.pl.change_fraction(a, a), 0.0)
        b = bytearray(a)
        b[0:15] = bytes([200, 20, 30] * 5)
        self.assertAlmostEqual(self.pl.change_fraction(a, bytes(b)), 0.05)
        self.assertEqual(self.pl.change_fraction(a, a[:30]), 1.0)

    def scene(self, shapes, w=160, h=120, scale=4):
        """在托盘平面（mm）上画物块，拍成小图，检测并换算成天车坐标。
        shapes: ("ball", x, y, r) 或 ("rect", x0, x1, y0, y1)，都是 mm。"""
        cm = importlib.import_module("calib_math")
        m = self.pl.fit_matrix(self.calib)
        out = bytearray(BG_RGB * (w * h))
        for yy in range(h):
            for xx in range(w):
                x, y = cm.project(m, ((xx + 0.5) * scale, (yy + 0.5) * scale))
                for sh in shapes:
                    if (sh[0] == "ball" and (x - sh[1]) ** 2 + (y - sh[2]) ** 2 <= sh[3] ** 2) or \
                            (sh[0] == "rect" and sh[1] <= x <= sh[2] and sh[3] <= y <= sh[4]):
                        out[3 * (yy * w + xx):3 * (yy * w + xx) + 3] = bytes((200, 40, 40))
        self.mi = {}
        blobs = self.pl.detect_blobs(render([], w, h), bytes(out), w, h, scale=scale, min_area=8, split=True,
                                     mask_out=self.mi)
        self.occ = self.pl.Occupancy(self.calib, self.mi)
        for bl in blobs:
            bl["m10"] = self.pl.pixel_to_machine10(self.calib, bl["cx"], bl["cy"])
        return blobs

    def near(self, blobs, x, y, tol=4.0):
        hits = [b for b in blobs if math.hypot(b["m10"][0] / 10.0 - x, b["m10"][1] / 10.0 - y) < tol]
        self.assertEqual(len(hits), 1, (x, y, [b["m10"] for b in blobs]))
        return hits[0]

    def with_tray(self):
        self.calib.update(lift_safe_us=1700, park_x10=0, park_y10=0)
        self.calib["points"] = [{"machine_x10": x * 10, "machine_y10": y * 10}
                                for x, y in ((10, -50), (180, -50), (10, 90), (180, 90))]

    def test_touching_balls_are_split(self):
        blobs = self.scene([("ball", 60, 20, 15), ("ball", 90, 20, 15)])
        self.assertEqual(len(blobs), 2)
        self.assertEqual(blobs[0]["group"], blobs[1]["group"])
        self.near(blobs, 60, 20)
        self.near(blobs, 90, 20)
        self.assertEqual(len(self.scene([("ball", 150, 60, 12)])), 1)       # 单个块不会被切开
        self.assertEqual(len(self.scene([("rect", 120, 150, 40, 70)])), 1)

    def test_fingers_need_room_only_along_their_axis(self):
        # 未标定投放孔时：两指沿 X 无阻挡的块（孤立）依然优先于有阻挡的块
        blobs = self.scene([("ball", 50, 20, 15), ("ball", 80, 20, 15),
                            ("ball", 150, -25, 12), ("ball", 150, -1, 12)])
        self.assertEqual(len(blobs), 4)
        pick, skipped = self.pl.choose_pick(self.calib, blobs)
        self.assertEqual(skipped, 0)
        self.assertIn(pick, (self.near(blobs, 150, -25), self.near(blobs, 150, -1)))
        self.assertTrue(self.near(blobs, 50, 20)["blocked_by"])
        self.assertFalse(self.near(blobs, 50, 20)["cluster"])
        # 夹爪改成沿 Y 开合就反过来
        self.calib["finger_axis"] = "y"
        pick, _ = self.pl.choose_pick(self.calib, blobs)
        self.assertIn(pick, (self.near(blobs, 50, 20), self.near(blobs, 80, 20)))
        # 记录了投放孔：离投放孔近的先抓（不管大小）
        del self.calib["finger_axis"]
        two = self.scene([("ball", 40, -30, 15), ("ball", 160, 70, 8)])
        self.calib.update(drop_x10=1700, drop_y10=800)
        self.assertIs(self.pl.choose_pick(self.calib, two)[0], self.near(two, 160, 70))
        self.calib.update(drop_x10=200, drop_y10=-400)
        self.assertIs(self.pl.choose_pick(self.calib, two)[0], self.near(two, 40, -30))
        del self.calib["drop_x10"], self.calib["drop_y10"]
        # 夹空过的位置这一轮不再夹
        lone = self.scene([("ball", 150, 60, 10)])
        self.assertIsNotNone(self.pl.choose_pick(self.calib, lone)[0])
        self.assertIsNone(self.pl.choose_pick(self.calib, lone, [(1505, 595)])[0])

    def test_face_to_face_cubes_get_pushed_apart(self):
        self.with_tray()
        blobs = self.scene([("rect", 80, 140, 5, 35)])        # 两个 30 mm 方块整面贴着：分不开
        self.assertEqual(len(blobs), 1)
        pick, skipped = self.pl.choose_pick(self.calib, blobs)
        self.assertIsNone(pick)
        self.assertTrue(blobs[0]["cluster"])
        push = self.pl.plan_push(self.calib, blobs, self.occ)
        self.assertIsNotNone(push)
        self.check_push(push, blobs)
        steps = self.pl.push_plan(self.calib, push, 1300, 1900)
        self.assertEqual(steps[1], ("grip", 1300))
        self.assertEqual(steps[-1], ("move", self.calib["park_x10"], self.calib["park_y10"]))
        moves = [st for st in steps if st[0] == "move"][1:-1]
        self.assertGreaterEqual(len(moves), 3)                                # 分小段推
        for st in moves:
            self.assertTrue(-50 * 10 - 50 <= st[2] <= 90 * 10 + 50)
        # 同一处推过两次就不再推：反复推，有限次后一定停
        pushed = []
        for _ in range(10):
            p = self.pl.plan_push(self.calib, blobs, self.occ, pushed)
            if p is None:
                break
            pushed.append(p["contact"])
        self.assertIsNone(p)
        self.assertLessEqual(len(pushed), 6)
        # 没有标定点（不知道托盘在哪）、没有前景图就不推
        self.assertIsNone(self.pl.plan_push(self.calib, blobs, None))
        del self.calib["points"]
        self.assertIsNone(self.pl.plan_push(self.calib, blobs, self.occ))

    def check_push(self, push, blobs, lim=None):
        """推头落点在前景图上是空的，推头的路径穿过目标，终点和落点在托盘、限位内。"""
        s, e, c = push["start"], push["end"], push["contact"]
        self.assertTrue(self.occ.free(s, self.pl.PUSHER_R_MM))
        self.assertFalse(self.occ.free(c, 2.0))                               # 接触点在物块上
        d = (e[0] - s[0], e[1] - s[1])
        self.assertGreater(d[0] * push["n"][0] + d[1] * push["n"][1], 15)    # 朝 n 推过去
        box = self.pl.tray_box(self.calib)
        self.assertTrue(box[0] - 5 <= s[0] <= box[1] + 5 and box[2] - 5 <= s[1] <= box[3] + 5)
        if lim is not None:
            self.assertTrue(self.pl.in_limits(lim, int(s[0] * 10), int(s[1] * 10)))
            self.assertTrue(self.pl.in_limits(lim, int(e[0] * 10), int(e[1] * 10)))

    def test_push_never_lands_on_other_blocks_or_leaves_tray(self):
        self.with_tray()
        # 长条贴着托盘下边（y=-50），旁边上方又有块：只能往空的一边推，或者不推
        blobs = self.scene([("rect", 80, 140, -48, -18), ("ball", 110, 5, 12)])
        push = self.pl.plan_push(self.calib, blobs, self.occ)
        if push is not None:
            self.check_push(push, blobs)

    def test_packed_cubes_and_cylinders_get_a_push(self):
        # 挤在一起时单块仍能入候选；若人工/脚本调用 plan_push，仍能算出不越界的推开路径
        self.with_tray()
        lim = (0, 1720, -440, 760)
        for shapes in ([("rect", 60, 100, 0, 40), ("rect", 100, 140, 0, 40), ("ball", 80, 60, 20), ("ball", 120, 60, 20)],
                       [("rect", 80, 110, 10, 40), ("rect", 110, 140, 10, 40), ("ball", 95, 55, 15), ("ball", 125, 55, 15)],
                       [("rect", 60, 90, -35, -5), ("rect", 88, 118, -30, 0), ("ball", 75, 10, 15), ("ball", 104, 14, 15)]):
            blobs = self.scene(shapes)
            self.pl.annotate_clearance(self.calib, blobs)
            self.assertFalse(any(b["isolated"] for b in blobs))
            push = self.pl.plan_push(self.calib, blobs, self.occ, lim=lim)
            self.assertIsNotNone(push, shapes)
            self.check_push(push, blobs, lim)

    def test_blocks_past_the_gantry_limit_are_clamped_or_skipped(self):
        lim = (0, 1720, -440, 760)
        self.assertEqual(self.pl.clamp_to_limits(lim, 1415, -600), (1415, -440))   # 超 16 mm <= 18 mm，贴边抓
        self.assertIsNone(self.pl.clamp_to_limits(lim, 504, -635))                 # 超 19.5 mm > 18 mm，跳过
        # 四角同时在 X 与 Y 各自超 <=18mm 时（如 dx=12.7, dy=16.2, 对角 20.6>18）也应贴角抓而非丢弃
        self.assertEqual(self.pl.clamp_to_limits((0, 1860, -560, 900), 1987, 1062), (1860, 900))
        lim = (0, 1720, -50, 760)
        blobs = self.scene([("ball", 100, -26, 12), ("ball", 150, 60, 10)])        # 前一个超出 y 下限 21 mm > 18 mm
        pick, skipped = self.pl.choose_pick(self.calib, blobs, lim=lim)
        self.assertIs(pick, self.near(blobs, 150, 60))
        self.assertFalse(self.near(blobs, 100, -26)["reachable"])

    def test_large_cone_x_offset_minus_8mm_only(self):
        px, py = mm_to_px(100, 20)
        base40 = self.pl.pixel_to_machine10(self.calib, px, py, size_mm=40)
        base20 = self.pl.pixel_to_machine10(self.calib, px, py, size_mm=20)
        # 仅 40mm 大圆锥 X 少走 8mm (-80)，Y 不变
        self.assertEqual(
            self.pl.pick_target_machine10(self.calib, px, py, {"shape_name": "cone", "size_mm": 40}),
            (base40[0] - 80, base40[1]),
        )
        # 20mm 小圆锥、40mm 正方体/圆柱/球均不受影响
        self.assertEqual(
            self.pl.pick_target_machine10(self.calib, px, py, {"shape_name": "cone", "size_mm": 20}),
            base20,
        )
        for sh in ("cube", "cylinder", "sphere"):
            self.assertEqual(
                self.pl.pick_target_machine10(self.calib, px, py, {"shape_name": sh, "size_mm": 40}),
                base40,
            )

    def test_rigid_object_after_push_is_picked_as_one(self):
        blobs = self.scene([("rect", 80, 120, 10, 30)])          # 侧放的长方体 40x20：看起来像两块并排
        self.assertTrue(self.pl.choose_pick(self.calib, blobs)[0] is None)
        moved = self.scene([("rect", 82, 122, 30, 50)])          # 推过去整体挪动，形状没变
        self.pl.annotate_clearance(self.calib, moved)
        self.assertTrue(self.pl.same_object(blobs[0], moved[0]))
        pick, _ = self.pl.choose_pick(self.calib, moved, rigid=[moved[0]["mm"]])
        self.assertIs(pick, moved[0])
        split = self.scene([("rect", 80, 100, 10, 30), ("rect", 104, 124, 40, 60)])
        self.pl.annotate_clearance(self.calib, split)
        self.assertFalse(self.pl.same_object(blobs[0], max(split, key=lambda b: b["area"])))

    def test_fallback_picks_elongated_crowded_and_cluster_ends(self):
        # 1) 斜视拉长的单个圆柱（长约 64、宽约 34，比例 > 1.7 但长度 <= 80）：直接抓中心
        elong = self.scene([("rect", 100, 134, 0, 64)])
        self.assertIsNone(self.pl.choose_pick(self.calib, elong)[0])
        fb, px, py, why = self.pl.choose_fallback_pick(self.calib, elong)
        self.assertIs(fb, elong[0])
        self.assertEqual(why, "elongated")
        self.assertAlmostEqual(px, elong[0]["cx"], delta=1.0)
        self.assertAlmostEqual(py, elong[0]["cy"], delta=1.0)

        # 2) 两块死贴连成一大片（100 x 40 mm，长 > 80）：挑一端去抓，抓空后改挑另一端
        merged = self.scene([("rect", 60, 160, 0, 40)])
        self.assertIsNone(self.pl.choose_pick(self.calib, merged)[0])
        fb1, px1, py1, why1 = self.pl.choose_fallback_pick(self.calib, merged)
        self.assertEqual(why1, "cluster_end")
        m1 = self.pl.pixel_to_machine10(self.calib, px1, py1)
        self.assertGreaterEqual(abs(m1[0] / 10.0 - merged[0]["mm"][0]), 15.0)
        fb2, px2, py2, why2 = self.pl.choose_fallback_pick(self.calib, merged, missed=[m1])
        self.assertEqual(why2, "cluster_end")
        m2 = self.pl.pixel_to_machine10(self.calib, px2, py2)
        self.assertGreater(abs(m2[0] - m1[0]) / 10.0, 30.0)

        # 3) 挨在一起但已拆开的块：挑挡得少的一块去抓（孤立块全阻塞时兜底也覆盖）
        crowded = self.scene([("ball", 70, 20, 14), ("ball", 98, 20, 14), ("ball", 126, 20, 14)])
        fb3, _, _, why3 = self.pl.choose_fallback_pick(self.calib, crowded)
        self.assertEqual(why3, "crowded")
        self.assertEqual(len(fb3["blocked_by"]), 1)

    def test_pick_attempts_widened_recovery(self):
        from pick_attempts import PickAttempts
        att = PickAttempts(radius_mm=15.0, limit=2, retry_radius_mm=35.0)
        b1 = {"m10": (860, 290), "shape_name": "cylinder", "color": "green", "size_mm": 20}
        other = {"m10": (1200, 300), "shape_name": "cube", "color": "blue", "size_mm": 40}
        att.update([b1, other])
        k1, _ = att.begin(b1)
        b1_bumped = {"m10": (760, 150), "shape_name": "cylinder", "color": "green", "size_mm": 20}
        other2 = {"m10": (1201, 300), "shape_name": "cube", "color": "blue", "size_mm": 40}
        att.update([b1_bumped, other2])
        self.assertEqual(b1_bumped["pick_id"], k1)
        att.begin(b1_bumped)
        b1_bumped2 = {"m10": (660, 10), "shape_name": "cylinder", "color": "green", "size_mm": 20}
        att.update([b1_bumped2, other2])
        self.assertEqual(b1_bumped2["pick_id"], k1)
        self.assertFalse(att.allowed(b1_bumped2))

    def test_noise_and_edge_slivers_are_ignored(self):
        noise = [
            {"cx": 200.0, "cy": 200.0, "area": 160, "bbox": (190, 190, 12, 12), "rgb": (90, 90, 90)},
            {"cx": 635.0, "cy": 30.0, "area": 400, "bbox": (625, 0, 15, 36), "rgb": (90, 90, 90)},
        ]
        for b in noise:
            b["m10"] = self.pl.pixel_to_machine10(self.calib, b["cx"], b["cy"])
        self.pl.annotate_clearance(self.calib, noise)
        # 构造极端小噪声（d_mm < 9）和贴画面最外缘的小杂点（d_mm < 16 且贴边）
        noise[0]["d_mm"] = 6.5
        noise[1]["d_mm"] = 13.5
        self.assertTrue(self.pl.is_noise_blob(noise[0]))
        self.assertTrue(self.pl.is_noise_blob(noise[1]))
        self.assertIsNone(self.pl.choose_fallback_pick(self.calib, noise)[0])

    def test_agnostic_nms_suppresses_overlapping_other_class(self):
        dets = [
            {"x": 100, "y": 100, "w": 80, "h": 80, "class_id": 6, "score": 0.90},   # cone
            {"x": 102, "y": 102, "w": 78, "h": 78, "class_id": 7, "score": 0.72},   # tetrahedron (overlap)
            {"x": 190, "y": 100, "w": 60, "h": 60, "class_id": 1, "score": 0.85},   # adjacent cube
        ]
        kept = self.pl.agnostic_nms(dets, 0.7)
        self.assertEqual([d["class_id"] for d in kept], [6, 1])

    def test_blobs_from_detections_mask_alias_trimmed_rgb_and_not_cluster(self):
        sw, sh, scale = 160, 120, 4
        srgb = bytearray([235, 235, 235] * (sw * sh))
        # 画一个水平拉长 20x10 小图像素（80x40 px -> 拉长单块）的红色区域：边缘偏暗，中心亮红，加一点白高光
        for yy in range(40, 50):
            for xx in range(50, 70):
                col = (40, 20, 20) if (yy in (40, 49) or xx in (50, 69)) else (210, 35, 35)
                if yy == 44 and xx == 60:
                    col = (255, 255, 255)
                srgb[3 * (yy * sw + xx):3 * (yy * sw + xx) + 3] = bytes(col)
        # 掩膜与框一致：全 255 掩膜
        mw, mh = 80, 40
        mask = bytes([255] * (mw * mh))
        labels = ["cylinder", "cube", "cuboid", "tri_prism", "pent_prism", "hex_prism", "cone", "tetrahedron", "sphere"]
        dets = [
            {"x": 200, "y": 160, "w": 80, "h": 40, "class_id": 0, "score": 0.96, "mask": mask, "mask_w": mw, "mask_h": mh},
            {"x": 202, "y": 162, "w": 78, "h": 38, "class_id": 7, "score": 0.70, "mask": mask, "mask_w": mw, "mask_h": mh},
        ]
        mi = {}
        blobs = self.pl.blobs_from_detections(
            dets, labels, bytes(srgb), sw, sh, scale=scale, mask_out=mi, shape_alias={"tetrahedron": "cone"}
        )
        self.assertEqual(len(blobs), 1)
        b = blobs[0]
        self.assertEqual(b["shape_name"], "cylinder")
        self.assertTrue(b["from_model"])
        self.assertEqual(self.pl.color_name(b["rgb"]), "red")
        self.assertGreater(b["rgb"][0], 180)                        # 过滤了暗边缘和白高光
        self.pl.annotate_clearance(self.calib, blobs)
        self.assertFalse(b["cluster"])                              # 模型已拆出单个实例，不再误判成 cluster
        self.assertTrue(b["isolated"])
        self.assertEqual(mi["w"], sw)
        # 再验证四面体别名映射
        blobs_t = self.pl.blobs_from_detections(
            [{"x": 200, "y": 160, "w": 40, "h": 40, "class_id": 7, "score": 0.88}],
            labels, bytes(srgb), sw, sh, scale=scale, shape_alias={"tetrahedron": "cone"}
        )
        self.assertEqual(blobs_t[0]["raw_shape"], "tetrahedron")
        self.assertEqual(blobs_t[0]["shape_name"], "cone")

    def test_choose_pick_and_fallback_respect_accept(self):
        blobs = self.scene([("ball", 70, 20, 14), ("ball", 150, 60, 12)])
        blobs[0]["shape_name"] = "cube"
        blobs[1]["shape_name"] = "cone"
        pick, skipped = self.pl.choose_pick(self.calib, blobs, accept=lambda b: b.get("shape_name") == "cone")
        self.assertIs(pick, blobs[1])
        self.assertEqual(skipped, 1)
        fb, _, _, _ = self.pl.choose_fallback_pick(self.calib, blobs, accept=lambda b: False)
        self.assertIsNone(fb)

    def test_tilted_cube_detection_and_two_stage_align_grip_plan(self):
        # 2 px/mm test calib (small image scale=4 -> 1 small px = 2 mm)
        sw, sh, scale = 160, 120, 4
        srgb = bytearray([230, 230, 230] * (sw * sh))

        def make_cube_blob(mx, my, side_mm, deg, shape="cube"):
            cx_s = mm_to_px(mx, my)[0] / scale
            cy_s = mm_to_px(mx, my)[1] / scale
            half_s = (side_mm / 2.0) * 2.0 / scale
            rad = math.radians(deg)
            ca, sa = math.cos(rad), math.sin(rad)
            pix = []
            for sy in range(max(0, int(cy_s - half_s * 2)), min(sh, int(cy_s + half_s * 2) + 1)):
                for sx in range(max(0, int(cx_s - half_s * 2)), min(sw, int(cx_s + half_s * 2) + 1)):
                    dx, dy = sx - cx_s, sy - cy_s
                    u = ca * dx + sa * dy
                    v = -sa * dx + ca * dy
                    if abs(u) <= half_s and abs(v) <= half_s:
                        pix.append(sy * sw + sx)
            b = self.pl._blob_from(pix, sw, scale, bytes(srgb))
            b["shape_name"] = shape
            b["from_model"] = True
            return b

        b_flat = make_cube_blob(80, 10, 40.0, 0.0, "cube")
        b_tilt = make_cube_blob(140, 10, 40.0, 45.0, "cube")
        b_small = make_cube_blob(80, 60, 20.0, 45.0, "cube")
        b_sphere = make_cube_blob(140, 60, 40.0, 45.0, "sphere")
        blobs = [b_flat, b_tilt, b_small, b_sphere]
        self.pl.annotate_clearance(self.calib, blobs)
        self.assertFalse(b_flat["tilted_cube"], (b_flat["finger_span_mm"], b_flat["span_ratio"]))
        self.assertTrue(b_tilt["tilted_cube"], (b_tilt["finger_span_mm"], b_tilt["span_ratio"]))
        self.assertFalse(b_small["tilted_cube"])
        self.assertFalse(b_sphere["tilted_cube"])

        grip_calib = {
            "fit": self.calib["fit"],
            "grip_by_size": {"40": {"open": 1760, "close": 1350}},
        }
        _, close_flat, info_flat = self.pl.pick_grip_us(grip_calib, b_flat, allow_tilt_relax=True)
        _, close_tilt_1, info_tilt_1 = self.pl.pick_grip_us(grip_calib, b_tilt, allow_tilt_relax=True)
        _, close_tilt_2, info_tilt_2 = self.pl.pick_grip_us(grip_calib, b_tilt, allow_tilt_relax=False)
        self.assertEqual(close_flat, 1350)
        self.assertFalse(info_flat["tilted_relax"])
        self.assertEqual(close_tilt_1, 1350)
        self.assertFalse(info_tilt_1["tilted_relax"])
        self.assertEqual(close_tilt_2, 1350)
        self.assertFalse(info_tilt_2["tilted_relax"])

    def test_large_cone_grip_close_limited_to_1250(self):
        grip_calib = {
            "fit": self.calib["fit"],
            "grip_by_size": {
                "40": {"open": 1760, "close": 1350},
                "20": {"open": 1450, "close": 1160},
            },
        }
        large_cone = {"cx": 300.0, "cy": 240.0, "d_mm": 40.0, "shape_name": "cone"}
        small_cone = {"cx": 300.0, "cy": 240.0, "d_mm": 22.0, "shape_name": "cone"}
        large_cyl = {"cx": 300.0, "cy": 240.0, "d_mm": 48.0, "shape_name": "cylinder"}

        g_open, g_close, info = self.pl.pick_grip_us(grip_calib, large_cone, allow_tilt_relax=True)
        self.assertEqual((g_open, g_close), (1760, 1250))
        self.assertTrue(info["cone_close"])
        self.assertFalse(info["tilted_relax"])

        _, g_close_retry, info_retry = self.pl.pick_grip_us(grip_calib, large_cone, allow_tilt_relax=False)
        self.assertEqual(g_close_retry, 1250)
        self.assertTrue(info_retry["cone_close"])

        g_open_s, g_close_s, info_s = self.pl.pick_grip_us(grip_calib, small_cone)
        self.assertEqual((g_open_s, g_close_s), (1450, 1160))
        self.assertFalse(info_s["cone_close"])

        g_open_c, g_close_c, info_c = self.pl.pick_grip_us(grip_calib, large_cyl)
        self.assertEqual((g_open_c, g_close_c), (1760, 1350))
        self.assertFalse(info_c["cone_close"])

        # 实机数据：侧躺 40mm 大圆锥面积等效直径约 31.6mm（<35mm）、沿两指跨度 38.3mm
        # 应判为 40mm（不再误判成 20mm 用 1160 夹底座），且首次按常规 40mm（1350）防堵转、重试才用 1250
        lying_cone = {"cx": 300.0, "cy": 240.0, "d_mm": 31.6, "finger_span_mm": 38.3, "shape_name": "cone"}
        g_open_l1, g_close_l1, info_l1 = self.pl.pick_grip_us(grip_calib, lying_cone, allow_tilt_relax=True)
        self.assertEqual(info_l1["size_mm"], 40)
        self.assertEqual((g_open_l1, g_close_l1), (1760, 1350))
        self.assertTrue(info_l1["lying_cone"])
        self.assertFalse(info_l1["cone_close"])

        _, g_close_l2, info_l2 = self.pl.pick_grip_us(grip_calib, lying_cone, allow_tilt_relax=False)
        self.assertEqual(g_close_l2, 1250)
        self.assertTrue(info_l2["cone_close"])

        # 直立 40mm 大圆锥（跨度 32.5mm < 36.5mm）：首次即用 1250
        stand_cone = {"cx": 300.0, "cy": 240.0, "d_mm": 35.8, "finger_span_mm": 32.5, "shape_name": "cone"}
        _, g_close_st, info_st = self.pl.pick_grip_us(grip_calib, stand_cone, allow_tilt_relax=True)
        self.assertEqual(g_close_st, 1250)
        self.assertTrue(info_st["cone_close"])
        self.assertFalse(info_st["lying_cone"])

    def test_prioritize_large_first_with_nearest_tiebreak(self):
        cal = dict(self.calib, drop_x10=0, drop_y10=0)
        blobs = self.scene([
            ("ball", 50, 0, 10),        # 20mm 小块（最近）
            ("ball", 110, 0, 20),       # 40mm 大块（中）
            ("ball", 142, 0, 10),       # 20mm 小块紧贴大块 X 侧
            ("ball", 150, 60, 20),      # 40mm 大块（远）
        ])
        for b in blobs:
            b["from_model"] = True
        p1, _ = self.pl.choose_pick(cal, blobs)
        self.assertIs(p1, self.near(blobs, 110, 0))
        self.assertEqual(p1["high_blocked"], [])
        rem = [b for b in blobs if b is not p1]
        p2, _ = self.pl.choose_pick(cal, rem)
        self.assertIs(p2, self.near(rem, 150, 60))
        rem2 = [b for b in rem if b is not p2]
        p3, _ = self.pl.choose_pick(cal, rem2)
        self.assertIs(p3, self.near(rem2, 50, 0))

    def test_target_removed_from_tray_handles_uncovered_hidden_block(self):
        # 抓走 40mm 绿色正方体后露出原本被挡住的蓝色小块，总数仍为 2->2，但 40mm 绿色正方体数量 1->0 且原位清空 -> 判成功
        green_cube = {"shape_name": "cube", "color": "green", "size_mm": 40, "mm": (107.0, -40.0)}
        red_ball = {"shape_name": "sphere", "color": "red", "size_mm": 40, "mm": (160.0, -50.0)}
        hidden_blue = {"shape_name": "cube", "color": "blue", "size_mm": 20, "mm": (110.0, -45.0)}
        before = [green_cube, red_ball]
        after_revealed = [red_ball, hidden_blue]
        self.assertTrue(self.pl.target_removed_from_tray(before, after_revealed, green_cube))

        # 实机 Bug1：抓走 40mm 白色(gray)大圆柱后，同时露出被遮挡的 20mm 同类白圆柱与 40mm 白圆锥（总数 2->3），仍应判成功
        big_w_cyl = {"shape_name": "cylinder", "color": "gray", "size_mm": 40, "mm": (160.1, 37.7)}
        small_w_cyl = {"shape_name": "cylinder", "color": "gray", "size_mm": 20, "mm": (52.3, 83.2)}
        big_w_cone = {"shape_name": "cone", "color": "white", "size_mm": 40, "mm": (178.8, 50.7)}
        self.assertTrue(self.pl.target_removed_from_tray(
            [big_w_cyl, red_ball], [red_ball, small_w_cyl, big_w_cone], big_w_cyl
        ))

        # 实机 Bug2：抓空 20mm 小蓝圆锥把它撞翻滚远，AI 改判成 20mm 小蓝球（总数 2->2），绝不能误判成功
        small_b_cone = {"shape_name": "cone", "color": "blue", "size_mm": 20, "mm": (182.9, -14.4)}
        flipped_b_sph = {"shape_name": "sphere", "color": "blue", "size_mm": 20, "mm": (136.7, -54.5)}
        self.assertFalse(self.pl.target_removed_from_tray(
            [small_b_cone, red_ball], [flipped_b_sph, red_ball], small_b_cone
        ))

        # 40mm 抓空撞翻改判同色不同形状（总数 2->2 且同色 40mm 仍为 1->1）也不得误判成功
        big_b_cone = {"shape_name": "cone", "color": "blue", "size_mm": 40, "mm": (120.0, 20.0)}
        big_b_sph = {"shape_name": "sphere", "color": "blue", "size_mm": 40, "mm": (100.0, -20.0)}
        self.assertFalse(self.pl.target_removed_from_tray(
            [big_b_cone, red_ball], [big_b_sph, red_ball], big_b_cone
        ))

        # 真正抓空只是把绿色正方体撞偏 15mm -> 同类数仍为 1->1，判 False
        after_bumped = [{"shape_name": "cube", "color": "green", "size_mm": 40, "mm": (118.0, -30.0)}, red_ball]
        self.assertFalse(self.pl.target_removed_from_tray(before, after_bumped, green_cube))

        # 真正抓空且滚远 90mm -> 同类数仍为 1->1，判 False
        after_rolled = [{"shape_name": "cube", "color": "green", "size_mm": 40, "mm": (20.0, -40.0)}, red_ball]
        self.assertFalse(self.pl.target_removed_from_tray(before, after_rolled, green_cube))

        # 实机 Bug3：20mm 蓝圆柱确实抓走，但另一个无关白圆锥闪烁重现导致总数 2->2 -> 蓝20数量 1->0 且原位清空，应判成功
        blue_cyl = {"shape_name": "cylinder", "color": "blue", "size_mm": 20, "mm": (120.8, -10.8), "pick_id": 4}
        flicker_white = {"shape_name": "cone", "color": "white", "size_mm": 40, "mm": (129.0, -56.0), "pick_id": 3}
        self.assertTrue(self.pl.pick_succeeded([blue_cyl, red_ball], [flicker_white, red_ball], blue_cyl))

        # 实机 Bug4：20mm 绿圆锥没抓起来还留在原地 8mm 内，但无关白圆锥闪烁消失导致总数 3->2 -> 目标仍在原位，必判失败
        green_cone_before = {"shape_name": "cone", "color": "green", "size_mm": 20, "mm": (160.8, -10.1), "pick_id": 6}
        green_cone_after = {"shape_name": "cone", "color": "green", "size_mm": 20, "mm": (158.4, -2.5), "pick_id": 6}
        self.assertFalse(self.pl.pick_succeeded(
            [green_cone_before, flicker_white, red_ball], [green_cone_after, red_ball], green_cone_before
        ))

        # 绿圆锥抓空且滚远 60mm（不在原位），同时无关白圆锥闪烁消失导致总数 3->2 -> 同色(绿)数量仍为 1->1，仍判失败
        green_cone_far = {"shape_name": "cone", "color": "green", "size_mm": 20, "mm": (100.0, -30.0), "pick_id": 99}
        self.assertFalse(self.pl.pick_succeeded(
            [green_cone_before, flicker_white, red_ball], [green_cone_far, red_ball], green_cone_before
        ))

        # 绿圆锥抓空留在原地，但远处另一块同色绿块闪烁消失导致绿数 2->1 -> 目标仍在原位，必判失败
        other_green = {"shape_name": "cylinder", "color": "green", "size_mm": 40, "mm": (40.0, 60.0), "pick_id": 10}
        self.assertFalse(self.pl.pick_succeeded(
            [green_cone_before, other_green], [green_cone_after], green_cone_before
        ))

        # 40mm 大白圆柱抓走后正好露出被挡住的 20mm 小白圆柱（白总数 1->1），40mm 白色数量 1->0 -> 判成功
        self.assertTrue(self.pl.pick_succeeded([big_w_cyl, red_ball], [small_w_cyl, red_ball], big_w_cyl))

        # 40mm 大白圆柱抓走后同时露出 20mm 小白圆柱与 40mm 白圆锥（总数 2->3）-> 判成功
        self.assertTrue(self.pl.pick_succeeded(
            [big_w_cyl, red_ball], [small_w_cyl, big_w_cone, red_ball], big_w_cyl
        ))

    def test_filter_blobs_in_tray_keeps_ymax_edge_within_user_limits(self):
        cal = dict(self.calib)
        cal["points"] = [{"machine_x10": x * 10, "machine_y10": y * 10}
                         for x, y in ((60, -50), (170, -50), (60, 60), (170, 60))]
        cal["user_limits"] = [0, 1860, -560, 840]
        # 贴在 Y 最大边缘 (y = 93 mm，在 84 + 14 = 98 mm 可抓范围内，但大于 60 + 28 = 88 mm) 应保留
        edge_cone = {"cx": 0.0, "cy": 0.0, "mm": (110.0, 93.0)}
        # 真正托盘外远背景 (y = 125 mm) 与投料口 (x = 0, y = 0) 仍过滤掉
        far_bg = {"cx": 0.0, "cy": 0.0, "mm": (110.0, 125.0)}
        drop_hole = {"cx": 0.0, "cy": 0.0, "mm": (0.0, 0.0)}
        kept = self.pl.filter_blobs_in_tray(cal, [edge_cone, far_bg, drop_hole])
        self.assertEqual(kept, [edge_cone])

    def test_merge_frame_detections_stops_flicker_and_votes_shape(self):
        # 远端小块在第 2 帧闪烁漏检，第 1/3 帧检出为圆柱 -> 融合后稳定保留，且按总置信度投票选圆柱(0)而非单帧球(8)
        f1 = [
            {"x": 100, "y": 100, "w": 40, "h": 40, "class_id": 0, "score": 0.60},
            {"x": 300, "y": 200, "w": 36, "h": 36, "class_id": 6, "score": 0.90},
            {"x": 500, "y": 300, "w": 30, "h": 30, "class_id": 1, "score": 0.46},  # 单帧低置信噪点(<0.48)应过滤
        ]
        f2 = [
            {"x": 102, "y": 101, "w": 40, "h": 40, "class_id": 8, "score": 0.65},  # 单帧误判成球
            {"x": 301, "y": 199, "w": 36, "h": 36, "class_id": 6, "score": 0.88},
        ]
        f3 = [
            {"x": 99, "y": 100, "w": 40, "h": 40, "class_id": 0, "score": 0.58},
            {"x": 300, "y": 200, "w": 36, "h": 36, "class_id": 6, "score": 0.91},
        ]
        merged = self.pl.merge_frame_detections([f1, f2, f3], conf_th=0.45, iou_th=0.70)
        self.assertEqual(len(merged), 2)
        cids = sorted(d["class_id"] for d in merged)
        self.assertEqual(cids, [0, 6])

        # 仅 1 帧检出但达到 0.500 量化档(>=0.48)的远端小块也保留，避免漏检
        f_flicker_only = [[{"x": 320, "y": 120, "w": 36, "h": 36, "class_id": 0, "score": 0.50}], [], []]
        merged2 = self.pl.merge_frame_detections(f_flicker_only, conf_th=0.45, iou_th=0.70)
        self.assertEqual(len(merged2), 1)
        self.assertEqual(merged2[0]["class_id"], 0)


class World:
    def __init__(self):
        self.x10, self.y10 = 0, 0
        self.sv = [0, 1500, 1900]
        self.sent, self.rx = [], b""
        self.blocks = []          # dicts: mx, my (mm), px, py, r, rgb
        self.held = None
        self.dropped = []
        self.slot = 0
        self.exit = False
        self.safe = 1600
        self.lim = (0, 1930, -500, 900)
        self.zq = "ZQ,1"          # 新固件已对零；"ZQ,0" 未对零；None = 旧固件（ZQ 回 ERR）
        self.push_moves = 0

    def handle(self, line):
        self.sent.append(line)
        r = "ERR"
        if line in ("EN", "MD", "AT", "LM1", "?"):
            r = "READY" if line == "?" else "OK"
        elif line == "TMODE,2" and self.zq is not None:
            self.slot = 0
            r = "OK"
        elif (line.startswith("TP,") or line.startswith("TB,")) and self.zq is not None:
            r = "OK"
        elif line.startswith("SL,"):
            self.lim = tuple(int(v) for v in line[3:].split(","))
            r = "OK"
        elif line == "ZQ" and self.zq:
            r = self.zq
        elif line == "PS":
            r = "POS,%d,%d,%d" % (self.x10, self.y10, self.slot)
        elif line == "SQ":
            r = "SV,%d,%d,%d" % tuple(self.sv)
        elif line.startswith("SP"):
            ch, us = (int(v) for v in line[2:].split(","))
            self.sv[ch - 1] = us
            self.servo_event(ch, us)
            r = "OK"
        elif line.startswith("GX,"):
            x, y = (int(v) for v in line[3:].split(","))
            xlo, xhi, ylo, yhi = self.lim
            if xlo <= x <= xhi and ylo <= y <= yhi:
                if self.sv[1] < self.safe:      # 只允许合拢夹爪在低处推
                    assert self.sv[2] <= 1400 and self.held is None, "XY move while lowered: %s" % line
                    self.push_moves += 1
                    self.push_to(x / 10.0, y / 10.0)
                self.x10, self.y10 = x, y
                r = "DONE"
        elif line.startswith("TS"):
            self.slot = int(line[2:])
            r = "DONE"
        self.rx += (r + "\n").encode()

    def push_to(self, x, y, pusher_r=10.0):
        """推头（合拢夹爪，半径 10 mm）走到 (x, y)，碰到的块被顶开到刚好贴着推头。"""
        for b in self.blocks:
            rb = b["r"] / 2.0                       # 假世界约 2 px/mm
            dx, dy = b["mx"] - x, b["my"] - y
            d = math.hypot(dx, dy)
            if 0 < d < pusher_r + rb:
                k = (pusher_r + rb) / d
                b["mx"], b["my"] = x + dx * k, y + dy * k
                b["px"], b["py"] = mm_to_px(b["mx"], b["my"])

    def servo_event(self, ch, us):
        if ch == 3 and us <= 1400 and self.sv[1] < self.safe and self.held is None:
            for b in self.blocks:
                if abs(b["mx"] * 10 - self.x10) <= 95 and abs(b["my"] * 10 - self.y10) <= 60:
                    self.held = b
                    self.blocks.remove(b)
                    break
        if ch == 3 and us >= 1800 and self.held is not None:
            self.dropped.append((self.held, (self.x10, self.y10), self.slot))
            self.held = None


class FakeImage:
    def __init__(self, world, w=W, h=H, blocks=None):
        self.world, self.w, self.h = world, w, h
        self.blocks = list(world.blocks) if blocks is None else blocks

    def width(self):
        return self.w

    def height(self):
        return self.h

    def resize(self, w, h):
        return FakeImage(self.world, w, h, self.blocks)

    def to_bytes(self):
        return render(self.blocks, self.w, self.h)

    def save(self, path):
        Path(path).write_text(json.dumps(self.blocks))

    def __getattr__(self, name):
        if name.startswith("draw_"):
            return lambda *a, **k: None
        raise AttributeError(name)


class Clock:
    t = 0


def install_fake_maix(world, script):
    maix = types.ModuleType("maix")

    class Touch:
        def __init__(self):
            self.queue = []

        def read(self):
            if not self.queue:
                while script and callable(script[0]):
                    script.pop(0)()
                if not script:
                    world.exit = True
                    return (0, 0, False)
                x, y = script.pop(0)
                self.queue = [(x, y, True), (x, y, False)]
            return self.queue.pop(0)

    class Uart:
        def __init__(self, dev, baud):
            pass

        def write(self, data):
            for line in data.decode().split("\n"):
                if line:
                    world.handle(line)

        def read(self, n):
            d, world.rx = world.rx[:n], world.rx[n:]
            return d

    def sleep_ms(ms):
        Clock.t += ms
        _time.sleep(0.0002)

    def load(path):
        return FakeImage(world, blocks=json.loads(Path(path).read_text()))

    world.shows = 0

    def show(_img):
        world.shows += 1

    maix.app = types.SimpleNamespace(need_exit=lambda: world.exit)
    maix.display = types.SimpleNamespace(Display=lambda: types.SimpleNamespace(
        width=lambda: W, height=lambda: H, show=show))
    maix.touchscreen = types.SimpleNamespace(TouchScreen=Touch)
    maix.camera = types.SimpleNamespace(Camera=lambda w, h: types.SimpleNamespace(read=lambda: FakeImage(world)))
    maix.uart = types.SimpleNamespace(UART=Uart)
    maix.pinmap = types.SimpleNamespace(set_pin_function=lambda *a: None)
    maix.time = types.SimpleNamespace(ticks_ms=lambda: Clock.t, sleep_ms=sleep_ms)
    colors = {n: n for n in ("COLOR_BLACK", "COLOR_WHITE", "COLOR_GRAY", "COLOR_GREEN",
                             "COLOR_RED", "COLOR_YELLOW", "COLOR_BLUE")}
    maix.image = types.SimpleNamespace(load=load, **colors)
    sys.modules["maix"] = maix


def strip(i, n=5):
    g = 6
    w = (W - g * (n + 1)) // n
    return (g + i * (w + g) + w // 2, H - 50 + 22)


class AppSmokeTest(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.world = World()
        sys.path.insert(0, str(APP_DIR))
        for m in ("main", "pick_logic", "calib_math", "stm32_link", "bin_logic", "display_map", "tjc_screen"):
            sys.modules.pop(m, None)
        cm = importlib.import_module("calib_math")
        mm = [(x, y) for y in (-40, 20, 80) for x in (20, 95, 170)]
        px = [mm_to_px(x, y) for x, y in mm]
        calib = {"points": [{"machine_x10": x * 10, "machine_y10": y * 10} for x, y in mm],
                 "park_x10": 1900, "park_y10": 850, "drop_x10": -120, "drop_y10": 300,
                 "lift_safe_us": 1600, "lift_pick_us": 1350, "fit": cm.summarise(px, mm)}
        self.calib_path = Path(self.tmp.name) / "machine_calib.json"
        self.calib_path.write_text(json.dumps(calib))

    def tearDown(self):
        sys.path.remove(str(APP_DIR))
        sys.modules.pop("maix", None)
        self.tmp.cleanup()

    def add_block(self, mx, my, r, rgb):
        px, py = mm_to_px(mx, my)
        self.world.blocks.append({"mx": mx, "my": my, "px": px, "py": py, "r": r, "rgb": rgb})

    def run_app(self, script, push=False, auto_start=False):
        install_fake_maix(self.world, script)
        app = importlib.import_module("main")
        app.AUTO_START = auto_start
        app.PUSH_ENABLED = push
        app.CALIB_PATH = str(self.calib_path)
        app.OUT_DIR = self.tmp.name
        app.BG_PATH = self.tmp.name + "/bg.jpg"
        app.PICKS_LOG = self.tmp.name + "/picks.jsonl"
        app.LOG = self.tmp.name + "/log.txt"
        app.ABORT_POLL = False      # the fake touch script only feeds the main loop
        app.main()
        return app

    def test_uses_grip_open_width_saved_by_web_calib(self):
        c = json.loads(self.calib_path.read_text())
        c["grip_open_us"] = 2000
        self.calib_path.write_text(json.dumps(c))
        script = [strip(0), lambda: self.add_block(120, 30, 24, (210, 40, 40)), strip(3)]
        self.run_app(script)
        self.assertIn("SP3,2000", self.world.sent)
        self.assertNotIn("SP3,1900", self.world.sent)
        self.assertEqual(len(self.world.dropped), 1)

    def test_push_is_off_by_default_and_blocked_blocks_are_picked_by_fallback(self):
        w = self.world
        script = [strip(0),
                  lambda: (self.add_block(80, 20, 24, (210, 40, 40)),
                           self.add_block(104, 20, 24, (40, 80, 200))),
                  strip(3)]                                               # AUTO
        app = self.run_app(script)
        log = Path(app.LOG).read_text(encoding="utf-8")
        self.assertFalse(app.PUSH_ENABLED)
        self.assertEqual(w.push_moves, 0, log[-2000:])
        self.assertEqual(w.blocks, [], log[-2000:])
        self.assertEqual(len(w.dropped), 2)
        self.assertIn("AUTO done: 2 picked, 0 missed, 0 pushes", log)

    def test_auto_pushes_touching_blocks_apart_then_picks_them(self):
        w = self.world
        script = [strip(0),
                  lambda: (self.add_block(80, 20, 24, (210, 40, 40)),
                           self.add_block(104, 20, 24, (40, 80, 200))),
                  strip(3)]                                               # AUTO
        app = self.run_app(script, push=True)
        log = Path(app.LOG).read_text(encoding="utf-8")
        self.assertEqual(w.blocks, [], log[-2000:])
        self.assertEqual(len(w.dropped), 2)
        self.assertIn("AUTO done: 2 picked, 0 missed", log)

    def test_tap_pick_then_auto_clears_tray(self):
        w = self.world
        script = [strip(0),                                         # BG on the empty tray
                  lambda: (self.add_block(60, 10, 30, (210, 40, 40)),
                           self.add_block(140, 60, 18, (40, 80, 200)),
                           self.add_block(100, -20, 12, (230, 220, 40))),
                  strip(1)]                                         # SCAN
        px, py = mm_to_px(60, 10)
        script += [(int(px) + 9, int(py) - 7)]                      # tap near the red block
        script += [strip(4), strip(4), strip(4)]                    # SLOT -> 2
        script += [strip(3)]                                        # AUTO
        app = self.run_app(script)
        log = Path(app.LOG).read_text(encoding="utf-8")
        self.assertEqual(w.blocks, [], log[-2000:])
        self.assertEqual(len(w.dropped), 3)
        first, rest = w.dropped[0], w.dropped[1:]
        self.assertEqual(first[0]["rgb"], (210, 40, 40))
        self.assertEqual(first[1], (-120, 300))                     # dropped over the hole
        self.assertTrue(all(d[2] == 2 for d in rest))               # AUTO used SLOT 2
        self.assertIn("SL,-170,1950,-500,900", w.sent)              # widened for the drop hole
        self.assertEqual(w.sent[-3:], ["SL,0,1930,-500,900", "LM1", "AT"])  # restored on exit；AT 防止断联刹车
        picks = [json.loads(l) for l in Path(app.PICKS_LOG).read_text().splitlines()]
        self.assertEqual(len(picks), 3)
        self.assertTrue(all(p["removed"] for p in picks), picks)
        self.assertIn("AUTO done: 2 picked, 0 missed", log)
        for p in picks:   # target within 1.5 mm of the block centre
            b = [d[0] for d in w.dropped if abs(d[0]["mx"] * 10 - p["machine_x10"]) < 15
                 and abs(d[0]["my"] * 10 - p["machine_y10"]) < 15]
            self.assertEqual(len(b), 1, p)

    def test_not_zeroed_never_moves(self):
        self.world.zq = "ZQ,0"
        app = self.run_app([strip(0), strip(3), (300, 200)])
        self.assertFalse([s for s in self.world.sent if s.startswith("GX")])
        self.assertIn("NOT ZEROED", Path(app.LOG).read_text(encoding="utf-8"))

    def test_old_firmware_waits_for_zero_confirm_tap(self):
        self.world.zq = None
        sent_at_tap = []
        app = self.run_app([lambda: sent_at_tap.append(list(self.world.sent)), (300, 200)])
        self.assertFalse([s for s in sent_at_tap[0] if s.startswith("GX")])   # 点屏幕之前不走坐标
        self.assertIn("GX,1900,850", self.world.sent)                         # 确认后才回停靠点
        self.assertIn("old STM32 firmware", Path(app.LOG).read_text(encoding="utf-8"))

    def test_stale_calib_with_no_lift_gap_is_rejected(self):
        d = json.loads(self.calib_path.read_text())
        d.update(lift_safe_us=1300, lift_pick_us=1300, drop_x10=1900, drop_y10=850)   # 11-29 早上那份的毛病
        self.calib_path.write_text(json.dumps(d))
        app = self.run_app([strip(0), strip(3)])
        self.assertFalse([s for s in self.world.sent if s.startswith(("GX", "SP2", "SP3"))])
        log = Path(app.LOG).read_text(encoding="utf-8")
        self.assertIn("SAFE must be", log)
        self.assertIn("DROP equals PARK", log)

    def test_missing_calib_disables_buttons(self):
        self.calib_path.write_text(json.dumps({"points": []}))
        app = self.run_app([strip(0), strip(3)])
        self.assertFalse([s for s in self.world.sent if s.startswith(("GX", "SP2", "SP3"))])
        self.assertIn("calib missing", Path(app.LOG).read_text(encoding="utf-8"))

    def test_app_ai_mode_picks_without_bg_and_auto_bins(self):
        w = self.world
        mud = Path(self.tmp.name) / "shape_seg.mud"
        mud.write_text("dummy")

        class FakeMask:
            def __init__(self, mw, mh):
                self._w, self._h = mw, mh

            def width(self):
                return self._w

            def height(self):
                return self._h

            def to_bytes(self):
                return bytes([255] * (self._w * self._h))

        class FakeYOLO11:
            def __init__(self, model, dual_buff=False):
                self.labels = ["cylinder", "cube", "cuboid", "tri_prism", "pent_prism",
                               "hex_prism", "cone", "tetrahedron", "sphere"]

            def detect(self, img, conf_th=0.25, iou_th=0.7):
                out = []
                for idx, blk in enumerate(img.blocks):
                    cid = 0 if blk["rgb"][0] > 150 else 7   # 红=cylinder, 绿=tetrahedron(按cone)
                    bw = max(24, int(blk["r"] * 2))
                    bx = max(0, int(blk["px"] - bw / 2))
                    by = max(0, int(blk["py"] - bw / 2))
                    out.append(types.SimpleNamespace(
                        x=bx, y=by, w=bw, h=bw, class_id=cid, score=0.92 - 0.02 * idx,
                        seg_mask=FakeMask(bw, bw),
                    ))
                return out

        script = [
            lambda: (self.add_block(80, 20, 24, (210, 40, 40)),
                     self.add_block(104, 20, 24, (40, 190, 60))),
            strip(4), strip(4), strip(4), strip(4), strip(4), strip(4), strip(4), strip(4),   # SLOT: auto -> - -> 0..5 -> auto
            strip(3),                                                               # 不拍 BG，直接点 AUTO
        ]
        install_fake_maix(w, script)
        sys.modules["maix"].nn = types.SimpleNamespace(YOLO11=FakeYOLO11)
        app = importlib.import_module("main")
        app.AUTO_START = False
        app.PUSH_ENABLED = False
        app.MODEL_PATH = str(mud)
        app.CALIB_PATH = str(self.calib_path)
        app.OUT_DIR = self.tmp.name
        app.BG_PATH = self.tmp.name + "/bg.jpg"
        app.PICKS_LOG = self.tmp.name + "/picks.jsonl"
        app.LOG = self.tmp.name + "/log.txt"
        app.ABORT_POLL = False
        app.main()
        log = Path(app.LOG).read_text(encoding="utf-8")
        self.assertEqual(w.blocks, [], log[-2000:])
        self.assertEqual(len(w.dropped), 2)
        slots = [d[2] for d in w.dropped]
        self.assertEqual(sorted(slots), [0, 1])
        self.assertIn("TMODE,2", w.sent)
        recs = [json.loads(l) for l in Path(app.PICKS_LOG).read_text().splitlines()]
        self.assertEqual(len(recs), 2)
        self.assertTrue(all(r["mode"] == "ai" for r in recs))
        self.assertEqual({r["shape"] for r in recs}, {"cylinder", "cone"})
        self.assertEqual({r["raw_shape"] for r in recs}, {"cylinder", "tetrahedron"})
        self.assertEqual({r["bin"] for r in recs}, {1, 2})

    def test_display_refreshes_continuously_and_skips_double_settle_in_auto(self):
        w = self.world
        shows_before_auto = []
        script = [strip(0),
                  lambda: (self.add_block(60, 10, 24, (210, 40, 40)),
                           self.add_block(130, 50, 24, (40, 80, 200)),
                           shows_before_auto.append(w.shows)),
                  strip(3)]
        app = self.run_app(script)
        log = Path(app.LOG).read_text(encoding="utf-8")
        self.assertEqual(w.blocks, [], log[-2000:])
        self.assertEqual(len(w.dropped), 2)
        self.assertGreaterEqual(w.shows - shows_before_auto[0], 10)
        settled_count = sum(1 for line in log.splitlines() if " settled " in line)
        self.assertEqual(settled_count, 3, log[-2000:])

    def _run_ai_with_screen(self, open_uart_fn):
        w = self.world
        mud = Path(self.tmp.name) / "shape_seg.mud"
        mud.write_text("dummy")

        class FakeMask:
            def __init__(self, mw, mh):
                self._w, self._h = mw, mh

            def width(self):
                return self._w

            def height(self):
                return self._h

            def to_bytes(self):
                return bytes([255] * (self._w * self._h))

        class FakeYOLO11:
            def __init__(self, model, dual_buff=False):
                self.labels = ["cylinder", "cube", "cuboid", "tri_prism", "pent_prism",
                               "hex_prism", "cone", "tetrahedron", "sphere"]

            def detect(self, img, conf_th=0.25, iou_th=0.7):
                out = []
                for idx, blk in enumerate(img.blocks):
                    cid = 0 if blk["rgb"][0] > 150 else 7
                    bw = max(24, int(blk["r"] * 2))
                    bx = max(0, int(blk["px"] - bw / 2))
                    by = max(0, int(blk["py"] - bw / 2))
                    out.append(types.SimpleNamespace(
                        x=bx, y=by, w=bw, h=bw, class_id=cid, score=0.92 - 0.02 * idx,
                        seg_mask=FakeMask(bw, bw),
                    ))
                return out

        script = [
            lambda: (self.add_block(80, 20, 24, (210, 40, 40)),
                     self.add_block(104, 20, 24, (40, 190, 60))),
            strip(4), strip(4), strip(4), strip(4), strip(4), strip(4), strip(4), strip(4),
            strip(3),
        ]
        install_fake_maix(w, script)
        sys.modules["maix"].nn = types.SimpleNamespace(YOLO11=FakeYOLO11)
        app = importlib.import_module("main")
        app.AUTO_START = False
        app.PUSH_ENABLED = False
        app.MODEL_PATH = str(mud)
        app.CALIB_PATH = str(self.calib_path)
        app.OUT_DIR = self.tmp.name
        app.BG_PATH = self.tmp.name + "/bg.jpg"
        app.PICKS_LOG = self.tmp.name + "/picks.jsonl"
        app.LOG = self.tmp.name + "/log.txt"
        app.ABORT_POLL = False
        app.open_maix_uart = open_uart_fn
        app.main()
        return app, Path(app.LOG).read_text(encoding="utf-8")

    def test_ai_auto_updates_grid_screen_before_next_pick(self):
        w = self.world
        events = []
        raw_sent = []

        class FakeScreenUart:
            def write(self, data):
                raw_sent.append(data)
                if data.startswith(b"pic 0,0,17"):
                    events.append(("bg", len(w.dropped)))
                elif data.startswith(b"pic "):
                    events.append(("row", len(w.dropped), data))

            def read(self, n):
                return b""

        _, log = self._run_ai_with_screen(lambda: FakeScreenUart())
        self.assertEqual(w.blocks, [], log[-2000:])
        self.assertEqual(len(w.dropped), 2)
        bgs = [e for e in events if e[0] == "bg"]
        rows = [e for e in events if e[0] == "row"]
        self.assertGreaterEqual(len(bgs), 2)
        # 第 1 次投放后立即画左上格(1号)，第 2 次投放后重绘左上格(1号) + 右上格(2号)
        self.assertEqual(sorted({r[1] for r in rows}), [1, 2], events)
        self.assertTrue(any(r[1] == 2 and r[2].startswith(b"pic 110,37,") for r in rows), events)
        self.assertTrue(any(r[1] == 2 and r[2].startswith(b"pic 349,37,") for r in rows), events)
        joined = b"".join(raw_sent)
        self.assertIn('"红色"'.encode("gbk"), joined)
        self.assertIn('"圆柱体"'.encode("gbk"), joined)
        self.assertIn('"绿色"'.encode("gbk"), joined)
        self.assertIn('"圆锥"'.encode("gbk"), joined)
        self.assertIn("分拣结束（共 2 件）".encode("gbk"), joined)

    def test_screen_init_error_does_not_block_picking(self):
        def boom():
            raise RuntimeError("no screen")

        _, log = self._run_ai_with_screen(boom)
        self.assertEqual(len(self.world.dropped), 2)
        self.assertIn("screen init skip", log)

    def test_auto_skips_wobbling_block_picks_still_first_then_returns(self):
        w = self.world
        wobble = {"left": 0, "slipped": False, "blk": None}
        orig_servo = w.servo_event

        def slipping_servo(ch, us):
            orig_servo(ch, us)
            # 第一次夹起较近的红色块时模拟中途滑落回托盘，并持续晃动
            if not wobble["slipped"] and w.held is not None:
                wobble["slipped"] = True
                blk = w.held
                w.held = None
                w.blocks.append(blk)
                wobble["blk"] = blk
                wobble["left"] = 40

        w.servo_event = slipping_servo
        orig_render = render

        def wobbling_render(blocks, width=W, height=H):
            if wobble["left"] > 0 and wobble["blk"] in w.blocks:
                wobble["left"] -= 1
                dx = 12 if (wobble["left"] % 2 == 0) else -12
                blk = wobble["blk"]
                blk["px"], blk["py"] = mm_to_px(blk["mx"] + dx / 2.0, blk["my"])
                if wobble["left"] == 0:
                    blk["px"], blk["py"] = mm_to_px(blk["mx"], blk["my"])
            return orig_render(blocks, width, height)

        script = [
            strip(0),
            lambda: (self.add_block(60, 10, 24, (210, 40, 40)),     # 离投放口更近（先被抓，随后掉落晃动）
                     self.add_block(130, 50, 24, (40, 80, 200))),   # 静止的蓝色块
            strip(3),
        ]
        install_fake_maix(w, script)
        app = importlib.import_module("main")
        app.AUTO_START = False
        app.PUSH_ENABLED = False
        app.CALIB_PATH = str(self.calib_path)
        app.OUT_DIR = self.tmp.name
        app.BG_PATH = self.tmp.name + "/bg.jpg"
        app.PICKS_LOG = self.tmp.name + "/picks.jsonl"
        app.LOG = self.tmp.name + "/log.txt"
        app.ABORT_POLL = False
        app.QUICK_SETTLE_MS = 500
        app.SETTLE_TIMEOUT_MS = 1200
        app.SETTLE_RELAX_AFTER_MS = 800
        old_fn = globals()["render"]
        globals()["render"] = wobbling_render
        try:
            app.main()
        finally:
            globals()["render"] = old_fn
        log = Path(app.LOG).read_text(encoding="utf-8")
        self.assertIn("retry deferred: target moving, pick still block first", log)
        self.assertEqual(w.blocks, [], log[-2000:])
        self.assertEqual(len(w.dropped), 2, log[-2000:])
        # 蓝色静止块应先于晃动的红色块被抓走，之后再回来把停稳的红色块抓走
        self.assertEqual([d[0]["rgb"] for d in w.dropped], [(40, 80, 200), (210, 40, 40)], log[-2000:])

    def test_auto_waits_when_only_wobbling_block_left(self):
        w = self.world
        wobble = {"left": 0, "slipped": False, "blk": None}
        orig_servo = w.servo_event

        def slipping_servo(ch, us):
            orig_servo(ch, us)
            if not wobble["slipped"] and w.held is not None:
                wobble["slipped"] = True
                blk = w.held
                w.held = None
                w.blocks.append(blk)
                wobble["blk"] = blk
                wobble["left"] = 28

        w.servo_event = slipping_servo
        orig_render = render

        def wobbling_render(blocks, width=W, height=H):
            if wobble["left"] > 0 and wobble["blk"] in w.blocks:
                wobble["left"] -= 1
                dx = 12 if (wobble["left"] % 2 == 0) else -12
                blk = wobble["blk"]
                blk["px"], blk["py"] = mm_to_px(blk["mx"] + dx / 2.0, blk["my"])
                if wobble["left"] == 0:
                    blk["px"], blk["py"] = mm_to_px(blk["mx"], blk["my"])
            return orig_render(blocks, width, height)

        script = [
            strip(0),
            lambda: self.add_block(60, 10, 24, (210, 40, 40)),
            strip(3),
        ]
        install_fake_maix(w, script)
        app = importlib.import_module("main")
        app.AUTO_START = False
        app.PUSH_ENABLED = False
        app.CALIB_PATH = str(self.calib_path)
        app.OUT_DIR = self.tmp.name
        app.BG_PATH = self.tmp.name + "/bg.jpg"
        app.PICKS_LOG = self.tmp.name + "/picks.jsonl"
        app.LOG = self.tmp.name + "/log.txt"
        app.ABORT_POLL = False
        app.QUICK_SETTLE_MS = 400
        app.SETTLE_TIMEOUT_MS = 1500
        app.SETTLE_RELAX_AFTER_MS = 1000
        old_fn = globals()["render"]
        globals()["render"] = wobbling_render
        try:
            app.main()
        finally:
            globals()["render"] = old_fn
        log = Path(app.LOG).read_text(encoding="utf-8")
        self.assertIn("only moving obj - waiting settle...", log)
        self.assertEqual(w.blocks, [], log[-2000:])
        self.assertEqual(len(w.dropped), 1, log[-2000:])

    def test_grasp_goes_directly_to_drop_without_park_check(self):
        # 回退“抓起后先回停靠点再识别”：夹起后直接转盘并去投放孔松开，不绕道停靠点
        w = self.world
        w.grip_close_threshold = 1360
        mud = Path(self.tmp.name) / "shape_seg.mud"
        mud.write_text("dummy")

        class FakeMask:
            def __init__(self, mw, mh):
                self._w, self._h = mw, mh

            def width(self):
                return self._w

            def height(self):
                return self._h

            def to_bytes(self):
                return bytes([255] * (self._w * self._h))

        class FakeYOLO11:
            def __init__(self, model, dual_buff=False):
                self.labels = ["cylinder", "cube", "cuboid", "tri_prism", "pent_prism",
                               "hex_prism", "cone", "tetrahedron", "sphere"]

            def detect(self, img, conf_th=0.5, iou_th=0.7):
                out = []
                for idx, blk in enumerate(img.blocks):
                    bw = max(24, int(blk["r"] * 2))
                    bx = max(0, int(blk["px"] - bw / 2))
                    by = max(0, int(blk["py"] - bw / 2))
                    out.append(types.SimpleNamespace(
                        x=bx, y=by, w=bw, h=bw, class_id=0, score=0.95 - 0.01 * idx,
                        seg_mask=FakeMask(bw, bw),
                    ))
                return out

        script = [
            lambda: self.add_block(80, 10, 24, (210, 40, 40)),
            strip(4), strip(4), strip(4), strip(4), strip(4), strip(4),
            strip(3),
        ]
        install_fake_maix(w, script)
        sys.modules["maix"].nn = types.SimpleNamespace(YOLO11=FakeYOLO11)
        app = importlib.import_module("main")
        app.AUTO_START = False
        app.PUSH_ENABLED = False
        app.MODEL_PATH = str(mud)
        app.CALIB_PATH = str(self.calib_path)
        app.OUT_DIR = self.tmp.name
        app.BG_PATH = self.tmp.name + "/bg.jpg"
        app.PICKS_LOG = self.tmp.name + "/picks.jsonl"
        app.LOG = self.tmp.name + "/log.txt"
        app.ABORT_POLL = False
        app.main()
        log = Path(app.LOG).read_text(encoding="utf-8")
        self.assertNotIn("mispick redirect", log)
        self.assertNotIn("empty grasp at park", log)
        # 抓取到投放之间只有一次去投放孔、一次回停靠点（启动一次 + 投放后一次 = 共 2 次 move to park）
        cal = json.loads(Path(self.calib_path).read_text(encoding="utf-8"))
        park_step = "step ('move', %d, %d)" % (cal["park_x10"], cal["park_y10"])
        park_moves = [ln for ln in log.splitlines() if park_step in ln]
        self.assertEqual(len(park_moves), 2, park_moves)
        self.assertEqual(w.blocks, [], log[-2000:])
        self.assertEqual(len(w.dropped), 1, log[-2000:])

    def test_low_conf_and_outside_tray_ghosts_are_filtered(self):
        # 置信度 0.355 假目标被 MODEL_CONF_TH=0.50 滤掉；托盘外 0.92 假目标被 filter_blobs_in_tray 滤掉
        import pick_logic as pl
        calib, _ = pl.load_calib(str(self.calib_path))
        box = pl.tray_box(calib)
        in_px, in_py = mm_to_px((box[0] + box[1]) / 2, (box[2] + box[3]) / 2)
        out_px, out_py = mm_to_px(box[0] - 45.0, box[3] + 45.0)
        srgb = bytes([200, 200, 200] * (160 * 120))
        labels = ["cylinder", "cube", "cuboid", "tri_prism", "pent_prism",
                  "hex_prism", "cone", "tetrahedron", "sphere"]
        dets = [
            {"x": in_px - 20, "y": in_py - 20, "w": 40, "h": 40, "class_id": 6, "score": 0.92},
            {"x": in_px + 25, "y": in_py - 20, "w": 30, "h": 30, "class_id": 6, "score": 0.355},
            {"x": out_px - 15, "y": out_py - 15, "w": 30, "h": 30, "class_id": 6, "score": 0.91},
        ]
        blobs = pl.blobs_from_detections(dets, labels, srgb, 160, 120)
        self.assertEqual(len(blobs), 2)
        kept = pl.filter_blobs_in_tray(calib, blobs)
        self.assertEqual(len(kept), 1)
        self.assertAlmostEqual(kept[0]["score"], 0.92, places=2)

    def test_target_changed_before_pick_rescans_instead_of_ending_auto(self):
        # 启动后第 1 帧多出一个闪烁目标（第 2 帧消失）触发 target changed -> 自动重扫继续抓，不直接分拣结束
        w = self.world
        w.grip_close_threshold = 1360
        mud = Path(self.tmp.name) / "shape_seg.mud"
        mud.write_text("dummy")

        class FakeMask:
            def __init__(self, mw, mh):
                self._w, self._h = mw, mh

            def width(self):
                return self._w

            def height(self):
                return self._h

            def to_bytes(self):
                return bytes([255] * (self._w * self._h))

        detect_calls = [0]

        class FlickerYOLO11:
            def __init__(self, model, dual_buff=False):
                self.labels = ["cylinder", "cube", "cuboid", "tri_prism", "pent_prism",
                               "hex_prism", "cone", "tetrahedron", "sphere"]

            def detect(self, img, conf_th=0.5, iou_th=0.7):
                detect_calls[0] += 1
                out = []
                # 第 1 次 scan() 注入一个更近的闪烁假目标，第 2 次 scan()（pick_once 内复核）它消失，触发 target changed
                if detect_calls[0] == 1:
                    gx, gy = mm_to_px(55, 5)
                    out.append(types.SimpleNamespace(
                        x=int(gx - 20), y=int(gy - 20), w=40, h=40, class_id=6, score=0.80,
                        seg_mask=FakeMask(40, 40),
                    ))
                for idx, blk in enumerate(img.blocks):
                    bw = max(24, int(blk["r"] * 2))
                    bx = max(0, int(blk["px"] - bw / 2))
                    by = max(0, int(blk["py"] - bw / 2))
                    out.append(types.SimpleNamespace(
                        x=bx, y=by, w=bw, h=bw, class_id=1, score=0.95 - 0.01 * idx,
                        seg_mask=FakeMask(bw, bw),
                    ))
                return out

        script = [
            lambda: self.add_block(90, 10, 24, (210, 40, 40)),
            strip(4), strip(4), strip(4), strip(4), strip(4), strip(4),
            strip(3),
        ]
        install_fake_maix(w, script)
        sys.modules["maix"].nn = types.SimpleNamespace(YOLO11=FlickerYOLO11)
        app = importlib.import_module("main")
        self.assertLessEqual(app.SETTLE_TIMEOUT_MS, 6000)
        app.AUTO_START = False
        app.PUSH_ENABLED = False
        app.MODEL_PATH = str(mud)
        app.CALIB_PATH = str(self.calib_path)
        app.OUT_DIR = self.tmp.name
        app.BG_PATH = self.tmp.name + "/bg.jpg"
        app.PICKS_LOG = self.tmp.name + "/picks.jsonl"
        app.LOG = self.tmp.name + "/log.txt"
        app.ABORT_POLL = False
        app.main()
        log = Path(app.LOG).read_text(encoding="utf-8")
        self.assertIn("rescan after target changed 1 of 3", log)
        self.assertEqual(w.blocks, [], log[-2000:])
        self.assertEqual(len(w.dropped), 1, log[-2000:])

    def test_retries_failed_block_within_time_limit_until_picked(self):
        # 同一物块前 2 次抓空（本会被 skip），但 3 分钟未到时自动清空失败计数继续抓，第 3 次成功抓起
        w = self.world
        w.grip_close_threshold = 1360
        orig_servo = w.servo_event
        grasp_calls = [0]

        def fail_twice_then_succeed(ch, us):
            if ch == 3 and us <= w.grip_close_threshold and w.held is None:
                grasp_calls[0] += 1
                if grasp_calls[0] <= 2:
                    return
            orig_servo(ch, us)

        w.servo_event = fail_twice_then_succeed
        mud = Path(self.tmp.name) / "shape_seg.mud"
        mud.write_text("dummy")

        class FakeMask:
            def __init__(self, mw, mh):
                self._w, self._h = mw, mh

            def width(self):
                return self._w

            def height(self):
                return self._h

            def to_bytes(self):
                return bytes([255] * (self._w * self._h))

        class SimpleYOLO11:
            def __init__(self, model, dual_buff=False):
                self.labels = ["cylinder", "cube", "cuboid", "tri_prism", "pent_prism",
                               "hex_prism", "cone", "tetrahedron", "sphere"]

            def detect(self, img, conf_th=0.5, iou_th=0.7):
                out = []
                for idx, blk in enumerate(img.blocks):
                    bw = max(24, int(blk["r"] * 2))
                    bx = max(0, int(blk["px"] - bw / 2))
                    by = max(0, int(blk["py"] - bw / 2))
                    out.append(types.SimpleNamespace(
                        x=bx, y=by, w=bw, h=bw, class_id=1, score=0.95,
                        seg_mask=FakeMask(bw, bw),
                    ))
                return out

        script = [
            lambda: self.add_block(90, 10, 24, (210, 40, 40)),
            strip(4), strip(4), strip(4), strip(4), strip(4), strip(4), strip(4), strip(4),
            strip(3),
        ]
        install_fake_maix(w, script)
        sys.modules["maix"].nn = types.SimpleNamespace(YOLO11=SimpleYOLO11)
        app = importlib.import_module("main")
        app.AUTO_START = False
        app.PUSH_ENABLED = False
        app.MODEL_PATH = str(mud)
        app.CALIB_PATH = str(self.calib_path)
        app.OUT_DIR = self.tmp.name
        app.BG_PATH = self.tmp.name + "/bg.jpg"
        app.PICKS_LOG = self.tmp.name + "/picks.jsonl"
        app.LOG = self.tmp.name + "/log.txt"
        app.ABORT_POLL = False
        app.main()
        log = Path(app.LOG).read_text(encoding="utf-8")
        self.assertIn("retry cycle: reset failed attempts", log)
        self.assertEqual(w.blocks, [], log[-2000:])
        self.assertEqual(len(w.dropped), 1, log[-2000:])

    def test_go_ready_applies_turntable_speed_params(self):
        self.run_app([])
        self.assertIn("TMODE,2", self.world.sent)
        self.assertIn("TP,20,160", self.world.sent)
        self.assertIn("TB,0,300", self.world.sent)
        self.assertLess(self.world.sent.index("TMODE,2"), self.world.sent.index("TP,20,160"))
        self.assertLess(self.world.sent.index("TP,20,160"), self.world.sent.index("TB,0,300"))

    def test_string_literals_are_ascii(self):
        import ast
        tree = ast.parse((APP_DIR / "main.py").read_text(encoding="utf-8"))
        docs = {id(n.body[0].value) for n in ast.walk(tree)
                if isinstance(n, (ast.Module, ast.FunctionDef, ast.ClassDef)) and n.body
                and isinstance(n.body[0], ast.Expr) and isinstance(n.body[0].value, ast.Constant)}
        bad = [n.value for n in ast.walk(tree) if isinstance(n, ast.Constant) and isinstance(n.value, str)
               and id(n) not in docs and not n.value.isascii() and n.value not in ("分拣结束",)]
        self.assertEqual(bad, [])


if __name__ == "__main__":
    unittest.main()
