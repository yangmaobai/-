import importlib
import sys
import unittest
from pathlib import Path

APP_DIR = Path(__file__).resolve().parents[2] / "maixcam" / "apps" / "pick_place"


class BinLogicTest(unittest.TestCase):
    def setUp(self):
        sys.path.insert(0, str(APP_DIR))
        sys.modules.pop("bin_logic", None)
        self.bl = importlib.import_module("bin_logic")

    def tearDown(self):
        sys.path.remove(str(APP_DIR))

    def test_first_seen_order_and_same_class_same_bin(self):
        b = self.bl.BinBook()
        self.assertEqual(b.commit("cube", "red"), 1)
        self.assertEqual(b.commit("sphere", "white"), 2)
        self.assertEqual(b.commit("cube", "red"), 1)
        self.assertEqual(b.counts, {1: 2, 2: 1})

    def test_tetrahedron_counts_as_cone(self):
        b = self.bl.BinBook()
        self.assertEqual(b.commit("cone", "blue"), 1)
        self.assertEqual(b.lookup("tetrahedron", "Blue"), (1, "ok"))

    def test_capacity_four_then_skip(self):
        b = self.bl.BinBook()
        for _ in range(4):
            b.commit("cube", "red")
        self.assertEqual(b.lookup("cube", "red"), (None, "full"))

    def test_seventh_class_not_picked(self):
        b = self.bl.BinBook()
        for c in ("red", "green", "blue", "white", "cyan", "purple"):
            b.commit("cube", c)
        self.assertEqual(b.lookup("cube", "pink"), (None, "no_bin"))
        self.assertEqual(b.lookup("cube", "red")[0], 1)

    def test_lookup_does_not_assign(self):
        b = self.bl.BinBook()
        b.lookup("cube", "red")
        self.assertEqual(b.bins, {})

    def test_slot_offset_and_forward_turn(self):
        b = self.bl.BinBook(offset=2)
        self.assertEqual([b.slot(i) for i in range(1, 7)], [2, 3, 4, 5, 0, 1])
        self.assertEqual(self.bl.turn_slots(5, 0), 1)
        self.assertEqual(self.bl.turn_slots(1, 0), 5)     # 只朝正向，反向要转 5 格
        self.assertEqual(self.bl.turn_slots(3, 3), 0)
        self.assertGreaterEqual(self.bl.turn_timeout_ms(1, 0), 10000)  # 8 RPM 下 5 格约 6.5 s，超时留足余量
        with self.assertRaises(ValueError):
            self.bl.slot_for_bin(7)

    def test_lookup_smart_same_color_and_sole_open_bin_with_capacity_two(self):
        b = self.bl.BinBook(capacity=self.bl.SCHOOL_BIN_CAPACITY)
        # 1 号盒 蓝正方体(2/2 满)，2 号盒 蓝圆锥(1/2 未满)
        b.commit("cube", "blue")
        b.commit("cube", "blue")
        b.commit("cone", "blue")
        # 剩余蓝圆锥被误认成已满的蓝正方体 -> 蓝色里只有 2 号盒未满，自动归并到 2 号盒
        self.assertEqual(b.lookup_smart("cube", "blue"), (2, "fallback_color", ("cone", "blue")))

        # 再建齐其余 4 个盒并全部放满 2/2，此时 6 个盒里仅剩 2 号盒(1/2)未满
        for sh, col in (("cube", "red"), ("sphere", "red"), ("cone", "green"), ("cylinder", "white")):
            b.commit(sh, col)
            b.commit(sh, col)
        # 哪怕误认成不同颜色的第 7 类，全局只剩唯一未满盒(2 号) -> 必然归并到 2 号盒
        self.assertEqual(b.lookup_smart("cylinder", "green"), (2, "fallback_sole", ("cone", "blue")))

        # 若同时有 2 个同色未满盒，不冒险乱归并
        b2 = self.bl.BinBook(capacity=2)
        for sh, col in (("cube", "blue"), ("cone", "blue"), ("cube", "red"), ("sphere", "red"),
                        ("cone", "green"), ("cylinder", "white")):
            b2.commit(sh, col)
        self.assertEqual(b2.lookup_smart("cylinder", "blue"), (None, "no_bin", None))


if __name__ == "__main__":
    unittest.main()
