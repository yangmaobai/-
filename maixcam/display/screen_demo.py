#!/usr/bin/env python3
"""无需动机械，在 MaixCAM 2 上演示 2 列 x 3 行串口屏全部格位与高亮跳转。

用法（把同目录 display_map.py、tjc_screen.py 一起放在板上后运行）：
  python3 screen_demo.py [--delay 1.2]
"""

import argparse
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from tjc_screen import TjcTableScreen, open_maix_uart  # noqa: E402


DEMO_STEPS = [
    (1, 1, "cube", "red", 1, 1),
    (2, 2, "cone", "green", 1, 2),
    (3, 3, "sphere", "blue", 1, 3),        # 验证 blue -> qing 别名
    (4, 4, "cylinder", "white", 1, 4),
    (5, 5, "tetrahedron", "red", 1, 5),   # 验证 tetrahedron -> cone 别名
    (6, 6, "sphere", "green", 1, 6),
    (7, 1, "cube", "red", 2, 7),          # 验证切回第 1 格高亮
    (8, 1, "cube", "red", 4, 9),          # 验证 4/4 满 显示
]


def run_demo(delay_s=1.2):
    scr = TjcTableScreen(open_maix_uart(), blind=True)
    print("清屏绘制空白 4 列表格...")
    scr.reset()
    time.sleep(delay_s)
    for seq, bin_no, shape, color, count, total in DEMO_STEPS:
        print("第 %d 件 -> %d 号盒: %s %s (总数 %d)" % (seq, bin_no, color, shape, total))
        scr.show_bin(seq=seq, bin_no=bin_no, shape=shape, color=color, count=count, total=total, capacity=4)
        time.sleep(delay_s)
    scr.show_done("分拣结束")
    print("演示完毕；按 Ctrl+C 退出或等待 3 秒后再次清屏。")
    time.sleep(3.0)
    scr.reset()


def main():
    p = argparse.ArgumentParser(description="演示 2 列 x 3 行淘晶驰串口屏效果")
    p.add_argument("--delay", type=float, default=1.2, help="每步停顿秒数（默认 1.2）")
    args = p.parse_args()
    run_demo(delay_s=args.delay)


if __name__ == "__main__":
    main()
