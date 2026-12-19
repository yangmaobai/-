#!/usr/bin/env python3
"""MaixCAM 2 开机后向淘晶驰串口屏发送“等待分拣开始”等待页。"""

import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from tjc_screen import TjcTableScreen, open_maix_uart  # noqa: E402


def pick_place_running():
    """检查分拣程序是否已运行，避免覆盖正在分拣的画面。"""
    if not os.path.isdir("/proc"):
        return False
    me = os.getpid()
    for entry in os.listdir("/proc"):
        if not entry.isdigit():
            continue
        pid = int(entry)
        if pid == me:
            continue
        try:
            with open("/proc/%d/cmdline" % pid, "rb") as f:
                cmd = f.read().replace(b"\x00", b" ").decode("utf-8", "ignore")
            if "/pick_place/" in cmd:
                return True
        except Exception:
            pass
    return False


def open_screen():
    last_err = None
    for _ in range(3):
        try:
            return TjcTableScreen(open_maix_uart(), blind=True)
        except Exception as exc:
            last_err = exc
            time.sleep(1.0)
    raise last_err


def main():
    time.sleep(2.0)
    if pick_place_running():
        return
    scr = open_screen()
    for idx, delay in enumerate((0.0, 2.5)):
        if delay > 0:
            time.sleep(delay)
        if pick_place_running():
            return
        scr.show_waiting("等待分拣开始")
        print("sent waiting screen pass %d" % (idx + 1))


if __name__ == "__main__":
    main()
