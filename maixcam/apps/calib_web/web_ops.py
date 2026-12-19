# -*- coding: utf-8 -*-
"""网页标定的操作逻辑（不依赖 maix，电脑上可测）。

和 calib_points 写同一个 machine_calib.json、同样的字段和检查：
记录点前必须把指尖降到圆点上；PARK 与 DROP 不能重合；SAFE 至少比 PICK 高 50 µs；
同一个圆点不能记两次。所有串口操作都在 app 主线程里一条一条执行（见 main.py）。

photo 对象只需要 save(path) 和 gray(x0, y0, w, h) -> bytes（灰度，行优先）。
"""

import json
import math
import os
import traceback

import block_detect as bd
import calib_math as cm
from stm32_link import LinkError

LIFT_MIN_US = 1100           # 默认预设下限；可在网页「升降范围」修改，LIFT CAL 拟合 ok 后改用拟合范围
LIFT_MAX_US = 1700
LIFT_ABS_MIN_US = 500        # STM32 固件硬限位 500~2500 us
LIFT_ABS_MAX_US = 2500
SLEW_US_PER_MS = 2           # 固件下落/夹爪斜坡：每毫秒变 2 us
LIFT_UP_SLEW_US_PER_MS = 1.5 # 固件抬升斜坡：平均每毫秒变 1.5 us（防掉压）
GRIP_OPEN_US = 1900
GRIP_CLOSE_US = 1300
GRIP_OPEN_MIN_US = 500       # 网页里调「张开」脉宽的范围（与固件 500~2500 一致）
GRIP_OPEN_MAX_US = 2500
REC_LIFT_SLACK_US = 30
NEAR_XY_10 = 100
MIN_LIFT_GAP_US = 50
SAME_DOT_PX = 20
TAP_RADIUS = 24
JOG_MAX_10 = 200             # 网页每次点动最多 20 mm
JOG_SETTLE_MS = 120
LIFT_NUDGE_MAX = 100
DEFAULT_LIMITS_10 = (0, 1930, -500, 900)   # 固件默认软限位 X 0~193、Y -50~90 mm
FREE_LIMIT_10 = 3000                         # 固件关掉软限位后的范围 ±300 mm
MIN_LIMIT_SPAN_10 = 200
BC_GRID = 4                  # 放块标定 4x4 = 16 点
BC_MIN_SPAN_10 = 300         # 两个角至少相距 30 mm
BC_SETTLE_MS = 650           # 放下/夹起后等块、舵机和供电稳定
BC_MIN_GOOD = 8
BC_MAX_FIX_10 = 120          # 夹回时按看到的块位置修正，超过 12 mm 就暂停让人把块放回夹爪
PAUSE = "!"                  # _bc_run yield 这个前缀 = 需要人处理，自动暂停
BC_FIX_MIN_PTS = 4           # 至少这么多点（X、Y 都有跨度，即 4 个角走完）才按照片修正夹回位置
BC_HOMOG_PTS = 5             # 这么多点以上用单应（吃下相机斜视的透视），之前用仿射
BC_FIX_MAX_RMS_10 = 25       # 本轮自拟合残差超过 2.5 mm 就不修正，回原放置点夹
BC_HELP = ("A 把块放进夹爪正中，按「闭合」再按「暂停/继续」；"
           "B 把块挪到刚才放下的位置、夹爪保持张开，按「暂停/继续」，会重新拍照找块再去夹")


class OpError(Exception):
    pass


def empty_data(cam_w=640, cam_h=480):
    return {"version": 1, "camera": [cam_w, cam_h], "points": [], "park_x10": None,
            "park_y10": None, "drop_x10": None, "drop_y10": None,
            "lift_safe_us": None, "lift_pick_us": None, "fit": None,
            "lift_points": [], "lift": None,
            "note": "machine units are 0.1 mm, relative to the ZERO mark set at each power-on"}


def near_xy(p, x10, y10):
    return (x10 is not None and y10 is not None
            and abs(p[0] - x10) < NEAR_XY_10 and abs(p[1] - y10) < NEAR_XY_10)


def refit(d):
    pts = [p for p in d["points"] if p.get("pixel")]
    if len(pts) < cm.MIN_POINTS:
        d["fit"] = None
        return
    px = [tuple(p["pixel"]) for p in pts]
    mm = [(p["machine_x10"] / 10.0, p["machine_y10"] / 10.0) for p in pts]
    try:
        d["fit"] = cm.summarise(px, mm)
    except ValueError as e:
        d["fit"] = {"error": str(e)}


class Ops:
    def __init__(self, link, grab_photo, out_dir, log=None, sleep_ms=None, cam_w=640, cam_h=480):
        self.link = link
        self.grab_photo = grab_photo
        self.out_dir = out_dir
        self.data_path = out_dir + "/machine_calib.json"
        self.pending_photo_path = out_dir + "/pending.jpg"
        self.log = log or (lambda *a: None)
        self.sleep_ms = sleep_ms or (lambda ms: None)
        self.cam_w, self.cam_h = cam_w, cam_h
        self.d = self.load()
        lo, hi = self.lift_bounds()
        self.st = {"lift": None, "grip": None, "lim": True, "lift_lo": lo, "lift_hi": hi,
                   "pending": None, "photo": None, "photo_seq": 0, "tap": None, "refined": None,
                   "hint": "", "test": None, "zeroed_here": False}
        self.bc = {"state": "idle", "size": 40, "i": 0, "n": 0, "corners": [None, None], "results": [], "msg": "",
                   "pause_req": False}
        self.bc_gen = None

    # ------------------------------------------------------------ 数据
    def load(self):
        try:
            with open(self.data_path, encoding="utf-8") as f:
                d = json.load(f)
            base = empty_data(self.cam_w, self.cam_h)
            base.update(d)
            return base
        except Exception:
            return empty_data(self.cam_w, self.cam_h)

    def save(self):
        os.makedirs(self.out_dir, exist_ok=True)
        tmp = self.data_path + ".tmp"
        with open(tmp, "w", encoding="utf-8") as f:
            json.dump(self.d, f, ensure_ascii=False, indent=2)
            f.flush()
            os.fsync(f.fileno())      # 设备脏页 30 s 才落盘
        os.replace(tmp, self.data_path)
        try:
            os.sync()
        except Exception:
            pass

    def hint(self, s):
        self.st["hint"] = s
        self.log("hint", s)

    # ------------------------------------------------------------ 串口小工具
    def init(self):
        for c in ("EN", "MD", "SL,%d,%d,%d,%d" % self.limits(), "LM1"):
            try:
                self.link.command(c, timeout_ms=1000)
            except LinkError as e:
                self.hint("初始化 %s 失败：%s" % (c, e))
        try:
            sv = self.link.query_sv()
            if sv and sv[1]:
                self.st["lift"] = sv[1]
            if sv and sv[2]:
                self.st["grip"] = sv[2]
            self.link.query_pos()
        except LinkError as e:
            self.hint("STM32 没有应答，检查串口：%s" % e)
        self.bc_load()

    def lift_bounds(self):
        lf = self.d.get("lift") or {}
        if lf.get("ok"):
            return int(lf["us_safe_min"]), int(lf["us_safe_max"])
        ul = self.d.get("user_lift_limits")
        if isinstance(ul, (list, tuple)) and len(ul) == 2:
            lo, hi = int(ul[0]), int(ul[1])
            if LIFT_ABS_MIN_US <= lo <= hi - MIN_LIFT_GAP_US and hi <= LIFT_ABS_MAX_US:
                return lo, hi
        return LIFT_MIN_US, LIFT_MAX_US

    def set_lift(self, us, clamp_bounds=False):
        lf = self.d.get("lift") or {}
        if clamp_bounds or lf.get("ok"):
            lo, hi = self.st["lift_lo"], self.st["lift_hi"]
        else:
            lo, hi = LIFT_ABS_MIN_US, LIFT_ABS_MAX_US
        us = max(lo, min(hi, int(us)))
        cur = self.st["lift"] if self.st["lift"] is not None else self.st["lift_hi"]
        slew = LIFT_UP_SLEW_US_PER_MS if us > cur else SLEW_US_PER_MS
        self.link.servo(2, us)
        self.sleep_ms(int(abs(us - cur) / slew) + 150)   # 等舵机按斜坡走到位
        self.st["lift"] = us

    # ------------------------------------------------------------ XY 限位（12-05 用户要求可在网页上自己设）
    def limits(self):
        lim = self.d.get("user_limits")
        return tuple(int(v) for v in lim) if lim else DEFAULT_LIMITS_10

    def limits_text(self):
        a, b, c, e = self.limits()
        return "X %.1f~%.1f、Y %.1f~%.1f mm" % (a / 10.0, b / 10.0, c / 10.0, e / 10.0)

    def check_xy(self, x10, y10):
        """软限位开着时，在应用层先拦一道（固件 SL 是第二道）。"""
        if not self.st["lim"]:
            return
        xlo, xhi, ylo, yhi = self.limits()
        if not (xlo <= x10 <= xhi and ylo <= y10 <= yhi):
            raise OpError("(%.1f, %.1f) mm 超出限位 %s" % (x10 / 10.0, y10 / 10.0, self.limits_text()))

    def check_route(self, pts):
        """放块/试走全程开软限位：出发前把每个点都按限位查一遍，免得走到一半才停。"""
        xlo, xhi, ylo, yhi = self.limits()
        for x10, y10 in pts:
            if not (xlo <= x10 <= xhi and ylo <= y10 <= yhi):
                raise OpError("(%.1f, %.1f) mm 超出限位 %s，先改角点/停靠点或限位"
                              % (x10 / 10.0, y10 / 10.0, self.limits_text()))

    def op_limit(self, which=None, values=None, reset=False):
        lim = list(self.limits())
        if reset:
            lim = list(DEFAULT_LIMITS_10)
        elif which is not None:
            idx = {"xmin": 0, "xmax": 1, "ymin": 2, "ymax": 3}.get(which)
            if idx is None:
                raise OpError("which 只能是 xmin/xmax/ymin/ymax")
            p = self.pos()
            lim[idx] = p[0] if idx < 2 else p[1]
        elif values is not None:
            try:
                lim = [int(round(float(v) * 10)) for v in values]
            except (TypeError, ValueError):
                raise OpError("限位要填 4 个数字（mm）")
            if len(lim) != 4:
                raise OpError("限位要填 4 个数字（mm）")
        else:
            raise OpError("limit 需要 which、values 或 reset")
        if any(abs(v) > FREE_LIMIT_10 for v in lim):
            raise OpError("限位不能超出 ±300 mm")
        if lim[1] - lim[0] < MIN_LIMIT_SPAN_10 or lim[3] - lim[2] < MIN_LIMIT_SPAN_10:
            raise OpError("最小值要比最大值至少小 20 mm")
        self.link.command("SL,%d,%d,%d,%d" % tuple(lim), timeout_ms=1000)
        self.d["user_limits"] = None if tuple(lim) == DEFAULT_LIMITS_10 else lim
        self.save()
        self.hint("限位已设为 %s%s" % (self.limits_text(), "" if self.st["lim"] else "（软限位现在是关的，打开后生效）"))

    def go_safe_then(self, x10, y10):
        self.check_xy(x10, y10)
        if self.d["lift_safe_us"] is None:
            raise OpError("先记录安全高度（SAFE）")
        self.set_lift(self.d["lift_safe_us"])
        self.link.move_abs(x10, y10)
        self.link.query_pos()

    def pos(self):
        p = self.link.pos
        if p is None:
            p = self.link.query_pos()
        return p

    # ------------------------------------------------------------ 操作
    def turntable_slot(self):
        # Parse this reply: query_pos() may still hold a previous valid position.
        reply = self.link.command("PS", prefix="POS,", timeout_ms=1000)
        fields = reply.split(",")
        try:
            _, _, slot = map(int, fields[1:])
        except ValueError:
            raise OpError("STM32 位置回报无效")
        if not 0 <= slot < 6:
            raise OpError("STM32 回报的转台格位无效")
        return slot

    def op_turn(self, from_slot, degrees=None, target_slot=None):
        if type(from_slot) is not int or not 0 <= from_slot < 6:
            raise OpError("等待 STM32 回报当前格位")
        if (degrees is None) == (target_slot is None):
            raise OpError("请选择角度或目标格位")
        if degrees is not None and (type(degrees) is not int or abs(degrees) not in (60, 120, 300)):
            raise OpError("转角应为正负 60°、120° 或 300°")
        if target_slot is not None and (type(target_slot) is not int or not 0 <= target_slot < 6):
            raise OpError("目标格位应为 0–5")
        if self.link.stopped:
            raise OpError("急停中，转台无法转动")
        current = self.turntable_slot()
        if current != from_slot:
            raise OpError("格位已变化，请核对当前格位后再操作")

        if target_slot is not None:
            if current == target_slot:
                self.hint("转台已在格位 %d" % current)
                return
            self.turn_and_check("TS%d" % target_slot, target_slot)
            self.hint("转台就近到格，STM32 回报格位 %d → %d" % (from_slot, target_slot))
            return

        # Keep each signed move below half a revolution on shortest-path firmware.
        remaining = abs(degrees) // 60
        direction = 1 if degrees > 0 else -1
        while remaining:
            count = min(remaining, 2)
            delta = direction * count
            expected = (current + delta) % 6
            self.turn_and_check("RT%+d" % delta, expected)
            current = expected
            remaining -= count
        self.hint("转台%s %d°，STM32 回报格位 %d → %d" %
                  ("正转" if degrees > 0 else "反转", abs(degrees), from_slot, current))

    def turn_and_check(self, command, expected):
        self.link.command(command, expect=("DONE",), timeout_ms=10000)
        actual = self.turntable_slot()
        if actual != expected:
            raise OpError("转台目标格位 %d，STM32 回报 %d，本次操作已停止" % (expected, actual))

    def op_jog(self, axis, d10):
        if axis not in ("X", "Y"):
            raise OpError("axis 只能是 X 或 Y")
        d10 = int(d10)
        if d10 == 0 or abs(d10) > JOG_MAX_10:
            raise OpError("每次点动 0.1~%d mm" % (JOG_MAX_10 // 10))
        p = self.pos()
        if self.st["lim"]:
            nx, ny = (p[0] + d10, p[1]) if axis == "X" else (p[0], p[1] + d10)
            try:
                self.check_xy(nx, ny)
            except OpError as e:
                raise OpError("%s（要越过请先关软限位，慢慢点）" % e)
        try:
            self.link.jog(axis, d10)
        except LinkError as e:
            if "ERR" in str(e) and self.st["lim"]:
                raise OpError("超出软限位 %s（要越过请先关软限位，慢慢点）" % self.limits_text())
            raise
        self.sleep_ms(JOG_SETTLE_MS)
        self.link.query_pos()

    def op_lift(self, to=None, delta=None, size=None):
        if to == "top":
            self.set_lift(self.st["lift_hi"], clamp_bounds=True)
        elif to == "bottom":
            self.set_lift(self.st["lift_lo"], clamp_bounds=True)
        elif to == "pick":
            is_cone = str(size) == "cone"
            sz = "cone" if is_cone else (20 if str(size) == "20" else 40)
            us = self.grip_pick_us(sz)
            if us is None:
                us = self.d.get("lift_pick_us")
            if us is None:
                raise OpError("还没有设置 %s 抓取高度" % ("大圆锥" if is_cone else ("%dmm" % sz)))
            self.set_lift(int(us))
            self.hint("已降到 %s 抓取高度：%d us" % ("40mm 大圆锥" if is_cone else ("%dmm" % sz), int(us)))
            return
        elif delta is not None:
            delta = int(delta)
            if not 0 < abs(delta) <= LIFT_NUDGE_MAX:
                raise OpError("微调每次 1~%d us" % LIFT_NUDGE_MAX)
            if self.st["lift"] is None:
                raise OpError("升降位置未知，先按一次「升到顶」")
            self.set_lift(self.st["lift"] + delta)
        else:
            raise OpError("lift 需要 to=top/bottom 或 delta")
        cur, lo, hi = self.st["lift"], self.st["lift_lo"], self.st["lift_hi"]
        if lo <= cur <= hi:
            self.hint("升降 %d us（预设范围 %d~%d）" % (cur, lo, hi))
        else:
            self.hint("升降 %d us（超出预设 %d~%d；听到舵机吱吱响/卡住请往回调，合适后点「设为最高/最低」）" % (cur, lo, hi))

    def op_lift_limit(self, which=None, values=None, reset=False):
        if (self.d.get("lift") or {}).get("ok"):
            raise OpError("当前使用 LIFT CAL 拟合范围，不可手动覆盖")
        if reset:
            self.d.pop("user_lift_limits", None)
            lo, hi = self.lift_bounds()
            self.st["lift_lo"], self.st["lift_hi"] = lo, hi
            self.save()
            self.hint("升降范围已恢复默认：%d~%d us" % (lo, hi))
            return
        lo, hi = self.st["lift_lo"], self.st["lift_hi"]
        if which in ("min", "max"):
            if self.st["lift"] is None:
                raise OpError("升降位置未知")
            v = int(self.st["lift"])
            if which == "min":
                lo = v
            else:
                hi = v
        elif values is not None:
            try:
                lo, hi = (int(float(v)) for v in values)
            except (TypeError, ValueError):
                raise OpError("请输入两个整数脉宽（500~2500 us）")
        else:
            raise OpError("lift_limit 需要 which、values 或 reset")
        if lo < LIFT_ABS_MIN_US or hi > LIFT_ABS_MAX_US or hi - lo < MIN_LIFT_GAP_US:
            raise OpError("升降范围需在 %d~%d us 之间，且上限比下限至少大 %d us"
                          % (LIFT_ABS_MIN_US, LIFT_ABS_MAX_US, MIN_LIFT_GAP_US))
        self.d["user_lift_limits"] = [lo, hi]
        self.st["lift_lo"], self.st["lift_hi"] = lo, hi
        self.save()
        self.hint("升降范围 = %d~%d us" % (lo, hi))

    SIZE_CLASSES_2 = (20, 40)
    DEFAULT_SIZE_SPLIT_MM = 35.0

    def size_split_mm(self):
        return float(self.d.get("size_split_mm") or self.DEFAULT_SIZE_SPLIT_MM)

    DEFAULT_LARGE_CONE_CLOSE_US = 1250

    def grip_by_size(self):
        by = self.d.get("grip_by_size") or {}
        g40 = by.get("40") or {}
        open40 = int(g40.get("open") or self.d.get("grip_open_us") or GRIP_OPEN_US)
        close40 = int(g40.get("close") or self.d.get("grip_close_us") or GRIP_CLOSE_US)
        pick40 = g40.get("pick")
        if pick40 is None:
            pick40 = self.d.get("lift_pick_us")
        cone_close = int(g40.get("cone_close") or self.DEFAULT_LARGE_CONE_CLOSE_US)
        cone_pick = g40.get("cone_pick")
        if cone_pick is None:
            cone_pick = pick40
        open20 = int((by.get("20") or {}).get("open") or open40)
        close20 = int((by.get("20") or {}).get("close") or close40)
        pick20 = (by.get("20") or {}).get("pick")
        if pick20 is None:
            pick20 = pick40
        return {
            "40": {
                "open": open40,
                "close": close40,
                "pick": None if pick40 is None else int(pick40),
                "cone_close": cone_close,
                "cone_pick": None if cone_pick is None else int(cone_pick),
            },
            "20": {"open": open20, "close": close20, "pick": None if pick20 is None else int(pick20)},
        }

    def grip_open_us(self, size=None):
        """「张开」用的脉宽：网页里保存过就用保存的（支持 40/20 mm 分档），点哪抓哪也读它。"""
        sz = "20" if str(size) == "20" else "40"
        return self.grip_by_size()[sz]["open"]

    def grip_close_us(self, size=None):
        if str(size) == "cone":
            return self.grip_by_size()["40"]["cone_close"]
        sz = "20" if str(size) == "20" else "40"
        return self.grip_by_size()[sz]["close"]

    def grip_pick_us(self, size=None):
        if str(size) == "cone":
            return self.grip_by_size()["40"]["cone_pick"]
        sz = "20" if str(size) == "20" else "40"
        return self.grip_by_size()[sz]["pick"]

    def op_grip(self, open, size=None):
        us = self.grip_open_us(size) if open else self.grip_close_us(size)
        self.link.servo(3, us)
        self.st["grip"] = us
        if size is None:
            tag = ""
        elif str(size) == "cone":
            tag = " 大圆锥"
        else:
            tag = " %smm" % size
        self.hint("夹爪%s%s：%d us" % (tag, "张开" if open else "闭合", us))

    def op_grip_adj(self, delta):
        delta = int(delta)
        if delta == 0 or abs(delta) > 100:
            raise OpError("每次调 1~100 us")
        cur = self.st["grip"] if self.st["grip"] is not None else self.grip_open_us()
        us = max(GRIP_OPEN_MIN_US, min(GRIP_OPEN_MAX_US, cur + delta))
        self.link.servo(3, us)
        self.st["grip"] = us
        self.hint("夹爪 %d us（范围 %d~%d）；调好后点 40mm / 大圆锥 / 20mm 的「设为张开 / 设为闭合」"
                  % (us, GRIP_OPEN_MIN_US, GRIP_OPEN_MAX_US))

    def op_grip_save(self):
        return self.op_grip_save_slot(size=40, kind="open")

    def op_grip_save_slot(self, size=40, kind="open", value=None):
        is_cone = str(size) == "cone" or kind in ("cone_close", "cone_pick")
        if is_cone:
            if kind in ("close", "cone_close"):
                if value is not None and str(value).strip() != "":
                    try:
                        us = int(round(float(value)))
                    except (TypeError, ValueError):
                        raise OpError("请输入整数脉宽（%d~%d us）" % (GRIP_OPEN_MIN_US, GRIP_OPEN_MAX_US))
                    if not GRIP_OPEN_MIN_US <= us <= GRIP_OPEN_MAX_US:
                        raise OpError("夹爪闭合需在 %d~%d us 之间" % (GRIP_OPEN_MIN_US, GRIP_OPEN_MAX_US))
                else:
                    us = self.st["grip"]
                    if us is None or us < GRIP_OPEN_MIN_US or us > GRIP_OPEN_MAX_US:
                        raise OpError("先用「闭合 / +/−」把夹爪调到目标位置，或直接输入脉宽")
                    us = int(us)
                self.d.setdefault("grip_by_size", {}).setdefault("40", {})["cone_close"] = us
                self.save()
                self.hint("40mm 大圆锥闭合 = %d us（分拣程序重开后生效）" % us)
                return
            if kind in ("pick", "cone_pick"):
                if value is not None and str(value).strip() != "":
                    try:
                        us = int(round(float(value)))
                    except (TypeError, ValueError):
                        raise OpError("请输入整数脉宽（%d~%d us）" % (LIFT_ABS_MIN_US, LIFT_ABS_MAX_US))
                    if not LIFT_ABS_MIN_US <= us <= LIFT_ABS_MAX_US:
                        raise OpError("抓取高度需在 %d~%d us 之间" % (LIFT_ABS_MIN_US, LIFT_ABS_MAX_US))
                else:
                    us = self.st["lift"]
                    if us is None:
                        raise OpError("升降位置未知")
                    us = int(us)
                safe = self.d.get("lift_safe_us")
                if safe is not None and us > safe - MIN_LIFT_GAP_US:
                    raise OpError("抓取高度必须比安全高度（%d us）至少低 %d us" % (safe, MIN_LIFT_GAP_US))
                self.d.setdefault("grip_by_size", {}).setdefault("40", {})["cone_pick"] = us
                if not (self.d.get("lift") or {}).get("ok") and us < self.st["lift_lo"]:
                    self.st["lift_lo"] = us
                    self.d["user_lift_limits"] = [us, self.st["lift_hi"]]
                self.save()
                self.hint("40mm 大圆锥抓取高度 = %d us（分拣程序重开后生效）" % us)
                return
            raise OpError("大圆锥仅支持保存闭合（close）或抓取高度（pick）")
        try:
            size = int(size)
        except (TypeError, ValueError):
            raise OpError("size 只能是 40、20 或 cone")
        if size not in self.SIZE_CLASSES_2:
            raise OpError("size 只能是 40、20 或 cone")
        if kind not in ("open", "close", "pick"):
            raise OpError("kind 只能是 open、close 或 pick")
        if kind == "pick":
            if value is not None and str(value).strip() != "":
                try:
                    us = int(round(float(value)))
                except (TypeError, ValueError):
                    raise OpError("请输入整数脉宽（%d~%d us）" % (LIFT_ABS_MIN_US, LIFT_ABS_MAX_US))
                if not LIFT_ABS_MIN_US <= us <= LIFT_ABS_MAX_US:
                    raise OpError("抓取高度需在 %d~%d us 之间" % (LIFT_ABS_MIN_US, LIFT_ABS_MAX_US))
            else:
                us = self.st["lift"]
                if us is None:
                    raise OpError("升降位置未知")
                us = int(us)
            safe = self.d.get("lift_safe_us")
            if safe is not None and us > safe - MIN_LIFT_GAP_US:
                raise OpError("抓取高度必须比安全高度（%d us）至少低 %d us" % (safe, MIN_LIFT_GAP_US))
            self.d.setdefault("grip_by_size", {}).setdefault(str(size), {})["pick"] = us
            if size == 40:
                self.d["lift_pick_us"] = us
            if not (self.d.get("lift") or {}).get("ok") and us < self.st["lift_lo"]:
                self.st["lift_lo"] = us
                self.d["user_lift_limits"] = [us, self.st["lift_hi"]]
            self.save()
            self.hint("%dmm 抓取高度 = %d us（分拣程序重开后生效）" % (size, us))
            return
        us = self.st["grip"]
        if us is None or us < GRIP_OPEN_MIN_US or us > GRIP_OPEN_MAX_US:
            raise OpError("先用「张开 / 闭合 / +/−」把夹爪调到目标位置")
        self.d.setdefault("grip_by_size", {}).setdefault(str(size), {})[kind] = int(us)
        if size == 40 and kind == "open":
            self.d["grip_open_us"] = int(us)
        elif size == 40 and kind == "close":
            self.d["grip_close_us"] = int(us)
        self.save()
        self.hint("%dmm %s = %d us（点哪抓哪重开后生效）" % (size, "张开" if kind == "open" else "闭合", us))

    def op_size_split(self, value=None, reset=False):
        if reset:
            self.d.pop("size_split_mm", None)
            self.save()
            self.hint("40/20 分界已恢复默认 %.1f mm" % self.DEFAULT_SIZE_SPLIT_MM)
            return
        try:
            v = round(float(value), 1)
        except (TypeError, ValueError):
            raise OpError("请输入数字分界（mm）")
        if not 15.0 <= v <= 70.0:
            raise OpError("分界需在 15~70 mm 之间")
        self.d["size_split_mm"] = v
        self.save()
        self.hint("40/20 视觉分界 = %.1f mm（≥ %.1f 按 40mm，< %.1f 按 20mm）" % (v, v, v))

    def op_lim(self, on):
        self.link.command("LM1" if on else "LM0", timeout_ms=1000)
        self.st["lim"] = bool(on)
        self.hint(("软限位已开：%s" % self.limits_text()) if on else "软限位已关（±300 mm）：没有限位开关，慢慢点！")

    def op_zero(self):
        self.link.command("ZH", timeout_ms=1000)
        self.link.query_pos()
        self.st["zeroed_here"] = True
        self.hint("零点已设在当前位置（标定都以这个零点为准）")

    def op_park(self):
        p = self.pos()
        if near_xy(p, self.d["drop_x10"], self.d["drop_y10"]):
            raise OpError("停靠点离投放孔不到 10 mm")
        self.d["park_x10"], self.d["park_y10"] = p[0], p[1]
        self.save()
        self.hint("停靠点 = (%.1f, %.1f) mm" % (p[0] / 10.0, p[1] / 10.0))

    def op_drop(self):
        p = self.pos()
        if near_xy(p, self.d["park_x10"], self.d["park_y10"]):
            raise OpError("投放孔离停靠点不到 10 mm：先点动到投放孔正上方")
        self.d["drop_x10"], self.d["drop_y10"] = p[0], p[1]
        self.save()
        self.hint("投放孔 = (%.1f, %.1f) mm" % (p[0] / 10.0, p[1] / 10.0))

    def op_safe(self):
        us = self.st["lift"]
        if us is None:
            raise OpError("升降位置未知")
        pick = self.d["lift_pick_us"]
        if pick is not None and us < pick + MIN_LIFT_GAP_US:
            raise OpError("安全高度必须比抓取高度（%d us）至少高 %d us" % (pick, MIN_LIFT_GAP_US))
        self.d["lift_safe_us"] = us
        if not (self.d.get("lift") or {}).get("ok") and us > self.st["lift_hi"]:
            self.st["lift_hi"] = us
            self.d["user_lift_limits"] = [self.st["lift_lo"], us]
        self.save()
        self.hint("安全高度 = %d us" % us)

    def op_pick(self):
        us = self.st["lift"]
        if us is None:
            raise OpError("升降位置未知")
        safe = self.d["lift_safe_us"]
        if safe is not None and us > safe - MIN_LIFT_GAP_US:
            raise OpError("抓取高度必须比安全高度（%d us）至少低 %d us" % (safe, MIN_LIFT_GAP_US))
        self.d["lift_pick_us"] = us
        self.d.setdefault("grip_by_size", {}).setdefault("40", {})["pick"] = int(us)
        if not (self.d.get("lift") or {}).get("ok") and us < self.st["lift_lo"]:
            self.st["lift_lo"] = us
            self.d["user_lift_limits"] = [us, self.st["lift_hi"]]
        self.save()
        self.hint("抓取高度 = %d us" % us)

    def rec_lift_max(self):
        if self.d.get("lift_pick_us") is not None:
            return self.d["lift_pick_us"] + REC_LIFT_SLACK_US
        return self.st["lift_lo"] + 2 * REC_LIFT_SLACK_US

    def op_rec(self):
        if self.d["park_x10"] is None:
            raise OpError("先设停靠点（PARK），拍照时夹爪停在那里")
        if self.d["lift_safe_us"] is None:
            raise OpError("先记录安全高度（SAFE）")
        low = self.rec_lift_max()
        if self.st["lift"] is None or self.st["lift"] > low:
            raise OpError("先把指尖降到圆点上再记录（升降 %s > %d us）" % (self.st["lift"], low))
        p = self.link.query_pos()
        self.st["pending"] = {"machine_x10": p[0], "machine_y10": p[1], "lift_us": self.st["lift"]}
        self.go_safe_then(self.d["park_x10"], self.d["park_y10"])
        photo = self.grab_photo()
        os.makedirs(self.out_dir, exist_ok=True)
        photo.save(self.pending_photo_path)
        self.st.update({"photo": photo, "photo_seq": self.st["photo_seq"] + 1, "tap": None, "refined": None})
        self.hint("在照片上点圆点中心，再按「确认」")

    def op_tap(self, x, y):
        if self.st["pending"] is None:
            raise OpError("没有待确认的点")
        x, y = float(x), float(y)
        if not (0 <= x < self.cam_w and 0 <= y < self.cam_h):
            raise OpError("点在照片外")
        self.st["tap"] = (round(x, 1), round(y, 1))
        self.st["refined"] = None
        r = TAP_RADIUS
        x0, y0 = max(0, int(x) - r), max(0, int(y) - r)
        w = min(self.cam_w, int(x) + r + 1) - x0
        h = min(self.cam_h, int(y) + r + 1) - y0
        try:
            gray = self.st["photo"].gray(x0, y0, w, h)
            res = cm.refine_dot(gray, w, h, x - x0, y - y0, radius=r)
        except Exception as e:
            self.log("refine fail", e)
            res = None
        if res is not None:
            self.st["refined"] = (round(res[0] + x0, 2), round(res[1] + y0, 2))
            self.hint("找到圆点中心（蓝十字），对就按「确认」")
        else:
            self.hint("没找到圆点，按点击位置记（红十字）；不准就再点一次")

    def op_confirm(self):
        if self.st["pending"] is None or self.st["tap"] is None:
            raise OpError("先在照片上点圆点")
        px = self.st["refined"] or self.st["tap"]
        for q in self.d["points"]:
            if (q["pixel"][0] - px[0]) ** 2 + (q["pixel"][1] - px[1]) ** 2 < SAME_DOT_PX ** 2:
                raise OpError("和 %d 号点是同一个圆点，换一个圆点" % q["id"])
        n = len(self.d["points"]) + 1
        photo_path = "%s/pt_%02d.jpg" % (self.out_dir, n)
        self.st["photo"].save(photo_path)
        pt = dict(self.st["pending"])
        pt.update({"id": n, "pixel_tap": list(self.st["tap"]), "pixel": list(px),
                   "refined": self.st["refined"] is not None, "photo": photo_path, "via": "web"})
        self.d["points"].append(pt)
        refit(self.d)
        self.save()
        self.st.update({"pending": None, "photo": None, "tap": None, "refined": None})
        fit = self.d.get("fit") or {}
        if fit.get("loo_rms_mm") is not None:
            self.hint("%d 号点已保存；留一误差 %.1f mm（最大 %.1f）" % (n, fit["loo_rms_mm"], fit["loo_max_mm"]))
        else:
            self.hint("%d 号点已保存（满 %d 个点才算误差）" % (n, cm.MIN_POINTS))

    def op_cancel(self):
        self.st.update({"pending": None, "photo": None, "tap": None, "refined": None})
        self.hint("已放弃这个点")

    def op_undo(self):
        if not self.d["points"]:
            raise OpError("没有可撤销的点")
        p = self.d["points"].pop()
        refit(self.d)
        self.save()
        self.hint("已删除 %d 号点" % p["id"])

    def op_test(self, x, y, size=40):
        is_cone = str(size) == "cone"
        sz = 20 if str(size) == "20" else 40
        fit = self.d.get("fit_20" if sz == 20 else "fit") or {}
        if "matrix" not in fit:
            if sz == 20:
                raise OpError("还没有 20mm 标定数据：先切到 20mm 完成放块标定")
            raise OpError("至少 %d 个点才能测试" % cm.MIN_POINTS)
        pick_us = self.grip_pick_us("cone" if is_cone else sz) or self.d["lift_pick_us"]
        if pick_us is None:
            raise OpError("先记录抓取高度（PICK）")
        mx, my = cm.project(fit["matrix"], (float(x), float(y)))
        tgt = (int(round(mx * 10)), int(round(my * 10)))
        self.go_safe_then(tgt[0], tgt[1])
        self.set_lift(pick_us)
        self.st["test"] = {"px": [float(x), float(y)], "x10": tgt[0], "y10": tgt[1], "size": "cone" if is_cone else sz}
        label = "40mm 大圆锥" if is_cone else ("%dmm" % sz)
        self.hint("已按 %s 标定到 (%.1f, %.1f) mm 并降到抓取高度 (%d us)，看指尖是否对准"
                  % (label, tgt[0] / 10.0, tgt[1] / 10.0, pick_us))

    def op_park_now(self):
        if self.d["park_x10"] is None:
            raise OpError("还没有停靠点")
        self.go_safe_then(self.d["park_x10"], self.d["park_y10"])
        self.st["test"] = None
        self.hint("已回停靠点")

    def op_go_home(self):
        """回零点 (0,0)：先升到安全高度（没记录就升到顶），再走过去。用来核对零点有没有漂。"""
        self.check_xy(0, 0)
        safe = self.d["lift_safe_us"]
        self.set_lift(safe if safe is not None else self.st["lift_hi"])
        self.link.move_abs(0, 0)
        self.link.query_pos()
        self.st["test"] = None
        self.hint("已回零点：看夹爪是不是正对零点标记，偏了就重新对零")

    def exit_home(self):
        """退出时自动回零点 (0,0)：先确认通信正常且已对零，再抬到安全高度走回 (0,0)。
        返回 True 表示执行了回零移动，False 表示跳过（急停中/未对零/已在零点/无应答）。"""
        if getattr(self.link, "stopped", False):
            self.log("exit_home skip: estop active")
            return False
        # 新固件支持 ZQ：未对零时不要盲目走坐标；旧固件不支持 ZQ 会抛 LinkError，照常继续
        try:
            zq = self.link.command("ZQ", prefix="ZQ,", timeout_ms=500).strip()
            if zq != "ZQ,1":
                self.log("exit_home skip: not zeroed (%s)" % zq)
                return False
        except LinkError:
            pass
        try:
            pos = self.link.query_pos(timeout_ms=1000)
        except LinkError as e:
            self.log("exit_home skip: no pos (%s)" % e)
            return False
        if pos is None or (pos[0] == 0 and pos[1] == 0):
            self.log("exit_home skip: already at (0,0)")
            return False
        self.check_xy(0, 0)
        safe = self.d["lift_safe_us"]
        self.set_lift(safe if safe is not None else self.st["lift_hi"])
        self.link.move_abs(0, 0, timeout_ms=12000)
        try:
            self.link.query_pos(timeout_ms=1000)
        except LinkError:
            pass
        self.st["test"] = None
        self.log("exit_home done")
        return True


    # ------------------------------------------------------------ 放块标定（2026-12-05）
    # 夹爪夹一个 40 mm 正方体，天车按 4x4 网格逐点：放下 -> 回停靠点拍照 -> 与背景做差找块中心 -> 回去夹起。
    # 不靠人眼对准，标的直接是「40 mm 物块在画面里的中心 -> 夹爪该去的位置」，高度视差也一并标进去。
    def op_bc_corner(self, idx):
        idx = int(idx)
        if idx not in (0, 1):
            raise OpError("idx 只能是 0 或 1")
        p = self.pos()
        self.bc["corners"][idx] = [p[0], p[1]]
        self.bc_save()
        self.hint("放块区域角 %d = (%.1f, %.1f) mm" % (idx + 1, p[0] / 10.0, p[1] / 10.0))

    def bc_grid(self):
        c0, c1 = self.bc["corners"]
        if c0 is None or c1 is None:
            raise OpError("先把夹爪点动到放块区域的两个对角，分别按「角 1」「角 2」")
        if abs(c0[0] - c1[0]) < BC_MIN_SPAN_10 or abs(c0[1] - c1[1]) < BC_MIN_SPAN_10:
            raise OpError("两个角在 X、Y 方向都要至少相距 30 mm")
        n = BC_GRID
        pts = []
        for j in range(n):
            y = c0[1] + (c1[1] - c0[1]) * j / (n - 1.0)
            row = [c0[0] + (c1[0] - c0[0]) * i / (n - 1.0) for i in range(n)]
            if j % 2:
                row.reverse()            # 蛇形走，少走回头路
            pts += [(int(round(x)), int(round(y))) for x in row]
        # 先走 4 个角：夹回修正用的映射一开始就覆盖整个区域（内插），不靠外推
        corners = [pts[0], pts[n - 1], pts[-1], pts[-n]] if n % 2 == 0 else [pts[0], pts[n - 1], pts[-n], pts[-1]]
        return corners + [p for p in pts if p not in corners]

    # ---- 人在照片上标点：自动找块只做预填，可以回看、改点，再重新拟合
    def _bc_size(self, size=None):
        return 20 if str(self.bc.get("size", 40) if size is None else size) == "20" else 40

    def _bc_prefix(self, size=None):
        return "bc20" if self._bc_size(size) == 20 else "bc"

    def _bc_session_path(self, size=None):
        return self.out_dir + ("/bc_session_20.json" if self._bc_size(size) == 20 else "/bc_session.json")

    def op_bc_size(self, size=40):
        if self.bc["state"] in ("running", "paused"):
            raise OpError("放块标定进行中：先停止再切换尺寸")
        sz = self._bc_size(size)
        prev_corners = [list(c) if c is not None else None for c in self.bc["corners"]]
        self.bc["size"] = sz
        self.bc.update({"state": "idle", "i": 0, "n": 0, "results": [], "msg": "", "pause_req": False})
        self.bc_load(sz, fallback_corners=prev_corners)
        self.hint("已切换到 %dmm 放块标定（沿用角点，拿 %dmm 方块按 %dmm「闭合」后点「开始」）" % (sz, sz, sz))

    def bc_save(self):
        try:
            os.makedirs(self.out_dir, exist_ok=True)
            path = self._bc_session_path()
            tmp = path + ".tmp"
            with open(tmp, "w", encoding="utf-8") as f:
                json.dump({"size": self._bc_size(), "corners": self.bc["corners"], "results": self.bc["results"]},
                          f, ensure_ascii=False)
            os.replace(tmp, path)
        except Exception as e:
            self.log("bc save fail", e)

    def bc_load(self, size=None, fallback_corners=None):
        sz = self._bc_size(size)
        self.bc["size"] = sz
        j = None
        try:
            with open(self._bc_session_path(sz), encoding="utf-8") as f:
                j = json.load(f)
        except Exception:
            j = None
        corners = j.get("corners") if j else None
        if (isinstance(corners, list) and len(corners) == 2
                and all(c is None or (isinstance(c, list) and len(c) == 2) for c in corners)):
            self.bc["corners"] = [list(c) if c is not None else None for c in corners]
        elif sz == 20 and fallback_corners:
            self.bc["corners"] = [list(c) if c is not None else None for c in fallback_corners]
        elif sz == 20:
            try:
                with open(self._bc_session_path(40), encoding="utf-8") as f40:
                    c40 = json.load(f40).get("corners")
                if isinstance(c40, list) and len(c40) == 2:
                    self.bc["corners"] = [list(c) if c is not None else None for c in c40]
            except Exception:
                pass
        res = (j.get("results") or []) if j else []
        if res:
            self.bc.update({"results": res, "state": "loaded", "i": len(res), "n": len(res),
                            "msg": "上次 %dmm 放块标定的 %d 张照片：可以回看改点、重新拟合" % (sz, len(res))})
        else:
            self.bc.update({"results": [], "state": "idle", "i": 0, "n": 0, "msg": ""})

    def _bc_point(self, id):
        for r in self.bc["results"]:
            if r["id"] == int(id):
                return r
        raise OpError("没有第 %s 点" % id)

    def op_bc_mark(self, id, x, y):
        r = self._bc_point(id)
        if r.get("problem") and r["problem"] != "没找到块":
            raise OpError("第 %d 点放下时滑得太多（%s），不参与标定" % (r["id"], r["problem"]))
        x, y = float(x), float(y)
        if not (0 <= x < self.cam_w and 0 <= y < self.cam_h):
            raise OpError("点在照片外")
        if r.get("grab_px") is not None and not r.get("retried"):
            r["grab_px"] = [x, y]        # 夹回时用的也是这张照片
        r["px"] = [round(x, 2), round(y, 2)]
        r["manual"] = True
        self.bc_save()
        self.hint("第 %d 点已改为 (%.1f, %.1f)；都改完按「重新拟合」" % (r["id"], x, y))

    def op_bc_auto(self, id):
        r = self._bc_point(id)
        if r.get("auto_px") is None:
            raise OpError("第 %d 点没有自动结果" % r["id"])
        self.op_bc_mark(r["id"], *r["auto_px"])
        r["manual"] = False
        self.bc_save()

    def op_bc_refit(self):
        if self.bc["state"] in ("running", "paused"):
            raise OpError("放块标定还在进行：走完或停止后再重新拟合")
        if not self.bc["results"]:
            raise OpError("还没有放块照片")
        self._bc_fit()
        self.bc_save()

    def op_bc_start(self, size=None):
        if self.bc["state"] in ("running", "paused"):
            raise OpError("放块标定已经在进行")
        if size is not None:
            self.op_bc_size(size)
        sz = self._bc_size()
        d = self.d
        if d["park_x10"] is None:
            raise OpError("先记录停靠点")
        if d["lift_safe_us"] is None:
            raise OpError("先记录安全高度")
        pick = self.grip_pick_us(sz)
        if pick is None:
            raise OpError("先记录抓取高度（%dmm）" % sz)
        if d["lift_safe_us"] < pick + MIN_LIFT_GAP_US:
            raise OpError("安全高度必须比 %dmm 抓取高度至少高 %d us" % (sz, MIN_LIFT_GAP_US))
        grid = self.bc_grid()
        if self.st["grip"] != self.grip_close_us(sz):
            raise OpError("先把 %d mm 正方体放进夹爪正中，按 %dmm「闭合」夹住" % (sz, sz))
        self.check_route(list(grid) + [(d["park_x10"], d["park_y10"])])
        if not self.st["lim"]:
            self.op_lim(True)            # 放块标定全程开软限位
        self.bc.update({"state": "running", "i": 0, "n": len(grid), "results": [], "msg": "开始", "pause_req": False})
        self.bc_gen = self._bc_run(grid, sz)
        self.hint("%dmm 放块标定开始：共 %d 点" % (sz, len(grid)))

    def op_bc_dry(self):
        """试走：安全高度下依次走放块区域 4 个角再回停靠点，不放块，让人先看会不会碰框架。"""
        if self.bc["state"] in ("running", "paused"):
            raise OpError("放块标定已经在进行")
        d = self.d
        if d["park_x10"] is None or d["lift_safe_us"] is None:
            raise OpError("先记录停靠点和安全高度")
        self.bc_grid()                    # 检查两个角
        c0, c1 = self.bc["corners"]
        route = [(c0[0], c0[1]), (c1[0], c0[1]), (c1[0], c1[1]), (c0[0], c1[1])]
        self.check_route(route + [(d["park_x10"], d["park_y10"])])
        if not self.st["lim"]:
            self.op_lim(True)
        self.bc.update({"state": "running", "i": 0, "n": len(route) + 1, "msg": "试走", "pause_req": False})
        self.bc_gen = self._bc_dry(route)
        self.hint("试走开始：安全高度下走 4 个角再回停靠点，不放块。发现要碰框架就按停止，紧急时直接断 24 V")

    def _bc_dry(self, route):
        park = (self.d["park_x10"], self.d["park_y10"])
        for i, (x10, y10) in enumerate(route + [park]):
            self.bc["i"] = i + 1
            self.go_safe_then(x10, y10)
            yield "试走 %d/%d%s" % (i + 1, len(route) + 1, "（停靠点）" if i == len(route) else "")
        self.bc["state"] = "idle"
        self.hint("试走完成：没碰框架就可以按「开始」")

    def op_bc_pause(self):
        if self.bc["state"] == "running":
            # 只在「拍完照、夹回之前」停：拍照前人动块会弄脏数据点
            self.bc["pause_req"] = not self.bc["pause_req"]
            self.hint("这一点拍完照后暂停，拍照前别碰块" if self.bc["pause_req"] else "已取消暂停")
        elif self.bc["state"] == "paused":
            self.bc["state"] = "running"
            self.hint("放块标定继续")

    def op_bc_stop(self):
        if self.bc_gen is not None:
            self.bc_gen.close()          # 触发 _bc_run 的 finally：升到安全高度
            self.bc_gen = None
        if self.bc["state"] in ("running", "paused"):
            self.bc["state"] = "stopped"
            self.hint("放块标定已停止：块可能还在托盘上，夹爪是张开的")

    def bc_tick(self):
        """主循环每圈调一次：往前走一步（一步最多几秒）。"""
        if self.bc_gen is None or self.bc["state"] != "running":
            return False
        try:
            msg = next(self.bc_gen)
            if msg.startswith(PAUSE):
                msg = msg[len(PAUSE):]
                self.bc["state"] = "paused"
                self.hint(msg)
            self.bc["msg"] = msg
        except StopIteration:
            self.bc_gen = None
        except Exception as e:
            self.bc_gen = None
            self.bc["state"] = "error"
            self.bc["msg"] = str(e)
            self.hint("放块标定中止：%s" % e)
            self.log("bc abort", traceback.format_exc())
            if isinstance(e, LinkError) and "timeout" in str(e):
                try:
                    self.link.write("ST")     # 通信超时：急停锁存，退出重进 app 才能再动
                except Exception:
                    pass
        return True

    def _bc_run(self, grid, sz=40):
        d = self.d
        safe = d["lift_safe_us"]
        pick = self.grip_pick_us(sz) or d["lift_pick_us"]
        prefix = self._bc_prefix(sz)
        park = (d["park_x10"], d["park_y10"])
        done = False
        try:
            self.go_safe_then(*park)
            yield "拍背景照"
            bg = self.grab_photo()
            os.makedirs(self.out_dir, exist_ok=True)
            bg.save("%s/%s_bg.jpg" % (self.out_dir, prefix))
            for i, (x10, y10) in enumerate(grid):
                self.bc["i"] = i + 1
                self.go_safe_then(x10, y10)
                yield "%d/%d 放下" % (i + 1, len(grid))
                self.set_lift(pick)
                self.op_grip(True, size=sz)
                self.sleep_ms(BC_SETTLE_MS)
                self.set_lift(safe)
                self.go_safe_then(*park)
                yield "%d/%d 拍照" % (i + 1, len(grid))
                photo = self.grab_photo()
                path = "%s/%s_%02d.jpg" % (self.out_dir, prefix, i + 1)
                photo.save(path)
                photo.save("%s/%s_last.jpg" % (self.out_dir, prefix))
                res = bd.find_block(bg, photo, self.cam_w, self.cam_h)
                r = {"id": i + 1, "x10": x10, "y10": y10, "photo": path,
                     "px": None if res is None else [round(res[0], 2), round(res[1], 2)],
                     "area": None if res is None else res[2]}
                r["auto_px"] = r["px"]
                target, problem = self.bc_regrip_target(r)
                r["problem"] = problem
                self.bc["results"].append(r)
                self.bc_save()
                self.log("bc point", sz, i + 1, x10, y10, res, "regrip", target, problem)
                if problem:
                    r["px"] = None               # 这一点不参与拟合
                if problem or self.bc["pause_req"]:
                    # 照片已经拍完、数据点已记下，这时候人动块不影响标定
                    self.bc["pause_req"] = False
                    why = ("第 %d 点%s" % (i + 1, problem)) if problem else "第 %d 点照片已拍，已暂停" % (i + 1)
                    yield PAUSE + why + "：" + BC_HELP
                    target = None
                    while self.st["grip"] != self.grip_close_us(sz):
                        yield "%d/%d 重新拍照找块" % (i + 1, len(grid))
                        res2 = bd.find_block(bg, self.grab_photo(), self.cam_w, self.cam_h)
                        target, p2 = self.bc_regrip_target({"x10": x10, "y10": y10,
                                                            "px": None if res2 is None else [res2[0], res2[1]]})
                        self.log("bc retry", sz, i + 1, res2, target, p2)
                        if not p2:
                            break
                        target = None
                        yield PAUSE + "还是" + p2 + "：" + BC_HELP
                    if target is None:
                        continue                 # 人已经把块放进夹爪并闭合（regrip=None → 下一点偏心为 0）
                    r["grab_px"] = [res2[0], res2[1]]
                    r["retried"] = True
                else:
                    r["grab_px"] = r["px"]
                r["regrip"] = list(target)
                self.bc_save()
                yield "%d/%d 夹回" % (i + 1, len(grid))
                self.go_safe_then(*target)
                self.set_lift(pick)
                self.op_grip(False, size=sz)
                self.sleep_ms(BC_SETTLE_MS)
                self.set_lift(safe)
            self.go_safe_then(*park)
            yield "拟合"
            self._bc_fit()
            done = True
        finally:
            if not done:
                try:
                    self.set_lift(safe)
                except Exception:
                    pass

    @staticmethod
    def bc_chain(results, skip=()):
        """把本轮数据整理成方程。块在夹爪里的偏心夹起后保持不变，所以相邻两次放下的块位置之差
        = 天车从「上次夹回的位置」走到「这次放置点」的距离（加放下时的小滑动），这和映射准不准无关：
          链接 j：f(p_j) - f(上点夹回时的块像素) = P_j - T_{j-1}
          锚点 j：f(p_j) = P_j（第一点，或人刚把块放进夹爪正中，偏心为 0）"""
        anchors, links = [], []
        prev = None
        for r in results:
            if r["px"] is not None and r["id"] not in skip:
                if prev is None or prev.get("regrip") is None:
                    anchors.append((r["id"], r["px"], (r["x10"], r["y10"])))
                elif prev.get("grab_px") is not None:
                    links.append((r["id"], r["px"], prev["grab_px"],
                                  (r["x10"] - prev["regrip"][0], r["y10"] - prev["regrip"][1])))
            prev = r
        return anchors, links

    @staticmethod
    def fit_chain(anchors, links, homog):
        """最小二乘求 像素 -> 机器坐标(0.1 mm)：仿射（线性，一步）或单应（高斯牛顿）。返回 (f, 各方程残差)。"""
        pts = [a[1] for a in anchors] + [l[1] for l in links] + [l[2] for l in links]
        u0 = sum(p[0] for p in pts) / len(pts)
        v0 = sum(p[1] for p in pts) / len(pts)

        def F(q, p):
            u, v = (p[0] - u0) / 100.0, (p[1] - v0) / 100.0
            w = 1.0 + q[6] * u + q[7] * v
            return (q[0] * u + q[1] * v + q[2]) / w, (q[3] * u + q[4] * v + q[5]) / w

        def res(q):
            out = []
            for _, p, m in anchors:
                x, y = F(q, p)
                out += [x - m[0], y - m[1]]
            for _, p, g, d in links:
                x1, y1 = F(q, p)
                x0, y0 = F(q, g)
                out += [x1 - x0 - d[0], y1 - y0 - d[1]]
            return out
        q = [0.0] * 8
        # 先两步仿射（线性，一步就到），再放开透视两项做高斯牛顿（从 0 开始透视项的导数是 0）
        for it in range(12 if homog else 2):
            npar = 8 if it >= 2 else 6
            r0 = res(q)
            cols = []
            for k in range(npar):
                h = 1e-6 if k >= 6 else 1e-3
                q2 = list(q)
                q2[k] += h
                cols.append([(a - b) / h for a, b in zip(res(q2), r0)])
            jtj = [[sum(x * y for x, y in zip(cols[i], cols[j])) for j in range(npar)] for i in range(npar)]
            jtr = [-sum(x * y for x, y in zip(cols[i], r0)) for i in range(npar)]
            dq = cm._solve(jtj, jtr)
            for k in range(npar):
                q[k] += dq[k]
            if it >= 2 and max(abs(x) for x in dq[:6]) < 1e-3:
                break
        r0 = res(q)
        per = [math.hypot(r0[2 * i], r0[2 * i + 1]) for i in range(len(r0) // 2)]
        return (lambda u, v: F(q, (u, v))), per

    def bc_map(self, results, min_pts=BC_FIX_MIN_PTS, skip=()):
        """用本轮自己的数据求映射（不用旧标定）。返回 (f, 各方程残差, ids) 或 None。"""
        anchors, links = self.bc_chain(results, skip)
        used = [r for r in results if r["px"] is not None and r["id"] not in skip]
        if not anchors or len(anchors) + len(links) < min_pts:
            return None
        xs = [r["x10"] for r in used]
        ys = [r["y10"] for r in used]
        if max(xs) - min(xs) < BC_MIN_SPAN_10 or max(ys) - min(ys) < BC_MIN_SPAN_10:
            return None
        try:
            f, per = self.fit_chain(anchors, links, homog=len(anchors) + len(links) >= BC_HOMOG_PTS)
        except ValueError:
            return None
        return f, per, [a[0] for a in anchors] + [l[0] for l in links]

    def bc_block_pos(self, results, f):
        """每点放下时块的位置（0.1 mm）= 放置点 + 块在夹爪里的偏心（上点夹回时块位置 - 夹回位置）。"""
        out, prev = {}, None
        for r in results:
            ox = oy = 0.0
            if prev is not None and prev.get("regrip") is not None and prev.get("grab_px") is not None:
                ax, ay = f(*prev["grab_px"])
                ox, oy = ax - prev["regrip"][0], ay - prev["regrip"][1]
            out[r["id"]] = (r["x10"] + ox, r["y10"] + oy)
            prev = r
        return out

    def bc_regrip_target(self, r):
        """块放下后常会偏一点，偏心会一次次累积。夹回时按照片里块的实际位置去夹，偏心就清零。
        返回 ((x10, y10), None) 或 (None, 问题说明)。本轮数据还拟合不出映射时就回原放置点夹。"""
        if r["px"] is None:
            return None, "没找到块"
        results = self.bc["results"]
        skip = [q["id"] for q in results if q.get("area") is not None and q["area"] < 640]
        m = self.bc_map(results, skip=skip)
        # 若少数异常点拉高了残差，自动剔除最多 3 个最差离群点再拟合，避免整轮退化为盲夹
        for _ in range(3):
            if m is None:
                break
            rms = math.sqrt(sum(e * e for e in m[1]) / len(m[1]))
            if rms <= BC_FIX_MAX_RMS_10:
                break
            ids = m[2]
            if len(ids) <= BC_FIX_MIN_PTS + 1:
                m = None
                break
            worst_idx = max(range(len(m[1])), key=lambda i: m[1][i])
            if ids[worst_idx] == results[0]["id"]:
                m = None
                break
            skip.append(ids[worst_idx])
            m = self.bc_map(results, skip=skip)
        if m is None or math.sqrt(sum(e * e for e in m[1]) / len(m[1])) > BC_FIX_MAX_RMS_10:
            return (r["x10"], r["y10"]), None
        tx, ty = m[0](*r["px"])
        tx, ty = int(round(tx)), int(round(ty))
        dist = math.hypot(tx - r["x10"], ty - r["y10"])
        r["fix_mm"] = round(dist / 10.0, 1)
        if dist > BC_MAX_FIX_10:
            return None, "块偏了 %.1f mm" % (dist / 10.0)
        xlo, xhi, ylo, yhi = self.limits()
        if not (xlo <= tx <= xhi and ylo <= ty <= yhi):
            return None, "块偏到限位外"
        return (tx, ty), None

    @staticmethod
    def _bc_mixed(results, key, rounds=4):
        """逐点在「放置点」和「链式估计」里挑：用其余点拟合，预测这一点，离哪个近用哪个。
        从全用放置点开始迭代到不再变化。返回 {id: (x10, y10)}。"""
        rs = [r for r in results if r.get(key) is not None]
        choice = {r["id"]: (r["x10"], r["y10"]) for r in results}
        cands = {r["id"]: [(r["x10"], r["y10"])] + ([tuple(r["block10"])] if r.get("block10") else [])
                 for r in results}
        if len(rs) <= cm.MIN_POINTS:
            return choice
        for _ in range(rounds):
            changed = False
            for r in rs:
                others = [q for q in rs if q is not r]
                try:
                    mat = cm.fit_homography([tuple(q[key]) for q in others],
                                            [(choice[q["id"]][0] / 10.0, choice[q["id"]][1] / 10.0) for q in others])
                    px, py = cm.project(mat, tuple(r[key]))
                except ValueError:
                    return choice
                pick = min(cands[r["id"]], key=lambda c: math.hypot(c[0] / 10.0 - px, c[1] / 10.0 - py))
                if pick != choice[r["id"]]:
                    choice[r["id"]] = pick
                    changed = True
            if not changed:
                break
        return choice

    def _bc_best(self, results, key, slipped, have_chain):
        """三种机器坐标各拟合一次（含剔离群），返回留一误差最小的 (fit, good, dropped, 名字, mach) 或 None。"""
        best = None
        cands = [("placed", {r["id"]: (r["x10"], r["y10"]) for r in results}, [])]
        if have_chain:
            cands.append(("chain", {r["id"]: tuple(r["block10"]) for r in results}, list(slipped)))
            cands.append(("mixed", self._bc_mixed(results, key), []))
        for name, mach, skip in cands:
            cand = self._bc_fit_one(results, mach, key, skip)
            if cand and (best is None or cand[0]["loo_rms_mm"] < best[0]["loo_rms_mm"]):
                best = cand + (name, mach)
        return best

    @staticmethod
    def _bc_fit_one(results, mach, key, dropped):
        """一组像素/机器坐标拟合并剔离群（最多剔到 4 个）。返回 (fit, good, dropped) 或 None。"""
        good = [r for r in results if r.get(key) is not None and r["id"] not in dropped]
        dropped = list(dropped) + [r["id"] for r in results if r.get(key) is None and r["id"] not in dropped]
        while True:
            if len(good) < BC_MIN_GOOD:
                return None
            fit = cm.summarise([tuple(r[key]) for r in good],
                               [(mach[r["id"]][0] / 10.0, mach[r["id"]][1] / 10.0) for r in good])
            loo = fit["loo_mm"]
            med = sorted(loo)[len(loo) // 2]
            k = max(range(len(loo)), key=lambda i: loo[i])
            if loo[k] > max(3.0, 3 * med) and len(good) > BC_MIN_GOOD and len(dropped) < 4:
                dropped.append(good.pop(k)["id"])        # 剔除离群点（块被碰歪、找错）
                continue
            return fit, good, dropped

    def _bc_fit(self):
        results = self.bc["results"]
        # 先用链式方程求映射，剔除放下时滑得多的点（它那条链接残差大），
        # 再把每点的机器坐标定为「放置点 + 块在夹爪里的偏心」，累积偏心就不会混进标定
        slipped = []
        m = None
        while True:
            m = self.bc_map(results, min_pts=BC_MIN_GOOD, skip=slipped)
            if m is None or len(slipped) >= 4:
                break
            per, ids = m[1], m[2]
            med = sorted(per)[len(per) // 2]
            k = max(range(len(per)), key=lambda i: per[i])
            if per[k] <= max(30.0, 3 * med):
                break
            slipped.append(ids[k])
        pos = self.bc_block_pos(results, m[0]) if m else {r["id"]: (r["x10"], r["y10"]) for r in results}
        for r in results:
            r["block10"] = [round(pos[r["id"]][0], 1), round(pos[r["id"]][1], 1)]
        # 机器坐标三种都试，按留一误差选：放置点本身 / 链式估计的块位置 / 逐点二选一（mixed）。
        # 12-06 第二轮实测：链式估计在夹回重放之后的点上会错 13~23 mm（好点被当离群剔掉），
        # 前面的点链式又比放置点准，所以逐点挑和其余点拟合结果更吻合的那个。
        best = self._bc_best(results, "px", slipped, m is not None)
        if best is None:
            self.bc["state"] = "error"
            raise OpError("找到物块的点不够 %d 个：检查块和托盘颜色是否太接近，或在照片上手动标点" % BC_MIN_GOOD)
        fit, good, dropped, positions, mach = best
        # 自动找块（看得到的整个轮廓的重心）也单独拟合一份，给用同样方法找块的抓取程序用
        auto = self._bc_best([dict(r, px=r.get("auto_px")) for r in results], "px", slipped, m is not None)
        d = self.d
        sz = self._bc_size()
        pts_list = [{"id": r["id"], "machine_x10": int(round(mach[r["id"]][0])),
                     "machine_y10": int(round(mach[r["id"]][1])), "placed_x10": r["x10"],
                     "placed_y10": r["y10"], "pixel": r["px"], "refined": True,
                     "via": "block%d" % sz, "photo": r["photo"]} for r in good]
        fit_meta = dict(fit, method="block%d" % sz, dropped=dropped, positions=positions,
                        manual=sum(1 for r in good if r.get("manual")))
        fit_auto = None if auto is None else dict({k: auto[0][k] for k in (
            "matrix", "fit_rms_mm", "fit_max_mm", "loo_rms_mm", "loo_max_mm")},
            positions=auto[3], points=len(auto[1]), dropped=auto[2])
        if sz == 20:
            d["points_20"] = pts_list
            d["fit_20"] = fit_meta
            d["fit_auto_20"] = fit_auto
        else:
            old = [p for p in d["points"] if p.get("via") != "block40"]
            if old:
                d["dot_points_backup"] = old            # 对点标定的点留作后备
            d["points"] = pts_list
            refit(d)
            d["fit"]["method"] = "block40"
            d["fit"]["dropped"] = dropped
            d["fit"]["positions"] = positions
            d["fit"]["manual"] = fit_meta["manual"]
            d["fit_auto"] = fit_auto
        self.save()
        self.bc["state"] = "done"
        saved_fit = d["fit_20"] if sz == 20 else d["fit"]
        self.hint("%dmm 放块标定完成：留一误差 %.1f mm（最大 %.1f），剔除 %s" % (
            sz, saved_fit["loo_rms_mm"], saved_fit["loo_max_mm"], dropped or "无"))

    OPS = {"jog": op_jog, "lift": op_lift, "lift_limit": op_lift_limit, "grip": op_grip, "grip_adj": op_grip_adj, "grip_save": op_grip_save, "grip_save_slot": op_grip_save_slot, "size_split": op_size_split, "lim": op_lim, "limit": op_limit, "zero": op_zero,
           "turn": op_turn,
           "park": op_park, "drop": op_drop, "safe": op_safe, "pick": op_pick,
           "rec": op_rec, "tap": op_tap, "confirm": op_confirm, "cancel": op_cancel,
           "undo": op_undo, "test": op_test, "go_park": op_park_now, "go_home": op_go_home,
           "bc_size": op_bc_size, "bc_mark": op_bc_mark, "bc_auto": op_bc_auto, "bc_refit": op_bc_refit,
           "bc_corner": op_bc_corner, "bc_start": op_bc_start, "bc_dry": op_bc_dry, "bc_pause": op_bc_pause, "bc_stop": op_bc_stop}

    def run(self, name, args):
        fn = self.OPS.get(name)
        if fn is None:
            raise OpError("未知操作 %s" % name)
        allowed = ("bc_pause", "bc_stop", "bc_mark", "bc_auto") + (("grip",) if self.bc["state"] == "paused" else ())
        if self.bc["state"] in ("running", "paused") and name not in allowed:
            raise OpError("放块标定进行中：先停止再做别的")
        self.log("op", name, args)
        return fn(self, **(args or {}))

    # ------------------------------------------------------------ 给网页的状态
    def state(self):
        d, st = self.d, self.st
        fit = d.get("fit") or {}
        loo = fit.get("loo_mm") or []
        pts = []
        for i, p in enumerate(d["points"]):
            pts.append({"id": p["id"], "x": p["machine_x10"] / 10.0, "y": p["machine_y10"] / 10.0,
                        "px": p["pixel"], "lift_us": p.get("lift_us"),
                        "loo_mm": round(loo[i], 2) if i < len(loo) else None})
        pos = self.link.pos
        return {
            "pos": None if pos is None else {"x": pos[0] / 10.0, "y": pos[1] / 10.0, "slot": pos[2]},
            "alive": self.link.alive(),
            "lift": st["lift"], "lift_lo": st["lift_lo"], "lift_hi": st["lift_hi"],
            "rec_lift_max": self.rec_lift_max(),
            "grip": st["grip"], "grip_open_us": self.grip_open_us(), "grip_by_size": self.grip_by_size(),
            "size_split_mm": self.size_split_mm(), "lim": st["lim"], "hint": st["hint"],
            "limits": [v / 10.0 for v in self.limits()], "user_limits": bool(d.get("user_limits")),
            "pending": st["pending"] is not None, "photo_seq": st["photo_seq"],
            "tap": st["tap"], "refined": st["refined"], "test": st["test"],
            "park": None if d["park_x10"] is None else [d["park_x10"] / 10.0, d["park_y10"] / 10.0],
            "drop": None if d["drop_x10"] is None else [d["drop_x10"] / 10.0, d["drop_y10"] / 10.0],
            "safe_us": d["lift_safe_us"], "pick_us": d["lift_pick_us"],
            "points": pts,
            "fit": None if "matrix" not in fit else {
                "fit_rms_mm": round(fit["fit_rms_mm"], 2), "fit_max_mm": round(fit["fit_max_mm"], 2),
                "loo_rms_mm": None if fit.get("loo_rms_mm") is None else round(fit["loo_rms_mm"], 2),
                "loo_max_mm": None if fit.get("loo_max_mm") is None else round(fit["loo_max_mm"], 2)},
            "fit_20": None if "matrix" not in (d.get("fit_20") or {}) else {
                "fit_rms_mm": round(d["fit_20"]["fit_rms_mm"], 2), "fit_max_mm": round(d["fit_20"]["fit_max_mm"], 2),
                "loo_rms_mm": None if d["fit_20"].get("loo_rms_mm") is None else round(d["fit_20"]["loo_rms_mm"], 2),
                "loo_max_mm": None if d["fit_20"].get("loo_max_mm") is None else round(d["fit_20"]["loo_max_mm"], 2),
                "points": len(d.get("points_20") or [])},
            "camera": [self.cam_w, self.cam_h],
            "bc": {"state": self.bc["state"], "size": self._bc_size(), "i": self.bc["i"], "n": self.bc["n"], "msg": self.bc["msg"],
                   "pause_req": self.bc["pause_req"],
                   "corners": [None if c is None else [c[0] / 10.0, c[1] / 10.0] for c in self.bc["corners"]],
                   "results": [{"id": r["id"], "x": r["x10"] / 10.0, "y": r["y10"] / 10.0, "px": r["px"],
                                "auto_px": r.get("auto_px"), "manual": bool(r.get("manual")),
                                "problem": r.get("problem")}
                               for r in self.bc["results"]]},
            "method": fit.get("method"),
        }
