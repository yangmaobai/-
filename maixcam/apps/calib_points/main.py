#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
对点标定  ——  建立「相机像素 → 天车坐标」的换算，并记录投放孔与升降高度

  相机 --UART0(A28/A29)--> STM32 (f103_remote 固件，ASCII 指令，见 stm32_link.py)

  用法（每次开机先把天车对到托盘上的零点标记，再在 super_remote 里按 ZERO，或本 app 的 ZERO 连按两下）:
    1. 点动到画面外的空位 -> 「设停靠点」（拍照时夹爪停在这里，不挡画面）
    2. 升降调到不会碰物块的高度 -> 「记录安全高度」
    3. 托盘上贴 6~9 个深色圆点（分散到托盘四角和中间）。对每个点:
         点动到圆点正上方 -> 降到夹爪尖刚碰到圆点（升降没降下去时「记录点」会被拒）-> 「记录点」
         app 自动: 抬到安全高度 -> 回停靠点 -> 拍照 -> 你在照片上点圆点 -> 确认
    4. 点满 6 个以上，右侧显示留一法误差（mm），建议做满 9 个（3x3 铺满托盘）。误差大的点用「撤销末点」重做
    5. 点动到投放孔正上方 ->「记录投放孔」；降到刚好夹住托盘上的物块 ->「记录抓取高度」
    6. 「测试」: 在实时画面上点任意位置，夹爪会过去并降到抓取高度，用来目视检查

  数据保存在 /root/sorting/calib/machine_calib.json，照片在同目录。
  不修改 super_remote / servo_remote，也不改 STM32 固件参数。
"""

import json
import os
import traceback

from maix import app, camera, display, image, pinmap, time, touchscreen, uart

import calib_math as cm
import lift_math as lmath
from stm32_link import LinkError, Stm32Link

UART_DEV = "/dev/ttyS0"
BAUD = 115200
CAM_W, CAM_H = 640, 480
OUT_DIR = "/root/sorting/calib"
DATA_PATH = OUT_DIR + "/machine_calib.json"
LOG = "/root/calib_points.log"

# 升降（CH2，180° 舵机，脉宽越小越低，与 servo_remote 的 LOWER 方向一致）
LIFT_MIN_US = 1100          # 12-05 用户实测 1300 还没降到底，下限改 1100
LIFT_MAX_US = 1700
LIFT_STEP_US = 10
SLEW_US_PER_MS = 2          # 固件 SV_SLEW：每毫秒最多变 2 us
GRIP_OPEN_US = 1900
GRIP_CLOSE_US = 1300

STEPS_10 = (5, 20, 100)     # 点动步长 0.5 / 2 / 10 mm（单位 0.1 mm）
HEART_MS = 1000             # MD 模式 3 s 无指令会自动停机，按 1 s 发心跳
POS_MS = 600
DRAW_MS = 120
TAP_RADIUS = 24             # 照片上点选后，在这个半径内找圆点中心

# 按住移动: 连发 JX/JY 相对步（不用 JGX 连续点动——固件按时间估算 JG 的位置，
# 标定点坐标会偏几 mm，回停靠点后误差还会带进下一个点，2026-11-29 实测留一误差 9.4 mm）
DIR_KEYS = ("X-", "X+", "Y-", "Y+")
LIFT_KEYS = ("LIFT-", "LIFT+")
HOLD_MS = 150               # 按住多久转为连续移动
HOLD_CHUNKS_10 = (20, 20, 20, 50, 50)   # 按住时前几步 2 mm、再 5 mm，之后每步 HOLD_FAST_10
HOLD_FAST_10 = 100
JOG_SETTLE_MS = 120         # 每步 DONE 后再等一会儿: 固件等待时间没算加减速，防止下一步叠在没走完的上一步上
CONFIRM_MS = 2000           # 记录类按键要在 2 s 内连按两下，防止误触覆盖
LIFT_HOLD_MS = 350          # 升降按住多久开始连续微调；短按（松手早于此）= 一次升到顶 / 降到底
LIFT_REPEAT_MS = 100        # 连续微调时每 100 ms 走一格（10 us）

_ticks = getattr(time, "ticks_ms", None)


def now_ms():
    return int(_ticks()) if _ticks is not None else int(time.time_s() * 1000)


def log(*a):
    try:
        with open(LOG, "a", encoding="utf-8") as f:
            # 每行带毫秒时间戳：11-30 排查「坐标变了电机没转」时日志看不出断联间隔
            f.write("%d " % now_ms() + " ".join(str(x) for x in a) + "\n")
    except Exception:
        pass


def hit(x, y, r):
    return r[0] <= x < r[0] + r[2] and r[1] <= y < r[1] + r[3]


def grid_row(y, h, n, W, g=6):
    w = (W - g * (n + 1)) // n
    return [(g + i * (w + g), y, w, h) for i in range(n)]


# ---------------------------------------------------------------- 数据
def empty_data():
    return {"version": 1, "camera": [CAM_W, CAM_H], "points": [], "park_x10": None,
            "park_y10": None, "drop_x10": None, "drop_y10": None,
            "lift_safe_us": None, "lift_pick_us": None, "fit": None,
            "lift_points": [], "lift": None,
            "note": "machine units are 0.1 mm, relative to the ZERO mark set at each power-on"}


def load_data():
    try:
        with open(DATA_PATH, encoding="utf-8") as f:
            d = json.load(f)
        base = empty_data()
        base.update(d)
        return base
    except Exception:
        return empty_data()


def save_data(d):
    os.makedirs(OUT_DIR, exist_ok=True)
    tmp = DATA_PATH + ".tmp"
    with open(tmp, "w", encoding="utf-8") as f:
        json.dump(d, f, ensure_ascii=False, indent=2)
        f.flush()
        os.fsync(f.fileno())     # 设备脏页 30 s 才落盘，断电会丢（11-29 app.info 就是这么坏的）
    os.replace(tmp, DATA_PATH)
    try:
        os.sync()
    except Exception:
        pass


REC_LIFT_SLACK_US = 30      # 记录点时升降最多比 PICK（或升降下限）高这么多
NEAR_XY_10 = 100            # PARK 与 DROP 至少相距 10 mm


def rec_lift_max(d, st):
    """记录标定点时允许的最高升降脉宽：要降到指尖碰到圆点，避免高处目测的视差。"""
    if d.get("lift_pick_us") is not None:
        return d["lift_pick_us"] + REC_LIFT_SLACK_US
    return st["lift_lo"] + 2 * REC_LIFT_SLACK_US


def near_xy(p, x10, y10):
    return x10 is not None and y10 is not None and abs(p[0] - x10) < NEAR_XY_10 and abs(p[1] - y10) < NEAR_XY_10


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


def pixel_to_machine10(d, px, py):
    fit = d.get("fit") or {}
    if "matrix" not in fit:
        return None
    x, y = cm.project(fit["matrix"], (px, py))
    return int(round(x * 10)), int(round(y * 10))


# ---------------------------------------------------------------- 图像
def refine_on_image(img, x, y):
    """在 (x,y) 附近找深色圆点中心；失败返回 None（照片上的点选仍可用）。"""
    r = TAP_RADIUS
    x0 = max(0, int(x) - r)
    y0 = max(0, int(y) - r)
    w = min(CAM_W, int(x) + r + 1) - x0
    h = min(CAM_H, int(y) + r + 1) - y0
    try:
        crop = img.crop(x0, y0, w, h)
        gray = crop.to_format(image.Format.FMT_GRAYSCALE).to_bytes()
        res = cm.refine_dot(gray, w, h, x - x0, y - y0, radius=r)
    except Exception as e:
        log("refine fail", e)
        return None
    if res is None:
        return None
    return (res[0] + x0, res[1] + y0)


def fresh_frame(cam, n=4):
    img = None
    for _ in range(n):
        img = cam.read()
    return img


# ---------------------------------------------------------------- 主程序
def main():
    log("=== calib_points start ===")
    pinmap.set_pin_function("A28", "UART0_TX")
    pinmap.set_pin_function("A29", "UART0_RX")
    disp = display.Display()
    W, H = disp.width(), disp.height()
    ts = touchscreen.TouchScreen()
    cam = camera.Camera(CAM_W, CAM_H)
    link = Stm32Link(uart.UART(UART_DEV, BAUD), now_ms, time.sleep_ms)
    link.log = log
    time.sleep_ms(300)

    d = load_data()
    st = {"page": "jog", "step": 1, "lift": 1500, "grip": None, "hint": "",
          "photo": None, "tap": None, "refined": None, "pending": None,
          "zero_t": 0, "test_target": None, "lim": True, "lift_h": 30,
          "lift_lo": LIFT_MIN_US, "lift_hi": LIFT_MAX_US}
    if (d.get("lift") or {}).get("ok"):      # 升降已标定: 用拟合出的安全脉宽范围
        st["lift_lo"], st["lift_hi"] = d["lift"]["us_safe_min"], d["lift"]["us_safe_max"]

    def hint(s):
        st["hint"] = s
        log("hint", s)

    # 上电: EN 清除 super_remote 退出时发的 ST 锁存；MD 手动模式；软限位开
    for c in ("EN", "MD", "LM1"):
        try:
            link.command(c, timeout_ms=1000)
        except LinkError as e:
            hint("init %s failed: %s" % (c, e))
    try:
        sv = link.query_sv()
        if sv and sv[1]:
            st["lift"] = sv[1]
        link.query_pos()
    except LinkError as e:
        hint("STM32 no reply, check UART: %s" % e)

    def set_lift(us):
        us = max(st["lift_lo"], min(st["lift_hi"], int(us)))
        delta = abs(us - st["lift"])
        link.servo(2, us)
        time.sleep_ms(int(delta / SLEW_US_PER_MS) + 150)   # 等舵机按斜坡走到位
        st["lift"] = us

    def go_safe_then(x10, y10):
        if d["lift_safe_us"] is None:
            raise LinkError("record SAFE height first")
        set_lift(d["lift_safe_us"])
        link.move_abs(x10, y10)
        link.query_pos()

    # 布局（按 640x480 设计，其他分辨率等比）
    PREV_W, PREV_H = W // 2, H // 2
    rows = [grid_row(PREV_H + 8 + i * 56, 50, 4, W) for i in range(4)]
    B_EXIT = (W - 96, 4, 90, 36)
    B_LIM = (W - 196, 4, 94, 36)     # 软限位开关: 投放孔等在 0~193 / -50~90 mm 之外时临时关掉
    B_LCAL = (W - 296, 4, 94, 36)    # 升降标定页
    LROWS = [grid_row(H - 172 + i * 56, 50, 4, W) for i in range(3)]
    LNAMES = [["-20us", "+20us", "H-5", "H+5"],
              ["H-1", "H+1", "REC", "UNDO"],
              ["FIT", "", "", "BACK"]]
    STRIP = grid_row(H - 46, 42, 3, W)

    last_beat = last_pos = last_draw = 0
    last_logged_pos = None
    was_pressed = False
    names = [["X-", "X+", "Y-", "Y+"],
             ["STEP", "LIFT-", "LIFT+", "GRIP"],
             ["REC", "PARK", "DROP", "PICK"],
             ["SAFE", "UNDO", "TEST", "ZERO"]]
    # 按住类按键: 方向键短按走一步、按住连续走（松手刹车）；升降按住连续调
    hold = {"name": None, "t0": 0, "state": 0, "rep": 0}

    def button_at(x, y):
        if hit(x, y, B_EXIT):
            return "EXIT"
        if hit(x, y, B_LIM):
            return "LIM"
        if hit(x, y, B_LCAL):
            return "LCAL"
        for ri, row in enumerate(rows):
            for ci, r in enumerate(row):
                if hit(x, y, r):
                    return names[ri][ci]
        return None

    confirm = {"name": None, "t": 0}

    def confirmed(name, now):
        """记录类按键: 第一下只提示，2 s 内再按一下才保存。"""
        if confirm["name"] == name and now - confirm["t"] < CONFIRM_MS:
            confirm["name"] = None
            return True
        confirm["name"], confirm["t"] = name, now
        hint("tap %s again to save" % name)
        return False

    def lift_step(name, wait):
        us = st["lift"] + (LIFT_STEP_US if name == "LIFT+" else -LIFT_STEP_US)
        us = max(st["lift_lo"], min(st["lift_hi"], us))
        if us == st["lift"]:
            hint("LIFT limit %d-%d us" % (st["lift_lo"], st["lift_hi"]))
            return
        if wait:
            set_lift(us)
        else:
            link.servo(2, us)       # 连续调时不等斜坡，下一步会接着走
            st["lift"] = us

    def jog_brake():
        """松手、换键、异常或退出时调用。现在按住是逐步 JX/JY（每步等 DONE），不需要刹车指令。"""
        if hold["state"] == 2:
            hold["state"] = 0

    def jog_step(name, d10):
        link.jog(name[0], d10 if name[1] == "+" else -d10)
        time.sleep_ms(JOG_SETTLE_MS)

    def update_hold(cur, now):
        prev, prev_state = hold["name"], hold["state"]
        if cur != prev:
            # 先切换按键状态再发指令: 指令失败(ERR/超时)时不会在下一帧重发
            hold.update({"name": cur, "t0": now, "state": 1 if cur in LIFT_KEYS else 0, "rep": now})
            if prev in LIFT_KEYS and prev_state == 1:
                # 11-30 用户要求：短按 LIFT- 一次降到底、LIFT+ 一次升到顶；按住仍是 10 us 微调
                set_lift(st["lift_hi"] if prev == "LIFT+" else st["lift_lo"])
                hint("LIFT %d us (hold LIFT+/- to fine-tune)" % st["lift"])
            if prev in DIR_KEYS:
                if prev_state == 2:
                    link.query_pos()
                elif prev_state == 0:             # 短按松手 -> 走一步
                    jog_step(prev, STEPS_10[st["step"]])
                    link.query_pos()
            return
        if cur in DIR_KEYS and hold["state"] in (0, 2) and now - hold["t0"] >= HOLD_MS:
            # 按住 -> 一步接一步走（每步等 DONE），松手后最多再走完当前这一步
            if hold["state"] == 0:
                hold["state"], hold["rep"] = 2, 0
            k = hold["rep"]
            hold["rep"] = k + 1
            try:
                jog_step(cur, HOLD_CHUNKS_10[k] if k < len(HOLD_CHUNKS_10) else HOLD_FAST_10)
            except LinkError as e:
                hold["state"] = 3                 # 本次按住不再重试，松手也不补单步
                if "ERR" in str(e):
                    hint("soft limit X 0-193 Y -50-90 mm. tap LIM to unlock" if st["lim"]
                         else "STM32 refused jog")
                else:
                    hint("LINK lost - stopped: %s" % e)
                return
        elif cur in LIFT_KEYS and now - hold["t0"] >= LIFT_HOLD_MS and now - hold["rep"] >= LIFT_REPEAT_MS:
            hold["state"], hold["rep"] = 4, now  # 按住 -> 微调；松手不再一次到底
            lift_step(cur, wait=False)

    while not app.need_exit():
        now = now_ms()
        link.poll()
        x, y, pressed = ts.read()
        tap = pressed and not was_pressed      # 只在按下瞬间触发一次
        was_pressed = pressed
        try:
            if st["page"] == "jog":
                frame = cam.read()
                cur = button_at(x, y) if pressed else None
                update_hold(cur if cur in DIR_KEYS + LIFT_KEYS else None, now)
                if tap and cur not in DIR_KEYS + LIFT_KEYS:
                    name = cur
                    if name == "STEP":
                        st["step"] = (st["step"] + 1) % len(STEPS_10)
                    elif name == "GRIP":
                        st["grip"] = GRIP_CLOSE_US if st["grip"] == GRIP_OPEN_US else GRIP_OPEN_US
                        link.servo(3, st["grip"])
                    elif name in ("PARK", "SAFE", "PICK", "DROP") and not confirmed(name, now):
                        pass
                    elif name == "PARK":
                        p = link.query_pos()
                        if near_xy(p, d.get("drop_x10"), d.get("drop_y10")):
                            raise LinkError("PARK is on top of DROP - move away from the hole first")
                        d["park_x10"], d["park_y10"] = p[0], p[1]
                        save_data(d)
                        hint("PARK = (%.1f, %.1f) mm" % (p[0] / 10.0, p[1] / 10.0))
                    elif name == "SAFE":
                        if d["lift_pick_us"] is not None and st["lift"] <= d["lift_pick_us"] + 50:
                            raise LinkError("SAFE must be >= 50 us above PICK (%s)" % d["lift_pick_us"])
                        d["lift_safe_us"] = st["lift"]
                        save_data(d)
                        hint("SAFE height = %d us" % st["lift"])
                    elif name == "PICK":
                        if d["lift_safe_us"] is not None and st["lift"] >= d["lift_safe_us"] - 50:
                            raise LinkError("PICK must be >= 50 us below SAFE (%s)" % d["lift_safe_us"])
                        d["lift_pick_us"] = st["lift"]
                        save_data(d)
                        hint("PICK height = %d us" % st["lift"])
                    elif name == "DROP":
                        p = link.query_pos()
                        if near_xy(p, d.get("park_x10"), d.get("park_y10")):
                            raise LinkError("DROP is on top of PARK - jog over the drop hole first")
                        d["drop_x10"], d["drop_y10"] = p[0], p[1]
                        save_data(d)
                        hint("DROP = (%.1f, %.1f) mm" % (p[0] / 10.0, p[1] / 10.0))
                    elif name == "UNDO":
                        if d["points"]:
                            d["points"].pop()
                            refit(d)
                            save_data(d)
                            hint("last point removed, %d left" % len(d["points"]))
                    elif name == "ZERO":
                        if now - st["zero_t"] < 2000:
                            link.command("ZH")
                            link.query_pos()
                            st["zero_t"] = 0
                            hint("ZERO set here (calib uses this mark)")
                        else:
                            st["zero_t"] = now
                            hint("press ZERO again within 2 s to confirm")
                    elif name == "REC":
                        if d["park_x10"] is None:
                            raise LinkError("set PARK first")
                        low = rec_lift_max(d, st)
                        if st["lift"] is not None and st["lift"] > low:
                            # 11-30：2~9 号点在 1700（指尖离托盘约 5 cm）对准，目测视差让留一误差到 8 mm
                            raise LinkError("lower the fingertip onto the dot first (lift %d > %d us)"
                                            % (st["lift"], low))
                        p = link.query_pos()
                        st["pending"] = {"machine_x10": p[0], "machine_y10": p[1],
                                         "lift_us": st["lift"]}
                        go_safe_then(d["park_x10"], d["park_y10"])
                        st["photo"] = fresh_frame(cam)
                        st["tap"] = st["refined"] = None
                        st["page"] = "tap"
                        hint("tap the dot on the photo, then OK")
                    elif name == "TEST":
                        if not (d.get("fit") or {}).get("matrix"):
                            raise LinkError("need %d points before TEST" % cm.MIN_POINTS)
                        if d["lift_pick_us"] is None:
                            raise LinkError("record PICK height first")
                        go_safe_then(d["park_x10"], d["park_y10"])
                        st["page"] = "test"
                        st["test_target"] = None
                        hint("tap anywhere: gripper moves there and lowers to PICK")
                    elif name == "LIM":
                        want = not st["lim"]
                        link.command("LM1" if want else "LM0", timeout_ms=1000)
                        st["lim"] = want
                        hint("soft limit ON: X 0-193 Y -50-90 mm" if want
                             else "LIMIT OFF (+-300mm): no end switch, jog slowly!")
                    elif name == "LCAL":
                        st["page"] = "lift"
                        hint("step lift, measure fingertip-to-tray mm, set H, REC")
                    elif name == "EXIT":
                        break
                    if name is not None:
                        time.sleep_ms(60)

            elif st["page"] == "tap":
                frame = None
                if tap:
                    if y >= STRIP[0][1]:
                        if hit(x, y, STRIP[0]) and st["tap"] is not None:
                            px_new = st["refined"] or st["tap"]
                            for q in d["points"]:
                                if (q["pixel"][0] - px_new[0]) ** 2 + (q["pixel"][1] - px_new[1]) ** 2 < 20 ** 2:
                                    raise LinkError("same dot as point %d - use another dot" % q["id"])
                            n = len(d["points"]) + 1
                            os.makedirs(OUT_DIR, exist_ok=True)
                            photo_path = "%s/pt_%02d.jpg" % (OUT_DIR, n)
                            st["photo"].save(photo_path)
                            pt = dict(st["pending"])
                            pt.update({"id": n, "pixel_tap": list(st["tap"]),
                                       "pixel": list(st["refined"] or st["tap"]),
                                       "refined": st["refined"] is not None,
                                       "photo": photo_path})
                            d["points"].append(pt)
                            refit(d)
                            save_data(d)
                            st["page"] = "jog"
                            hint("point %d saved%s" % (n, "" if pt["refined"] else " (dot not found, using tap)"))
                        elif hit(x, y, STRIP[1]):
                            st["tap"] = st["refined"] = None
                        elif hit(x, y, STRIP[2]):
                            st["page"] = "jog"
                            hint("point discarded")
                    else:
                        sx, sy = x * CAM_W / W, y * CAM_H / H
                        st["tap"] = (sx, sy)
                        st["refined"] = refine_on_image(st["photo"], sx, sy)

            elif st["page"] == "lift":
                frame = cam.read()
                if tap:
                    lname = None
                    for ri, row in enumerate(LROWS):
                        for ci, r in enumerate(row):
                            if hit(x, y, r):
                                lname = LNAMES[ri][ci]
                    if lname in ("-20us", "+20us"):
                        set_lift(st["lift"] + (20 if lname == "+20us" else -20))
                    elif lname in ("H-5", "H+5", "H-1", "H+1"):
                        st["lift_h"] = max(0, min(120, st["lift_h"] + int(lname[1:])))
                    elif lname == "REC":
                        d["lift_points"] = [p for p in d["lift_points"] if p[0] != st["lift"]]
                        d["lift_points"].append([st["lift"], st["lift_h"]])
                        d["lift_points"].sort()
                        save_data(d)
                        hint("lift point %d us = %d mm (%d points)" % (st["lift"], st["lift_h"], len(d["lift_points"])))
                    elif lname == "UNDO":
                        if d["lift_points"]:
                            d["lift_points"].pop()
                            save_data(d)
                    elif lname == "FIT":
                        res = lmath.summarise([tuple(p) for p in d["lift_points"]])
                        d["lift"] = res
                        save_data(d)
                        if res["ok"]:
                            st["lift_lo"], st["lift_hi"] = res["us_safe_min"], res["us_safe_max"]
                            hint("fit OK rms %.1f mm, safe %d-%d us" % (res["rms_mm"], res["us_safe_min"], res["us_safe_max"]))
                        else:
                            hint("fit rms %.1f mm > 2: re-measure, range unchanged" % res["rms_mm"])
                    elif lname == "BACK":
                        st["page"] = "jog"

            elif st["page"] == "test":
                frame = cam.read()
                if tap:
                    if y >= STRIP[0][1]:
                        if hit(x, y, STRIP[0]):
                            set_lift(d["lift_safe_us"])
                        elif hit(x, y, STRIP[2]):
                            go_safe_then(d["park_x10"], d["park_y10"])
                            st["page"] = "jog"
                    else:
                        sx, sy = x * CAM_W / W, y * CAM_H / H
                        tgt = pixel_to_machine10(d, sx, sy)
                        st["test_target"] = (sx, sy, tgt)
                        go_safe_then(tgt[0], tgt[1])
                        set_lift(d["lift_pick_us"])
                        hint("target (%.1f, %.1f) mm - check alignment" % (tgt[0] / 10.0, tgt[1] / 10.0))
        except LinkError as e:
            jog_brake()
            msg = str(e)
            if "NOZERO" in msg:
                hint("not zeroed since STM32 power-on: jog to mark, ZERO x2")
            elif msg.startswith("J") and "ERR" in msg and st["lim"]:
                hint("soft limit X 0-193 Y -50-90 mm. tap LIM to unlock")
            else:
                hint("FAIL: %s" % msg)
        except Exception as e:
            jog_brake()
            hint("ERROR: %s" % e)
            log(traceback.format_exc())

        if now - last_beat > HEART_MS:
            last_beat = now
            link.write("?")
        if now - last_pos > POS_MS:
            last_pos = now
            link.write("PS")
        if link.pos != last_logged_pos:
            last_logged_pos = link.pos
            log("pos", link.pos)

        if now - last_draw > DRAW_MS:
            last_draw = now
            disp.show(draw(W, H, st, d, link, frame, rows, B_EXIT, B_LIM, STRIP, PREV_W, PREV_H, B_LCAL, LROWS, LNAMES))
        time.sleep_ms(15)

    jog_brake()
    try:
        link.servo(1, 0)
        if not st["lim"]:
            link.command("LM1", timeout_ms=1000)   # 退出时恢复软限位
        link.command("AT", timeout_ms=1000)   # 12-06：退出后没人发心跳，原固件 3 s 后给驱动器发 0xFC 刹车（驱动器显示异常/欠压）；切到 AT 模式不触发断联停机，下个 app 启动发 EN、MD 恢复
    except Exception:
        pass
    link.stop = True
    log("=== calib_points exit ===")


# ---------------------------------------------------------------- 绘制
def draw(W, H, st, d, link, frame, rows, B_EXIT, B_LIM, STRIP, PREV_W, PREV_H, B_LCAL=None, LROWS=(), LNAMES=()):
    canvas = image.Image(W, H)
    canvas.draw_rect(0, 0, W, H, image.COLOR_BLACK, -1)
    white, gray, green, red, yellow = (image.COLOR_WHITE, image.COLOR_GRAY, image.COLOR_GREEN,
                                       image.COLOR_RED, image.COLOR_YELLOW)
    fit = d.get("fit") or {}
    sx, sy = W / CAM_W, H / CAM_H

    if st["page"] == "jog":
        if frame is not None:
            canvas.draw_image(0, 0, frame.resize(PREV_W, PREV_H))
        k = PREV_W / CAM_W
        for p in d["points"]:
            px, py = p["pixel"]
            canvas.draw_cross(int(px * k), int(py * k), green, 6, 1)
        tx = PREV_W + 8
        pos = link.pos or (0, 0, 0)
        canvas.draw_string(tx, 6, "CALIB", white, 2)
        canvas.draw_string(tx, 44, "X %.1f  Y %.1f mm" % (pos[0] / 10.0, pos[1] / 10.0), white, 1)
        canvas.draw_string(tx, 64, "LIFT %d us  STEP %.1f mm" % (st["lift"], STEPS_10[st["step"]] / 10.0), white, 1)
        canvas.draw_string(tx, 84, "LINK", green if link.alive() else red, 1)
        canvas.draw_string(tx, 104, "points %d" % len(d["points"]), white, 1)
        if fit.get("loo_rms_mm") is not None:
            col = green if fit["loo_max_mm"] < 2.0 else (yellow if fit["loo_max_mm"] < 4.0 else red)
            canvas.draw_string(tx, 124, "LOO err %.2f / max %.2f mm" % (fit["loo_rms_mm"], fit["loo_max_mm"]), col, 1)
        elif fit.get("error"):
            canvas.draw_string(tx, 124, fit["error"][:40], red, 1)
        canvas.draw_string(tx, 144, "SAFE %s  PICK %s us" % (d["lift_safe_us"], d["lift_pick_us"]), gray, 1)
        canvas.draw_string(tx, 164, "PARK %s  DROP %s" % (
            "OK" if d["park_x10"] is not None else "-", "OK" if d["drop_x10"] is not None else "-"), gray, 1)
        canvas.draw_string(tx, 190, st["hint"][:34], yellow, 1)
        canvas.draw_string(tx, 208, st["hint"][34:68], yellow, 1)
        canvas.draw_rect(B_EXIT[0], B_EXIT[1], B_EXIT[2], B_EXIT[3], red, 2)
        canvas.draw_string(B_EXIT[0] + 14, B_EXIT[1] + 10, "EXIT", red, 2)
        if st["lim"]:
            canvas.draw_rect(B_LIM[0], B_LIM[1], B_LIM[2], B_LIM[3], green, 2)
            canvas.draw_string(B_LIM[0] + 8, B_LIM[1] + 12, "LIM ON", green, 1)
        else:
            canvas.draw_rect(B_LIM[0], B_LIM[1], B_LIM[2], B_LIM[3], red, -1)
            canvas.draw_string(B_LIM[0] + 6, B_LIM[1] + 12, "LIM OFF", white, 1)
            canvas.draw_string(tx, 226, "NO SOFT LIMIT - JOG SLOWLY", red, 1)
        if B_LCAL is not None:
            canvas.draw_rect(B_LCAL[0], B_LCAL[1], B_LCAL[2], B_LCAL[3], yellow, 2)
            canvas.draw_string(B_LCAL[0] + 6, B_LCAL[1] + 12, "LIFT CAL", yellow, 1)
        labels = [["X-", "X+", "Y-", "Y+"],
                  ["STEP", "LIFT -", "LIFT +", "GRIP"],
                  ["REC PT", "SET PARK", "REC DROP", "REC PICK"],
                  ["REC SAFE", "UNDO", "TEST", "ZERO x2"]]
        for ri, row in enumerate(rows):
            for ci, r in enumerate(row):
                col = (image.COLOR_BLUE, green, yellow, white)[ri]
                canvas.draw_rect(r[0], r[1], r[2], r[3], col, 2)
                canvas.draw_string(r[0] + 8, r[1] + 16, labels[ri][ci], col, 1)
    elif st["page"] == "lift":
        if frame is not None:
            canvas.draw_image(0, 0, frame.resize(PREV_W, PREV_H))
        tx = PREV_W + 8
        lf = d.get("lift") or {}
        canvas.draw_string(tx, 6, "LIFT CAL", white, 2)
        canvas.draw_string(tx, 40, "SP2 %d us  (range %d-%d)" % (st["lift"], st["lift_lo"], st["lift_hi"]), white, 1)
        canvas.draw_string(tx, 60, "measured H = %d mm" % st["lift_h"], yellow, 2)
        if lf.get("table"):
            est = None
            for u, mm in lf["table"]:
                if abs(u - st["lift"]) <= 12:
                    est = mm
            canvas.draw_string(tx, 92, "model: %s mm  rms %.1f" % ("-" if est is None else "%.1f" % est, lf["rms_mm"]),
                               green if lf.get("ok") else red, 1)
        pts = d.get("lift_points") or []
        canvas.draw_string(tx, 112, "points %d (need %d)" % (len(pts), lmath.MIN_POINTS), white, 1)
        for i, p in enumerate(pts[-5:]):
            canvas.draw_string(tx, 130 + i * 16, "%d us : %d mm" % (p[0], p[1]), gray, 1)
        canvas.draw_string(8, PREV_H + 6, st["hint"][:70], yellow, 1)
        canvas.draw_string(8, PREV_H + 26, "step 20us, stop if links flatten (<20 deg) or height stops changing", gray, 1)
        for ri, row in enumerate(LROWS):
            for ci, r in enumerate(row):
                if LNAMES[ri][ci]:
                    canvas.draw_rect(r[0], r[1], r[2], r[3], white, 2)
                    canvas.draw_string(r[0] + 8, r[1] + 16, LNAMES[ri][ci], white, 1)
    else:
        img = st["photo"] if st["page"] == "tap" else frame
        if img is not None:
            canvas.draw_image(0, 0, img.resize(W, H) if (W, H) != (CAM_W, CAM_H) else img)
        if st["page"] == "tap":
            if st["tap"]:
                canvas.draw_cross(int(st["tap"][0] * sx), int(st["tap"][1] * sy), yellow, 10, 1)
            if st["refined"]:
                canvas.draw_cross(int(st["refined"][0] * sx), int(st["refined"][1] * sy), green, 14, 2)
            labels = (("OK", green), ("RETRY", yellow), ("CANCEL", red))
        else:
            t = st["test_target"]
            if t:
                canvas.draw_cross(int(t[0] * sx), int(t[1] * sy), green, 14, 2)
            labels = (("LIFT UP", green), ("", gray), ("BACK", red))
        canvas.draw_string(8, 8, st["hint"][:60], yellow, 1)
        for r, (txt, col) in zip(STRIP, labels):
            if txt:
                canvas.draw_rect(r[0], r[1], r[2], r[3], col, 2)
                canvas.draw_string(r[0] + 12, r[1] + 12, txt, col, 2)
    return canvas


if __name__ == "__main__":
    try:
        main()
    except Exception:
        log("fatal:\n" + traceback.format_exc())
