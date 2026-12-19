#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
点哪抓哪（拍照 -> 坐标 -> 抓取 -> 投放 整条链路的第一版）

  依赖 calib_points 写好的 /root/sorting/calib/machine_calib.json
  （像素->天车单应矩阵、停靠点、投放孔、安全高度、抓取高度）。

  启动：操作者保证天车/转台起始零位；连上STM32后自动SLOT A抓取一轮。
  新固件明确报告未对零、通信超时、模型/标定缺失时不自动抓取。
  手动操作：
    1. 托盘清空 -> BG 拍背景
    2. 摆上物块 -> SCAN，画面上标出检测到的物块（与背景做差，任何颜色都行）
    3. 点画面上的物块（或任意位置）-> 夹爪过去、降到抓取高度、夹住、抬起、
       移到投放孔松开、回停靠点拍照，托盘物块总数减少才算成功并计数
       PICK1 抓离投放口最近的可抓物块；AUTO 连续抓到托盘为空（任意时刻点 EXIT 停下）
     AUTO/PICK1 的选块（12-06，比赛时不能用手分开物块）：
       - 每次抓/推之前在停靠点等画面连续 1 s 不变（最多 5 s），球、圆柱滚停了再拍
       - 挨在一起的块先用腐蚀分开；只抓两指开合方向（默认沿 X，machine_calib.json
         finger_axis 可改）上没有别的块的，离投放孔近的优先。画面：绿=可抓，黄=两指方向有块，红=连成一片
       - （PUSH_ENABLED，12-06 起默认关：抓不了的直接跳过）没有能抓的：合拢夹爪降到低处（指尖约 4 mm），在 8 个方向里挑一个把一块推开约 30 mm
         （优先推完就能直接抓的方向）；推头落点在前景图上必须是空地、路上不先碰别的块、
         不出标定点围成的范围和天车限位；同一处最多推 2 次，一轮最多 6 次
       - 目标超出天车限位 3 mm 内贴着限位抓，再远跳过；抓不了也推不了时存 stuck_*.jpg/json 备查
       - 推过一次形状不变的长条当一整块（侧放的长方体）；都不行就跳过；同一物块首次失败后重试一次，两次失败后本次程序会话内跳过
    4. SLOT 选投放前转盘转到几号格（- 表示不转）

  每次抓取记录在 /root/sorting/pick/picks.jsonl。
  软限位: 若停靠点/投放孔/标定点在固件默认范围外，用 SL 放宽到刚好覆盖（外加 5 mm），
  退出时恢复默认 SL,0,1930,-500,900。
"""

import json
import math
import os
import re
import traceback
import signal
import exit_home as eh
import startup_link as startup

from maix import app, camera, display, image, pinmap, time, touchscreen, uart
try:
    from maix import nn
except ImportError:
    nn = None

import bin_logic as bl
import pick_logic as pl
from pick_attempts import PickAttempts
from stm32_link import LinkError, Stm32Link
try:
    from tjc_screen import TjcTableScreen, open_maix_uart
except Exception:
    TjcTableScreen = None
    open_maix_uart = None

UART_DEV = "/dev/ttyS0"
BAUD = 115200
CAM_W, CAM_H = 640, 480
SMALL_W, SMALL_H = 160, 120          # 检测用的小图（每 4x4 像素取 1）
CALIB_PATH = "/root/sorting/calib/machine_calib.json"
MODEL_PATH = "/root/models/shape_seg/shape_seg.mud"
MODEL_CONF = pl.MODEL_CONF_TH
MODEL_IOU = pl.MODEL_IOU_TH
OUT_DIR = "/root/sorting/pick"
BG_PATH = OUT_DIR + "/bg.jpg"
PICKS_LOG = OUT_DIR + "/picks.jsonl"
LOG = "/root/pick_place.log"

GRIP_OPEN_US = 1900
GRIP_CLOSE_US = 1300
SLEW_US_PER_MS = 2                   # 固件下落/夹爪斜坡: 每毫秒最多 2 us
LIFT_UP_SLEW_US_PER_MS = 1.5         # 固件抬升斜坡: 平均每毫秒 1.5 us
HEART_MS = 1000                      # MD 模式 3 s 无指令自动停机
DRAW_MS = 100                        # 屏幕持续刷新间隔（抓放与移动过程中照常显示实时画面）
MOVE_TIMEOUT_MS = 15000
TURN_TIMEOUT_MS = 10000
MOVE_SETTLE_MS = 300                 # GX 回 DONE 后再等: 固件等待时间没算加减速，防止下一条叠在没走完的运动上
TURN_SETTLE_MS = 300                 # TS 回 DONE 后额外停稳余量，确保转台完全静止再移到投放口张爪
TURNTABLE_RPM = 20                   # 2026-12-19 实测提速：20 RPM / acc 160 / 停稳 300ms（约 2.1× 提速，稳且不偏）
TURNTABLE_ACCEL = 160
TURNTABLE_BRAKE_EN = 0               # 保持关刹车，避免回退漂移
TURNTABLE_SETTLE_MS = 300
DIFF_THR = 45
MIN_AREA = 10                        # 小图像素；25% 档 10 mm 物块约 40~60
TAP_SNAP_PX = 40                     # 点到物块附近这么远内就抓物块中心
AUTO_MAX = 200                       # 安全兜底上限，实际由 3 分钟总时长控制
AUTO_TIME_LIMIT_MS = 175000          # 总时长 3 分钟（180 s，留 5 s 收尾并刷“分拣结束”）
SCHOOL_BIN_CAPACITY = bl.SCHOOL_BIN_CAPACITY  # 本次校赛同类仅 2 件（一大一小），满 2 件即满盒
SETTLE_MS = 450                      # 画面连续这么久不变才算停稳（球、圆柱被碰后会滚）
SETTLE_STEP_MS = 100
QUICK_SETTLE_MS = 1200               # 先快等 1.2 s；停稳直接走，若仍有物块在晃则标出晃动物块、优先抓其它静止物块
MOTION_FRAMES = 4                    # 判断哪些物块在晃的采样帧数（间隔 SETTLE_STEP_MS，总跨度约 300 ms）
SETTLE_RELAX_AFTER_MS = 3000         # 超过 3 s 仍只有轻微摇晃时，放宽静止判定阈值
SETTLE_TIMEOUT_MS = 6000             # 单次最长等停稳时间（6 s，严格保证远低于赛规 15 s 无动作上限）
RESCAN_MAX_STREAK = 3                # 目标单帧闪烁消失时，快速重扫上限（每次 ~0.2 s，总耗时 < 1 s）
SCAN_FRAMES = 3                      # 每次 AI 扫描连续拍 3 帧融合投票（~0.18 s），防远端小块单帧闪烁导致漏记账/误判形状
AUTO_CAPTURE_SHOTS = True            # 测试时自动存原始停靠画面供后续标注续训（约 15 ms/张，不影响分拣速度）
AUTO_SHOTS_MIN_GAP_MS = 4000         # 两次自动存图最小间隔，避免重复存完全一样的画面
AUTO_SHOTS_MAX = 400                 # 自动存图目录最多保留张数，超限时自动清理最早的
FILL_LIGHT_ENABLED = True            # 打开分拣程序自动开 MaixCAM 自带补光灯，退出自动关闭
FILL_LIGHT_DUTY = 35                 # 补光灯默认亮度百分比（0~100）
FILL_LIGHT_PWM_CHIP = "/sys/class/pwm/pwmchip4"
FILL_LIGHT_PWM_CH = 2
FILL_LIGHT_PERIOD_NS = 100000        # 10 kHz 无频闪 PWM
AUTO_START = True  # Operator guarantees physical startup origins; no automatic ZH.
PUSH_ENABLED = False                 # 合拢夹爪推开挤在一起的块：12-06 用户实测太鸡肋，先关掉（代码保留），抓不了的直接跳过
ABORT_POLL = True                    # EXIT 锁存请求，当前单条运动及到位等待完成后收尾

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


def small_bytes(img):
    return img.resize(SMALL_W, SMALL_H).to_bytes()


def fresh_frame(cam, n=2):
    img = None
    for _ in range(n):
        img = cam.read()
    return img


def set_fill_light(duty_pct):
    """控制 MaixCAM 2 板载补光灯（B25 / PWM6），非 MaixCAM 环境静默跳过。"""
    try:
        if not os.path.isdir(FILL_LIGHT_PWM_CHIP):
            return
        duty = max(0, min(100, int(duty_pct)))
        pwm_dir = "%s/pwm%d" % (FILL_LIGHT_PWM_CHIP, FILL_LIGHT_PWM_CH)
        pinmap.set_pin_function("B25", "PWM6")
        if not os.path.isdir(pwm_dir):
            with open(FILL_LIGHT_PWM_CHIP + "/export", "w", encoding="ascii") as f:
                f.write(str(FILL_LIGHT_PWM_CH))
        with open(pwm_dir + "/period", "r", encoding="ascii") as f:
            cur_period = int(f.read().strip() or "0")
        if cur_period != FILL_LIGHT_PERIOD_NS:
            with open(pwm_dir + "/enable", "w", encoding="ascii") as f:
                f.write("0")
            with open(pwm_dir + "/period", "w", encoding="ascii") as f:
                f.write(str(FILL_LIGHT_PERIOD_NS))
        if duty > 0:
            dc = int(round(FILL_LIGHT_PERIOD_NS * duty / 100.0))
            with open(pwm_dir + "/duty_cycle", "w", encoding="ascii") as f:
                f.write(str(dc))
            with open(pwm_dir + "/enable", "w", encoding="ascii") as f:
                f.write("1")
        else:
            with open(pwm_dir + "/duty_cycle", "w", encoding="ascii") as f:
                f.write("0")
            with open(pwm_dir + "/enable", "w", encoding="ascii") as f:
                f.write("0")
        log("fill light duty", duty)
    except Exception as e:
        log("fill light skip", e)


class Abort(Exception):
    pass


def main():
    log("=== pick_place start ===")
    pinmap.set_pin_function("A28", "UART0_TX")
    pinmap.set_pin_function("A29", "UART0_RX")
    link = Stm32Link(uart.UART(UART_DEV, BAUD), now_ms, time.sleep_ms)
    link.log = log
    idle_ready = False
    saved_backlight = None
    disp = None
    try:
        disp = display.Display()
        ts = touchscreen.TouchScreen()
        W, H = disp.width(), disp.height()
        blacked_out = [False]

        def set_backlight_safe(val):
            fn = getattr(disp, "set_backlight", None)
            if fn is not None and val is not None:
                try:
                    fn(val)
                except Exception:
                    pass

        def startup_cancelled():
            if app.need_exit():
                return True
            if ABORT_POLL:
                x, y, pressed = ts.read()
                return pressed and hit(x, y, (W - 112, -16, 128, 72))
            return False

        def startup_progress():
            # 等待 STM32 上电时全黑待命（关背光+纯黑画布，补光灯也先不开）；右上角仍保留盲点 EXIT
            nonlocal saved_backlight
            factory = getattr(image, "Image", None)
            if factory is not None:
                disp.show(factory(W, H))
            if not blacked_out[0]:
                blacked_out[0] = True
                get_bl = getattr(disp, "get_backlight", None)
                if get_bl is not None:
                    try:
                        bl = get_bl()
                        saved_backlight = bl if bl and bl > 0 else 80
                    except Exception:
                        saved_backlight = 80
                else:
                    saved_backlight = 80
                set_backlight_safe(0)

        idle_ready = startup.prepare_idle(link, startup_cancelled, log, startup_progress)
        if blacked_out[0]:
            set_backlight_safe(saved_backlight)
            blacked_out[0] = False
        if idle_ready:
            if FILL_LIGHT_ENABLED:
                set_fill_light(FILL_LIGHT_DUTY)
            run_session(link, disp, ts)
    finally:
        if disp is not None and saved_backlight is not None:
            try:
                fn = getattr(disp, "set_backlight", None)
                if fn is not None:
                    fn(saved_backlight)
            except Exception:
                pass
        if FILL_LIGHT_ENABLED:
            set_fill_light(0)
        # Also covers camera/display construction failures before session setup.
        if not link.stop:
            if idle_ready:
                startup.finish_idle(link, log)
            else:
                link.stop = True


def run_session(link, disp, ts):
    W, H = disp.width(), disp.height()
    cam = camera.Camera(CAM_W, CAM_H)
    os.makedirs(OUT_DIR, exist_ok=True)

    st = {"hint": "", "blobs": [], "bg": None, "slot": None, "lift": None, "grip": None,
          "busy": False, "last_beat": 0, "last_draw": -1000, "last_scan": None,
          "lim": None, "ready": False, "auto": False,
          "result": "", "grip_open": GRIP_OPEN_US, "pushed": [], "rigid": [], "last_push": None,
          "model": None, "labels": [], "book": None, "screen": None, "seq": 0,
          "exit_requested": False, "exiting": False, "zero_confirmed": False, "faulted": False,
          "manual_mode": False, "attempts": PickAttempts(), "miss_count": 0}
    B_EXIT = (W - 96, 4, 90, 36)
    # Raw touch coordinates at the screen edge can be -1 or W; include them.
    B_EXIT_TOUCH = (W - 112, -16, 128, 72)
    STRIP = grid_row(H - 50, 44, 5, W)
    NAMES = ("BG", "SCAN", "PICK1", "AUTO", "SLOT")

    def hint(s):
        st["hint"] = s
        log("hint", s)

    def beat():
        n = now_ms()
        if n - st["last_beat"] >= HEART_MS:
            st["last_beat"] = n
            link.write("?")

    def exit_pressed():
        if not ABORT_POLL:
            return False
        x, y, pressed = ts.read()
        return pressed and hit(x, y, B_EXIT_TOUCH)

    def latch_exit():
        if not st["exiting"] and (st["exit_requested"] or app.need_exit() or exit_pressed()):
            st["exit_requested"] = True
        return st["exit_requested"]

    def check_exit():
        if not st["exiting"] and latch_exit():
            raise Abort()

    def pump_display(frame=None, force=False):
        n = now_ms()
        if not force and n - st["last_draw"] < DRAW_MS:
            return
        if frame is None:
            frame = cam.read()
        if frame is None:
            return
        st["last_draw"] = n
        disp.show(draw(W, H, st, frame, B_EXIT, STRIP, NAMES))

    def wait_ms(ms, finish_motion=False):
        t0 = now_ms()
        while now_ms() - t0 < ms:
            beat()
            pump_display()
            latch_exit()
            if not finish_motion:
                check_exit()
            time.sleep_ms(20)

    def wait_reply(cmd, expect=(), timeout_ms=1000, prefix=None):
        """发指令并等应答，等待期间照常发心跳（GX 走长距离会超过 3 s）并刷新实时画面。"""
        link.poll()
        link.write(cmd)
        st["last_beat"] = now_ms()
        t0 = now_ms()
        while now_ms() - t0 <= timeout_ms:
            latch_exit()       # Do not abandon an in-flight command or send a second motion.
            replies = link.poll()
            for line in replies:
                if line.startswith("ERR"):
                    raise LinkError("%s -> %s" % (cmd, line))
            for line in replies:
                if line in expect or (prefix is not None and line.startswith(prefix)):
                    return line
            beat()
            pump_display()
            time.sleep_ms(10)
        raise LinkError("%s -> timeout" % cmd)

    def set_lift(us):
        us = int(us)
        cur = st["lift"]
        wait_reply("SP2,%d" % us, ("OK",), 1000)
        st["lift"] = us
        if cur is None or abs(us - cur) > 5:
            slew = LIFT_UP_SLEW_US_PER_MS if (cur is not None and us > cur) else SLEW_US_PER_MS
            wait_ms(1150 if cur is None else int(abs(us - cur) / slew) + 120, finish_motion=True)

    def set_grip(us):
        us = int(us)
        cur = st["grip"]
        wait_reply("SP3,%d" % us, ("OK",), 1000)
        st["grip"] = us
        if cur is None or abs(us - cur) > 5:
            wait_ms(1150 if cur is None else max(220, int(abs(us - cur) / SLEW_US_PER_MS) + 120), finish_motion=True)

    def run(steps):
        for s in steps:
            check_exit()
            kind = s[0]
            if kind in ("lift", "grip", "move", "turn") and st.get("motion_start_ms") is None:
                st["motion_start_ms"] = now_ms()
                log("auto timer started")
            log("step", s)
            if kind == "lift":
                set_lift(s[1])
            elif kind == "grip":
                set_grip(s[1])
            elif kind == "move":
                if not pl.in_limits(st["lim"], s[1], s[2]):
                    raise LinkError("target (%.1f, %.1f) mm outside limits" % (s[1] / 10.0, s[2] / 10.0))
                wait_reply("GX,%d,%d" % (s[1], s[2]), ("DONE",), MOVE_TIMEOUT_MS)
                wait_ms(MOVE_SETTLE_MS, finish_motion=True)
            elif kind == "turn":
                cur = link.pos[2] if link.pos else 0
                timeout = max(TURN_TIMEOUT_MS, bl.turn_timeout_ms(cur, s[1]))
                wait_reply("TS%d" % s[1], ("DONE",), timeout)
                pos = wait_reply("PS", prefix="POS,", timeout_ms=1000)
                if not re.fullmatch(r"POS,[+-]?[0-9]+,[+-]?[0-9]+,%d" % s[1], pos):
                    raise LinkError("turntable position %s does not confirm slot %d" % (pos, s[1]))
                wait_ms(TURN_SETTLE_MS, finish_motion=True)
            elif kind == "wait":
                wait_ms(s[1])
            check_exit()

    def detect_frame_raw(img):
        fmt_rgb = getattr(getattr(image, "Format", None), "FMT_RGB888", None)
        if fmt_rgb is not None and hasattr(img, "format") and img.format() != fmt_rgb:
            img = img.to_format(fmt_rgb)
        raw = list(st["model"].detect(img, conf_th=MODEL_CONF, iou_th=MODEL_IOU))
        dets = []
        for o in raw:
            sm = getattr(o, "seg_mask", None)
            dets.append({
                "x": o.x, "y": o.y, "w": o.w, "h": o.h,
                "class_id": o.class_id, "score": o.score,
                "mask": (bytes(sm.to_bytes()) if sm is not None else None),
                "mask_w": (sm.width() if sm is not None else 0),
                "mask_h": (sm.height() if sm is not None else 0),
            })
        return dets

    def detect_model(img, srgb, mask_out):
        frame_dets = [detect_frame_raw(img)]
        for _ in range(max(0, SCAN_FRAMES - 1)):
            extra_img = cam.read()
            if extra_img is not None:
                frame_dets.append(detect_frame_raw(extra_img))
        dets = pl.merge_frame_detections(frame_dets, conf_th=MODEL_CONF, iou_th=MODEL_IOU)
        return pl.blobs_from_detections(
            dets, st["labels"], srgb, SMALL_W, SMALL_H,
            scale=CAM_W // SMALL_W, conf_th=MODEL_CONF, iou_th=MODEL_IOU,
            mask_out=mask_out, shape_alias=bl.SHAPE_ALIAS,
        )

    def scan():
        img = fresh_frame(cam)
        srgb = small_bytes(img)
        mi = {}
        if st["model"] is not None:
            blobs = detect_model(img, srgb, mi)
            blobs = pl.filter_blobs_in_tray(calib, blobs)
        else:
            if st["bg"] is None:
                raise LinkError("tap BG first (empty tray)")
            blobs = pl.detect_blobs(st["bg"], srgb, SMALL_W, SMALL_H,
                                    scale=CAM_W // SMALL_W, thr=DIFF_THR, min_area=MIN_AREA, split=True, mask_out=mi)
        st["frame"] = img
        st["occ"] = pl.Occupancy(calib, mi)
        for b in blobs:
            b["color"] = pl.color_name(b["rgb"])
        pl.annotate_clearance(calib, blobs, st["rigid"])
        for b in blobs:
            b["m10"] = pl.pixel_to_machine10(calib, b["cx"], b["cy"], size_mm=b.get("size_mm"))
            b["moving"] = False
            b["motion_frac"] = 0.0
        st["attempts"].update(blobs)
        st["blobs"] = blobs
        check_last_push(blobs)
        pump_display(force=True)
        return blobs

    def check_last_push(blobs):
        """推过一片分不开的长条后，第一次重拍：若它整体挪过去、形状没变，就是一整块
        （如侧放的长方体），记下来以后当一块抓。"""
        lp, st["last_push"] = st["last_push"], None
        if lp is None or not blobs or not lp["target"]["cluster"]:
            return
        t, push = lp["target"], lp["push"]
        exp = (t["mm"][0] + push["n"][0] * pl.PUSH_MM / 2, t["mm"][1] + push["n"][1] * pl.PUSH_MM / 2)
        if "shape" not in blobs[0]:
            pl.annotate_clearance(calib, blobs, st["rigid"])
        near = min(blobs, key=lambda b: (b["mm"][0] - exp[0]) ** 2 + (b["mm"][1] - exp[1]) ** 2)
        if (near["mm"][0] - exp[0]) ** 2 + (near["mm"][1] - exp[1]) ** 2 < 30.0 ** 2 and pl.same_object(t, near):
            st["rigid"].append(near["mm"])
            log("rigid", [round(v, 1) for v in near["mm"]])
            pl.annotate_clearance(calib, blobs, st["rigid"])

    def lim():
        return st["lim"] or pl.DEFAULT_LIMITS

    def save_auto_shot(n_objs=0):
        """在停靠点静帧时自动保存一份无叠加框的原始相机图，供后续标注与续训使用。"""
        if not AUTO_CAPTURE_SHOTS or st.get("model") is None:
            return
        frame = st.get("frame")
        if frame is None:
            return
        t = now_ms()
        if t - st.get("last_shot_ms", -AUTO_SHOTS_MIN_GAP_MS) < AUTO_SHOTS_MIN_GAP_MS:
            return
        try:
            shot_dir = OUT_DIR + "/auto_shots"
            os.makedirs(shot_dir, exist_ok=True)
            path = "%s/shot_%d_%02d.jpg" % (shot_dir, t, int(n_objs))
            frame.save(path)
            st["last_shot_ms"] = t
            files = sorted(f for f in os.listdir(shot_dir) if f.endswith(".jpg"))
            while len(files) > AUTO_SHOTS_MAX:
                old = files.pop(0)
                try:
                    os.remove(shot_dir + "/" + old)
                except OSError:
                    break
        except Exception as e:
            log("auto shot skip", e)

    def dump_stuck(blobs, why):
        """抓不了也推不了时存下画面和每块的判断，方便查原因（/root/sorting/pick/stuck_*）。"""
        base = OUT_DIR + "/stuck_%d" % now_ms()
        try:
            if st.get("frame") is not None:
                st["frame"].save(base + ".jpg")
            keys = ("cx", "cy", "area", "d_mm", "width_mm", "clear_mm", "cluster", "blocked_by", "isolated",
                    "reachable", "group", "mm", "color")
            rows = [{k: (round(b[k], 1) if isinstance(b.get(k), float) else b.get(k)) for k in keys} for b in blobs]
            with open(base + ".json", "w", encoding="utf-8") as f:
                json.dump({"why": why, "blobs": rows, "tray_box": pl.tray_box(calib), "lim": lim(),
                           "pushed": st["pushed"]}, f, default=str)
            log("stuck dump", base)
        except Exception as e:
            log("stuck dump fail", e)

    def do_push(blobs):
        """没有能直接抓的块：挑一处用合拢的夹爪推开。推不了（或推开功能关着）返回 False。"""
        if not PUSH_ENABLED:
            return False
        push = pl.plan_push(calib, blobs, st.get("occ"), st["pushed"], lim())
        if push is None:
            return False
        t = blobs[push["target"]]
        hint("push %s (%.0f, %.0f) mm apart" % ("group" if t["cluster"] else "block", push["contact"][0], push["contact"][1]))
        st["busy"] = True
        try:
            g_open40, g_close40, _ = pl.pick_grip_us(calib, None, st["grip_open"], GRIP_CLOSE_US)
            run(pl.push_plan(calib, push, g_close40, g_open40))
        finally:
            st["busy"] = False
        st["pushed"].append(push["contact"])
        st["last_push"] = {"target": t, "push": push}
        rec = {"t_ms": now_ms(), "push": {k: [round(v, 1) for v in push[k]] for k in ("start", "end", "contact")},
               "cluster": t["cluster"], "score": round(push["score"], 1)}
        try:
            with open(PICKS_LOG, "a", encoding="utf-8") as f:
                f.write(json.dumps(rec) + "\n")
        except Exception as e:
            log("picks log fail", e)
        return True

    def wait_settled(timeout_ms=None):
        """在停靠点连续拍小图，相邻两帧几乎不变并持续 SETTLE_MS 才返回 True；超时返回 False。"""
        limit = SETTLE_TIMEOUT_MS if timeout_ms is None else int(timeout_ms)
        t0 = now_ms()
        prev = small_bytes(fresh_frame(cam, 2))
        still_since = now_ms()
        hinted = False
        while True:
            wait_ms(SETTLE_STEP_MS)
            cur = small_bytes(fresh_frame(cam, 2))
            frac = pl.change_fraction(prev, cur)
            prev = cur
            elapsed = now_ms() - t0
            thr = pl.SETTLE_RELAX_FRAC if elapsed >= SETTLE_RELAX_AFTER_MS else pl.SETTLE_FRAC
            if frac > thr:
                still_since = now_ms()
                if not hinted and elapsed >= 1500:
                    hinted = True
                    hint("waiting tray to settle...")
            if now_ms() - still_since >= SETTLE_MS:
                log("settled", now_ms() - t0)
                return True
            if elapsed > limit:
                log("not settled", frac)
                return False

    def scan_with_motion():
        """采集一小段连续画面，标出仍在晃动的物块（b['moving']=True），静止物块可直接优先抓取。"""
        frames = [small_bytes(fresh_frame(cam, 2))]
        for _ in range(MOTION_FRAMES - 1):
            wait_ms(SETTLE_STEP_MS)
            frames.append(small_bytes(fresh_frame(cam, 2)))
        mmask = pl.motion_mask(frames, SMALL_W, SMALL_H)
        blobs = scan()
        pl.annotate_moving(blobs, mmask, SMALL_W, SMALL_H, scale=CAM_W // SMALL_W)
        st["blobs"] = blobs
        pump_display(force=True)
        moving_n = sum(1 for b in blobs if b.get("moving"))
        log("motion scan", len(blobs), "objs", moving_n, "moving")
        return blobs

    def accept_for_slot(b, allow_fallback=False, ignore_attempts=False):
        if not ignore_attempts and not st["attempts"].allowed(b):
            return False
        if st["slot"] != "auto":
            return True
        if not b.get("shape_name") or not b.get("color"):
            return False
        if allow_fallback:
            return st["book"].lookup_smart(b["shape_name"], b["color"])[0] is not None
        return st["book"].lookup(b["shape_name"], b["color"])[0] is not None

    def auto_time_left_ms():
        t0 = st.get("motion_start_ms")
        if t0 is None:
            return AUTO_TIME_LIMIT_MS
        return AUTO_TIME_LIMIT_MS - (now_ms() - t0)

    def has_still_alternative(blobs, exclude=None):
        """盘上是否还有除 exclude 之外、当前静止且可抓的物块。"""
        still_other = lambda b: b is not exclude and not b.get("moving") and accept_for_slot(b)
        cand, _ = pl.choose_pick(calib, blobs, (), st["rigid"], lim(), accept=still_other)
        if cand is not None:
            return True
        fb, _, _, _ = pl.choose_fallback_pick(calib, blobs, (), st["rigid"], lim(), accept=still_other)
        return fb is not None

    def pick_at(px, py, blob=None):
        # One normal attempt plus one fresh-camera retry; no retry on faults/EXIT.
        result = pick_once(px, py, blob)
        key = st.get("last_pick_id")
        if result is not False or st["attempts"].count(key) >= 2:
            return result
        check_exit()
        left = st.get("last_scan")
        if left is None:
            if not wait_settled():
                hint("retry deferred: tray still moving")
                return result
            left = scan()
        target = next((b for b in left if b.get("pick_id") == key), None)
        if target is None:
            hint("retry deferred: target not reliably located")
            return result
        if target.get("moving"):
            if has_still_alternative(left, exclude=target):
                hint("skip moving obj - pick still first")
                log("retry deferred: target moving, pick still block first", key)
                return result
            hint("only moving obj - waiting settle...")
            wait_settled(SETTLE_TIMEOUT_MS)
            left = scan()
            st["last_scan"] = left
            target = next((b for b in left if b.get("pick_id") == key), None)
            if target is None:
                hint("retry deferred: target not reliably located")
                return result
        allowed = lambda b: b is target and accept_for_slot(b)
        retry, _ = pl.choose_pick(calib, left, (), st["rigid"], lim(), accept=allowed)
        if retry is not None:
            rx, ry = retry["cx"], retry["cy"]
        else:
            retry, rx, ry, reason = pl.choose_fallback_pick(
                calib, left, (), st["rigid"], lim(), accept=allowed)
        if retry is None:
            hint("retry deferred: target not reachable")
            return result
        log("retry object", key, "attempt 2 of 2")
        check_exit()
        return pick_once(rx, ry, retry)

    def pick_once(px, py, blob=None):
        st["last_unsettled"] = False
        st["last_rescan"] = False
        tgt = pl.pick_target_machine10(calib, px, py, blob)
        tgt = pl.clamp_to_limits(lim(), tgt[0], tgt[1]) or tgt
        if not pl.in_limits(lim(), tgt[0], tgt[1]):
            hint("tap outside work area - ignored; use EXIT to return home")
            log("rejected pick pixel", px, py, "target", tgt)
            return None     # No command sent: invalid input is not a motion fault.
        if st["model"] is None and st["bg"] is None:
            hint("cannot count tray: load model or capture BG first")
            return None
        # Every physical attempt gets its own fresh whole-tray baseline.
        before = scan()
        count_before = len(before)
        if count_before > 0:
            save_auto_shot(count_before)
        before_ids = {b["pick_id"] for b in before}
        if blob is None:
            blob = pl.nearest_blob(before, px, py, TAP_SNAP_PX)
        if blob is not None:
            current = next((b for b in before if b.get("pick_id") == blob.get("pick_id")), None)
            if current is None:
                st["last_rescan"] = True
                hint("target changed before pick - scan again")
                return None
            # Preserve an off-center fallback grasp while following small movement.
            px, py = px + current["cx"] - blob["cx"], py + current["cy"] - blob["cy"]
            blob = current
            tgt = pl.pick_target_machine10(calib, px, py, blob)
            tgt = pl.clamp_to_limits(lim(), tgt[0], tgt[1]) or tgt
            if not pl.in_limits(lim(), tgt[0], tgt[1]):
                hint("target moved outside work area - ignored")
                return None
        if count_before == 0:
            hint("nothing to pick")
            return None
        if ((blob is not None and not st["attempts"].allowed(blob)) or
                (blob is None and st["attempts"].blocked_point(tgt))):
            hint("skipped: this object failed twice; restart app for a new round")
            return None
        st["last_tgt"] = tgt
        bin_no, slot_to_use = None, st["slot"]
        commit_shape = blob.get("shape_name") if blob else None
        commit_color = blob.get("color") if blob else None
        if st["slot"] == "auto":
            if blob is None or not blob.get("shape_name") or not blob.get("color"):
                hint("no AI class - skip auto-bin")
                return None
            bin_no, why, resolved = st["book"].lookup_smart(blob["shape_name"], blob["color"])
            if bin_no is None:
                hint("skip %s %s (%s)" % (blob["color"], blob["shape_name"], why))
                return None
            if resolved is not None and why != "ok":
                commit_shape, commit_color = resolved
                log("bin fallback", blob["color"], blob["shape_name"], "-> B%d" % bin_no,
                    commit_color, commit_shape, why)
            slot_to_use = st["book"].slot(bin_no)
        tracked = blob if blob is not None else {"m10": tgt}
        pick_id, attempt = st["attempts"].begin(tracked)
        pick_us, lift_info = pl.pick_lift_us(calib, blob)
        # 仅在首次抓取大斜角 40mm 正方体时放宽闭合防堵转；若首次滑脱（可能已被摆正），第 2 次自动退回常规闭合脉宽
        g_open, g_close, grip_info = pl.pick_grip_us(
            calib, blob, st["grip_open"], GRIP_CLOSE_US, allow_tilt_relax=(attempt == 1)
        )
        tilted_relax = bool(grip_info.get("tilted_relax"))
        cone_close = bool(grip_info.get("cone_close"))
        cls_tag = (" %s %s" % (blob["color"], blob["shape_name"])) if (blob and blob.get("shape_name")) else ""
        bin_tag = (" -> B%d" % bin_no) if bin_no is not None else ""
        sz_str = ("%dmm" % grip_info["size_mm"]) if grip_info.get("size_mm") else "-"
        tilt_tag = " TILT" if tilted_relax else (" CONE" if cone_close else "")
        log("pick size", grip_info, "open", g_open, "close", g_close, "lift", pick_us, lift_info,
            "attempt", attempt, "tilted_relax", tilted_relax,
            "span", round(blob["finger_span_mm"], 1) if (blob and blob.get("finger_span_mm") is not None) else None,
            "ratio", round(blob["span_ratio"], 2) if (blob and blob.get("span_ratio") is not None) else None)
        hint("pick (%.1f, %.1f)%s%s %s%s g:%d/%d l:%d" % (
            tgt[0] / 10.0, tgt[1] / 10.0, cls_tag, bin_tag, sz_str, tilt_tag, g_open, g_close, pick_us))
        st["last_pick_id"] = pick_id
        st["busy"] = True
        t0 = now_ms()
        try:
            run(pl.pick_plan(calib, tgt, g_open, g_close, slot=slot_to_use, pick_us=pick_us))
        finally:
            st["busy"] = False
        ok, count_after = None, None
        st["last_scan"] = None
        if wait_settled(QUICK_SETTLE_MS):
            left = scan()
            st["last_scan"] = left
            count_after = len(left)
            ok = pl.pick_succeeded(before, left, blob)
        else:
            # 1.2 s 内仍有物块在晃（如圆锥掉落原地摇晃）：逐块标出谁在晃，静止物块可先抓
            left = scan_with_motion()
            count_after = len(left)
            if pl.pick_succeeded(before, left, blob):
                # 数量变少但画面还在动：稍等再复核一次，避免掉落瞬间漏检导致误计分
                wait_ms(300)
                left = scan_with_motion()
                count_after = len(left)
            st["last_scan"] = left
            ok = pl.pick_succeeded(before, left, blob)
        if ok is False:
            st["attempts"].reconcile_miss(pick_id, before_ids, left)
        elif ok is True and not any(b.get("pick_id") == pick_id for b in left):
            st["attempts"].success(pick_id)
        log("tray count", count_before, "->", count_after, "success", ok)
        if ok is False:
            st["miss_count"] += 1
            log("pick miss object", pick_id, "attempt", attempt, "of 2")
        if bin_no is not None and ok is True and commit_shape and commit_color:
            st["book"].commit(commit_shape, commit_color)
        if st.get("screen") is not None and ok is True and commit_shape and commit_color:
            st["seq"] += 1
            try:
                if bin_no is not None:
                    cnt = st["book"].counts.get(bin_no, 0)
                    tot = sum(st["book"].counts.values())
                    st["screen"].show_bin(
                        seq=st["seq"], bin_no=bin_no,
                        shape=commit_shape, color=commit_color,
                        count=cnt, total=tot, capacity=st["book"].capacity,
                    )
                else:
                    st["screen"].show_top(
                        seq=st["seq"],
                        shape=commit_shape, color=commit_color,
                        total=st["seq"],
                    )
            except Exception as e:
                log("screen update fail", e)
        rec = {"t_ms": t0, "pixel": [round(px, 1), round(py, 1)], "machine_x10": tgt[0],
               "machine_y10": tgt[1], "slot": slot_to_use, "bin": bin_no, "removed": ok,
               "mode": "ai" if st["model"] is not None else "bg",
               "shape": blob.get("shape_name") if blob else None,
               "raw_shape": blob.get("raw_shape") if blob else None,
               "score": round(blob["score"], 3) if (blob and blob.get("score") is not None) else None,
               "rgb": list(blob["rgb"]) if (blob and blob.get("rgb") is not None) else None,
               "color": blob["color"] if blob else None, "area": blob["area"] if blob else None,
               "pick_us": pick_us, "lift": lift_info,
               "tilted_relax": tilted_relax,
               "grip_close_us": g_close,
               "finger_span_mm": round(blob["finger_span_mm"], 1) if (blob and blob.get("finger_span_mm") is not None) else None,
               "span_ratio": round(blob["span_ratio"], 2) if (blob and blob.get("span_ratio") is not None) else None,
               "count_before": count_before, "count_after": count_after,
               "success_rule": "tray_count_decreased",
               "pick_id": pick_id, "attempt": attempt,
               "skip_after_failure": ok is False and attempt >= 2,
               "cycle_ms": now_ms() - t0}
        try:
            with open(PICKS_LOG, "a", encoding="utf-8") as f:
                f.write(json.dumps(rec) + "\n")
        except Exception as e:
            log("picks log fail", e)
        st["result"] = {True: "picked OK - count decreased", False: "MISS - count not decreased", None: "unverified - tray not settled, not counted"}[ok]
        hint("%s%s%s  %.1fs" % (st["result"], bin_tag, cls_tag, rec["cycle_ms"] / 1000.0))
        return ok

    def zero_state():
        """True 已对零 / False 未对零（新固件 ZQ）/ None 旧固件不支持 ZQ，无法判断。"""
        try:
            return link.command("ZQ", prefix="ZQ,", timeout_ms=800).strip() == "ZQ,1"
        except LinkError as exc:
            if str(exc) == "ZQ -> ERR":
                return None      # Only an explicit unsupported command is old firmware.
            raise                # A timeout is not evidence of a trustworthy origin.

    def sync_book_offset():
        """Keep the box currently under the drop point as Bin 1 on fresh/reset rounds."""
        if calib and calib.get("bin_slot_offset"):
            return
        book = st.get("book")
        if book is None or book.bins:
            return
        try:
            pos = link.query_pos(timeout_ms=1000)
            if pos and len(pos) >= 3:
                book.offset = int(pos[2]) % bl.N_BINS
                log("book offset synced to slot", book.offset)
        except Exception as e:
            log("book offset sync skip", e)

    def go_ready():
        check_exit()
        # Do not enable/reset the drives merely because the app was opened.
        # Treat an in-flight MD as manual mode for failure cleanup.
        st["manual_mode"] = True
        reply = link.command("MD", expect=("OK",), timeout_ms=1000)
        st["last_beat"] = now_ms()
        log("manual mode after zero confirmation", reply)
        try:
            # 启动前操作者已手动把 1 号盒对准投料口：发 TMODE,2 将当前转台位置清零为绝对原点（不动 XY）
            tmode_reply = link.command("TMODE,2", expect=("OK",), timeout_ms=1000)
            log("turntable absolute origin zeroed", tmode_reply)
        except LinkError as exc:
            if "-> ERR" not in str(exc):
                raise
            log("turntable TMODE,2 unsupported on legacy firmware", exc)
        tt_rpm = int(calib.get("turntable_rpm") or TURNTABLE_RPM)
        tt_accel = int(calib.get("turntable_accel") or TURNTABLE_ACCEL)
        tt_brake_en = int(calib["turntable_brake_en"]) if calib.get("turntable_brake_en") is not None else TURNTABLE_BRAKE_EN
        tt_settle_ms = int(calib["turntable_settle_ms"]) if calib.get("turntable_settle_ms") is not None else TURNTABLE_SETTLE_MS
        for tt_cmd in ("TP,%d,%d" % (tt_rpm, tt_accel), "TB,%d,%d" % (tt_brake_en, tt_settle_ms)):
            try:
                tt_rep = link.command(tt_cmd, expect=("OK",), timeout_ms=1000)
                log("turntable param applied", tt_cmd, tt_rep)
            except LinkError as exc:
                if "-> ERR" not in str(exc):
                    raise
                log("turntable param unsupported on legacy firmware", tt_cmd, exc)
        check_exit()
        sv = link.query_sv()
        if sv and sv[1]:
            st["lift"] = sv[1]
        if sv and len(sv) > 2 and sv[2]:
            st["grip"] = sv[2]
        run([("lift", calib["lift_safe_us"]), ("grip", st["grip_open"]),
             ("move", calib["park_x10"], calib["park_y10"])])
        st["ready"] = True
        sync_book_offset()
        if os.path.exists(BG_PATH):
            try:
                st["bg"] = small_bytes(image.load(BG_PATH))
                if st["model"] is None:
                    hint("loaded old BG - tap BG again if light changed")
            except Exception as e:
                log("bg load fail", e)
        if st["model"] is not None:
            hint("AI model ready - tap SCAN / PICK1 / AUTO")
        elif st["bg"] is None:
            hint("empty the tray, then tap BG")

    def run_auto():
        check_exit()
        sync_book_offset()
        # 只抓两指下得去的块；没有就推开一处再拍（推开关闭时走分级兜底抓）；每块失败后重试一次，两次失败后整个会话跳过；
        # 每次抓/推前等画面停稳（上一轮确认刚等停稳并扫描过的结果直接复用）。比赛时不能用手分开物块（12-06 用户）
        n_ok = n_miss = n_push = 0
        misses_before = st["miss_count"]
        st["pushed"], st["rigid"], st["last_push"] = [], [], None
        why = ""
        cached_blobs = None
        rescan_streak = 0
        first_round_scan = True
        for _ in range(AUTO_MAX):
            if auto_time_left_ms() <= 0:
                why = "time limit reached"
                log("auto time limit reached", AUTO_TIME_LIMIT_MS)
                break
            if cached_blobs is not None:
                blobs = cached_blobs
                cached_blobs = None
            else:
                if wait_settled(QUICK_SETTLE_MS):
                    blobs = scan()
                else:
                    blobs = scan_with_motion()
            if first_round_scan:
                first_round_scan = False
                save_auto_shot(len(blobs))
            if not blobs:
                break
            still_exact = lambda b: accept_for_slot(b, allow_fallback=False) and not b.get("moving")
            still_smart = lambda b: accept_for_slot(b, allow_fallback=True) and not b.get("moving")
            b, skipped = pl.choose_pick(calib, blobs, (), st["rigid"], lim(), accept=still_exact)
            if b is None:
                b, skipped = pl.choose_pick(calib, blobs, (), st["rigid"], lim(), accept=still_smart)
            if b is not None:
                px, py = b["cx"], b["cy"]
            elif n_push < pl.PUSH_MAX and do_push(blobs):
                n_push += 1
                cached_blobs = None
                continue
            else:
                fb, fpx, fpy, why_fb = pl.choose_fallback_pick(
                    calib, blobs, (), st["rigid"], lim(), accept=still_exact
                )
                if fb is None:
                    fb, fpx, fpy, why_fb = pl.choose_fallback_pick(
                        calib, blobs, (), st["rigid"], lim(), accept=still_smart
                    )
                if fb is not None:
                    b, px, py = fb, fpx, fpy
                    log("fallback pick", why_fb, round(px, 1), round(py, 1))
                elif any(x.get("moving") and accept_for_slot(x, allow_fallback=True) for x in blobs):
                    hint("only moving objs left - waiting...")
                    if not wait_settled(SETTLE_TIMEOUT_MS):
                        log("auto settle timeout - picking anyway")
                    cached_blobs = scan()
                    continue
                else:
                    # 3 分钟未到时：若盘上仍有「在限位内、但之前抓空被跳过」的物块，重置失败次数持续重试；
                    # 若只剩物理绝对够不到（或无合法可归并盒）的物块，直接放弃结束
                    can_retry = lambda x: accept_for_slot(x, allow_fallback=True, ignore_attempts=True)
                    rb, _ = pl.choose_pick(calib, blobs, (), st["rigid"], lim(), accept=can_retry)
                    if rb is None:
                        rb, _, _, _ = pl.choose_fallback_pick(calib, blobs, (), st["rigid"], lim(), accept=can_retry)
                    if rb is not None and auto_time_left_ms() > 0 and st["attempts"].reset_failed() > 0:
                        log("retry cycle: reset failed attempts, %.1fs left" % (auto_time_left_ms() / 1000.0))
                        hint("retrying skipped objs (%.0fs left)" % (auto_time_left_ms() / 1000.0))
                        cached_blobs = blobs
                        continue
                    why = "%d left: unreachable, skipped" % skipped
                    dump_stuck(blobs, "auto")
                    break
            res = pick_at(px, py, b)
            if res is None:
                if st.get("last_rescan") and rescan_streak < RESCAN_MAX_STREAK:
                    st["last_rescan"] = False
                    rescan_streak += 1
                    log("rescan after target changed", rescan_streak, "of", RESCAN_MAX_STREAK)
                    cached_blobs = scan()
                    continue
                if st.get("last_unsettled"):
                    st["last_unsettled"] = False
                    cached_blobs = None
                    continue
                break
            rescan_streak = 0
            n_miss = st["miss_count"] - misses_before
            if res is True:
                n_ok += 1
            cached_blobs = st.get("last_scan")
        if st.get("screen") is not None:
            try:
                st["screen"].show_done("分拣结束")
            except Exception as e:
                log("screen done fail", e)
        hint("AUTO done: %d picked, %d missed, %d pushes %s" % (n_ok, n_miss, n_push, why))

    # ---- 启动
    calib, missing = None, ["calib file"]

    def session():
        nonlocal calib, missing
        try:
            calib, missing = pl.load_calib(CALIB_PATH)
            st["grip_open"] = int(calib.get("grip_open_us") or GRIP_OPEN_US)   # 网页标定里调过张开角度就用它
        except Exception as e:
            log("calib load fail", e)
        st["book"] = bl.BinBook(
            offset=(calib.get("bin_slot_offset", 0) if calib else 0),
            capacity=SCHOOL_BIN_CAPACITY,
        )
        if nn is not None and os.path.exists(MODEL_PATH):
            try:
                st["model"] = nn.YOLO11(model=MODEL_PATH, dual_buff=False)
                st["labels"] = list(st["model"].labels)
                st["slot"] = "auto"  # Default to SLOT A after model initialization.
                log("model loaded", MODEL_PATH, len(st["labels"]))
            except Exception as e:
                log("model load fail", e)
        if TjcTableScreen is not None and open_maix_uart is not None:
            try:
                scr = TjcTableScreen(open_maix_uart(), now_ms, time.sleep_ms, blind=True)
                scr.reset(redraw=True)
                st["screen"] = scr
                log("screen ready")
            except Exception as e:
                log("screen init skip", e)
        try:
            if not missing:
                if AUTO_START and st["model"] is None:
                    hint("AUTO blocked: classification model unavailable")
                    return
                st["lim"] = pl.limits_for(calib)
                if st["lim"]:
                    link.command("SL,%d,%d,%d,%d" % st["lim"], timeout_ms=1000)
                link.command("LM1", timeout_ms=1000)
                z = zero_state()
                if z is True:
                    st["zero_confirmed"] = True
                    go_ready()
                elif z is False:
                    hint("NOT ZEROED since STM32 power-on: exit, CALIB app -> jog to mark, ZERO x2")
                elif AUTO_START:
                    # Legacy ZQ=ERR: user explicitly guarantees both startup origins.
                    # Do not issue ZH or redefine the gantry/turntable coordinates.
                    st["zero_confirmed"] = True
                    log("startup origins accepted from operator setup; no ZH")
                    go_ready()
                else:
                    st["need_zero_ok"] = True
                    hint("old STM32 firmware: zero in CALIB app first, then tap screen to start")
            else:
                hint("calib missing: " + ", ".join(missing))
        except Abort:
            st["exit_requested"] = True
            return
        except LinkError as e:
            st["faulted"] = True
            hint("init failed: %s" % e)
            return

        auto_pending = AUTO_START and st["ready"] and st["model"] is not None
        was = False
        while not st["exit_requested"] and not app.need_exit():
            frame = cam.read()
            x, y, pressed = ts.read()
            tap = pressed and not was
            was = pressed
            try:
                if tap and hit(x, y, B_EXIT_TOUCH):
                    st["exit_requested"] = True
                    break
                if auto_pending:
                    auto_pending = False  # Exactly one automatic run per app session.
                    st["slot"] = "auto"
                    log("startup AUTO SLOT A")
                    run_auto()
                elif tap and st.get("need_zero_ok") and not st["ready"]:
                    st["need_zero_ok"] = False       # 旧固件：操作者确认已对零后才第一次走坐标
                    st["zero_confirmed"] = True
                    go_ready()
                elif tap and st["ready"]:
                    name = None
                    for r, n in zip(STRIP, NAMES):
                        if hit(x, y, r):
                            name = n
                    if name == "BG":
                        img = fresh_frame(cam)
                        img.save(BG_PATH)
                        st["bg"] = small_bytes(img)
                        st["blobs"] = []
                        st["pushed"], st["rigid"], st["last_push"] = [], [], None
                        hint("BG saved (AI mode active)" if st["model"] is not None else "background saved - put blocks, tap SCAN")
                    elif name == "SCAN":
                        found = scan()
                        if found:
                            summary = ", ".join("%d:%s/%.0f" % (i + 1, b.get("size_mm") or "?", b.get("d_mm", 0))
                                                for i, b in enumerate(found[:4]))
                            hint("%d objs (%s)" % (len(found), summary))
                        else:
                            hint("0 objects")
                    elif name == "PICK1":
                        if not wait_settled():
                            hint("tray still moving - wait, then PICK1 again")
                        else:
                            blobs = scan()
                            b, skipped = pl.choose_pick(calib, blobs, (), st["rigid"], lim(), accept=accept_for_slot)
                            if b is not None:
                                pick_at(b["cx"], b["cy"], b)
                            elif not blobs:
                                hint("nothing to pick")
                            elif do_push(blobs):
                                hint("pushed blocks apart - tap PICK1 again")
                            else:
                                fb, fpx, fpy, why_fb = pl.choose_fallback_pick(
                                    calib, blobs, (), st["rigid"], lim(), accept=accept_for_slot
                                )
                                if fb is not None:
                                    log("fallback pick", why_fb, round(fpx, 1), round(fpy, 1))
                                    pick_at(fpx, fpy, fb)
                                else:
                                    hint("%d blocks: unreachable - skipped" % skipped)
                                    dump_stuck(blobs, "pick1")
                    elif name == "AUTO":
                        run_auto()
                    elif name == "SLOT":
                        if st["slot"] is None:
                            st["slot"] = 0
                        elif st["slot"] == "auto":
                            st["slot"] = None
                        elif st["slot"] >= 5:
                            st["slot"] = "auto" if st["model"] is not None else None
                            if st["slot"] == "auto":
                                st["book"].reset()
                                sync_book_offset()
                                st["seq"] = 0
                                if st.get("screen") is not None:
                                    try:
                                        st["screen"].reset(redraw=True)
                                    except Exception as e:
                                        log("screen reset fail", e)
                                hint("auto-bin mode (6 bins, reset)")
                        else:
                            st["slot"] += 1
                    elif y < STRIP[0][1]:
                        px, py = x * CAM_W / W, y * CAM_H / H
                        b = pl.nearest_blob(st["blobs"], px, py, TAP_SNAP_PX)
                        if b is not None:
                            pick_at(b["cx"], b["cy"], b)
                        else:
                            pick_at(px, py)
            except Abort:
                st["exit_requested"] = True
                break
            except LinkError as e:
                st["faulted"] = True
                st["zero_confirmed"] = False
                if "NOZERO" in str(e):
                    hint("NOT ZEROED: open CALIB app, jog to mark, ZERO x2")
                else:
                    hint("FAIL: %s" % e)
                break
            except Exception as e:
                st["faulted"] = True
                st["zero_confirmed"] = False
                hint("ERROR: %s" % e)
                log(traceback.format_exc())
                break

            beat()
            pump_display(frame)
            time.sleep_ms(15)

    old_handlers = {}

    def interrupted(signum, frame):
        st["faulted"] = True
        raise SystemExit("interrupted by signal %d" % signum)

    try:
        for name in ("SIGTERM", "SIGINT", "SIGHUP"):
            sig = getattr(signal, name, None)
            if sig is not None:
                old_handlers[sig] = signal.signal(sig, interrupted)
        session()
    except BaseException:
        st["faulted"] = True
        raise
    finally:
        st["exiting"] = True       # Ignore repeated normal EXIT taps during return.
        st["auto"] = False
        try:
            if not st["faulted"]:
                hint("EXIT: lifting and returning to (0,0)...")
                returned = eh.return_home(
                    link, calib, st["zero_confirmed"], st["faulted"],
                    wait_reply, wait_ms, MOVE_TIMEOUT_MS, MOVE_SETTLE_MS, log)
                hint("EXIT: at (0,0)" if returned else "EXIT: home skipped - check zero/calibration")
        except Exception as exc:
            st["faulted"] = True
            log("exit_home failed", exc)
            hint("EXIT: return failed - re-zero before use")
        finally:
            if st["manual_mode"]:
                eh.cleanup(link, st["faulted"], log)
            else:
                startup.finish_idle(link, log)
            for sig, handler in old_handlers.items():
                signal.signal(sig, handler)
            log("=== pick_place exit ===")



def draw(W, H, st, frame, B_EXIT, STRIP, NAMES):
    white, gray, green, red, yellow = (image.COLOR_WHITE, image.COLOR_GRAY, image.COLOR_GREEN,
                                       image.COLOR_RED, image.COLOR_YELLOW)
    canvas = frame.resize(W, H) if (W, H) != (CAM_W, CAM_H) else frame
    sx, sy = W / CAM_W, H / CAM_H
    book = st.get("book")
    for i, b in enumerate(st["blobs"]):
        bx, by, bw, bh = b["bbox"]
        # 绿 = 可以直接抓；黄 = 两指方向有别的块或在晃动；红 = 几块连成一片没分开；灰 = 自动分盒跳过
        col = yellow if b.get("moving") else (green if b.get("isolated", True) else (red if b.get("cluster") else yellow))
        sz_tag = (" %d%s" % (b["size_mm"], "T" if b.get("tilted_cube") else "")) if b.get("size_mm") else ""
        mov_tag = " MOV" if b.get("moving") else ""
        if b.get("from_model"):
            sname = b.get("shape_name") or "?"
            txt = "%d %s %s%s%s %d%%" % (
                i + 1, b["color"], pl.SHAPE_SHORT.get(sname, sname), sz_tag, mov_tag, int(round(b.get("score", 0) * 100))
            )
            if st["slot"] == "auto" and book is not None:
                key = bl.class_key(sname, b["color"])
                bno = book.bins.get(key)
                if bno is not None:
                    if book.counts.get(bno, 0) >= book.capacity:
                        txt += " B%d FULL" % bno
                        col = gray
                    else:
                        txt += " B%d" % bno
                elif len(book.bins) >= bl.N_BINS:
                    txt += " SKIP"
                    col = gray
        else:
            txt = "%d %s%s" % (i + 1, b["color"], sz_tag)
        canvas.draw_rect(int(bx * sx), int(by * sy), int(bw * sx), int(bh * sy), col, 1)
        canvas.draw_cross(int(b["cx"] * sx), int(b["cy"] * sy), col, 8, 2)
        canvas.draw_string(int(bx * sx), max(0, int(by * sy) - 14), txt, col, 1)
    slot = "-" if st["slot"] is None else ("A" if st["slot"] == "auto" else str(st["slot"]))
    mode = "AI" if st.get("model") is not None else ("BG OK" if st["bg"] else "BG -")
    canvas.draw_string(6, 6, "PICK&PLACE %s  slot %s" % (mode, slot), white, 1)
    canvas.draw_string(6, 24, st["hint"][:60], yellow, 1)
    if st["lim"]:
        canvas.draw_string(6, 42, "SL %d..%d / %d..%d mm" % tuple(v // 10 for v in st["lim"]), gray, 1)
    canvas.draw_rect(B_EXIT[0], B_EXIT[1], B_EXIT[2], B_EXIT[3], red, 2)
    canvas.draw_string(B_EXIT[0] + 14, B_EXIT[1] + 10, "EXIT", red, 2)
    for r, n in zip(STRIP, NAMES):
        label = n if n != "SLOT" else "SLOT " + slot
        col = white if st["ready"] else gray
        canvas.draw_rect(r[0], r[1], r[2], r[3], col, 2)
        canvas.draw_string(r[0] + 8, r[1] + 14, label, col, 1)
    return canvas


if __name__ == "__main__":
    try:
        main()
    except Exception:
        log("fatal:\n" + traceback.format_exc())
