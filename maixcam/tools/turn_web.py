#!/usr/bin/env python3
"""Standalone turntable debug web server on MaixCAM 2 (port 8091).

Read/write STM32 turntable commands safely over /dev/ttyS0 without touching camera
or XY axes. Includes exit cleanup (JGS, default soft limits, LM1, AT).
"""
import json
import os
from pathlib import Path
import signal
import sys
import threading
import time as pytime
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

from maix import pinmap, time, uart

UART_DEV = "/dev/ttyS0"
BAUD = 115200
PORT = 8091
HEART_MS = 1000
DEFAULT_LIMITS = (0, 1930, -500, 900)


def now_ms():
    ticks = getattr(time, "ticks_ms", None)
    return int(ticks()) if ticks is not None else int(pytime.monotonic() * 1000)


def check_uart_free():
    own = str(os.getpid())
    owners = []
    for proc in Path("/proc").glob("[0-9]*"):
        if proc.name == own:
            continue
        for fd in (proc / "fd").glob("*"):
            try:
                if os.readlink(str(fd)) == UART_DEV:
                    owners.append(proc.name)
                    break
            except OSError:
                continue
    if owners:
        raise RuntimeError("%s is in use by PID %s; exit pick_place/calib_web first"
                           % (UART_DEV, ", ".join(owners)))


class TurntableController:
    def __init__(self):
        pinmap.set_pin_function("A28", "UART0_TX")
        pinmap.set_pin_function("A29", "UART0_RX")
        self.dev = uart.UART(UART_DEV, BAUD)
        time.sleep_ms(120)
        self.lock = threading.Lock()
        self.abort_flag = threading.Event()
        self.stop_event = threading.Event()
        self.busy = False
        self.alive = False
        self.estop = False
        self.slot = None
        self.pos_xy = (0, 0)
        self.rpm = 8
        self.accel = 180
        self.mode = 2          # 0=闭环相对0xF3, 1=开环相对0xE2, 2=闭环绝对0xF2
        self.pid = [550, 0, 700]
        self.braked = False
        self.brake_en = True
        self.brake_ms = 250
        self.last_cmd_ms = 0
        self.logs = []
        self._init_link()

    def _log(self, msg):
        ts = pytime.strftime("%H:%M:%S")
        self.logs.append("[%s] %s" % (ts, msg))
        if len(self.logs) > 40:
            self.logs = self.logs[-40:]

    def _raw_cmd(self, cmd, timeout_ms=2000):
        try:
            self.dev.read(256)
        except Exception:
            pass
        t0 = now_ms()
        self.dev.write((cmd + "\n").encode("ascii"))
        buf = b""
        while now_ms() - t0 < timeout_ms:
            try:
                chunk = self.dev.read(128)
            except Exception:
                chunk = b""
            if chunk:
                buf += chunk
                if b"\n" in buf:
                    break
            time.sleep_ms(5)
        dt = now_ms() - t0
        line = buf.split(b"\n", 1)[0].decode("ascii", "ignore").strip() if b"\n" in buf else ""
        self.last_cmd_ms = now_ms()
        return line, dt

    def _init_link(self):
        with self.lock:
            rep, _ = self._raw_cmd("?", 1000)
            if rep == "READY":
                self.alive = True
                self._raw_cmd("MD", 1000)
                self._query_pos_locked()
                self._query_brake_locked()
                self._query_mode_locked()
                self._log("已连接 STM32，当前格位 %s" % self.slot)
            else:
                self.alive = False
                self._log("未收到 STM32 应答（请检查 STM32 上电）")

    def _query_pos_locked(self):
        rep, _ = self._raw_cmd("PS", 1000)
        if rep.startswith("POS,"):
            parts = rep.split(",")
            if len(parts) == 4:
                try:
                    self.pos_xy = (int(parts[1]), int(parts[2]))
                    self.slot = int(parts[3])
                    self.alive = True
                    return True
                except ValueError:
                    pass
        return False

    def _query_brake_locked(self):
        rep, _ = self._raw_cmd("TB?", 1000)
        if rep.startswith("TB,"):
            parts = rep.split(",")
            if len(parts) == 3:
                try:
                    self.brake_en = bool(int(parts[1]))
                    self.brake_ms = int(parts[2])
                    return True
                except ValueError:
                    pass
        return False

    def _query_mode_locked(self):
        rep, _ = self._raw_cmd("TMODE?", 1000)
        if rep.startswith("TMODE,"):
            try:
                m = int(rep.split(",")[1])
                if m in (0, 1, 2):
                    self.mode = m
                    return True
            except ValueError:
                pass
        return False

    def heartbeat(self):
        if self.busy or self.stop_event.is_set():
            return
        if now_ms() - self.last_cmd_ms < HEART_MS:
            return
        if not self.lock.acquire(blocking=False):
            return
        try:
            rep, _ = self._raw_cmd("?", 800)
            self.alive = (rep == "READY")
        finally:
            self.lock.release()

    def state(self):
        return {
            "alive": self.alive,
            "busy": self.busy,
            "estop": self.estop,
            "slot": self.slot,
            "rpm": self.rpm,
            "accel": self.accel,
            "mode": self.mode,
            "pid": list(self.pid),
            "braked": self.braked,
            "brake_en": self.brake_en,
            "brake_ms": self.brake_ms,
            "logs": list(reversed(self.logs[-16:])),
        }

    def estop_now(self):
        self.abort_flag.set()
        with self.lock:
            rep, dt = self._raw_cmd("ST", 1000)
            self.estop = True
            self.braked = True
            self._log("急停 ST -> %s (%dms)" % (rep or "超时", dt))
            return rep == "OK"

    def resume(self):
        self.abort_flag.clear()
        with self.lock:
            rep1, _ = self._raw_cmd("EN", 1000)
            rep2, _ = self._raw_cmd("MD", 1000)
            self.estop = False
            self._query_pos_locked()
            self._log("解除急停 EN/MD -> %s/%s" % (rep1 or "超时", rep2 or "超时"))
            return rep1 == "OK" and rep2 == "OK"

    def run_op(self, op, args):
        if op == "estop":
            return self.estop_now(), "已急停"
        if op == "resume":
            ok = self.resume()
            return ok, "已解除急停" if ok else "解除急停失败"

        with self.lock:
            if self.busy:
                return False, "正在执行动作，请稍候"
            self.busy = True
            self.abort_flag.clear()
        try:
            return self._dispatch(op, args)
        finally:
            self.busy = False

    def _dispatch(self, op, args):
        with self.lock:
            if op == "refresh":
                rep, _ = self._raw_cmd("?", 1000)
                self.alive = (rep == "READY")
                if self.alive:
                    self._raw_cmd("MD", 1000)
                    self._query_pos_locked()
                    self._query_brake_locked()
                    self._query_mode_locked()
                return self.alive, "已刷新状态" if self.alive else "STM32 无应答"

            if self.estop:
                return False, "急停锁存中，请先点「解除急停」"

            if op == "rt":
                d = int(args.get("slots", 0))
                if d == 0 or not (-5 <= d <= 5):
                    return False, "格数必须在 -5..+5 之间"
                eff = ((d % 6) + 6) % 6 if self.mode == 2 else abs(d)
                timeout = max(10000, eff * 2500 + self.brake_ms + 3000)
                cmd = "RT%+d" % d
                rep, dt = self._raw_cmd(cmd, timeout)
                self._query_pos_locked()
                if rep == "DONE":
                    self.braked = self.brake_en
                    deg = (eff * 60) if self.mode == 2 else (d * 60)
                    self._log("%s (%+d°) -> DONE (%dms), 格位 %s" % (cmd, deg, dt, self.slot))
                    return True, "完成 %+d° (%dms)" % (deg, dt)
                self._log("%s -> %s (%dms)" % (cmd, rep or "超时", dt))
                return False, "执行失败: %s" % (rep or "超时")

            if op == "ts":
                slot = int(args.get("slot", -1))
                if not (0 <= slot <= 5):
                    return False, "目标格位应为 0..5"
                cmd = "TS%d" % slot
                rep, dt = self._raw_cmd(cmd, 16000 + self.brake_ms)
                self._query_pos_locked()
                if rep == "DONE" and self.slot == slot:
                    self.braked = self.brake_en
                    self._log("%s -> DONE (%dms), 当前格位 %d" % (cmd, dt, self.slot))
                    return True, "已转到 %d 号格 (%dms)" % (slot, dt)
                self._log("%s -> %s, 格位 %s (%dms)" % (cmd, rep or "超时", self.slot, dt))
                return False, "到格失败: %s" % (rep or "超时")

            if op == "circle":
                direction = 1 if int(args.get("dir", 1)) >= 0 else -1
                pause_ms = max(200, min(3000, int(args.get("pause_ms", 1000))))
                cmd = "RT%+d" % direction
                for step in range(1, 7):
                    if self.abort_flag.is_set() or self.stop_event.is_set():
                        self._log("整圈测试已中断（第 %d/6 格）" % step)
                        return False, "已中断"
                    rep, dt = self._raw_cmd(cmd, 8000 + self.brake_ms)
                    self._query_pos_locked()
                    if rep != "DONE":
                        self._log("整圈第 %d 步失败: %s" % (step, rep or "超时"))
                        return False, "第 %d 格失败: %s" % (step, rep or "超时")
                    self.braked = self.brake_en
                    self._log("整圈 %d/6: %s -> 格位 %s (%dms)" % (step, cmd, self.slot, dt))
                    if step < 6:
                        waited = 0
                        while waited < pause_ms and not self.abort_flag.is_set():
                            time.sleep_ms(50)
                            waited += 50
                return True, "一整圈 6 格完成，当前格位 %s" % self.slot

            if op == "backforth":
                slots = int(args.get("slots", 2))
                if slots not in (1, 2, 3):
                    slots = 2
                for d in (slots, -slots):
                    if self.abort_flag.is_set():
                        return False, "已中断"
                    cmd = "RT%+d" % d
                    rep, dt = self._raw_cmd(cmd, 12000 + self.brake_ms)
                    self._query_pos_locked()
                    if rep != "DONE":
                        self._log("往返 %s 失败: %s" % (cmd, rep or "超时"))
                        return False, "往返失败: %s" % (rep or "超时")
                    self.braked = self.brake_en
                    self._log("往返 %s (%+d°) -> 格位 %s (%dms)" % (cmd, d * 60, self.slot, dt))
                    waited = 0
                    while waited < 1000 and not self.abort_flag.is_set():
                        time.sleep_ms(50)
                        waited += 50
                return True, "±%d° 往返完成" % (slots * 60)

            if op == "speed":
                rpm = int(args.get("rpm", 10))
                accel = int(args.get("accel", 40))
                if not (1 <= rpm <= 60) or not (1 <= accel <= 255):
                    return False, "安全范围：转速 1~60 RPM，加速度 1~255"
                cmd = "TP,%d,%d" % (rpm, accel)
                rep, dt = self._raw_cmd(cmd, 1000)
                if rep == "OK":
                    self.rpm, self.accel = rpm, accel
                    self._log("%s -> OK (%dms)" % (cmd, dt))
                    return True, "速度已设为 %d RPM / 加减速 %d" % (rpm, accel)
                return False, "设速失败: %s" % (rep or "超时")

            if op == "mode":
                mode = int(args.get("mode", 0))
                if mode not in (0, 1, 2):
                    return False, "模式应为 0/1/2"
                cmd = "TMODE,%d" % mode
                rep, dt = self._raw_cmd(cmd, 1500)
                if rep == "OK":
                    self.mode = mode
                    if mode == 2:
                        self.braked = False
                    names = {0: "相对闭环(0xF3)", 1: "开环(0xE2)", 2: "绝对闭环(0xF2,零累积误差)"}
                    self._log("%s -> OK (%dms) [%s]" % (cmd, dt, names[mode]))
                    return True, "已切换为%s" % names[mode]
                return False, "切换模式失败: %s" % (rep or "超时")

            if op == "pid":
                kp = int(args.get("p", 800))
                ki = int(args.get("i", 20))
                kd = int(args.get("d", 300))
                if not (0 <= kp <= 100000 and 0 <= ki <= 100000 and 0 <= kd <= 100000):
                    return False, "PID 范围应为 0~100000"
                cmd = "TPID,%d,%d,%d" % (kp, ki, kd)
                rep, dt = self._raw_cmd(cmd, 1000)
                if rep == "OK":
                    self.pid = [kp, ki, kd]
                    self._log("%s -> OK (只改内存，断电恢复)" % cmd)
                    return True, "已写入内存 PID: P=%d I=%d D=%d" % (kp, ki, kd)
                return False, "写 PID 失败: %s" % (rep or "超时")

            if op == "brake_cfg":
                en = 1 if args.get("en", True) else 0
                dms = int(args.get("ms", 250))
                if not (0 <= dms <= 2000):
                    return False, "刹车前等待应为 0~2000 ms"
                cmd = "TB,%d,%d" % (en, dms)
                rep, dt = self._raw_cmd(cmd, 1000)
                if rep == "OK":
                    self.brake_en = bool(en)
                    self.brake_ms = dms
                    self._log("%s -> OK (%dms)" % (cmd, dt))
                    return True, "到位刹车：%s，等待 %d ms" % ("开启" if en else "关闭", dms)
                return False, "设置刹车失败: %s" % (rep or "超时")

            if op == "brake":
                rep, dt = self._raw_cmd("TSTP", 1000)
                if rep == "OK":
                    self.braked = True
                    self._log("TSTP 立即刹车 -> OK (%dms)" % dt)
                    return True, "已刹车抱死"
                return False, "刹车失败: %s" % (rep or "超时")

            if op == "release":
                rep, dt = self._raw_cmd("TCLR", 1000)
                if rep == "OK":
                    self.braked = False
                    self._log("TCLR 解除刹车 -> OK (%dms)" % dt)
                    return True, "已解除转盘刹车"
                return False, "解刹失败: %s" % (rep or "超时")

            return False, "未知操作: %s" % op

    def cleanup(self, faulted=False):
        self.stop_event.set()
        self.abort_flag.set()
        cmds = ["JGS"]
        if faulted:
            cmds.append("ST")
        cmds += ["SL,%d,%d,%d,%d" % DEFAULT_LIMITS, "LM1"]
        if not faulted and not self.estop:
            cmds.append("AT")
        with self.lock:
            for c in cmds:
                try:
                    self._raw_cmd(c, 800)
                except Exception:
                    pass


HTML = """<!doctype html>
<html lang="zh"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>转台手动测试台</title>
<style>
*{box-sizing:border-box}
body{margin:0;padding:14px;font:15px/1.5 system-ui,-apple-system,sans-serif;background:#12151c;color:#e8edf5}
.wrap{max-width:760px;margin:0 auto;display:grid;gap:12px}
.card{background:#1b202b;border:1px solid #2d3546;border-radius:10px;padding:14px}
h1{margin:0 0 10px;font-size:20px;display:flex;justify-content:space-between;align-items:center}
h2{margin:0 0 10px;font-size:15px;color:#8ab4f8}
.status{display:flex;flex-wrap:wrap;gap:10px;align-items:center}
.badge{padding:6px 12px;border-radius:8px;background:#262d3d;font-weight:600}
.slot-big{font-size:22px;color:#7ee787;background:#193524;border:1px solid #2e6b43;padding:6px 16px;border-radius:8px}
.ok{color:#7ee787}.bad{color:#ff7b72}.warn{color:#f2cc60}
.row{display:flex;flex-wrap:wrap;gap:8px;align-items:center;margin-bottom:8px}
.row:last-child{margin-bottom:0}
button{padding:10px 14px;font-size:15px;border-radius:8px;border:1px solid #445069;background:#2a3245;color:#eef3fb;cursor:pointer;font-weight:500}
button:hover:not(:disabled){background:#364159}
button:disabled{opacity:.45;cursor:not-allowed}
button.primary{background:#1f5fa8;border-color:#3a82d4}
button.primary:hover:not(:disabled){background:#2970c2}
button.active{background:#1e6b3a;border-color:#3fb950;color:#fff}
button.danger{background:#a62626;border-color:#e05252;color:#fff;font-weight:700}
button.danger:hover:not(:disabled){background:#c42f2f}
button.amber{background:#7d5215;border-color:#d29922}
input{width:84px;padding:8px;border-radius:6px;border:1px solid #445069;background:#11151d;color:#fff;font-size:15px}
label{color:#b7c2d6;font-size:14px}
#msg{min-height:24px;color:#f2cc60;font-weight:500;margin-top:6px}
.log{background:#0d1016;border:1px solid #252c3b;border-radius:8px;padding:10px;font:13px/1.6 ui-monospace,Consolas,monospace;color:#9fb0c9;max-height:220px;overflow:auto;white-space:pre-wrap}
.slots button{min-width:86px}
</style></head><body>
<div class="wrap">
 <div class="card">
  <h1><span>转台手动测试台</span>
   <span class="row" style="margin:0">
    <button class="danger" onclick="estop()">急停 ST</button>
    <button class="amber" onclick="op('resume')">解除急停</button>
    <button onclick="op('refresh')">刷新</button>
    <button onclick="shutdownApp()" title="关闭本网页并释放串口，方便切回点哪抓哪">退出释放串口</button>
   </span>
  </h1>
  <div class="status">
   <div class="slot-big">当前格位：<span id="slot">-</span></div>
   <div class="badge" id="alive">通信：检测中</div>
   <div class="badge" id="modeTag">模式：闭环</div>
   <div class="badge" id="speedTag">速度：10 RPM / 加减速 40</div>
   <div class="badge" id="brakeTag">刹车：-</div>
  </div>
  <div id="msg"></div>
 </div>

 <div class="card">
  <h2>1. 相对角度转动（不改变 0~5 格位编号规则）</h2>
  <div class="row">
   <span style="width:46px;color:#7ee787;font-weight:600">正转</span>
   <button class="act" onclick="op('rt',{slots:1})">+60° (1格)</button>
   <button class="act" onclick="op('rt',{slots:2})">+120° (2格)</button>
   <button class="act" onclick="op('rt',{slots:3})">+180° (3格)</button>
   <button class="act" onclick="op('rt',{slots:5})">+300° (5格)</button>
  </div>
  <div class="row">
   <span style="width:46px;color:#ffa657;font-weight:600">反转</span>
   <button class="act" onclick="op('rt',{slots:-1})">-60° (1格)</button>
   <button class="act" onclick="op('rt',{slots:-2})">-120° (2格)</button>
   <button class="act" onclick="op('rt',{slots:-3})">-180° (3格)</button>
   <button class="act" onclick="op('rt',{slots:-5})">-300° (5格)</button>
  </div>
 </div>

 <div class="card">
  <h2>2. 就近转到指定格位（TS0 ~ TS5）</h2>
  <div class="row slots" id="slotBtns">
   <button class="act" data-s="0" onclick="op('ts',{slot:0})">0 号格</button>
   <button class="act" data-s="1" onclick="op('ts',{slot:1})">1 号格</button>
   <button class="act" data-s="2" onclick="op('ts',{slot:2})">2 号格</button>
   <button class="act" data-s="3" onclick="op('ts',{slot:3})">3 号格</button>
   <button class="act" data-s="4" onclick="op('ts',{slot:4})">4 号格</button>
   <button class="act" data-s="5" onclick="op('ts',{slot:5})">5 号格</button>
  </div>
  <div class="row" style="margin-top:10px">
   <button class="act primary" onclick="op('circle',{dir:1,pause_ms:1000})">正转一整圈 (6×60°)</button>
   <button class="act primary" onclick="op('circle',{dir:-1,pause_ms:1000})">反转一整圈 (6×-60°)</button>
   <button class="act" onclick="op('backforth',{slots:2})">±120° 往返测精度</button>
  </div>
 </div>

 <div class="card">
  <h2>3. 刹车、模式与速度调节（即时生效，断电恢复默认）</h2>
  <div class="row">
   <button class="act" onclick="op('brake')">立即刹车 (抱死)</button>
   <button class="act" onclick="op('release')">解除刹车 (手可转)</button>
  </div>
  <div class="row">
   <button class="act" id="btnModeAbs" onclick="op('mode',{mode:2})">绝对闭环 (0xF2·不累积误差)</button>
   <button class="act" id="btnModeRel" onclick="op('mode',{mode:0})">相对闭环 (0xF3·双向)</button>
   <button class="act" id="btnModeOpen" onclick="op('mode',{mode:1})">开环 (0xE2)</button>
  </div>
  <div class="row">
   <button class="act" id="btnBrakeOn" onclick="applyBrakeCfg(true)">到位自动刹车：开</button>
   <button class="act" id="btnBrakeOff" onclick="applyBrakeCfg(false)">到位自动刹车：关</button>
   <label>刹车前等待 ms <input id="brakeMs" type="number" min="0" max="2000" value="250"></label>
   <button class="act primary" onclick="applyBrakeCfg()">应用刹车等待</button>
  </div>
  <div class="row">
   <span style="color:#9fb0c9;font-size:13px">等待快捷档：</span>
   <button class="act" onclick="setBrakePreset(20)">20 ms</button>
   <button class="act" onclick="setBrakePreset(150)">150 ms</button>
   <button class="act" onclick="setBrakePreset(250)">250 ms</button>
   <button class="act" onclick="setBrakePreset(400)">400 ms</button>
   <button class="act" onclick="setBrakePreset(600)">600 ms</button>
  </div>
  <div class="row">
   <label>转速 RPM <input id="rpm" type="number" min="1" max="60" value="8"></label>
   <label>加减速档 <input id="accel" type="number" min="1" max="255" value="180"></label>
   <button class="act" onclick="applySpeed()">应用速度</button>
  </div>
 </div>

 <div class="card">
  <h2>4. 在线调位置环 PID（只改内存，断电即恢复出厂）</h2>
  <div class="row">
   <label>P <input id="kp" type="number" min="0" max="100000" value="550"></label>
   <label>I <input id="ki" type="number" min="0" max="100000" value="0"></label>
   <label>D <input id="kd" type="number" min="0" max="100000" value="700"></label>
   <button class="act primary" onclick="applyPid()">写入 PID</button>
  </div>
  <div class="row">
   <span style="color:#9fb0c9;font-size:13px">常用参考档：</span>
   <button class="act" onclick="setPidPreset(800,20,300)">800 / 20 / 300 (原值)</button>
   <button class="act" onclick="setPidPreset(550,0,700)">550 / 0 / 700</button>
   <button class="act" onclick="setPidPreset(450,0,650)">450 / 0 / 650</button>
   <button class="act" onclick="setPidPreset(400,0,600)">400 / 0 / 600</button>
   <button class="act" onclick="setPidPreset(380,5,650)">380 / 5 / 650</button>
  </div>
 </div>

 <div class="card">
  <h2>运行日志</h2>
  <div class="log" id="log">等待连接...</div>
 </div>
</div>
<script>
let busyLocal = false;
let curBrakeEn = true;
let brakeInit = false;
function $(id){return document.getElementById(id);}
function setDisabled(dis){
  document.querySelectorAll('button.act').forEach(b => b.disabled = dis);
}
function render(s){
  $('slot').textContent = (s.slot === null || s.slot === undefined) ? '-' : s.slot;
  $('alive').innerHTML = '通信：' + (s.alive ? '<span class="ok">正常</span>' : '<span class="bad">断开</span>')
    + (s.estop ? ' <span class="bad">[急停锁存]</span>' : '');
  const modeNames = {0: '相对闭环(0xF3)', 1: '开环(0xE2)', 2: '绝对闭环(0xF2·零累积)'};
  $('modeTag').textContent = '模式：' + (modeNames[s.mode] || '未知');
  $('speedTag').textContent = '速度：' + s.rpm + ' RPM / 加减速 ' + s.accel;
  curBrakeEn = !!s.brake_en;
  if(!brakeInit && typeof s.brake_ms === 'number'){ brakeInit = true; $('brakeMs').value = s.brake_ms; }
  $('brakeTag').textContent = '到位刹车：' + (s.brake_en ? ('开 (' + s.brake_ms + 'ms)') : ('关 (' + s.brake_ms + 'ms)'))
    + ' · ' + (s.braked ? '抱死中' : '未抱死');
  $('btnModeAbs').classList.toggle('active', s.mode === 2);
  $('btnModeRel').classList.toggle('active', s.mode === 0);
  $('btnModeOpen').classList.toggle('active', s.mode === 1);
  $('btnBrakeOn').classList.toggle('active', !!s.brake_en);
  $('btnBrakeOff').classList.toggle('active', !s.brake_en);
  document.querySelectorAll('#slotBtns button').forEach(b => {
    b.classList.toggle('active', Number(b.dataset.s) === s.slot);
  });
  $('log').textContent = (s.logs && s.logs.length) ? s.logs.join('\\n') : '暂无日志';
  setDisabled(busyLocal || s.busy || !s.alive);
}
async function poll(){
  try{
    const r = await fetch('/api/state');
    if(r.ok) render(await r.json());
  }catch(e){
    $('alive').innerHTML = '通信：<span class="bad">网页服务已断开</span>';
    setDisabled(true);
  }
}
async function op(name, args){
  if(busyLocal) return;
  busyLocal = true;
  setDisabled(true);
  $('msg').textContent = '执行中...';
  try{
    const r = await fetch('/api/op', {
      method:'POST',
      headers:{'Content-Type':'application/json'},
      body: JSON.stringify({op:name, args:args||{}})
    });
    const j = await r.json();
    $('msg').textContent = (j.ok ? '✓ ' : '✗ ') + (j.msg || '');
    if(j.state) render(j.state);
  }catch(e){
    $('msg').textContent = '请求失败: ' + e;
  }finally{
    busyLocal = false;
    poll();
  }
}
async function estop(){
  $('msg').textContent = '正在发送急停...';
  try{
    const r = await fetch('/api/op', {
      method:'POST',
      headers:{'Content-Type':'application/json'},
      body: JSON.stringify({op:'estop', args:{}})
    });
    const j = await r.json();
    $('msg').textContent = j.msg || '已急停';
    if(j.state) render(j.state);
  }catch(e){
    $('msg').textContent = '急停发送失败: ' + e;
  }
}
function applyBrakeCfg(enOverride){
  const en = (typeof enOverride === 'boolean') ? enOverride : curBrakeEn;
  op('brake_cfg', {en: en, ms: Number($('brakeMs').value)});
}
function setBrakePreset(ms){
  $('brakeMs').value = ms;
  applyBrakeCfg(true);
}
function applySpeed(){
  op('speed', {rpm: Number($('rpm').value), accel: Number($('accel').value)});
}
function applyPid(){
  op('pid', {p: Number($('kp').value), i: Number($('ki').value), d: Number($('kd').value)});
}
function setPidPreset(p,i,d){
  $('kp').value = p; $('ki').value = i; $('kd').value = d;
  applyPid();
}
async function shutdownApp(){
  if(!confirm('关闭转台测试网页并释放 STM32 串口？')) return;
  try{ await fetch('/api/shutdown', {method:'POST'}); }catch(e){}
  $('msg').textContent = '服务已安全退出并释放串口，可以关闭此页面。';
  setDisabled(true);
}
poll();
setInterval(poll, 1500);
</script></body></html>
"""


def main():
    check_uart_free()
    ctrl = TurntableController()
    faulted = [False]
    server_ref = [None]

    def on_sig(signum, frame):
        ctrl.stop_event.set()
        if server_ref[0] is not None:
            threading.Thread(target=server_ref[0].shutdown, daemon=True).start()

    for name in ("SIGTERM", "SIGINT", "SIGHUP"):
        sig = getattr(signal, name, None)
        if sig is not None:
            if name == "SIGHUP" and signal.getsignal(sig) == signal.SIG_IGN:
                continue
            signal.signal(sig, on_sig)

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, fmt, *args):
            pass

        def _send(self, code, body, ctype):
            if isinstance(body, str):
                body = body.encode("utf-8")
            self.send_response(code)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            if self.path in ("/", "/index.html"):
                self._send(200, HTML, "text/html; charset=utf-8")
            elif self.path == "/api/state":
                self._send(200, json.dumps(ctrl.state()), "application/json")
            else:
                self._send(404, "not found", "text/plain")

        def do_POST(self):
            if self.path == "/api/shutdown":
                self._send(200, json.dumps({"ok": True}), "application/json")
                ctrl.stop_event.set()
                threading.Thread(target=server_ref[0].shutdown, daemon=True).start()
                return
            if self.path == "/api/op":
                length = int(self.headers.get("Content-Length", "0"))
                raw = self.rfile.read(length) if length > 0 else b"{}"
                try:
                    req = json.loads(raw.decode("utf-8"))
                except Exception:
                    self._send(400, json.dumps({"ok": False, "msg": "bad json"}), "application/json")
                    return
                ok, msg = ctrl.run_op(req.get("op", ""), req.get("args", {}))
                self._send(200, json.dumps({"ok": ok, "msg": msg, "state": ctrl.state()}), "application/json")
                return
            self._send(404, "not found", "text/plain")

    def hb_loop():
        while not ctrl.stop_event.is_set():
            ctrl.heartbeat()
            pytime.sleep(0.3)

    hb_thread = threading.Thread(target=hb_loop, daemon=True)
    hb_thread.start()

    try:
        srv = ThreadingHTTPServer(("0.0.0.0", PORT), Handler)
        server_ref[0] = srv
        print("turn_web listening on http://0.0.0.0:%d/" % PORT, flush=True)
        srv.serve_forever()
    except BaseException:
        faulted[0] = True
        raise
    finally:
        ctrl.cleanup(faulted=faulted[0])


if __name__ == "__main__":
    main()
