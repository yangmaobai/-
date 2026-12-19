#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Standalone turntable speed & precision tuning web server.

Designed for MaixCAM 2 (/dev/ttyS0 -> STM32 USART1, 115200 8N1) with zero
third-party dependencies, plus a built-in `--sim` dry-run simulator so the
UI and protocol can be previewed and tested on a PC without hardware.

STM32 protocol compatibility (stm32_snapshot/f103_remote/f103_remote_main.c):
  - TP,<rpm>,<accel>     Live cruise RPM (1..200) & accel (1..255) -> OK
  - TP?                  Optional query (if patched firmware is flashed) -> TP,<rpm>,<accel>
  - TB,<en>,<ms> / TB?   Auto-brake enable (0/1) & settle wait (0..2000 ms) -> OK / TB,<en>,<ms>
  - TMODE,<0|1|2>        0=rel closed 0xF3, 1=open 0xE2, 2=abs closed 0xF2 + zero origin (0xF8)
  - TMODE?               Query mode -> TMODE,<m>
  - TS<0..5>             Move to slot 0..5 -> DONE
  - RT<+-1..+-5>         Move relative slots -> DONE (in mode 2 wraps forward 1..5)
  - TPID,<p>,<i>,<d>     Write RAM PID (0x63) -> OK
  - QPID                 Query PID (0x27, needs PA3 RX) -> PID,<p>,<i>,<d>
  - TSTP / TCLR          Manual brake (0xFC) / release (0xFB) -> OK
  - PS / ? / MD / AT / EN / ST
"""

import argparse
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import math
import os
from pathlib import Path
import signal
import sys
import threading
import time as pytime

HERE = Path(__file__).resolve().parent
PAGE_PATH = HERE / "page.html"
PRESET_PATH = HERE / "turntable_preset.json"

UART_DEV = "/dev/ttyS0"
BAUD = 115200
DEFAULT_PORT = 8092
HEART_MS = 1000
DEFAULT_LIMITS = (0, 1930, -500, 900)

COUNTS_PER_REV = 51200
N_SLOTS = 6
RAMP_SCALE_DEFAULT = 1000

# Firmware defaults in stm32_snapshot/f103_remote/f103_remote_main.c (2026-12-18)
FW_DEFAULT_RPM = 8
FW_DEFAULT_ACCEL = 180
FW_DEFAULT_BRAKE_EN = False
FW_DEFAULT_BRAKE_MS = 450
FW_DEFAULT_MODE = 2
FW_DEFAULT_PID = [550, 0, 700]

# Safety bounds in UI (firmware accepts TP rpm up to 200, but >100 is unsafe for large-inertia tray)
MAX_SAFE_RPM = 100
WARN_RPM = 35


def f1_ramp_ms(rpm, accel, scale_permille=RAMP_SCALE_DEFAULT):
    """Exact port of f1_ramp_ms() from firmware/f103_remote/f103_logic.c."""
    rpm = max(1, int(rpm))
    accel = max(0, min(255, int(accel)))
    if accel == 0:
        return 0
    us = rpm * (256 - accel) * 50
    return (us * int(scale_permille) + 999999) // 1000000


def f1_move_ms(counts, rpm, accel, scale_permille=RAMP_SCALE_DEFAULT, counts_per_rev=COUNTS_PER_REV):
    """Exact port of f1_move_ms() from firmware/f103_remote/f103_logic.c."""
    d = abs(int(counts))
    if d == 0:
        return 0
    rpm = max(1, int(rpm))
    counts_per_rev = max(1, int(counts_per_rev))
    den = counts_per_rev * rpm
    cruise_num = d * 60000
    cruise = (cruise_num + den - 1) // den
    ramp = f1_ramp_ms(rpm, accel, scale_permille)
    if cruise >= ramp:
        return int(cruise + ramp)
    val = (cruise_num * ramp + den - 1) // den
    root = math.isqrt(val)
    if root * root < val:
        root += 1
    return int(2 * root)


def predict_turn_ms(slots, rpm, accel, settle_ms):
    """Predict STM32 blocking move duration (ms) for `slots` 60-deg steps."""
    slots = abs(int(slots))
    if slots == 0:
        return 0
    step_counts = (slots * COUNTS_PER_REV + 3) // N_SLOTS
    return f1_move_ms(step_counts, rpm, accel) + max(0, int(settle_ms))


def now_ms():
    return int(pytime.monotonic() * 1000)


def check_uart_free(uart_dev=UART_DEV):
    """Refuse to open /dev/ttyS0 if another MaixCAM app holds it."""
    proc_root = Path("/proc")
    if not proc_root.exists():
        return
    own = str(os.getpid())
    owners = []
    for proc in proc_root.glob("[0-9]*"):
        if proc.name == own:
            continue
        fd_dir = proc / "fd"
        if not fd_dir.exists():
            continue
        for fd in fd_dir.glob("*"):
            try:
                if os.readlink(str(fd)) == uart_dev:
                    owners.append(proc.name)
                    break
            except OSError:
                continue
    if owners:
        raise RuntimeError(
            "%s is currently used by PID %s; please exit pick_place / calib_web / turn_web first"
            % (uart_dev, ", ".join(owners))
        )


# --------------------------- Serial Transports --------------------------- #

class MaixUartTransport:
    def __init__(self, dev_path=UART_DEV, baud=BAUD):
        check_uart_free(dev_path)
        from maix import pinmap, time as mtime, uart
        pinmap.set_pin_function("A28", "UART0_TX")
        pinmap.set_pin_function("A29", "UART0_RX")
        self.dev = uart.UART(dev_path, baud)
        self.mtime = mtime
        self.mtime.sleep_ms(120)
        self.name = "MaixCAM UART (%s @ %d)" % (dev_path, baud)

    def clear_rx(self):
        try:
            self.dev.read(256)
        except Exception:
            pass

    def write_line(self, line):
        self.dev.write((line + "\n").encode("ascii"))

    def read_chunk(self):
        try:
            return self.dev.read(128) or b""
        except Exception:
            return b""

    def close(self):
        pass


class PySerialTransport:
    def __init__(self, port, baud=BAUD):
        import serial  # optional on PC
        self.ser = serial.Serial(port, baudrate=baud, timeout=0.01)
        pytime.sleep(0.12)
        self.name = "PC Serial (%s @ %d)" % (port, baud)

    def clear_rx(self):
        try:
            self.ser.reset_input_buffer()
        except Exception:
            pass

    def write_line(self, line):
        self.ser.write((line + "\n").encode("ascii"))
        self.ser.flush()

    def read_chunk(self):
        try:
            n = self.ser.in_waiting
            return self.ser.read(n if n > 0 else 1) or b""
        except Exception:
            return b""

    def close(self):
        try:
            self.ser.close()
        except Exception:
            pass


class SimStm32Transport:
    """In-memory STM32 turntable firmware simulator for PC preview & testing."""

    def __init__(self, time_scale=0.15, support_tp_query=False):
        self.time_scale = max(0.0, float(time_scale))
        self.support_tp_query = bool(support_tp_query)
        self.name = "SIM STM32 (time_scale=%.2fx)" % self.time_scale
        self.rx_buf = bytearray()
        self.slot = 0
        self.tt_rem = 0
        self.tt_abs = 0
        self.rpm = FW_DEFAULT_RPM
        self.accel = FW_DEFAULT_ACCEL
        self.mode = FW_DEFAULT_MODE
        self.brake_en = 0
        self.brake_ms = FW_DEFAULT_BRAKE_MS
        self.braked = 0
        self.estop = 0
        self.auto = 0
        self.pid = list(FW_DEFAULT_PID)
        self._lock = threading.Lock()

    def clear_rx(self):
        with self._lock:
            self.rx_buf.clear()

    def _reply(self, s):
        with self._lock:
            self.rx_buf.extend((s + "\n").encode("ascii"))

    def _move_slots(self, d):
        eff = d
        if self.mode == 2:
            eff = eff % N_SLOTS
            if eff < 0:
                eff += N_SLOTS
            if eff == 0:
                return
        if self.braked:
            self.braked = 0
        num = self.tt_rem + eff * COUNTS_PER_REV
        step = (num + 3) // N_SLOTS if num >= 0 else (num - 3) // N_SLOTS
        self.tt_rem = num - step * N_SLOTS
        if step == 0:
            return
        sim_ms = f1_move_ms(step, self.rpm, self.accel) + self.brake_ms
        if self.time_scale > 0:
            pytime.sleep((sim_ms * self.time_scale) / 1000.0)
        if self.mode == 2:
            self.tt_abs += step
        if self.brake_en:
            self.braked = 1
        self.slot = (self.slot + eff) % N_SLOTS

    def write_line(self, line):
        cmd = line.strip()
        up = cmd.upper()
        if up == "?":
            self._reply("READY")
            return
        if up == "PS":
            self._reply("POS,0,0,%d" % self.slot)
            return
        if up == "ST":
            self.estop = 1
            self.braked = 1
            self._reply("OK")
            return
        if self.estop:
            if up in ("MD", "EN"):
                self.estop = 0
                if up == "MD":
                    self.auto = 0
                self._reply("OK")
            else:
                self._reply("ERR")
            return
        if up == "MD":
            self.auto = 0
            self._reply("OK")
            return
        if up == "AT":
            self.auto = 1
            self._reply("OK")
            return
        if up == "EN":
            self._reply("OK")
            return
        if up in ("JGS", "LM1") or up.startswith("SL,"):
            self._reply("OK")
            return
        if self.auto:
            self._reply("ERR")
            return
        if up == "TMODE?":
            self._reply("TMODE,%d" % self.mode)
            return
        if up in ("TMODE,0", "TMODE,1", "TMODE,2"):
            m = int(up.split(",")[1])
            self.mode = m
            if m == 2:
                self.slot = 0
                self.tt_abs = 0
                self.tt_rem = 0
                self.braked = 0
            self._reply("OK")
            return
        if up == "TB?":
            self._reply("TB,%d,%d" % (self.brake_en, self.brake_ms))
            return
        if up.startswith("TB,"):
            parts = up.split(",")
            if len(parts) == 3:
                en, dms = int(parts[1]), int(parts[2])
                if en in (0, 1) and 0 <= dms <= 2000:
                    self.brake_en = en
                    self.brake_ms = dms
                    self._reply("OK")
                    return
            self._reply("ERR")
            return
        if up == "TP?":
            if self.support_tp_query:
                self._reply("TP,%d,%d" % (self.rpm, self.accel))
            else:
                self._reply("ERR")
            return
        if up.startswith("TPID,"):
            parts = up.split(",")
            if len(parts) == 4:
                vals = [int(x) for x in parts[1:]]
                if all(0 <= v <= 100000 for v in vals):
                    self.pid = vals
                    self._reply("OK")
                    return
            self._reply("ERR")
            return
        if up == "QPID":
            self._reply("PID,%d,%d,%d" % tuple(self.pid))
            return
        if up.startswith("TP,"):
            parts = up.split(",")
            if len(parts) == 3:
                a, b = int(parts[1]), int(parts[2])
                if 1 <= a <= 200 and 1 <= b <= 255:
                    self.rpm = a
                    self.accel = b
                    self._reply("OK")
                    return
            self._reply("ERR")
            return
        if up == "TSTP":
            self.braked = 1
            self._reply("OK")
            return
        if up == "TCLR":
            self.braked = 0
            self._reply("OK")
            return
        if up.startswith("RT"):
            try:
                d = int(up[2:])
            except ValueError:
                self._reply("ERR")
                return
            if d == 0 or not (-5 <= d <= 5):
                self._reply("ERR")
                return
            self._move_slots(d)
            self._reply("DONE")
            return
        if up.startswith("TS"):
            try:
                slot = int(up[2:])
            except ValueError:
                self._reply("ERR")
                return
            if not (0 <= slot <= 5):
                self._reply("ERR")
                return
            if slot != self.slot:
                d = slot - self.slot
                if self.mode == 2:
                    if d <= 0:
                        d += N_SLOTS
                else:
                    if d > 3:
                        d -= N_SLOTS
                    if d < -3:
                        d += N_SLOTS
                self._move_slots(d)
            self._reply("DONE")
            return
        self._reply("ERR")

    def read_chunk(self):
        with self._lock:
            if not self.rx_buf:
                return b""
            data = bytes(self.rx_buf)
            self.rx_buf.clear()
            return data

    def close(self):
        pass


# --------------------------- Controller Logic --------------------------- #

class TurntableTuner:
    def __init__(self, transport, preset_path=PRESET_PATH, sim_mode=False):
        self.transport = transport
        self.preset_path = Path(preset_path)
        self.sim_mode = bool(sim_mode)
        self.lock = threading.Lock()
        self.abort_flag = threading.Event()
        self.stop_event = threading.Event()

        self.busy = False
        self.busy_label = ""
        self.alive = False
        self.estop = False
        self.slot = None
        self.pos_xy = (0, 0)

        self.rpm = FW_DEFAULT_RPM
        self.accel = FW_DEFAULT_ACCEL
        self.rpm_synced = False   # True after TP? succeeds or user sends TP
        self.tp_query_supported = None

        self.mode = FW_DEFAULT_MODE
        self.pid = list(FW_DEFAULT_PID)
        self.braked = False
        self.brake_en = FW_DEFAULT_BRAKE_EN
        self.brake_ms = FW_DEFAULT_BRAKE_MS

        self.last_cmd_ms = 0
        self.logs = []
        self.measurements = []    # list of recent move timing records
        self.saved_preset = self._load_preset()
        self._init_link()

    def _log(self, msg):
        ts = pytime.strftime("%H:%M:%S")
        self.logs.append("[%s] %s" % (ts, msg))
        if len(self.logs) > 80:
            self.logs = self.logs[-80:]

    def _load_preset(self):
        if not self.preset_path.exists():
            return None
        try:
            with open(self.preset_path, "r", encoding="utf-8") as f:
                data = json.load(f)
            if isinstance(data, dict) and "rpm" in data and "accel" in data:
                return data
        except Exception:
            pass
        return None

    def _save_preset(self, note=""):
        payload = {
            "rpm": int(self.rpm),
            "accel": int(self.accel),
            "brake_en": bool(self.brake_en),
            "brake_ms": int(self.brake_ms),
            "mode": int(self.mode),
            "pid": list(self.pid),
            "note": str(note or ""),
            "saved_at": pytime.strftime("%Y-%m-%d %H:%M:%S"),
        }
        tmp = self.preset_path.with_suffix(".tmp")
        with open(tmp, "w", encoding="utf-8") as f:
            json.dump(payload, f, ensure_ascii=False, indent=2)
        os.replace(tmp, self.preset_path)
        self.saved_preset = payload
        return payload

    def _raw_cmd(self, cmd, timeout_ms=2000):
        self.transport.clear_rx()
        t0 = now_ms()
        self.transport.write_line(cmd)
        buf = b""
        while now_ms() - t0 < timeout_ms:
            chunk = self.transport.read_chunk()
            if chunk:
                buf += chunk
                if b"\n" in buf:
                    break
            pytime.sleep(0.004)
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
                self._query_tp_locked()
                self._log(
                    "已连接 %s | 格位=%s 模式=%d 停稳=%dms(刹车=%s)"
                    % (self.transport.name, self.slot, self.mode, self.brake_ms, "开" if self.brake_en else "关")
                )
            else:
                self.alive = False
                self._log("未收到 STM32 应答（请检查 24V / STM32 上电与 UART0 接线）")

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

    def _query_tp_locked(self):
        rep, _ = self._raw_cmd("TP?", 600)
        if rep.startswith("TP,"):
            parts = rep.split(",")
            if len(parts) == 3:
                try:
                    self.rpm = int(parts[1])
                    self.accel = int(parts[2])
                    self.rpm_synced = True
                    self.tp_query_supported = True
                    return True
                except ValueError:
                    pass
        self.tp_query_supported = False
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

    def _calc_timeout_ms(self, eff_slots):
        est = predict_turn_ms(max(1, abs(eff_slots)), self.rpm, self.accel, self.brake_ms)
        return max(8000, int(est * 1.6) + 4000)

    def _record_move(self, cmd, from_slot, to_slot, eff_slots, actual_ms, ok):
        model_ms = predict_turn_ms(eff_slots, self.rpm, self.accel, self.brake_ms)
        deg = eff_slots * 60
        deg_per_s = round((deg * 1000.0 / actual_ms), 1) if (actual_ms > 0 and deg > 0) else 0.0
        rec = {
            "ts": pytime.strftime("%H:%M:%S"),
            "cmd": cmd,
            "from_slot": from_slot,
            "to_slot": to_slot,
            "eff_slots": eff_slots,
            "deg": deg,
            "rpm": self.rpm,
            "accel": self.accel,
            "brake_en": self.brake_en,
            "brake_ms": self.brake_ms,
            "mode": self.mode,
            "actual_ms": int(actual_ms),
            "model_ms": int(model_ms),
            "delta_ms": int(actual_ms - model_ms),
            "deg_per_s": deg_per_s,
            "ok": bool(ok),
        }
        self.measurements.append(rec)
        if len(self.measurements) > 60:
            self.measurements = self.measurements[-60:]
        return rec

    def _sleep_cancelable(self, ms):
        waited = 0
        while waited < ms and not self.abort_flag.is_set() and not self.stop_event.is_set():
            step = min(50, ms - waited)
            pytime.sleep(step / 1000.0)
            waited += step

    def export_snippets(self):
        c60 = predict_turn_ms(1, self.rpm, self.accel, self.brake_ms)
        c180 = predict_turn_ms(3, self.rpm, self.accel, self.brake_ms)
        c300 = predict_turn_ms(5, self.rpm, self.accel, self.brake_ms)
        tp_cmd = "TP,%d,%d" % (self.rpm, self.accel)
        tb_cmd = "TB,%d,%d" % (1 if self.brake_en else 0, self.brake_ms)
        uart_cmds = "%s\n%s" % (tp_cmd, tb_cmd)
        fw_macros = (
            "#define TT_RPM             %du\n"
            "#define TT_ACCEL           %du\n"
            "#define TT_BRAKE_MARGIN_MS %du\n"
            "/* s_tt_brake_en = %du; 60°≈%dms, 180°≈%dms, 300°≈%dms */"
            % (self.rpm, self.accel, self.brake_ms, 1 if self.brake_en else 0, c60, c180, c300)
        )
        pick_place_json = json.dumps(
            {
                "turntable_rpm": self.rpm,
                "turntable_accel": self.accel,
                "turntable_brake_en": 1 if self.brake_en else 0,
                "turntable_settle_ms": self.brake_ms,
            },
            ensure_ascii=False,
            indent=2,
        )
        return {
            "tp_cmd": tp_cmd,
            "tb_cmd": tb_cmd,
            "uart_cmds": uart_cmds,
            "fw_macros": fw_macros,
            "pick_place_json": pick_place_json,
        }

    def state(self):
        est = {
            "60": predict_turn_ms(1, self.rpm, self.accel, self.brake_ms),
            "120": predict_turn_ms(2, self.rpm, self.accel, self.brake_ms),
            "180": predict_turn_ms(3, self.rpm, self.accel, self.brake_ms),
            "300": predict_turn_ms(5, self.rpm, self.accel, self.brake_ms),
        }
        base_est = {
            "60": predict_turn_ms(1, FW_DEFAULT_RPM, FW_DEFAULT_ACCEL, FW_DEFAULT_BRAKE_MS),
            "120": predict_turn_ms(2, FW_DEFAULT_RPM, FW_DEFAULT_ACCEL, FW_DEFAULT_BRAKE_MS),
            "180": predict_turn_ms(3, FW_DEFAULT_RPM, FW_DEFAULT_ACCEL, FW_DEFAULT_BRAKE_MS),
            "300": predict_turn_ms(5, FW_DEFAULT_RPM, FW_DEFAULT_ACCEL, FW_DEFAULT_BRAKE_MS),
        }
        return {
            "alive": self.alive,
            "busy": self.busy,
            "busy_label": self.busy_label,
            "estop": self.estop,
            "sim_mode": self.sim_mode,
            "transport": self.transport.name,
            "slot": self.slot,
            "pos_xy": list(self.pos_xy),
            "rpm": self.rpm,
            "accel": self.accel,
            "rpm_synced": self.rpm_synced,
            "tp_query_supported": self.tp_query_supported,
            "mode": self.mode,
            "pid": list(self.pid),
            "braked": self.braked,
            "brake_en": self.brake_en,
            "brake_ms": self.brake_ms,
            "est_ms": est,
            "baseline_ms": base_est,
            "fw_defaults": {
                "rpm": FW_DEFAULT_RPM,
                "accel": FW_DEFAULT_ACCEL,
                "brake_en": FW_DEFAULT_BRAKE_EN,
                "brake_ms": FW_DEFAULT_BRAKE_MS,
                "mode": FW_DEFAULT_MODE,
                "pid": list(FW_DEFAULT_PID),
            },
            "saved_preset": self.saved_preset,
            "measurements": list(reversed(self.measurements[-25:])),
            "logs": list(reversed(self.logs[-30:])),
            "snippets": self.export_snippets(),
        }

    def estop_now(self):
        self.abort_flag.set()
        with self.lock:
            rep, dt = self._raw_cmd("ST", 1000)
            self.estop = True
            self.braked = True
            self._log("急停 ST -> %s (%dms)" % (rep or "超时", dt))
            return rep == "OK"

    def abort_sequence(self):
        self.abort_flag.set()
        self._log("已请求停止当前测试序列（等待当前单步完成后停止）")
        return True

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
            return self.estop_now(), "已发送急停 ST"
        if op == "abort":
            self.abort_sequence()
            return True, "已请求中断测试序列"
        if op == "resume":
            ok = self.resume()
            return ok, "已解除急停并恢复 MD 手动模式" if ok else "解除急停失败"
        if op == "clear_measurements":
            self.measurements.clear()
            self._log("已清空实测耗时记录")
            return True, "已清空实测记录"

        with self.lock:
            if self.busy:
                return False, "正在执行「%s」，请稍候或点急停/中断" % (self.busy_label or "动作")
            self.busy = True
            self.busy_label = op
            self.abort_flag.clear()
        try:
            return self._dispatch(op, args or {})
        finally:
            self.busy = False
            self.busy_label = ""

    def _exec_rt_locked(self, slots):
        d = int(slots)
        if d == 0 or not (-5 <= d <= 5):
            return False, "格数必须在 -5..+5 且非 0", None
        from_slot = self.slot
        eff = ((d % N_SLOTS) + N_SLOTS) % N_SLOTS if self.mode == 2 else abs(d)
        timeout = self._calc_timeout_ms(eff)
        cmd = "RT%+d" % d
        rep, dt = self._raw_cmd(cmd, timeout)
        self._query_pos_locked()
        ok = (rep == "DONE")
        rec = self._record_move(cmd, from_slot, self.slot, eff, dt, ok)
        if ok:
            self.braked = self.brake_en
            self._log(
                "%s (%d° | %d RPM/acc %d/等%dms) -> DONE 实测 %dms (理论 %dms, 差 %+dms) 格位 %s->%s"
                % (cmd, rec["deg"], self.rpm, self.accel, self.brake_ms, dt, rec["model_ms"], rec["delta_ms"], from_slot, self.slot)
            )
            return True, "完成 %s (%d°): 实测 %dms (理论 %dms)" % (cmd, rec["deg"], dt, rec["model_ms"]), rec
        self._log("%s -> %s (%dms)" % (cmd, rep or "超时", dt))
        return False, "%s 执行失败: %s" % (cmd, rep or "超时"), rec

    def _exec_ts_locked(self, target_slot):
        slot = int(target_slot)
        if not (0 <= slot <= 5):
            return False, "目标格位应为 0..5", None
        from_slot = self.slot
        if from_slot is not None and from_slot == slot:
            eff = 0
        elif from_slot is None:
            eff = 5
        elif self.mode == 2:
            eff = (slot - from_slot) % N_SLOTS
        else:
            d = slot - from_slot
            if d > 3:
                d -= N_SLOTS
            if d < -3:
                d += N_SLOTS
            eff = abs(d)
        timeout = self._calc_timeout_ms(max(1, eff))
        cmd = "TS%d" % slot
        rep, dt = self._raw_cmd(cmd, timeout)
        self._query_pos_locked()
        ok = (rep == "DONE" and self.slot == slot)
        rec = self._record_move(cmd, from_slot, self.slot, eff, dt, ok) if eff > 0 else None
        if ok:
            self.braked = self.brake_en
            if rec:
                self._log(
                    "%s (%d° | %d RPM) -> DONE 实测 %dms (理论 %dms) 格位 %s->%d"
                    % (cmd, rec["deg"], self.rpm, dt, rec["model_ms"], from_slot, slot)
                )
                return True, "已转到 %d 号格 (%d°): 实测 %dms" % (slot, rec["deg"], dt), rec
            self._log("%s -> 已在 %d 号格 (%dms)" % (cmd, slot, dt))
            return True, "已在 %d 号格" % slot, None
        self._log("%s -> %s, 格位=%s (%dms)" % (cmd, rep or "超时", self.slot, dt))
        return False, "到格失败: %s" % (rep or "超时"), rec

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
                    self._query_tp_locked()
                return self.alive, "已刷新 STM32 状态" if self.alive else "STM32 无应答"

            if self.estop:
                return False, "急停锁存中，请先点击「解除急停」"

            if op == "zero_origin":
                # Same mechanism as pick_place/main.py startup: TMODE,2 zeros turntable via 0xF8 without moving XY
                rep, dt = self._raw_cmd("TMODE,2", 1500)
                if rep == "OK":
                    self.mode = 2
                    self.braked = False
                    self._query_pos_locked()
                    self._log("TMODE,2 原点清零 -> OK (%dms)，当前格位=%s (0xF2 绝对闭环)" % (dt, self.slot))
                    return True, "已将当前位置清零为 0 号原点 (TMODE,2 / 0xF2 绝对闭环)"
                self._log("TMODE,2 -> %s (%dms)" % (rep or "超时", dt))
                return False, "原点清零失败: %s" % (rep or "超时")

            if op == "apply_motion":
                rpm = int(args.get("rpm", self.rpm))
                accel = int(args.get("accel", self.accel))
                brake_en = bool(args.get("brake_en", self.brake_en))
                brake_ms = int(args.get("brake_ms", self.brake_ms))
                if not (1 <= rpm <= MAX_SAFE_RPM):
                    return False, "安全保护：转速应在 1~%d RPM 之间" % MAX_SAFE_RPM
                if not (1 <= accel <= 255):
                    return False, "加减速档应在 1~255 之间"
                if not (0 <= brake_ms <= 2000):
                    return False, "停稳等待应在 0~2000 ms 之间"

                tp_cmd = "TP,%d,%d" % (rpm, accel)
                rep1, dt1 = self._raw_cmd(tp_cmd, 1000)
                if rep1 != "OK":
                    self._log("%s -> %s (%dms)" % (tp_cmd, rep1 or "超时", dt1))
                    return False, "设置速度失败: %s" % (rep1 or "超时")
                self.rpm = rpm
                self.accel = accel
                self.rpm_synced = True

                tb_cmd = "TB,%d,%d" % (1 if brake_en else 0, brake_ms)
                rep2, dt2 = self._raw_cmd(tb_cmd, 1000)
                if rep2 != "OK":
                    self._log("%s -> OK, 但 %s -> %s" % (tp_cmd, tb_cmd, rep2 or "超时"))
                    return False, "转速已更新，但设置停稳/刹车失败: %s" % (rep2 or "超时")
                self.brake_en = brake_en
                self.brake_ms = brake_ms
                self._log("%s + %s -> OK (%d+%dms)" % (tp_cmd, tb_cmd, dt1, dt2))
                warn = "（注意：>35 RPM 请先单步 +60° 观察是否晃动或丢步）" if rpm > WARN_RPM else ""
                return True, "已生效：%d RPM / 加减速 %d / 停稳 %dms / 到位刹车:%s %s" % (
                    rpm, accel, brake_ms, "开" if brake_en else "关", warn
                )

            if op == "rt":
                ok, msg, _ = self._exec_rt_locked(args.get("slots", 1))
                return ok, msg

            if op == "ts":
                ok, msg, _ = self._exec_ts_locked(args.get("slot", 0))
                return ok, msg

            if op == "bench_angles":
                # Measure 60°, 120°, 180°, 300° in sequence
                pause_ms = max(150, min(3000, int(args.get("pause_ms", 600))))
                plan = [1, 2, 3, 5]
                results = []
                for idx, s_cnt in enumerate(plan, 1):
                    if self.abort_flag.is_set() or self.stop_event.is_set():
                        self._log("多角度测速已中断（第 %d/%d 步）" % (idx, len(plan)))
                        return False, "测速已中断"
                    ok, msg, rec = self._exec_rt_locked(s_cnt)
                    if not ok:
                        return False, "测速第 %d 步(%d°)失败: %s" % (idx, s_cnt * 60, msg)
                    results.append("%d°=%dms" % (s_cnt * 60, rec["actual_ms"]))
                    if idx < len(plan):
                        self._sleep_cancelable(pause_ms)
                return True, "多角度实测完成 (%d RPM/acc %d/等%dms): %s" % (
                    self.rpm, self.accel, self.brake_ms, "，".join(results)
                )

            if op == "circle":
                rounds = max(1, min(5, int(args.get("rounds", 1))))
                direction = 1 if int(args.get("dir", 1)) >= 0 else -1
                pause_ms = max(100, min(3000, int(args.get("pause_ms", 400))))
                total_steps = rounds * N_SLOTS
                times = []
                for step in range(1, total_steps + 1):
                    if self.abort_flag.is_set() or self.stop_event.is_set():
                        self._log("整圈测试已中断（%d/%d 格）" % (step - 1, total_steps))
                        return False, "已中断（已完成 %d/%d 格）" % (step - 1, total_steps)
                    ok, msg, rec = self._exec_rt_locked(direction)
                    if not ok:
                        return False, "第 %d/%d 格失败: %s" % (step, total_steps, msg)
                    times.append(rec["actual_ms"])
                    if step < total_steps:
                        self._sleep_cancelable(pause_ms)
                avg_ms = sum(times) // len(times)
                return True, "完成 %d 圈 (%d 格)，单格均值 %dms，当前格位 %s（请目视核对 0 号格标记是否回正）" % (
                    rounds, total_steps, avg_ms, self.slot
                )

            if op == "mode":
                mode = int(args.get("mode", 2))
                if mode not in (0, 1, 2):
                    return False, "模式应为 0/1/2"
                cmd = "TMODE,%d" % mode
                rep, dt = self._raw_cmd(cmd, 1500)
                if rep == "OK":
                    self.mode = mode
                    if mode == 2:
                        self.braked = False
                        self._query_pos_locked()
                    names = {0: "相对闭环(0xF3)", 1: "开环(0xE2)", 2: "绝对闭环(0xF2·零累积误差+清零原点)"}
                    self._log("%s -> OK (%dms) [%s]" % (cmd, dt, names[mode]))
                    return True, "已切换为%s" % names[mode]
                return False, "切换模式失败: %s" % (rep or "超时")

            if op == "pid":
                kp = int(args.get("p", 550))
                ki = int(args.get("i", 0))
                kd = int(args.get("d", 700))
                if not (0 <= kp <= 100000 and 0 <= ki <= 100000 and 0 <= kd <= 100000):
                    return False, "PID 范围应为 0~100000"
                cmd = "TPID,%d,%d,%d" % (kp, ki, kd)
                rep, dt = self._raw_cmd(cmd, 1000)
                if rep == "OK":
                    self.pid = [kp, ki, kd]
                    self._log("%s -> OK (%dms, 仅内存生效)" % (cmd, dt))
                    return True, "已写入内存 PID: P=%d I=%d D=%d" % (kp, ki, kd)
                return False, "写 PID 失败: %s" % (rep or "超时")

            if op == "qpid":
                rep, dt = self._raw_cmd("QPID", 1200)
                if rep.startswith("PID,"):
                    parts = rep.split(",")
                    if len(parts) == 4:
                        try:
                            self.pid = [int(parts[1]), int(parts[2]), int(parts[3])]
                            self._log("QPID -> %s (%dms)" % (rep, dt))
                            return True, "读回驱动器 PID: P=%d I=%d D=%d" % tuple(self.pid)
                        except ValueError:
                            pass
                self._log("QPID -> %s (%dms，需确认 PA3 已接驱动器 TX)" % (rep or "超时", dt))
                return False, "读 PID 失败（若未接 PA3 回读线属正常）: %s" % (rep or "超时")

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

            if op == "save_preset":
                note = str(args.get("note", ""))[:80]
                saved = self._save_preset(note=note)
                self._log("已保存推荐参数到 %s (%d RPM / acc %d / 等%dms)" % (
                    self.preset_path.name, saved["rpm"], saved["accel"], saved["brake_ms"]
                ))
                return True, "已保存到 %s" % self.preset_path.name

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
        self.transport.close()


# --------------------------- HTTP Server --------------------------- #

def make_handler(ctrl, server_ref):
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
            path = self.path.split("?", 1)[0]
            if path in ("/", "/index.html"):
                if not PAGE_PATH.exists():
                    self._send(500, "page.html not found", "text/plain")
                    return
                self._send(200, PAGE_PATH.read_bytes(), "text/html; charset=utf-8")
            elif path == "/api/state":
                self._send(200, json.dumps(ctrl.state(), ensure_ascii=False), "application/json; charset=utf-8")
            elif path == "/api/export":
                self._send(200, json.dumps(ctrl.export_snippets(), ensure_ascii=False), "application/json; charset=utf-8")
            else:
                self._send(404, "not found", "text/plain")

        def do_POST(self):
            path = self.path.split("?", 1)[0]
            if path == "/api/shutdown":
                self._send(200, json.dumps({"ok": True}), "application/json")
                ctrl.stop_event.set()
                if server_ref[0] is not None:
                    threading.Thread(target=server_ref[0].shutdown, daemon=True).start()
                return
            if path == "/api/op":
                length = int(self.headers.get("Content-Length", "0"))
                raw = self.rfile.read(length) if length > 0 else b"{}"
                try:
                    req = json.loads(raw.decode("utf-8"))
                except Exception:
                    self._send(400, json.dumps({"ok": False, "msg": "bad json"}), "application/json")
                    return
                ok, msg = ctrl.run_op(req.get("op", ""), req.get("args", {}))
                payload = {"ok": ok, "msg": msg, "state": ctrl.state()}
                self._send(200, json.dumps(payload, ensure_ascii=False), "application/json; charset=utf-8")
                return
            self._send(404, "not found", "text/plain")

    return Handler


def build_transport(args):
    if args.sim:
        return SimStm32Transport(time_scale=args.sim_scale, support_tp_query=args.sim_tp_query), True
    if args.serial:
        return PySerialTransport(args.serial, baud=args.baud), False
    return MaixUartTransport(dev_path=args.uart, baud=args.baud), False


def parse_args(argv=None):
    p = argparse.ArgumentParser(description="Standalone Turntable Speed & Precision Tuning Web App")
    p.add_argument("--host", default="0.0.0.0", help="Bind host (default 0.0.0.0)")
    p.add_argument("--port", type=int, default=DEFAULT_PORT, help="HTTP port (default %d)" % DEFAULT_PORT)
    p.add_argument("--uart", default=UART_DEV, help="MaixCAM UART device (default %s)" % UART_DEV)
    p.add_argument("--baud", type=int, default=BAUD, help="UART baudrate (default %d)" % BAUD)
    p.add_argument("--serial", default="", help="PC serial port (e.g. COM5) via pyserial")
    p.add_argument("--sim", action="store_true", help="Run with built-in STM32 simulator (no hardware needed)")
    p.add_argument("--sim-scale", type=float, default=0.15, help="Simulator motion time multiplier (default 0.15)")
    p.add_argument("--sim-tp-query", action="store_true", help="Simulate patched STM32 firmware supporting TP?")
    p.add_argument("--preset", default=str(PRESET_PATH), help="Path to save/load turntable preset JSON")
    return p.parse_args(argv)


def main(argv=None):
    args = parse_args(argv)
    transport, is_sim = build_transport(args)
    ctrl = TurntableTuner(transport, preset_path=args.preset, sim_mode=is_sim)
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

    def hb_loop():
        while not ctrl.stop_event.is_set():
            ctrl.heartbeat()
            pytime.sleep(0.3)

    hb_thread = threading.Thread(target=hb_loop, daemon=True)
    hb_thread.start()

    try:
        srv = ThreadingHTTPServer((args.host, args.port), make_handler(ctrl, server_ref))
        srv.daemon_threads = True
        server_ref[0] = srv
        print("turntable_web listening on http://%s:%d/  [%s]" % (args.host, args.port, transport.name), flush=True)
        srv.serve_forever()
    except BaseException:
        faulted[0] = True
        raise
    finally:
        ctrl.cleanup(faulted=faulted[0])


if __name__ == "__main__":
    main()
