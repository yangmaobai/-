#!/usr/bin/env python3
"""MaixCAM 2 板上烧录淘晶驰（TJC）串口屏 .tft 文件到 /dev/ttyS4。

用法（在 MaixCAM 2 上运行）：
  python3 flash_tjc.py /tmp/sorting_screen_grid.tft [--baud 115200] [--port /dev/ttyS4]

说明：
  - launcher 守护进程默认也在读 ttyS4 并抢走屏的应答，烧录前会自动 SIGSTOP 暂停 launcher，
    并在 try/finally 中保证结束/报错/Ctrl+C 时 SIGCONT 恢复。
  - 先以 9600 波特率发 connect 握手，收到 comok 后发 whmi-wri 切到高速（默认 115200）
    按 4096 字节分片传完，等待每片 0x05 应答（对应 2026-12-06 实测成功的协议）。
"""

import argparse
import os
import signal
import subprocess
import sys
import time

try:
    import termios
except ImportError:
    termios = None

TERM = b"\xff\xff\xff"
CHUNK = 4096


def find_launcher_pids():
    """扫描 /proc 查找正在运行的 launcher 进程 PID。"""
    pids = []
    me = os.getpid()
    if not os.path.isdir("/proc"):
        return pids
    for entry in os.listdir("/proc"):
        if not entry.isdigit():
            continue
        pid = int(entry)
        if pid == me:
            continue
        try:
            with open("/proc/%d/cmdline" % pid, "rb") as f:
                cmd = f.read().replace(b"\x00", b" ").decode("utf-8", "ignore")
            if "launcher" in cmd:
                pids.append(pid)
        except Exception:
            pass
    return pids


def set_uart4_pinmap():
    """在独立子进程里把 A21/A22 切到 UART4，避免本进程残留 maix.comm 监听线程。"""
    code = (
        "from maix import pinmap, err; "
        "err.check_raise(pinmap.set_pin_function('A21', 'UART4_TX'), 'A21'); "
        "err.check_raise(pinmap.set_pin_function('A22', 'UART4_RX'), 'A22')"
    )
    res = subprocess.run([sys.executable, "-c", code], capture_output=True, text=True)
    if res.returncode != 0:
        raise RuntimeError("UART4 pinmap 失败: %s" % (res.stderr or res.stdout).strip())


def _baud_flag(baud):
    attr = "B%d" % int(baud)
    if not hasattr(termios, attr):
        raise ValueError("不支持的波特率: %s" % baud)
    return getattr(termios, attr)


def set_raw(fd, baud):
    """配置串口为 8N1 无流控原始模式并设置波特率。"""
    attrs = termios.tcgetattr(fd)
    attrs[0] &= ~(termios.IGNBRK | termios.BRKINT | termios.PARMRK | termios.ISTRIP
                  | termios.INLCR | termios.IGNCR | termios.ICRNL | termios.IXON)
    attrs[1] &= ~termios.OPOST
    attrs[2] &= ~(termios.CSIZE | termios.PARENB | termios.CRTSCTS if hasattr(termios, "CRTSCTS") else termios.CSIZE | termios.PARENB)
    attrs[2] |= termios.CS8 | termios.CREAD | termios.CLOCAL
    attrs[3] &= ~(termios.ECHO | termios.ECHONL | termios.ICANON | termios.ISIG | termios.IEXTEN)
    attrs[6][termios.VMIN] = 0
    attrs[6][termios.VTIME] = 1
    flag = _baud_flag(baud)
    attrs[4] = flag
    attrs[5] = flag
    termios.tcsetattr(fd, termios.TCSANOW, attrs)


def drain_input(fd):
    termios.tcflush(fd, termios.TCIFLUSH)
    while True:
        chunk = os.read(fd, 256)
        if not chunk:
            break


def read_until(fd, needle, timeout_s):
    deadline = time.monotonic() + timeout_s
    buf = bytearray()
    while time.monotonic() < deadline:
        chunk = os.read(fd, 256)
        if chunk:
            buf.extend(chunk)
            if needle in buf:
                return bytes(buf), True
        else:
            time.sleep(0.01)
    return bytes(buf), False


def flash_file(tft_path, port="/dev/ttyS4", baud=115200):
    if termios is None:
        raise RuntimeError("请在 MaixCAM 2 Linux 板上运行此烧录脚本")
    data = open(tft_path, "rb").read()
    size = len(data)
    if size == 0:
        raise ValueError("空文件: %s" % tft_path)

    set_uart4_pinmap()
    pids = find_launcher_pids()
    paused = []
    fd = None
    try:
        for pid in pids:
            os.kill(pid, signal.SIGSTOP)
            paused.append(pid)
        if paused:
            print("已暂停 launcher PID:", paused)
            time.sleep(0.2)

        fd = os.open(port, os.O_RDWR | os.O_NOCTTY)
        set_raw(fd, 9600)
        drain_input(fd)

        # 1) 9600 握手 connect -> comok
        os.write(fd, TERM + b"connect" + TERM)
        termios.tcdrain(fd)
        reply, ok = read_until(fd, b"comok", 2.0)
        if not ok:
            raise RuntimeError(
                "connect 无响应 (收到 hex=%s)。若屏卡在下载画面请断电重插后重试。" % reply.hex(" ")
            )
        print("握手成功:", reply.decode("ascii", "ignore").strip())

        # 2) 发送 whmi-wri 并切到高速等待首片 0x05
        cmd = ("whmi-wri %d,%d,res0" % (size, int(baud))).encode("ascii") + TERM
        drain_input(fd)
        os.write(fd, cmd)
        termios.tcdrain(fd)
        time.sleep(0.05)
        set_raw(fd, int(baud))
        reply, ok = read_until(fd, b"\x05", 5.0)
        if not ok:
            raise RuntimeError(
                "whmi-wri 未收到 0x05 应答 (收到 hex=%s)。请给串口屏断电重插后重试。" % reply.hex(" ")
            )

        # 3) 按 4096 字节分片传完，每片等 0x05
        total_chunks = (size + CHUNK - 1) // CHUNK
        t0 = time.monotonic()
        for idx in range(total_chunks):
            block = data[idx * CHUNK : (idx + 1) * CHUNK]
            os.write(fd, block)
            termios.tcdrain(fd)
            reply, ok = read_until(fd, b"\x05", 10.0)
            if not ok:
                raise RuntimeError(
                    "第 %d/%d 片写入超时 (收到 hex=%s)。请给串口屏断电重插后重试。"
                    % (idx + 1, total_chunks, reply.hex(" "))
                )
            if idx % 25 == 0 or idx + 1 == total_chunks:
                elapsed = max(0.1, time.monotonic() - t0)
                pct = (idx + 1) * 100.0 / total_chunks
                eta = elapsed * (total_chunks - idx - 1) / (idx + 1)
                print("进度: %5.1f%% (%d/%d 片, 剩余约 %.0fs)" % (pct, idx + 1, total_chunks, eta))
        print("烧录完成 (%d 字节，耗时 %.1fs)，等待屏重启即可。" % (size, time.monotonic() - t0))
    finally:
        if fd is not None:
            try:
                os.close(fd)
            except Exception:
                pass
        for pid in paused:
            try:
                os.kill(pid, signal.SIGCONT)
            except Exception:
                pass
        if paused:
            print("已恢复 launcher PID:", paused)


def main():
    p = argparse.ArgumentParser(description="在 MaixCAM 2 上通过 UART4 烧录淘晶驰 .tft 固件")
    p.add_argument("tft", help=".tft 文件路径，例如 /tmp/sorting_screen_grid.tft")
    p.add_argument("--port", default="/dev/ttyS4", help="串口设备（默认 /dev/ttyS4）")
    p.add_argument("--baud", type=int, default=115200, help="烧录阶段波特率（默认 115200）")
    args = p.parse_args()
    flash_file(args.tft, port=args.port, baud=args.baud)


if __name__ == "__main__":
    main()
