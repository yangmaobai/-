#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
网页标定（calib_web）——在电脑浏览器里做「对点标定」

  打开本 app 后，屏幕上会显示一个网址（含 4 位口令），在同一网络的电脑浏览器里打开：
  大画面看相机、鼠标点圆点；点动、一键升降、夹爪、记录点 / 停靠点 / 投放孔 / 安全高度 / 抓取高度、
  测试都在网页上。结果写 /root/sorting/calib/machine_calib.json，和 calib_points 完全相同的格式，
  点哪抓哪直接读。

  串口只在本 app 主线程里用：网页请求排队，主线程一条一条执行，同时每秒发心跳。
  不要和 calib_points / super_remote 同时打开（都要用串口）。
"""

import json
import os
import random
import threading
import traceback

from maix import app, camera, display, image, pinmap, time, touchscreen, uart

import web_ops as wo
from stm32_link import LinkError, Stm32Link

try:
    from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
except ImportError:      # 老版本 Python
    from http.server import BaseHTTPRequestHandler, HTTPServer as ThreadingHTTPServer

UART_DEV = "/dev/ttyS0"
BAUD = 115200
CAM_W, CAM_H = 640, 480
OUT_DIR = "/root/sorting/calib"
LOG = "/root/calib_web.log"
PORT = 8090
HERE = os.path.dirname(os.path.abspath(__file__))
HEART_MS = 1000
POS_MS = 600
LIVE_MS = 200            # 网页在看时每 200 ms 编一帧 JPEG
STATE_MS = 150
DRAW_MS = 250
OP_TIMEOUT_S = 40

_ticks = getattr(time, "ticks_ms", None)


def now_ms():
    return int(_ticks()) if _ticks is not None else int(time.time_s() * 1000)


def log(*a):
    try:
        with open(LOG, "a", encoding="utf-8") as f:
            f.write("%d " % now_ms() + " ".join(str(x) for x in a) + "\n")
    except Exception:
        pass


class Photo:
    def __init__(self, img):
        self.img = img

    def save(self, path):
        self.img.save(path)

    def gray(self, x0, y0, w, h):
        crop = self.img.crop(x0, y0, w, h)
        return crop.to_format(image.Format.FMT_GRAYSCALE).to_bytes()

    def rgb(self, x0, y0, w, h):
        return _rgb_bytes(self.img.crop(x0, y0, w, h))

    def rgb_small(self, sw, sh):
        return _rgb_bytes(self.img.resize(sw, sh))


def _rgb_bytes(img):
    # 相机帧本来就是 RGB888；MaixPy 对「已经是目标格式」的 to_format 会抛异常（12-06 实机放块标定中止）
    if img.format() != image.Format.FMT_RGB888:
        img = img.to_format(image.Format.FMT_RGB888)
    return bytes(img.to_bytes())


def jpeg_bytes(img):
    try:
        return bytes(img.to_jpeg(70).to_bytes())
    except Exception:
        path = "/tmp/calib_web_live.jpg"
        img.save(path)
        with open(path, "rb") as f:
            return f.read()


def local_ips():
    ips = []
    try:
        out = os.popen("ip -4 -o addr show 2>/dev/null").read()
        for line in out.splitlines():
            parts = line.split()
            if "inet" in parts:
                ip = parts[parts.index("inet") + 1].split("/")[0]
                if not ip.startswith("127."):
                    ips.append(ip)
    except Exception:
        pass
    return ips


class Shared:
    """主线程和网页线程之间交换的东西。只有主线程碰串口和相机。"""

    def __init__(self, key):
        self.key = key
        self.lock = threading.Lock()
        self.jobs = []
        self.state_json = b"{}"
        self.live = None
        self.live_req = -10 ** 9
        self.photo_path = None


def make_handler(sh):
    page_path = os.path.join(HERE, "page.html")

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *a):
            pass

        def _send(self, code, body, ctype):
            self.send_response(code)
            self.send_header("Content-Type", ctype)
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def _key_ok(self):
            q = self.path.split("?", 1)[1] if "?" in self.path else ""
            for kv in q.split("&"):
                if kv == "k=" + sh.key:
                    return True
            return self.headers.get("X-Key") == sh.key

        def do_GET(self):
            if self.path == '/desktop':
                from calib_desktop import desktop
                return desktop(self, sh.key)
            p = self.path.split("?", 1)[0]
            if p in ("/", "/index.html"):
                with open(page_path, "rb") as f:
                    return self._send(200, f.read(), "text/html; charset=utf-8")
            if not self._key_ok():
                return self._send(403, b"bad key", "text/plain")
            if p == "/state":
                with sh.lock:
                    body = sh.state_json
                return self._send(200, body, "application/json")
            if p == "/live.jpg":
                with sh.lock:
                    sh.live_req = now_ms()
                    body = sh.live
                if body is None:
                    return self._send(503, b"no frame yet", "text/plain")
                return self._send(200, body, "image/jpeg")
            if p == "/bc.jpg":
                try:
                    q = dict(kv.split("=", 1) for kv in self.path.split("?", 1)[1].split("&") if "=" in kv) if "?" in self.path else {}
                    prefix = "bc20" if q.get("sz") == "20" else "bc"
                    with open(OUT_DIR + "/%s_last.jpg" % prefix, "rb") as f:
                        return self._send(200, f.read(), "image/jpeg")
                except Exception:
                    return self._send(404, b"no photo", "text/plain")
            if p == "/bcp.jpg":                  # 放块标定第 id 张照片（回看标点）
                try:
                    q = dict(kv.split("=", 1) for kv in self.path.split("?", 1)[1].split("&") if "=" in kv)
                    prefix = "bc20" if q.get("sz") == "20" else "bc"
                    with open(OUT_DIR + "/%s_%02d.jpg" % (prefix, int(q.get("id", ""))), "rb") as f:
                        return self._send(200, f.read(), "image/jpeg")
                except Exception:
                    return self._send(404, b"no photo", "text/plain")
            if p == "/photo.jpg":
                try:
                    with open(OUT_DIR + "/pending.jpg", "rb") as f:
                        return self._send(200, f.read(), "image/jpeg")
                except Exception:
                    return self._send(404, b"no photo", "text/plain")
            return self._send(404, b"not found", "text/plain")

        def do_POST(self):
            if self.path == '/desktop':
                from calib_desktop import desktop
                return desktop(self, sh.key)
            if self.path.split("?", 1)[0] != "/op" or not self._key_ok():
                return self._send(403, b"bad key", "text/plain")
            try:
                n = int(self.headers.get("Content-Length") or 0)
                req = json.loads(self.rfile.read(n).decode("utf-8") or "{}")
            except Exception:
                return self._send(400, b"bad json", "text/plain")
            job = {"op": req.get("op"), "args": req.get("args") or {}, "done": threading.Event(),
                   "ok": False, "error": "timeout"}
            with sh.lock:
                busy = len(sh.jobs)
                if busy < 3:
                    sh.jobs.append(job)
            if busy >= 3:
                body = json.dumps({"ok": False, "error": "上一条还没做完"}).encode("utf-8")
                return self._send(200, body, "application/json")
            job["done"].wait(OP_TIMEOUT_S)
            with sh.lock:
                state = sh.state_json
            body = ('{"ok": %s, "error": %s, "state": %s}' % (
                "true" if job["ok"] else "false", json.dumps(job["error"], ensure_ascii=False),
                state.decode("utf-8"))).encode("utf-8")
            return self._send(200, body, "application/json")

    return Handler


def main():
    log("=== calib_web start ===")
    pinmap.set_pin_function("A28", "UART0_TX")
    pinmap.set_pin_function("A29", "UART0_RX")
    disp = display.Display()
    W, H = disp.width(), disp.height()
    ts = touchscreen.TouchScreen()
    cam = camera.Camera(CAM_W, CAM_H)
    link = Stm32Link(uart.UART(UART_DEV, BAUD), now_ms, time.sleep_ms)
    link.log = log
    time.sleep_ms(300)

    def grab_photo(n=4):
        img = None
        for _ in range(n):
            img = cam.read()
        return Photo(img)

    ops = wo.Ops(link, grab_photo, OUT_DIR, log=log, sleep_ms=time.sleep_ms, cam_w=CAM_W, cam_h=CAM_H)
    ops.init()

    sh = Shared("%04d" % random.randint(0, 9999))
    server = None
    try:
        server = ThreadingHTTPServer(("0.0.0.0", PORT), make_handler(sh))
        server.daemon_threads = True
        threading.Thread(target=server.serve_forever, daemon=True).start()
    except Exception as e:
        log("http server failed", e)
        ops.hint("HTTP server failed: %s" % e)
    ips = local_ips()
    urls = ["http://%s:%d/?k=%s" % (ip, PORT, sh.key) for ip in ips] or ["(no network) port %d key %s" % (PORT, sh.key)]
    log("urls", urls)

    B_EXIT = (W - 96, 4, 90, 40)
    last_beat = last_pos = last_live = last_state = last_draw = 0
    was_pressed = False
    frame = None
    user_exit = False
    crashed = False
    try:
        while not app.need_exit():
            now = now_ms()
            link.poll()

            job = None
            with sh.lock:
                if sh.jobs:
                    job = sh.jobs.pop(0)
            if job is not None:
                try:
                    ops.run(job["op"], job["args"])
                    job["ok"], job["error"] = True, None
                except (wo.OpError, LinkError, ValueError, TypeError) as e:
                    msg = str(e)
                    if "NOZERO" in msg:
                        msg = "STM32 上电后还没对零：点动到零点标记，按「设零点」"
                    job["error"] = msg
                    ops.hint("失败：%s" % msg)
                except Exception as e:
                    job["error"] = "内部错误：%s" % e
                    log(traceback.format_exc())
                last_state = 0           # 立刻刷新状态再回复
                now = now_ms()
            elif ops.bc_tick():          # 放块标定：每圈走一步（暂停/停止请求在两步之间处理）
                last_state = 0
                now = now_ms()

            if now - last_beat > HEART_MS:
                last_beat = now
                link.write("?")
            if now - last_pos > POS_MS:
                last_pos = now
                link.write("PS")

            frame = cam.read()
            with sh.lock:
                want_live = now - sh.live_req < 3000
            if want_live and now - last_live > LIVE_MS:
                last_live = now
                try:
                    jb = jpeg_bytes(frame)
                    with sh.lock:
                        sh.live = jb
                except Exception as e:
                    log("jpeg fail", e)

            if now - last_state > STATE_MS:
                last_state = now
                try:
                    s = ops.state()
                    s["urls"] = urls
                    body = json.dumps(s, ensure_ascii=False).encode("utf-8")
                    with sh.lock:
                        sh.state_json = body
                except Exception:
                    log(traceback.format_exc())
            if job is not None:
                job["done"].set()

            x, y, pressed = ts.read()
            if pressed and not was_pressed and B_EXIT[0] <= x < B_EXIT[0] + B_EXIT[2] and B_EXIT[1] <= y < B_EXIT[1] + B_EXIT[3]:
                user_exit = True
                break
            was_pressed = pressed

            if now - last_draw > DRAW_MS:
                last_draw = now
                canvas = image.Image(W, H)
                canvas.draw_rect(0, 0, W, H, image.COLOR_BLACK, -1)
                pw, ph = W // 2, H // 2
                if frame is not None:
                    canvas.draw_image(0, H - ph, frame.resize(pw, ph))
                canvas.draw_string(6, 8, "CALIB WEB", image.COLOR_WHITE, 2)
                canvas.draw_string(6, 50, "Open on PC browser:", image.COLOR_WHITE, 1)
                for i, u in enumerate(urls[:3]):
                    canvas.draw_string(6, 72 + 22 * i, u, image.COLOR_YELLOW, 1)
                pos = link.pos or (0, 0, 0)
                canvas.draw_string(pw + 8, H - ph + 6, "X %.1f Y %.1f mm" % (pos[0] / 10.0, pos[1] / 10.0), image.COLOR_WHITE, 1)
                canvas.draw_string(pw + 8, H - ph + 28, "LIFT %s us" % ops.st["lift"], image.COLOR_WHITE, 1)
                canvas.draw_string(pw + 8, H - ph + 50, "LINK", image.COLOR_GREEN if link.alive() else image.COLOR_RED, 1)
                canvas.draw_string(pw + 8, H - ph + 72, "points %d" % len(ops.d["points"]), image.COLOR_WHITE, 1)
                canvas.draw_rect(B_EXIT[0], B_EXIT[1], B_EXIT[2], B_EXIT[3], image.COLOR_RED, 2)
                canvas.draw_string(B_EXIT[0] + 14, B_EXIT[1] + 12, "EXIT", image.COLOR_RED, 2)
                disp.show(canvas)
            time.sleep_ms(10)
    except BaseException:
        crashed = True
        raise
    finally:
        # 退出：网页不再能下指令；点 EXIT 时先抬到安全高度回零点，再恢复软限位并切到 AT
        with sh.lock:
            pending = list(sh.jobs)
            sh.jobs = []
        for j in pending:
            j["error"] = "app 已退出"
            j["done"].set()
        try:
            ops.op_bc_stop()             # 放块标定中途退出：升到安全高度
        except Exception:
            pass
        if server is not None:
            try:
                server.shutdown()
            except Exception:
                pass
        if user_exit and not crashed:
            try:
                canvas = image.Image(W, H)
                canvas.draw_rect(0, 0, W, H, image.COLOR_BLACK, -1)
                canvas.draw_string(20, H // 2 - 12, "EXIT: going to (0,0)...", image.COLOR_YELLOW, 2)
                disp.show(canvas)
            except Exception:
                pass
            try:
                ops.exit_home()
            except Exception as e:
                log("exit_home fail", e)
        for fn in (
            lambda: link.command("JGS", timeout_ms=400),
            (lambda: link.command("ST", timeout_ms=400)) if crashed else None,
            lambda: link.servo(1, 0),
            lambda: link.command("SL,%d,%d,%d,%d" % wo.DEFAULT_LIMITS_10, timeout_ms=1000),
            lambda: link.command("LM1", timeout_ms=1000),
            lambda: link.command("AT", timeout_ms=1000),   # 12-06：退出后没人发心跳，原固件 3 s 后给驱动器发 0xFC 刹车（驱动器显示异常/欠压）；切到 AT 模式不触发断联停机，下个 app 启动发 EN、MD 恢复
        ):
            if fn is None:
                continue
            try:
                fn()
            except Exception:
                pass
        link.stop = True
        log("=== calib_web exit ===")


if __name__ == "__main__":
    try:
        main()
    except Exception:
        log(traceback.format_exc())
        raise
