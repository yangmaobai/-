#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""MaixCAM 2 补光灯开关与亮度网页控制（端口 8093）。

仅控制板载补光灯引脚 B25 (PWM6 / pwmchip4/pwm2)，不占用串口、摄像头、屏幕或 NPU，
可与分拣程序、网页标定同时运行，互不冲突。
"""

import argparse
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
from pathlib import Path
import threading

PWM_CHIP = Path("/sys/class/pwm/pwmchip4")
PWM_CH = 2
PWM_DIR = PWM_CHIP / ("pwm%d" % PWM_CH)
PWM_PERIOD_NS = 100000  # 10 kHz, 无频闪
DEFAULT_PORT = 8093
PIN_NAME = "B25"
PIN_FUNC = "PWM6"

LOCK = threading.Lock()
STATE = {"on": False, "duty": 35}


def _write_sysfs(path, value):
    with open(path, "w", encoding="ascii") as f:
        f.write(str(value))


def _read_sysfs_int(path, default=0):
    try:
        with open(path, "r", encoding="ascii") as f:
            return int(f.read().strip())
    except Exception:
        return default


def _ensure_pwm():
    try:
        from maix import pinmap
        pinmap.set_pin_function(PIN_NAME, PIN_FUNC)
    except Exception:
        pass
    if not PWM_DIR.exists():
        _write_sysfs(PWM_CHIP / "export", PWM_CH)
    period = _read_sysfs_int(PWM_DIR / "period", 0)
    if period != PWM_PERIOD_NS:
        if _read_sysfs_int(PWM_DIR / "enable", 0) == 1:
            _write_sysfs(PWM_DIR / "enable", 0)
        _write_sysfs(PWM_DIR / "period", PWM_PERIOD_NS)


def read_hw_state():
    with LOCK:
        if PWM_DIR.exists():
            en = _read_sysfs_int(PWM_DIR / "enable", 0) == 1
            period = max(1, _read_sysfs_int(PWM_DIR / "period", PWM_PERIOD_NS))
            dc = _read_sysfs_int(PWM_DIR / "duty_cycle", 0)
            pct = max(0, min(100, int(round(dc * 100.0 / period))))
            STATE["on"] = en and pct > 0
            if pct > 0:
                STATE["duty"] = pct
        return dict(STATE)


def apply_hw(on=None, duty=None):
    with LOCK:
        _ensure_pwm()
        if duty is not None:
            d = max(0, min(100, int(duty)))
            if d == 0:
                STATE["on"] = False
            else:
                STATE["duty"] = d
                if on is None:
                    STATE["on"] = True
        if on is not None:
            STATE["on"] = bool(on)
            if STATE["on"] and STATE["duty"] <= 0:
                STATE["duty"] = 35

        if STATE["on"]:
            dc = int(round(PWM_PERIOD_NS * STATE["duty"] / 100.0))
            _write_sysfs(PWM_DIR / "duty_cycle", dc)
            _write_sysfs(PWM_DIR / "enable", 1)
        else:
            _write_sysfs(PWM_DIR / "duty_cycle", 0)
            _write_sysfs(PWM_DIR / "enable", 0)
        return dict(STATE)


HTML = """<!doctype html>
<html lang="zh-CN">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>MaixCAM 补光灯调节</title>
<style>
:root{--bg:#0f131a;--card:#181e29;--card2:#202838;--bd:#2d384d;--txt:#edf2fa;--muted:#93a4be;--ok:#22c55e;--warn:#f59e0b;--accent:#3b82f6}
*{box-sizing:border-box}
body{margin:0;min-height:100vh;display:flex;align-items:center;justify-content:center;padding:18px;background:var(--bg);color:var(--txt);font:15px/1.5 system-ui,-apple-system,"Segoe UI","Microsoft YaHei",sans-serif}
.box{width:100%;max-width:460px;background:var(--card);border:1px solid var(--bd);border-radius:16px;padding:22px;box-shadow:0 16px 40px rgba(0,0,0,.35)}
.head{display:flex;align-items:center;justify-content:space-between;gap:10px;margin-bottom:18px}
h1{margin:0;font-size:20px}
.pill{padding:5px 12px;border-radius:999px;font-size:13px;font-weight:700;border:1px solid var(--bd);background:var(--card2);color:var(--muted)}
.pill.on{background:#122b1e;border-color:#22c55e;color:#7ee787}
.pill.off{background:#232833;border-color:#4b5563;color:#cbd5e1}
.big-row{display:grid;grid-template-columns:1fr 1fr;gap:10px;margin-bottom:18px}
button{cursor:pointer;border-radius:10px;border:1px solid #3c4861;background:#252f42;color:var(--txt);font-weight:700;font-size:14px;padding:11px 12px;transition:.12s}
button:hover{background:#313f59}
button:active{transform:translateY(1px)}
button.on-btn{background:#166534;border-color:#22c55e;color:#fff;font-size:16px;padding:14px}
button.on-btn:hover{background:#15803d}
button.off-btn{background:#374151;border-color:#6b7280;color:#fff;font-size:16px;padding:14px}
button.off-btn:hover{background:#4b5563}
button.active{background:#1d4ed8;border-color:#60a5fa;color:#fff}
.panel{background:var(--card2);border:1px solid var(--bd);border-radius:12px;padding:14px 16px;margin-bottom:14px}
.val-row{display:flex;align-items:baseline;justify-content:space-between;margin-bottom:10px}
.val-num{font-size:32px;font-weight:800;color:#fde68a}
input[type=range]{width:100%;height:8px;accent-color:#f59e0b;cursor:pointer}
.fine{display:grid;grid-template-columns:repeat(4,1fr);gap:8px;margin-top:12px}
.presets{display:grid;grid-template-columns:repeat(3,1fr);gap:8px;margin-bottom:14px}
.presets button{padding:10px 6px;font-size:13px}
.warn{display:none;margin-bottom:12px;padding:9px 12px;border-radius:9px;background:#2b200d;border:1px solid #854d0e;color:#fcd34d;font-size:13px}
.note{font-size:12px;color:var(--muted);line-height:1.6}
</style>
</head>
<body>
<div class="box">
  <div class="head">
    <h1>MaixCAM 补光灯</h1>
    <span class="pill" id="pill">连接中...</span>
  </div>

  <div class="big-row">
    <button class="on-btn" onclick="setLight(true, null)">打开补光灯</button>
    <button class="off-btn" onclick="setLight(false, null)">关闭补光灯</button>
  </div>

  <div class="panel">
    <div class="val-row">
      <span style="color:var(--muted);font-weight:600">当前亮度</span>
      <span class="val-num"><span id="dutyTxt">35</span>%</span>
    </div>
    <input id="slider" type="range" min="5" max="100" step="1" value="35" oninput="onSlide(this.value)">
    <div class="fine">
      <button onclick="stepDuty(-10)">-10%</button>
      <button onclick="stepDuty(-5)">-5%</button>
      <button onclick="stepDuty(5)">+5%</button>
      <button onclick="stepDuty(10)">+10%</button>
    </div>
  </div>

  <div class="presets" id="presets">
    <button data-d="15" onclick="setLight(true, 15)">15% 微光</button>
    <button data-d="25" onclick="setLight(true, 25)">25% 柔和</button>
    <button data-d="35" onclick="setLight(true, 35)">35% 推荐</button>
    <button data-d="50" onclick="setLight(true, 50)">50% 适中</button>
    <button data-d="65" onclick="setLight(true, 65)">65% 明亮</button>
    <button data-d="80" onclick="setLight(true, 80)">80% 强光</button>
  </div>

  <div class="warn" id="warn">⚠ 亮度高于 70% 时灯珠容易发烫且白块易反光过曝，建议测试用 20%~50%。</div>
  <div class="note" id="msg">不占用串口和摄像头，可与分拣程序、网页标定同时开着实时微调。</div>
</div>

<script>
let cur = {on: false, duty: 35};
let timer = null;

function render(s) {
  cur = s;
  const pill = document.getElementById('pill');
  pill.className = 'pill ' + (s.on ? 'on' : 'off');
  pill.textContent = s.on ? ('已开启 · ' + s.duty + '%') : '已关闭';
  document.getElementById('dutyTxt').textContent = s.on ? s.duty : 0;
  document.getElementById('slider').value = s.duty;
  document.getElementById('warn').style.display = (s.on && s.duty > 70) ? 'block' : 'none';
  document.querySelectorAll('#presets button').forEach(b => {
    b.classList.toggle('active', s.on && Number(b.dataset.d) === Number(s.duty));
  });
}

async function fetchState() {
  try {
    const r = await fetch('/api/state');
    if (r.ok) render(await r.json());
  } catch (e) {
    const pill = document.getElementById('pill');
    pill.className = 'pill off';
    pill.textContent = '已断开';
  }
}

async function setLight(on, duty) {
  const body = {};
  if (on !== null) body.on = on;
  if (duty !== null) body.duty = Number(duty);
  try {
    const r = await fetch('/api/set', {
      method: 'POST',
      headers: {'Content-Type': 'application/json'},
      body: JSON.stringify(body)
    });
    if (r.ok) render(await r.json());
  } catch (e) {
    document.getElementById('msg').textContent = '设置失败，请检查相机 USB 连接';
  }
}

function onSlide(v) {
  document.getElementById('dutyTxt').textContent = v;
  clearTimeout(timer);
  timer = setTimeout(() => setLight(true, Number(v)), 60);
}

function stepDuty(delta) {
  const base = cur.on ? Number(cur.duty) : 0;
  const next = Math.max(0, Math.min(100, base + delta));
  if (next === 0) setLight(false, null);
  else setLight(true, next);
}

fetchState();
setInterval(fetchState, 2000);
</script>
</body>
</html>
"""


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
            self._send(200, HTML, "text/html; charset=utf-8")
        elif path == "/api/state":
            self._send(200, json.dumps(read_hw_state()), "application/json")
        else:
            self._send(404, "not found", "text/plain")

    def do_POST(self):
        path = self.path.split("?", 1)[0]
        if path != "/api/set":
            self._send(404, "not found", "text/plain")
            return
        n = int(self.headers.get("Content-Length", "0"))
        raw = self.rfile.read(n) if n > 0 else b"{}"
        try:
            req = json.loads(raw.decode("utf-8"))
        except Exception:
            self._send(400, json.dumps({"error": "bad json"}), "application/json")
            return
        st = apply_hw(on=req.get("on"), duty=req.get("duty"))
        self._send(200, json.dumps(st), "application/json")


def main():
    p = argparse.ArgumentParser(description="MaixCAM 2 fill-light web controller")
    p.add_argument("--host", default="0.0.0.0")
    p.add_argument("--port", type=int, default=DEFAULT_PORT)
    args = p.parse_args()
    read_hw_state()
    srv = ThreadingHTTPServer((args.host, args.port), Handler)
    srv.daemon_threads = True
    print("light_web listening on http://%s:%d/" % (args.host, args.port), flush=True)
    srv.serve_forever()


if __name__ == "__main__":
    main()
