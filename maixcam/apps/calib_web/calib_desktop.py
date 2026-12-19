import hashlib
import hmac
import secrets
import time
from http.cookies import SimpleCookie
from pathlib import Path
from urllib.parse import parse_qs

PAIR = Path('/root/sorting/calib/desktop_pair.sha256')
LIFETIME = 30 * 86400
USB = {'10.4.231.1': '10.4.231.100', '10.4.232.1': '10.4.232.100'}
FORM = '''<!doctype html><html lang="zh-CN"><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>点哪抓哪 · 配对</title>
<style>body{margin:12vh auto;padding:20px;max-width:380px;font:16px/1.6 sans-serif;color:#173447}
input,button{font:inherit;box-sizing:border-box;width:100%;padding:12px;margin:8px 0;border-radius:6px;border:1px solid #81949d}
button{background:#00685c;color:white;border:0;cursor:pointer}</style>
<h2>点哪抓哪 · 网页标定</h2><p>输入相机显示的四位口令。此浏览器将在 30 天内自动打开标定页，重新配对会取消之前的授权。</p>
<form method="post" action="/desktop" autocomplete="off">
<label>本次口令<input name="code" pattern="[0-9]{4}" inputmode="numeric" autofocus required></label>
<button>配对并打开</button></form>'''


def digest(value):
    return hashlib.sha256(value.encode()).hexdigest()


def paired(header):
    cookie = SimpleCookie()
    try:
        cookie.load(header)
        if 'calib_pc' not in cookie or not PAIR.is_file():
            return False
        age = time.time() - PAIR.stat().st_mtime
        return 0 <= age < LIFETIME and hmac.compare_digest(
            PAIR.read_text(), digest(cookie['calib_pc'].value))
    except (OSError, ValueError):
        return False


def desktop(request, key):
    address = request.connection.getsockname()[0]
    host = address + ':8090'
    if USB.get(address) != request.client_address[0] or request.headers.get('Host') != host:
        return request.send_error(403)
    token = None
    if request.command == 'POST':
        if request.headers.get('Origin') != 'http://' + host:
            return request.send_error(403)
        size = request.headers.get('Content-Length', '')
        if not size.isdigit() or len(size) > 2 or int(size) > 32:
            return request.send_error(400)
        data = parse_qs(request.rfile.read(int(size)).decode('ascii', 'replace'))
        if data.get('code') != [key]:
            return request._send(403, (FORM + '<p>口令有误，请核对相机屏幕。</p>').encode(), 'text/html; charset=utf-8')
        token = secrets.token_hex(32)
        temp = PAIR.with_suffix('.' + secrets.token_hex(8))
        try:
            temp.write_text(digest(token))
            temp.replace(PAIR)
        except OSError:
            return request.send_error(500)
    elif not paired(request.headers.get('Cookie', '')):
        return request._send(200, FORM.encode(), 'text/html; charset=utf-8')
    request.send_response(303)
    request.send_header('Cache-Control', 'no-store')
    if token:
        request.send_header('Set-Cookie', 'calib_pc=%s; Path=/desktop; HttpOnly; SameSite=Lax; Max-Age=%d' % (token, LIFETIME))
    request.send_header('Location', '/?k=' + key)
    request.send_header('Content-Length', '0')
    request.end_headers()
