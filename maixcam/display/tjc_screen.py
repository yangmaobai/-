"""淘晶驰（TJC / USART HMI）串口屏驱动，MaixCAM 2 侧。

接线与屏幕工程见 docs/串口屏方案.md。屏幕工程里 main 页约定的控件：
  n0 数值（序号）、t0 文本（物品名称）、p0 图片（资源 ID 见 display_map.pic_id）、n1 数值（成功总数）。

``dev`` 只需 ``write(bytes)`` 和 ``read(n) -> bytes``（maix uart.UART 或 pyserial 皆可，
板上用法见 open_maix_uart）；时钟与睡眠可注入，便于电脑上单测。
"""

import time

from display_map import BG_GRID_PIC_ID, BLANK_PIC_ID, item_name, pic_id, safe_item_name, safe_pic_id

TERM = b"\xff\xff\xff"
# MaixCAM 2 UART4：A21=TX、A22=RX。屏出厂波特率 9600（2026-12-05 实测 TJC4827T150_011N 只在 9600 应答），
# 工程里不要改 bauds，保持 9600；发一次约 60 字节 ≈ 70 ms，够用。
SCREEN_UART = ("/dev/ttyS4", 9600)
N_BINS = 6
GRID_BCO_NORMAL = 8519
GRID_BCO_ACTIVE = 4710
SCREEN_BG_DARK = 6406
SCREEN_FG_WHITE = 65535
TABLE_BG_WHITE = 65535
TABLE_FG_BLACK = 0
TABLE_DONE_GREEN = 1024
TABLE_YS = (2, 34, 104, 174, 244)
TABLE_HALVES = (
    (2, 32, 107, 177, 239),
    (241, 271, 346, 416, 478),
)
TABLE_HEADERS = ("序号", "货物名称", "图片", "分拣成功总数量")
TABLE_ICON_SIZE = 64


def _split_item_name(name):
    """长货名按“颜色 / 形状”拆成两行，适配 2 列 x 3 行每格 75px 宽。"""
    text = str(name)
    if len(text) <= 3:
        return (text,)
    if len(text) >= 3 and text[1] == "色":
        return (text[:2], text[2:])
    mid = len(text) // 2
    return (text[:mid], text[mid:])


def open_maix_uart():
    """板上打开 UART4（A21/A22）。ttyS0 留给 STM32，不要动。"""
    from maix import uart, pinmap, err
    try:  # 本进程不再自己监听默认通信协议（comm.set_comm_method 在这版 maix 里不存在）
        from maix import comm
        comm.rm_default_comm_listener()
    except Exception:
        pass
    err.check_raise(pinmap.set_pin_function("A21", "UART4_TX"), "A21")
    err.check_raise(pinmap.set_pin_function("A22", "UART4_RX"), "A22")
    return uart.UART(SCREEN_UART[0], SCREEN_UART[1])


class TjcScreen:
    def __init__(self, dev, clock_ms=None, sleep_ms=None, blind=False):
        """blind=True：板上 launcher 守护进程还在读 ttyS4、吞掉屏的应答时用——
        不等应答，按 9600 波特率的发送时间加余量等待后当作已显示（2026-12-05 实测，见 docs/串口屏方案.md 第 8 节）。"""
        self.blind = blind
        self.dev = dev
        self.clock_ms = clock_ms or (lambda: int(time.time() * 1000))
        self.sleep_ms = sleep_ms or (lambda ms: time.sleep(ms / 1000.0))
        self.buf = b""

    def send(self, cmd):
        """发一条屏指令（GBK 编码 + 三个 0xFF）。"""
        self.dev.write(cmd.encode("gbk", "replace") + TERM)

    def _drain(self):
        data = self.dev.read(64)
        if data:
            self.buf += data

    def wait_ack(self, timeout_ms=300):
        """发 sendme 并等 0x66 应答。屏按顺序处理指令，收到应答说明前面的显示指令都执行完。"""
        self.buf = b""
        self._drain()
        self.buf = b""
        self.send("sendme")
        end = self.clock_ms() + timeout_ms
        while True:
            self._drain()
            if b"\x66" in self.buf and TERM in self.buf[self.buf.index(b"\x66"):]:
                return True
            if self.clock_ms() >= end:
                return False
            self.sleep_ms(5)

    def show_item(self, seq, shape, color, total, confirm=True, timeout_ms=300):
        """一件放进盒子后调用：序号、名称、图片、分拣成功总数。

        返回 True 表示屏幕已应答（或 confirm=False 只管发出）；False 表示屏没回应，
        调用方应重试或记日志，不能当成已显示。
        """
        self.send("n0.val=%d" % int(seq))
        self.send('t0.txt="%s"' % item_name(shape, color))
        self.send("p0.pic=%d" % pic_id(shape, color))
        self.send("n1.val=%d" % int(total))
        if self.blind:
            self.sleep_ms(150)       # 约 60 字节 @9600 ≈ 70 ms，屏处理 + 余量
            return True
        return self.wait_ack(timeout_ms) if confirm else True

    def show_done(self, text="分拣结束", confirm=True, timeout_ms=300):
        """分拣任务结束后仅更新顶栏文本。"""
        self.send('t0.txt="%s"' % str(text).replace('"', "'"))
        if self.blind:
            self.sleep_ms(100)
            return True
        return self.wait_ack(timeout_ms) if confirm else True

    def reset(self, total=0):
        """每轮开始：清空显示。pic 用 255 之类越界值不可靠，这里让工程里 p0 回到默认空白图 ID=16。"""
        self.send("n0.val=0")
        self.send('t0.txt=""')
        self.send("p0.pic=16")
        self.send("n1.val=%d" % int(total))
        if self.blind:
            self.sleep_ms(150)
            return True
        return self.wait_ack()


class TjcGridScreen(TjcScreen):
    """2 列 x 3 行六格表格版串口屏驱动。

    main 页控件约定：
      顶栏: n0 数值(最新序号)、t0 文本(最新物品名称)、n1 数值(分拣成功总数)
      六格(k=1..6): p{k} 图片(小图/空白16)、t{k} 文本(名称)、c{k} 文本(件数)
    """

    def __init__(self, dev, clock_ms=None, sleep_ms=None, blind=False):
        super().__init__(dev, clock_ms=clock_ms, sleep_ms=sleep_ms, blind=blind)
        self.active_bin = None
        self.cells = {}
        self.last_top = None

    def _finish(self, blind_ms, confirm=True, timeout_ms=400):
        if self.blind:
            self.sleep_ms(blind_ms)
            return True
        return self.wait_ack(timeout_ms) if confirm else True

    def _send_cell(self, k, pid, name, cnt_txt, active):
        bco = GRID_BCO_ACTIVE if active else GRID_BCO_NORMAL
        self.send("p%d.pic=%d" % (k, pid))
        self.send('t%d.txt="%s"' % (k, name))
        self.send('c%d.txt="%s"' % (k, cnt_txt))
        self.send("t%d.bco=%d" % (k, bco))
        self.send("c%d.bco=%d" % (k, bco))

    def reset(self, total=0, confirm=True, timeout_ms=800, redraw=False):
        """每轮开始清零顶栏并清空 1~6 号格。redraw=True 时先重载第 0 页恢复底图。"""
        if redraw:
            self.send("page 0")
            if self.blind:
                self.sleep_ms(100)
        self.send("n0.val=0")
        self.send('t0.txt=""')
        self.send("n1.val=%d" % int(total))
        for k in range(1, N_BINS + 1):
            self.send("p%d.pic=%d" % (k, BLANK_PIC_ID))
            self.send('t%d.txt=""' % k)
            self.send('c%d.txt=""' % k)
            self.send("t%d.bco=%d" % (k, GRID_BCO_NORMAL))
            self.send("c%d.bco=%d" % (k, GRID_BCO_NORMAL))
        self.active_bin = None
        self.cells.clear()
        self.last_top = None
        return self._finish(550, confirm=confirm, timeout_ms=timeout_ms)

    def show_waiting(self, text="等待分拣开始", confirm=True, timeout_ms=400):
        """清屏并居中显示开机等待提示，不依赖额外的 .tft 页面。"""
        msg = str(text).replace('"', "'")
        self.send("cls %d" % SCREEN_BG_DARK)
        self.send(
            'xstr 0,106,480,60,0,%d,%d,1,1,1,"%s"'
            % (SCREEN_FG_WHITE, SCREEN_BG_DARK, msg)
        )
        return self._finish(150, confirm=confirm, timeout_ms=timeout_ms)

    def show_done(self, text="分拣结束", confirm=True, timeout_ms=300):
        """分拣任务结束后重刷已占用的格子与计数并更新顶栏，防止中途供电闪屏丢格子。"""
        if self.last_top is not None:
            self.send("n0.val=%d" % self.last_top[0])
            self.send("n1.val=%d" % self.last_top[2])
        for j in sorted(self.cells):
            pid, name, cnt_txt = self.cells[j]
            self._send_cell(j, pid, name, cnt_txt, active=(j == self.active_bin))
        self.send('t0.txt="%s"' % str(text).replace('"', "'"))
        return self._finish(100 + 90 * len(self.cells), confirm=confirm, timeout_ms=timeout_ms)

    def show_top(self, seq, shape, color, total, confirm=True, timeout_ms=300):
        """仅更新顶栏（用于手动 SLOT 0..5 或无盒号场景）。"""
        name = safe_item_name(shape, color).replace('"', "'")
        self.last_top = (int(seq), name, int(total))
        self.send("n0.val=%d" % int(seq))
        self.send('t0.txt="%s"' % name)
        self.send("n1.val=%d" % int(total))
        return self._finish(120, confirm=confirm, timeout_ms=timeout_ms)

    def show_bin(self, seq, bin_no, shape, color, count, total, capacity=4, confirm=True, timeout_ms=400):
        """投放一件进 bin_no(1..6) 后更新顶栏与全部已占用格（自愈屏闪烁/重启丢失）。"""
        k = int(bin_no)
        if not 1 <= k <= N_BINS:
            raise ValueError("bin_no must be 1..%d, got %r" % (N_BINS, bin_no))
        cnt = int(count)
        cap = int(capacity)
        name = safe_item_name(shape, color).replace('"', "'")
        pid = safe_pic_id(shape, color)
        cnt_txt = ("%d/%d 满" % (cnt, cap)) if cnt >= cap else ("%d/%d 件" % (cnt, cap))
        self.cells[k] = (pid, name, cnt_txt)
        self.last_top = (int(seq), name, int(total))
        self.send("n0.val=%d" % int(seq))
        self.send('t0.txt="%s"' % name)
        self.send("n1.val=%d" % int(total))
        for j in sorted(self.cells):
            c_pid, c_name, c_cnt = self.cells[j]
            self._send_cell(j, c_pid, c_name, c_cnt, active=(j == k))
        self.active_bin = k
        return self._finish(250 + 90 * max(0, len(self.cells) - 1), confirm=confirm, timeout_ms=timeout_ms)


class TjcTableScreen(TjcScreen):
    """白底黑框 2 列 x 3 行（同屏 6 格）表格版串口屏驱动。

    每格包含同一货物的全部 4 项信息（序号 | 货物名称 | 图片 | 分拣成功总数量）。
    底图使用屏内 pic 17（17_bg_table.png，纯白底 2x3 网格与表头），
    内容用原生指令 xstr / pic 绘制在对应格内；每次更新整表重绘，天然防供电闪屏丢内容。
    """

    MAX_VISIBLE_ROWS = 6

    def __init__(self, dev, clock_ms=None, sleep_ms=None, blind=False):
        super().__init__(dev, clock_ms=clock_ms, sleep_ms=sleep_ms, blind=blind)
        self.slots = {}      # {slot_idx (0..5): (row_no, name, pid, count)}
        self.rows = []       # 仅用于 show_item 顺序模式（最多保留最新 6 条）
        self.grand_total = 0

    def _finish(self, blind_ms, confirm=True, timeout_ms=500):
        if self.blind:
            self.sleep_ms(blind_ms)
            return True
        return self.wait_ack(timeout_ms) if confirm else True

    def _draw_frame(self):
        self.send("pic 0,0,%d" % BG_GRID_PIC_ID)

    def _draw_cell(self, slot_idx, seq, name, pid, total):
        r, c = slot_idx // 2, slot_idx % 2
        xs = TABLE_HALVES[c]
        y0, y1 = TABLE_YS[r + 1], TABLE_YS[r + 2]
        rh = y1 - y0 - 4
        # 序号
        self.send(
            'xstr %d,%d,%d,%d,0,%d,%d,1,1,1,"%d"'
            % (xs[0] + 2, y0 + 2, xs[1] - xs[0] - 3, rh, TABLE_FG_BLACK, TABLE_BG_WHITE, int(seq))
        )
        # 货物名称（<=3 字单行居中，>3 字两行居中）
        nx, nw = xs[1] + 2, xs[2] - xs[1] - 3
        lines = _split_item_name(name)
        if len(lines) == 1:
            self.send(
                'xstr %d,%d,%d,%d,0,%d,%d,1,1,1,"%s"'
                % (nx, y0 + 2, nw, rh, TABLE_FG_BLACK, TABLE_BG_WHITE, lines[0])
            )
        else:
            self.send(
                'xstr %d,%d,%d,22,0,%d,%d,1,1,1,"%s"'
                % (nx, y0 + 11, nw, TABLE_FG_BLACK, TABLE_BG_WHITE, lines[0])
            )
            self.send(
                'xstr %d,%d,%d,22,0,%d,%d,1,1,1,"%s"'
                % (nx, y0 + 37, nw, TABLE_FG_BLACK, TABLE_BG_WHITE, lines[1])
            )
        # 图片（64x64 纯白底图标居中）
        px = (xs[2] + xs[3] - TABLE_ICON_SIZE) // 2
        py = (y0 + y1 - TABLE_ICON_SIZE) // 2
        self.send("pic %d,%d,%d" % (px, py, int(pid)))
        # 分拣成功总数量
        self.send(
            'xstr %d,%d,%d,%d,0,%d,%d,1,1,1,"%d"'
            % (xs[3] + 2, y0 + 2, xs[4] - xs[3] - 3, rh, TABLE_FG_BLACK, TABLE_BG_WHITE, int(total))
        )

    def _render(self, footer="", confirm=True, timeout_ms=600):
        self._draw_frame()
        keys = sorted(self.slots)
        for slot_idx in keys:
            seq, name, pid, total = self.slots[slot_idx]
            self._draw_cell(slot_idx, seq, name, pid, total)
        if footer:
            msg = str(footer).replace('"', "'")
            self.send(
                'xstr 4,247,472,24,0,%d,%d,1,1,1,"%s"'
                % (TABLE_DONE_GREEN, TABLE_BG_WHITE, msg)
            )
        blind_ms = 220 + 210 * len(keys) + (100 if footer else 0)
        return self._finish(blind_ms, confirm=confirm, timeout_ms=timeout_ms)

    def reset(self, total=0, confirm=True, timeout_ms=600, redraw=False):
        """每轮开始清空 6 格记录并绘制空白 2x3 表格。"""
        self.slots.clear()
        self.rows.clear()
        self.grand_total = int(total)
        return self._render(confirm=confirm, timeout_ms=timeout_ms)

    def show_waiting(self, text="等待分拣开始", confirm=True, timeout_ms=400):
        """开机白底居中显示等待提示。"""
        msg = str(text).replace('"', "'")
        self.send("cls %d" % TABLE_BG_WHITE)
        self.send(
            'xstr 0,106,480,60,0,%d,%d,1,1,1,"%s"'
            % (TABLE_FG_BLACK, TABLE_BG_WHITE, msg)
        )
        return self._finish(150, confirm=confirm, timeout_ms=timeout_ms)

    def show_item(self, seq, shape, color, total, confirm=True, timeout_ms=600):
        name = safe_item_name(shape, color).replace('"', "'")
        pid = safe_pic_id(shape, color)
        self.grand_total = int(total)
        self.rows.append((int(seq), name, pid, int(total)))
        self.slots = {idx: row for idx, row in enumerate(self.rows[-self.MAX_VISIBLE_ROWS:])}
        return self._render(confirm=confirm, timeout_ms=timeout_ms)

    def show_bin(self, seq, bin_no, shape, color, count, total, capacity=4, confirm=True, timeout_ms=600):
        """按仓位固定落在 2 列 x 3 行对应格（1..6 号仓同屏显示）：
        格内序号=储物盒号(1..6)，数量=该盒分拣成功件数。
        """
        k = int(bin_no)
        if not 1 <= k <= N_BINS:
            raise ValueError("bin_no must be 1..%d, got %r" % (N_BINS, bin_no))
        cnt = int(count)
        name = safe_item_name(shape, color).replace('"', "'")
        pid = safe_pic_id(shape, color)
        self.grand_total = int(total)
        self.slots[k - 1] = (k, name, pid, cnt)
        return self._render(confirm=confirm, timeout_ms=timeout_ms)

    def show_top(self, seq, shape, color, total, confirm=True, timeout_ms=600):
        return self.show_item(seq=seq, shape=shape, color=color, total=total, confirm=confirm, timeout_ms=timeout_ms)

    def show_done(self, text="分拣结束", confirm=True, timeout_ms=600):
        """分拣结束：保留全部已占用格（最多 6 格），并在底栏显示结束提示与总件数。"""
        label = str(text).replace('"', "'")
        if self.grand_total > 0:
            label = "%s（共 %d 件）" % (label, self.grand_total)
        return self._render(footer=label, confirm=confirm, timeout_ms=timeout_ms)
