"""转台分盒逻辑（纯 Python，无 maix 依赖，PC 上可单测）。

储物盒随底部转台转动，夹爪固定在投放孔上方放料。流程：夹到物块、升到安全高度后，
先 TS<n> 把对应盒子转到投放孔下并确认到位，再走到投放孔张开夹爪。

- 类别键 = (形状, 颜色)；长方体按正方体、正四面体按圆锥处理（本轮验收只有 4 种形状）。
- 盒号 1–6 按首次出现顺序动态分配（R-04/R-10），同类永远进同一个盒子；第 7 类不抓。
- 每盒最多 4 件（比赛规则），满了就跳过该类物块，不混放。
- 盒号 -> 转盘格位：slot = (盒号 - 1 + bin_slot_offset) % 6。ZH 时正对投放孔的那一格
  就是格 0；bin_slot_offset 是「格 0 里放的是几号盒」的偏移，由 machine_calib.json 提供，
  默认 0（1 号盒在格 0）。实物布置与此不符时只改这个偏移，不改代码。
- 固件 TS 永远只朝正方向转：每次转的角度 = ((目标格 - 当前格) mod 6) * 60°。
"""

N_BINS = 6
BIN_CAPACITY = 4
SCHOOL_BIN_CAPACITY = 2              # 本次校赛同一种类别只有 2 件（一大一小），满 2 件即视为满盒
DEG_PER_SLOT = 60
# 8 rpm 巡航（固件 TT_RPM=8）：每格约 1.25 s，加上斜坡与停稳余量按 1.6 s/格估超时
TURN_MS_PER_SLOT = 1600

# 本轮只有红绿蓝白：灰色识别结果按白色分盒，原始识别/日志不变。
COLOR_ALIAS = {"gray": "white"}

# 本轮验收只有正方体、圆柱、圆锥、球体；长方体误判归入正方体。
SHAPE_ALIAS = {"tetrahedron": "cone", "cuboid": "cube"}      # 2026-12-06：正四面体按圆锥处理


def class_key(shape, color):
    shape = str(shape).strip().lower()
    color = str(color).strip().lower()
    return (SHAPE_ALIAS.get(shape, shape), COLOR_ALIAS.get(color, color))


def slot_for_bin(bin_no, offset=0):
    if not 1 <= bin_no <= N_BINS:
        raise ValueError("bin must be 1..%d" % N_BINS)
    return (bin_no - 1 + int(offset)) % N_BINS


def turn_slots(cur, target):
    """固件只朝正方向转：需要正转的格数（0..5）。"""
    return (int(target) - int(cur)) % N_BINS


def turn_timeout_ms(cur, target, margin_ms=3000):
    return turn_slots(cur, target) * TURN_MS_PER_SLOT + margin_ms


class BinBook:
    """类别 -> 盒号分配与每盒计数。"""

    def __init__(self, offset=0, capacity=BIN_CAPACITY):
        self.offset = int(offset)
        self.capacity = capacity
        self.bins = {}        # class_key -> bin_no
        self.counts = {}      # bin_no -> n

    def lookup(self, shape, color):
        """返回 (盒号, 原因)。盒号为 None 时不应抓取：'full' 或 'no_bin'（第 7 类）。
        不改变状态；成功投放后再调 commit。"""
        key = class_key(shape, color)
        b = self.bins.get(key)
        if b is None:
            if len(self.bins) >= N_BINS:
                return None, "no_bin"
            b = len(self.bins) + 1
        if self.counts.get(b, 0) >= self.capacity:
            return None, "full"
        return b, "ok"

    def lookup_smart(self, shape, color):
        """在严格匹配基础上增加稳妥归并，返回 (盒号, 原因, 归并后的 (shape, color))：
        1) 原类别可直接进盒 -> 返回 (b, 'ok', key)；
        2) 若因误判出现第 7 类(no_bin) 或误判进已满盒(full)：
           - 先看已有盒子里「同颜色且未满」的是否只剩唯一 1 个，是则归并到该盒；
           - 再看全部 6 个盒已建齐时，全盘「未满」的盒子是否只剩唯一 1 个，是则必然属于该盒。
        3) 仍有歧义时不冒险乱放，返回 (None, why, None)。
        """
        key = class_key(shape, color)
        b, why = self.lookup(shape, color)
        if b is not None:
            return b, "ok", key
        open_bins = [(k, bn) for k, bn in self.bins.items() if self.counts.get(bn, 0) < self.capacity]
        same_col = [(k, bn) for k, bn in open_bins if k[1] == key[1]]
        if len(same_col) == 1:
            return same_col[0][1], "fallback_color", same_col[0][0]
        if len(self.bins) >= N_BINS and len(open_bins) == 1:
            return open_bins[0][1], "fallback_sole", open_bins[0][0]
        return None, why, None

    def commit(self, shape, color):
        """确认投放成功后记账；返回盒号。"""
        b, why = self.lookup(shape, color)
        if b is None:
            raise ValueError("cannot commit: %s" % why)
        self.bins[class_key(shape, color)] = b
        self.counts[b] = self.counts.get(b, 0) + 1
        return b

    def slot(self, bin_no):
        return slot_for_bin(bin_no, self.offset)

    def reset(self):
        self.bins.clear()
        self.counts.clear()

    def snapshot(self):
        return {"bins": {"%s/%s" % k: v for k, v in self.bins.items()},
                "counts": dict(self.counts)}
