# -*- coding: utf-8 -*-
"""放块标定用：拿「放块前的背景照」和「放块后的照片」做差，找出物块中心（纯 Python，电脑可测）。

两步：先在缩小图（默认 1/4）上找差异最大的连通块，再回到原图该块附近求精确质心。
photo 需要 rgb(x0, y0, w, h) -> bytes（RGB888，行优先）和 rgb_small(sw, sh) -> bytes。
"""

DIFF_THR = 40          # 任一通道差 > 40 算变化
SCALE = 4
MIN_AREA_SMALL = 40    # 缩小图上至少这么多像素（40 mm 物块约 200~400）
MIN_AREA_FULL = MIN_AREA_SMALL * SCALE * SCALE   # 原图对应阈值（640 像素）
PAD = 6


def _mask(a, b, n):
    out = bytearray(n)
    for i in range(n):
        j = 3 * i
        if (abs(a[j] - b[j]) > DIFF_THR or abs(a[j + 1] - b[j + 1]) > DIFF_THR
                or abs(a[j + 2] - b[j + 2]) > DIFF_THR):
            out[i] = 1
    return out


def _largest(mask, w, h, min_area=MIN_AREA_SMALL):
    """最大连通块；碰到画面边缘的块（如背景照里停靠点夹爪夹着的块露出一角）只在没有别的块时才用。"""
    seen = bytearray(len(mask))
    best = None
    best_edge = None
    for s in range(len(mask)):
        if not mask[s] or seen[s]:
            continue
        seen[s] = 1
        stack, comp = [s], []
        while stack:
            i = stack.pop()
            comp.append(i)
            x, y = i % w, i // w
            for nx, ny in ((x + 1, y), (x - 1, y), (x, y + 1), (x, y - 1)):
                if 0 <= nx < w and 0 <= ny < h:
                    j = ny * w + nx
                    if mask[j] and not seen[j]:
                        seen[j] = 1
                        stack.append(j)
        edge = any(i % w in (0, w - 1) or i // w in (0, h - 1) for i in comp)
        if edge:
            if best_edge is None or len(comp) > len(best_edge):
                best_edge = comp
        elif best is None or len(comp) > len(best):
            best = comp
    if best is None or (best_edge is not None and len(best) < min_area and len(best_edge) > len(best)):
        return best_edge
    return best


def find_block(bg, photo, cam_w=640, cam_h=480):
    """返回 (cx, cy, area_px) 或 None。"""
    sw, sh = cam_w // SCALE, cam_h // SCALE
    comp = _largest(_mask(bg.rgb_small(sw, sh), photo.rgb_small(sw, sh), sw * sh), sw, sh)
    if comp is None or len(comp) < MIN_AREA_SMALL:
        return None
    xs = [i % sw for i in comp]
    ys = [i // sw for i in comp]
    x0 = max(0, (min(xs) - PAD) * SCALE)
    y0 = max(0, (min(ys) - PAD) * SCALE)
    x1 = min(cam_w, (max(xs) + 1 + PAD) * SCALE)
    y1 = min(cam_h, (max(ys) + 1 + PAD) * SCALE)
    w, h = x1 - x0, y1 - y0
    comp = _largest(_mask(bg.rgb(x0, y0, w, h), photo.rgb(x0, y0, w, h), w * h), w, h, min_area=MIN_AREA_FULL)
    if comp is None or len(comp) < MIN_AREA_FULL:
        return None
    n = len(comp)
    cx = sum(i % w for i in comp) / float(n) + x0
    cy = sum(i // w for i in comp) / float(n) + y0
    return (cx, cy, n)
