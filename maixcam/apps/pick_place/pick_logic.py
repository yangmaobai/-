"""Pure logic for the pick_place app (no maix imports, unit-tested on a PC).

- load_calib: read machine_calib.json written by calib_points and list what is missing
- limits_for: soft-limit window (SL) that covers park / drop / calibration points
- detect_blobs: background-difference object detection on small RGB frames
- pick_plan: the step list for one pick -> drop cycle
- pick_lift_us: grip height by block size, using the lift calibration (LIFT CAL page)
"""

import json
import math

import calib_math as cm
import lift_math as lm

# 固件默认软限位（0.1 mm），见 AGENTS.md 硬件要点
DEFAULT_LIMITS = (0, 1930, -500, 900)
FREE_LIMIT = 3000           # 固件 LIM_FREE_10: SL 参数不能超出 +-300 mm
LIMIT_MARGIN = 50           # 在记录过的位置外再留 5 mm
MIN_LIFT_GAP_US = 50        # 与 calib_points 的检查一致：安全高度至少比抓取高度高 50 us


def load_calib(path):
    """Return (calib dict, list of missing item names)."""
    with open(path, encoding="utf-8") as f:
        d = json.load(f)
    missing = []
    fit = d.get("fit") or {}
    if not fit.get("matrix"):
        missing.append("fit (need >= %d points)" % cm.MIN_POINTS)
    for k in ("park_x10", "drop_x10", "lift_safe_us", "lift_pick_us"):
        if d.get(k) is None:
            missing.append(k.replace("_x10", ""))
    # 11-29 早上那份标定 SAFE=PICK=1300、PARK=DROP=(0,0)：抓取时升降根本不动、投放就在停靠点。
    # 标定 app 现在会拦，但旧文件要在这里拦住，提示重新记录。
    if d.get("lift_safe_us") is not None and d.get("lift_pick_us") is not None \
            and d["lift_safe_us"] < d["lift_pick_us"] + MIN_LIFT_GAP_US:
        missing.append("SAFE must be >= PICK + %d us (re-record SAFE/PICK)" % MIN_LIFT_GAP_US)
    if d.get("park_x10") is not None and d.get("drop_x10") is not None \
            and (d["park_x10"], d.get("park_y10")) == (d["drop_x10"], d.get("drop_y10")):
        missing.append("DROP equals PARK (re-record DROP over the hole)")
    return d, missing


def fit_matrix(calib, size_mm=None):
    """按物块尺寸选择透视矩阵：20 mm 小块有独立标定时优先用 fit_auto_20/fit_20，否则回落到 40 mm 主矩阵。
    这里找块用的是背景差分/分割轮廓重心，和放块标定「自动找块」同一种量法，所以同口径优先用 fit_auto。"""
    if size_mm is not None and str(size_mm) == "20":
        f20 = calib.get("fit_20") or {}
        fa20 = calib.get("fit_auto_20") or {}
        if fa20.get("matrix") and f20.get("method") == "block20":
            return fa20["matrix"]
        if f20.get("matrix"):
            return f20["matrix"]
    fa = calib.get("fit_auto") or {}
    if fa.get("matrix") and (calib.get("fit") or {}).get("method") == "block40":
        return fa["matrix"]
    return calib["fit"]["matrix"]


LARGE_CONE_X_OFFSET_MM = -8.0        # 2026-12-19：抓 40mm 大圆锥时天车在 X 方向少走 8 mm


def pixel_to_machine10(calib, px, py, size_mm=None):
    x, y = cm.project(fit_matrix(calib, size_mm=size_mm), (px, py))
    return int(round(x * 10)), int(round(y * 10))


def pick_target_machine10(calib, px, py, blob=None):
    """计算抓取目标天车坐标 (0.1mm)：仅 40mm 大圆锥在 X 方向少走 8mm，其余物块保持标定原值。"""
    sz = blob.get("size_mm") if blob else None
    x10, y10 = pixel_to_machine10(calib, px, py, size_mm=sz)
    if blob and blob.get("shape_name") == "cone" and sz == 40:
        x10 += int(round(LARGE_CONE_X_OFFSET_MM * 10))
    return x10, y10


def limits_for(calib, extra=()):
    """SL window (xlo, xhi, ylo, yhi) in 0.1 mm covering every recorded position.

    Returns None when the firmware default already covers them (then LM1 is enough).
    """
    if calib.get("user_limits"):          # 12-05：网页标定里用户自己设的 XY 限位优先
        out = tuple(int(v) for v in calib["user_limits"])
        return None if out == DEFAULT_LIMITS else out
    pts = list(extra)
    for kx, ky in (("park_x10", "park_y10"), ("drop_x10", "drop_y10")):
        if calib.get(kx) is not None:
            pts.append((calib[kx], calib[ky]))
    for p in calib.get("points") or []:
        pts.append((p["machine_x10"], p["machine_y10"]))
    xlo, xhi, ylo, yhi = DEFAULT_LIMITS
    for x, y in pts:
        xlo = min(xlo, x - LIMIT_MARGIN)
        xhi = max(xhi, x + LIMIT_MARGIN)
        ylo = min(ylo, y - LIMIT_MARGIN)
        yhi = max(yhi, y + LIMIT_MARGIN)
    out = (max(xlo, -FREE_LIMIT), min(xhi, FREE_LIMIT), max(ylo, -FREE_LIMIT), min(yhi, FREE_LIMIT))
    return None if out == DEFAULT_LIMITS else tuple(int(v) for v in out)


def in_limits(lim, x10, y10):
    xlo, xhi, ylo, yhi = lim or DEFAULT_LIMITS
    return xlo <= x10 <= xhi and ylo <= y10 <= yhi


# ---------------------------------------------------------------- detection
def detect_blobs(bg, cur, w, h, scale=1, thr=45, min_area=12, max_area=None, ignore=None, split=False,
                 mask_out=None):
    """Find objects that differ from the empty-tray background.

    ``bg`` / ``cur`` are RGB888 bytes of the same small frame (w x h).  A pixel is
    foreground when any channel differs by more than ``thr``.  4-connected regions
    with ``min_area`` <= area <= ``max_area`` (in small-frame pixels) are returned,
    largest first, as dicts with centroid / bbox in full-resolution pixels
    (small coords * ``scale``), area, second moments ``cov`` (full-res px^2) and the
    mean RGB of ``cur`` over the region.
    ``ignore`` is an optional (x, y, w, h) rectangle in small-frame pixels to skip.
    ``split``: 挨在一起的块（连成一片的区域）用腐蚀找「核」再按最近核分开，
    分出来的每块带 ``group``（同一片区域的编号）。分不开的保持一块。
    ``mask_out``：传一个 dict 进来，会放进前景图 ``mask``（非 0 = 和背景不同）供推开时查空地。
    """
    n = w * h
    if len(bg) < n * 3 or len(cur) < n * 3:
        raise ValueError("frame bytes too short for %dx%d RGB" % (w, h))
    if max_area is None:
        max_area = n // 4
    mask = bytearray(n)
    for i in range(n):
        j = 3 * i
        if (abs(cur[j] - bg[j]) > thr or abs(cur[j + 1] - bg[j + 1]) > thr
                or abs(cur[j + 2] - bg[j + 2]) > thr):
            mask[i] = 1
    if ignore is not None:
        ix, iy, iw, ih = ignore
        for yy in range(max(0, iy), min(h, iy + ih)):
            for xx in range(max(0, ix), min(w, ix + iw)):
                mask[yy * w + xx] = 0
    if mask_out is not None:
        mask_out.update(mask=mask, w=w, h=h, scale=scale)
    blobs = []
    group = 0
    for start in range(n):
        if mask[start] != 1:
            continue
        mask[start] = 2
        stack = [start]
        pix = []
        while stack:
            i = stack.pop()
            pix.append(i)
            x, y = i % w, i // w
            for k in ((i - 1) if x > 0 else -1, (i + 1) if x < w - 1 else -1,
                      (i - w) if y > 0 else -1, (i + w) if y < h - 1 else -1):
                if k >= 0 and mask[k] == 1:
                    mask[k] = 2
                    stack.append(k)
        if not (min_area <= len(pix) <= max_area):
            continue
        parts = split_region(pix, w, h, min_area) if split else [pix]
        for part in parts:
            b = _blob_from(part, w, scale, cur)
            if len(parts) > 1:
                b["group"] = group
            blobs.append(b)
        group += 1
    blobs.sort(key=lambda b: -b["area"])
    return blobs


def _blob_from(pix, w, scale, cur):
    cnt = len(pix)
    sx = sy = sxx = syy = sxy = 0
    sr = sg = sb = 0
    x0 = y0 = 1 << 30
    x1 = y1 = -1
    for i in pix:
        x, y = i % w, i // w
        sx += x
        sy += y
        sxx += x * x
        syy += y * y
        sxy += x * y
        j = 3 * i
        sr += cur[j]
        sg += cur[j + 1]
        sb += cur[j + 2]
        x0, x1, y0, y1 = min(x0, x), max(x1, x), min(y0, y), max(y1, y)
    mx, my = sx / cnt, sy / cnt
    s2 = scale * scale
    # 每个像素是 1x1 的小方格，方差加 1/12
    cov = ((sxx / cnt - mx * mx + 1 / 12.0) * s2, (syy / cnt - my * my + 1 / 12.0) * s2,
           (sxy / cnt - mx * my) * s2)
    pts = [(i % w, i // w) for i in pix]
    return {
        "cx": (mx + 0.5) * scale, "cy": (my + 0.5) * scale,
        "area": cnt * s2,
        "bbox": (x0 * scale, y0 * scale, (x1 - x0 + 1) * scale, (y1 - y0 + 1) * scale),
        "rgb": (sr // cnt, sg // cnt, sb // cnt),
        "cov": cov,
        "mask_pts": pts,
        "mask_scale": scale,
    }


SPLIT_MAX_ERODE = 6        # 最多腐蚀几圈（小图像素）；两个相切的圆 1 圈就断开
SPLIT_MIN_CORE = 2         # 核至少几个像素
SPLIT_MIN_FRAC = 0.12      # 分出来的每块至少占整片的这么多（防止把影子、毛边当成一块）


def _components(cells, w, h):
    seen = set()
    out = []
    for s0 in cells:
        if s0 in seen:
            continue
        seen.add(s0)
        stack, comp = [s0], []
        while stack:
            i = stack.pop()
            comp.append(i)
            x = i % w
            for k in ((i - 1) if x > 0 else -1, (i + 1) if x < w - 1 else -1, i - w, i + w):
                if k in cells and k not in seen:
                    seen.add(k)
                    stack.append(k)
        out.append(comp)
    return out


def split_region(pix, w, h, min_area=1):
    """把一片前景（像素下标列表）分成几块：一圈圈腐蚀，直到断成 >= 2 个核，
    再从各个核同时往外长回原来的区域（离哪个核近就归哪块）。分不开返回 [pix]。

    相切的球、圆柱、错开摆的方块中间有「细腰」，几圈就断开；两个方块整面贴在一起没有细腰，
    分不开，交给推开策略。
    """
    region = set(pix)
    cur = region
    for _ in range(SPLIT_MAX_ERODE):
        nxt = set()
        for i in cur:
            x = i % w
            if x > 0 and x < w - 1 and (i - 1) in cur and (i + 1) in cur and (i - w) in cur and (i + w) in cur:
                nxt.add(i)
        cur = nxt
        if not cur:
            break
        cores = [c for c in _components(cur, w, h) if len(c) >= SPLIT_MIN_CORE]
        if len(cores) < 2:
            continue
        label = {}
        frontier = []
        for ci, c in enumerate(cores):
            for i in c:
                label[i] = ci
                frontier.append(i)
        while frontier:
            nf = []
            for i in frontier:
                x = i % w
                for k in ((i - 1) if x > 0 else -1, (i + 1) if x < w - 1 else -1, i - w, i + w):
                    if k in region and k not in label:
                        label[k] = label[i]
                        nf.append(k)
            frontier = nf
        parts = [[] for _ in cores]
        for i in pix:
            parts[label.get(i, 0)].append(i)
        need = max(min_area, SPLIT_MIN_FRAC * len(pix))
        if all(len(p) >= need for p in parts):
            return parts
        return [pix]
    return [pix]


def color_name(rgb):
    """Coarse colour label for display/logging (the trained model gives the real class)."""
    r, g, b = [v / 255.0 for v in rgb]
    mx, mn = max(r, g, b), min(r, g, b)
    if mx < 0.2:
        return "black"
    if mx - mn < 0.12:
        return "white" if mx > 0.75 else "gray"
    d = mx - mn
    if mx == r:
        hue = (60 * ((g - b) / d)) % 360
    elif mx == g:
        hue = 60 * ((b - r) / d) + 120
    else:
        hue = 60 * ((r - g) / d) + 240
    for limit, name in ((15, "red"), (40, "orange"), (70, "yellow"), (160, "green"),
                        (200, "cyan"), (255, "blue"), (290, "purple"), (340, "pink"), (360, "red")):
        if hue < limit:
            return name
    return "red"


def nearest_blob(blobs, x, y, radius):
    best, bd = None, radius * radius
    for b in blobs:
        d = (b["cx"] - x) ** 2 + (b["cy"] - y) ** 2
        if d <= bd:
            best, bd = b, d
    return best


# ---------------------------------------------------------------- YOLO11-seg model adapter
MODEL_CONF_TH = 0.45                 # NPU 量化分档在 0.341 / 0.500 / 0.659：设 0.45 稳吃 0.500 远端实块且挡住 0.341 背景误检
MODEL_IOU_TH = 0.7
TRAY_DETECT_MARGIN_MM = 28.0         # 允许贴边物块超出标定点外 28 mm，但过滤托盘外背景/投料口误检
SHAPE_SHORT = {
    "cylinder": "cyl", "cube": "cube", "cuboid": "cuboid",
    "tri_prism": "tri", "pent_prism": "pent", "hex_prism": "hex",
    "cone": "cone", "tetrahedron": "cone", "sphere": "sph",
}


def box_iou(a, b):
    ix = max(0.0, min(a["x"] + a["w"], b["x"] + b["w"]) - max(a["x"], b["x"]))
    iy = max(0.0, min(a["y"] + a["h"], b["y"] + b["h"]) - max(a["y"], b["y"]))
    inter = ix * iy
    union = a["w"] * a["h"] + b["w"] * b["h"] - inter
    return inter / union if union > 0 else 0.0


def agnostic_nms(dets, iou_th=MODEL_IOU_TH):
    """Cross-class NMS (MaixPy built-in NMS only deduplicates within the same class)."""
    keep = []
    for d in sorted(dets, key=lambda x: -x["score"]):
        if all(box_iou(d, k) <= iou_th for k in keep):
            keep.append(d)
    return keep


def merge_frame_detections(frame_dets_list, conf_th=MODEL_CONF_TH, iou_th=MODEL_IOU_TH,
                           match_iou=0.30, match_px=24.0, min_single_conf=0.48):
    """合并连续多帧（如 3 帧）的 YOLO 检测结果，消除单帧漏检闪烁并对类别投票：
    - 至少 2 帧检出（>= conf_th）的目标一定保留；仅 1 帧检出需置信度 >= min_single_conf；
    - 同一目标跨帧按各形状置信度总和投票，选总分最高的类别及其最清晰那一帧的框和掩膜。
    """
    frames = []
    for dets in (frame_dets_list or ()):
        cand = [d for d in (dets or ()) if d.get("score", 0.0) >= conf_th and d.get("w", 0) > 0 and d.get("h", 0) > 0]
        frames.append(agnostic_nms(cand, iou_th))
    if not frames:
        return []
    if len(frames) == 1:
        return frames[0]

    def _center(d):
        return (d["x"] + d["w"] * 0.5, d["y"] + d["h"] * 0.5)

    tracks = []
    for f_dets in frames:
        used_tracks = set()
        for d in f_dets:
            cx, cy = _center(d)
            best_ti, best_key = None, None
            for ti, tr in enumerate(tracks):
                if ti in used_tracks:
                    continue
                rep = tr["rep"]
                iou = box_iou(d, rep)
                rcx, rcy = _center(rep)
                dist = math.hypot(cx - rcx, cy - rcy)
                if iou >= match_iou or dist <= match_px:
                    key = (iou, -dist)
                    if best_key is None or key > best_key:
                        best_key = key
                        best_ti = ti
            if best_ti is not None:
                used_tracks.add(best_ti)
                tracks[best_ti]["items"].append(d)
                if d["score"] > tracks[best_ti]["rep"]["score"]:
                    tracks[best_ti]["rep"] = d
            else:
                tracks.append({"rep": d, "items": [d]})

    out = []
    for tr in tracks:
        items = tr["items"]
        if len(items) == 1 and items[0]["score"] < min_single_conf:
            continue
        by_cid = {}
        for d in items:
            cid = int(d["class_id"])
            by_cid[cid] = by_cid.get(cid, 0.0) + float(d["score"])
        win_cid = max(by_cid, key=lambda c: by_cid[c])
        best_det = max((d for d in items if int(d["class_id"]) == win_cid), key=lambda d: d["score"])
        out.append(best_det)
    return agnostic_nms(out, iou_th)


def trimmed_mask_rgb(pix, w, h, rgb_bytes):
    """Interior trimmed-median RGB (drops 1-px border, darkest 15%, brightest 10%)."""
    pset = set(pix)
    inner = [i for i in pix if (i % w) > 0 and (i % w) < w - 1
             and (i - 1) in pset and (i + 1) in pset and (i - w) in pset and (i + w) in pset]
    use = inner if len(inner) >= 6 else pix
    cols = []
    for i in use:
        j = 3 * i
        r, g, b = rgb_bytes[j], rgb_bytes[j + 1], rgb_bytes[j + 2]
        cols.append((r + g + b, r, g, b))
    cols.sort()
    n = len(cols)
    if n >= 10:
        lo = int(n * 0.15)
        hi = max(lo + 1, int(n * 0.90))
        cols = cols[lo:hi]
    m = len(cols)
    rs = sorted(c[1] for c in cols)
    gs = sorted(c[2] for c in cols)
    bs = sorted(c[3] for c in cols)
    return (rs[m // 2], gs[m // 2], bs[m // 2])


def blobs_from_detections(dets, labels, small_rgb, sw, sh, scale=4, conf_th=MODEL_CONF_TH,
                          iou_th=MODEL_IOU_TH, mask_out=None, shape_alias=None):
    """Convert YOLO11-seg detections into pick_place blob dicts + occupancy mask."""
    n = sw * sh
    if len(small_rgb) < n * 3:
        raise ValueError("frame bytes too short for %dx%d RGB" % (sw, sh))
    cand = [d for d in dets if d.get("score", 0.0) >= conf_th and d.get("w", 0) > 0 and d.get("h", 0) > 0]
    kept = agnostic_nms(cand, iou_th)
    fg = bytearray(n) if mask_out is not None else None
    blobs = []
    for d in kept:
        x, y, bw, bh = float(d["x"]), float(d["y"]), float(d["w"]), float(d["h"])
        sx0 = max(0, int(x // scale))
        sx1 = min(sw - 1, int((x + bw - 1e-6) // scale))
        sy0 = max(0, int(y // scale))
        sy1 = min(sh - 1, int((y + bh - 1e-6) // scale))
        mask = d.get("mask")
        mw, mh = int(d.get("mask_w") or 0), int(d.get("mask_h") or 0)
        pix = []
        if mask and mw > 0 and mh > 0:
            for sy in range(sy0, sy1 + 1):
                my = min(mh - 1, max(0, int(((sy + 0.5) * scale - y) * mh / bh)))
                row_off = my * mw
                for sx in range(sx0, sx1 + 1):
                    mx = min(mw - 1, max(0, int(((sx + 0.5) * scale - x) * mw / bw)))
                    if mask[row_off + mx] > 127:
                        pix.append(sy * sw + sx)
        if not pix:
            for sy in range(sy0, sy1 + 1):
                for sx in range(sx0, sx1 + 1):
                    pix.append(sy * sw + sx)
        if not pix:
            continue
        if fg is not None:
            for i in pix:
                fg[i] = 1
        b = _blob_from(pix, sw, scale, small_rgb)
        b["rgb"] = trimmed_mask_rgb(pix, sw, sh, small_rgb)
        b["bbox"] = (int(round(x)), int(round(y)), int(round(bw)), int(round(bh)))
        cid = int(d["class_id"])
        raw = labels[cid] if 0 <= cid < len(labels) else str(cid)
        b["raw_shape"] = raw
        b["shape_name"] = (shape_alias or {}).get(raw, raw)
        b["score"] = float(d["score"])
        b["from_model"] = True
        blobs.append(b)
    if mask_out is not None:
        mask_out.update(mask=fg, w=sw, h=sh, scale=scale)
    blobs.sort(key=lambda b: -b["area"])
    return blobs


# ---------------------------------------------------------------- lift & grip by block size (40 / 20 mm)
SIZE_CLASSES_MM = (20, 40)           # 校赛仅 20 mm（小）与 40 mm（大）两档
DEFAULT_SIZE_SPLIT_MM = 35.0         # 斜视下等效直径分界（mm）；可在 calib_web 调整
CONE_SIZE_SPLIT_MM = 27.0            # 圆锥上尖下宽、斜视面积明显小于正方体（实测 20mm 锥 15~22、40mm 锥 31~38 mm）
GRIP_FRACTION = 0.4                  # 指尖下到物块高度的 40%（球、圆锥都在下半部夹）
GRIP_MIN_MM = 3.0                    # 指尖离托盘至少 3 mm，不刮托盘
GRIP_MAX_MM = 16.0


def size_split_mm(calib, shape_name=None):
    base = float((calib or {}).get("size_split_mm") or DEFAULT_SIZE_SPLIT_MM)
    if shape_name == "cone":
        return min(base, CONE_SIZE_SPLIT_MM)
    return base


def footprint_mm(calib, blob):
    """检测框面积换算成托盘平面上的等效直径（mm）。斜视会把侧面也算进来，偏大。"""
    m = fit_matrix(calib)
    cx, cy = blob["cx"], blob["cy"]
    p0 = cm.project(m, (cx, cy))
    px = cm.project(m, (cx + 10.0, cy))
    py = cm.project(m, (cx, cy + 10.0))
    ax, ay = (px[0] - p0[0]) / 10.0, (px[1] - p0[1]) / 10.0
    bx, by = (py[0] - p0[0]) / 10.0, (py[1] - p0[1]) / 10.0
    area_mm2 = blob["area"] * abs(ax * by - ay * bx)
    return 2.0 * math.sqrt(area_mm2 / math.pi)


def size_class_mm(d_mm, split_mm=DEFAULT_SIZE_SPLIT_MM):
    """二档尺寸分类：只区分 40 mm（大块）与 20 mm（小块）。"""
    return 40 if float(d_mm) >= float(split_mm) else 20


def blob_size_mm(calib, blob):
    if blob is None or not ((calib or {}).get("fit") or {}).get("matrix"):
        return None, None
    d = float(blob["d_mm"]) if "d_mm" in blob else footprint_mm(calib, blob)
    return size_class_mm(d, size_split_mm(calib, blob.get("shape_name"))), d


def grip_height_mm(size_mm):
    return max(GRIP_MIN_MM, min(GRIP_MAX_MM, GRIP_FRACTION * size_mm))


TILT_CUBE_CLOSE_OFFSET_US = 0        # 2026-12-19：关闭 40 mm 斜放正方体闭合放宽，统一按常规 40 mm 闭合抓，避免闭合不足滑脱
LARGE_CONE_CLOSE_US = 1250           # 40 mm 直立大圆锥闭合脉宽（锥体腰部较细，限定在 1250 us）
CONE_LYING_SPAN_MM = 36.5            # 40 mm 侧躺圆锥沿两指跨度（实测直立 32.5~35.8、侧躺 36.8~38.3 mm）


def pick_grip_us(calib, blob=None, default_open=1900, default_close=1300, allow_tilt_relax=True):
    """按 40/20 mm 档位返回 (张开脉宽, 闭合脉宽, info)。未单独设 20 mm 时沿用 40 mm（或全局）设置。
    对 40 mm 直立大圆锥限定闭合脉宽为 1250 us；侧躺大圆锥（沿两指跨度接近 40 mm 底座）首次按常规 40 mm 闭合防堵转，
    若滑脱第 2 次自动收紧到 1250 us。对 40 mm 大斜角正方体首次抓取时自动放宽闭合，重试时退回常规紧度。
    """
    calib = calib or {}
    sz, d = blob_size_mm(calib, blob)
    use_sz = 40 if sz is None else sz
    by = calib.get("grip_by_size") or {}
    open40 = int((by.get("40") or {}).get("open") or calib.get("grip_open_us") or default_open)
    close40 = int((by.get("40") or {}).get("close") or calib.get("grip_close_us") or default_close)
    entry = by.get(str(use_sz)) or {}
    g_open = int(entry.get("open") or open40)
    g_close = int(entry.get("close") or close40)
    cone_close = False
    lying_cone = False
    tilted_relax = False
    if blob and blob.get("shape_name") == "cone" and use_sz == 40:
        span = blob.get("finger_span_mm")
        lying_cone = (span is not None and span >= CONE_LYING_SPAN_MM)
        if not (allow_tilt_relax and lying_cone):
            g_close = int(entry.get("cone_close") or LARGE_CONE_CLOSE_US)
            cone_close = True
    elif allow_tilt_relax and TILT_CUBE_CLOSE_OFFSET_US > 0 and blob and blob.get("tilted_cube") and use_sz == 40:
        span_us = g_open - g_close
        if abs(span_us) >= 120:
            sign = 1 if span_us > 0 else -1
            max_off = max(0, abs(span_us) - 80)
            off = min(TILT_CUBE_CLOSE_OFFSET_US, max_off)
            g_close = g_close + sign * off
            tilted_relax = off > 0
    return g_open, g_close, {"size_mm": sz, "used_size": use_sz,
                           "footprint_mm": None if d is None else round(d, 1),
                           "cone_close": cone_close,
                           "lying_cone": lying_cone,
                           "tilted_relax": tilted_relax}


def pick_lift_us(calib, blob=None):
    """抓取时升降下到的脉宽，返回 (us, info)。

    优先用 calib_web 里按 40/20 mm 保存的抓取高度；其次按 LIFT CAL 拟合高度反查；否则用固定 PICK 高度。
    """
    lift = calib.get("lift") or {}
    fixed = calib["lift_pick_us"]
    sz, d = blob_size_mm(calib, blob)
    if sz is not None:
        entry = (calib.get("grip_by_size") or {}).get(str(sz)) or {}
        if sz == 40 and blob and blob.get("shape_name") == "cone" and entry.get("cone_pick") is not None:
            return int(entry["cone_pick"]), {"mode": "cone_preset", "size_mm": sz, "footprint_mm": round(d, 1)}
        custom_pick = entry.get("pick")
        if custom_pick is not None:
            return int(custom_pick), {"mode": "size_preset", "size_mm": sz, "footprint_mm": round(d, 1)}
    if blob is None or not lift.get("ok") or not (calib.get("fit") or {}).get("matrix"):
        info = {"mode": "fixed"}
        if sz is not None:
            info.update({"size_mm": sz, "footprint_mm": round(d, 1)})
        return fixed, info
    target = grip_height_mm(sz)
    best = lm.us_for_height(lift, target, int(lift["us_safe_min"]), int(lift["us_safe_max"]))
    if best is None:
        return fixed, {"mode": "fixed", "size_mm": sz, "why": "no pulse reaches %.1f mm" % target}
    return int(best[0]), {"mode": "size", "footprint_mm": round(d, 1), "size_mm": sz,
                          "target_mm": round(target, 1), "tip_mm": round(best[1], 1)}


# ---------------------------------------------------------------- motion plan
def pick_plan(calib, target10, grip_open, grip_close, slot=None, pick_us=None):
    """Steps for one cycle: (kind, args...).

    kinds: lift us | grip us | move x10 y10 | turn slot | wait ms
    Always travels at the safe lift height; lowers only above the target.
    """
    safe = calib["lift_safe_us"]
    pick = calib["lift_pick_us"] if pick_us is None else pick_us
    steps = [("lift", safe), ("grip", grip_open), ("wait", 250),
             ("move", target10[0], target10[1]),
             ("lift", pick), ("wait", 100), ("grip", grip_close), ("wait", 200),
             ("lift", safe)]
    if slot is not None:
        steps.append(("turn", int(slot)))
    else:
        steps.append(("wait", 300))
    steps += [("move", calib["drop_x10"], calib["drop_y10"]), ("grip", grip_open),
              ("wait", 250), ("move", calib["park_x10"], calib["park_y10"])]
    return steps


def grasp_to_park_plan(calib, target10, grip_open, grip_close, pick_us=None):
    """前半程：抓起物块升到安全高度后，先夹着回到停靠点供相机核对实际抓走的是哪一块。"""
    safe = calib["lift_safe_us"]
    pick = calib["lift_pick_us"] if pick_us is None else pick_us
    return [
        ("lift", safe), ("grip", grip_open), ("wait", 250),
        ("move", target10[0], target10[1]),
        ("lift", pick), ("wait", 100), ("grip", grip_close), ("wait", 200),
        ("lift", safe),
        ("move", calib["park_x10"], calib["park_y10"]),
    ]


def release_at_drop_plan(calib, grip_open, slot=None):
    """后半程：确认手中物块类别后，再转盘到正确盒子并去投放孔松开、回停靠点。"""
    steps = []
    if slot is not None:
        steps.append(("turn", int(slot)))
    else:
        steps.append(("wait", 300))
    steps += [
        ("move", calib["drop_x10"], calib["drop_y10"]),
        ("grip", grip_open), ("wait", 250),
        ("move", calib["park_x10"], calib["park_y10"]),
    ]
    return steps


def put_back_plan(calib, target10, grip_open, pick_us=None):
    """误抓到满盒/不可分拣的邻块时：轻放回原位再回停靠点，避免污染其它盒子。"""
    safe = calib["lift_safe_us"]
    pick = calib["lift_pick_us"] if pick_us is None else pick_us
    return [
        ("lift", safe),
        ("move", target10[0], target10[1]),
        ("lift", pick), ("wait", 100), ("grip", grip_open), ("wait", 200),
        ("lift", safe),
        ("move", calib["park_x10"], calib["park_y10"]),
    ]


def _norm_color(c):
    c = str(c or "").strip().lower()
    return "white" if c == "gray" else c


def target_removed_from_tray(before, after, target_blob, radius_mm=45.0):
    """即使抓走目标后托盘总块数未减（露出被遮挡物块，或另一个远端物块闪烁重现），也能确认目标本身已离开托盘。

    规则：
    1) 按 (形状, 归一化颜色, 尺寸) 统计，目标同规格数量严格减少（灰/白归一化，且露出同色 20mm 小块不影响 40mm 计数）；
    2) 原目标位置 radius_mm 内不再有同规格物块；
    3) 防撞翻改判误计分：对 20mm 小块（总是）以及 40mm 大块且总数未增（N->N）时，
       要求「同色同尺寸（不限形状）」总数也严格减少——这样小蓝圆柱被抓走（蓝20: 1->0）能准确记账，
       而小蓝圆锥抓空撞翻改判成小蓝球（蓝20: 1->1）绝不会误判成功。
    """
    if not target_blob or not target_blob.get("shape_name") or not target_blob.get("color"):
        return False
    t_sz = target_blob.get("size_mm")
    t_col = _norm_color(target_blob["color"])
    cls = (target_blob["shape_name"], t_col, t_sz)
    before_list = list(before or ())
    after_list = list(after or ())

    def _key(b):
        return (b.get("shape_name"), _norm_color(b.get("color")), b.get("size_mm"))

    n_before = sum(1 for b in before_list if _key(b) == cls)
    n_after = sum(1 for b in after_list if _key(b) == cls)
    if n_before == 0 or n_after >= n_before:
        return False
    if t_sz == 20 or len(after_list) == len(before_list):
        col_before = sum(1 for b in before_list if _norm_color(b.get("color")) == t_col and b.get("size_mm") == t_sz)
        col_after = sum(1 for b in after_list if _norm_color(b.get("color")) == t_col and b.get("size_mm") == t_sz)
        if col_after >= col_before:
            return False
    tm = target_blob.get("mm") or (
        (target_blob["m10"][0] / 10.0, target_blob["m10"][1] / 10.0) if target_blob.get("m10") else None
    )
    if tm is None:
        return True
    for a in after_list:
        if _key(a) != cls:
            continue
        am = a.get("mm") or ((a["m10"][0] / 10.0, a["m10"][1] / 10.0) if a.get("m10") else None)
        if am is not None and math.hypot(am[0] - tm[0], am[1] - tm[1]) <= radius_mm:
            return False
    return True


def target_still_in_place(before, after, target_blob, stay_radius_mm=18.0):
    """目标物块抓完后依然留在原位（同 pick_id 仍在，或同色同尺寸物块仍在 18mm 原位），
    此时即使同色另一块或其它颜色物块闪烁漏检导致数量变少，也必属抓空、绝不能误计分。
    """
    if not target_blob or not target_blob.get("color"):
        return False
    t_sz = target_blob.get("size_mm")
    t_col = _norm_color(target_blob["color"])
    after_list = list(after or ())

    def _same_col_sz(b):
        return _norm_color(b.get("color")) == t_col and b.get("size_mm") == t_sz

    t_pid = target_blob.get("pick_id")
    if t_pid is not None and any(a.get("pick_id") == t_pid and _same_col_sz(a) for a in after_list):
        return True
    tm = target_blob.get("mm") or (
        (target_blob["m10"][0] / 10.0, target_blob["m10"][1] / 10.0) if target_blob.get("m10") else None
    )
    if tm is None:
        return False
    for a in after_list:
        if not _same_col_sz(a):
            continue
        am = a.get("mm") or ((a["m10"][0] / 10.0, a["m10"][1] / 10.0) if a.get("m10") else None)
        if am is not None and math.hypot(am[0] - tm[0], am[1] - tm[1]) <= stay_radius_mm:
            return True
    return False


def pick_succeeded(before, after, target_blob, radius_mm=45.0, stay_radius_mm=18.0):
    """综合判定本次抓取是否成功（AI 模式以「同颜色物块数量减少」为核心，摆脱无关颜色闪烁与形状改判干扰）：
    1) 无颜色信息（纯背景差分兜底）-> 按全盘总数减少判定；
    2) 目标物块仍留在原位（18mm 内或同 pick_id 仍在）-> 必然抓空；
    3) 盘上同颜色（灰/白归为一类）物块总数减少 -> 成功；
    4) 抓 40mm 大块时：若 40mm 同颜色数量减少（如露出被挡住的同色 20mm 小块），
       或总块数增多且原 40mm 同规格物块已清空（如同时露出同色 20mm 与 40mm 其它形状）-> 成功；
    5) 其余情况 -> 失败。
    """
    before_list = list(before or ())
    after_list = list(after or ())
    if not target_blob or not target_blob.get("color"):
        return len(after_list) < len(before_list)
    if target_still_in_place(before_list, after_list, target_blob, stay_radius_mm=stay_radius_mm):
        return False
    t_col = _norm_color(target_blob["color"])
    t_sz = target_blob.get("size_mm")
    col_before = sum(1 for b in before_list if _norm_color(b.get("color")) == t_col)
    col_after = sum(1 for b in after_list if _norm_color(b.get("color")) == t_col)
    if col_before > 0 and col_after < col_before:
        return True
    if t_sz == 40:
        c40_before = sum(1 for b in before_list if _norm_color(b.get("color")) == t_col and b.get("size_mm") == 40)
        c40_after = sum(1 for b in after_list if _norm_color(b.get("color")) == t_col and b.get("size_mm") == 40)
        if c40_before > 0 and c40_after < c40_before:
            return True
        if len(after_list) > len(before_list) and target_removed_from_tray(
            before_list, after_list, target_blob, radius_mm=radius_mm
        ):
            return True
    return False


def identify_removed_blob(before, after, intended_blob=None):
    """对比抓前 before 与夹起回停靠点后的 after，找出实际从托盘消失（被抓在手里）的物块。
    若数量未减少返回 None；若原目标仍在盘上而旁边的邻块消失，返回实际被抓走的邻块。
    """
    if not before or len(after) >= len(before):
        return None
    used_b, used_a = set(), set()

    # 1) 先按已跟踪的 pick_id 精确配对（留在盘上的原块）
    after_by_id = {a.get("pick_id"): j for j, a in enumerate(after) if a.get("pick_id") is not None}
    for i, b in enumerate(before):
        pid = b.get("pick_id")
        if pid is not None and pid in after_by_id:
            used_b.add(i)
            used_a.add(after_by_id[pid])

    def _dist_mm(b, a):
        bm = b.get("mm") or (b["m10"][0] / 10.0, b["m10"][1] / 10.0)
        am = a.get("mm") or (a["m10"][0] / 10.0, a["m10"][1] / 10.0)
        return math.hypot(bm[0] - am[0], bm[1] - am[1])

    def _cls_pair(x):
        return (x.get("shape_name"), x.get("color"))

    # 2) 未配对的同形状+同颜色按最近距离配对（兼容被碰挪动 <= 60 mm 的邻块）
    same_pairs = []
    for i, b in enumerate(before):
        if i in used_b:
            continue
        cb = _cls_pair(b)
        if not cb[0] and not cb[1]:
            continue
        for j, a in enumerate(after):
            if j in used_a or _cls_pair(a) != cb:
                continue
            d = _dist_mm(b, a)
            if d <= 60.0:
                same_pairs.append((d, i, j))
    for _, i, j in sorted(same_pairs):
        if i not in used_b and j not in used_a:
            used_b.add(i)
            used_a.add(j)

    # 3) 兜底：无类别或轻微变色但位置几乎没动（<= 30 mm）
    near_pairs = []
    for i, b in enumerate(before):
        if i in used_b:
            continue
        for j, a in enumerate(after):
            if j in used_a:
                continue
            d = _dist_mm(b, a)
            if d <= 30.0:
                near_pairs.append((d, i, j))
    for _, i, j in sorted(near_pairs):
        if i not in used_b and j not in used_a:
            used_b.add(i)
            used_a.add(j)

    missing = [before[i] for i in range(len(before)) if i not in used_b]
    if not missing:
        return intended_blob
    if intended_blob is not None:
        if any(b is intended_blob or (b.get("pick_id") is not None and b.get("pick_id") == intended_blob.get("pick_id"))
               for b in missing):
            return intended_blob
        # 原目标还在盘上：从消失的邻块里选离原目标最近的那个
        return min(missing, key=lambda b: _dist_mm(b, intended_blob))
    return missing[0]


# ---------------------------------------------------------------- 画面静止 / 选块（2026-12-06）
SETTLE_THR = 45            # 两帧任一通道差超过它算「变了」（与背景差分同一阈值）
SETTLE_FRAC = 0.003        # 变化像素占比低于它算静止（小图 160x120 约 58 个像素，容忍极轻微抖动）
SETTLE_RELAX_FRAC = 0.006  # 久等仍微晃时放宽后的静止阈值（约 115 个像素）
MOVING_MIN_PX = 8          # 物块周围小图像素至少这么多处变化才算在晃（排除零星噪点）
MOVING_MIN_FRAC = 0.025    # 变化像素占扩边检测框的比例阈值
MOVING_PAD_SMALL = 3       # 检测框四周各外扩 3 个小图像素（约 4~5 mm），覆盖摇晃边缘
# 夹爪几何（docs/夹爪平行连杆改造说明.md：两指连线平行于天车 X 轴；开口、指厚待卡尺实测）
FINGER_AXIS = "x"          # machine_calib.json 里 finger_axis 可改成 "y"
FINGER_OPEN_MM = 55.0      # GRIP_OPEN(1900 us) 时两指内侧间距
PRIORITIZE_LARGE_FIRST = True  # 密布托盘拆堆策略：先抓 40mm 高块腾出大空位，再抓 20mm 小块
FINGER_T_MM = 6.0          # 指厚（开合方向）
FINGER_W_MM = 16.0         # 指宽（垂直开合方向）
FINGER_MARGIN_MM = 3.0
CLUSTER_MM = 75.0          # 等效直径超过它多半是几块挨在一起被当成一块（单个 40 mm 块含侧面、影子约 55~67）
CLUSTER_RATIO = 1.7        # 长轴/短轴超过它也当成几块并排（长方体侧放也会这样，推一次不散就当一块）
MISS_SKIP_MM = 15.0        # 这一轮 AUTO 里夹失败过的位置附近不再硬夹
# 推开（12-06：比赛时不能用手分开，挨在一起的块用合拢的夹爪在低处推开一小段）
PUSHER_R_MM = 10.0         # 合拢夹爪当推头，按半径 10 mm 的圆算
PUSH_MM = 30.0             # 把物块推开的距离（推头碰到物块后再走这么远）
PUSH_STEP_MM = 6.0         # 分几小段走，慢一点，球、圆柱不容易被弹飞
PUSH_TIP_MM = 4.0          # 推的时候指尖离托盘高度
PUSH_GAP_MM = 3.0          # 推头落下的位置离最近物块至少空这么多
TRAY_MARGIN_MM = 5.0       # 推完物块中心不出标定点围成的范围外这么多；推头落点也一样
PUSH_MAX = 6               # 一轮 AUTO 最多推几次
PUSH_REPEAT_MM = 15.0      # 同一处最多推 2 次
RIGID_TOL = 0.2            # 推过之后面积、长宽比变化都在 20% 内 -> 是一整块（如侧放的长方体）


def change_fraction(a, b, thr=SETTLE_THR):
    """两张同尺寸 RGB888 小图里变化像素的占比。"""
    n = len(a) // 3
    if n == 0 or len(b) != len(a):
        return 1.0
    changed = 0
    for i in range(0, 3 * n, 3):
        if abs(a[i] - b[i]) > thr or abs(a[i + 1] - b[i + 1]) > thr or abs(a[i + 2] - b[i + 2]) > thr:
            changed += 1
    return changed / float(n)


def motion_mask(frames, w, h, thr=SETTLE_THR):
    """把多帧连续小图（RGB888）的帧间变化累加到一张 w*h 的 0/1 掩膜里。"""
    n = w * h
    mask = bytearray(n)
    if len(frames) < 2:
        return mask
    for k in range(len(frames) - 1):
        a, b = frames[k], frames[k + 1]
        if len(a) < 3 * n or len(b) < 3 * n:
            continue
        for i in range(n):
            if mask[i]:
                continue
            j = 3 * i
            if abs(a[j] - b[j]) > thr or abs(a[j + 1] - b[j + 1]) > thr or abs(a[j + 2] - b[j + 2]) > thr:
                mask[i] = 1
    return mask


def annotate_moving(blobs, mmask, w, h, scale=4, pad=MOVING_PAD_SMALL):
    """根据帧间变化掩膜给每个检测框标上 moving（True/False）与 motion_frac。"""
    if not mmask or len(mmask) < w * h:
        for b in blobs:
            b["moving"] = False
            b["motion_frac"] = 0.0
        return blobs
    for b in blobs:
        bx, by, bw, bh = b.get("bbox") or (b["cx"] - 16, b["cy"] - 16, 32, 32)
        x0 = max(0, int(bx // scale) - pad)
        y0 = max(0, int(by // scale) - pad)
        x1 = min(w - 1, int((bx + bw - 1e-6) // scale) + pad)
        y1 = min(h - 1, int((by + bh - 1e-6) // scale) + pad)
        total = max(1, (x1 - x0 + 1) * (y1 - y0 + 1))
        moved = 0
        for yy in range(y0, y1 + 1):
            row = yy * w
            for xx in range(x0, x1 + 1):
                if mmask[row + xx]:
                    moved += 1
        frac = moved / float(total)
        b["motion_frac"] = round(frac, 3)
        b["moving"] = (moved >= MOVING_MIN_PX and frac >= MOVING_MIN_FRAC)
    return blobs


def _jac(calib, cx, cy, size_mm=None):
    """像素 -> 托盘平面 mm 的局部线性化：返回 (中心 mm, 2x2 矩阵 mm/px)。"""
    m = fit_matrix(calib, size_mm=size_mm)
    p0 = cm.project(m, (cx, cy))
    px = cm.project(m, (cx + 10.0, cy))
    py = cm.project(m, (cx, cy + 10.0))
    return p0, ((px[0] - p0[0]) / 10.0, (py[0] - p0[0]) / 10.0,
                (px[1] - p0[1]) / 10.0, (py[1] - p0[1]) / 10.0)


def shape_mm(calib, b):
    """托盘平面上的形状：中心、长轴方向（单位向量）、长/短轴标准差（mm）。"""
    p0, (a, bb, c, d) = _jac(calib, b["cx"], b["cy"], size_mm=b.get("size_mm"))
    sxx, syy, sxy = b.get("cov") or (b["area"] / 12.0, b["area"] / 12.0, 0.0)
    # C' = J C J^T
    m00 = a * a * sxx + 2 * a * bb * sxy + bb * bb * syy
    m11 = c * c * sxx + 2 * c * d * sxy + d * d * syy
    m01 = a * c * sxx + (a * d + bb * c) * sxy + bb * d * syy
    tr, det = m00 + m11, m00 * m11 - m01 * m01
    disc = math.sqrt(max(0.0, tr * tr / 4 - det))
    l1, l2 = tr / 2 + disc, max(1e-6, tr / 2 - disc)
    ang = 0.5 * math.atan2(2 * m01, m00 - m11)
    return {"c": (p0[0], p0[1]), "u": (math.cos(ang), math.sin(ang)),
            "s1": math.sqrt(max(l1, 1e-6)), "s2": math.sqrt(l2), "cov": (m00, m11, m01)}


def finger_axis(calib):
    return (0.0, 1.0) if str(calib.get("finger_axis", FINGER_AXIS)).lower() == "y" else (1.0, 0.0)


def _circle_hits_fingers(c, r_in, axis, q, rq):
    """夹爪两指下落并合拢扫过的两个矩形，是否碰到圆心 q、半径 rq 的物块。"""
    dx, dy = q[0] - c[0], q[1] - c[1]
    u = abs(dx * axis[0] + dy * axis[1])
    v = abs(-dx * axis[1] + dy * axis[0])
    lo = r_in
    hi = FINGER_OPEN_MM / 2 + FINGER_T_MM + FINGER_MARGIN_MM
    hw = FINGER_W_MM / 2 + FINGER_MARGIN_MM
    du = max(lo - u, 0.0, u - hi)
    dv = max(v - hw, 0.0)
    return math.hypot(du, dv) < rq


# 40 mm 正方体大斜角（夹对角）检测：只对明显偏对角的块放宽闭合，小斜角仍用常规脉宽以便夹爪自然摆正
CUBE_TILT_SPAN_MM = 49.0
CUBE_TILT_RATIO = 1.15
CUBE_TILT_WIDE_MM = 53.0


def finger_span_mm(calib, b, axis=None):
    """根据掩膜像素沿两指开合方向投影出的实际物理跨度（mm）；无掩膜时退回 width_mm。"""
    pts = b.get("mask_pts")
    if not pts or not ((calib or {}).get("fit") or {}).get("matrix"):
        return b.get("width_mm")
    axis = finger_axis(calib) if axis is None else axis
    scale = float(b.get("mask_scale") or 4)
    cx, cy = b["cx"], b["cy"]
    _, (a, bb, c, d) = _jac(calib, cx, cy, size_mm=b.get("size_mm"))
    ax_x = axis[0] * a + axis[1] * c
    ax_y = axis[0] * bb + axis[1] * d
    us = [ax_x * ((x + 0.5) * scale - cx) + ax_y * ((y + 0.5) * scale - cy) for x, y in pts]
    us.sort()
    k = min(2, len(us) // 25)
    px_step = math.hypot(ax_x, ax_y) * scale
    return (us[-1 - k] - us[k]) + px_step


def is_tilted_cube(b):
    """判断 40 mm 正方体是否处于斜放状态（容易夹到对角导致舵机堵转）。"""
    if not b or b.get("cluster"):
        return False
    if b.get("shape_name") != "cube" or b.get("size_mm") != 40:
        return False
    span = b.get("finger_span_mm")
    w = b.get("width_mm") or 0.0
    if span is None or w <= 1e-3:
        return False
    ratio = span / w
    return (span >= CUBE_TILT_SPAN_MM and ratio >= CUBE_TILT_RATIO) or span >= CUBE_TILT_WIDE_MM


def annotate_clearance(calib, blobs, rigid=()):
    """给每个检测框标上 d_mm（等效直径）、shape、cluster（几块连成一片没分开）、
    blocked（夹爪两指方向上有别的块）、isolated（可以直接抓）。

    ``rigid``：推过一次仍是同一形状的位置（mm），那里的长条当成一整块。
    """
    axis = finger_axis(calib)
    for b in blobs:
        b["d_mm"] = footprint_mm(calib, b)
        b["size_mm"] = size_class_mm(b["d_mm"], size_split_mm(calib, b.get("shape_name")))
        b["shape"] = shape_mm(calib, b)
        b["mm"] = b["shape"]["c"]
        sh = b["shape"]
        ratio = sh["s1"] / sh["s2"]
        is_rigid = any(math.hypot(sh["c"][0] - x, sh["c"][1] - y) < 30.0 for x, y in rigid)
        b["cluster"] = False if b.get("from_model") else (
            b["d_mm"] > CLUSTER_MM or (ratio > CLUSTER_RATIO and not is_rigid)
        )
    for b in blobs:
        sh = b["shape"]
        # 沿两指方向的宽度（均匀长方形宽 = sqrt(12) * 标准差）
        cxx, cyy, cxy = sh["cov"]
        var_a = axis[0] * axis[0] * cxx + 2 * axis[0] * axis[1] * cxy + axis[1] * axis[1] * cyy
        b["width_mm"] = math.sqrt(12.0 * max(var_a, 0.0))
        span = finger_span_mm(calib, b, axis=axis)
        b["finger_span_mm"] = span
        b["span_ratio"] = (span / b["width_mm"]) if (span is not None and b["width_mm"] > 1e-3) else 1.0
        b["tilted_cube"] = is_tilted_cube(b)
        r_in = min(b["d_mm"] / 2.0, FINGER_OPEN_MM / 2.0 - 5.0)
        b["blocked_by"] = [j for j, o in enumerate(blobs)
                           if o is not b and _circle_hits_fingers(sh["c"], r_in, axis, o["mm"], o["d_mm"] / 2.0)]
        # 40mm 大块抓高在 20mm 小块头顶上方，抓 40mm 大块时忽略旁边单个 20mm 矮块的阻挡
        b["high_blocked"] = [
            j for j in b["blocked_by"]
            if not (not b["cluster"] and not blobs[j]["cluster"]
                    and b.get("size_mm") == 40 and blobs[j].get("size_mm") == 20)
        ]
        gap = float("inf")
        for o in blobs:
            if o is not b:
                gap = min(gap, math.hypot(sh["c"][0] - o["mm"][0], sh["c"][1] - o["mm"][1])
                          - b["d_mm"] / 2.0 - o["d_mm"] / 2.0)
        b["clear_mm"] = gap
        b["isolated"] = not b["cluster"] and not b["blocked_by"]
    return blobs


LIMIT_CLAMP_MM = 18.0      # 目标超出天车限位不到这么多：贴着限位抓（Y=-56 可覆盖到 -74 mm、Y=90 到 108 mm）；再多就跳过
MIN_PICK_MM = 9.0          # 小于它当背景噪点/影子（最小 25% 档为 10 mm）
EDGE_NOISE_PX = 4          # 贴着画面最外圈的细小反光/边缘杂点
EDGE_NOISE_MM = 16.0
SINGLE_LEN_MAX_MM = 80.0   # 单个 40 mm 高物块斜视拉长约 55~70 mm；超过多为两块以上连片
CLUSTER_END_INSET_MM = 20.0  # 真连成一片时从外侧一端往里缩半个方块去抓，避免骑在中间缝上


def is_noise_blob(b, cam_w=640, cam_h=480):
    d = b.get("d_mm", 0.0)
    if d < MIN_PICK_MM:
        return True
    bbox = b.get("bbox")
    if bbox is not None and cam_w and cam_h:
        bx, by, bw, bh = bbox
        if (bx <= EDGE_NOISE_PX or bx + bw >= cam_w - EDGE_NOISE_PX
                or by <= EDGE_NOISE_PX or by + bh >= cam_h - EDGE_NOISE_PX) and d < EDGE_NOISE_MM:
            return True
    return False


def clamp_to_limits(lim, x10, y10):
    """在限位内返回 (x10, y10)；X 与 Y 各自超出不到 LIMIT_CLAMP_MM 就贴到限位上（兼顾四角）；再远返回 None。"""
    xlo, xhi, ylo, yhi = lim or DEFAULT_LIMITS
    cx, cy = min(max(x10, xlo), xhi), min(max(y10, ylo), yhi)
    if abs(cx - x10) > LIMIT_CLAMP_MM * 10 or abs(cy - y10) > LIMIT_CLAMP_MM * 10:
        return None
    return cx, cy


def choose_pick(calib, blobs, missed=(), rigid=(), lim=None, accept=None):
    """挑下一个要抓的块：非连片、可达且满足分盒条件；
    密布拆堆策略：先抓 40mm 大块（高块在 20mm 矮块上方可直接抓走腾大空位），再抓 20mm 小块；
    同档内优先抓无同高/更高阻挡的块，再按离投放孔由近到远排序。
    没记录投放孔时按同规则并用面积打破平局。夹失败过的位置附近跳过。返回 (blob 或 None, 被跳过的块数)。"""
    annotate_clearance(calib, blobs, rigid)
    cam_w, cam_h = (calib.get("camera") or (640, 480))[:2]
    ok, skipped = [], 0
    for b in blobs:
        if is_noise_blob(b, cam_w, cam_h):
            b["reachable"] = False
            skipped += 1
            continue
        m = b.get("m10") or pixel_to_machine10(calib, b["cx"], b["cy"], size_mm=b.get("size_mm"))
        near_miss = any(math.hypot(m[0] - x, m[1] - y) / 10.0 < MISS_SKIP_MM for x, y in missed)
        reach = clamp_to_limits(lim, m[0], m[1]) if lim is not None else m
        b["reachable"] = reach is not None
        if (not b["cluster"]) and not near_miss and reach is not None and (accept is None or accept(b)):
            ok.append(b)
        else:
            skipped += 1
    if calib.get("drop_x10") is not None and calib.get("drop_y10") is not None:
        dx, dy = calib["drop_x10"] / 10.0, calib["drop_y10"] / 10.0
        ok.sort(key=lambda b: (
            0 if (PRIORITIZE_LARGE_FIRST and b.get("size_mm") == 40) else 1,
            0 if not b.get("high_blocked") else 1,
            len(b.get("high_blocked") or ()),
            math.hypot(b["mm"][0] - dx, b["mm"][1] - dy),
            -b["area"],
        ))
    else:
        ok.sort(key=lambda b: (
            0 if (PRIORITIZE_LARGE_FIRST and b.get("size_mm") == 40) else 1,
            0 if not b.get("high_blocked") else 1,
            len(b.get("high_blocked") or ()),
            -b["area"],
        ))
    return (ok[0] if ok else None), skipped


def choose_fallback_pick(calib, blobs, missed=(), rigid=(), lim=None, accept=None):
    """没有完全孤立可抓的块时分级兜底：
    0) 斜视被拉长但仍属于单块的物体（比如圆柱、长方体）；
    1) 挨在一起但已拆开、阻挡最少/周围最空的块；
    2) 真连成一片的大块：从外侧一端往里缩 20 mm 去抓，抓空可换另一端。
    过滤背景小噪点与贴边杂影。返回 (blob, px, py, reason) 或 (None, None, None, None)。"""
    annotate_clearance(calib, blobs, rigid)
    cam_w, cam_h = (calib.get("camera") or (640, 480))[:2]
    drop_mm = None
    if calib.get("drop_x10") is not None and calib.get("drop_y10") is not None:
        drop_mm = (calib["drop_x10"] / 10.0, calib["drop_y10"] / 10.0)
    invs = {}

    def inv_for(b):
        sz = 20 if str(b.get("size_mm")) == "20" else 40
        if sz not in invs:
            invs[sz] = cm._inv(tuple(fit_matrix(calib, size_mm=sz)))
        return invs[sz]

    def accept_xy(xy):
        m10 = (int(round(xy[0] * 10)), int(round(xy[1] * 10)))
        reach = clamp_to_limits(lim, m10[0], m10[1]) if lim is not None else m10
        if reach is None:
            return None
        if any(math.hypot(reach[0] - mx, reach[1] - my) / 10.0 < MISS_SKIP_MM for mx, my in missed):
            return None
        return reach

    def dist_drop(xy):
        return math.hypot(xy[0] - drop_mm[0], xy[1] - drop_mm[1]) if drop_mm is not None else 0.0

    cands = []
    for b in blobs:
        if is_noise_blob(b, cam_w, cam_h) or (accept is not None and not accept(b)):
            continue
        sh = b["shape"]
        c = sh["c"]
        long_mm = math.sqrt(12.0) * sh["s1"]
        if b["cluster"] and not b["blocked_by"] and b["d_mm"] <= CLUSTER_MM and long_mm <= SINGLE_LEN_MAX_MM:
            if accept_xy(c) is not None:
                cands.append(((0, dist_drop(c), -b["area"]), (b, b["cx"], b["cy"], "elongated")))
            continue
        if not b["cluster"]:
            if accept_xy(c) is not None:
                cands.append(((1, len(b["blocked_by"]), -b["clear_mm"], dist_drop(c)),
                              (b, b["cx"], b["cy"], "crowded")))
            continue
        half_len = math.sqrt(3.0) * sh["s1"]
        u = sh["u"]
        is_multi = b["d_mm"] > CLUSTER_MM or long_mm > SINGLE_LEN_MAX_MM
        added_end = False
        if is_multi and half_len > CLUSTER_END_INSET_MM + 5.0:
            off = half_len - CLUSTER_END_INSET_MM
            for sgn in (1.0, -1.0):
                end_xy = (c[0] + sgn * u[0] * off, c[1] + sgn * u[1] * off)
                if accept_xy(end_xy) is not None:
                    epx, epy = cm.project(inv_for(b), end_xy)
                    cands.append(((2, len(b["blocked_by"]), dist_drop(end_xy), -b["area"]),
                                  (b, epx, epy, "cluster_end")))
                    added_end = True
        if not added_end:
            if accept_xy(c) is not None:
                cands.append(((3, len(b["blocked_by"]), dist_drop(c), -b["area"]),
                              (b, b["cx"], b["cy"], "cluster_center")))

    if not cands:
        return (None, None, None, None)
    # Keep existing reachability/noise/class checks; among fallback candidates,
    # calibrated distance to the drop opening is the first priority.
    if drop_mm is not None:
        def rank(item):
            b, px, py, _ = item[1]
            xy10 = pixel_to_machine10(calib, px, py, size_mm=b.get("size_mm"))
            return (dist_drop((xy10[0] / 10.0, xy10[1] / 10.0)), item[0])
        return min(cands, key=rank)[1]
    return min(cands, key=lambda item: item[0])[1]


def tray_box(calib):
    """标定时物块中心到过的范围（mm），推的时候不出这个框；没有标定点返回 None。"""
    pts = [(p["machine_x10"] / 10.0, p["machine_y10"] / 10.0) for p in calib.get("points") or []
           if p.get("machine_x10") is not None]
    if len(pts) < 3:
        return None
    xs, ys = [p[0] for p in pts], [p[1] for p in pts]
    return (min(xs), max(xs), min(ys), max(ys))


def _in_box(box, p, margin):
    return box[0] - margin <= p[0] <= box[1] + margin and box[2] - margin <= p[1] <= box[3] + margin


def filter_blobs_in_tray(calib, blobs, margin_mm=TRAY_DETECT_MARGIN_MM):
    """过滤掉明显在托盘物理范围外的 AI 误检（如边框变矮后露出的深色背景/阴影/投料口边缘）。
    同时覆盖 40mm/20mm 标定点与 user_limits 的可达外缘（含 LIMIT_CLAMP_MM），
    防止贴在 Y 最大/X 最大边沿、实际夹爪够得到的物块被误删。
    """
    if not calib or not blobs:
        return list(blobs)
    box = tray_box(calib)
    if box is None:
        return list(blobs)
    xlo, xhi, ylo, yhi = box[0] - margin_mm, box[1] + margin_mm, box[2] - margin_mm, box[3] + margin_mm
    pts20 = [(p["machine_x10"] / 10.0, p["machine_y10"] / 10.0) for p in calib.get("points_20") or []
             if p.get("machine_x10") is not None]
    if pts20:
        xlo = min(xlo, min(p[0] for p in pts20) - margin_mm)
        xhi = max(xhi, max(p[0] for p in pts20) + margin_mm)
        ylo = min(ylo, min(p[1] for p in pts20) - margin_mm)
        yhi = max(yhi, max(p[1] for p in pts20) + margin_mm)
    lim = limits_for(calib)
    if lim is not None:
        # X 最小侧保留标定框过滤（避免把 x=0 投料口放进来），其余三边放宽到天车限位 + 贴边宽容
        xhi = max(xhi, lim[1] / 10.0 + LIMIT_CLAMP_MM)
        ylo = min(ylo, lim[2] / 10.0 - LIMIT_CLAMP_MM)
        yhi = max(yhi, lim[3] / 10.0 + LIMIT_CLAMP_MM)
    m = fit_matrix(calib)
    kept = []
    for b in blobs:
        p = b.get("mm")
        if p is None:
            p = cm.project(m, (b["cx"], b["cy"]))
        if xlo <= p[0] <= xhi and ylo <= p[1] <= yhi:
            kept.append(b)
    return kept


class Occupancy:
    """托盘平面上某处有没有东西：查背景差分的前景图（比用圆近似各块准，碎块、长条都对）。"""

    def __init__(self, calib, mask_info):
        self.inv = cm._inv(tuple(fit_matrix(calib)))
        self.mask = mask_info["mask"]
        self.w, self.h, self.scale = mask_info["w"], mask_info["h"], mask_info["scale"]

    def hit(self, x, y):
        px, py = cm.project(self.inv, (x, y))
        i, j = int(px / self.scale), int(py / self.scale)
        if not (0 <= i < self.w and 0 <= j < self.h):
            return False
        return self.mask[j * self.w + i] != 0

    def free(self, c, r, step=2.0):
        k = int(r / step)
        for a in range(-k, k + 1):
            for b in range(-k, k + 1):
                if (a * a + b * b) * step * step <= r * r and self.hit(c[0] + a * step, c[1] + b * step):
                    return False
        return True

    def edge(self, p, d, limit=90.0):
        """从 p 沿方向 d 走，到第一次离开前景的距离（mm）。"""
        t = 0.0
        while t < limit and self.hit(p[0] + d[0] * t, p[1] + d[1] * t):
            t += 1.0
        return t


def _seg_dist(q, a, b):
    """点 q 到线段 ab 的距离。"""
    dx, dy = b[0] - a[0], b[1] - a[1]
    L2 = dx * dx + dy * dy
    t = 0.0 if L2 == 0 else max(0.0, min(1.0, ((q[0] - a[0]) * dx + (q[1] - a[1]) * dy) / L2))
    return math.hypot(q[0] - a[0] - t * dx, q[1] - a[1] - t * dy)


PUSH_DIRS = 8              # 每处试 8 个方向（每 45 度）


def plan_push(calib, blobs, occ, pushed=(), lim=None):
    """没有能直接抓的块时，挑一处推开。返回 dict(start, end, contact, n, target, score) 或 None（mm）。

    对每个抓不了的块（连成一片的取两端和中间三处，其余取中心）试 8 个方向：
    推头落点 = 从接触点逆着推的方向走出前景、再让开推头半径和空隙，前景图上这一圈必须是空的；
    推头碰到物块后再走 PUSH_MM。落点和终点都在天车限位内、推完不出托盘范围（标定点围成的框），
    推过去不顶到别的块上；挑推完周围空地最多的。同一处最多推 2 次。都不行返回 None（跳过）。
    """
    box = tray_box(calib)
    if box is None or occ is None:
        return None
    if blobs and "shape" not in blobs[0]:
        annotate_clearance(calib, blobs)
    axis = finger_axis(calib)
    best = None
    for ti, t in enumerate(blobs):
        if t["isolated"]:
            continue
        sh = t["shape"]
        c = sh["c"]
        contacts = [c]
        if t["cluster"]:
            u = sh["u"]
            step = max(0.0, math.sqrt(3.0) * sh["s1"] - 15.0)
            contacts += [(c[0] + k * u[0] * step, c[1] + k * u[1] * step) for k in (1, -1)]
        for p in contacts:
            if sum(1 for q in pushed if math.hypot(p[0] - q[0], p[1] - q[1]) < PUSH_REPEAT_MM) >= 2:
                continue
            for di in range(PUSH_DIRS):
                ang = 2 * math.pi * di / PUSH_DIRS
                n = (math.cos(ang), math.sin(ang))
                r_e = occ.edge(p, (-n[0], -n[1]))
                back = r_e + PUSHER_R_MM + PUSH_GAP_MM
                s = (p[0] - n[0] * back, p[1] - n[1] * back)
                e = (p[0] + n[0] * (PUSH_MM - r_e - PUSHER_R_MM), p[1] + n[1] * (PUSH_MM - r_e - PUSHER_R_MM))
                moved = (p[0] + n[0] * PUSH_MM, p[1] + n[1] * PUSH_MM)
                if not _in_box(box, s, TRAY_MARGIN_MM) or not _in_box(box, moved, TRAY_MARGIN_MM):
                    continue
                if lim is not None and not (in_limits(lim, int(s[0] * 10), int(s[1] * 10))
                                            and in_limits(lim, int(e[0] * 10), int(e[1] * 10))):
                    continue
                if not occ.free(s, PUSHER_R_MM + PUSH_GAP_MM):
                    continue
                # 推头从落点到接触点之间不能先碰到别的块（否则是把别的块往目标上推）
                if any(_seg_dist(o["mm"], s, p) < o["d_mm"] / 2.0 * 0.8 + PUSHER_R_MM * 0.5
                       for oi, o in enumerate(blobs) if oi != ti):
                    continue
                # 推完那一块周围空出多少（离别的块、离托盘边），越大越好
                free = min(moved[0] - box[0], box[1] - moved[0], moved[1] - box[2], box[3] - moved[1]) + TRAY_MARGIN_MM
                for oi, o in enumerate(blobs):
                    if oi != ti:
                        free = min(free, math.hypot(moved[0] - o["mm"][0], moved[1] - o["mm"][1]) - o["d_mm"] / 2.0)
                if free < PUSH_GAP_MM:
                    continue                    # 推过去会顶到别的块上，没用
                score = free
                if not t["cluster"] and p is c:
                    # 推完这块两指方向上就没有别的块了（它和邻块都能直接抓）-> 优先
                    r_t = t["d_mm"] / 2.0
                    r_in = min(r_t, FINGER_OPEN_MM / 2.0 - 5.0)
                    if not any(_circle_hits_fingers(moved, r_in, axis, o["mm"], o["d_mm"] / 2.0)
                               or _circle_hits_fingers(o["mm"], min(o["d_mm"] / 2.0, FINGER_OPEN_MM / 2.0 - 5.0),
                                                       axis, moved, r_t)
                               for oi, o in enumerate(blobs) if oi != ti):
                        score += 100.0
                if best is None or score > best["score"]:
                    best = {"start": s, "end": e, "contact": p, "n": n, "target": ti, "score": score}
    return best


def push_lift_us(calib):
    lift = calib.get("lift") or {}
    if lift.get("ok"):
        best = lm.us_for_height(lift, PUSH_TIP_MM, int(lift["us_safe_min"]), int(lift["us_safe_max"]))
        if best is not None:
            return int(best[0])
    return calib["lift_pick_us"]


def push_plan(calib, push, grip_close, grip_open):
    """推开的动作：安全高度合拢夹爪 -> 到推头落点 -> 降到低处 -> 分小段推过去 -> 抬起 -> 回停靠点。"""
    safe = calib["lift_safe_us"]
    s, e = push["start"], push["end"]
    dist = math.hypot(e[0] - s[0], e[1] - s[1])
    k = max(1, int(math.ceil(dist / PUSH_STEP_MM)))
    steps = [("lift", safe), ("grip", grip_close),
             ("move", int(round(s[0] * 10)), int(round(s[1] * 10))),
             ("lift", push_lift_us(calib)), ("wait", 150)]
    for i in range(1, k + 1):
        f = i / float(k)
        steps.append(("move", int(round((s[0] + (e[0] - s[0]) * f) * 10)),
                      int(round((s[1] + (e[1] - s[1]) * f) * 10))))
    steps += [("lift", safe), ("grip", grip_open), ("move", calib["park_x10"], calib["park_y10"])]
    return steps


def same_object(before, after):
    """推之前那片和推之后找到的块形状几乎一样 -> 是一整块（不是几块挨着）。"""
    r0 = before["shape"]["s1"] / before["shape"]["s2"]
    r1 = after["shape"]["s1"] / after["shape"]["s2"]
    return (abs(after["area"] - before["area"]) <= RIGID_TOL * before["area"]
            and abs(r1 - r0) <= RIGID_TOL * r0)
