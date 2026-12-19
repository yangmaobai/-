"""用 models/blocks_40mm 的 STL 渲染屏幕用物品图与 2x3 表格底图。

默认用法（兼容旧版，240x240 输出到 maixcam/display/images/）：
  python maixcam/display/render_images.py [输出目录]

2 列 x 3 行表格版（480x272 屏，64x64 小图 + 17_bg_grid.png + preview_grid.png）：
  python maixcam/display/render_images.py --grid
"""

import argparse
import os
import sys
import math

import numpy as np
from PIL import Image, ImageDraw, ImageFont

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from display_map import DISPLAY_ORDER, image_filename  # noqa: E402

STL_DIR = os.path.join(HERE, "..", "..", "models", "blocks_40mm")
SIZE, SS = 240, 3
BG = (38, 44, 58)
RGB = {"white": (238, 238, 238), "red": (214, 40, 40), "green": (40, 165, 70), "qing": (36, 92, 205)}
SMOOTH = {"cylinder", "cone", "sphere"}

# 2 列 x 3 行表格版（480x272）固定配色与布局，RGB565 值同步记录在 docs/串口屏方案.md
SCREEN_W, SCREEN_H = 480, 272
GRID_SIZE = 64
PAGE_BG = (18, 22, 31)           # RGB565 4259
HEADER_BG = (26, 33, 48)         # RGB565 6406
CARD_BG = (34, 41, 56)           # RGB565 8519（与 64x64 缩略图底色完全一致）
CARD_ACTIVE = (22, 78, 52)       # RGB565 4710
BORDER_NORMAL = (64, 76, 102)    # RGB565 17004
DIVIDER_COL = (48, 58, 80)
BADGE_BG = (48, 60, 84)
TEXT_WHITE = (245, 247, 250)     # RGB565 63423
TEXT_MUTED = (170, 182, 204)
TEXT_YELLOW = (255, 214, 70)     # RGB565 65192
TEXT_GREEN = (110, 240, 160)     # RGB565 28564

GRID_CARDS = ((4, 44), (242, 44), (4, 120), (242, 120), (4, 196), (242, 196))
CARD_W, CARD_H = 234, 72


def load_stl(path):
    raw = open(path, "rb").read()
    n = int(np.frombuffer(raw[80:84], "<u4")[0])
    if 84 + 50 * n == len(raw):
        rec = np.frombuffer(raw[84:], dtype=np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")]))
        return rec["v"].astype(np.float64)
    tris = []  # ASCII 兜底
    cur = []
    for line in raw.decode("ascii", "ignore").splitlines():
        p = line.split()
        if p and p[0] == "vertex":
            cur.append([float(x) for x in p[1:4]])
            if len(cur) == 3:
                tris.append(cur)
                cur = []
    return np.array(tris)


def face_normals(tri):
    n = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
    return n / np.maximum(np.linalg.norm(n, axis=1, keepdims=True), 1e-12)


def smooth_normals(tri, fn, cos_thr=0.8):
    """每个面的法线 = 共顶点且夹角小于阈值的相邻面法线之和（保留棱，圆面变光滑）。"""
    key = np.round(tri.reshape(-1, 3), 3)
    _, vid = np.unique(key, axis=0, return_inverse=True)
    vid = vid.reshape(-1, 3)
    owners = {}
    for f, ids in enumerate(vid):
        for v in ids:
            owners.setdefault(int(v), []).append(f)
    out = np.empty_like(fn)
    for f, ids in enumerate(vid):
        acc = fn[f].copy()
        seen = {f}
        for v in ids:
            for g in owners[int(v)]:
                if g not in seen:
                    seen.add(g)
                    if fn[g] @ fn[f] > cos_thr:
                        acc += fn[g]
        out[f] = acc / max(np.linalg.norm(acc), 1e-12)
    return out


def rot(az, el):
    a, e = math.radians(az), math.radians(el)
    rz = np.array([[math.cos(a), -math.sin(a), 0], [math.sin(a), math.cos(a), 0], [0, 0, 1]])
    rx = np.array([[1, 0, 0], [0, math.cos(e), -math.sin(e)], [0, math.sin(e), math.cos(e)]])
    return rx @ (rz.T).T


def render(shape, color, size=SIZE, bg=BG):
    tri = load_stl(os.path.join(STL_DIR, shape + ".stl"))
    tri = tri - (tri.reshape(-1, 3).min(0) + tri.reshape(-1, 3).max(0)) / 2
    R = rot(35, 55)                # 绕 z 转 35°，再俯视（z 轴朝上，相机在斜上方）
    tri_c = tri @ R.T
    fn = face_normals(tri)
    nn = smooth_normals(tri, fn) if shape in SMOOTH else fn
    light = np.array([-0.45, -0.60, 0.65])
    light /= np.linalg.norm(light)
    ln = nn @ R.T
    # 相机沿 -y（屏幕外）看向 +y：可见面法线 y 分量 < 0 的朝向观察者
    view = np.array([0.0, -1.0, 0.0])
    vis = (fn @ R.T) @ view > 0
    lam = np.clip(ln @ (R @ light), 0, 1)
    bright = 0.30 + 0.75 * lam
    spec = 0.25 * np.clip(ln @ ((R @ light + view) / np.linalg.norm(R @ light + view)), 0, 1) ** 24
    base = np.array(RGB[color], float)
    if bg == (255, 255, 255) and color == "white":
        base = np.array((214.0, 220.0, 228.0))
    col = np.clip(base[None] * bright[:, None] + 255 * spec[:, None], 0, 255).astype(int)

    xy = tri_c[:, :, [0, 2]].copy()
    xy[:, :, 1] *= -1
    span = np.abs(xy).max()
    scale = size * SS * 0.40 / span
    xy = xy * scale + size * SS / 2
    depth = tri_c[:, :, 1].mean(axis=1)
    order = np.argsort(-depth)       # 远的先画
    im = Image.new("RGB", (size * SS, size * SS), bg)
    d = ImageDraw.Draw(im)
    # 投影阴影
    foot = xy[:, :, :].reshape(-1, 2)
    cx, cy = size * SS / 2, size * SS * 0.80
    w = (foot[:, 0].max() - foot[:, 0].min()) * 0.55
    shadow_delta = 26 if bg == (255, 255, 255) else 10
    shadow = tuple(max(0, c - shadow_delta) for c in bg)
    d.ellipse([cx - w, cy - w * 0.28, cx + w, cy + w * 0.28], fill=shadow)
    for i in order:
        if vis[i]:
            c = tuple(int(x) for x in col[i])
            d.polygon([tuple(p) for p in xy[i]], fill=c, outline=c)
    return im.resize((size, size), Image.LANCZOS)


def _load_font(px, bold=False):
    """按系统优先顺序加载中文字体。"""
    candidates = [
        r"C:\Windows\Fonts\msyhbd.ttc" if bold else r"C:\Windows\Fonts\msyh.ttc",
        r"C:\Windows\Fonts\msyh.ttc",
        r"C:\Windows\Fonts\simhei.ttf",
        "/usr/share/fonts/truetype/noto/NotoSansCJK-Regular.ttc",
        "/usr/share/fonts/truetype/wqy/wqy-zenhei.ttc",
    ]
    for path in candidates:
        if os.path.exists(path):
            try:
                return ImageFont.truetype(path, px)
            except Exception:
                pass
    return ImageFont.load_default()


def render_grid_bg():
    """生成 480x272 的 2 列 x 3 行表格底图（静态边框、顶栏标签与 1~6 号徽章）。"""
    im = Image.new("RGB", (SCREEN_W, SCREEN_H), PAGE_BG)
    d = ImageDraw.Draw(im)
    f_hdr = _load_font(18, bold=True)
    f_badge = _load_font(15, bold=True)

    # 顶部状态栏（y=0..39），与 n0(30,6,36,28)、t0(96,6,230,28)、n1(414,6,58,28) 无重叠
    d.rectangle([0, 0, SCREEN_W - 1, 39], fill=HEADER_BG)
    d.line([(0, 39), (SCREEN_W - 1, 39)], fill=BORDER_NORMAL, width=1)
    d.text((8, 20), "第", font=f_hdr, fill=TEXT_MUTED, anchor="lm")
    d.text((69, 20), "件", font=f_hdr, fill=TEXT_MUTED, anchor="lm")
    d.text((356, 20), "总数:", font=f_hdr, fill=TEXT_MUTED, anchor="lm")

    # 2 列 x 3 行盒子卡片（边框 234x72）
    for idx, (cx, cy) in enumerate(GRID_CARDS, start=1):
        d.rounded_rectangle([cx, cy, cx + CARD_W - 1, cy + CARD_H - 1],
                            radius=6, fill=CARD_BG, outline=BORDER_NORMAL, width=1)
        d.line([(cx + 71, cy + 8), (cx + 71, cy + CARD_H - 9)], fill=DIVIDER_COL, width=1)
        bx0, by0, bx1, by1 = cx + 74, cy + 41, cx + 121, cy + 62
        d.rounded_rectangle([bx0, by0, bx1, by1], radius=5, fill=BADGE_BG, outline=BORDER_NORMAL, width=1)
        d.text(((bx0 + bx1) / 2, (by0 + by1) / 2), "%d号" % idx,
               font=f_badge, fill=TEXT_WHITE, anchor="mm")
    return im


def render_grid_preview(bg_im, out_dir):
    """在底图上填充示例内容生成 480x272 效果图（仅供预览，不导入串口屏工程）。"""
    im = bg_im.copy()
    d = ImageDraw.Draw(im)
    f_val = _load_font(20, bold=True)
    f_txt = _load_font(20, bold=False)

    # 模拟顶部栏控件区域与显示效果
    d.text((48, 20), "8", font=f_val, fill=TEXT_YELLOW, anchor="mm")
    d.text((96, 20), "红色正方体", font=f_txt, fill=TEXT_YELLOW, anchor="lm")
    d.text((443, 20), "8", font=f_val, fill=TEXT_GREEN, anchor="mm")

    samples = [
        (1, "01_cube_red.png", "红色正方体", "2/4 件", True),
        (2, "10_cone_green.png", "绿色圆锥", "1/4 件", False),
        (3, "15_sphere_qing.png", "蓝色球", "1/4 件", False),
        (4, "04_cylinder_white.png", "白色圆柱体", "4/4 满", False),
        (5, "16_blank.png", "", "", False),
        (6, "16_blank.png", "", "", False),
    ]
    for bin_no, fname, title, cnt_txt, active in samples:
        cx, cy = GRID_CARDS[bin_no - 1]
        thumb = Image.open(os.path.join(out_dir, fname))
        im.paste(thumb, (cx + 4, cy + 4))
        bco = CARD_ACTIVE if active else CARD_BG
        d.rectangle([cx + 74, cy + 6, cx + 74 + 153, cy + 6 + 27], fill=bco)
        d.rectangle([cx + 128, cy + 38, cx + 128 + 99, cy + 38 + 27], fill=bco)
        if title:
            d.text((cx + 76, cy + 20), title, font=f_txt, fill=TEXT_WHITE, anchor="lm")
        if cnt_txt:
            d.text((cx + 178, cy + 52), cnt_txt, font=f_txt, fill=TEXT_GREEN, anchor="mm")
    return im


def _parse_rgb(text):
    parts = [int(x.strip()) for x in text.split(",")]
    if len(parts) != 3 or any(not 0 <= c <= 255 for c in parts):
        raise argparse.ArgumentTypeError("bg must be R,G,B in 0..255")
    return tuple(parts)


TABLE_YS = (2, 34, 104, 174, 244)
TABLE_HALVES = (
    (2, 32, 107, 177, 239),
    (241, 271, 346, 416, 478),
)


def _split_name_lines(name):
    if len(name) <= 3:
        return (name,)
    if len(name) >= 3 and name[1] == "色":
        return (name[:2], name[2:])
    mid = len(name) // 2
    return (name[:mid], name[mid:])


def render_table_bg():
    """生成 480x272 纯白底 2 列 x 3 行（同屏 6 格，每格含 序号/货物名称/图片/分拣成功总数量）底图。"""
    im = Image.new("RGB", (SCREEN_W, SCREEN_H), (255, 255, 255))
    d = ImageDraw.Draw(im)
    f_hdr = _load_font(12, bold=False)
    ys = TABLE_YS
    for xs in TABLE_HALVES:
        for i, y in enumerate(ys):
            thick = 2 if i in (0, 1, len(ys) - 1) else 1
            d.rectangle([xs[0], y, xs[-1], y + thick - 1], fill=(0, 0, 0))
        for i, x in enumerate(xs):
            thick = 2 if i in (0, len(xs) - 1) else 1
            d.rectangle([x, ys[0], x + thick - 1, ys[-1] + 1], fill=(0, 0, 0))
        hy = (ys[0] + ys[1]) / 2
        d.text(((xs[0] + xs[1]) / 2, hy), "序号", font=f_hdr, fill=(0, 0, 0), anchor="mm")
        d.text(((xs[1] + xs[2]) / 2, hy), "货物名称", font=f_hdr, fill=(0, 0, 0), anchor="mm")
        d.text(((xs[2] + xs[3]) / 2, hy), "图片", font=f_hdr, fill=(0, 0, 0), anchor="mm")
        d.multiline_text(
            ((xs[3] + xs[4]) / 2, hy),
            "分拣成功\n总数量",
            font=f_hdr,
            fill=(0, 0, 0),
            anchor="mm",
            align="center",
            spacing=1,
        )
    # 左右两大列之间加粗分隔线
    d.rectangle([239, ys[0], 241, ys[-1] + 1], fill=(0, 0, 0))
    return im


def render_table_preview(bg_im, out_dir):
    """在 2 列 x 3 行白底表格上填入 6 格示例数据生成 480x272 效果图。"""
    im = bg_im.copy()
    d = ImageDraw.Draw(im)
    f_txt = _load_font(20, bold=False)
    ys = TABLE_YS
    samples = [
        (1, "蓝色正方体", "03_cube_qing.png", "2"),
        (2, "红色圆锥", "09_cone_red.png", "1"),
        (3, "绿色圆柱体", "06_cylinder_green.png", "3"),
        (4, "白色球", "12_sphere_white.png", "2"),
        (5, "红色正方体", "01_cube_red.png", "1"),
        (6, "绿色圆锥", "10_cone_green.png", "4"),
    ]
    for idx, (bin_no, name, fname, tot) in enumerate(samples):
        r, c = idx // 2, idx % 2
        xs = TABLE_HALVES[c]
        y0, y1 = ys[r + 1], ys[r + 2]
        cy = (y0 + y1) / 2
        d.text(((xs[0] + xs[1]) / 2, cy), str(bin_no), font=f_txt, fill=(0, 0, 0), anchor="mm")
        lines = _split_name_lines(name)
        if len(lines) == 1:
            d.text(((xs[1] + xs[2]) / 2, cy), lines[0], font=f_txt, fill=(0, 0, 0), anchor="mm")
        else:
            d.text(((xs[1] + xs[2]) / 2, y0 + 22), lines[0], font=f_txt, fill=(0, 0, 0), anchor="mm")
            d.text(((xs[1] + xs[2]) / 2, y0 + 48), lines[1], font=f_txt, fill=(0, 0, 0), anchor="mm")
        thumb = Image.open(os.path.join(out_dir, fname))
        px = int((xs[2] + xs[3] - thumb.width) // 2)
        py = int((y0 + y1 - thumb.height) // 2)
        im.paste(thumb, (px, py))
        d.text(((xs[3] + xs[4]) / 2, cy), tot, font=f_txt, fill=(0, 0, 0), anchor="mm")
    d.text((SCREEN_W / 2, 258), "分拣结束（共 13 件）", font=f_txt, fill=(0, 128, 0), anchor="mm")
    return im


def main():
    p = argparse.ArgumentParser(description="Render TJC screen block images and optional grid/table background.")
    p.add_argument("legacy_out", nargs="?", help="Optional output dir (legacy positional argument)")
    p.add_argument("--grid", action="store_true", help="Render 64x64 thumbnails + 17_bg_grid.png + preview_grid.png")
    p.add_argument("--table", action="store_true", help="Render 64x64 white-bg thumbnails + 17_bg_table.png + preview_table.png")
    p.add_argument("--size", type=int, default=None, help="Thumbnail square size in px (default 240, or 64 with --grid/--table)")
    p.add_argument("--out", default=None, help="Output directory")
    p.add_argument("--bg", type=_parse_rgb, default=None, help="Thumbnail background R,G,B")
    args = p.parse_args()

    size = args.size if args.size is not None else (GRID_SIZE if (args.grid or args.table) else SIZE)
    bg = args.bg if args.bg is not None else ((255, 255, 255) if args.table else (CARD_BG if args.grid else BG))
    default_out = os.path.join(HERE, "images_table" if args.table else ("images_grid" if args.grid else "images"))
    out = args.out or args.legacy_out or default_out
    os.makedirs(out, exist_ok=True)

    for shape, color in DISPLAY_ORDER:
        render(shape, color, size=size, bg=bg).save(os.path.join(out, image_filename(shape, color)))
    Image.new("RGB", (size, size), bg).save(os.path.join(out, "16_blank.png"))
    count = len(DISPLAY_ORDER) + 1
    if args.table:
        bg_im = render_table_bg()
        bg_im.save(os.path.join(out, "17_bg_table.png"))
        render_table_preview(bg_im, out).save(os.path.join(out, "preview_table.png"))
        count += 1
        print("wrote", count, "table images + preview_table.png to", out)
    elif args.grid:
        bg_im = render_grid_bg()
        bg_im.save(os.path.join(out, "17_bg_grid.png"))
        render_grid_preview(bg_im, out).save(os.path.join(out, "preview_grid.png"))
        count += 1
        print("wrote", count, "grid images + preview_grid.png to", out)
    else:
        print("wrote", count, "images to", out)


if __name__ == "__main__":
    main()
