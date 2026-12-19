"""Pixel -> gantry (machine) coordinate fitting for the tray plane.

Pure standard library so it runs unchanged on MaixCAM 2 and on a PC.
Each calibration point pairs the image pixel of a dot on the tray with the
gantry position (0.1 mm units from the STM32 ``POS`` reply, stored here in mm)
at which the gripper tip touched that dot.  Because every dot lies on the tray
plane, a single plane homography maps image pixels to gantry XY.
"""

from __future__ import annotations

import math

MIN_POINTS = 4
LOO_MIN_POINTS = 6


def _solve(matrix, vector):
    n = len(vector)
    a = [list(row) + [value] for row, value in zip(matrix, vector)]
    for col in range(n):
        pivot = max(range(col, n), key=lambda r: abs(a[r][col]))
        if abs(a[pivot][col]) < 1e-12:
            raise ValueError("degenerate points (collinear or repeated), re-pick")
        a[col], a[pivot] = a[pivot], a[col]
        scale = a[col][col]
        a[col] = [v / scale for v in a[col]]
        for row in range(n):
            if row != col and a[row][col]:
                f = a[row][col]
                a[row] = [l - f * r for l, r in zip(a[row], a[col])]
    return [a[r][-1] for r in range(n)]


def _normaliser(points):
    """Hartley normalisation: centre on the mean, mean distance sqrt(2)."""
    n = len(points)
    cx = sum(p[0] for p in points) / n
    cy = sum(p[1] for p in points) / n
    d = sum(math.hypot(p[0] - cx, p[1] - cy) for p in points) / n
    s = math.sqrt(2.0) / d if d > 1e-12 else 1.0
    return (s, 0.0, -s * cx, 0.0, s, -s * cy, 0.0, 0.0, 1.0)


def _apply(m, p):
    x, y = p
    w = m[6] * x + m[7] * y + m[8]
    if abs(w) < 1e-12:
        raise ValueError("pixel at homography horizon")
    return ((m[0] * x + m[1] * y + m[2]) / w, (m[3] * x + m[4] * y + m[5]) / w)


def _mul(a, b):
    return tuple(sum(a[r * 3 + k] * b[k * 3 + c] for k in range(3)) for r in range(3) for c in range(3))


def _inv(m):
    a, b, c, d, e, f, g, h, i = m
    det = a * (e * i - f * h) - b * (d * i - f * g) + c * (d * h - e * g)
    if abs(det) < 1e-15:
        raise ValueError("matrix not invertible")
    return tuple(v / det for v in (
        e * i - f * h, c * h - b * i, b * f - c * e,
        f * g - d * i, a * i - c * g, c * d - a * f,
        d * h - e * g, b * g - a * h, a * e - b * d))


def fit_homography(pixels, machine_mm):
    """Least-squares homography (normalised DLT, h33 = 1) from >= 4 pairs."""
    if len(pixels) != len(machine_mm):
        raise ValueError("pixel / machine point count mismatch")
    if len(pixels) < MIN_POINTS:
        raise ValueError("need at least %d points" % MIN_POINTS)
    tp = _normaliser(pixels)
    tm = _normaliser(machine_mm)
    src = [_apply(tp, p) for p in pixels]
    dst = [_apply(tm, p) for p in machine_mm]
    ata = [[0.0] * 8 for _ in range(8)]
    atb = [0.0] * 8
    for (x, y), (u, v) in zip(src, dst):
        for row, rhs in (([x, y, 1.0, 0.0, 0.0, 0.0, -u * x, -u * y], u),
                         ([0.0, 0.0, 0.0, x, y, 1.0, -v * x, -v * y], v)):
            for i in range(8):
                atb[i] += row[i] * rhs
                for j in range(8):
                    ata[i][j] += row[i] * row[j]
    h = tuple(_solve(ata, atb)) + (1.0,)
    full = _mul(_inv(tm), _mul(h, tp))
    return tuple(v / full[8] for v in full)


def project(matrix, pixel):
    return _apply(matrix, pixel)


def residuals_mm(matrix, pixels, machine_mm):
    out = []
    for p, m in zip(pixels, machine_mm):
        x, y = _apply(matrix, p)
        out.append(math.hypot(x - m[0], y - m[1]))
    return out


def leave_one_out_mm(pixels, machine_mm):
    """Prediction error of each point when it is left out of the fit.

    Needs at least LOO_MIN_POINTS points: with only 5, each held-out fit is an
    exact 4-point solve with no redundancy and extrapolates wildly to the
    corners.  This is the honest accuracy figure (fit residuals of an
    8-parameter model on few points look too good).
    """
    if len(pixels) < LOO_MIN_POINTS:
        return []
    errors = []
    for k in range(len(pixels)):
        p = pixels[:k] + pixels[k + 1:]
        m = machine_mm[:k] + machine_mm[k + 1:]
        h = fit_homography(p, m)
        x, y = _apply(h, pixels[k])
        errors.append(math.hypot(x - machine_mm[k][0], y - machine_mm[k][1]))
    return errors


def summarise(pixels, machine_mm):
    """Fit on all points and report residual and leave-one-out errors."""
    h = fit_homography(pixels, machine_mm)
    res = residuals_mm(h, pixels, machine_mm)
    loo = leave_one_out_mm(pixels, machine_mm)
    return {
        "matrix": list(h),
        "points": len(pixels),
        "fit_rms_mm": math.sqrt(sum(e * e for e in res) / len(res)),
        "fit_max_mm": max(res),
        "loo_rms_mm": math.sqrt(sum(e * e for e in loo) / len(loo)) if loo else None,
        "loo_max_mm": max(loo) if loo else None,
        "loo_mm": loo,
    }


def refine_dot(gray, width, height, x0, y0, radius=24, dark=True):
    """Refine a tapped dot to the centre of the dark (or light) blob under or nearest the tap.

    ``gray`` is a flat row-major sequence of 0-255 values.  The threshold is
    the midpoint between the darkest and brightest pixel in the window, so it
    adapts to lighting.  Only one connected blob is used: the one containing
    the tap, else the nearest roughly round one that does not run off the
    window.  (Until 11-30 every dark pixel in the window was averaged, so a
    tray edge or a shadow next to the dot pulled the centre 10-25 px away.)
    Returns (x, y, pixel_count) or None.
    """
    x0, y0 = int(round(x0)), int(round(y0))
    xa, xb = max(0, x0 - radius), min(width, x0 + radius + 1)
    ya, yb = max(0, y0 - radius), min(height, y0 + radius + 1)
    ww, wh = xb - xa, yb - ya
    if ww <= 0 or wh <= 0:
        return None
    window = [gray[y * width + x] for y in range(ya, yb) for x in range(xa, xb)]
    lo, hi = min(window), max(window)
    if hi - lo < 30:
        return None
    thr = (lo + hi) / 2.0
    mask = [((v < thr) if dark else (v > thr)) for v in window]
    if sum(mask) > 0.6 * len(window):
        return None
    seen = [False] * len(window)
    tap_i = (y0 - ya) * ww + (x0 - xa) if (xa <= x0 < xb and ya <= y0 < yb) else -1
    best = None
    for start in range(len(window)):
        if not mask[start] or seen[start]:
            continue
        seen[start] = True
        stack, comp = [start], []
        while stack:
            i = stack.pop()
            comp.append(i)
            cx, cy = i % ww, i // ww
            for nx, ny in ((cx + 1, cy), (cx - 1, cy), (cx, cy + 1), (cx, cy - 1)):
                if 0 <= nx < ww and 0 <= ny < wh:
                    j = ny * ww + nx
                    if mask[j] and not seen[j]:
                        seen[j] = True
                        stack.append(j)
        n = len(comp)
        if n < 4:
            continue
        xs = [i % ww for i in comp]
        ys = [i // ww for i in comp]
        bw, bh = max(xs) - min(xs) + 1, max(ys) - min(ys) + 1
        # 碰到窗口内侧边（不是图像边）说明这块比窗口还大：托盘边、阴影，不是圆点
        runs_off = ((min(xs) == 0 and xa > 0) or (min(ys) == 0 and ya > 0) or
                    (max(xs) == ww - 1 and xb < width) or (max(ys) == wh - 1 and yb < height))
        round_ish = max(bw, bh) <= 2 * min(bw, bh) and n >= 0.45 * bw * bh
        mx, my = sum(xs) / float(n) + xa, sum(ys) / float(n) + ya
        d2 = (mx - x0) ** 2 + (my - y0) ** 2
        hit = tap_i in comp
        if runs_off or not (round_ish or hit):
            continue
        key = (0 if hit else 1, d2)
        if best is None or key < best[0]:
            best = (key, (mx, my, n))
    return best[1] if best else None
