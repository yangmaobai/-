"""升降机构（SP2）脉宽 -> 指尖离托盘高度 的模型与拟合，纯 Python（板上没有 scipy）。

模型与 scripts/lift_kinematics.py 相同（尺寸见 docs/升降机构分析与标定.md）：
    H(beta) = L1*cos(beta) + sqrt(L2^2 - (A - B + L1*sin(beta))^2)
    beta(us) = beta0 + k*(us - 1500)
    z(us) = z0 - H(beta(us))          指尖离托盘高度 mm
安全范围 beta 3..42 度（beta<3 接近死点，beta~47 零件10 水平卡死）。
"""

import math

L1 = 71.0
L2 = 55.0
A = 18.2
B = 15.1
BETA_SAFE = (3.0, 42.0)
BETA_BOUNDS = (-14.0, 46.0)
K_ABS = (0.06, 0.15)        # MG995 约 0.07~0.14 deg/us
MIN_POINTS = 4


def height(beta_deg):
    b = math.radians(beta_deg)
    dx = A - B + L1 * math.sin(b)
    if abs(dx) >= L2:
        return None
    return L1 * math.cos(b) + math.sqrt(L2 * L2 - dx * dx)


def model(params, us):
    z0, beta0, k = params
    h = height(beta0 + k * (us - 1500.0))
    return None if h is None else z0 - h


def _score(points, beta0, k):
    hs = []
    for u, _ in points:
        h = height(beta0 + k * (u - 1500.0))
        if h is None:
            return None
        hs.append(h)
    z0 = sum(m + h for (_, m), h in zip(points, hs)) / len(points)   # 最小二乘的闭式解
    sse = sum((z0 - h - m) ** 2 for (_, m), h in zip(points, hs))
    return sse, z0


def fit(points):
    """points: [(us, mm)]. 返回 dict(z0, beta0, k, rms)。网格搜索 + 两轮细化。"""
    if len(points) < MIN_POINTS:
        raise ValueError("need >= %d points" % MIN_POINTS)
    best = None
    grids = [(BETA_BOUNDS[0], BETA_BOUNDS[1], 1.0, K_ABS[0], K_ABS[1], 0.005, (1, -1))]
    for it in range(3):
        b_lo, b_hi, b_step, k_lo, k_hi, k_step, signs = grids[-1]
        for sign in signs:
            b = b_lo
            while b <= b_hi + 1e-9:
                k = k_lo
                while k <= k_hi + 1e-12:
                    r = _score(points, b, sign * k)
                    if r is not None and (best is None or r[0] < best[0]):
                        best = (r[0], r[1], b, sign * k)
                    k += k_step
                b += b_step
        _, _, b0, kk = best
        b_step2, k_step2 = b_step / 10.0, k_step / 10.0
        grids.append((max(BETA_BOUNDS[0], b0 - b_step), min(BETA_BOUNDS[1], b0 + b_step), b_step2,
                      max(K_ABS[0], abs(kk) - k_step), min(K_ABS[1], abs(kk) + k_step), k_step2,
                      (1 if kk > 0 else -1,)))
    sse, z0, beta0, k = best
    return {"z0_mm": z0, "beta0_deg": beta0, "k_deg_per_us": k,
            "rms_mm": math.sqrt(sse / len(points))}


def safe_range(f):
    lo, hi = BETA_SAFE
    u_a = 1500 + (lo - f["beta0_deg"]) / f["k_deg_per_us"]
    u_b = 1500 + (hi - f["beta0_deg"]) / f["k_deg_per_us"]
    u0, u1 = sorted((u_a, u_b))
    return int(math.ceil(max(u0, 500.0))), int(math.floor(min(u1, 2500.0)))


def tip_mm(f, us):
    return model((f["z0_mm"], f["beta0_deg"], f["k_deg_per_us"]), us)


def us_for_height(f, mm, lo, hi):
    """安全范围内最接近目标高度的脉宽（1 us 分辨率）。"""
    best = None
    for u in range(lo, hi + 1):
        h = tip_mm(f, u)
        if h is not None and (best is None or abs(h - mm) < abs(best[1] - mm)):
            best = (u, h)
    return best


def summarise(points):
    f = fit(points)
    lo, hi = safe_range(f)
    table = []
    u = int(math.ceil(lo / 25.0) * 25)
    while u <= hi:
        table.append([u, round(tip_mm(f, u), 1)])
        u += 25
    out = {"points": [list(p) for p in points], "z0_mm": round(f["z0_mm"], 2),
           "beta0_deg": round(f["beta0_deg"], 3), "k_deg_per_us": round(f["k_deg_per_us"], 5),
           "rms_mm": round(f["rms_mm"], 2), "us_safe_min": lo, "us_safe_max": hi, "table": table,
           "ok": f["rms_mm"] <= 2.0}
    for mm in (1.0, 10.0, 46.0):
        b = us_for_height(f, mm, lo, hi)
        out["us_at_%dmm" % int(mm)] = b[0] if b else None
    return out
