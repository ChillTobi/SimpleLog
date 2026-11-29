"""
SimpleLog — XY mode: one channel drawn against another (no Qt here).

pairs     (times, x, y) of two channels over a time range. A long range is represented by
          BLOCKS evenly spread pieces (LIMIT samples together), as in the measurements. When
          the two channels lie in different stores (a channel and the math channel), y is
          interpolated at the times of x.
density   how many points fall on each pixel: the picture of the Dots mode
"""
import numpy as np

from simplelog_measure import gather

LIMIT = 1 << 18                 # samples drawn at most
BLOCKS = 16                     # pieces a longer range is represented by
LINES_MAX = 20_000              # Auto: lines up to this many points, dots above
DRAW_MODES = (("auto", "Auto"), ("lines", "Lines"), ("dots", "Dots"))


def pairs(src_x, src_y, t0, t1, limit=LIMIT, blocks=BLOCKS):
    """src_x, src_y: (store, column, scale) with scale(raw) -> value. Returns
    ([(times, x, y)], approximate)."""
    (sx, kx, fx), (sy, ky, fy) = src_x, src_y
    segs, approx = gather(sx, t0, t1, limit, blocks)
    out = []
    for t, raw in segs:
        if not len(t):
            continue
        x = np.asarray(fx(raw[:, kx]), np.float64)
        if sy is sx:
            out.append((t, x, np.asarray(fy(raw[:, ky]), np.float64)))
            continue
        a, b = sy.index_range(t[0], t[-1])
        a, b = max(sy.first, a - 1), min(sy.count, b + 1)
        if b - a < 2:
            continue
        ty, ry = sy.times(a, b), sy.read(a, b)
        m = min(len(ty), len(ry))               # a ring buffer may have moved on
        ty, ry = ty[len(ty) - m:], ry[len(ry) - m:]
        if m < 2:
            continue
        keep = (t >= ty[0]) & (t <= ty[-1])
        if keep.any():
            vy = np.asarray(fy(ry[:, ky]), np.float64)
            out.append((t[keep], x[keep], np.interp(t[keep], ty, vy)))
    return out, approx


def bounds(segments):
    """(x0, x1, y0, y1) of the finite points, or None."""
    lo_x = lo_y = np.inf
    hi_x = hi_y = -np.inf
    for _, x, y in segments:
        ok = np.isfinite(x) & np.isfinite(y)
        if ok.any():
            lo_x, hi_x = min(lo_x, float(x[ok].min())), max(hi_x, float(x[ok].max()))
            lo_y, hi_y = min(lo_y, float(y[ok].min())), max(hi_y, float(y[ok].max()))
    return None if lo_x > hi_x else (lo_x, hi_x, lo_y, hi_y)


def density(x, y, x_range, y_range, w, h):
    """Points per pixel of a w × h picture (row 0 at the top = the largest y)."""
    x0, x1 = x_range
    y0, y1 = y_range
    ok = np.isfinite(x) & np.isfinite(y)
    u = np.floor((x[ok] - x0) / (x1 - x0) * w)
    v = np.floor((y1 - y[ok]) / (y1 - y0) * h)
    inside = (u >= 0) & (u < w) & (v >= 0) & (v < h)
    idx = v[inside].astype(np.int64) * w + u[inside].astype(np.int64)
    return np.bincount(idx, minlength=w * h).reshape(h, w)
