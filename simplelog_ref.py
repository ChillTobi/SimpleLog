"""
SimpleLog — reference traces (no Qt here).

capture   the values of some channels over a time range: every sample up to POINTS, else
          the min / max of POINTS / 2 evenly spaced columns (two points per column, so the
          drawn line keeps the envelope of the signal)
visible   the part of a trace from t0 to t1, reduced to two points per pixel column
value_at  the value of a trace at a time (nearest point, or the one held)
"""
import numpy as np

POINTS = 400_000                # points of one reference trace at most


def _zigzag(tc, lo, hi):
    """Two points per column: even columns min -> max, odd ones max -> min, so the line runs
    on without crossing back."""
    t = np.repeat(tc, 2)
    v = np.empty(2 * len(tc))
    v[0::2], v[1::2] = lo, hi
    v[2::4], v[3::4] = hi[1::2], lo[1::2]
    return t, v


def capture(store, columns, scales, t0, t1, points=POINTS):
    """columns: store columns, scales: one function raw -> value for each. Returns
    (times, [values per column], reduced) or None when the range holds fewer than 2 samples."""
    a, b = store.index_range(t0, t1)
    a, b = max(a, store.first), min(b, store.count)
    if b - a < 2:
        return None
    if b - a <= points:
        rows, t = store.read(a, b), store.times(a, b)
        m = min(len(rows), len(t))              # a ring buffer may have moved on
        rows, t = rows[len(rows) - m:], t[len(t) - m:]
        return (np.array(t, np.float64),
                [np.asarray(f(rows[:, k]), np.float64) for k, f in zip(columns, scales)],
                False)
    ncols = max(1, points // 2)
    env = store.envelope_time(t0, t1, ncols)
    if env[0] == "raw":
        t, rows = env[1], env[2]
        keep = (t >= t0) & (t <= t1)
        return (np.array(t[keep], np.float64),
                [np.asarray(f(rows[keep, k]), np.float64) for k, f in zip(columns, scales)],
                False)
    cols, mn, mx = env[1], env[2], env[3]
    keep = (cols >= 0) & (cols < ncols)
    cols, mn, mx = cols[keep], mn[keep], mx[keep]
    tc = t0 + (cols + 0.5) * (t1 - t0) / ncols
    t, vals = None, []
    for k, f in zip(columns, scales):
        lo = np.asarray(f(mn[:, k]), np.float64)
        hi = np.asarray(f(mx[:, k]), np.float64)
        t, v = _zigzag(tc, np.fmin(lo, hi), np.fmax(lo, hi))      # a negative gain swaps them
        vals.append(v)
    return t, vals, True


def visible(t, v, t0, t1, ncols):
    """(times, values, reduced) of the points from t0 to t1 (one more on both sides), at
    most two per column of ncols (reduced: min / max per column)."""
    i0 = max(0, int(np.searchsorted(t, t0)) - 1)
    i1 = min(len(t), int(np.searchsorted(t, t1, "right")) + 1)
    t, v = t[i0:i1], v[i0:i1]
    if len(t) <= 2 * ncols or t1 <= t0:
        return t, v, False
    col = np.clip(np.floor((t - t0) / (t1 - t0) * ncols), -1, ncols).astype(np.int64)
    starts = np.flatnonzero(np.r_[True, col[1:] != col[:-1]])
    with np.errstate(invalid="ignore"):
        lo = np.fmin.reduceat(v, starts)
        hi = np.fmax.reduceat(v, starts)
    tc = t0 + (col[starts] + 0.5) / ncols * (t1 - t0)
    return _zigzag(tc, lo, hi) + (True,)


def value_at(t, v, tq, held=False):
    """Value at time tq: of the nearest point, or (held) of the last one at or before tq;
    nan outside the trace."""
    if not len(t) or tq < t[0] or tq > t[-1]:
        return float("nan")
    i = int(np.searchsorted(t, tq, "right")) - 1
    if not held and i + 1 < len(t) and t[i + 1] - tq < tq - t[i]:
        i += 1
    return float(v[max(0, i)])
