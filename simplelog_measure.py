"""
SimpleLog — automatic measurements and the edge search of the signal trigger (no Qt here).

find_edges   rising / falling crossings of a level, with hysteresis, carried over from one
             block of samples to the next (the trigger scans the new samples of every tick)
find_gaps    the gap check: where a counter channel does not go up by exactly 1
gather       the samples of a store between two times; a long range is represented by
             BLOCKS evenly spread pieces (LIMIT samples together), which makes the result
             approximate
compute      min, max, peak-peak, mean, RMS, AC RMS, frequency, period and duty cycle
"""
import math

import numpy as np

# (key, label) in the order they are listed
QUANTITIES = (("min", "Min"), ("max", "Max"), ("pkpk", "Pk-pk"), ("mean", "Mean"),
              ("rms", "RMS"), ("acrms", "AC RMS"), ("freq", "Freq"), ("period", "Period"),
              ("duty", "Duty +"))
LABELS = dict(QUANTITIES)
DEFAULT_QUANTITIES = ("pkpk", "mean", "rms", "freq")
LIMIT = 1 << 19                 # samples read for one measurement, at most
BLOCKS = 32                     # pieces a longer range is represented by
HYSTERESIS = 0.1                # of the peak-peak value, for the frequency measurement


def find_edges(t, x, level, rising=True, hyst=0.0, state=None):
    """Crossings of level in the samples (t, x): (times, indices, state).

    An edge needs the signal below level - hyst first (armed), then at or above level
    (falling: mirrored), so noise around the level does not give extra edges. The time is
    interpolated between the two samples around the crossing; the index is that of the first
    sample at / beyond the level. state carries the armed flag and the last sample on to the
    next call (None: not armed)."""
    t = np.asarray(t, dtype=np.float64)
    x = np.asarray(x, dtype=np.float64)
    if not rising:
        x, level = -x, -level
    armed, pt, px = state if state is not None else (False, None, None)
    n = len(x)
    if n == 0:
        return np.empty(0), np.empty(0, np.int64), (armed, pt, px)
    s = np.zeros(n, np.int8)
    s[x < level - hyst] = -1
    s[x >= level] = 1
    s[~np.isfinite(x)] = 0
    nz = np.flatnonzero(s)
    seq = s[nz]
    prev = np.r_[np.int8(-1 if armed else 1), seq[:-1]]
    fire = nz[(seq == 1) & (prev == -1)]
    if len(seq):
        armed = bool(seq[-1] == -1)
    # interpolated crossing times: the sample before lies below the level
    x1, t1 = x[fire], t[fire]
    x0 = np.where(fire > 0, x[np.maximum(fire - 1, 0)], np.nan if px is None else px)
    t0 = np.where(fire > 0, t[np.maximum(fire - 1, 0)], np.nan if pt is None else pt)
    with np.errstate(invalid="ignore", divide="ignore"):
        frac = np.clip((level - x0) / (x1 - x0), 0.0, 1.0)
    times = np.where(np.isfinite(frac) & np.isfinite(t0), t0 + frac * (t1 - t0), t1)
    last = np.flatnonzero(np.isfinite(x))
    if len(last):
        pt, px = float(t[last[-1]]), float(x[last[-1]])
    return times, fire.astype(np.int64), (armed, pt, px)


def find_gaps(x, last=None, modulus=None):
    """Counter check: the indices i where x[i] is not the value before + 1, and their steps
    x[i] - x[i - 1] (modulo modulus: an n-bit counter wraps from its largest value to its
    smallest). last: the value before x[0] (None: x[0] is not checked). Returns (indices,
    steps, last value). A step of 3 means 2 samples are missing, 0 a repeated value."""
    x = np.asarray(x, dtype=np.float64)
    if not len(x):
        return np.empty(0, np.int64), np.empty(0), last
    prev = np.r_[np.nan if last is None else float(last), x[:-1]]
    d = x - prev
    if modulus:
        d = np.mod(d, modulus)
    bad = np.flatnonzero(np.isfinite(d) & (d != 1))
    return bad, d[bad], float(x[-1])


def gather(store, t0, t1, limit=LIMIT, blocks=BLOCKS):
    """([(times, raw rows)], approximate) of the samples from t0 to t1."""
    a, b = store.index_range(t0, t1)
    a = max(a, store.first)
    b = min(b, store.count)
    if b <= a:
        return [], False
    if b - a <= limit:
        pieces, approx = [(a, b)], False
    else:
        size = max(2, limit // blocks)
        starts = np.linspace(a, b - size, blocks).astype(np.int64)
        pieces, approx = [(int(s), int(s) + size) for s in starts], True
    out = []
    for s, e in pieces:
        rows = store.read(s, e)
        times = store.times(s, e)
        m = min(len(rows), len(times))      # a ring buffer may have moved on in between
        rows, times = rows[len(rows) - m:], times[len(times) - m:]
        keep = (times >= t0) & (times <= t1)
        if keep.any():
            out.append((times[keep], rows[keep]))
    return out, approx


def compute(segments, timed=False):
    """{key: value} of the scaled samples [(times, values)] (nan where there is none).
    timed: irregular samples, each weighted with the time until the next one."""
    out = {k: float("nan") for k, _ in QUANTITIES}
    segs = []
    for t, x in segments:
        ok = np.isfinite(x)
        if ok.any():
            segs.append((np.asarray(t, np.float64)[ok], np.asarray(x, np.float64)[ok]))
    if not segs:
        return out
    mn = min(float(x.min()) for _, x in segs)
    mx = max(float(x.max()) for _, x in segs)
    out.update(min=mn, max=mx, pkpk=mx - mn)

    def weights(t):
        if not timed or len(t) < 2:
            return np.ones(len(t))
        w = np.diff(t, append=t[-1])
        return w if w.sum() > 0 else np.ones(len(t))
    ws = [weights(t) for t, _ in segs]
    sw = sum(float(w.sum()) for w in ws)
    mean = sum(float(np.dot(w, x)) for w, (_, x) in zip(ws, segs)) / sw
    if abs(mean) <= 1e-12 * max(abs(mn), abs(mx)):
        mean = 0.0                      # rounding noise of a symmetric signal
    var = sum(float(np.dot(w, (x - mean) ** 2)) for w, (_, x) in zip(ws, segs)) / sw
    out.update(mean=mean, acrms=math.sqrt(max(var, 0.0)),
               rms=math.sqrt(max(var, 0.0) + mean * mean))
    if mx > mn:
        mid, hyst = (mn + mx) / 2, HYSTERESIS * (mx - mn)
        span = high = total = 0.0
        periods = 0
        for t, x in segs:
            et, ei, _ = find_edges(t, x, mid, True, hyst)
            if len(et) < 2:
                continue
            span += float(et[-1] - et[0])
            periods += len(et) - 1
            i0, i1 = int(ei[0]), int(ei[-1])
            dt = np.diff(t[i0:i1 + 1])
            above = x[i0:i1] >= mid
            high += float(dt[above].sum())
            total += float(dt.sum())
        if periods and span > 0:
            period = span / periods
            out.update(period=period, freq=1.0 / period)
            if total > 0:
                out["duty"] = high / total
    return out
