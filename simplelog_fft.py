"""
SimpleLog — amplitude spectrum of one channel (no Qt here).

spectrum   the spectrum of samples [(times, values)] as gathered by simplelog_measure.gather:
           one piece is transformed as a whole, several evenly spread pieces (a long range)
           are transformed one by one and their power is averaged. Time stamped samples are
           first resampled to an even grid at their mean rate.
peak       the highest line above DC, its frequency refined between the bins

The amplitude is that of a sine (peak value): a sine of amplitude A shows a line of height A
(with the flat-top window also between two bins; other windows lose up to 1.4 dB there).
"""
import math

import numpy as np

# (key, label) in the order they are listed
WINDOWS = (("rect", "Rectangular"), ("hann", "Hann"), ("hamming", "Hamming"),
           ("blackman", "Blackman-Harris"), ("flattop", "Flat top"))
WINDOW_LABELS = dict(WINDOWS)
LIMIT = 1 << 20                 # samples transformed at most
BLOCKS = 16                     # pieces a longer range is represented by (averaged)
MIN_SAMPLES = 8

_COEF = {                       # cosine sums: w = a0 - a1 cos + a2 cos 2 - a3 cos 3 + a4 cos 4
    "hann": (0.5, 0.5),
    "hamming": (0.54, 0.46),
    "blackman": (0.35875, 0.48829, 0.14128, 0.01168),
    "flattop": (0.21557895, 0.41663158, 0.277263158, 0.083578947, 0.006947368),
}


def window(name, n):
    """Window of n samples (periodic form, as for spectral analysis)."""
    if name not in _COEF or n < 2:
        return np.ones(n)
    k = 2 * np.pi * np.arange(n) / n
    w = np.zeros(n)
    for i, a in enumerate(_COEF[name]):
        w += (-1) ** i * a * np.cos(i * k)
    return w


def _fast_len(n):
    try:
        from scipy.fft import next_fast_len
        return next_fast_len(n, real=True)
    except ImportError:
        return n


def _amplitude(x, win, nfft):
    """|X| scaled to sine amplitude, for x already windowed by win."""
    spec = np.abs(np.fft.rfft(x, nfft)) * (2.0 / win.sum())
    spec[0] /= 2.0
    if nfft % 2 == 0:
        spec[-1] /= 2.0
    return spec


def _even(t, x, rate):
    """(values on an even grid, rate): time stamped samples are resampled at their mean rate
    (linear interpolation), fixed rate samples are used as they are."""
    if rate:
        return x, rate
    if len(t) < 2 or t[-1] <= t[0]:
        return x[:0], 0.0
    n = len(t)
    r = (n - 1) / (t[-1] - t[0])
    grid = t[0] + np.arange(n) / r
    return np.interp(grid, t, x), r


def spectrum(segments, rate=None, win="hann", remove_mean=False):
    """{"f", "amp", "rate", "n", "pieces", "df"} of the scaled samples [(times, values)], or
    None when there are too few. rate: the fixed sample rate (None: time stamped)."""
    pieces = []
    for t, x in segments:
        t = np.asarray(t, np.float64)
        x = np.asarray(x, np.float64)
        ok = np.isfinite(x)
        if not ok.all():
            if ok.sum() < MIN_SAMPLES:
                continue
            if rate:                # gaps: the value before is held
                idx = np.maximum.accumulate(np.where(ok, np.arange(len(x)), 0))
                x = x[idx]
                if not ok[0]:
                    x = x[np.argmax(ok):]
                    t = t[np.argmax(ok):]
            else:
                t, x = t[ok], x[ok]
        x, r = _even(t, x, rate)
        if len(x) >= MIN_SAMPLES and r > 0:
            pieces.append((x, r))
    if not pieces:
        return None
    n = min(len(x) for x, _ in pieces)
    r = float(np.mean([r for _, r in pieces])) if not rate else float(rate)
    w = window(win, n)
    nfft = _fast_len(n)
    power = None
    for x, _ in pieces:
        x = x[:n]
        if remove_mean:             # the mean as the window weighs it: no DC line at all
            x = x - float(np.dot(w, x)) / w.sum()
        a = _amplitude(x * w, w, nfft)
        power = a * a if power is None else power + a * a
    amp = np.sqrt(power / len(pieces))
    f = np.arange(len(amp)) * (r / nfft)
    return {"f": f, "amp": amp, "rate": r, "n": n, "pieces": len(pieces), "df": r / n}


def peak(spec):
    """(frequency, amplitude) of the highest line above DC, or None. The frequency is refined
    with a parabola through the three bins around it (on the log of the amplitude)."""
    if spec is None:
        return None
    a = spec["amp"]
    if len(a) < 3:
        return None
    lo = 1
    if a[0] >= a[1]:                    # skip the DC line and its leakage down the next bins
        while lo < len(a) - 1 and a[lo + 1] <= a[lo]:
            lo += 1
    i = lo + int(np.argmax(a[lo:]))
    if not a[i] > 0:
        return None
    f = spec["f"]
    df = f[1] - f[0]
    fi = f[i]
    if 0 < i < len(a) - 1 and a[i - 1] > 0 and a[i + 1] > 0:
        y0, y1, y2 = (math.log(a[k]) for k in (i - 1, i, i + 1))
        d = y0 - 2 * y1 + y2
        if d < 0:
            fi = f[i] + 0.5 * (y0 - y2) / d * df
    return float(fi), float(a[i])


def to_db(amp, floor=1e-15):
    """20 log10 of the amplitude (re 1 unit)."""
    return 20.0 * np.log10(np.maximum(amp, floor))
