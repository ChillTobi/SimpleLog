"""
simplelog_math.py — the math channel of SimpleLog.

M = op(A, B) × gain + offset, where A and B are the SCALED values of two channels (B may be a
constant) and op is +, −, × or ÷; or M = Butterworth low- / high-pass filter of A (1st, 2nd or
4th order; the 4th order runs as two 2nd-order sections, scipy's "sos" form).

The result (before the math gain / offset, so these can change without a recalculation) is kept
in a SampleStore of its own, with the same sample index as the data (a ring buffer of the same
length when the data are in one): it is calculated in a
background thread, block by block as data arrive, and from the beginning again whenever the
definition, the gain / offset of a source channel or the data in memory change. A filter keeps
its state between blocks and starts settled on the first value (no start-up step). With time
stamped data the result carries the same time stamps; filters need a fixed sample rate.
"""
import json, threading
from copy import deepcopy
from dataclasses import asdict

import numpy as np

from simplelog_core import SampleStore, MathConfig, MATH, math_dtype

try:
    from scipy import signal as _signal
    SCIPY_ERROR = ""
except Exception as _ex:                 # scipy missing: arithmetic works, filters do not
    _signal = None
    SCIPY_ERROR = (f"The filters need scipy ({type(_ex).__name__}: {_ex}). "
                   "Install it with: pip install scipy")


def design(m: MathConfig, rate):
    """Second-order sections of the Butterworth filter."""
    return _signal.butter(int(m.order), float(m.cutoff),
                          btype="low" if m.op == "lowpass" else "high",
                          fs=float(rate), output="sos")


def problem(m: MathConfig, rate, columns, timed=False):
    """Why the math channel cannot be calculated ("" = it can)."""
    if not m.enabled:
        return ""
    if not columns:
        return "No channel is enabled."
    if m.a not in columns:
        return f"A: CH{m.a + 1} is not enabled."
    if not m.is_filter() and m.b >= 0 and m.b not in columns:
        return f"B: CH{m.b + 1} is not enabled."
    if m.is_filter():
        if timed:
            return ("The filters need a fixed sample rate; they are not available with time "
                    "stamps on arrival.")
        if _signal is None:
            return SCIPY_ERROR
        if not 0 < m.cutoff < rate / 2:
            return (f"The cut-off frequency must be between 0 and {rate / 2:g} Hz "
                    f"(half the sample rate).")
    return ""


def formula(m: MathConfig):
    """Short text of the definition, e.g. 'M = (CH1 + CH2) × 2 + 0.5'."""
    a = f"CH{m.a + 1}"
    if m.is_filter():
        kind = "low-pass" if m.op == "lowpass" else "high-pass"
        nth = {1: "1st", 2: "2nd", 4: "4th"}.get(m.order, f"{m.order}th")
        core = f"{nth}-order {kind} ({a}, {m.cutoff:g} Hz)"
    else:
        b = f"{m.const:g}" if m.b < 0 else f"CH{m.b + 1}"
        core = f"{a} {'+−×÷'['add sub mul div'.split().index(m.op)]} {b}"
    if m.gain != 1:
        core = f"({core}) × {m.gain:g}"
    if m.offset:
        core += f" {'+' if m.offset > 0 else '−'} {abs(m.offset):g}"
    return f"M = {core}"


class MathEngine:
    BLOCK = 1 << 18                       # samples per calculation step

    def __init__(self, folder=None):
        self.store = SampleStore(1, folder)
        self.store.reset(1, 1.0, [MATH])
        self.error = ""
        self.done = 0                     # samples of the source calculated so far
        self.total = 0
        self._lock = threading.Lock()
        self._key = None
        self._gen = 0
        self._job = None
        self._quit = False
        self._wake = threading.Event()
        self._thread = threading.Thread(target=self._run, daemon=True, name="SimpleLog math")
        self._thread.start()

    def configure(self, m: MathConfig, cfg, src: SampleStore):
        """Called often from the GUI: starts the calculation again when anything it depends
        on has changed, else only wakes the worker for new data."""
        columns = list(src.channels) if src.count else list(cfg.enabled_channels())
        used = [m.a] + ([m.b] if not m.is_filter() and m.b >= 0 else [])
        dep = {"m": {k: v for k, v in asdict(m).items() if k not in ("name", "unit", "gain",
                                                                     "offset")},
               "src": [(cfg.channels[i].gain, cfg.channels[i].offset) for i in used
                       if 0 <= i < len(cfg.channels)],
               "store": id(src), "version": src.version, "rate": src.rate, "cols": columns,
               "timed": src.timed}
        key = json.dumps(dep, sort_keys=True, default=str)
        if key != self._key:
            with self._lock:
                self._key = key
                self._gen += 1
                self.error = problem(m, src.rate, columns, src.timed)
                ok = m.enabled and not self.error
                self._job = (deepcopy(m), deepcopy(cfg.channels), src, src.version) if ok else None
                # 32-bit results above 10 kS/s (4 MB/s at 1 MS/s), else 64-bit
                dtype = "<f8" if src.timed else math_dtype(src.rate)
                try:
                    self.store.reset(1, src.rate, [MATH], [dtype],
                                     capacity=src.capacity if ok else 0, timed=src.timed)
                except MemoryError:
                    self.error = "Not enough free RAM for the math channel."
                    self._job = None
                self.done = 0
        self.total = src.count
        self._wake.set()

    def busy(self):
        return self._job is not None and self.done < self.total

    def _run(self):
        sos = zi = None
        zi_gen = -1
        while not self._quit:
            self._wake.wait(0.2)
            self._wake.clear()
            while not self._quit:
                with self._lock:
                    job, gen, done = self._job, self._gen, self.done
                if job is None:
                    break
                m, chans, src, version = job
                n = src.count
                if src.version != version or done >= n:
                    break                 # new data (or a reset the GUI reports next tick)
                if zi_gen != gen:
                    sos = design(m, src.rate) if m.is_filter() else None
                    zi, zi_gen = None, gen
                skip = None
                with src.lock:
                    if src.version != version:
                        break
                    if done < src.first:
                        # a ring buffer has overwritten these samples: continue with the
                        # oldest ones, with a margin while new data push them out
                        margin = src.capacity // 50 if src.count > self.total else 0
                        done = skip = min(src.first + margin, src.count)
                    end = min(src.count, done + self.BLOCK)
                    rows = src.read(done, end)
                    times = src.times(done, end) if src.timed else None
                if skip is not None:
                    zi = None                       # the filter starts settled again
                    with self._lock:
                        if gen != self._gen:
                            continue
                        self.store.skip_to(skip)
                        self.done = skip
                if not len(rows):
                    break
                cols = src.channels
                ca = chans[m.a]
                a = rows[:, cols.index(m.a)] * ca.gain + ca.offset
                with np.errstate(all="ignore"):
                    if m.is_filter():
                        x = np.nan_to_num(a, nan=0.0, posinf=0.0, neginf=0.0)
                        if zi is None:
                            zi = _signal.sosfilt_zi(sos) * x[0]
                        res, zi = _signal.sosfilt(sos, x, zi=zi)
                    else:
                        if m.b < 0:
                            b = m.const
                        else:
                            cb = chans[m.b]
                            b = rows[:, cols.index(m.b)] * cb.gain + cb.offset
                        res = {"add": np.add, "sub": np.subtract, "mul": np.multiply,
                               "div": np.divide}[m.op](a, b)
                res = np.where(np.isfinite(res), res, np.nan)
                with self._lock:
                    if gen != self._gen or src.version != version:
                        continue          # the definition changed meanwhile: result is stale
                    self.store.append(res.reshape(-1, 1), times)
                    self.done = done + len(rows)

    def close(self):
        self._quit = True
        self._wake.set()
        self._thread.join(1.0)
        self.store.close()
