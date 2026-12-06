"""
simplelog_core.py — data side of SimpleLog (no GUI).

  SignalConfig / ChannelConfig   the signal configuration (interface, frame format, sample rate,
                                 channels); saved as JSON (.slcfg)
  FrameDecoder                   bytes from the interface -> rows of raw channel values (binary
                                 frames with optional sync bytes, or ASCII text lines)
  FrameEncoder                   the inverse (used by the Demo generator and the self test)
  SampleStore                    sample memory with a min/max pyramid, so a view of hours of data
                                 is drawn as fast as a view of a millisecond; "long record":
                                 disk-backed and unlimited, "scope": a ring buffer in RAM
  Recorder / read_recording      the .slog recording file

Time base: with a fixed sample rate, sample i lies at i / rate. With "time stamp on arrival" the
rate is not used: every sample carries the time at which it arrived (seconds since the start of
the data), stored with it as a further field "t".

Stored values are the RAW channel values as float64 (one column per enabled channel); gain and
offset are applied when values are shown or exported, so they can be changed at any time.
Integer values above 2**53 lose their lowest bits in float64 (display only).
"""
import io, json, os, math, struct, shutil, tempfile, threading, time, datetime, glob
from dataclasses import dataclass, field, asdict

import numpy as np

MAX_SAMPLE_RATE = 1_000_000       # samples per second (1 µs steps)
FAST_RATE = 10_000                # above: size limits per channel, acquisition in its own process
FAST_BITS = {1: 32, 2: 16}        # above FAST_RATE: bits per channel by number of channels,
FAST_BITS_MORE = 8                # 3 to 8 channels: 8 bit each
MAX_CHANNELS = 8
TIME_BASES = {"rate": "Fixed sample rate", "arrival": "Time stamp on arrival"}
MEMORY_MODES = {"disk": "Long record (on disk)", "scope": "Scope (ring buffer in RAM)"}
MB = 1 << 20
SCOPE_MB_DEFAULT = 256
SCOPE_MB_MIN, SCOPE_MB_MAX = 16, 8192
# CH1 … CH8: yellow, blue, green, red, orange, cyan, pink, lime
CHANNEL_COLORS = ("#ffe14d", "#3fa7ff", "#3ddc5a", "#ff4d4d",
                  "#ff9a3c", "#3fe6e0", "#ff70c8", "#b4f05a")
DATA_TYPES = ("int", "uint", "float", "double")
DELIMITERS = {"comma": b",", "semicolon": b";", "tab": b"\t", "space": None}
MATH = MAX_CHANNELS               # channel index of the math channel (after CH8)
OLD_MATH = 4                      # its index in settings / files written with 4 channels
MATH_COLOR = "#b36bff"            # violet
MATH_OPS = {"add": "A + B", "sub": "A − B", "mul": "A × B", "div": "A ÷ B",
            "lowpass": "Low-pass filter of A", "highpass": "High-pass filter of A"}
FILTER_ORDERS = {1: "1st order", 2: "2nd order", 4: "4th order"}


def max_bits(rate, n_channels, mode="disk"):
    """Largest size of one channel in bits at this sample rate with n enabled channels. The
    limits above FAST_RATE belong to the long record on disk; the scope ring buffer has none."""
    if rate <= FAST_RATE or mode == "scope":
        return 64
    return FAST_BITS.get(max(1, n_channels), FAST_BITS_MORE)


# ── configuration ────────────────────────────────────────────────────────────
@dataclass
class ChannelConfig:
    enabled: bool = True
    name: str = ""
    unit: str = "V"
    dtype: str = "int"          # int | uint | float | double
    bits: int = 16              # int / uint: 1..64; float is 32, double 64
    gain: float = 1.0           # physical value = raw * gain + offset
    offset: float = 0.0

    def bit_size(self):
        """Bits of the raw value."""
        if self.dtype == "float":
            return 32
        if self.dtype == "double":
            return 64
        return max(1, min(64, int(self.bits)))

    def nbytes(self):
        """Whole bytes the value needs (its field size in the byte aligned layout)."""
        return (self.bit_size() + 7) // 8

    def scale(self, raw):
        return raw * self.gain + self.offset


@dataclass
class MathConfig:
    """The math channel: M = op(A, B) × gain + offset, A / B are scaled channel values,
    B may be a constant; or a Butterworth low- / high-pass filter of A."""
    enabled: bool = False
    name: str = "MATH"
    unit: str = "V"
    op: str = "add"             # add | sub | mul | div | lowpass | highpass
    a: int = 0                  # channel index of A
    b: int = 1                  # channel index of B, -1 = constant
    const: float = 1.0
    order: int = 2              # filter order: 1, 2, 4 (4 = two 2nd-order sections)
    cutoff: float = 10.0        # filter cut-off frequency in Hz
    gain: float = 1.0
    offset: float = 0.0

    def is_filter(self):
        return self.op in ("lowpass", "highpass")

    def channel(self):
        """As a ChannelConfig (name, unit, gain, offset) for drawing and read-outs."""
        return ChannelConfig(self.enabled, self.name, self.unit, "double", 64, self.gain,
                             self.offset)

    @classmethod
    def from_dict(cls, d):
        m = cls()
        for k, v in (d or {}).items():
            if k in cls.__dataclass_fields__:
                setattr(m, k, type(getattr(m, k))(v))
        if m.op not in MATH_OPS:
            m.op = "add"
        if m.order not in FILTER_ORDERS:
            m.order = 2
        return m


@dataclass
class SignalConfig:
    source: str = "com"                     # com | ftdi | demo (debugging)
    # COM port
    com_port: str = ""
    com_baud: int = 921600
    com_databits: int = 8
    com_parity: str = "N"                   # N E O M S
    com_stopbits: float = 1.0
    # FTDI D2XX
    ftdi_serial: str = ""                   # serial number ("" = first device)
    ftdi_baud: int = 3_000_000
    ftdi_mode: str = "uart"                 # uart | fifo245 | syncfifo
    ftdi_latency_ms: int = 2
    # frame format
    encoding: str = "binary"                # binary | ascii
    sync_hex: str = "AA 55"                 # binary: sync bytes in front of each frame ("" = none)
    end_hex: str = ""                       # binary: end bytes behind each frame ("" = none)
    byte_order: str = "little"              # little | big
    delimiter: str = "comma"                # ascii: comma | semicolon | tab | space
    # binary: False (default) = values packed bit by bit without gaps, the frame ends on a whole
    # byte (5 bit + 3 bit = 1 byte); True = every value takes whole bytes of its own (the bits
    # right aligned, unused upper bits are ignored)
    byte_aligned: bool = False
    # trigger: one byte sent to the device to request a frame
    trigger_mode: str = "off"               # off | manual (button / T) | frame (after each frame)
    trigger_hex: str = "41"                 # the single byte sent ('A')
    # sampling
    # "rate": the samples are 1 / sample_rate apart; "arrival": the sample rate is not used,
    # every sample gets the time at which it arrived
    time_base: str = "rate"
    sample_rate: float = 1000.0             # samples / s, at most MAX_SAMPLE_RATE
    # sample memory: "disk" keeps everything; "scope" reserves scope_mb of RAM as a ring
    # buffer, in which the newest samples overwrite the oldest
    memory_mode: str = "disk"
    scope_mb: int = SCOPE_MB_DEFAULT
    # gap check: a channel the device counts up by 1 per frame (-1 = none); where it jumps,
    # samples were lost (or repeated) on the way
    counter_channel: int = -1
    gap_stop: bool = True                   # a gap stops the acquisition (and a recording)
    channels: list = field(default_factory=lambda: [
        ChannelConfig(True, "CH1", "V", "int", 16, 1.0, 0.0),
        ChannelConfig(True, "CH2", "V", "int", 16, 1.0, 0.0),
        *[ChannelConfig(False, f"CH{i + 1}", "V", "int", 16, 1.0, 0.0)
          for i in range(2, MAX_CHANNELS)]])
    math: MathConfig = field(default_factory=MathConfig)

    # -- helpers --
    @property
    def timed(self):
        """Samples are time stamped on arrival."""
        return self.time_base == "arrival"

    @property
    def fast(self):
        """A fixed sample rate above FAST_RATE."""
        return not self.timed and self.sample_rate > FAST_RATE

    def scope_budget(self):
        """Bytes of RAM reserved for the ring buffer (0 = long record on disk)."""
        return int(self.scope_mb) * MB if self.memory_mode == "scope" else 0

    def math_sample_bytes(self):
        """Bytes per sample the math channel adds (0 while it is off)."""
        if not self.math.enabled:
            return 0
        if self.timed:                          # the result and its own copy of the time stamp
            return 16
        return np.dtype(math_dtype(self.sample_rate)).itemsize

    def scope_samples(self):
        """Record length of the ring buffer in samples."""
        return ring_capacity(int(self.scope_mb) * MB,
                             record_dtype(store_dtypes(self), self.timed).itemsize,
                             self.math_sample_bytes())

    def enabled_channels(self):
        """Indices (0..7) of the channels that are part of the frame."""
        return [i for i, c in enumerate(self.channels) if c.enabled]

    def bit_positions(self):
        """Where each enabled channel sits in the data bytes (sync bytes not counted):
        [(channel index, "byte 0 bit 4…0")]. Bit 7 is the most significant bit of a byte."""
        out, off = [], 0
        big = self.byte_order == "big"
        for i in self.enabled_channels():
            c = self.channels[i]
            w = c.nbytes() * 8 if self.byte_aligned else c.bit_size()
            first, last = off, off + w - 1          # positions in the bit stream
            off += w
            b0, b1 = first // 8, last // 8
            if first % 8 == 0 and w % 8 == 0:       # whole bytes
                out.append((i, f"byte {b0}" if b0 == b1 else f"bytes {b0}…{b1}"))
                continue
            if big:                                 # the stream fills each byte from bit 7 down
                top, bottom = (b0, 7 - first % 8), (b1, 7 - last % 8)
            else:                                   # the stream fills each byte from bit 0 up
                top, bottom = (b1, last % 8), (b0, first % 8)
            if b0 == b1:
                bits = f"bit {top[1]}" if w == 1 else f"bits {top[1]}…{bottom[1]}"
                out.append((i, f"byte {b0} {bits}"))
            else:                                   # from the highest to the lowest value bit
                out.append((i, f"byte {top[0]} bit {top[1]} down to byte {bottom[0]} "
                               f"bit {bottom[1]}"))
        return out

    def sync_bytes(self):
        return parse_hex(self.sync_hex)

    def end_bytes(self):
        return parse_hex(self.end_hex)

    def frame_bytes(self):
        """Bytes of one binary frame (sync + values + end), or an estimate for ASCII lines."""
        chans = [self.channels[i] for i in self.enabled_channels()]
        if self.encoding == "ascii":
            return sum(10 for _ in chans) + 1        # ~9 characters + delimiter per value
        return len(self.sync_bytes()) + self.data_bytes() + len(self.end_bytes())

    def data_bytes(self):
        """Bytes of the values of one binary frame (without sync bytes)."""
        chans = [self.channels[i] for i in self.enabled_channels()]
        if not self.byte_aligned:
            return (sum(c.bit_size() for c in chans) + 7) // 8
        return sum(c.nbytes() for c in chans)

    def to_dict(self):
        return asdict(self)

    @classmethod
    def from_dict(cls, d):
        cfg = cls()
        names = set(cls.__dataclass_fields__)
        for k, v in (d or {}).items():
            if k == "math":
                cfg.math = MathConfig.from_dict(v)
            elif k in names and k != "channels":
                setattr(cfg, k, type(getattr(cfg, k))(v) if getattr(cfg, k) is not None else v)
        chans = (d or {}).get("channels")
        if chans:
            cn = set(ChannelConfig.__dataclass_fields__)
            out = []
            for i in range(MAX_CHANNELS):
                c = ChannelConfig(name=f"CH{i + 1}", enabled=False)
                if i < len(chans):
                    for k, v in chans[i].items():
                        if k in cn:
                            setattr(c, k, type(getattr(c, k))(v))
                out.append(c)
            cfg.channels = out
        cfg.sample_rate = min(max(float(cfg.sample_rate), 0.001), MAX_SAMPLE_RATE)
        if cfg.time_base not in TIME_BASES:
            cfg.time_base = "rate"
        if cfg.memory_mode not in MEMORY_MODES:
            cfg.memory_mode = "disk"
        cfg.scope_mb = min(max(int(cfg.scope_mb), SCOPE_MB_MIN), SCOPE_MB_MAX)
        if not -1 <= cfg.counter_channel < MAX_CHANNELS:
            cfg.counter_channel = -1
        return cfg

    def counter_modulus(self):
        """The counter channel's wrap: 2 ** bits for an integer in a binary frame, None
        (no wrap known) for float values and ASCII lines."""
        c = self.channels[self.counter_channel]
        if self.encoding == "ascii" or c.dtype in ("float", "double"):
            return None
        return 2.0 ** c.bit_size()

    def save(self, path):
        with open(path, "w", encoding="utf-8") as f:
            json.dump({"format": "SimpleLog signal configuration", "version": 1,
                       **self.to_dict()}, f, indent=2)

    @classmethod
    def load(cls, path):
        with open(path, "r", encoding="utf-8") as f:
            return cls.from_dict(json.load(f))

    def validate(self):
        """List of problems that prevent an acquisition (empty = ok)."""
        problems = []
        if not self.enabled_channels():
            problems.append("No channel is enabled.")
        if not self.timed and not 0 < self.sample_rate <= MAX_SAMPLE_RATE:
            problems.append(f"The sample rate must be between 0 and {MAX_SAMPLE_RATE} S/s.")
        if self.encoding == "binary":
            try:
                parse_hex(self.sync_hex)
            except ValueError as ex:
                problems.append(f"Sync bytes: {ex}")
        try:
            parse_hex(self.end_hex)
        except ValueError as ex:
            problems.append(f"End bytes: {ex}")
        if self.fast:
            if self.encoding == "ascii":
                problems.append(f"ASCII lines work up to {FAST_RATE:,} S/s; use binary frames.")
            if self.trigger_mode == "frame":
                problems.append(f"'Every frame' triggering works up to {FAST_RATE:,} S/s (one "
                                "USB round trip per sample); set the trigger to Off.")
            chans = self.enabled_channels()
            limit = max_bits(self.sample_rate, len(chans), self.memory_mode)
            for i in chans:
                if self.channels[i].bit_size() > limit:
                    problems.append(f"CH{i + 1}: above {FAST_RATE:,} S/s, {len(chans)} channel(s) "
                                    f"allow {limit} bit each in a long record (set: "
                                    f"{self.channels[i].bit_size()}). The scope memory has no "
                                    "such limit.")
        if self.trigger_mode not in ("off", "manual", "frame"):
            problems.append(f"Unknown trigger mode '{self.trigger_mode}'.")
        try:
            if len(parse_hex(self.trigger_hex)) != 1:
                problems.append("Trigger byte: enter exactly one byte, e.g. '41'.")
        except ValueError as ex:
            problems.append(f"Trigger byte: {ex}")
        return problems


def parse_hex(text):
    """'AA 55' / 'AA55' / '0xAA,0x55' -> b'\\xaa\\x55'."""
    t = (text or "").replace(",", " ").replace(";", " ")
    parts = []
    for tok in t.split():
        tok = tok[2:] if tok.lower().startswith("0x") else tok
        if len(tok) % 2:
            raise ValueError(f"'{tok}' is not a whole number of hex bytes")
        parts.append(tok)
    try:
        return bytes.fromhex("".join(parts))
    except ValueError:
        raise ValueError(f"'{text}' is not hexadecimal") from None


# ── frame decoding / encoding ────────────────────────────────────────────────
# A raw field is first read as an unsigned 64-bit pattern, then interpreted by its type.
def _read_bytes(block, big):
    """(n, k<=8) bytes of one byte aligned field -> uint64 patterns."""
    full = np.zeros((len(block), 8), dtype=np.uint8)
    full[:, :block.shape[1]] = block[:, ::-1] if big else block
    return full.view("<u8").ravel()


def _read_bits(bits, off, width, big):
    """Bits off … off+width of every unpacked frame -> uint64 patterns. Little endian: the
    stream is filled LSB first; big endian: MSB first."""
    full = np.zeros((len(bits), 64), dtype=np.uint8)
    if big:
        full[:, 64 - width:] = bits[:, off:off + width]
        return np.packbits(full, axis=1).view(">u8").ravel().astype(np.uint64)
    full[:, :width] = bits[:, off:off + width]
    return np.packbits(full, axis=1, bitorder="little").view("<u8").ravel().astype(np.uint64)


def _mask(width):
    return np.uint64((1 << width) - 1)


def _pattern_to_value(u, ch):
    """uint64 patterns -> float64 values of the channel type."""
    if ch.dtype == "float":
        return u.astype(np.uint32).view(np.float32).astype(np.float64)
    if ch.dtype == "double":
        return u.view(np.float64).copy()
    w = ch.bit_size()
    u = u & _mask(w)                                    # unused upper bits are ignored
    if ch.dtype == "uint":
        return u.astype(np.float64)
    if w == 64:
        return u.view(np.int64).astype(np.float64)
    sign = np.uint64(1 << (w - 1))                      # sign extension from bit w-1
    return ((u ^ sign).astype(np.int64) - np.int64(1 << (w - 1))).astype(np.float64)


def _value_to_pattern(col, ch):
    """float64 values -> uint64 patterns (Demo generator, tests)."""
    if ch.dtype == "float":
        return np.ascontiguousarray(col, dtype=np.float32).view(np.uint32).astype(np.uint64)
    if ch.dtype == "double":
        return np.ascontiguousarray(col, dtype=np.float64).view(np.uint64).copy()
    v = np.round(col)
    if ch.dtype == "uint":
        return v.astype(np.uint64) & _mask(ch.bit_size())
    return v.astype(np.int64).view(np.uint64) & _mask(ch.bit_size())


class FrameDecoder:
    """Turns the byte stream into rows of raw values (one column per enabled channel)."""

    def __init__(self, cfg: SignalConfig):
        self.cfg = cfg
        self.chans = [cfg.channels[i] for i in cfg.enabled_channels()]
        self.ascii = cfg.encoding == "ascii"
        self.buf = bytearray()
        self.dropped_bytes = 0          # bytes skipped while searching the sync bytes
        self.bad_lines = 0              # ASCII lines that could not be read
        self.frames = 0
        self._tail = bytearray()        # the latest received bytes (frame length check)
        # time stamps: which part of the byte stream arrived when (only when feed gets a time)
        self.times = np.empty(0)        # arrival time of every row feed / flush returned last
        self._total = 0                 # bytes ever received
        self._mark_end = []             # stream position behind each received piece
        self._mark_time = []            # and the time at which it arrived
        self._ends = []                 # stream positions behind the frames just decoded
        if not self.ascii:
            self.sync = cfg.sync_bytes()
            self.end = cfg.end_bytes()
            self.packed = not cfg.byte_aligned
            self.big = cfg.byte_order == "big"
            self.data_len = cfg.data_bytes()
            self.frame_len = len(self.sync) + self.data_len + len(self.end)
            self._locked = False        # the buffer starts at a frame (found by the markers)
            self._confirmed = False     # … and a frame there was followed by a good one
        else:
            self.delim = DELIMITERS.get(cfg.delimiter, b",")
            # what ends a line: the end bytes, else a line feed (a CR before it is stripped)
            self.term = cfg.end_bytes() or b"\n"

    def feed(self, data, stamp=None):
        """Append received bytes; returns an (n, channels) float64 array (n may be 0).
        stamp: the time at which the bytes arrived; self.times then holds for every returned
        row the time at which its LAST byte arrived (a frame may be returned later, once its
        successor shows that it is complete)."""
        if data:
            self.buf += data
            self._tail += data[-4096:]
            del self._tail[:-4096]
            self._total += len(data)
            if stamp is not None:
                self._mark_end.append(self._total)
                self._mark_time.append(stamp)
        self._ends = []
        self.times = np.empty(0)
        rows = self._feed_ascii() if self.ascii else self._feed_binary()
        self.frames += len(rows)
        self._stamp_rows()
        return rows

    def _stamp_rows(self):
        """self.times from the stream positions of the frames, then forget the old pieces."""
        if not self._mark_end:
            return
        if self._ends:
            ends = np.concatenate(self._ends)
            i = np.searchsorted(self._mark_end, ends, side="left")
            self.times = np.asarray(self._mark_time)[np.minimum(i, len(self._mark_end) - 1)]
        else:
            self.times = np.empty(0)
        # pieces that lie completely before what is still in the buffer are done
        done = int(np.searchsorted(self._mark_end, self._total - len(self.buf), side="right"))
        del self._mark_end[:done]
        del self._mark_time[:done]

    def flush(self):
        """Call when the line has gone quiet: a complete frame still waiting for the next sync
        is decoded now (a triggered device sends nothing more until the next trigger)."""
        if not self.ascii and self.sync and len(self.buf) == self.frame_len \
                and self.buf.startswith(self.sync) and self.buf.endswith(self.end):
            rows = self._decode(bytes(self.buf), 1)
            self._ends = [np.array([self._total])]
            self.buf.clear()
            self.frames += 1
            self._stamp_rows()
            return rows
        self.times = np.empty(0)
        return np.empty((0, len(self.chans)))

    def received_frame_len(self):
        """Most frequent distance between the sync bytes (or the end bytes) in the latest data,
        or None. It differs from frame_len when the channel types / sizes do not match what the
        device sends."""
        if self.ascii:
            return None
        mark = self.sync or self.end
        if not mark:
            return None
        parts = bytes(self._tail).split(mark)[1:-1]           # complete mark-to-mark pieces
        if len(parts) < 3:
            return None
        lengths = [len(p) + len(mark) for p in parts]
        best = max(set(lengths), key=lengths.count)
        return best if lengths.count(best) >= 0.6 * len(lengths) else None

    # binary frames
    def _decode(self, raw_bytes, n):
        frames = np.frombuffer(raw_bytes, dtype=np.uint8,
                               count=n * self.frame_len).reshape(n, self.frame_len)
        data = frames[:, len(self.sync):]
        out = np.empty((n, len(self.chans)), dtype=np.float64)
        # packed values that all fill whole bytes lie where byte aligned ones would: no need
        # to unpack single bits then
        packed = self.packed and any(ch.bit_size() % 8 for ch in self.chans)
        if packed:
            bits = np.unpackbits(data, axis=1, bitorder="big" if self.big else "little")
        off = 0                                     # bits (packed) or bytes
        for k, ch in enumerate(self.chans):
            if packed:
                u = _read_bits(bits, off, ch.bit_size(), self.big)
                off += ch.bit_size()
            else:
                nb = ch.nbytes()
                if nb in (1, 2, 4, 8):          # numpy reads these straight out of the frames
                    u = np.ndarray(n, dtype=f"{'>' if self.big else '<'}u{nb}", buffer=raw_bytes,
                                   offset=len(self.sync) + off,
                                   strides=(self.frame_len,)).astype(np.uint64)
                else:
                    u = _read_bytes(data[:, off:off + nb], self.big)
                off += nb
            out[:, k] = _pattern_to_value(u, ch)
        return out

    def _feed_binary(self):
        L = self.frame_len
        buf = self.buf
        empty = np.empty((0, len(self.chans)))
        if not self.sync and not self.end:          # no markers: cut the stream into frames
            n = len(buf) // L
            if not n:
                return empty
            rows = self._decode(bytes(buf[:n * L]), n)
            if self._mark_end:
                self._ends.append(self._total - len(buf) + L * np.arange(1, n + 1))
            del buf[:n * L]
            return rows
        S, E = len(self.sync), len(self.end)
        sync_arr = np.frombuffer(self.sync, dtype=np.uint8)
        end_arr = np.frombuffer(self.end, dtype=np.uint8)
        # the marker searched for to find the frame grid: the sync bytes (a frame starts with
        # them), or without them the end bytes (a frame starts right behind them)
        mark = self.sync or self.end
        parts = []
        while True:
            if not self._locked:
                i = buf.find(mark)
                if i < 0:                               # keep a possible partial marker
                    keep = len(mark) - 1
                    if len(buf) > keep:
                        self.dropped_bytes += len(buf) - keep
                        del buf[:len(buf) - keep]
                    break
                start = i if S else i + E
                if start:
                    self.dropped_bytes += start
                    del buf[:start]
                self._locked = True
            complete = len(buf) // L
            n = min(complete, 16384)        # bounded, so resynchronising stays fast
            if not n:
                break
            chunk = bytes(buf[:n * L])
            frames = np.frombuffer(chunk, dtype=np.uint8).reshape(n, L)
            ok = np.ones(n, dtype=bool)
            if S:
                ok &= np.all(frames[:, :S] == sync_arr, axis=1)
            if E:
                ok &= np.all(frames[:, L - E:] == end_arr, axis=1)
            bad = np.flatnonzero(~ok)
            k = int(bad[0]) if len(bad) else n
            # a frame is trusted when the next frame checks out as well (the last complete frame
            # waits for its successor). With end bytes, once the grid has been confirmed so, a
            # frame's own end bytes are enough (a triggered frame need not wait for the next)
            good = k if E and self._confirmed else k - 1
            if good > 0:
                self._confirmed = True
                parts.append(self._decode(chunk[:good * L], good))
                if self._mark_end:
                    self._ends.append(self._total - len(buf) + L * np.arange(1, good + 1))
                del buf[:good * L]
            if k < n:                                   # lost the frame grid: search again
                del buf[:1]
                self.dropped_bytes += 1
                self._locked = self._confirmed = False
                continue
            if n < complete or (E and 0 < good < k):    # just confirmed: the waiting frame too
                continue
            break
        return np.concatenate(parts) if parts else empty

    # ASCII lines
    def _feed_ascii(self):
        buf = self.buf
        term = self.term
        T = len(term)
        end = buf.rfind(term)
        nch = len(self.chans)
        if end < 0:
            if len(buf) > 65536:                        # no line end at all: garbage
                self.bad_lines += 1
                buf.clear()
            return np.empty((0, nch))
        block = bytes(buf[:end])
        pos = self._total - len(buf)                # stream position of the block
        del buf[:end + T]
        rows, ends = [], []
        for line in block.split(term):
            pos += len(line) + T
            line = line.strip()
            if not line:
                continue
            fields = line.split(self.delim) if self.delim else line.split()
            if len(fields) < nch:
                self.bad_lines += 1
                continue
            try:
                rows.append([float(x) for x in fields[:nch]])
            except ValueError:
                self.bad_lines += 1
            else:
                ends.append(pos)
        if self._mark_end and ends:
            self._ends.append(np.array(ends))
        return np.asarray(rows, dtype=np.float64).reshape(-1, nch)


class FrameEncoder:
    """Rows of raw values -> bytes in the configured frame format (Demo generator, tests)."""

    def __init__(self, cfg: SignalConfig):
        self.dec = FrameDecoder(cfg)
        self.cfg = cfg

    def encode(self, rows):
        d = self.dec
        rows = np.asarray(rows, dtype=np.float64)
        if d.ascii:
            sep = (d.delim or b" ").decode()
            out = []
            for r in rows:
                vals = []
                for k, ch in enumerate(d.chans):
                    vals.append(f"{r[k]:.7g}" if ch.dtype in ("float", "double") else str(int(r[k])))
                out.append(sep.join(vals))
            term = d.term.decode("latin-1")
            return (term.join(out) + term).encode("latin-1") if out else b""
        n = len(rows)
        frames = np.zeros((n, d.frame_len), dtype=np.uint8)
        S = len(d.sync)
        if S:
            frames[:, :S] = np.frombuffer(d.sync, dtype=np.uint8)
        if d.packed:
            bits = np.zeros((n, d.data_len * 8), dtype=np.uint8)
        off = 0
        for k, ch in enumerate(d.chans):
            u = _value_to_pattern(rows[:, k], ch)
            if d.packed:
                w = ch.bit_size()
                if d.big:
                    b8 = u.astype(">u8").view(np.uint8).reshape(n, 8)
                    bits[:, off:off + w] = np.unpackbits(b8, axis=1)[:, 64 - w:]
                else:
                    b8 = u.astype("<u8").view(np.uint8).reshape(n, 8)
                    bits[:, off:off + w] = np.unpackbits(b8, axis=1, bitorder="little")[:, :w]
                off += w
            else:
                nb = ch.nbytes()
                b8 = u.astype("<u8").view(np.uint8).reshape(n, 8)[:, :nb]
                frames[:, S + off:S + off + nb] = b8[:, ::-1] if d.big else b8
                off += nb
        if d.packed:
            frames[:, S:S + d.data_len] = np.packbits(bits, axis=1,
                                                       bitorder="big" if d.big else "little")
        if d.end:
            frames[:, d.frame_len - len(d.end):] = np.frombuffer(d.end, dtype=np.uint8)
        return frames.tobytes()


def demo_counter(ch, first, n):
    """A frame counter as a device would send it: first, first + 1, … wrapping at the
    channel's bit size (a signed counter from its largest value to its smallest)."""
    idx = np.arange(first, first + n, dtype=np.float64)
    if ch.dtype in ("float", "double"):
        return idx
    full = 2.0 ** ch.bit_size()
    v = np.mod(idx, full)
    if ch.dtype == "int":
        v = np.where(v >= full / 2, v - full, v)
    return v


def demo_rows(cfg, start, n, counter_start=None):
    """n demo samples starting at sample index start (raw values of the enabled channels).
    The gap check's counter channel counts the frames, from counter_start (default: start)."""
    rate = cfg.sample_rate
    t = (start + np.arange(n)) / rate
    f0 = max(rate / 200.0, 0.05)                    # 200 samples per period
    cols = []
    for k, i in enumerate(cfg.enabled_channels()):
        ch = cfg.channels[i]
        if i == cfg.counter_channel:
            cols.append(demo_counter(ch, start if counter_start is None else counter_start, n))
            continue
        if ch.dtype in ("float", "double"):
            amp, mid = 1.0 + i, 0.0
        else:
            bits = min(ch.bit_size(), 16)
            full = 2.0 ** bits
            amp = 0.4 * full                        # 80 % of the range
            mid = 0.0 if ch.dtype == "int" else full / 2
        ph = 2 * np.pi * f0 * t
        if i == 0:
            w = np.sin(ph) + 0.15 * np.sin(7 * ph)
        elif i == 1:
            w = np.sign(np.sin(ph / 3))
        elif i == 2:
            w = 2 * np.abs(2 * ((t * f0 / 2) % 1) - 1) - 1
        elif i == 3:
            w = 0.6 * np.sin(ph / 10) + 0.2 * np.random.standard_normal(n)
        elif i == 4:                                # sawtooth
            w = 2 * ((t * f0 / 2) % 1) - 1
        elif i == 5:                                # slow cosine
            w = np.cos(ph / 4)
        elif i == 6:                                # pulses, 20 % duty
            w = np.where((t * f0 / 4) % 1 < 0.2, 1.0, -1.0)
        else:                                       # amplitude modulated sine
            w = np.sin(3 * ph) * (0.55 + 0.45 * np.sin(ph / 8))
        cols.append(mid + amp * w / 1.2)
    rows = np.stack(cols, axis=1) if cols else np.empty((n, 0))
    for k, i in enumerate(cfg.enabled_channels()):
        ch = cfg.channels[i]
        if ch.dtype not in ("float", "double"):
            bits = min(ch.bit_size(), 53)               # the noise must not wrap around
            lo = -2.0 ** (bits - 1) if ch.dtype == "int" else 0.0
            hi = 2.0 ** (bits - 1) - 1 if ch.dtype == "int" else 2.0 ** bits - 1
            rows[:, k] = np.clip(np.round(rows[:, k]), lo, hi)
    return rows


# samples after which the demo signals repeat (above FAST_RATE): a whole number of periods of
# every demo signal, and of an 8-bit counter, so neither jumps where the block repeats (a
# larger counter does, every 96,000 samples: a demo gap, not a real one)
DEMO_PERIOD = 96_000


def demo_block(cfg):
    """One period of the demo signals, always the same (the noise too), so a test can check
    every sample of a fast demo acquisition: sample i == demo_block(cfg)[i % DEMO_PERIOD]."""
    state = np.random.get_state()
    np.random.seed(1234)
    try:
        return demo_rows(cfg, 0, DEMO_PERIOD)
    finally:
        np.random.set_state(state)


# ── sample types ─────────────────────────────────────────────────────────────
def store_type(ch, ascii_=False):
    """numpy type a raw value of this channel is stored as: the smallest that holds it (ASCII
    lines may carry any number, so they stay 64-bit floats)."""
    if ascii_ or ch.dtype == "double":
        return "<f8"
    if ch.dtype == "float":
        return "<f4"
    bits = ch.bit_size()
    size = 1 if bits <= 8 else 2 if bits <= 16 else 4 if bits <= 32 else 8
    return f"<{'i' if ch.dtype == 'int' else 'u'}{size}"


def store_dtypes(cfg):
    """Storage types of the enabled channels, one per column."""
    return [np.dtype(store_type(cfg.channels[i], cfg.encoding == "ascii")).str
            for i in cfg.enabled_channels()]


def math_dtype(rate):
    """The math result is kept as 32-bit float above FAST_RATE, else as 64-bit float."""
    return "<f4" if rate > FAST_RATE else "<f8"


def record_dtype(dtypes, timed=False):
    """One stored sample: the columns packed without gaps; timed: the time stamp "t" (seconds,
    float64) comes first."""
    fields = [("t", "<f8")] if timed else []
    return np.dtype(fields + [(f"c{j}", t) for j, t in enumerate(dtypes)])


def value_names(dtype):
    """The channel fields of a record type (without the time stamp)."""
    return [n for n in dtype.names if n != "t"]


def pack_rows(rows, dtype, times=None):
    """(n, nch) float64 values -> records of the storage type; times: their time stamps."""
    rec = np.empty(len(rows), dtype=dtype)
    if "t" in dtype.names:
        rec["t"] = times
    for j, name in enumerate(value_names(dtype)):
        col = rows[:, j]
        t = dtype.fields[name][0]
        if t.kind in "iu" and t.itemsize == 8:      # float64 can round up past the 64-bit range
            top = 9223372036854774784.0 if t.kind == "i" else 18446744073709549568.0
            col = np.clip(col, -9223372036854775808.0 if t.kind == "i" else 0.0, top)
        rec[name] = col
    return rec


def unpack_records(rec):
    """records -> (n, nch) float64 values (without the time stamps)."""
    names = value_names(rec.dtype)
    out = np.empty((len(rec), len(names)))
    for j, name in enumerate(names):
        out[:, j] = rec[name]
    return out


# ── sample store ─────────────────────────────────────────────────────────────
class _Grow:
    """Growable record array in RAM, built from fixed blocks (growing never copies)."""
    BLOCK = 1 << 16

    def __init__(self, dtype):
        self.dtype = dtype
        self.blocks = []
        self.n = 0

    def append(self, rec):
        pos = 0
        while pos < len(rec):
            bi, off = divmod(self.n, self.BLOCK)
            if bi >= len(self.blocks):
                self.blocks.append(np.empty(self.BLOCK, dtype=self.dtype))
            k = min(self.BLOCK - off, len(rec) - pos)
            self.blocks[bi][off:off + k] = rec[pos:pos + k]
            pos += k
            self.n += k

    def view(self, a, b):
        b = min(b, self.n)
        parts = []
        while a < b:
            bi, off = divmod(a, self.BLOCK)
            k = min(self.BLOCK - off, b - a)
            parts.append(self.blocks[bi][off:off + k])
            a += k
        if not parts:
            return np.empty(0, dtype=self.dtype)
        return parts[0] if len(parts) == 1 else np.concatenate(parts)

    def nbytes(self):
        return len(self.blocks) * self.BLOCK * self.dtype.itemsize


class _Ring:
    """Record array of fixed size in RAM, addressed with ever increasing indices: it holds
    the records [n - size, n). All of its memory is claimed when it is made."""

    def __init__(self, dtype, size):
        self.dtype = dtype
        self.size = int(size)
        raw = np.empty(self.size * dtype.itemsize, dtype=np.uint8)
        raw[:] = 0                              # touch every page: reserved now, not later
        self.buf = raw.view(dtype)
        self.n = 0

    def append(self, rec):
        k = len(rec)
        if k > self.size:
            self.n += k - self.size
            rec, k = rec[-self.size:], self.size
        i = self.n % self.size
        first = min(k, self.size - i)
        self.buf[i:i + first] = rec[:first]
        if k > first:
            self.buf[:k - first] = rec[first:]
        self.n += k

    def view(self, a, b):
        """Records [a, b) that are still held; may be a view into the buffer."""
        a = max(a, self.n - self.size, 0)
        b = min(b, self.n)
        if a >= b:
            return np.empty(0, dtype=self.dtype)
        i, k = a % self.size, b - a
        if i + k <= self.size:
            return self.buf[i:i + k]
        return np.concatenate([self.buf[i:], self.buf[:i + k - self.size]])

    def nbytes(self):
        return self.size * self.dtype.itemsize


_LEVEL_SPARE = 66           # blocks a pyramid level of the ring holds beyond the ring's length


def ring_capacity(budget, record_bytes, extra_bytes=0):
    """Samples that fit into budget bytes of RAM, with the min/max pyramid over them;
    extra_bytes: further bytes per sample that need the same (the math channel)."""
    per = (record_bytes + extra_bytes) * (1 + sum(2 / f for f in SampleStore.FACTORS))
    spare = len(SampleStore.FACTORS) * 2 * _LEVEL_SPARE * (record_bytes + extra_bytes)
    return max(1024, int((budget - spare) / per))


def _reduce_blocks(rec, ratio, ufunc, dtype):
    """One min (fmin) or max (fmax) record per ratio records."""
    out = np.empty(len(rec) // ratio, dtype=dtype)
    for name in dtype.names:
        out[name] = ufunc.reduce(rec[name].reshape(-1, ratio), axis=1)
    return out


def _cleanup_stale_buffers():
    """Remove buffer folders left behind by a crashed session (Windows only: there the files
    of a running instance are open and cannot be deleted, so live buffers are safe)."""
    if os.name != "nt":
        return
    for d in glob.glob(os.path.join(tempfile.gettempdir(), "simplelog_buffer_*")):
        try:
            if time.time() - os.path.getmtime(d) > 3600:
                shutil.rmtree(d, ignore_errors=False)
        except OSError:
            pass


class SampleStore:
    """Sample memory. Every value is stored in its own size (8 bit data take 1 byte). Two
    kinds, chosen by reset():

    long record (capacity 0): memory-mapped chunk files in a temporary folder (the OS keeps
    the recent part in RAM); the length is limited by free disk space only: 4 x 8 bit at
    1 MS/s = 14.4 GB per hour.

    scope (capacity > 0): a ring buffer of that many samples in RAM; new samples overwrite
    the oldest. Sample indices keep counting: the samples [first, count) are held.

    A min/max pyramid (blocks of 64, 4096, 262144 samples), also in the channels' own types,
    is kept in RAM (about 3 % of the data size), so any zoom level is drawn from at most a few
    thousand values. Thread safe (the acquisition appends, the GUI reads). Values go in and
    come out as float64."""
    FACTORS = (64, 4096, 262144)

    def __init__(self, nch=1, folder=None):
        self.lock = threading.RLock()
        _cleanup_stale_buffers()
        self.dir = tempfile.mkdtemp(prefix="simplelog_buffer_", dir=folder)
        self._chunks = []
        self._serial = 0
        self.reset(nch)

    # -- writing --
    def reset(self, nch, rate=1000.0, channels=(), dtypes=None, capacity=0, budget=0,
              timed=False):
        """Empty the store; nch columns from now on, stored as dtypes (default float64).
        timed: every sample carries its own time stamp; else sample i lies at i / rate.
        capacity > 0 makes it a ring buffer of that many samples (budget: the RAM size it was
        made for, only noted). Raises MemoryError when the RAM cannot be had; the store is an
        empty long record then."""
        with self.lock:
            self._free_chunks()
            self._ring, self.levels, self.capacity, self.budget = None, [], 0, 0
            self.count = 0
            self.base = 0                           # no samples before this index (skip_to)
            self.nch = max(1, nch)
            if dtypes is None or len(dtypes) != self.nch:
                dtypes = ["<f8"] * self.nch
            self.dtypes = [np.dtype(t).str for t in dtypes]
            self.timed = bool(timed)
            self.origin = None                      # timed: epoch seconds of t = 0
            self.rec_dtype = record_dtype(self.dtypes, self.timed)
            # samples per chunk file: a power of two, about 32 MB
            size = int(math.log2(48e6 / self.rec_dtype.itemsize))
            self.chunk_len = 1 << min(24, max(20, size))
            self.rate = float(rate)
            self.channels = list(channels)          # channel index (0..3) of every column
            self.segments = []                      # sample indices where a run restarted
            self.done = [0] * len(self.FACTORS)
            self.version = getattr(self, "version", 0) + 1
            try:
                if capacity:
                    self.capacity = int(capacity)
                    self._ring = _Ring(self.rec_dtype, self.capacity)
                    self.levels = [tuple(_Ring(self.rec_dtype, self.capacity // f + _LEVEL_SPARE)
                                         for _ in range(2)) for f in self.FACTORS]
                    self.budget = int(budget)
                else:
                    self.levels = [(_Grow(self.rec_dtype), _Grow(self.rec_dtype))
                                   for _ in self.FACTORS]
            except MemoryError:
                self._ring, self.capacity = None, 0
                self.levels = [(_Grow(self.rec_dtype), _Grow(self.rec_dtype))
                               for _ in self.FACTORS]
                raise

    @property
    def first(self):
        """Index of the oldest sample held."""
        if not self.capacity:
            return 0
        return max(self.base, self.count - self.capacity)

    @property
    def held(self):
        """Number of samples held."""
        return self.count - self.first

    def skip_to(self, index):
        """Ring buffer of floats only (the math channel): continue at sample index `index`
        without calculating what lies before; what was held is dropped."""
        with self.lock:
            align = self.FACTORS[-1]
            start = index - index % align           # the pyramid needs whole blocks
            self.count = self.base = start
            self._ring.n = start
            for L, f in enumerate(self.FACTORS):
                self.done[L] = start // f
                for ring in self.levels[L]:
                    ring.n = self.done[L]
            gap = np.full((index - start, self.nch), np.nan)
            self.append(gap, np.full(len(gap), np.nan) if self.timed else None)
            self.base = index

    def _free_chunks(self):
        old = self._chunks
        self._chunks = []
        paths = [m.filename for m in old]
        for m in old:
            try:
                m._mmap.close()
            except Exception:
                pass
        del old
        for p in paths:
            try:
                os.remove(p)
            except OSError:
                pass

    def _new_chunk(self):
        self._serial += 1
        path = os.path.join(self.dir, f"chunk_{self._serial:05d}.bin")
        self._chunks.append(np.memmap(path, dtype=self.rec_dtype, mode="w+",
                                      shape=(self.chunk_len,)))

    def append(self, rows, times=None):
        """Append (n, nch) values (times: their time stamps, for a timed store)."""
        rows = np.asarray(rows, dtype=np.float64)
        if rows.ndim != 2 or not len(rows):
            return
        with self.lock:
            self.append_records(pack_rows(rows, self.rec_dtype, times))

    def append_stamped(self, rec):
        """Timed store: append records whose "t" is the epoch time of arrival. It is made
        relative to the origin; time never runs backwards (a new run after the clock was set
        back, or data on their way while the memory was cleared)."""
        if not len(rec):
            return
        with self.lock:
            if self.origin is None:
                self.origin = float(rec["t"][0])
            last = self.time_of(self.count - 1) if self.held else 0.0
            rec = rec.copy()
            rec["t"] = np.maximum.accumulate(np.maximum(rec["t"] - self.origin, last))
            self.append_records(rec)

    def append_records(self, rec):
        """Append samples that are already in the storage type (record_dtype)."""
        if not len(rec):
            return
        with self.lock:
            if rec.dtype != self.rec_dtype:
                raise ValueError("the samples do not match the sample memory")
            if self.capacity:
                # in pieces, so the pyramid is built before the ring overwrites the samples
                step = max(1, self.capacity // 4)
                for a in range(0, len(rec), step):
                    piece = rec[a:a + step]
                    self._ring.append(piece)
                    self.count += len(piece)
                    self._update_levels()
                return
            pos = 0
            while pos < len(rec):
                ci, off = divmod(self.count, self.chunk_len)
                if ci >= len(self._chunks):
                    self._new_chunk()
                k = min(self.chunk_len - off, len(rec) - pos)
                self._chunks[ci][off:off + k] = rec[pos:pos + k]
                pos += k
                self.count += k
            self._update_levels()

    def mark_segment(self):
        """A new run starts at the current end (drawn as a marker)."""
        with self.lock:
            if self.count and (not self.segments or self.segments[-1] != self.count):
                self.segments.append(self.count)

    def _update_levels(self):
        src_n = self.count
        for L, f in enumerate(self.FACTORS):
            ratio = f if L == 0 else f // self.FACTORS[L - 1]
            avail = src_n // ratio
            while avail > self.done[L]:
                todo = min(avail - self.done[L], max(1, (1 << 21) // ratio))
                a, b = self.done[L] * ratio, (self.done[L] + todo) * ratio
                if L == 0:
                    # whole blocks, also over the filler in front of a skip_to position
                    lo = hi = self._ring.view(a, b) if self.capacity else self._records(a, b)
                else:
                    pmn, pmx = self.levels[L - 1]
                    lo, hi = pmn.view(a, b), pmx.view(a, b)
                self.levels[L][0].append(_reduce_blocks(lo, ratio, np.fmin, self.rec_dtype))
                self.levels[L][1].append(_reduce_blocks(hi, ratio, np.fmax, self.rec_dtype))
                self.done[L] += todo
            src_n = self.done[L]

    # -- reading --
    def _records(self, a, b):
        """Stored records [a, b) that are held; may be a view into the memory (use it under
        the lock only)."""
        a = max(a, self.first)
        b = min(b, self.count)
        if self.capacity:
            return self._ring.view(a, b)
        parts = []
        while a < b:
            ci, off = divmod(a, self.chunk_len)
            k = min(self.chunk_len - off, b - a)
            parts.append(np.asarray(self._chunks[ci][off:off + k]))
            a += k
        if not parts:
            return np.empty(0, dtype=self.rec_dtype)
        return parts[0] if len(parts) == 1 else np.concatenate(parts)

    def _read(self, a, b):
        return unpack_records(self._records(a, b))

    def read(self, a, b):
        """Raw rows [a, b) as float64 (a copy). Samples a ring buffer no longer holds are
        left out at the front, so check `first` (under the lock) where that matters."""
        with self.lock:
            return self._read(int(a), int(b))

    def read_records(self, a, b):
        """Stored records [a, b) as a copy."""
        with self.lock:
            return np.array(self._records(int(a), int(b)))

    # -- time base --
    def _time(self, i):
        """Time stamp of the held sample i (timed store)."""
        if self.capacity:
            return float(self._ring.buf["t"][i % self.capacity])
        ci, off = divmod(i, self.chunk_len)
        return float(self._chunks[ci]["t"][off])

    def time_of(self, i):
        """Time of sample i in seconds."""
        if not self.timed:
            return i / self.rate if self.rate else 0.0
        with self.lock:
            if self.count <= self.first:
                return 0.0
            return self._time(int(min(max(i, self.first), self.count - 1)))

    def times(self, a, b):
        """Times of the samples [a, b) that are held."""
        with self.lock:
            a, b = max(int(a), self.first), min(int(b), self.count)
            if not self.timed:
                return np.arange(a, max(a, b)) / self.rate
            return np.array(self._records(a, b)["t"])

    def _search(self, t, right=False):
        """Timed store: first held index whose time is >= t (right: > t), else count."""
        lo, hi = self.first, self.count
        while lo < hi:
            mid = (lo + hi) // 2
            v = self._time(mid)
            if v < t or (right and v == t):
                lo = mid + 1
            else:
                hi = mid
        return lo

    def nearest(self, t):
        """Index of the held sample nearest to time t (first when the store is empty)."""
        with self.lock:
            first, last = self.first, self.count - 1
            if last < first:
                return first
            if not self.timed:
                return int(min(max(round(t * self.rate), first), last))
            i = self._search(t)
            if i > last:
                return last
            if i > first and t - self._time(i - 1) <= self._time(i) - t:
                return i - 1
            return i

    def held_index(self, t):
        """Index of the last held sample at or before time t, whose value holds at t (the
        first one when t lies before it)."""
        with self.lock:
            first, last = self.first, self.count - 1
            if last < first:
                return first
            if not self.timed:
                return int(min(max(math.floor(t * self.rate + 1e-9), first), last))
            return int(min(max(self._search(t, right=True) - 1, first), last))

    def index_range(self, t0, t1):
        """[a, b): the held samples from time t0 to t1."""
        with self.lock:
            if self.timed:
                return self._search(t0), self._search(t1, right=True)
            a = max(self.first, int(t0 * self.rate))
            return a, max(a, min(self.count, int(math.ceil(t1 * self.rate)) + 1))

    def t_first(self):
        """Time of the oldest sample held."""
        if not self.timed:
            return self.first / self.rate if self.rate else 0.0
        return self.time_of(self.first)

    def duration(self):
        """Time at which the data end (since the start of the data)."""
        if not self.timed:
            return self.count / self.rate if self.rate else 0.0
        return self.time_of(self.count - 1) if self.count else 0.0

    def held_duration(self):
        if not self.timed:
            return self.held / self.rate if self.rate else 0.0
        with self.lock:
            return self.duration() - self.t_first() if self.held else 0.0

    def envelope_time(self, t0, t1, ncols):
        """envelope() for the time range t0 … t1, with either time base: ("raw", times, rows)
        or ("env", column, mins, maxs)."""
        if not self.timed:
            env = self.envelope(t0 * self.rate, t1 * self.rate, ncols)
            if env[0] == "raw":
                return ("raw", env[1] / self.rate, env[2])
            return env
        ncols = max(1, int(ncols))
        with self.lock:
            if self.count <= self.first:
                return ("raw", np.empty(0), np.empty((0, self.nch)))
            # one sample more on both sides, so the lines run on to the edges of the screen
            a = max(self.first, self._search(t0) - 1)
            b = min(self.count, self._search(t1, right=True) + 1)
            if b - a <= 2 * ncols:
                rec = self._records(a, b)
                return ("raw", np.array(rec["t"]), unpack_records(rec))
            width = max((t1 - t0) / ncols, 1e-12)
            top = -1
            for L, f in enumerate(self.FACTORS):
                if f <= (b - a) / ncols:
                    top = L
            parts = []                  # (first index, start times, min records, max records)
            self._cover(a, b, top, width, parts)
        parts.sort(key=lambda x: x[0])
        t = np.concatenate([x[1] for x in parts])
        mn = np.concatenate([unpack_records(x[2]) for x in parts])
        mx = np.concatenate([unpack_records(x[3]) for x in parts])
        # (samples outside the screen get columns outside it)
        cols = np.floor(np.clip((t - t0) / width, -1e5, ncols + 1e5)).astype(np.int64)
        cols[(t >= t0) & (t <= t1)] = np.minimum(cols[(t >= t0) & (t <= t1)], ncols - 1)
        starts = np.flatnonzero(np.r_[True, cols[1:] != cols[:-1]])
        return ("env", cols[starts], np.fmin.reduceat(mn, starts, axis=0),
                np.fmax.reduceat(mx, starts, axis=0))

    def _cover(self, a, b, L, width, parts):
        """Cover the samples [a, b) with pyramid blocks of level L (-1: the samples). With
        time stamps the samples are not evenly spread, so a block that lasts longer than one
        pixel column (it holds a pause) is replaced by the finer level."""
        if a >= b:
            return
        if L < 0:
            rec = np.array(self._records(a, b))
            parts.append((a, rec["t"], rec, rec))
            return
        f = self.FACTORS[L]
        b0 = -(-a // f)
        b1 = min(b // f, self.done[L])
        if b1 <= b0:
            self._cover(a, b, L - 1, width, parts)
            return
        self._cover(a, b0 * f, L - 1, width, parts)
        mn, mx = (np.array(lv.view(b0, b1)) for lv in self.levels[L])
        # the minimum of "t" is the time of the block's first sample, the maximum of its last
        wide = (mx["t"] - mn["t"]) > width
        edges = np.r_[0, np.flatnonzero(wide[1:] != wide[:-1]) + 1, len(wide)]
        for i, j in zip(edges[:-1], edges[1:]):
            if wide[i]:
                self._cover((b0 + i) * f, (b0 + j) * f, L - 1, width, parts)
            else:
                parts.append(((b0 + i) * f, mn["t"][i:j], mn[i:j], mx[i:j]))
        self._cover(b1 * f, b, L - 1, width, parts)

    def snapshot(self):
        """A copy of what a ring buffer holds now, for saving while it keeps running."""
        with self.lock:
            return Snapshot(self, np.array(self._records(self.first, self.count)), self.first)

    def sample_bytes(self):
        return self.rec_dtype.itemsize

    def bytes_used(self):
        return self.held * self.sample_bytes()

    def reserved_bytes(self):
        """RAM of a ring buffer: samples and pyramid (0 for a long record)."""
        return self._ring.nbytes() + self.ram_used() if self.capacity else 0

    def ram_used(self):
        """Bytes of the min/max pyramid."""
        return sum(mn.nbytes() + mx.nbytes() for mn, mx in self.levels)

    def envelope(self, s0, s1, ncols):
        """What to draw for the sample range [s0, s1) on ncols pixel columns.
        Returns ("raw", sample_index, rows) when samples are sparse enough to draw them one by
        one, else ("env", column, mins, maxs) with one min/max pair per used pixel column."""
        ncols = max(1, int(ncols))
        with self.lock:
            n, first = self.count, self.first
            if n == first or s1 <= first or s0 >= n:
                return ("raw", np.empty(0), np.empty((0, self.nch)))
            spp = (s1 - s0) / ncols
            if spp <= 2.0:
                a, b = max(first, int(math.floor(s0)) - 1), min(n, int(math.ceil(s1)) + 2)
                return ("raw", np.arange(a, b, dtype=np.float64), self._read(a, b))
            pos = max(first, int(math.floor(s0)))
            end = min(n, int(math.ceil(s1)) + 1)
            top = -1
            for L, f in enumerate(self.FACTORS):
                if f <= spp:
                    top = L
            t_parts, mn_parts, mx_parts = [], [], []
            for L in range(top, -2, -1):
                if pos >= end:
                    break
                if L >= 0:
                    f = self.FACTORS[L]
                    b0 = pos // f
                    b1 = min(-(-end // f), self.done[L])
                    if b1 > b0:
                        mn, mx = self.levels[L]
                        t_parts.append(np.arange(b0, b1) * float(f) + (f - 1) / 2.0)
                        mn_parts.append(unpack_records(mn.view(b0, b1)))
                        mx_parts.append(unpack_records(mx.view(b0, b1)))
                        pos = b1 * f
                else:
                    raw = self._read(pos, end)
                    t_parts.append(np.arange(pos, pos + len(raw), dtype=np.float64))
                    mn_parts.append(raw)
                    mx_parts.append(raw)
                    pos = end
        t = np.concatenate(t_parts)
        mn = np.concatenate(mn_parts)
        mx = np.concatenate(mx_parts)
        cols = np.clip(((t - s0) / spp).astype(np.int64), 0, ncols - 1)
        starts = np.flatnonzero(np.r_[True, cols[1:] != cols[:-1]])
        return ("env", cols[starts], np.fmin.reduceat(mn, starts, axis=0),
                np.fmax.reduceat(mx, starts, axis=0))

    def iter_blocks(self, a=0, b=None, block=1 << 18):
        """Yield (start_index, rows) blocks of [a, b) (export)."""
        b = self.count if b is None else min(b, self.count)
        a = max(a, self.first)
        while a < b:
            k = min(block, b - a)
            yield a, self.read(a, a + k)
            a += k

    def close(self):
        with self.lock:
            self._free_chunks()
            self.count = 0          # a late reader (repaint, timer) finds an empty memory
            self.base = 0
            self.segments = []
            self._ring, self.capacity, self.budget = None, 0, 0     # give the RAM back
            self.levels = []
        shutil.rmtree(self.dir, ignore_errors=True)


class Snapshot:
    """The content of a ring buffer at one moment (read side of SampleStore)."""

    def __init__(self, store, records, first):
        self.rec = records
        self.first = first
        self.count = first + len(records)
        self.rate = store.rate
        self.nch = store.nch
        self.channels = list(store.channels)
        self.dtypes = list(store.dtypes)
        self.rec_dtype = store.rec_dtype
        self.timed = store.timed
        self.origin = store.origin

    @property
    def held(self):
        return len(self.rec)

    def times(self, a, b):
        a, b = max(a, self.first), min(b, self.count)
        if not self.timed:
            return np.arange(a, max(a, b)) / self.rate
        return self.read_records(a, b)["t"]

    def time_of(self, i):
        if not self.timed:
            return i / self.rate
        if not len(self.rec):
            return 0.0
        return float(self.rec["t"][min(max(i - self.first, 0), len(self.rec) - 1)])

    def index_range(self, t0, t1):
        if not self.timed:
            a = max(self.first, int(t0 * self.rate))
            return a, max(a, min(self.count, int(math.ceil(t1 * self.rate)) + 1))
        t = np.ascontiguousarray(self.rec["t"])
        return (self.first + int(np.searchsorted(t, t0, "left")),
                self.first + int(np.searchsorted(t, t1, "right")))

    def held_duration(self):
        if not self.timed:
            return len(self.rec) / self.rate
        return float(self.rec["t"][-1] - self.rec["t"][0]) if len(self.rec) else 0.0

    def read_records(self, a, b):
        return self.rec[max(a - self.first, 0):max(b - self.first, 0)]

    def read(self, a, b):
        return unpack_records(self.read_records(a, b))

    iter_blocks = SampleStore.iter_blocks


# ── recording file (.slog) ───────────────────────────────────────────────────
# 64 KiB header: magic, uint32 JSON length, JSON (padded with spaces), then the raw samples
# (little endian, the stored channels packed without gaps). "SLOG0002": the type of every
# column is in the header ("dtypes"); "SLOG0001" (older files): all float64. The sample count
# follows from the file size, so a recording cut short by a crash stays readable. "SLOG0003":
# time stamped on arrival; every sample starts with its time in s (float64) since "origin"
# (epoch seconds).
# Events (markers with notes, alarm marks) follow the samples as a block of their own:
# "SLOGEVT1", uint32 JSON length, JSON {"markers": [[t, number, note]], "alarms": [[t, channel,
# "upper" | "lower", value, limit]]}, times in s of the file's time axis. The header holds the
# block's size ("events_bytes"), so the sample count still follows from the file size.
SLOG_MAGIC = b"SLOG0002"
SLOG_MAGIC_TIMED = b"SLOG0003"
SLOG_MAGIC_F64 = b"SLOG0001"
SLOG_HEADER = 65536
SLOG_EVENTS_MAGIC = b"SLOGEVT1"


def _events_bytes(events):
    # math_index: the channel number of the math channel in the alarm marks (4 in files
    # written before there were 8 channels, which do not name it)
    js = json.dumps({**events, "math_index": MATH}).encode("utf-8")
    return SLOG_EVENTS_MAGIC + struct.pack("<I", len(js)) + js


def _clean_events(events, end):
    """Events with 0 <= t <= end (the time the file covers), or None when there are none."""
    if not events:
        return None
    out = {}
    for key in ("markers", "alarms"):
        items = [list(e) for e in events.get(key, []) if -1e-9 <= e[0] <= end + 1e-9]
        if items:
            out[key] = items
    return out or None


def _header_bytes(meta):
    js = json.dumps(meta).encode("utf-8")
    if len(js) > SLOG_HEADER - 12:
        raise ValueError("recording header too large")
    magic = SLOG_MAGIC_TIMED if meta.get("timed") else SLOG_MAGIC
    return magic + struct.pack("<I", len(js)) + js + b" " * (SLOG_HEADER - 12 - len(js))


class Recorder:
    """Streams samples to a .slog file while recording is on (thread safe)."""

    def __init__(self, path, cfg: SignalConfig, channels, start_index=0, dtypes=None,
                 timed=False, origin=None):
        self.path = path
        self.lock = threading.Lock()
        self.cfg = cfg
        self.channels = list(channels)
        self.dtypes = list(dtypes) if dtypes else ["<f8"] * len(self.channels)
        self.timed = bool(timed)
        self.origin = origin                # timed: epoch seconds of t = 0 in this file
        self.t_first = self.t_last = None   # timed: times of the first and last sample
        self.rec_dtype = record_dtype(self.dtypes, self.timed)
        self.count = 0
        self.start_index = start_index
        self.events_bytes = 0
        self.started = datetime.datetime.now()
        self.f = open(path, "wb")
        self.f.write(_header_bytes(self._meta()))

    def _meta(self):
        return {"application": "SimpleLog", "sample_rate": self.cfg.sample_rate,
                "columns": self.channels, "dtypes": self.dtypes, "config": self.cfg.to_dict(),
                "started": self.started.isoformat(timespec="milliseconds"),
                "start_index": self.start_index, "samples": self.count,
                "timed": self.timed, "origin": self.origin, "events_bytes": self.events_bytes}

    def write(self, rows, index=None):
        """Write (n, nch) values; index: store index of the first (see write_records)."""
        self.write_records(pack_rows(np.asarray(rows, dtype=np.float64), self.rec_dtype),
                           index)

    def write_stamped(self, rec, index=None):
        """Timed: write records whose "t" is the epoch time of arrival."""
        if not len(rec):
            return
        if self.origin is None:
            self.origin = float(rec["t"][0])
        rec = rec.copy()
        last = self.t_last or 0.0
        rec["t"] = np.maximum.accumulate(np.maximum(rec["t"] - self.origin, last))
        self.write_records(rec, index)

    def seconds(self):
        """Time the recording covers."""
        if not self.timed:
            return self.count / self.cfg.sample_rate
        return self.t_last - self.t_first if self.count else 0.0

    def write_records(self, rec, index=None):
        """Write samples that are already in the storage type. index: the store index of the
        first of them; the first write sets start_index from it, so the file's time axis is
        known exactly (the GUI only knows the store's count when the recording starts)."""
        with self.lock:
            if self.f is None:
                return
            if index is not None and self.count == 0 and len(rec):
                self.start_index = int(index)
            self.f.write(rec.tobytes())
            self.count += len(rec)
            if self.timed and len(rec):
                if self.t_first is None:
                    self.t_first = float(rec["t"][0])
                self.t_last = float(rec["t"][-1])

    def bytes_written(self):
        return SLOG_HEADER + self.count * self.rec_dtype.itemsize

    def end_time(self):
        """Time of the last sample on the file's time axis."""
        if self.timed:
            return self.t_last or 0.0
        return (self.count - 1) / self.cfg.sample_rate if self.count else 0.0

    def close(self, cfg=None, events=None):
        """Finish the file; cfg (optional) updates names / units / gain / offset in the header.
        events: {"markers": [...], "alarms": [...]} with times on the file's time axis (those
        outside the recording are left out)."""
        with self.lock:
            if self.f is None:
                return
            if cfg is not None:
                self.cfg = cfg
            events = _clean_events(events, self.end_time())
            if events:
                block = _events_bytes(events)
                self.f.write(block)             # after the samples
                self.events_bytes = len(block)
            self.f.flush()
            self.f.seek(0)
            self.f.write(_header_bytes(self._meta()))
            self.f.close()
            self.f = None


def write_recording(path, store: SampleStore, cfg: SignalConfig, a=0, b=None, progress=None,
                    events=None):
    """store: a SampleStore that is not being written to, or a Snapshot. events: see
    Recorder.close, with times of the store (moved to the file's time axis here)."""
    a = max(a, store.first)
    b = store.count if b is None else min(b, store.count)
    # time stamps: when samples at the front are left out (a wrapped ring buffer), the file
    # starts at t = 0 with the first one written, as it does with a fixed sample rate
    shift = float(store.times(a, a + 1)[0]) if store.timed and 0 < a < b else 0.0
    origin = None if store.origin is None else store.origin + shift
    rec = Recorder(path, cfg, store.channels, a, store.dtypes, store.timed, origin)
    # the file's time axis: from 0 at its first sample (fixed rate), or the shifted stamps
    t0 = shift if store.timed else (a / store.rate if a and store.rate else 0.0)
    if events:
        events = {k: [[e[0] - t0] + list(e[1:]) for e in v] for k, v in events.items()}
    total = max(1, b - a)
    try:
        pos = a
        while pos < b:
            block = store.read_records(pos, min(b, pos + (1 << 20)))
            if shift:
                block = np.array(block)
                block["t"] -= shift
            rec.write_records(block)
            pos += len(block)
            if progress:
                progress(int(100 * (pos - a) / total))
    finally:
        rec.close(events=events)


def read_recording_header(path):
    with open(path, "rb") as f:
        head = f.read(SLOG_HEADER)
    if not head.startswith((SLOG_MAGIC, SLOG_MAGIC_F64, SLOG_MAGIC_TIMED)) or len(head) < 12:
        raise ValueError("not a SimpleLog recording (.slog)")
    n = struct.unpack("<I", head[8:12])[0]
    meta = json.loads(head[12:12 + n].decode("utf-8"))
    ncol = max(1, len(meta.get("columns", [])))
    if head.startswith(SLOG_MAGIC_F64) or len(meta.get("dtypes", [])) != ncol:
        meta["dtypes"] = ["<f8"] * ncol
    meta["timed"] = head.startswith(SLOG_MAGIC_TIMED)
    size = os.path.getsize(path)
    itemsize = record_dtype(meta["dtypes"], meta["timed"]).itemsize
    eb = int(meta.get("events_bytes", 0) or 0)
    meta["events"] = {}
    if eb and size - eb >= SLOG_HEADER:
        with open(path, "rb") as f:
            f.seek(size - eb)
            block = f.read(eb)
        if block.startswith(SLOG_EVENTS_MAGIC):
            n = struct.unpack("<I", block[8:12])[0]
            try:
                meta["events"] = json.loads(block[12:12 + n].decode("utf-8"))
            except ValueError:
                pass
    else:
        eb = 0
    meta["samples"] = max(0, (size - SLOG_HEADER - eb) // itemsize)
    return meta


def read_recording(path, store: SampleStore, progress=None):
    """Load a .slog file into store; returns (SignalConfig, meta)."""
    meta = read_recording_header(path)
    cols = list(meta.get("columns", []))
    cfg = SignalConfig.from_dict(meta.get("config", {}))
    n = meta["samples"]
    store.reset(len(cols), float(meta.get("sample_rate", cfg.sample_rate)), cols, meta["dtypes"],
                timed=meta["timed"])
    store.origin = meta.get("origin")
    cfg.time_base = "arrival" if meta["timed"] else "rate"
    if n:
        data = np.memmap(path, dtype=store.rec_dtype, mode="r", offset=SLOG_HEADER, shape=(n,))
        step = 1 << 20
        for a in range(0, n, step):
            store.append_records(np.array(data[a:a + step]))
            if progress:
                progress(int(100 * min(n, a + step) / n))
        del data
    return cfg, meta


def _csv_text(text):
    """A text cell: quoted when it holds the separator, a quote or a line break."""
    if any(c in text for c in ';"\n\r'):
        return '"' + text.replace('"', '""') + '"'
    return text


def write_csv(path, store: SampleStore, cfg: SignalConfig, a=0, b=None, progress=None,
              math_store=None, events=None):
    """Time and scaled values of [a, b) as CSV (semicolon separated); math_store adds the
    math channel as the last column (empty where it is not calculated yet). Time stamped data
    also get the date and time of arrival as the first column. events [(time, text)]: a last
    column "events" with each text in the row of the sample nearest to its time (several in
    one row joined by " | "); None: no such column."""
    cols = store.channels
    chans = [cfg.channels[i] for i in cols]
    b = store.count if b is None else min(b, store.count)
    a = max(a, store.first)
    total = max(1, b - a)
    gains = np.array([c.gain for c in chans])
    offs = np.array([c.offset for c in chans])
    stamp = store.timed and store.origin is not None
    with open(path, "w", encoding="utf-8", newline="") as f:
        head = (["date time"] if stamp else []) + ["time [s]"] + [f"{c.name or f'CH{i + 1}'} [{c.unit}]" for i, c in zip(cols, chans)]
        m = cfg.math if math_store is not None and cfg.math.enabled else None
        if m is not None:
            head.append(f"{m.name or 'MATH'} [{m.unit}]")
        if events is not None:
            head.append("events")
            events = sorted(events, key=lambda e: e[0])
            ev_t = np.array([e[0] for e in events], np.float64)
            k = 0                           # next event to place
        f.write(";".join(_csv_text(h) for h in head) + "\n")
        for start, rows in store.iter_blocks(a, b, 1 << 16):
            t = store.times(start, start + len(rows))
            vals = rows * gains + offs
            block = np.column_stack([t, vals])
            if m is not None:
                mv = np.full(len(rows), np.nan)
                lead = min(len(rows), max(0, math_store.first - start))   # not held any more
                got = math_store.read(start + lead, start + len(rows))
                mv[lead:lead + len(got)] = got[:, 0] * m.gain + m.offset
                block = np.column_stack([block, mv])
            fmt = ["%.6f"] + ["%.10g"] * (block.shape[1] - 1) if stamp else "%.10g"
            # %.6f with time stamps: %.10g would cut microseconds off long times
            texts = {}
            if events is not None and len(t):
                last = start + len(rows) >= b
                while k < len(events) and (last or ev_t[k] <= t[-1]):
                    i = int(np.clip(np.searchsorted(t, ev_t[k]), 0, len(t) - 1))
                    if i > 0 and ev_t[k] - t[i - 1] <= t[i] - ev_t[k]:
                        i -= 1
                    texts[i] = texts[i] + " | " + events[k][1] if i in texts else events[k][1]
                    k += 1
            if stamp or texts:
                out = io.StringIO()
                np.savetxt(out, block, delimiter=";", fmt=fmt)
                lines = out.getvalue().splitlines()
                if stamp:
                    lines = [f"{d};{line}" for d, line in zip(local_times(store.origin + t),
                                                             lines)]
                if events is not None:
                    lines = [f"{line};{_csv_text(texts[i])}" if i in texts else line + ";"
                             for i, line in enumerate(lines)]
                f.write("\n".join(lines) + "\n")
            else:
                np.savetxt(f, block, delimiter=";", fmt=fmt,
                           newline=";\n" if events is not None else "\n")
            if progress:
                progress(int(100 * (start - a + len(rows)) / total))


# ── formatting helpers ───────────────────────────────────────────────────────
def local_times(epochs):
    """Epoch seconds -> local '2026-11-27 14:03:05.123456'."""
    f = datetime.datetime.fromtimestamp
    return [f(e).isoformat(sep=" ", timespec="microseconds") for e in epochs.tolist()]


_PREFIXES = [(1e9, "G"), (1e6, "M"), (1e3, "k"), (1.0, ""), (1e-3, "m"), (1e-6, "µ"),
             (1e-9, "n"), (1e-12, "p")]


def si(value, unit="", digits=4):
    """1234.5, 'V' -> '1.235 kV'."""
    if value is None or not np.isfinite(value):
        return "—"
    a = abs(value)
    if a == 0:
        return f"0 {unit}".strip()
    for f, p in _PREFIXES:
        if a >= f * 0.9995:
            return f"{value / f:.{digits}g} {p}{unit}".strip()
    return f"{value:.{digits}g} {unit}".strip()


def _decimals(step):
    return max(0, -int(math.floor(math.log10(step) + 1e-9)))


def time_formatter(t_ref, step):
    """Label function for a time axis whose values reach t_ref (s) with grid step step (s)."""
    if step >= 1 and t_ref >= 60:
        def hms(t):
            s = int(round(t))
            sign = "-" if s < 0 else ""
            s = abs(s)
            return f"{sign}{s // 3600}:{s // 60 % 60:02d}:{s % 60:02d}"
        return hms
    if t_ref >= 1 or step >= 0.1:
        d = _decimals(step)
        return lambda t: f"{t:.{d}f} s"
    if t_ref >= 1e-3 or step >= 1e-4:
        d = _decimals(step * 1e3)
        return lambda t: f"{t * 1e3:.{d}f} ms"
    d = _decimals(step * 1e6)
    return lambda t: f"{t * 1e6:.{d}f} µs"


def fmt_span(sec):
    """10 ms, 2 s, 5 min … for time/div (3 digits: a selection zoom is not a round step)."""
    if sec >= 3600 * 0.9995:
        return f"{sec / 3600:.3g} h"
    if sec >= 60 * 0.9995:
        return f"{sec / 60:.3g} min"
    return si(sec, "s", 3)


def fmt_duration(sec):
    sec = max(0.0, sec)
    h, r = divmod(sec, 3600)
    m, s = divmod(r, 60)
    return f"{int(h)}:{int(m):02d}:{s:06.3f}"


def steps_125(lo, hi):
    """1-2-5 sequence from lo to hi."""
    out = []
    e = math.floor(math.log10(lo))
    while True:
        for m in (1, 2, 5):
            v = m * 10.0 ** e
            if v > hi * 1.0001:
                return out
            if v >= lo * 0.9999:
                out.append(float(f"{v:.6g}"))
        e += 1
