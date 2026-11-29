"""
simplelog_sources.py — input interfaces of SimpleLog and the acquisition thread.

  SerialSource   COM ports (pyserial)
  FtdiSource     FTDI D2XX driver (ftd2xx package + FTDI's ftd2xx.dll / libftd2xx.so):
                 UART, FT245 FIFO (as set in the EEPROM) or FT245 synchronous FIFO mode
  DemoSource     generator: sends test signals in the configured frame format through the
                 same decoder, at the configured sample rate (no hardware needed)

A source has open(), read() -> bytes (returns after at most ~50 ms), write() and close().
Trigger mode "frame": one trigger byte per frame, paced to the sample rate; the next one is sent
only after the reply arrived (or after a timeout, so a lost byte cannot stall the stream).
With "time stamp on arrival" there is no sample rate: the next trigger follows the reply at once,
and every piece read is stamped with the time at which read() returned it (read() does not wait
to collect larger blocks then). The Demo generator sends at irregular times in this mode.
pyserial and ftd2xx are optional: without them the source reports what is missing.
"""
import copy, random, threading, time, traceback

import numpy as np

from simplelog_core import SignalConfig, FrameDecoder, FrameEncoder, demo_rows, parse_hex, \
    demo_block, DEMO_PERIOD

try:
    import serial
    import serial.tools.list_ports
except Exception as _ex:            # pyserial not installed
    serial = None
    SERIAL_ERROR = f"pyserial is not installed ({_ex}). Install it with: pip install pyserial"
else:
    SERIAL_ERROR = ""

_ftd2xx = None
FTDI_ERROR = ""


def _load_ftd2xx():
    """Import ftd2xx when it is first needed (the import fails without FTDI's driver DLL)."""
    global _ftd2xx, FTDI_ERROR
    if _ftd2xx is None and not FTDI_ERROR:
        try:
            import ftd2xx
            _ftd2xx = ftd2xx
        except Exception as ex:
            FTDI_ERROR = (f"FTDI D2XX is not available ({type(ex).__name__}: {ex}). Install the "
                          "package with 'pip install ftd2xx' and FTDI's D2XX driver.")
    return _ftd2xx


SOURCES = {"com": "COM port", "ftdi": "FTDI D2XX", "demo": "Demo generator"}
BAUD_RATES = (9600, 19200, 38400, 57600, 115200, 230400, 460800, 921600, 1_000_000, 1_500_000,
              2_000_000, 3_000_000, 4_000_000, 6_000_000, 12_000_000)
FTDI_MODES = {"uart": "UART", "fifo245": "245 FIFO (EEPROM setting)",
              "syncfifo": "245 synchronous FIFO"}


def list_com_ports():
    """[(device, description)]"""
    if serial is None:
        return []
    out = []
    for p in sorted(serial.tools.list_ports.comports(), key=lambda p: p.device):
        out.append((p.device, p.description or p.device))
    return out


def list_ftdi_devices():
    """[(serial number, description)]"""
    ft = _load_ftd2xx()
    if ft is None:
        return []
    out = []
    try:
        n = ft.createDeviceInfoList()
        for i in range(n):
            info = ft.getDeviceInfoDetail(i)
            sn = info.get("serial", b"")
            desc = info.get("description", b"")
            sn = sn.decode(errors="replace") if isinstance(sn, bytes) else str(sn)
            desc = desc.decode(errors="replace") if isinstance(desc, bytes) else str(desc)
            out.append((sn, f"{desc} ({sn})" if sn else desc))
    except Exception:
        pass
    return out


class SerialSource:
    def __init__(self, cfg: SignalConfig):
        self.cfg = cfg
        self.port = None
        self.fast = cfg.fast
        self.rx_size = (8 << 20) if self.fast or cfg.timed else (1 << 20)
        self.fill = 0.0                  # fill level of the receive buffer, 0 … 1

    def describe(self):
        c = self.cfg
        return f"{c.com_port} {c.com_baud} Bd {c.com_databits}{c.com_parity}{c.com_stopbits:g}"

    def open(self):
        if serial is None:
            raise RuntimeError(SERIAL_ERROR)
        c = self.cfg
        if not c.com_port:
            raise RuntimeError("No COM port selected.")
        stop = {1.0: serial.STOPBITS_ONE, 1.5: serial.STOPBITS_ONE_POINT_FIVE,
                2.0: serial.STOPBITS_TWO}[float(c.com_stopbits)]
        self.port = serial.Serial(c.com_port, int(c.com_baud), bytesize=int(c.com_databits),
                                  parity=c.com_parity, stopbits=stop, timeout=0.005)
        try:
            self.port.set_buffer_size(rx_size=self.rx_size)  # Windows only
        except Exception:
            pass
        self.port.reset_input_buffer()

    def read(self):
        p = self.port
        if self.fast:
            time.sleep(0.002)            # collect a block: few large reads instead of many tiny
        n = p.in_waiting
        self.fill = n / self.rx_size
        return p.read(n if n else 1)

    def write(self, data):
        self.port.write(data)

    def close(self):
        if self.port is not None:
            try:
                self.port.close()
            finally:
                self.port = None


class FtdiSource:
    def __init__(self, cfg: SignalConfig):
        self.cfg = cfg
        self.dev = None
        self.fast = cfg.fast
        self.fill = 0.0                  # bytes waiting in the driver, relative to 4 MiB

    def describe(self):
        c = self.cfg
        mode = FTDI_MODES.get(c.ftdi_mode, c.ftdi_mode)
        return f"FTDI {c.ftdi_serial or '(first)'} {mode}" + \
            (f" {c.ftdi_baud} Bd" if c.ftdi_mode == "uart" else "")

    def open(self):
        ft = _load_ftd2xx()
        if ft is None:
            raise RuntimeError(FTDI_ERROR)
        c = self.cfg
        if c.ftdi_serial:
            sn = c.ftdi_serial.encode()
            self.dev = ft.openEx(sn, ft.defines.OPEN_BY_SERIAL_NUMBER)
        else:
            if not ft.createDeviceInfoList():
                raise RuntimeError("No FTDI device found.")
            self.dev = ft.open(0)
        d = self.dev
        d.resetDevice()
        if c.ftdi_mode == "syncfifo":
            d.setBitMode(0xFF, 0x00)
            time.sleep(0.01)
            d.setBitMode(0xFF, 0x40)                 # FT245 synchronous FIFO
        else:
            d.setBitMode(0xFF, 0x00)                 # UART / FIFO as configured in the EEPROM
        if c.ftdi_mode == "uart":
            d.setBaudRate(int(c.ftdi_baud))
            d.setDataCharacteristics(8, 0, 0)        # 8 data bits, 1 stop bit, no parity
            d.setFlowControl(0, 0, 0)
        d.setLatencyTimer(max(1, min(255, int(c.ftdi_latency_ms))))
        d.setUSBParameters(65536, 65536)
        d.setTimeouts(50, 50)
        d.purge(1 | 2)                               # rx and tx buffers

    def read(self):
        d = self.dev
        if self.fast:
            time.sleep(0.002)
        n = d.getQueueStatus()
        self.fill = min(1.0, n / (4 << 20))
        if not n:
            time.sleep(0.002)
            return b""
        return d.read(n)

    def write(self, data):
        self.dev.write(data)

    def close(self):
        if self.dev is not None:
            try:
                if self.cfg.ftdi_mode == "syncfifo":
                    self.dev.setBitMode(0xFF, 0x00)
                self.dev.close()
            finally:
                self.dev = None


class DemoSource:
    """Produces the configured frames in real time (also exercises the decoder). Above
    FAST_RATE one prepared period is repeated, so making the data costs next to nothing."""

    def __init__(self, cfg: SignalConfig):
        self.cfg = cfg
        self.enc = FrameEncoder(cfg)
        self.fast = cfg.fast
        self.block = b""
        self.t0 = None
        self.sent = 0
        self.fill = 0.0                  # how far it lags behind, relative to one second

    def describe(self):
        return "Demo generator"

    def open(self):
        if self.fast:
            self.block = self.enc.encode(demo_block(self.cfg))
        self.t0 = time.perf_counter()
        self.sent = 0
        self.due = self.t0                  # time stamp mode: when the next data are sent
        self.signal_cfg = copy.copy(self.cfg)
        self.signal_cfg.sample_rate = 100.0     # time scale of the irregular test signals

    def _read_irregular(self):
        """Time stamp mode: usually one frame every 20 … 150 ms, now and then a burst of
        several frames or a pause of 1 … 2 s."""
        now = time.perf_counter()
        if now < self.due:
            time.sleep(min(0.002, self.due - now))
            return b""
        n = random.randint(5, 20) if random.random() < 0.03 else 1
        start = int((now - self.t0) * self.signal_cfg.sample_rate)
        rows = demo_rows(self.signal_cfg, start, n, counter_start=self.sent)  # no frame lost
        self.sent += n
        self.due = now + (random.uniform(1.0, 2.0) if random.random() < 0.02
                          else random.uniform(0.02, 0.15))
        return self.enc.encode(rows)

    def read(self):
        if self.cfg.timed:
            return self._read_irregular()
        time.sleep(0.003 if self.fast else 0.01)
        rate = self.cfg.sample_rate
        due = int((time.perf_counter() - self.t0) * rate)
        self.fill = min(1.0, max(0, due - self.sent) / rate)
        n = min(due - self.sent, int(max(100_000, rate / 20)))
        if n <= 0:
            return b""
        if not self.fast:
            rows = demo_rows(self.cfg, self.sent, n)
            self.sent += n
            return self.enc.encode(rows)
        size = self.enc.dec.frame_len
        parts = []
        while n > 0:
            first = self.sent % DEMO_PERIOD
            k = min(n, DEMO_PERIOD - first)
            parts.append(self.block[first * size:(first + k) * size])
            self.sent += k
            n -= k
        return b"".join(parts)

    def write(self, data):
        pass                                 # the generator has no receiver

    def close(self):
        pass


def make_source(cfg: SignalConfig):
    return {"com": SerialSource, "ftdi": FtdiSource, "demo": DemoSource}[cfg.source](cfg)


class Acquisition(threading.Thread):
    """Reads the source, decodes frames and appends them to the store (and the recorder)."""

    def __init__(self, cfg: SignalConfig, store, source=None):
        super().__init__(daemon=True, name="SimpleLog acquisition")
        self.cfg = cfg
        self.store = store
        self.source = source or make_source(cfg)
        self.decoder = FrameDecoder(cfg)
        self.recorder = None            # set / cleared by the GUI
        self._stop_evt = threading.Event()
        self._trigger_evt = threading.Event()   # manual trigger requested by the GUI
        self._trigger_mode = cfg.trigger_mode
        self._trigger_byte = parse_hex(cfg.trigger_hex)
        self.timed = cfg.timed
        self._period = 0.0 if cfg.timed else 1.0 / cfg.sample_rate
        self.epoch = None               # time stamp mode: epoch seconds when the source opened
        self._reply_timeout = 0.25      # s without a decoded frame until the trigger is repeated
        self.timeouts = 0               # unanswered triggers ("frame" mode)
        self.error = None               # text of an error that ended the acquisition
        self.source_backlog = 0.0       # highest fill level of the receive buffer, 0 … 1
        self.lost = 0                   # samples discarded (acquisition process only)
        self.queue_bytes = 0            # samples waiting for the GUI process (the same)
        self.uses_process = False
        self.samples = 0
        self.bytes = 0
        self.opened = threading.Event()

    @property
    def produced(self):
        return self.samples

    def stop(self):
        self._stop_evt.set()

    def request_trigger(self):
        """Send the trigger byte once (called from the GUI thread)."""
        self._trigger_evt.set()

    def run(self):
        try:
            self.source.open()
        except Exception as ex:
            self.error = f"Could not open {self.source.describe()}:\n{ex}"
            self.opened.set()
            return
        # time stamps: epoch seconds that never run backwards during this run (perf_counter
        # counted from the clock's time at the start)
        self.epoch, p0 = time.time(), time.perf_counter()
        self.opened.set()
        try:
            frame_mode = self._trigger_mode == "frame"
            # a triggered reply is followed by silence; free running data only stop at the end
            quiet = 0.003 if self._trigger_mode != "off" else 0.02 if self.timed else 0.1
            last_rx = due = time.perf_counter()
            waiting = False                          # a trigger is waiting for its frame
            sent_at = 0.0
            while not self._stop_evt.is_set():
                if self._trigger_evt.is_set():
                    self._trigger_evt.clear()
                    if self._trigger_mode != "off":
                        self.source.write(self._trigger_byte)
                if frame_mode:
                    now = time.perf_counter()
                    # repeat only on a silent line, never into a reply that is still arriving
                    if waiting and now - max(sent_at, last_rx) > self._reply_timeout:
                        waiting = False
                        self.timeouts += 1
                    if not waiting:
                        if now >= due:
                            self.source.write(self._trigger_byte)
                            sent_at, waiting = now, True
                            # keeps the average rate, without a burst after a long delay
                            due = max(due + self._period, now)
                        elif due - now < 0.004:
                            time.sleep(due - now)
                            continue
                data = self.source.read()
                stamp = self.epoch + (time.perf_counter() - p0) if self.timed else None
                self.source_backlog = max(self.source_backlog,
                                          getattr(self.source, "fill", 0.0))
                if data:
                    last_rx = time.perf_counter()
                    self.bytes += len(data)
                    rows = self.decoder.feed(data, stamp)
                elif time.perf_counter() - last_rx >= quiet:
                    rows = self.decoder.flush()
                else:
                    continue
                if len(rows):
                    waiting = False
                    if self.timed:          # the store is the queue of the acquisition process
                        self.store.append(rows, self.decoder.times)
                    else:
                        self.store.append(rows)
                    rec = self.recorder
                    if rec is not None:      # with the store index of the first row
                        rec.write(rows, self.store.count - len(rows))
                    self.samples += len(rows)
        except Exception as ex:
            self.error = f"Acquisition stopped: {type(ex).__name__}: {ex}"
            traceback.print_exc()
        finally:
            try:
                self.source.close()
            except Exception:
                pass
