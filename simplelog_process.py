"""
simplelog_process.py — acquisition in a process of its own (used above 10 kS/s and for "time
stamp on arrival", where the screen must not delay the time stamps).

The child process reads the interface and decodes the frames, so the screen updates of the GUI
(another process, another Python interpreter lock) can never hold up the reading. It sends the
samples, already in their storage type, to the GUI process, where a receiver thread appends
them to the sample memory and to the recording. While the GUI process is behind, they wait in a
queue in the child; only when that queue is full, samples are discarded and counted.

ProcessAcquisition offers what the GUI uses of simplelog_sources.Acquisition.
"""
import collections, multiprocessing, threading, time, traceback

import numpy as np

from simplelog_core import SignalConfig, FrameDecoder, record_dtype, store_dtypes, pack_rows
import simplelog_sources as sources

QUEUE_LIMIT = 256 << 20         # bytes of samples that may wait in the child
SEND_BLOCK = 1 << 20            # at most this much per message


class _Sink:
    """Stands in for the sample memory in the child: queues the samples for the GUI process."""

    def __init__(self, dtype):
        self.dtype = dtype
        self.lock = threading.Lock()
        self.queue = collections.deque()
        self.bytes = 0
        self.lost = 0

    def append(self, rows, times=None):
        data = pack_rows(rows, self.dtype, times).tobytes()
        with self.lock:
            if self.bytes + len(data) > QUEUE_LIMIT:
                self.lost += len(rows)
                return
            self.queue.append(data)
            self.bytes += len(data)

    def take(self):
        """The oldest waiting samples, joined up to SEND_BLOCK bytes (b"" = none)."""
        parts, size = [], 0
        with self.lock:
            while self.queue and size < SEND_BLOCK:
                parts.append(self.queue.popleft())
                size += len(parts[-1])
            self.bytes -= size
        return b"".join(parts)


def _stats(acq, sink):
    d = acq.decoder
    peak, acq.source_backlog = acq.source_backlog, 0.0
    return {"bytes": acq.bytes, "timeouts": acq.timeouts, "dropped": d.dropped_bytes,
            "bad_lines": d.bad_lines, "got_len": d.received_frame_len(),
            "queue": sink.bytes, "lost": sink.lost, "backlog": peak}


def child_main(cfg_dict, dtypes, conn, ctrl):
    """Entry point of the acquisition process."""
    try:
        cfg = SignalConfig.from_dict(cfg_dict)
        sink = _Sink(record_dtype(dtypes, cfg.timed))
        acq = sources.Acquisition(cfg, sink)
        acq.start()
        acq.opened.wait()
        conn.send(("opened", acq.error, acq.source.describe(), acq.epoch))
        if acq.error:
            return
        next_stats = 0.0
        stopping = False
        while True:
            while ctrl.poll(0):
                cmd = ctrl.recv()
                if cmd == "stop":
                    stopping = True
                    acq.stop()
                elif cmd == "trigger":
                    acq.request_trigger()
            data = sink.take()
            if data:
                conn.send(("data", data))
            now = time.perf_counter()
            if now >= next_stats:
                conn.send(("stats", _stats(acq, sink)))
                next_stats = now + 0.1
            if not data:
                if not acq.is_alive() and not sink.queue:
                    break
                time.sleep(0.003)
            elif stopping:
                acq.join(0.001)
        conn.send(("stats", _stats(acq, sink)))
        conn.send(("done", acq.error))
    except (BrokenPipeError, EOFError, OSError):
        pass                                            # the GUI process is gone
    except Exception as ex:
        traceback.print_exc()
        try:
            conn.send(("done", f"Acquisition process: {type(ex).__name__}: {ex}"))
        except OSError:
            pass


class _DecoderStats:
    """The decoder runs in the child; this carries its counters."""

    def __init__(self, cfg):
        d = FrameDecoder(cfg)
        self.ascii = d.ascii
        self.sync = getattr(d, "sync", b"")
        self.end = getattr(d, "end", b"")
        self.frame_len = getattr(d, "frame_len", 0)
        self.dropped_bytes = 0
        self.bad_lines = 0
        self.got_len = None

    def received_frame_len(self):
        return self.got_len


class _SourceName:
    def __init__(self, text):
        self.text = text

    def describe(self):
        return self.text


class ProcessAcquisition:
    uses_process = True

    def __init__(self, cfg: SignalConfig, store):
        self.cfg = cfg
        self.store = store
        self.dtypes = store_dtypes(cfg)
        self.timed = cfg.timed
        self.rec_dtype = record_dtype(self.dtypes, self.timed)
        self.recorder = None
        self.decoder = _DecoderStats(cfg)
        self.source = _SourceName(sources.SOURCES.get(cfg.source, cfg.source))
        self.error = None
        self.samples = 0
        self.bytes = 0
        self.timeouts = 0
        self.lost = 0               # samples discarded because the queue was full
        self.queue_bytes = 0        # samples waiting in the child
        self.source_backlog = 0.0   # fill level of the interface's receive buffer, 0 … 1
        self.opened = threading.Event()
        ctx = multiprocessing.get_context("spawn")
        self._conn, data_out = ctx.Pipe(duplex=False)       # samples and counters: child -> GUI
        ctrl_in, self._ctrl = ctx.Pipe(duplex=False)        # stop / trigger: GUI -> child
        self._proc = ctx.Process(target=child_main, daemon=True, name="SimpleLog acquisition",
                                 args=(cfg.to_dict(), self.dtypes, data_out, ctrl_in))
        self._child_ends = (data_out, ctrl_in)
        self._thread = threading.Thread(target=self._receive, daemon=True,
                                        name="SimpleLog receiver")

    @property
    def produced(self):
        """Samples read from the interface so far, including those still waiting in the child
        (the input rate, not held up by the GUI process)."""
        return self.samples + self.queue_bytes // self.rec_dtype.itemsize

    def start(self):
        self._proc.start()
        for end in self._child_ends:
            end.close()
        self._thread.start()

    def _send(self, cmd):
        try:
            self._ctrl.send(cmd)
        except (OSError, ValueError):
            pass

    def stop(self):
        self._send("stop")

    def request_trigger(self):
        self._send("trigger")

    def is_alive(self):
        return self._thread.is_alive()

    def join(self, timeout=None):
        """Wait until every sample has arrived and the process has ended."""
        self._thread.join(timeout)
        self._proc.join(2.0)
        if self._proc.is_alive():
            self._proc.terminate()
            self._proc.join(1.0)

    def _receive(self):
        try:
            while True:
                if not self._conn.poll(0.2):
                    if not self._proc.is_alive() and not self._conn.poll(0):
                        self.error = self.error or "The acquisition process ended unexpectedly."
                        break
                    continue
                msg = self._conn.recv()
                kind = msg[0]
                if kind == "data":
                    rec = np.frombuffer(msg[1], dtype=self.rec_dtype)
                    recorder = self.recorder
                    if self.timed:          # epoch time stamps: both make them relative
                        self.store.append_stamped(rec)
                        if recorder is not None:
                            recorder.write_stamped(rec, self.store.count - len(rec))
                    else:
                        self.store.append_records(rec)
                        if recorder is not None:
                            recorder.write_records(rec, self.store.count - len(rec))
                    self.samples += len(rec)
                elif kind == "stats":
                    s = msg[1]
                    self.bytes, self.timeouts = s["bytes"], s["timeouts"]
                    self.lost, self.queue_bytes = s["lost"], s["queue"]
                    self.source_backlog = max(self.source_backlog, s["backlog"])
                    self.decoder.dropped_bytes = s["dropped"]
                    self.decoder.bad_lines = s["bad_lines"]
                    self.decoder.got_len = s["got_len"]
                elif kind == "opened":
                    self.error = msg[1]
                    self.source = _SourceName(msg[2])
                    if self.timed and not msg[1] and self.store.origin is None:
                        self.store.origin = msg[3]          # t = 0: the interface opened
                    self.opened.set()
                    if msg[1]:
                        break
                elif kind == "done":
                    self.error = msg[1]
                    break
        except EOFError:
            self.error = self.error or "The acquisition process ended unexpectedly."
        except Exception as ex:             # e.g. the disk is full
            traceback.print_exc()
            self.error = f"Storing the data failed: {type(ex).__name__}: {ex}"
            self._send("stop")
        finally:
            self.opened.set()


def create_acquisition(cfg: SignalConfig, store):
    """A thread up to 10 kS/s, a process of its own above and for time stamps."""
    if cfg.fast or cfg.timed:
        return ProcessAcquisition(cfg, store)
    return sources.Acquisition(cfg, store)
