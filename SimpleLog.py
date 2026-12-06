"""
SimpleLog — PyQt5 data logger with an oscilloscope style screen (sister of SimpleCAD).

Reads up to 8 channels from a COM port, the FTDI D2XX driver or the built-in demo generator
and shows them like an oscilloscope (CH1 yellow, CH2 blue, CH3 green, CH4 red, CH5 orange,
CH6 cyan, CH7 pink, CH8 lime) — but the memory is not limited to one screen: data start at t = 0
and every sample is kept (disk-backed buffer, 1 h of 4 × 64-bit channels at 10 kS/s = 1.15 GB)
until Clear.

Signal configuration (left dock "Signal", File → Open / Save Configuration, .slcfg = JSON):
  Rates         up to 1 MS/s. Above 10 kS/s: 1 channel up to 32 bit, 2 channels up to 16 bit,
                3 to 8 channels up to 8 bit each; binary frames, no 'Every frame' trigger; the
                interface is read and decoded in a process of its own (simplelog_process.py)
  Storage       every value in its own size (memory, disk, .slog); overload and disk warnings
  Interface     COM port (baud, data bits, parity, stop bits) · FTDI D2XX (device, UART /
                245 FIFO / 245 synchronous FIFO, baud, latency timer) · Demo generator (for
                debugging: listed only when started with --demo or SIMPLELOG_DEMO=1)
  Frame format  Binary: [sync bytes] value CH1, value CH2 … of the enabled channels in channel
                order, little / big endian; a frame is accepted only when the next frame starts
                with the sync bytes too (resynchronises after lost bytes). ASCII: one line per
                sample, values separated by comma / semicolon / tab / space.
  Sampling      sample rate up to 10 kS/s (100 µs); the time axis is sample index / rate, the
                measured rate is shown in the status bar.
  Time base     "Fixed sample rate" (above) or "Time stamp on arrival": the sample rate is not
                used; every sample is added with the time at which it arrived, so irregular data,
                bursts and pauses appear as they happened (no filters in the math channel).
  Channels      enable, name, unit, type (int / uint / float / double), bit size (8 … 64 bits
                for integers), gain and offset: value = raw × gain + offset. Raw values are
                stored, so name, unit, gain and offset can be changed at any time.

Screen: mouse wheel zooms the timeline (1-2-5 steps up to 20 s/div, then clock steps: 30 s,
1 min … 24 h; around the cursor), drag moves along it,
double-click fits all data; drag a channel's ground marker (left edge) to move it vertically.
The bar above the screen shows the whole buffer and the visible part (click / drag to jump).
While running, Follow keeps the newest data on screen (dragging back in time pauses it,
End / Follow resumes). The cursor readout shows every channel's value under the mouse.

Cursors (C time, V voltage; toolbar or the Cursors box in the Channels dock): drag the lines.
Time cursors T1 / T2 sit on the sample grid and show every channel's value at both and 1/Δt;
voltage cursors V1 / V2 belong to one channel (its unit) and show ΔV.
Selection zoom: right-drag (or Ctrl + drag) across the screen shows exactly the selected time range.
Measurements (Channels dock): min, max, pk-pk, mean, RMS, AC RMS, frequency, period, duty of the
shown channels over the screen or T1 … T2 (simplelog_measure.py).
Signal trigger (Channels dock): Off / Auto / Normal / Single on a rising or falling level crossing
of one channel; it places the screen (trigger point at Position %), drag the level marker at the
right edge; S = single sweep.
Limits (Channels dock): an upper and a lower limit per channel, dashed lines on the screen;
a crossing marks the time (red), optionally starts / stops the recording or stops; N / Shift+N.
Gap check (Signal → Channels): a counter channel that must go up by 1 per frame; where it
jumps, samples were lost on the way, marked like an alarm (amber).
Markers (M, Channels dock): numbered markers with a note at a time; saved in the .slog file
with the alarm marks and listed in the CSV export ("events" column).
Spectrum (F): amplitude spectrum of one channel below the screen (simplelog_fft.py), over the
screen or T1 … T2, window, dB / linear, log f.
XY (X): one channel against another right of the screen (simplelog_xy.py), lines or dots.
References (Channels dock): frozen or loaded copies of channels, drawn pale behind the live
traces, shiftable in time, on the time axis or fixed on the screen (simplelog_ref.py).
Math channel M (violet, Channels dock): A + B, A − B, A × B, A ÷ B (B = a channel or a constant)
or a Butterworth low- / high-pass of A (1st, 2nd, 4th order = 2 × 2nd-order sections, cut-off in
Hz), then × gain + offset; calculated in the background (simplelog_math.py, filters need scipy).
Toolbar: Start / Stop (Space), Record (R; writes a .slog recording file to the recording
folder, also starts the acquisition), Clear (Ctrl+Del), Fit all (Home), Follow (End),
Auto scale (A), zoom in / out (+ / -).
V/div per channel: Scale field (right dock), or mouse wheel on the channel's label below the
screen / on its marker; the trace stays where it is on the screen.
File: configurations, Open / Save Data (.slog), Export CSV (all or visible range).

Python 3.13, PyQt5 5.15, numpy 2.3, qt-modern-style 2.0.1 (as SimpleCAD); pyserial for COM
ports and ftd2xx (+ FTDI D2XX driver) for FTDI devices are optional.
"""
import sys, os, json, copy, math, time, datetime, traceback, ctypes, re, html, atexit
import multiprocessing, shutil, tempfile
import platform as sys_platform
from dataclasses import dataclass, asdict, replace

import numpy as np
from PyQt5.QtWidgets import (
    QApplication, QMainWindow, QWidget, QToolBar, QAction, QLabel, QDoubleSpinBox, QSpinBox,
    QLineEdit, QFileDialog, QVBoxLayout, QHBoxLayout, QGridLayout, QFormLayout, QDockWidget,
    QMessageBox, QPushButton, QFrame, QComboBox, QCheckBox, QGroupBox, QStackedWidget,
    QScrollArea, QToolButton, QSizePolicy, QProgressDialog, QDialog, QDialogButtonBox,
    QRadioButton, QStyle, QAbstractSpinBox, QMenu, QSplitter, QListWidget, QListWidgetItem)
from PyQt5.QtCore import (Qt, QPointF, QRectF, QRect, QSize, QTimer, QObject, QEvent, QDir,
                          QLocale, pyqtSignal, QT_VERSION_STR, PYQT_VERSION_STR, QByteArray)
from PyQt5.QtGui import (QImage, QPainter, QPen, QColor, QFont, QFontMetrics, QPolygonF, QIcon, QPixmap,
                         QPalette, QBrush, QKeySequence, QKeyEvent, QPainterPath, QTextDocument,
                         QDoubleValidator, QIntValidator)

try:
    import qt_modern_style
except Exception:                       # styling is optional
    qt_modern_style = None

from simplelog_core import (SignalConfig, ChannelConfig, SampleStore, Recorder, MAX_SAMPLE_RATE,
                            MAX_CHANNELS, CHANNEL_COLORS, DATA_TYPES, DELIMITERS,
                            parse_hex, si, time_formatter, fmt_span, fmt_duration, steps_125,
                            read_recording, read_recording_header, write_recording, write_csv,
                            MathConfig, MATH, OLD_MATH, MATH_COLOR, MATH_OPS, FILTER_ORDERS,
                            FAST_RATE, max_bits, store_dtypes, record_dtype,
                            MEMORY_MODES, MB, SCOPE_MB_DEFAULT, SCOPE_MB_MIN, SCOPE_MB_MAX,
                            ring_capacity, TIME_BASES)
import simplelog_sources as sources
import simplelog_process
import simplelog_math
from simplelog_measure import (QUANTITIES, LABELS as QUANTITY_LABELS, DEFAULT_QUANTITIES,
                               find_edges, find_gaps, gather, compute)
import simplelog_fft as fft
import simplelog_xy as xy
from simplelog_ref import capture as ref_capture, visible as ref_visible, \
    value_at as ref_value_at

APP_NAME = "SimpleLog"
APP_VERSION = "1.0"

QLocale.setDefault(QLocale.c())

if getattr(sys, "frozen", False):
    APP_DIR = os.path.dirname(sys.executable)
    RES_DIR = getattr(sys, "_MEIPASS", APP_DIR)
else:
    APP_DIR = RES_DIR = os.path.dirname(os.path.abspath(__file__))
ICON_DIR = os.path.join(RES_DIR, "icons")
SETTINGS_PATH = os.path.join(APP_DIR, "simplelog_settings.json")
ERROR_LOG = os.path.join(APP_DIR, "simplelog_error.txt")
# the demo generator is a source for debugging: listed only with --demo or SIMPLELOG_DEMO=1
SHOW_DEMO = "--demo" in sys.argv or os.environ.get("SIMPLELOG_DEMO") == "1"
# time/div: 1 µs … 20 s in 1-2-5 steps, then clock steps (a 1-2-5 step of 100 s would read
# "1.67 min"): 30 s, 1, 2, 5, 10, 20, 30 min, 1, 2, 3, 6, 12, 24 h
TDIV_STEPS = steps_125(1e-6, 20) + [30.0, 60.0, 120.0, 300.0, 600.0, 1200.0, 1800.0, 3600.0,
                                    7200.0, 10800.0, 21600.0, 43200.0, 86400.0]
VDIV_STEPS = steps_125(1e-9, 1e12)
GRID_X, GRID_Y = 10, 8                          # divisions
DISK_STOP = 1e9                # free bytes at which the acquisition is stopped
DISK_WARN = 3e9                 # free bytes / seconds left from which a warning is shown
DISK_WARN_S = 600
ALL_COLORS = tuple(CHANNEL_COLORS) + (MATH_COLOR,)   # CH1 … CH8, MATH
NVIEWS = MAX_CHANNELS + 1


def remap_channel(ch, math_index):
    """A channel number saved while the math channel had the number math_index (4 before
    there were 8 channels) -> today's number."""
    return MATH if ch == math_index else ch


def remap_views(items, math_index, default):
    """A list with one entry per channel and the math channel last, saved while the math
    channel had the number math_index -> NVIEWS entries in today's order."""
    out = [default() for _ in range(NVIEWS)]
    for i, item in enumerate(list(items)[:math_index + 1]):
        out[remap_channel(i, math_index)] = item
    return out
TRIG_MODES = (("off", "Off"), ("auto", "Auto"), ("normal", "Normal"), ("single", "Single"))
TRIG_HYST = 0.05                # trigger hysteresis, in divisions of the source channel
TRIG_SCAN = 1 << 20             # samples the trigger scans per tick, at most
LIMIT_ACTIONS = (("mark", "Mark only"), ("record", "Start recording"),
                 ("stop_rec", "Stop recording"), ("stop", "Stop acquisition"))
ALARM_COLOR = "#ff4d4d"
MARKER_COLOR = "#d6dce4"
ALARM_MAX = 10000               # alarm marks kept (the newest)
GAP_COLOR = "#ffb020"           # gap marks (counter channel jumped)
GAP_SCAN = 1 << 20              # samples the gap check reads per tick at most (then catches up)
REF_COLOR = "#8fa3b8"           # border of the References box
REF_MAX = 4                     # reference traces at a time


def gap_text(lost, before=None):
    """What a gap mark says: lost = counter step - 1 (samples missing; -1: the counter
    repeated; below: it went back), before: the counter before the jump."""
    n = int(round(lost))
    b = f" {before:.0f}" if before is not None and np.isfinite(before) else ""
    if n > 0:
        return f"gap: {n:,} sample{'s' if n != 1 else ''} missing" + \
            (f" after counter{b}" if b else "")
    if n == -1:
        return "gap: counter repeated" + b
    return f"gap: counter went back by {-n - 1:,}" + (f" from{b}" if b else "")


def ref_color(ch):
    """A reference trace: the channel colour, paler and half transparent."""
    c, grey = QColor(ALL_COLORS[ch]), QColor("#9aa3ae")
    return QColor((c.red() + grey.red()) // 2, (c.green() + grey.green()) // 2,
                  (c.blue() + grey.blue()) // 2, 165)
TRIG_STATES = {"wait": ("WAIT", "#d89a2a"), "trig": ("TRIG'D", "#2f8fc0"),
               "auto": ("AUTO", "#5d6673"), "done": ("SINGLE", "#5d6673")}


def fmt_left(seconds):
    if seconds >= 48 * 3600:
        return f"{seconds / 86400:.0f} days"
    if seconds >= 5400:
        return f"{seconds / 3600:.1f} h"
    return f"{seconds / 60:.0f} min" if seconds >= 90 else f"{seconds:.0f} s"


# ── error log ────────────────────────────────────────────────────────────────
RAM_SPARE = 512 << 20           # RAM that must stay free beside the scope memory


def available_ram():
    """Free physical memory in bytes, or None when unknown (not Windows)."""
    if os.name != "nt":
        return None

    class Status(ctypes.Structure):
        _fields_ = [("length", ctypes.c_ulong), ("load", ctypes.c_ulong)] + \
                   [(n, ctypes.c_ulonglong) for n in ("total", "avail", "page_total",
                                                       "page_avail", "virt_total",
                                                       "virt_avail", "ext")]
    st = Status()
    st.length = ctypes.sizeof(st)
    ok = ctypes.windll.kernel32.GlobalMemoryStatusEx(ctypes.byref(st))
    return st.avail if ok else None


def clock_text(epoch):
    """Time of day of an epoch time, to the millisecond."""
    return datetime.datetime.fromtimestamp(epoch).strftime("%H:%M:%S.%f")[:-3]


def fmt_length(seconds):
    """A record length: '16.3 s', '8.5 min', '2.4 h'."""
    if seconds < 1:
        return si(seconds, "s", 3)
    if seconds < 120:
        return f"{seconds:.3g} s" if seconds < 100 else f"{seconds:.0f} s"
    if seconds < 7200:
        return f"{seconds / 60:.1f} min"
    if seconds < 172800:
        return f"{seconds / 3600:.1f} h"
    return f"{seconds / 86400:.1f} days"


def _excepthook(etype, value, tb):
    text = "".join(traceback.format_exception(etype, value, tb))
    try:
        with open(ERROR_LOG, "a", encoding="utf-8") as f:
            f.write(f"[{datetime.datetime.now():%Y-%m-%d %H:%M:%S}] {APP_NAME} {APP_VERSION}\n"
                    f"{text.rstrip()}\n")
    except OSError:
        pass
    if sys.__stderr__ is not None:
        sys.__stderr__.write(text)


# ── theme (as SimpleCAD) ─────────────────────────────────────────────────────
def apply_dark_theme(app):
    stylesheet = ""
    if qt_modern_style is not None:
        stylesheet = qt_modern_style.get_stylesheet()
        stylesheet = re.sub(r"(?<![\w-])((?:selection-)?color\s*:\s*)#ffffff\b",
                            r"\g<1>#f2f4f7", stylesheet, flags=re.IGNORECASE)
        dark_colors = {
            "#ffffff": "#202329", "#f3f6fa": "#292e36", "#eaf0f7": "#363d47",
            "#f6f8fb": "#252930", "#dcebff": "#315f94", "#c9d3df": "#3b424d",
            "#aebbcd": "#596473", "#d7dee8": "#343a43", "#d3d9e2": "#3b424d",
            "#2b3442": "#e2e5e9", "#3a4758": "#aab2bd", "#16202f": "#f2f4f7",
            "#1f2a3a": "#e2e5e9", "#98a6b8": "#858b95", "#90ddd8": "#315f94",
        }
        stylesheet = re.sub(r"#[0-9a-fA-F]{6}\b",
                            lambda m: dark_colors.get(m.group().lower(), m.group()), stylesheet)
        for prefix, category in ((":/BASE/base/", "base"), (":/ASSETS/assets/", "assets")):
            icon_dir = os.path.join(qt_modern_style.get_package_dir(), "icons", category)
            stylesheet = stylesheet.replace(prefix, QDir.fromNativeSeparators(icon_dir) + "/")
    palette = QPalette()
    for role, color in ((QPalette.Window, "#202329"), (QPalette.WindowText, "#e2e5e9"),
                        (QPalette.Base, "#171a1f"), (QPalette.AlternateBase, "#252a31"),
                        (QPalette.ToolTipBase, "#303640"), (QPalette.ToolTipText, "#f2f4f7"),
                        (QPalette.Text, "#e2e5e9"), (QPalette.Button, "#2b3038"),
                        (QPalette.ButtonText, "#e2e5e9"), (QPalette.BrightText, "#ffffff"),
                        (QPalette.Link, "#80b7ff"), (QPalette.Highlight, "#315f94"),
                        (QPalette.HighlightedText, "#ffffff")):
        palette.setColor(role, QColor(color))
    for role in (QPalette.WindowText, QPalette.Text, QPalette.ButtonText):
        palette.setColor(QPalette.Disabled, role, QColor("#858b95"))
    app.setPalette(palette)
    app.setStyleSheet(stylesheet + """
        QWidget { color: #e2e5e9; }
        QMainWindow, QDialog, QMenuBar, QMenu, QToolBar, QDockWidget,
        QStatusBar, QFrame, QScrollArea, QGroupBox { background-color: #202329; }
        QMenuBar::item { padding: 4px 8px; background: transparent; }
        QMenuBar::item:selected, QMenu::item:selected { background-color: #35485f; }
        QMenu { border: 1px solid #3b424d; }
        QMenu::item { padding: 5px 24px 5px 8px; }
        QMenu::separator { height: 1px; background: #3b424d; margin: 4px 6px; }
        QToolBar { spacing: 4px; border: 0; }
        QToolBar::separator { background: #3b424d; width: 1px; margin: 4px; }
        QDockWidget::title {
            background-color: #292e36; padding: 5px; border-bottom: 1px solid #3b424d;
        }
        QGroupBox { border: 1px solid #3b424d; border-radius: 4px; margin-top: 14px;
                    padding: 6px 4px 4px 4px; }
        QGroupBox::title { subcontrol-origin: margin; left: 8px; padding: 0 4px;
                           color: #aab2bd; }
        QLineEdit, QPlainTextEdit, QTextEdit, QAbstractSpinBox, QComboBox {
            background-color: #171a1f; border: 1px solid #3b424d;
            border-radius: 3px; selection-background-color: #315f94; selection-color: #ffffff;
        }
        QLineEdit:focus, QAbstractSpinBox:focus, QComboBox:focus { border-color: #548ac2; }
        QLineEdit:disabled, QAbstractSpinBox:disabled, QComboBox:disabled {
            color: #858b95; background-color: #1c1f24; border-color: #30353d;
        }
        QAbstractSpinBox { padding: 2px 2px 2px 5px; min-height: 22px; }
        QLineEdit { padding: 2px 5px; min-height: 22px; }
        QAbstractSpinBox QLineEdit, QComboBox QLineEdit {
            padding: 0; min-height: 0; border: 0; background: transparent;
        }
        QAbstractSpinBox::up-button, QAbstractSpinBox::down-button {
            subcontrol-origin: border; width: 16px;
            background-color: #2b3038; border-left: 1px solid #3b424d;
        }
        QAbstractSpinBox::up-button { subcontrol-position: top right; }
        QAbstractSpinBox::down-button { subcontrol-position: bottom right; }
        QAbstractSpinBox::up-arrow { image: url(@ICONS@/arrow_up.png); width: 9px; height: 6px; }
        QAbstractSpinBox::down-arrow { image: url(@ICONS@/arrow_down.png); width: 9px; height: 6px; }
        QComboBox { padding: 2px 6px; min-height: 22px; }
        QComboBox::drop-down { border: 0; padding-right: 4px; }
        QComboBox QAbstractItemView {
            background-color: #202329; border: 1px solid #3b424d;
            selection-background-color: #315f94;
        }
        QPushButton, QToolButton {
            background-color: #2b3038; border: 1px solid #424a56;
            border-radius: 3px; padding: 4px 7px;
        }
        QPushButton:hover, QToolButton:hover { background-color: #363d47; }
        QPushButton:pressed, QToolButton:pressed { background-color: #252a31; }
        QPushButton:checked, QToolButton:checked {
            background-color: #315f94; border-color: #548ac2;
        }
        QPushButton:disabled, QToolButton:disabled {
            color: #858b95; background-color: #252930; border-color: #343a43;
        }
        QCheckBox::indicator, QCheckBox::indicator:unchecked, QCheckBox::indicator:hover {
            width: 15px; height: 15px; border: 2px solid rgb(28, 198, 251);
            border-radius: 3px; background-color: #171a1f; image: none;
        }
        QCheckBox::indicator:checked { background-color: rgb(28, 198, 251); image: none; }
        QCheckBox::indicator:unchecked:hover { background-color: #263744; }
        QCheckBox::indicator:disabled, QCheckBox::indicator:unchecked:disabled {
            border-color: #3b5866; background-color: #1c1f24; image: none;
        }
        QCheckBox::indicator:checked:disabled { background-color: #3b5866; image: none; }
        QScrollBar:vertical { background: #202329; width: 12px; margin: 0; }
        QScrollBar:horizontal { background: #202329; height: 12px; margin: 0; }
        QScrollBar::handle { background: #454d58; border-radius: 5px; min-height: 20px; }
        QScrollBar::handle:hover { background: #596473; }
        QScrollBar::add-line, QScrollBar::sub-line { width: 0; height: 0; }
        QToolTip {
            color: #f2f4f7; background-color: #303640; border: 1px solid #596473; padding: 2px;
        }
    """.replace("@ICONS@", QDir.fromNativeSeparators(ICON_DIR)))


def _set_dark_title_bar(window):
    if sys_platform.system() != "Windows":
        return
    try:
        dwmapi = ctypes.WinDLL("dwmapi", use_last_error=True)
        set_attribute = dwmapi.DwmSetWindowAttribute
        set_attribute.argtypes = [ctypes.c_void_p, ctypes.c_uint, ctypes.c_void_p, ctypes.c_uint]
        set_attribute.restype = ctypes.c_long
        enabled = ctypes.c_int(1)
        hwnd = ctypes.c_void_p(int(window.winId()))
        for attribute in (20, 19):
            if set_attribute(hwnd, attribute, ctypes.byref(enabled), ctypes.sizeof(enabled)) == 0:
                break
    except (OSError, AttributeError):
        pass


class _DarkTitleBarFilter(QObject):
    """Every window and dialog gets the dark Windows title bar (before it appears)."""

    def eventFilter(self, obj, event):
        if event.type() == QEvent.Show and isinstance(obj, QWidget) and obj.isWindow() \
                and obj.windowType() in (Qt.Window, Qt.Dialog):
            _set_dark_title_bar(obj)
        return False


class _DecimalPointFilter(QObject):
    """A comma typed into a number field becomes a dot."""

    def eventFilter(self, obj, event):
        if event.type() == QEvent.KeyPress and event.text() == "," and (
                isinstance(obj, QDoubleSpinBox)
                or (isinstance(obj, QLineEdit) and isinstance(obj.parent(), QDoubleSpinBox))):
            QApplication.sendEvent(obj, QKeyEvent(QEvent.KeyPress, Qt.Key_Period,
                                                  event.modifiers(), "."))
            return True
        return False


# ── icons ────────────────────────────────────────────────────────────────────
ICON_BG, ICON_LINE, ICON_FILL, ICON_ACCENT = "#1e2430", "#dbe6f0", "#2a3a50", "#1ec8ff"


def draw_icon(name, s=64):
    """Toolbar icons in SimpleCAD's style (dark square, light outline, cyan accent)."""
    pm = QPixmap(s, s)
    pm.fill(QColor(ICON_BG))
    p = QPainter(pm)
    p.setRenderHint(QPainter.Antialiasing)
    k = s / 64.0
    p.scale(k, k)
    line = QPen(QColor(ICON_LINE), 4, Qt.SolidLine, Qt.RoundCap, Qt.RoundJoin)
    accent = QPen(QColor(ICON_ACCENT), 5, Qt.SolidLine, Qt.RoundCap, Qt.RoundJoin)
    if name == "start":
        p.setPen(line); p.setBrush(QColor("#3ddc5a"))
        p.drawPolygon(QPolygonF([QPointF(20, 12), QPointF(52, 32), QPointF(20, 52)]))
    elif name == "stop":
        p.setPen(line); p.setBrush(QColor("#ff4d4d"))
        p.drawRoundedRect(QRectF(15, 15, 34, 34), 4, 4)
    elif name == "record":
        p.setPen(line); p.setBrush(Qt.NoBrush)
        p.drawEllipse(QPointF(32, 32), 22, 22)
        p.setPen(Qt.NoPen); p.setBrush(QColor("#ff3b3b"))
        p.drawEllipse(QPointF(32, 32), 14, 14)
    elif name == "clear":
        p.setPen(line); p.setBrush(QColor(ICON_FILL))
        p.drawRoundedRect(QRectF(18, 20, 28, 34), 3, 3)
        p.drawLine(QPointF(12, 20), QPointF(52, 20))
        p.drawLine(QPointF(26, 12), QPointF(38, 12))
        p.setPen(accent)
        for x in (26, 32, 38):
            p.drawLine(QPointF(x, 28), QPointF(x, 46))
    elif name == "fit":
        p.setPen(line)
        p.drawLine(QPointF(10, 14), QPointF(10, 50)); p.drawLine(QPointF(54, 14), QPointF(54, 50))
        p.setPen(accent)
        p.drawLine(QPointF(17, 32), QPointF(47, 32))
        p.drawPolyline(QPolygonF([QPointF(25, 24), QPointF(17, 32), QPointF(25, 40)]))
        p.drawPolyline(QPolygonF([QPointF(39, 24), QPointF(47, 32), QPointF(39, 40)]))
    elif name == "follow":
        p.setPen(line)
        p.drawLine(QPointF(52, 12), QPointF(52, 52))
        p.setPen(accent)
        p.drawLine(QPointF(12, 32), QPointF(43, 32))
        p.drawPolyline(QPolygonF([QPointF(33, 22), QPointF(43, 32), QPointF(33, 42)]))
    elif name in ("cursor_t", "cursor_v"):
        if name == "cursor_v":              # the same picture turned: two level lines
            p.translate(0, 64)
            p.rotate(-90)
        p.setPen(QPen(QColor(ICON_ACCENT), 4, Qt.DashLine, Qt.FlatCap))
        p.drawLine(QPointF(19, 9), QPointF(19, 55))
        p.drawLine(QPointF(45, 9), QPointF(45, 55))
        p.setPen(line)
        p.drawLine(QPointF(23, 32), QPointF(41, 32))
        p.drawPolyline(QPolygonF([QPointF(28, 26), QPointF(22, 32), QPointF(28, 38)]))
        p.drawPolyline(QPolygonF([QPointF(36, 26), QPointF(42, 32), QPointF(36, 38)]))
    elif name == "autoscale":
        p.setPen(line)
        p.drawLine(QPointF(14, 10), QPointF(50, 10)); p.drawLine(QPointF(14, 54), QPointF(50, 54))
        p.setPen(accent)
        p.drawLine(QPointF(32, 17), QPointF(32, 47))
        p.drawPolyline(QPolygonF([QPointF(24, 25), QPointF(32, 17), QPointF(40, 25)]))
        p.drawPolyline(QPolygonF([QPointF(24, 39), QPointF(32, 47), QPointF(40, 39)]))
    elif name in ("zoom_in", "zoom_out"):
        p.setPen(line); p.setBrush(QColor(ICON_FILL))
        p.drawEllipse(QPointF(27, 27), 16, 16)
        p.drawLine(QPointF(39, 39), QPointF(54, 54))
        p.setPen(accent)
        p.drawLine(QPointF(20, 27), QPointF(34, 27))
        if name == "zoom_in":
            p.drawLine(QPointF(27, 20), QPointF(27, 34))
    elif name == "screenshot":                  # camera
        p.setPen(line); p.setBrush(QColor(ICON_FILL))
        p.drawRoundedRect(QRectF(23, 12, 18, 10), 2, 2)
        p.drawRoundedRect(QRectF(8, 19, 48, 34), 5, 5)
        p.setPen(accent); p.setBrush(Qt.NoBrush)
        p.drawEllipse(QPointF(32, 36), 10, 10)
        p.setPen(Qt.NoPen); p.setBrush(QColor(ICON_ACCENT))
        p.drawEllipse(QPointF(48, 26), 2.5, 2.5)
    elif name == "marker":                      # a flag on a pole
        p.setPen(line)
        p.drawLine(QPointF(18, 8), QPointF(18, 56))
        p.setPen(Qt.NoPen); p.setBrush(QColor(ICON_ACCENT))
        p.drawPolygon(QPolygonF([QPointF(20, 10), QPointF(50, 18), QPointF(20, 30)]))
    elif name == "spectrum":                    # lines of a spectrum over a base line
        p.setPen(line)
        p.drawLine(QPointF(8, 54), QPointF(56, 54))
        p.setPen(accent)
        for x, h in ((14, 12), (22, 36), (30, 18), (38, 26), (46, 9), (52, 14)):
            p.drawLine(QPointF(x, 48), QPointF(x, 48 - h))
    elif name == "xy":                          # a Lissajous figure (1 : 2) on two axes
        p.setPen(line)
        p.drawLine(QPointF(8, 32), QPointF(56, 32))
        p.drawLine(QPointF(32, 8), QPointF(32, 56))
        p.setPen(QPen(QColor(ICON_ACCENT), 4)); p.setBrush(Qt.NoBrush)
        p.drawPolygon(QPolygonF([QPointF(32 + 21 * math.sin(a), 32 - 19 * math.sin(2 * a))
                                 for a in np.linspace(0, 2 * math.pi, 48, endpoint=False)]))
    elif name == "refresh":
        p.setPen(accent); p.setBrush(Qt.NoBrush)
        p.drawArc(QRectF(14, 14, 36, 36), 60 * 16, 280 * 16)
        p.drawPolyline(QPolygonF([QPointF(42, 8), QPointF(43, 18), QPointF(33, 19)]))
    elif name == "app":
        p.setPen(QPen(QColor(ICON_LINE), 3)); p.setBrush(QColor("#0b0d10"))
        p.drawRoundedRect(QRectF(5, 9, 54, 46), 5, 5)
        p.setPen(QPen(QColor("#2c3440"), 1))
        for i in range(1, 6):
            p.drawLine(QPointF(5 + i * 9, 11), QPointF(5 + i * 9, 53))
        for i in range(1, 4):
            p.drawLine(QPointF(7, 9 + i * 11.5), QPointF(57, 9 + i * 11.5))
        p.setClipRect(QRectF(7, 11, 50, 42))
        for c, (f, a, off) in zip(CHANNEL_COLORS, ((1.0, 7, 22), (0.5, 5, 30), (2.0, 4, 40),
                                                   (0.7, 6, 46))):
            pts = [QPointF(x, off - a * math.sin(f * (x - 5) / 6.0)) for x in range(5, 60, 2)]
            p.setPen(QPen(QColor(c), 2.4))
            p.drawPolyline(QPolygonF(pts))
    p.end()
    return pm


def save_jpg(img, path):
    """A JPG at the best quality: 100 and full colour resolution (4:4:4) with Pillow. Qt alone
    always halves the colour resolution (4:2:0), which smears thin coloured lines."""
    img = img.convertToFormat(QImage.Format_RGB888)
    try:
        from PIL import Image
    except ImportError:
        return img.save(path, "JPG", 100)
    data = img.constBits().asstring(img.bytesPerLine() * img.height())
    Image.frombuffer("RGB", (img.width(), img.height()), data, "raw", "RGB",
                     img.bytesPerLine(), 1).save(path, "JPEG", quality=100, subsampling=0)
    return True


_ICONS = {}


def icon(name):
    """PNG from icons/ when it exists (SimpleCAD's file icons), else a drawn one."""
    if name not in _ICONS:
        path = os.path.join(ICON_DIR, name + ".png")
        if os.path.exists(path):
            _ICONS[name] = QIcon(path)
        else:
            ic = QIcon()
            for sz in (16, 24, 32, 48, 64, 128):
                ic.addPixmap(draw_icon(name, sz))
            _ICONS[name] = ic
    return _ICONS[name]


# ── small widgets ────────────────────────────────────────────────────────────
class EngSpin(QDoubleSpinBox):
    """Number field with a wide range, shown with 6 significant digits ('1e-06', '2500').
    steps125=True: the arrows / wheel step through 1-2-5 values (scale per division)."""

    _PARTIAL = re.compile(r"^[+-]?(\d+\.?\d*|\.\d*)?([eE][+-]?\d*)?$")

    def __init__(self, lo, hi, value=0.0, steps125=False, parent=None):
        super().__init__(parent)
        self.steps125 = steps125
        self.setDecimals(15)
        self.setRange(lo, hi)
        self.setKeyboardTracking(False)
        self.setValue(value)
        self.setAccelerated(True)

    def textFromValue(self, v):
        return f"{v:.6g}"

    def _number(self, text):
        """The text without prefix and unit."""
        t = text.strip()
        pre, suf = self.prefix().strip(), self.suffix().strip()
        if pre and t.startswith(pre):
            t = t[len(pre):]
        if suf and t.endswith(suf):
            t = t[:-len(suf)]
        return t.strip().replace(",", ".")

    def valueFromText(self, text):
        try:
            return float(self._number(text))
        except ValueError:
            return self.value()

    def validate(self, text, pos):
        from PyQt5.QtGui import QValidator
        t = self._number(text)
        try:
            float(t)
            return QValidator.Acceptable, text, pos
        except ValueError:
            return (QValidator.Intermediate if self._PARTIAL.match(t) else QValidator.Invalid,
                    text, pos)

    def fixup(self, text):
        return self.textFromValue(self.value())

    def stepBy(self, n):
        v = self.value()
        if self.steps125:
            i = int(np.searchsorted(VDIV_STEPS, v * 0.9999))
            if n > 0 and i < len(VDIV_STEPS) and VDIV_STEPS[i] <= v * 1.0001:
                i += 1
            i = i + n - 1 if n > 0 else i + n
            self.setValue(VDIV_STEPS[max(0, min(len(VDIV_STEPS) - 1, i))])
        else:
            step = 10 ** math.floor(math.log10(abs(v))) / 10 if v else 0.1
            self.setValue(v + n * step)


SPIN_SAMPLE = "-0.000806"           # a long number, for the width of number fields


def field_width(w, text=SPIN_SAMPLE):
    """Width of input field w that shows text: padding, border and the arrows or the
    drop-down button come on top."""
    w.ensurePolished()
    extra = 48 if isinstance(w, QComboBox) else 44 if isinstance(w, QAbstractSpinBox) else 20
    return w.fontMetrics().horizontalAdvance(text) + extra


def set_widths(width, *widgets):
    """One fixed width for all widgets (at least what each combo box needs for its longest
    item), so they line up and keep their size when the panel gets wider."""
    for w in widgets:
        if isinstance(w, QComboBox):
            w.setSizeAdjustPolicy(QComboBox.AdjustToContents)
            w.ensurePolished()
            width = max(width, w.sizeHint().width())
    for w in widgets:
        w.setFixedWidth(width)
    return width


def _grid_cells(grid, col):
    """Widgets in column col of grid that do not span other columns."""
    out = []
    for i in range(grid.count()):
        _, c, _, cs = grid.getItemPosition(i)
        w = grid.itemAt(i).widget()
        if c == col and cs == 1 and w is not None:
            out.append(w)
    return out


def align_grid_columns(grids, label_cols=(), field_cols=()):
    """The same columns in several grids: a label column as wide as its widest label, the
    fields of a field column all as wide as the widest of them."""
    for col in label_cols:
        width = max((w.sizeHint().width() for g in grids for w in _grid_cells(g, col)),
                    default=0)
        for g in grids:
            g.setColumnMinimumWidth(col, width)
    for col in field_cols:
        cells = [w for g in grids for w in _grid_cells(g, col)]
        width = max((w.minimumWidth() for w in cells), default=0)
        for w in cells:
            w.setFixedWidth(width)


def align_form_labels(forms):
    """Left aligned labels, as wide as the widest of all forms, so the fields of all groups
    start at the same place."""
    labels = []
    for f in forms:
        f.setLabelAlignment(Qt.AlignLeft | Qt.AlignVCenter)
        for r in range(f.rowCount()):
            item = f.itemAt(r, QFormLayout.LabelRole)
            if item is not None and item.widget() is not None:
                labels.append(item.widget())
    width = max((w.sizeHint().width() for w in labels), default=0)
    for w in labels:
        w.setMinimumWidth(width)


def interp_icon(steps, color):
    """Small trace: a step line (steps) or a sloped line (linear), in the channel colour."""
    pm = QPixmap(32, 24)
    pm.fill(Qt.transparent)
    p = QPainter(pm)
    p.setRenderHint(QPainter.Antialiasing, not steps)
    p.setPen(QPen(QColor(color), 2.6))
    if steps:
        pts = [(2, 19), (10, 19), (10, 5), (20, 5), (20, 14), (30, 14)]
    else:
        pts = [(2, 19), (10, 5), (20, 14), (30, 8)]
    p.drawPolyline(QPolygonF([QPointF(x, y) for x, y in pts]))
    p.end()
    return QIcon(pm)


def color_swatch(color, w=12, h=12):
    lab = QLabel()
    lab.setFixedSize(w, h)
    lab.setStyleSheet(f"background:{color};border:1px solid #101215;border-radius:2px;")
    return lab


# ── channel display settings ─────────────────────────────────────────────────
@dataclass
class ChannelView:
    show: bool = True
    scale: float = 1.0          # unit per division
    pos: float = 0.0            # divisions above the centre line
    steps: bool = False         # interpolation: False = linear, True = steps (value held)


@dataclass
class TriggerSettings:
    """Signal trigger: places the screen at a level crossing of one channel."""
    mode: str = "off"           # off | auto | normal | single
    source: int = 0             # channel (MATH included)
    rising: bool = True
    level: float = 0.0          # in the units of the source channel
    pre: float = 50.0           # trigger point, % of the screen from the left edge

    @classmethod
    def from_dict(cls, d):
        names = cls.__dataclass_fields__
        t = cls(**{k: v for k, v in (d or {}).items() if k in names})
        if t.mode not in dict(TRIG_MODES):
            t.mode = "off"
        return t


@dataclass
class ChannelLimits:
    """Limit alarm of one channel: crossing an enabled limit marks the time (and may start or
    stop the recording, or stop the acquisition)."""
    upper_on: bool = False
    upper: float = 1.0          # in the units of the channel
    lower_on: bool = False
    lower: float = -1.0

    @classmethod
    def from_dict(cls, d):
        names = cls.__dataclass_fields__
        return cls(**{k: v for k, v in (d or {}).items() if k in names})


@dataclass
class FftSettings:
    """Spectrum view below the screen."""
    source: int = 0             # channel (MATH included)
    window: str = "hann"
    db: bool = True             # dB (re 1 unit) or linear amplitude
    log_f: bool = False         # logarithmic frequency axis
    remove_mean: bool = False
    shown: bool = False

    @classmethod
    def from_dict(cls, d):
        names = cls.__dataclass_fields__
        s = cls(**{k: v for k, v in (d or {}).items() if k in names})
        if s.window not in fft.WINDOW_LABELS:
            s.window = "hann"
        return s


@dataclass
class XySettings:
    """XY view right of the screen: one channel against another."""
    x: int = 0                  # channels (MATH included)
    y: int = 1
    draw: str = "auto"          # auto | lines | dots
    shown: bool = False

    @classmethod
    def from_dict(cls, d):
        names = cls.__dataclass_fields__
        s = cls(**{k: v for k, v in (d or {}).items() if k in names})
        if s.draw not in dict(xy.DRAW_MODES):
            s.draw = "auto"
        return s


@dataclass
class Reference:
    """A frozen or loaded copy of some channels, drawn pale behind the live traces."""
    n: int                      # R1, R2 …
    name: str
    traces: list                # [(channel, times, values)], values in the channel's unit
    units: dict                 # {channel: unit}
    titles: dict                # {channel: "CH2 Motor current"}
    span: float = 0.0           # time it covers
    reduced: bool = False       # min / max columns instead of every sample
    show: bool = True
    shift: float = 0.0          # s, added to its times
    screen: bool = False        # fixed on the screen: its times count from the trigger point


def nice_step(span, n):
    """1-2-5 step that divides span into about n parts (at least)."""
    raw = span / max(1, n)
    if not raw > 0:
        return 1.0
    e = 10 ** math.floor(math.log10(raw))
    for k in (1, 2, 5, 10):
        if k * e >= raw * 0.999:
            return k * e
    return 10 * e


def fmt_quantity(key, v, unit):
    if not np.isfinite(v):
        return "—"
    if key == "freq":
        return si(v, "Hz", 5)
    if key == "period":
        return si(v, "s", 5)
    if key == "duty":
        return f"{100 * v:.1f} %"
    return si(v, unit, 4)


def fast_polygon(xs, ys):
    n = len(xs)
    poly = QPolygonF()
    poly.fill(QPointF(), n)
    try:
        ptr = poly.data()
        ptr.setsize(n * 16)
        a = np.frombuffer(ptr, dtype=np.float64).reshape(n, 2)
        a[:, 0] = xs
        a[:, 1] = ys
    except Exception:
        poly = QPolygonF([QPointF(float(x), float(y)) for x, y in zip(xs, ys)])
    return poly


def _runs(mask):
    """[(a, b)] index ranges where mask is True."""
    if not len(mask):
        return []
    d = np.diff(np.r_[0, mask.astype(np.int8), 0])
    return list(zip(np.flatnonzero(d == 1), np.flatnonzero(d == -1)))


# ── oscilloscope screen ──────────────────────────────────────────────────────
class ScopeView(QWidget):
    hoverChanged = pyqtSignal(object)          # sample index under the mouse (float) or None
    viewChanged = pyqtSignal()

    TOP, BOTTOM, LEFT, RIGHT = 30, 46, 30, 26

    def __init__(self, main):
        super().__init__()
        self.main = main
        self.setMouseTracking(True)
        self.setMinimumSize(640, 380)
        self.setFocusPolicy(Qt.StrongFocus)
        self.tdiv_i = TDIV_STEPS.index(0.1)
        self.t_left = 0.0
        self.follow = True
        self.hover = None           # mouse position (QPointF) or None
        self._drag = None           # ("pan", x0, t0) | ("bar",) | ("marker", ch, y0, pos0)
        self._badges = []           # [(rect, channel)] of the labels below the screen
        self.tdiv_free = None       # time/div of a selection zoom (not a 1-2-5 step)
        self.font_small = QFont("Segoe UI", 8)
        self.font_mono = QFont("Consolas", 9)
        self.font_badge = QFont("Segoe UI", 9, QFont.Bold)

    # -- geometry / mapping --
    def grid_rect(self):
        r = self.rect()
        return QRectF(self.LEFT, self.TOP, r.width() - self.LEFT - self.RIGHT,
                      r.height() - self.TOP - self.BOTTOM)

    def bar_rect(self):
        g = self.grid_rect()
        return QRectF(g.left() + 350, 8, max(40.0, g.width() - 560), 12)

    def tdiv(self):
        return self.tdiv_free if self.tdiv_free is not None else TDIV_STEPS[self.tdiv_i]

    def span(self):
        return self.tdiv() * GRID_X

    def rate(self):
        st = self.main.store
        return st.rate if st.count else self.main.cfg.sample_rate

    def timed(self):
        """The data (or, before any, the next acquisition) are time stamped."""
        st = self.main.store
        return st.timed if st.count else self.main.cfg.timed

    def duration(self):
        """End of the time axis. Time stamped data end with the newest sample, but while
        running the axis goes on to the present, so pauses can be seen as they happen."""
        st = self.main.store
        if not st.count:
            return 0.0
        d = st.duration()
        if st.timed and self.main.running and st.origin is not None:
            d = max(d, time.time() - st.origin)
        return d

    def t_min(self):
        """Time of the oldest sample held (later than 0 once a ring buffer has wrapped)."""
        st = self.main.store
        return st.t_first() if st.count and st.first else 0.0

    def clamp(self):
        lo = self.t_min()
        self.t_left = min(max(lo, self.t_left), max(lo, self.duration() - self.span()))

    def update_follow(self):
        if self.follow:
            self.t_left = max(self.t_min(), self.duration() - self.span())

    def set_tdiv_index(self, i, anchor_frac=None):
        if self.tdiv_free is not None and i > self.tdiv_i and \
                TDIV_STEPS[self.tdiv_i] > self.tdiv_free * 1.0001:
            i -= 1                  # zooming out of a selection: the next 1-2-5 step first
        i = max(0, min(len(TDIV_STEPS) - 1, i))
        if i == self.tdiv_i and self.tdiv_free is None:
            return
        live = self.follow and self.main.running
        if anchor_frac is None:
            anchor_frac = 1.0 if live else 0.5
        t_anchor = self.t_left + anchor_frac * self.span()
        self.tdiv_i = i
        self.tdiv_free = None
        if live:
            self.update_follow()
        else:
            self.follow = False
            self.t_left = t_anchor - anchor_frac * self.span()
            self.clamp()
        self.viewChanged.emit()
        self.update()

    def fit_all(self):
        d = self.duration() - self.t_min()
        if d <= 0:
            return
        i = int(np.searchsorted(TDIV_STEPS, d / GRID_X * 0.9999))
        self.tdiv_i = min(i, len(TDIV_STEPS) - 1)
        self.tdiv_free = None
        self.t_left = self.t_min()
        self.follow = self.main.running
        self.update_follow()
        self.viewChanged.emit()
        self.update()

    def zoom_to(self, t0, t1):
        """Show exactly the time range t0 … t1 (mouse selection)."""
        t0, t1 = sorted((t0, t1))
        self.tdiv_free = max((t1 - t0) / GRID_X, TDIV_STEPS[0])
        self.tdiv_i = min(int(np.searchsorted(TDIV_STEPS, self.tdiv_free * 0.9999)),
                          len(TDIV_STEPS) - 1)
        self.follow = False
        self.t_left = max(0.0, t0)
        self.clamp()
        self.viewChanged.emit()
        self.update()

    def set_follow(self, on):
        self.follow = bool(on)
        self.update_follow()
        self.viewChanged.emit()
        self.update()

    def value_to_y(self, v, view, g):
        divh = g.height() / GRID_Y
        return g.center().y() - (v / view.scale + view.pos) * divh

    def x_to_time(self, x):
        g = self.grid_rect()
        return self.t_left + (x - g.left()) / g.width() * self.span()

    def marker_y(self, ch, g):
        view = self.main.views[ch]
        return g.center().y() - view.pos * g.height() / GRID_Y

    # -- painting --
    def paintEvent(self, _):
        p = QPainter(self)
        p.fillRect(self.rect(), QColor("#08090b"))
        g = self.grid_rect()
        self.update_follow()
        self.clamp()
        self._paint_grid(p, g)
        self._paint_limits(p, g)
        self._paint_references(p, g)
        self._paint_traces(p, g)
        self._paint_xy_time(p, g)
        self._paint_alarms(p, g)
        self._paint_event_markers(p, g)
        self._paint_selection(p, g)
        self._paint_measure_cursors(p, g)
        self._paint_markers(p, g)
        self._paint_trigger(p, g)
        self._paint_top(p, g)
        self._paint_bottom(p, g)
        self._paint_cursor(p, g)
        self._paint_warnings(p, g)
        p.end()

    def _paint_grid(self, p, g):
        p.setPen(QPen(QColor("#14171c")))
        p.setBrush(QColor("#0b0d10"))
        p.drawRect(g)
        dw, dh = g.width() / GRID_X, g.height() / GRID_Y
        p.setPen(QPen(QColor("#262c35"), 1, Qt.DotLine))
        for i in range(1, GRID_X):
            x = g.left() + i * dw
            p.drawLine(QPointF(x, g.top()), QPointF(x, g.bottom()))
        for i in range(1, GRID_Y):
            y = g.top() + i * dh
            p.drawLine(QPointF(g.left(), y), QPointF(g.right(), y))
        p.setPen(QPen(QColor("#3a424e"), 1))
        cx, cy = g.center().x(), g.center().y()
        for i in range(GRID_X * 5 + 1):
            x = g.left() + i * dw / 5
            p.drawLine(QPointF(x, cy - 3), QPointF(x, cy + 3))
        for i in range(GRID_Y * 5 + 1):
            y = g.top() + i * dh / 5
            p.drawLine(QPointF(cx - 3, y), QPointF(cx + 3, y))
        p.setPen(QPen(QColor("#4a5360"), 1))
        p.setBrush(Qt.NoBrush)
        p.drawRect(g)
        # restart markers (a new run started there)
        st = self.main.store
        if st.segments:
            p.setPen(QPen(QColor("#6b7380"), 1, Qt.DashLine))
            for idx in st.segments:
                t = st.time_of(idx)
                if idx > st.first and self.t_left <= t <= self.t_left + self.span():
                    x = g.left() + (t - self.t_left) / self.span() * g.width()
                    p.drawLine(QPointF(x, g.top()), QPointF(x, g.bottom()))

    def _paint_traces(self, p, g):
        st = self.main.store
        if not st.count and any(r.show for r in self.main.refs):
            return
        if not st.count:
            p.setPen(QColor("#5d6673"))
            p.setFont(QFont("Segoe UI", 11))
            p.drawText(g, Qt.AlignCenter,
                       "No data — press Start (Space) or Record (R)\n"
                       "Mouse wheel: zoom  ·  right-drag: zoom to the selection  ·  "
                       "drag: move along the timeline  ·  double-click: fit all")
            return
        t0 = self.t_left
        t1 = t0 + self.span()
        W = max(1, int(g.width()))
        envs = {}
        p.save()
        p.setClipRect(g.adjusted(1, 1, -1, -1))
        for ch in self.main.display_channels():
            view = self.main.views[ch]
            store, k = self.main.channel_source(ch)
            if not view.show or store is None:
                continue
            if id(store) not in envs:
                envs[id(store)] = store.envelope_time(t0, t1, W)
            self._draw_trace(p, g, envs[id(store)], k, self.main.channel_cfg(ch), view,
                             QColor(ALL_COLORS[ch]), t0, t1, store.timed)
        p.restore()

    def _draw_trace(self, p, g, env, k, c, view, color, t0, t1, timed):
        """One channel: column k of an envelope (see SampleStore.envelope_time)."""
        lim = 1e5
        p.setRenderHint(QPainter.Antialiasing, env[0] == "raw")
        # 1 px: Qt draws thin lines on a fast path; any wider pen goes through its outline
        # stroker, which takes 100 times longer for a noisy line of a few thousand points
        p.setPen(QPen(color, 1.0))
        if env[0] == "raw":
            times, rows = env[1], env[2]
            if not len(times):
                return
            xs = np.clip(g.left() + (times - t0) / (t1 - t0) * g.width(), -lim, lim)
            ys = np.clip(self.value_to_y(c.scale(rows[:, k]), view, g), -lim, lim)
            ok = np.isfinite(ys)
            if view.steps:
                p.setRenderHint(QPainter.Antialiasing, False)    # crisp edges
            for a, b in _runs(ok):
                if b - a >= 2:
                    if view.steps:          # each value held until the next sample
                        px = np.repeat(xs[a:b], 2)[1:]
                        py = np.repeat(ys[a:b], 2)[:-1]
                        p.drawPolyline(fast_polygon(px, py))
                    else:
                        p.drawPolyline(fast_polygon(xs[a:b], ys[a:b]))
            p.setRenderHint(QPainter.Antialiasing, True)
            shown = np.count_nonzero((times >= t0) & (times <= t1))
            if g.width() / max(1, shown) >= 7:      # few samples: mark each one
                p.setBrush(color)
                p.setPen(Qt.NoPen)
                for x, y, good in zip(xs, ys, ok):
                    if good:
                        p.drawEllipse(QPointF(x, y), 2.2, 2.2)
                p.setBrush(Qt.NoBrush)
        else:
            cols, mn, mx = env[1], env[2][:, k], env[3][:, k]
            vmin, vmax = c.scale(mn), c.scale(mx)
            if c.gain < 0:
                vmin, vmax = vmax, vmin
            y1 = np.clip(self.value_to_y(vmin, view, g), -lim, lim)    # lower value
            y2 = np.clip(self.value_to_y(vmax, view, g), -lim, lim)
            xs = g.left() + cols + 0.5
            ok = np.isfinite(y1) & np.isfinite(y2)
            # evenly spaced samples: an empty column is a gap in the data. Time stamped
            # samples: the line runs on to the next sample, as when they are drawn one by one
            brk = np.zeros(len(cols), bool) if timed else np.r_[False, np.diff(cols) > 1]
            ok_runs = []
            for a, b in _runs(ok):
                cuts = [a] + [i for i in np.flatnonzero(brk[a:b]) + a if i > a] + [b]
                ok_runs += list(zip(cuts[:-1], cuts[1:]))
            for a, b in ok_runs:
                n = b - a
                px = np.repeat(xs[a:b], 2)
                py = np.empty(2 * n)
                py[0::2] = y1[a:b]
                py[1::2] = y2[a:b]
                # even columns min->max, odd max->min: a continuous zig-zag
                py[2::4], py[3::4] = y2[a + 1:b:2], y1[a + 1:b:2]
                if n == 1:
                    py = np.array([y1[a], y2[a] - 0.5 if y2[a] == y1[a] else y2[a]])
                p.drawPolyline(fast_polygon(px, py))

    def _paint_references(self, p, g):
        """Reference traces, pale behind the live ones, each with its name "R1" where it
        enters the screen."""
        main = self.main
        refs = [r for r in main.refs if r.show]
        if not refs:
            return
        t0, t1 = self.t_left, self.t_left + self.span()
        W = max(1, int(g.width()))
        lim = 1e5
        p.save()
        p.setClipRect(g.adjusted(1, 1, -1, -1))
        p.setFont(self.font_small)
        fm = QFontMetrics(self.font_small)
        placed = []                     # label rectangles, so the labels do not overlap
        for r in refs:
            off = main.ref_offset(r)
            for ch, t, v in r.traces:
                view = main.views[ch]
                if not view.show:
                    continue
                tt, vv, reduced = ref_visible(t, v, t0 - off, t1 - off, W)
                if len(tt) < 2:
                    continue
                xs = np.clip(g.left() + (tt + off - t0) / (t1 - t0) * g.width(), -lim, lim)
                ys = np.clip(self.value_to_y(vv, view, g), -lim, lim)
                color = ref_color(ch)
                steps = view.steps and not reduced and not r.reduced
                p.setRenderHint(QPainter.Antialiasing, not steps and len(xs) < W)
                p.setPen(QPen(color, 1.0))
                ok = np.isfinite(ys)
                for a, b in _runs(ok):
                    if b - a < 2:
                        continue
                    if steps:
                        p.drawPolyline(fast_polygon(np.repeat(xs[a:b], 2)[1:],
                                                    np.repeat(ys[a:b], 2)[:-1]))
                    else:
                        p.drawPolyline(fast_polygon(xs[a:b], ys[a:b]))
                inside = np.flatnonzero(ok & (xs >= g.left()) & (xs <= g.right()))
                if len(inside):
                    i = inside[0]
                    y = min(max(float(ys[i]) - 4, g.top() + 12), g.bottom() - 4)
                    text = f"R{r.n}"
                    box = QRectF(max(float(xs[i]), g.left()) + 4, y - fm.ascent(),
                                 fm.width(text) + 4, fm.height())
                    while any(box.intersects(o) for o in placed):
                        box.translate(box.width(), 0)
                    placed.append(box)
                    p.setPen(color)
                    p.drawText(QPointF(box.left(), y), text)
        p.setRenderHint(QPainter.Antialiasing, False)
        p.restore()

    def _paint_xy_time(self, p, g):
        """The time of the point under the mouse in the XY view."""
        t = self.main.xy_hover_t
        if t is None or not self.t_left <= t <= self.t_left + self.span():
            return
        x = self.time_to_x(t)
        p.setPen(QPen(QColor(220, 225, 232, 150), 1, Qt.DashLine))
        p.drawLine(QPointF(x, g.top()), QPointF(x, g.bottom()))
        p.setFont(self.font_small)
        p.setPen(QColor("#e2e5e9"))
        p.drawText(QPointF(x + 4, g.top() + 12), "XY")

    def ref_lines(self, t):
        """Hover read-out lines of the shown references at screen time t."""
        out = []
        main = self.main
        for r in main.refs:
            if not r.show:
                continue
            off = main.ref_offset(r)
            for ch, tt, vv in r.traces:
                if not main.views[ch].show:
                    continue
                v = ref_value_at(tt, vv, t - off, main.views[ch].steps)
                if np.isfinite(v):
                    out.append((ref_color(ch), f"R{r.n} {r.titles.get(ch, '')}",
                                si(v, r.units.get(ch, ""), 5)))
        return out

    def time_to_x(self, t):
        g = self.grid_rect()
        return g.left() + (t - self.t_left) / self.span() * g.width()

    def y_to_value(self, y, view):
        g = self.grid_rect()
        divs = (g.center().y() - y) / (g.height() / GRID_Y)
        return (divs - view.pos) * view.scale

    def _cursor_lines(self):
        """[(kind, index, screen coordinate)] of the active cursors (kind "t": x, "v": y)."""
        cur = self.main.cursors
        out = []
        if cur.t_on:
            out += [("t", i, self.time_to_x(cur.t[i])) for i in (0, 1)]
        src = self.main.cursor_source()
        if cur.v_on and src is not None:
            g = self.grid_rect()
            out += [("v", i, self.value_to_y(cur.v[i], self.main.views[src], g))
                    for i in (0, 1)]
        return out

    def _paint_measure_cursors(self, p, g):
        lines = self._cursor_lines()
        if not lines:
            return
        src = self.main.cursor_source()
        p.save()
        p.setFont(self.font_badge)
        for kind, i, c in lines:
            vertical = kind == "t"
            lo, hi = (g.left(), g.right()) if vertical else (g.top(), g.bottom())
            inside = lo - 0.5 <= c <= hi + 0.5
            pc = min(max(c, lo), hi)
            color = QColor("#f2f4f7") if vertical else QColor(ALL_COLORS[src])
            if inside:
                p.setPen(QPen(color, 1, Qt.DashLine if i == 0 else Qt.DashDotLine))
                if vertical:
                    p.drawLine(QPointF(c, g.top()), QPointF(c, g.bottom()))
                else:
                    p.drawLine(QPointF(g.left(), c), QPointF(g.right(), c))
            name = ("T" if vertical else "V") + str(i + 1)
            if not inside:                  # off screen: the label shows the direction
                if vertical:
                    name = ("◀ " + name) if c < lo else (name + " ▶")
                else:
                    name = ("▲ " if c < lo else "▼ ") + name
            w = QFontMetrics(self.font_badge).width(name) + 10
            if vertical:                    # T1 label above T2, so close cursors stay readable
                r = QRectF(min(max(pc - w / 2, g.left()), g.right() - w),
                           g.top() + 2 + i * 18, w, 16)
            else:
                r = QRectF(g.right() - w - 2 - i * 4,
                           min(max(pc - 8, g.top() + 1), g.bottom() - 17), w, 16)
            p.setPen(QPen(color, 1))
            p.setBrush(QColor(20, 23, 28, 230))
            p.drawRoundedRect(r, 3, 3)
            p.drawText(r, Qt.AlignCenter, name)
        # the differences, at the bottom left of the screen
        cur = self.main.cursors
        texts = []
        if cur.t_on:
            dt = cur.t[1] - cur.t[0]
            freq = f"   1/Δt = {si(1 / abs(dt), 'Hz', 5)}" if dt else ""
            texts.append((QColor("#f2f4f7"), f"Δt = {si(dt, 's', 5)}{freq}"))
        if cur.v_on and src is not None:
            unit = self.main.channel_cfg(src).unit
            texts.append((QColor(ALL_COLORS[src]),
                          f"ΔV = {si(cur.v[1] - cur.v[0], unit, 5)}   "
                          f"({self.main.channel_name(src)})"))
        fm = QFontMetrics(self.font_badge)
        w = max(fm.width(t) for _, t in texts) + 16
        r = QRectF(g.left() + 8, g.bottom() - 8 - 18 * len(texts) - 6, w, 18 * len(texts) + 6)
        p.setPen(QPen(QColor("#3b424d")))
        p.setBrush(QColor(20, 23, 28, 225))
        p.drawRoundedRect(r, 4, 4)
        for k, (color, text) in enumerate(texts):
            p.setPen(color)
            p.drawText(QRectF(r.left() + 8, r.top() + 3 + 18 * k, w, 18),
                       Qt.AlignLeft | Qt.AlignVCenter, text)
        p.restore()

    def _cursor_at(self, pos):
        """(kind, index) of the cursor line (or off-screen label) under pos, or None."""
        g = self.grid_rect()
        if not g.adjusted(-2, -2, 2, 2).contains(pos):
            return None
        best = None
        for kind, i, c in self._cursor_lines():
            if kind == "t":
                d = abs(min(max(c, g.left()), g.right()) - pos.x())
            else:
                d = abs(min(max(c, g.top()), g.bottom()) - pos.y())
            if d <= 6 and (best is None or d <= best[0]):
                best = (d, kind, i)
        return None if best is None else best[1:]

    def _drag_cursor(self, kind, i, pos):
        g = self.grid_rect()
        if kind == "t":
            t = max(0.0, self.x_to_time(min(max(pos.x(), g.left()), g.right())))
            st = self.main.store
            if st.count:                    # on a sample (Δt: between two samples)
                t = st.time_of(st.nearest(t))
            self.main.cursors.t[i] = t
        else:
            src = self.main.cursor_source()
            if src is not None:
                y = min(max(pos.y(), g.top()), g.bottom())
                self.main.cursors.v[i] = self.y_to_value(y, self.main.views[src])
        self.main.update_measure()

    def _paint_selection(self, p, g):
        """The time range being selected for a zoom (right mouse button drag)."""
        if not self._drag or self._drag[0] != "zoom":
            return
        x0, x1 = sorted((self._drag[1], self._drag[2]))
        r = QRectF(x0, g.top(), max(1.0, x1 - x0), g.height())
        p.setPen(QPen(QColor(84, 138, 194), 1, Qt.DashLine))
        p.setBrush(QColor(84, 138, 194, 55))
        p.drawRect(r)
        dt = (x1 - x0) / g.width() * self.span()
        p.setFont(self.font_badge)
        p.setPen(QColor("#e2e5e9"))
        p.drawText(QRectF(x0, g.top() + 4, max(120.0, x1 - x0), 16), Qt.AlignHCenter,
                   f"Δt = {si(dt, 's', 4)}")

    def _paint_markers(self, p, g):
        """Ground markers (0 level of every channel) at the left edge."""
        chans = self.main.display_channels()
        p.setFont(self.font_badge)
        p.setRenderHint(QPainter.Antialiasing, True)
        for ch in chans:
            view = self.main.views[ch]
            if not view.show:
                continue
            y = self.marker_y(ch, g)
            col = QColor(ALL_COLORS[ch])
            label = self.main.channel_label(ch)
            x0, x1 = 4, g.left() - 2
            if y < g.top():
                poly = [QPointF(x0 + 6, g.top()), QPointF(x0 + 14, g.top() + 10),
                        QPointF(x0 - 2, g.top() + 10)]
                ty = g.top() + 22
            elif y > g.bottom():
                poly = [QPointF(x0 + 6, g.bottom()), QPointF(x0 + 14, g.bottom() - 10),
                        QPointF(x0 - 2, g.bottom() - 10)]
                ty = g.bottom() - 14
            else:
                poly = [QPointF(x0, y - 8), QPointF(x1 - 8, y - 8), QPointF(x1, y),
                        QPointF(x1 - 8, y + 8), QPointF(x0, y + 8)]
                ty = None
            p.setPen(Qt.NoPen)
            p.setBrush(col)
            p.drawPolygon(QPolygonF(poly))
            p.setPen(QColor("#08090b"))
            if ty is None:
                p.drawText(QRectF(x0, y - 8, x1 - x0 - 6, 16), Qt.AlignCenter, label)
            else:
                p.setPen(col)
                p.drawText(QRectF(0, ty - 8, g.left(), 16), Qt.AlignCenter, label)
        p.setRenderHint(QPainter.Antialiasing, False)

    def _paint_limits(self, p, g):
        """Limit lines: dashed, in the colour of the channel, named at the right end."""
        main = self.main
        p.save()
        p.setFont(self.font_small)
        fm = QFontMetrics(self.font_small)
        for ch in main.display_channels():
            view, lim = main.views[ch], main.limits[ch]
            if not view.show or not (lim.upper_on or lim.lower_on):
                continue
            col = QColor(ALL_COLORS[ch])
            unit = main.channel_cfg(ch).unit
            tag = main.channel_title(ch)
            for on, level, up in ((lim.upper_on, lim.upper, True),
                                  (lim.lower_on, lim.lower, False)):
                y = self.value_to_y(level, view, g)
                if not on or not g.top() <= y <= g.bottom():
                    continue
                p.setPen(QPen(col, 1, Qt.DashLine))
                p.drawLine(QPointF(g.left(), y), QPointF(g.right(), y))
                text = f"{tag} {'upper' if up else 'lower'}  {si(level, unit, 4)}"
                w = fm.width(text)
                ty = y - fm.height() - 1 if up else y + 1
                ty = min(max(ty, g.top() + 1), g.bottom() - fm.height() - 1)
                p.setPen(col)
                p.drawText(QRectF(g.right() - w - 8, ty, w + 4, fm.height()),
                           Qt.AlignRight | Qt.AlignVCenter, text)
        p.restore()

    def _paint_alarms(self, p, g):
        """Alarm marks: a red line through the screen and a triangle at its bottom edge; the
        alarm chosen with Previous / Next brighter."""
        main = self.main
        times = main.alarm_times()
        if not len(times):
            return
        t0, t1 = self.t_left, self.t_left + self.span()
        a, b = np.searchsorted(times, [t0, t1])
        if b <= a:
            return
        gap = np.array([main.alarms[i][2] == "gap" for i in range(a, b)], bool)
        p.save()
        for is_gap, color in ((False, QColor(ALARM_COLOR)), (True, QColor(GAP_COLOR))):
            xs = np.unique(np.round(self.time_to_x(times[a:b][gap == is_gap])).astype(np.int64))
            if not len(xs):
                continue
            p.setRenderHint(QPainter.Antialiasing, False)
            p.setPen(QPen(QColor(color.red(), color.green(), color.blue(), 80), 1))
            for x in xs:
                p.drawLine(QPointF(x, g.top()), QPointF(x, g.bottom()))
            p.setRenderHint(QPainter.Antialiasing, True)
            p.setPen(Qt.NoPen)
            p.setBrush(color)
            for x in xs:
                p.drawPolygon(QPolygonF([QPointF(x, g.bottom() - 10),
                                         QPointF(x + 5, g.bottom() - 1),
                                         QPointF(x - 5, g.bottom() - 1)]))
        sel = main.alarm_sel
        if sel is not None and sel < len(main.alarms) and t0 <= main.alarms[sel][0] <= t1:
            x = self.time_to_x(main.alarms[sel][0])
            p.setPen(QPen(QColor(GAP_COLOR if main.alarms[sel][2] == "gap" else ALARM_COLOR), 2))
            p.drawLine(QPointF(x, g.top()), QPointF(x, g.bottom()))
        p.restore()

    def _paint_event_markers(self, p, g):
        """Markers: a dashed line and a flag "M3" with the note at the top of the screen (below
        the trigger point flag while the trigger is on)."""
        main = self.main
        self._marker_flags = []
        if not main.markers:
            return
        t0, t1 = self.t_left, self.t_left + self.span()
        col = QColor(MARKER_COLOR)
        dark = QColor("#08090b")
        top = g.top() + (24 if main.trig.mode != "off" else 2)
        p.save()
        p.setFont(self.font_badge)
        fm = QFontMetrics(self.font_badge)
        sfm = QFontMetrics(self.font_small)
        shown = [i for i, m in enumerate(main.markers) if t0 <= m[0] <= t1]
        for k, i in enumerate(shown):
            t, n, note = main.markers[i]
            x = self.time_to_x(t)
            x_next = self.time_to_x(main.markers[shown[k + 1]][0]) if k + 1 < len(shown) \
                else g.right()
            p.setPen(QPen(col, 1, Qt.DashLine))
            p.drawLine(QPointF(x, top), QPointF(x, g.bottom()))
            label = f"M{n}"
            r = QRectF(x, top, fm.width(label) + 10, 16)
            p.setPen(Qt.NoPen)
            p.setBrush(col)
            p.drawRect(r)
            p.setPen(dark)
            p.drawText(r, Qt.AlignCenter, label)
            hit = QRectF(r)
            if note:
                p.setFont(self.font_small)
                room = int(min(220, x_next - r.right() - 6))     # up to the next flag
                text = note if room > 20 else ""
                if text:                        # a long note is cut at the room it has
                    tr = QRectF(r.right() + 4, top, min(sfm.width(text) + 2, room), 16)
                    p.fillRect(tr, QColor(8, 9, 11, 190))
                    p.setPen(col)
                    p.drawText(tr, Qt.AlignLeft | Qt.AlignVCenter, text)
                    hit = hit.united(tr)
                p.setFont(self.font_badge)
            self._marker_flags.append((hit, i))
        p.restore()

    def _event_marker_at(self, pos):
        """Index of the marker whose flag is under pos, or None."""
        for r, i in reversed(getattr(self, "_marker_flags", [])):
            if r.contains(pos):
                return i
        return None

    def _markers_near(self, x, px=4):
        t0, t1 = self.x_to_time(x - px), self.x_to_time(x + px)
        return [m for m in self.main.markers if t0 <= m[0] <= t1][-3:]

    def _alarms_near(self, x, px=4):
        """Alarms whose mark lies within px pixels of x (the newest few)."""
        times = self.main.alarm_times()
        if not len(times):
            return []
        a, b = np.searchsorted(times, [self.x_to_time(x - px), self.x_to_time(x + px)])
        return self.main.alarms[a:b][-3:]

    def _trigger_level_y(self, g):
        """(channel, y) of the trigger level marker, or None when the trigger is off."""
        main = self.main
        if main.trig.mode == "off":
            return None
        ch = main.trigger_source()
        if ch is None:
            return None
        return ch, self.value_to_y(main.trig.level, main.views[ch], g)

    def _paint_trigger(self, p, g):
        """Trigger level: a flag "T" at the right edge in the colour of the source channel
        (an arrow at the top / bottom when the level is off the screen), a dashed line while
        it is dragged or just changed. Trigger point: an orange flag "T" at the top of the
        screen, at the point of the sweep shown, else at Position %."""
        hit = self._trigger_level_y(g)
        if hit is None:
            return
        ch, y = hit
        col = QColor(ALL_COLORS[ch])
        dark = QColor("#08090b")
        p.save()
        p.setRenderHint(QPainter.Antialiasing, True)
        p.setFont(self.font_badge)
        recent = time.perf_counter() - self.main._trig_level_time < 1.5
        if (self._drag and self._drag[0] == "trig") or recent:
            if g.top() <= y <= g.bottom():
                p.setPen(QPen(col, 1, Qt.DashLine))
                p.drawLine(QPointF(g.left(), y), QPointF(g.right(), y))
        x0, x1 = g.right() + 1, g.right() + self.RIGHT - 2
        p.setPen(Qt.NoPen)
        p.setBrush(col)
        if y < g.top() or y > g.bottom():
            top = y < g.top()
            e = g.top() if top else g.bottom()
            s = 1 if top else -1
            p.drawPolygon(QPolygonF([QPointF((x0 + x1) / 2, e), QPointF(x1, e + s * 10),
                                     QPointF(x0, e + s * 10)]))
            p.setPen(col)
            p.drawText(QRectF(x0, e + s * 12 - (0 if top else 16), x1 - x0, 16),
                       Qt.AlignCenter, "T")
        else:
            p.drawPolygon(QPolygonF([QPointF(x0, y), QPointF(x0 + 8, y - 8), QPointF(x1, y - 8),
                                     QPointF(x1, y + 8), QPointF(x0 + 8, y + 8)]))
            p.setPen(dark)
            p.drawText(QRectF(x0 + 6, y - 8, x1 - x0 - 6, 16), Qt.AlignCenter, "T")
        t = self.main.trig_point()
        if t is None:
            t = self.t_left + self.main.trig.pre / 100.0 * self.span()
        if self.t_left <= t <= self.t_left + self.span():
            x = self.time_to_x(t)
            orange = QColor("#ff9d2e")
            p.setPen(Qt.NoPen)
            p.setBrush(orange)
            p.drawPolygon(QPolygonF([QPointF(x - 7, g.top() + 1), QPointF(x + 7, g.top() + 1),
                                     QPointF(x + 7, g.top() + 13), QPointF(x, g.top() + 20),
                                     QPointF(x - 7, g.top() + 13)]))
            p.setPen(dark)
            p.drawText(QRectF(x - 7, g.top() + 1, 14, 13), Qt.AlignCenter, "T")
        p.restore()

    def _trigger_marker_at(self, pos):
        g = self.grid_rect()
        hit = self._trigger_level_y(g)
        if hit is None or pos.x() < g.right() - 2:
            return False
        y = min(max(hit[1], g.top() + 4), g.bottom() - 4)
        return abs(y - pos.y()) <= 8

    def _paint_top(self, p, g):
        main = self.main
        p.setFont(self.font_badge)
        # run state
        if main.running:
            state, color = "RUN", QColor("#2fae4a")
        else:
            state, color = "STOP", QColor("#c23b3b")
        r = QRectF(g.left(), 5, 52, 18)
        p.setPen(Qt.NoPen)
        p.setBrush(color)
        p.drawRoundedRect(r, 3, 3)
        p.setPen(QColor("#ffffff"))
        p.drawText(r, Qt.AlignCenter, state)
        x = g.left() + 58
        if main.recorder is not None:
            blink = int(time.time() * 2) % 2 == 0
            r2 = QRectF(x, 5, 60, 18)
            x += 66
            p.setPen(QPen(QColor("#ff3b3b"), 1))
            p.setBrush(QColor("#3a1416"))
            p.drawRoundedRect(r2, 3, 3)
            p.setBrush(QColor("#ff3b3b") if blink else QColor("#5a1c1e"))
            p.setPen(Qt.NoPen)
            p.drawEllipse(QPointF(r2.left() + 11, r2.center().y()), 4.5, 4.5)
            p.setPen(QColor("#ff8080"))
            p.drawText(r2.adjusted(18, 0, 0, 0), Qt.AlignVCenter | Qt.AlignLeft, "REC")
        badge = TRIG_STATES.get(main.trig_state) if main.running and main.trig.mode != "off" \
            else None
        if badge:
            text, bcol = badge
            r3 = QRectF(x, 5, 62, 18)
            x += 68
            p.setPen(Qt.NoPen)
            p.setBrush(QColor(bcol))
            p.drawRoundedRect(r3, 3, 3)
            p.setPen(QColor("#ffffff"))
            p.drawText(r3, Qt.AlignCenter, text)
        if main.alarms:
            text = f"ALARM {main.alarm_total:,}"
            r4 = QRectF(x, 5, QFontMetrics(self.font_badge).width(text) + 14, 18)
            p.setPen(Qt.NoPen)
            p.setBrush(QColor("#b52a2a"))
            p.drawRoundedRect(r4, 3, 3)
            p.setPen(QColor("#ffffff"))
            p.drawText(r4, Qt.AlignCenter, text)
        # overview bar: the whole buffer and the visible part
        b = self.bar_rect()
        p.setPen(QPen(QColor("#3b424d")))
        p.setBrush(QColor("#15181d"))
        p.drawRect(b)
        lo = self.t_min()
        d = self.duration() - lo                    # the time held in memory
        if d > 0:
            x0 = b.left() + min(1.0, max(0.0, self.t_left - lo) / d) * b.width()
            x1 = b.left() + min(1.0, max(0.0, self.t_left + self.span() - lo) / d) * b.width()
            p.setPen(Qt.NoPen)
            p.setBrush(QColor(84, 138, 194, 150))
            p.drawRect(QRectF(x0, b.top() + 1, max(2.0, x1 - x0), b.height() - 1))
            st = main.store
            if st.segments:
                p.setPen(QPen(QColor("#9aa3ae")))
                for idx in st.segments:
                    if idx <= st.first:
                        continue
                    x = b.left() + min(1.0, max(0.0, st.time_of(idx) - lo) / d) * b.width()
                    p.drawLine(QPointF(x, b.top()), QPointF(x, b.bottom()))
            if main.markers:
                p.setPen(QPen(QColor(MARKER_COLOR)))
                for m in main.markers:
                    x = b.left() + min(1.0, max(0.0, (m[0] - lo) / d)) * b.width()
                    p.drawLine(QPointF(x, b.top()), QPointF(x, b.bottom()))
            times = main.alarm_times()
            if len(times):
                p.setPen(QPen(QColor(ALARM_COLOR)))
                for x in np.unique(np.round(b.left() + np.clip((times - lo) / d, 0, 1)
                                            * b.width())):
                    p.drawLine(QPointF(x, b.top()), QPointF(x, b.bottom()))
        p.setFont(self.font_small)
        p.setPen(QColor("#aab2bd"))
        p.drawText(QRectF(b.left() - 126, 2, 120, 24), Qt.AlignRight | Qt.AlignVCenter,
                   fmt_duration(d) if d else "0:00:00.000")
        # time/div and rate
        p.setFont(self.font_badge)
        p.setPen(QColor("#e2e5e9"))
        base = "time stamps" if self.timed() else si(self.rate(), "S/s", 4)
        txt = f"{fmt_span(self.tdiv())}/div   {base}"
        if self.follow and main.running:
            txt = "▶ " + txt
        p.drawText(QRectF(b.right() + 8, 2, g.right() - b.right() - 8, 24),
                   Qt.AlignRight | Qt.AlignVCenter, txt)

    def _paint_bottom(self, p, g):
        main = self.main
        dw = g.width() / GRID_X
        tdiv = self.tdiv()
        fmt = time_formatter(self.t_left + self.span(), tdiv)
        p.setFont(self.font_small)
        p.setPen(QColor("#8a929d"))
        fm = QFontMetrics(self.font_small)
        widest = max(fm.width(fmt(self.t_left + i * tdiv)) for i in (0, GRID_X))
        every = 1 if widest + 10 < dw else 2
        for i in range(0, GRID_X + 1, every):
            x = g.left() + i * dw
            t = self.t_left + i * tdiv
            align = Qt.AlignHCenter if 0 < i < GRID_X else (Qt.AlignLeft if i == 0 else Qt.AlignRight)
            rx = x - 60 if 0 < i < GRID_X else (x if i == 0 else x - 120)
            p.drawText(QRectF(rx, g.bottom() + 2, 120 if i in (0, GRID_X) else 120, 14),
                       align | Qt.AlignTop, fmt(t))
        # channel badges
        x = g.left()
        y = g.bottom() + 19
        p.setFont(self.font_badge)
        bfm = QFontMetrics(self.font_badge)
        self._badges = []
        chans = main.display_channels()

        def texts(level):
            """Badge texts, shorter at each level, until all fit below the screen."""
            out = []
            for ch in chans:
                vdiv = si(main.views[ch].scale, main.channel_cfg(ch).unit, 3)
                if level == 0:
                    out.append(f"{main.channel_label(ch)}  {main.channel_name(ch)}   {vdiv}/div")
                elif level == 1:
                    out.append(f"{main.channel_label(ch)}   {vdiv}/div")
                elif level == 2:
                    out.append(f"{main.channel_label(ch)} {vdiv}/div")
                else:
                    out.append(f"{main.channel_label(ch)} {vdiv}")
            return out
        for level in range(4):
            labels = texts(level)
            pad = 16 if level < 2 else 10
            if sum(bfm.width(t) + pad + 8 for t in labels) - 8 <= g.width():
                break
        for ch, text in zip(chans, labels):
            view = main.views[ch]
            col = QColor(ALL_COLORS[ch])
            w = bfm.width(text) + pad
            r = QRectF(x, y, w, 20)
            self._badges.append((r, ch))
            p.setPen(QPen(col, 1))
            p.setBrush(QColor(col.red(), col.green(), col.blue(), 40 if view.show else 0))
            p.drawRoundedRect(r, 3, 3)
            p.setPen(col if view.show else QColor("#5d6673"))
            p.drawText(r, Qt.AlignCenter, text)
            x += w + 8

    def _paint_cursor(self, p, g):
        if self.hover is None or not g.contains(self.hover) or self._drag:
            return
        st = self.main.store
        x = self.hover.x()
        p.setPen(QPen(QColor(220, 225, 232, 120), 1, Qt.DashLine))
        p.drawLine(QPointF(x, g.top()), QPointF(x, g.bottom()))
        t = self.x_to_time(x)
        refs = self.ref_lines(t)
        live = bool(st.count) and st.t_first() <= t <= self.duration()
        if not live and not refs:
            return
        # linear channels: the nearest sample (marked where it lies); channels drawn as steps:
        # the value held at the mouse (the last sample before it), marked on the step line
        shown = [ch for ch in self.main.display_channels() if self.main.views[ch].show] \
            if live else []
        tw = max([len(self.main.channel_title(c)) for c in shown] +
                 [len(name) for _, name, _ in refs], default=0)
        if live:
            idx = st.nearest(t)
            held = st.held_index(t)
            all_steps = bool(shown) and all(self.main.views[ch].steps for ch in shown)
            ts = t if all_steps else st.time_of(idx)
        else:
            ts = t
        lines = [(QColor("#e2e5e9"), time_formatter(t, self.tdiv() / 100)(ts))]
        if live and st.timed and st.origin is not None:
            lines.append((QColor("#aab2bd"), clock_text(st.origin + ts)))
        for ch in shown:
            steps = self.main.views[ch].steps
            v = self.main.value_at(ch, held if steps else idx)
            if not np.isfinite(v):
                continue
            xs = x if steps else self.time_to_x(st.time_of(idx))
            c = self.main.channel_cfg(ch)
            lines.append((QColor(ALL_COLORS[ch]),
                          f"{self.main.channel_title(ch):<{tw}}  {si(v, c.unit, 5)}"))
            y = self.value_to_y(v, self.main.views[ch], g)
            if g.top() <= y <= g.bottom() and g.left() <= xs <= g.right():
                p.setPen(QPen(QColor(ALL_COLORS[ch]), 1))
                p.setBrush(Qt.NoBrush)
                p.setRenderHint(QPainter.Antialiasing, True)
                p.drawEllipse(QPointF(xs, y), 3.5, 3.5)
                p.setRenderHint(QPainter.Antialiasing, False)
        for col, name, value in refs:
            lines.append((col, f"{name:<{tw}}  {value}"))
        for a in self._alarms_near(x):
            lines.append((QColor(GAP_COLOR if a[2] == "gap" else ALARM_COLOR),
                          "⚠ " + self.main.alarm_text(a, short=True)))
        for t_m, n, note in self._markers_near(x):
            lines.append((QColor(MARKER_COLOR), f"M{n}  {note}".rstrip()))
        p.setFont(self.font_mono)
        fm = QFontMetrics(self.font_mono)
        w = max(fm.width(t) for _, t in lines) + 14
        h = len(lines) * (fm.height() + 1) + 8
        bx = x + 12 if x + 12 + w < g.right() else x - 12 - w
        by = min(max(g.top() + 4, self.hover.y() - h / 2), g.bottom() - h - 4)
        p.setPen(QPen(QColor("#3b424d")))
        p.setBrush(QColor(20, 23, 28, 225))
        p.drawRoundedRect(QRectF(bx, by, w, h), 4, 4)
        for i, (col, text) in enumerate(lines):
            p.setPen(col)
            p.drawText(QRectF(bx + 7, by + 4 + i * (fm.height() + 1), w, fm.height()),
                       Qt.AlignLeft | Qt.AlignVCenter, text)

    def _paint_warnings(self, p, g):
        """Overload and disk warnings, in a red box at the top of the screen."""
        lines = self.main.warnings
        if not lines:
            return
        p.setFont(self.font_badge)
        fm = QFontMetrics(self.font_badge)
        w = min(g.width() - 20, max(fm.width("⚠ " + t) for t in lines) + 20)
        r = QRectF(g.center().x() - w / 2, g.top() + 8, w, 18 * len(lines) + 8)
        p.setPen(QPen(QColor("#ff5050"), 1))
        p.setBrush(QColor(70, 18, 20, 235))
        p.drawRoundedRect(r, 4, 4)
        p.setPen(QColor("#ffd0d0"))
        for i, text in enumerate(lines):
            p.drawText(QRectF(r.left() + 10, r.top() + 4 + 18 * i, w - 20, 18),
                       Qt.AlignLeft | Qt.AlignVCenter,
                       fm.elidedText("⚠ " + text, Qt.ElideRight, int(w - 20)))

    # -- mouse --
    def _marker_at(self, pos):
        g = self.grid_rect()
        if pos.x() > g.left() + 2:
            return None
        for ch in reversed(self.main.display_channels()):
            if self.main.views[ch].show and \
                    abs(min(max(self.marker_y(ch, g), g.top()), g.bottom()) - pos.y()) <= 9:
                return ch
        return None

    def mousePressEvent(self, e):
        pos = QPointF(e.pos())
        g = self.grid_rect()
        if g.contains(pos) and (e.button() == Qt.RightButton or (
                e.button() == Qt.LeftButton and e.modifiers() & Qt.ControlModifier)):
            self._drag = ("zoom", pos.x(), pos.x())     # select a time range to zoom to
            self.setCursor(Qt.IBeamCursor)
            return
        if e.button() != Qt.LeftButton:
            return
        b = self.bar_rect().adjusted(0, -4, 0, 4)
        ch = self._marker_at(pos)
        if b.contains(pos):
            self._drag = ("bar",)
            self._bar_jump(pos.x())
        elif self._trigger_marker_at(pos):
            self._drag = ("trig",)
            self.setCursor(Qt.SizeVerCursor)
        elif ch is not None:
            self._drag = ("marker", ch, pos.y(), self.main.views[ch].pos)
            self.setCursor(Qt.SizeVerCursor)
        elif self._cursor_at(pos) is not None:
            kind, i = self._cursor_at(pos)
            self._drag = ("cursor", kind, i)
            self.setCursor(Qt.SplitHCursor if kind == "t" else Qt.SplitVCursor)
        elif self.grid_rect().contains(pos):
            self._drag = ("pan", pos.x(), self.t_left)
            self.setCursor(Qt.ClosedHandCursor)

    def _channel_label_at(self, pos):
        """Channel whose label below the screen or marker at the left edge is under pos."""
        for r, ch in self._badges:
            if r.contains(pos):
                return ch
        return self._marker_at(pos)

    def _bar_jump(self, x):
        b = self.bar_rect()
        lo = self.t_min()
        d = self.duration() - lo
        if d <= 0:
            return
        t = lo + (x - b.left()) / b.width() * d
        self.follow = False
        self.t_left = t - self.span() / 2
        self.clamp()
        self.viewChanged.emit()
        self.update()

    def mouseMoveEvent(self, e):
        pos = QPointF(e.pos())
        self.hover = pos
        if self._drag:
            kind = self._drag[0]
            if kind == "pan":
                g = self.grid_rect()
                dt = (pos.x() - self._drag[1]) / g.width() * self.span()
                if dt and self.follow and self.duration() - self.t_min() > self.span():
                    self.follow = False
                    self.viewChanged.emit()
                self.t_left = self._drag[2] - dt
                self.clamp()
            elif kind == "zoom":
                g = self.grid_rect()
                self._drag = ("zoom", self._drag[1], min(max(pos.x(), g.left()), g.right()))
            elif kind == "bar":
                self._bar_jump(pos.x())
            elif kind == "cursor":
                self._drag_cursor(self._drag[1], self._drag[2], pos)
            elif kind == "trig":
                g = self.grid_rect()
                ch = self.main.trigger_source()
                if ch is not None:
                    y = min(max(pos.y(), g.top()), g.bottom())
                    step = self.main.views[ch].scale / 50       # 1/50 division
                    v = self.y_to_value(y, self.main.views[ch])
                    self.main.set_trigger_level(round(v / step) * step)
            elif kind == "marker":
                g = self.grid_rect()
                ch = self._drag[1]
                newpos = self._drag[3] - (pos.y() - self._drag[2]) / (g.height() / GRID_Y)
                self.main.set_channel_pos(ch, round(newpos * 25) / 25)
        else:
            hit = self._cursor_at(pos)
            self.setCursor(Qt.SizeVerCursor if self._marker_at(pos) is not None
                           or self._trigger_marker_at(pos)
                           else (Qt.SplitHCursor if hit[0] == "t" else Qt.SplitVCursor) if hit
                           else Qt.PointingHandCursor if self.bar_rect().contains(pos)
                           else Qt.CrossCursor if self.grid_rect().contains(pos)
                           else Qt.ArrowCursor)
        self._emit_hover()
        self.update()

    def mouseReleaseEvent(self, e):
        if self._drag and self._drag[0] == "zoom":
            g = self.grid_rect()
            x0, x1 = self._drag[1], min(max(float(e.pos().x()), g.left()), g.right())
            self._drag = None
            self.setCursor(Qt.CrossCursor)
            if abs(x1 - x0) >= 4:
                self.zoom_to(self.x_to_time(x0), self.x_to_time(x1))
            self.update()
            return
        if self._drag and self._drag[0] == "pan" and self.main.running and \
                self.t_left + self.span() >= self.duration() - 0.01 * self.span() and \
                self.t_left + self.span() > self._drag[2] + self.span():
            self.follow = True              # dragged to the newest data: follow again
            self.viewChanged.emit()
        self._drag = None
        self.setCursor(Qt.CrossCursor)
        self.update()

    def mouseDoubleClickEvent(self, e):
        pos = QPointF(e.pos())
        i = self._event_marker_at(pos)
        if e.button() == Qt.LeftButton and i is not None:
            self._drag = None
            self.main.edit_marker(i)
            return
        if e.button() == Qt.LeftButton and self.grid_rect().contains(pos) \
                and self._cursor_at(pos) is None:
            self.fit_all()

    def keyPressEvent(self, e):
        if e.key() == Qt.Key_Escape and self._drag and self._drag[0] == "zoom":
            self._drag = None
            self.setCursor(Qt.CrossCursor)
            self.update()
            return
        super().keyPressEvent(e)

    def leaveEvent(self, _):
        self.hover = None
        self._emit_hover()
        self.update()

    def _emit_hover(self):
        g = self.grid_rect()
        if self.hover is None or not g.contains(self.hover):
            self.hoverChanged.emit(None)
        else:
            self.hoverChanged.emit(self.x_to_time(self.hover.x()))

    def wheelEvent(self, e):
        d = e.angleDelta().y()
        if not d:
            return
        steps = 1 if d > 0 else -1
        g = self.grid_rect()
        ch = self._channel_label_at(QPointF(e.pos()))
        if ch is not None:                          # wheel up = fewer units per division
            self.main.step_channel_scale(ch, -steps)
            return
        if e.modifiers() & Qt.ShiftModifier:        # Shift + wheel: move by one division
            self.follow = False
            self.t_left -= steps * self.tdiv()
            self.clamp()
            self.viewChanged.emit()
            self.update()
            return
        frac = (e.pos().x() - g.left()) / g.width()
        frac = min(1.0, max(0.0, frac))
        if self.follow and self.main.running:
            frac = 1.0
        self.set_tdiv_index(self.tdiv_i - steps, frac)
        self._emit_hover()


# ── signal configuration panel ───────────────────────────────────────────────
class ChannelEditor(QFrame):
    changed = pyqtSignal()

    def __init__(self, idx):
        super().__init__()
        self.idx = idx
        color = CHANNEL_COLORS[idx]
        self.setObjectName("chEditor")
        self.setStyleSheet(f"QFrame#chEditor{{border:1px solid #3b424d;border-left:4px solid "
                           f"{color};border-radius:3px;background:#24282f;}}")
        lay = QGridLayout(self)
        lay.setContentsMargins(8, 5, 6, 5)
        lay.setHorizontalSpacing(6)
        lay.setVerticalSpacing(4)
        self.chk = QCheckBox(f"CH{idx + 1}")
        self.chk.setStyleSheet(f"QCheckBox{{color:{color};font-weight:bold;background:transparent;}}")
        self.chk.setToolTip("Channel is part of the data frame")
        self.ed_name = QLineEdit()
        self.ed_name.setPlaceholderText("Name")
        self.ed_name.setToolTip("Name shown on the screen")
        self.ed_unit = QLineEdit()
        self.ed_unit.setPlaceholderText("Unit")
        self.ed_unit.setMaximumWidth(60)
        self.ed_unit.setToolTip("Unit of the scaled value")
        self.cb_type = QComboBox()
        for t in DATA_TYPES:
            self.cb_type.addItem(t, t)
        self.cb_type.setToolTip("Data type of the raw value in the frame: int (signed), uint "
                                "(unsigned), float (32 bit) or double (64 bit)")
        self.sp_bits = QSpinBox()
        self.sp_bits.setRange(1, 64)
        self.sp_bits.setSuffix(" bit")
        self.sp_bits.setKeyboardTracking(False)
        self.sp_bits.setToolTip("Size of the raw value in bits (integers: 1 … 64, e.g. 12)")
        # what the user chose; above 10 kS/s the widgets may show a smaller, allowed size
        self._int_bits = 16
        self._want_type = "int"
        self._limit = 64
        self.sp_gain = EngSpin(-1e15, 1e15, 1.0)
        self.sp_gain.setToolTip("value = raw × gain + offset")
        self.sp_off = EngSpin(-1e15, 1e15, 0.0)
        self.sp_off.setToolTip("value = raw × gain + offset")
        lbl = lambda t: self._label(t)
        # columns: label | field | label | field (shared with the other editors, see
        # align_grid_columns); the fields keep their width when the panel gets wider
        lay.addWidget(self.chk, 0, 0)
        lay.addWidget(self.ed_name, 0, 1)
        lay.addWidget(self.ed_unit, 0, 3)
        labels = (lbl("Type"), lbl("Gain"), lbl("Offset"))
        lay.addWidget(labels[0], 1, 0)
        lay.addWidget(self.cb_type, 1, 1)
        lay.addWidget(self.sp_bits, 1, 3)
        lay.addWidget(labels[1], 2, 0)
        lay.addWidget(self.sp_gain, 2, 1)
        lay.addWidget(labels[2], 2, 2)
        lay.addWidget(self.sp_off, 2, 3)
        # a channel that is off shows only its head row (8 of them would fill the dock)
        self._details = labels + (self.cb_type, self.sp_bits, self.sp_gain, self.sp_off)
        lay.setColumnStretch(4, 1)
        set_widths(field_width(self.sp_gain), self.ed_name, self.cb_type, self.sp_gain)
        set_widths(field_width(self.sp_off), self.ed_unit, self.sp_bits, self.sp_off)
        self.grid = lay
        for w in (self.chk,):
            w.toggled.connect(self._changed)
        for w in (self.ed_name, self.ed_unit):
            w.textChanged.connect(self._changed)
        self.cb_type.currentIndexChanged.connect(self._type_edited)
        self.sp_bits.valueChanged.connect(self._bits_edited)
        for w in (self.sp_gain, self.sp_off):
            w.valueChanged.connect(self._changed)
        self._ascii = False
        self._running = False

    def _label(self, t):
        l = QLabel(t)
        l.setStyleSheet("color:#aab2bd;background:transparent;")
        return l

    def _show_size(self):
        """Type and size widgets: the user's choice, cut to the limit of the sample rate.
        float needs a limit of 32 bit, double one of 64 bit (else int is used)."""
        fits = {"float": self._limit >= 32, "double": self._limit >= 64}
        t = self._want_type if fits.get(self._want_type, True) else "int"
        for w in (self.cb_type, self.sp_bits):
            w.blockSignals(True)
        for i in range(self.cb_type.count()):
            self.cb_type.model().item(i).setEnabled(fits.get(self.cb_type.itemData(i), True))
        self.cb_type.setCurrentIndex(max(0, self.cb_type.findData(t)))
        if t in ("float", "double"):
            self.sp_bits.setRange(1, 64)
            self.sp_bits.setValue(32 if t == "float" else 64)
        else:
            self.sp_bits.setRange(1, self._limit)
            self.sp_bits.setValue(min(self._int_bits, self._limit))
        tip = "Size of the raw value in bits (integers: 1 … 64, e.g. 12)"
        if self._limit < 64:
            tip = (f"At this sample rate and number of channels: at most {self._limit} bit "
                   "per channel")
        self.sp_bits.setToolTip(tip)
        for w in (self.cb_type, self.sp_bits):
            w.blockSignals(False)

    def set_limit(self, limit):
        if limit != self._limit:
            self._limit = limit
            self._show_size()
            self._update_enabled()

    def _type_edited(self, *_):
        self._want_type = self.cb_type.currentData()
        self._show_size()
        self._changed()

    def _bits_edited(self, value):
        self._int_bits = value
        self._changed()

    def _changed(self, *_):
        self._update_enabled()
        self.changed.emit()

    def _update_enabled(self):
        on = self.chk.isChecked()
        structural = not self._running
        self.chk.setEnabled(structural)
        t = self.cb_type.currentData()
        self.cb_type.setEnabled(on and structural and not self._ascii)
        self.sp_bits.setEnabled(on and structural and not self._ascii and t in ("int", "uint"))
        for w in (self.ed_name, self.ed_unit, self.sp_gain, self.sp_off):
            w.setEnabled(on)
        for w in self._details:
            w.setVisible(on)

    def set_mode(self, ascii_, running):
        self._ascii, self._running = ascii_, running
        self._update_enabled()

    def set_channel(self, c: ChannelConfig):
        for w in (self.chk, self.ed_name, self.ed_unit, self.cb_type, self.sp_bits,
                  self.sp_gain, self.sp_off):
            w.blockSignals(True)
        self.chk.setChecked(c.enabled)
        self.ed_name.setText(c.name)
        self.ed_unit.setText(c.unit)
        self.cb_type.setCurrentIndex(max(0, self.cb_type.findData(c.dtype)))
        self._want_type = c.dtype
        if c.dtype in ("int", "uint"):
            self._int_bits = c.bit_size()
        self.sp_gain.setValue(c.gain)
        self.sp_off.setValue(c.offset)
        for w in (self.chk, self.ed_name, self.ed_unit, self.cb_type, self.sp_bits,
                  self.sp_gain, self.sp_off):
            w.blockSignals(False)
        self._show_size()
        self._update_enabled()

    def channel(self):
        t = self.cb_type.currentData()
        bits = {"float": 32, "double": 64}.get(t, self.sp_bits.value())
        return ChannelConfig(self.chk.isChecked(), self.ed_name.text().strip(),
                             self.ed_unit.text().strip(), t, bits, self.sp_gain.value(),
                             self.sp_off.value())


GROUP_MARGINS = (8, 8, 8, 8)


def _group_form(parent, margin=None):
    """Form layout of a group in the panels (labels: see align_form_labels)."""
    f = QFormLayout(parent)
    m = GROUP_MARGINS if margin is None else (margin,) * 4
    f.setContentsMargins(*m)
    f.setHorizontalSpacing(8)
    f.setVerticalSpacing(5)
    return f


def _row(*widgets):
    """Fields side by side, at their own width, from the left."""
    row = QHBoxLayout()
    row.setSpacing(6)
    for w in widgets:
        row.addWidget(w)
    row.addStretch(1)
    return row


def _editable_int_combo(values, value):
    cb = QComboBox()
    cb.setEditable(True)
    for v in values:
        cb.addItem(str(v), v)
    cb.lineEdit().setValidator(QIntValidator(1, 100_000_000))
    cb.setCurrentText(str(value))
    return cb


class ConfigPanel(QWidget):
    """Left dock: interface, frame format, sampling and channels."""
    changed = pyqtSignal()
    triggerRequested = pyqtSignal()

    def __init__(self):
        super().__init__()
        lay = QVBoxLayout(self)
        lay.setContentsMargins(6, 4, 6, 6)
        lay.setSpacing(6)
        self._loading = False

        # interface
        self.g_if = QGroupBox("Interface")
        f = _group_form(self.g_if)
        self.cb_source = QComboBox()
        for k, v in sources.SOURCES.items():
            if k != "demo" or SHOW_DEMO:            # the demo generator is for debugging
                self.cb_source.addItem(v, k)
        f.addRow("Source", self.cb_source)
        self.stack = QStackedWidget()
        f.addRow(self.stack)
        # COM page
        w = QWidget(); fc = _group_form(w, 0)
        self.cb_port = QComboBox(); self.cb_port.setEditable(True)
        self.cb_port.setToolTip("COM port (type a name if it is not listed)")
        self.btn_port_refresh = QToolButton(); self.btn_port_refresh.setIcon(icon("refresh"))
        self.btn_port_refresh.setToolTip("Search the COM ports again")
        fc.addRow("Port", _row(self.cb_port, self.btn_port_refresh))
        self.cb_baud = _editable_int_combo(sources.BAUD_RATES, 921600)
        fc.addRow("Baud rate", self.cb_baud)
        self.cb_databits = QComboBox()
        for b in (8, 7, 6, 5):
            self.cb_databits.addItem(str(b), b)
        self.cb_parity = QComboBox()
        for k, v in (("N", "None"), ("E", "Even"), ("O", "Odd"), ("M", "Mark"), ("S", "Space")):
            self.cb_parity.addItem(v, k)
        self.cb_stop = QComboBox()
        for s in (1.0, 1.5, 2.0):
            self.cb_stop.addItem(f"{s:g}", s)
        fc.addRow("Data / par. / stop", _row(self.cb_databits, self.cb_parity, self.cb_stop))
        self.lbl_com_err = QLabel(sources.SERIAL_ERROR)
        self.lbl_com_err.setWordWrap(True)
        self.lbl_com_err.setStyleSheet("color:#ff8060;font-size:9pt;")
        self.lbl_com_err.setVisible(bool(sources.SERIAL_ERROR))
        fc.addRow(self.lbl_com_err)
        self.stack.addWidget(w)
        # FTDI page
        w = QWidget(); ff = _group_form(w, 0)
        self.cb_ftdi = QComboBox(); self.cb_ftdi.setEditable(True)
        self.cb_ftdi.setToolTip("Serial number of the FTDI device (empty = first device)")
        self.btn_ftdi_refresh = QToolButton(); self.btn_ftdi_refresh.setIcon(icon("refresh"))
        self.btn_ftdi_refresh.setToolTip("Search the FTDI devices again")
        ff.addRow("Device", _row(self.cb_ftdi, self.btn_ftdi_refresh))
        self.cb_ftdi_mode = QComboBox()
        for k, v in sources.FTDI_MODES.items():
            self.cb_ftdi_mode.addItem(v, k)
        ff.addRow("Mode", self.cb_ftdi_mode)
        self.cb_ftdi_baud = _editable_int_combo(sources.BAUD_RATES, 3_000_000)
        ff.addRow("Baud rate", self.cb_ftdi_baud)
        self.sp_latency = QSpinBox(); self.sp_latency.setRange(1, 255); self.sp_latency.setSuffix(" ms")
        self.sp_latency.setToolTip("Latency timer: the longest time the chip holds back a "
                                   "partly filled USB packet")
        ff.addRow("Latency timer", self.sp_latency)
        self.lbl_ftdi_err = QLabel("")
        self.lbl_ftdi_err.setWordWrap(True)
        self.lbl_ftdi_err.setStyleSheet("color:#ff8060;font-size:9pt;")
        self.lbl_ftdi_err.hide()
        ff.addRow(self.lbl_ftdi_err)
        self.stack.addWidget(w)
        # demo page
        w = QLabel("Generates test signals (sine, square, triangle, noise) in the configured "
                   "frame format at the configured sample rate (with time stamps on arrival: at "
                   "irregular times) — no hardware needed.")
        w.setWordWrap(True)
        w.setStyleSheet("color:#aab2bd;font-size:9pt;")
        self.stack.addWidget(w)
        self.stack.currentChanged.connect(self._fit_stack)
        lay.addWidget(self.g_if)

        # trigger: one byte sent to the device to request a frame
        self.g_trig = QGroupBox("Trigger (byte sent to the device)")
        f = _group_form(self.g_trig)
        self.cb_trig = QComboBox()
        self.cb_trig.addItem("Off", "off")
        self.cb_trig.addItem("Manual (button / T)", "manual")
        self.cb_trig.addItem("Every frame (automatic)", "frame")
        self.cb_trig.setToolTip("Manual: one byte per click or T.\nEvery frame: one byte at the "
                                "start and after each received frame, so the device sends the "
                                "next frame.")
        f.addRow("Mode", self.cb_trig)
        self.ed_trig = QLineEdit()
        self.ed_trig.setToolTip("The one byte sent to the device, in hex, e.g. '41'")
        self.btn_trig = QPushButton("Send trigger now")
        self.btn_trig.setToolTip("Send one trigger byte now (T, while running)")
        f.addRow("Byte (hex)", _row(self.ed_trig, self.btn_trig))
        self.btn_trig.clicked.connect(self.triggerRequested.emit)
        lay.addWidget(self.g_trig)

        # frame format
        self.g_frame = QGroupBox("Frame format")
        f = _group_form(self.g_frame)
        self.cb_encoding = QComboBox()
        self.cb_encoding.addItem("Binary frames", "binary")
        self.cb_encoding.addItem("ASCII text lines", "ascii")
        f.addRow("Encoding", self.cb_encoding)
        self.ed_sync = QLineEdit()
        self.ed_sync.setToolTip("Hex bytes in front of every frame, e.g. 'AA 55' (empty = none; "
                                "without sync bytes the frame grid cannot be recovered)")
        f.addRow("Sync bytes (hex)", self.ed_sync)
        self.ed_end = QLineEdit()
        self.ed_end.setToolTip("Binary frames: hex bytes behind every frame, e.g. '3B' for a ';' "
                               "or '0D 0A' for CR LF (empty = none). They are checked like the "
                               "sync bytes and confirm a frame without waiting for the next one; "
                               "without sync bytes they mark where the frames are.\n"
                               "ASCII lines: the bytes that end a line, e.g. '3B' for '12.5;' "
                               "(empty = line feed; a CR before it is ignored). With more than one "
                               "channel they must differ from the delimiter.")
        f.addRow("End bytes (hex)", self.ed_end)
        self.cb_order = QComboBox()
        self.cb_order.addItem("Little endian (LSB first)", "little")
        self.cb_order.addItem("Big endian (MSB first)", "big")
        f.addRow("Byte order", self.cb_order)
        self.cb_layout = QComboBox()
        self.cb_layout.addItem("Bit packed (no gaps)", False)
        self.cb_layout.addItem("Byte aligned", True)
        self.cb_layout.setToolTip(
            "Byte aligned: every value takes whole bytes (12 bit = 2 bytes), right aligned; "
            "unused upper bits are ignored.\n"
            "Bit packed: the values follow each other bit by bit (2 × 12 bit = 3 bytes); little "
            "endian fills each byte from the LSB, big endian from the MSB; the frame ends on a "
            "whole byte.")
        f.addRow("Value layout", self.cb_layout)
        self.cb_delim = QComboBox()
        for k, v in (("comma", "Comma  ,"), ("semicolon", "Semicolon  ;"), ("tab", "Tab"),
                     ("space", "Space / whitespace")):
            self.cb_delim.addItem(v, k)
        f.addRow("Delimiter", self.cb_delim)
        self.lbl_frame = QLabel()
        self.lbl_frame.setWordWrap(True)
        self.lbl_frame.setStyleSheet("font-size:9pt;")
        f.addRow(self.lbl_frame)
        lay.addWidget(self.g_frame)

        # sampling
        self.g_rate = QGroupBox("Sampling")
        f = _group_form(self.g_rate)
        self.cb_time = QComboBox()
        for k, v in TIME_BASES.items():
            self.cb_time.addItem(v, k)
        self.cb_time.setToolTip(
            "Fixed sample rate: the device sends at a steady rate; sample n lies at n / rate.\n"
            "Time stamp on arrival: the sample rate is not used. Every sample is added with the "
            "time at which it arrived,\nso data may come at any time: irregularly, in bursts or "
            "with long pauses.")
        f.addRow("Time base", self.cb_time)
        self.sp_rate = QDoubleSpinBox()
        self.sp_rate.setRange(0.1, MAX_SAMPLE_RATE)
        self.sp_rate.setDecimals(1)
        self.sp_rate.setSuffix(" S/s")
        self.sp_rate.setKeyboardTracking(False)
        self.sp_rate.setToolTip(f"Samples per second the device sends (max. {MAX_SAMPLE_RATE} S/s "
                                f"= {1e6 / MAX_SAMPLE_RATE:g} µs steps)")
        self.cb_rate_preset = QComboBox()
        self.cb_rate_preset.addItem("Presets", None)
        for r in (1_000_000, 500_000, 200_000, 100_000, 50_000, 20_000, 10000, 5000, 2000,
                  1000, 500, 200, 100, 50, 20, 10, 1):
            self.cb_rate_preset.addItem(f"{si(r, 'S/s', 3)}  ({si(1 / r, 's', 3)})", float(r))
        f.addRow("Sample rate", _row(self.sp_rate, self.cb_rate_preset))
        self.lbl_period = QLabel()
        self.lbl_period.setStyleSheet("color:#aab2bd;font-size:9pt;")
        f.addRow("Sample period", self.lbl_period)
        self.cb_mem = QComboBox()
        for k, v in MEMORY_MODES.items():
            self.cb_mem.addItem(v, k)
        self.cb_mem.setToolTip(
            "Long record: every sample is kept, on disk, until you clear it.\n"
            "Scope: a fixed amount of RAM is used as a ring buffer, like the memory of an "
            "oscilloscope:\nonce it is full, new samples overwrite the oldest ones. Save the "
            "data to keep them.\nNo size limits per channel at high sample rates.")
        f.addRow("Memory", self.cb_mem)
        self.sp_mem = QSpinBox()
        self.sp_mem.setRange(SCOPE_MB_MIN, SCOPE_MB_MAX)
        self.sp_mem.setValue(SCOPE_MB_DEFAULT)
        self.sp_mem.setSingleStep(64)
        self.sp_mem.setSuffix(" MB")
        self.sp_mem.setKeyboardTracking(False)
        self.sp_mem.setToolTip("RAM reserved for the scope memory when the acquisition starts: "
                               "samples, zoom overview and math channel (1 MB = 1024² bytes)")
        f.addRow("Memory size", self.sp_mem)
        self.lbl_record = QLabel()
        self.lbl_record.setWordWrap(True)
        self.lbl_record.setStyleSheet("font-size:9pt;")
        f.addRow(self.lbl_record)
        lay.addWidget(self.g_rate)

        # channels
        self.g_ch = QGroupBox("Channels   (value = raw × gain + offset)")
        v = QVBoxLayout(self.g_ch)
        v.setContentsMargins(*GROUP_MARGINS)
        v.setSpacing(5)
        self.editors = [ChannelEditor(i) for i in range(MAX_CHANNELS)]
        for e in self.editors:
            v.addWidget(e)
            e.changed.connect(self._changed)
        row = QHBoxLayout()
        row.setSpacing(8)
        lab = QLabel("Gap check")
        lab.setStyleSheet("color:#aab2bd;")
        self.cb_counter = QComboBox()
        self.cb_counter.setToolTip(
            "A channel the device counts up by 1 in every frame (a frame counter). Where it does "
            "not go up by exactly 1, samples were lost on the way (or repeated): the time is "
            "marked like an alarm (amber) with the number of missing samples.\nAn integer "
            "counter may wrap around at its bit size (e.g. 255 -> 0 with 8 bit).")
        self.chk_gap_stop = QCheckBox("Stop on a gap")
        self.chk_gap_stop.setChecked(True)
        self.chk_gap_stop.setToolTip("The first gap stops the acquisition (a running recording "
                                     "ends with it), so the data up to the gap are kept as "
                                     "they are")
        row.addWidget(lab)
        row.addWidget(self.cb_counter)
        row.addSpacing(6)
        row.addWidget(self.chk_gap_stop)
        row.addStretch(1)
        v.addLayout(row)
        self._counter_items = None
        self.lbl_limit = QLabel()
        self.lbl_limit.setWordWrap(True)
        self.lbl_limit.setStyleSheet("color:#ffc850;font-size:9pt;")
        self.lbl_limit.hide()
        v.addWidget(self.lbl_limit)
        lay.addWidget(self.g_ch)
        self.buffer_dir = ""                # where the sample memory is (free space display)
        # math channel (its own signal: it may be changed while running)
        self.g_math = QGroupBox("Math channel")
        v = QVBoxLayout(self.g_math)
        v.setContentsMargins(*GROUP_MARGINS)
        self.math_editor = MathEditor()
        v.addWidget(self.math_editor)
        lay.addWidget(self.g_math)
        lay.addStretch(1)
        self._fit_sizes()

        # signals
        self.cb_source.currentIndexChanged.connect(self._source_changed)
        self.btn_port_refresh.clicked.connect(self.refresh_ports)
        self.btn_ftdi_refresh.clicked.connect(self.refresh_ftdi)
        self.cb_rate_preset.activated.connect(self._preset)
        for w in (self.cb_port, self.cb_baud, self.cb_ftdi, self.cb_ftdi_baud):
            w.currentTextChanged.connect(self._changed)
        for w in (self.cb_databits, self.cb_parity, self.cb_stop, self.cb_ftdi_mode,
                  self.cb_encoding, self.cb_order, self.cb_delim, self.cb_layout):
            w.currentIndexChanged.connect(self._changed)
        self.sp_latency.valueChanged.connect(self._changed)
        self.sp_rate.valueChanged.connect(self._changed)
        self.cb_mem.currentIndexChanged.connect(self._changed)
        self.cb_time.currentIndexChanged.connect(self._changed)
        self.sp_mem.valueChanged.connect(self._changed)
        self.math_editor.changed.connect(self._update_record_info)   # math takes memory too
        self.ed_sync.textChanged.connect(self._changed)
        self.ed_end.textChanged.connect(self._changed)
        self.cb_trig.currentIndexChanged.connect(self._changed)
        self.ed_trig.textChanged.connect(self._changed)
        self.cb_counter.currentIndexChanged.connect(self._changed)
        self.chk_gap_stop.toggled.connect(self._changed)
        self._running = False
        self._fit_stack()
        self.refresh_ports()

    def _fit_sizes(self):
        """Fields as wide as their content and no wider, in columns: all choice fields have
        one width, the labels of all groups one width, so the fields start at one place."""
        btn = self.btn_port_refresh.sizeHint().width() + 6
        self.sp_rate.setFixedWidth(field_width(self.sp_rate, "1000000.0 S/s"))
        rate_row = self.sp_rate.width() + 6 + field_width(self.cb_rate_preset, "Presets")
        wide = (self.cb_source, self.cb_trig, self.cb_encoding, self.cb_order, self.cb_layout,
                self.cb_delim, self.cb_time, self.cb_mem, self.cb_ftdi_mode)
        fw = set_widths(max(rate_row, field_width(self.cb_port, "COM10") + btn), *wide)
        set_widths(fw - btn, self.cb_port, self.cb_ftdi)
        self.cb_rate_preset.setFixedWidth(fw - self.sp_rate.width() - 6)
        view = self.cb_rate_preset.view()
        view.setMinimumWidth(view.sizeHintForColumn(0) + 24)    # the list may be wider
        set_widths(field_width(self.cb_baud, "3000000"), self.cb_baud, self.cb_ftdi_baud)
        for cb in (self.cb_databits, self.cb_parity, self.cb_stop):
            set_widths(0, cb)
        set_widths(field_width(self.sp_latency, "255 ms"), self.sp_latency)
        set_widths(field_width(self.ed_sync, "AA 55 AA 55"), self.ed_sync, self.ed_end)
        set_widths(field_width(self.ed_trig, "FF FF"), self.ed_trig)
        self.btn_trig.setFixedWidth(self.btn_trig.sizeHint().width())
        set_widths(field_width(self.sp_mem, f"{SCOPE_MB_MAX} MB"), self.sp_mem)
        align_form_labels(self.findChildren(QFormLayout))
        align_grid_columns([e.grid for e in self.editors] + [self.math_editor.grid],
                           label_cols=(0, 2), field_cols=(1, 3))

    # -- device lists --
    def refresh_ports(self):
        cur = self.cb_port.currentText()
        self.cb_port.blockSignals(True)
        self.cb_port.clear()
        for dev, desc in sources.list_com_ports():
            self.cb_port.addItem(dev, dev)
            self.cb_port.setItemData(self.cb_port.count() - 1, desc, Qt.ToolTipRole)
        self.cb_port.setCurrentText(cur or (self.cb_port.itemText(0) if self.cb_port.count() else ""))
        self.cb_port.blockSignals(False)
        self._changed()

    def refresh_ftdi(self):
        cur = self.cb_ftdi.currentText()
        self.cb_ftdi.blockSignals(True)
        self.cb_ftdi.clear()
        self.cb_ftdi.addItem("", "")
        self.cb_ftdi.setItemData(0, "First device", Qt.ToolTipRole)
        for sn, desc in sources.list_ftdi_devices():
            self.cb_ftdi.addItem(sn, sn)
            self.cb_ftdi.setItemData(self.cb_ftdi.count() - 1, desc, Qt.ToolTipRole)
        self.cb_ftdi.setCurrentText(cur)
        self.cb_ftdi.blockSignals(False)
        self.lbl_ftdi_err.setText(sources.FTDI_ERROR)
        self.lbl_ftdi_err.setVisible(bool(sources.FTDI_ERROR))
        self._changed()

    def _source_changed(self, *_):
        src = self.cb_source.currentData()
        self.stack.setCurrentIndex(list(sources.SOURCES).index(src))
        if src == "ftdi" and self.cb_ftdi.count() == 0:
            self.refresh_ftdi()
        self._changed()

    def _fit_stack(self, *_):
        """The stacked pages take only the height of the page shown."""
        for i in range(self.stack.count()):
            pol = QSizePolicy.Preferred if i == self.stack.currentIndex() else QSizePolicy.Ignored
            self.stack.widget(i).setSizePolicy(QSizePolicy.Preferred, pol)
        self.stack.adjustSize()

    def _preset(self, i):
        r = self.cb_rate_preset.itemData(i)
        if r:
            self.sp_rate.setValue(r)
        self.cb_rate_preset.setCurrentIndex(0)

    # -- state --
    def _apply_limits(self):
        """Above 10 kS/s: the allowed channel size follows from the number of channels."""
        rate = self.sp_rate.value()
        n = sum(e.chk.isChecked() for e in self.editors)
        mode = self.cb_mem.currentData()
        timed = self.cb_time.currentData() == "arrival"
        limit = 64 if timed else max_bits(rate, n, mode)
        for e in self.editors:
            e.set_limit(limit)
        limited = not timed and rate > FAST_RATE and mode != "scope"
        if limited:
            self.lbl_limit.setText(f"Long record above {FAST_RATE:,} S/s: 1 channel up to 32 bit, "
                                   f"2 channels 16 bit each, 3 to 8 channels 8 bit each. Now: "
                                   f"{limit} bit. The scope memory (Sampling → Memory) has no "
                                   "such limit.")
        self.lbl_limit.setVisible(limited)

    def _fill_counter(self, want):
        """Gap check choices: Off and the enabled channels; want: the channel to show (it
        falls back to Off when that channel is not enabled)."""
        items = [i for i, e in enumerate(self.editors) if e.chk.isChecked()]
        cb = self.cb_counter
        cb.blockSignals(True)
        if items != self._counter_items:
            self._counter_items = items
            cb.clear()
            cb.addItem("Off", -1)
            for i in items:
                cb.addItem(f"CH{i + 1}", i)
            set_widths(0, cb)
        cb.setCurrentIndex(max(0, cb.findData(want)))
        cb.blockSignals(False)
        self.chk_gap_stop.setEnabled(cb.currentData() not in (None, -1))

    def _changed(self, *_):
        if self._loading:
            return
        self._fill_counter(self.cb_counter.currentData())
        self._apply_limits()
        self._update_state()
        self.changed.emit()

    def _update_state(self):
        cfg = self.config()
        ascii_ = cfg.encoding == "ascii"
        run = self._running
        for w in (self.g_if, self.g_rate):
            w.setEnabled(not run)
        for w in (self.cb_encoding, self.cb_order, self.ed_sync, self.ed_end, self.cb_delim,
                  self.cb_layout):
            w.setEnabled(not run)
        if not run:
            self.ed_sync.setEnabled(not ascii_)
            self.cb_order.setEnabled(not ascii_)
            self.cb_layout.setEnabled(not ascii_)
            self.cb_delim.setEnabled(ascii_)
        self.ed_end.setPlaceholderText("0A (line feed)" if ascii_ else "None")
        self.sp_mem.setEnabled(cfg.memory_mode == "scope")
        for w in (self.sp_rate, self.cb_rate_preset):
            w.setEnabled(not cfg.timed)
        self.cb_ftdi_baud.setEnabled(cfg.ftdi_mode == "uart")
        has_trig = cfg.trigger_mode != "off"
        self.cb_trig.setEnabled(not run)
        self.ed_trig.setEnabled(not run and has_trig)
        self.btn_trig.setEnabled(run and has_trig)
        for e in self.editors:
            e.set_mode(ascii_, run)
        self.lbl_period.setText("—  (not used)" if cfg.timed else
                                si(1.0 / cfg.sample_rate, "s", 4) if cfg.sample_rate else "—")
        self._update_frame_info(cfg)
        self._update_record_info()

    def _update_record_info(self, *_):
        """How long the data can get: the length of the ring buffer, or until the disk is
        full."""
        cfg = self.config()
        cfg.math = self.math_editor.math()
        if not cfg.enabled_channels() or not cfg.sample_rate:
            self.lbl_record.setText("")
            return
        data = record_dtype(store_dtypes(cfg)).itemsize
        stamp = 8 if cfg.timed else 0                   # bytes of the time stamp
        rate = cfg.sample_rate
        if cfg.timed:
            txt = self._timed_record_info(cfg, data, stamp)
        elif cfg.memory_mode == "scope":
            n = cfg.scope_samples()
            extra = cfg.math_sample_bytes()
            per = cfg.scope_budget() / n
            parts = f"{data} data" + (f" + {extra} math" if extra else "") + \
                    f" + {per - data - extra:.1f} zoom overview"
            txt = (f"Record length: <b>{fmt_length(n / rate)}</b> ({n:,} samples)<br>"
                   f"{cfg.scope_mb:,} MB at {per:.1f} bytes per sample ({parts})")
            txt += self._ram_warning(cfg)
        else:
            stored = (data + cfg.math_sample_bytes()) * rate
            try:
                free = shutil.disk_usage(self.buffer_dir or tempfile.gettempdir()).free
                txt = (f"Record length: until the disk is full, <b>≈ "
                       f"{fmt_length(max(0.0, free - DISK_STOP) / stored)}</b><br>"
                       f"{si(stored * 3600, 'B', 3)} per hour; {si(free, 'B', 3)} free")
            except OSError:
                txt = f"{si(stored * 3600, 'B', 3)} per hour on disk"
        self.lbl_record.setText(f"<span style='color:#aab2bd'>{txt}</span>")

    def _ram_warning(self, cfg):
        free = available_ram()
        if free is None or cfg.scope_budget() <= free - RAM_SPARE:
            return ""
        return (f"<br><span style='color:#ff8060'>⚠ Only {si(free, 'B', 3)} of RAM "
                "are free.</span>")

    def _timed_record_info(self, cfg, data, stamp):
        """With time stamps the length in time depends on how often data arrive."""
        def lengths(n):
            return ", ".join(f"{fmt_length(n / r)} at {r:,} samples/s" for r in (10, 1000))
        math_bytes = cfg.math_sample_bytes()
        if cfg.memory_mode == "scope":
            n = cfg.scope_samples()
            per = cfg.scope_budget() / n
            parts = f"{data} data + {stamp} time stamp" + \
                    (f" + {math_bytes} math" if math_bytes else "") + \
                    f" + {per - data - stamp - math_bytes:.1f} zoom overview"
            return (f"Record length: <b>{n:,} samples</b> = {lengths(n)}<br>"
                    f"{cfg.scope_mb:,} MB at {per:.1f} bytes per sample ({parts})") + \
                self._ram_warning(cfg)
        per = data + stamp + math_bytes
        try:
            free = shutil.disk_usage(self.buffer_dir or tempfile.gettempdir()).free
        except OSError:
            return f"{per} bytes per sample on disk"
        n = int(max(0.0, free - DISK_STOP) / per)
        return (f"Record length: until the disk is full, <b>≈ {si(n, 'samples', 3)}</b> = "
                f"{lengths(n)}<br>{per} bytes per sample; {si(free, 'B', 3)} free")

    def _update_frame_info(self, cfg):
        n = len(cfg.enabled_channels())
        bad_sync = ""
        try:
            sync = len(cfg.sync_bytes())
        except ValueError as ex:
            sync, bad_sync = 0, f"Sync bytes: {ex}"
        try:
            end = len(cfg.end_bytes())
        except ValueError as ex:
            end, bad_sync = 0, bad_sync or f"End bytes: {ex}"
        if cfg.encoding == "ascii":
            size = cfg.frame_bytes()
            term = cfg.end_hex.strip().upper() if end else "0A"
            txt = f"≈ {size} characters per line ({n} values), line end {html.escape(term)}"
            delim = DELIMITERS.get(cfg.delimiter)
            if end and n > 1 and not bad_sync and delim is not None and \
                    cfg.end_bytes() == delim:
                txt += "<br><span style='color:#ff8060'>⚠ The line end is the delimiter: " \
                       "every value would be a line of its own.</span>"
        else:
            data = cfg.data_bytes()
            size = sync + data + end
            bits = sum(cfg.channels[i].bit_size() for i in cfg.enabled_channels())
            txt = (f"Frame: {sync} sync + {data} data" + (f" + {end} end" if end else "") +
                   f" = <b>{size} bytes</b> ({bits} value bits)")
            if any(cfg.channels[i].bit_size() % 8 for i in cfg.enabled_channels()):
                # where each value sits, for sizes that are not whole bytes
                txt += "".join(f"<br>&nbsp;&nbsp;<span style='color:{CHANNEL_COLORS[i]}'>"
                               f"CH{i + 1}</span>: {where}" for i, where in cfg.bit_positions())
        rate = cfg.sample_rate
        bps = size * rate
        txt += ("<br>Data rate: as the device sends" if cfg.timed else
                f"<br>Data rate: {si(bps, 'B/s', 3)}")
        if cfg.fast:
            if cfg.encoding == "ascii":
                txt += f"<br><span style='color:#ff8060'>⚠ ASCII works up to {FAST_RATE:,} " \
                       "S/s; use binary frames.</span>"
            if cfg.trigger_mode == "frame":
                txt += f"<br><span style='color:#ff8060'>⚠ 'Every frame' triggering works up " \
                       f"to {FAST_RATE:,} S/s; set the trigger to Off.</span>"
        color = "#aab2bd"
        baud = None
        if cfg.source == "com":
            baud = cfg.com_baud
            bits_per_byte = 1 + cfg.com_databits + (cfg.com_parity != "N") + cfg.com_stopbits
        elif cfg.source == "ftdi" and cfg.ftdi_mode == "uart":
            baud, bits_per_byte = cfg.ftdi_baud, 10
        if baud and not cfg.timed:
            need = bps * bits_per_byte
            ok = need <= baud * 0.9
            txt += f" → needs ≥ {si(need, 'Bd', 3)}"
            if not ok:
                txt += f"<br><span style='color:#ff8060'>⚠ {baud:,} Bd is too slow for this " \
                       f"frame size and rate.</span>"
        if bad_sync:
            txt += f"<br><span style='color:#ff8060'>⚠ {html.escape(bad_sync)}</span>"
        if not n:
            txt += "<br><span style='color:#ff8060'>⚠ No channel enabled.</span>"
        if cfg.encoding == "binary" and not bad_sync and not sync and not end:
            txt += "<br><span style='color:#ffc850'>Without sync or end bytes a lost byte " \
                   "shifts all following frames.</span>"
        self.lbl_frame.setText(f"<span style='color:{color}'>{txt}</span>")

    def set_running(self, running):
        self._running = running
        self._update_state()

    def set_config(self, cfg: SignalConfig):
        self._loading = True
        try:
            # (a configuration saved with the demo generator opens with the COM port)
            self.cb_source.setCurrentIndex(max(0, self.cb_source.findData(cfg.source)))
            self.stack.setCurrentIndex(list(sources.SOURCES).index(self.cb_source.currentData()))
            if cfg.com_port:
                self.cb_port.setCurrentText(cfg.com_port)
            self.cb_baud.setCurrentText(str(cfg.com_baud))
            self.cb_databits.setCurrentIndex(max(0, self.cb_databits.findData(cfg.com_databits)))
            self.cb_parity.setCurrentIndex(max(0, self.cb_parity.findData(cfg.com_parity)))
            self.cb_stop.setCurrentIndex(max(0, self.cb_stop.findData(float(cfg.com_stopbits))))
            self.cb_ftdi.setCurrentText(cfg.ftdi_serial)
            self.cb_ftdi_mode.setCurrentIndex(max(0, self.cb_ftdi_mode.findData(cfg.ftdi_mode)))
            self.cb_ftdi_baud.setCurrentText(str(cfg.ftdi_baud))
            self.sp_latency.setValue(cfg.ftdi_latency_ms)
            self.cb_encoding.setCurrentIndex(max(0, self.cb_encoding.findData(cfg.encoding)))
            self.ed_sync.setText(cfg.sync_hex)
            self.ed_end.setText(cfg.end_hex)
            self.cb_trig.setCurrentIndex(max(0, self.cb_trig.findData(cfg.trigger_mode)))
            self.ed_trig.setText(cfg.trigger_hex)
            self.cb_order.setCurrentIndex(max(0, self.cb_order.findData(cfg.byte_order)))
            self.cb_delim.setCurrentIndex(max(0, self.cb_delim.findData(cfg.delimiter)))
            self.cb_layout.setCurrentIndex(1 if cfg.byte_aligned else 0)
            self.sp_rate.setValue(cfg.sample_rate)
            self.cb_time.setCurrentIndex(max(0, self.cb_time.findData(cfg.time_base)))
            self.cb_mem.setCurrentIndex(max(0, self.cb_mem.findData(cfg.memory_mode)))
            self.sp_mem.setValue(cfg.scope_mb)
            for e, c in zip(self.editors, cfg.channels):
                e.set_channel(c)
            self.chk_gap_stop.setChecked(cfg.gap_stop)
            self._fill_counter(cfg.counter_channel)
            self._apply_limits()
        finally:
            self._loading = False
        if cfg.source == "ftdi":
            self.refresh_ftdi()
        self._update_state()
        self.changed.emit()

    def config(self) -> SignalConfig:
        def as_int(cb, default):
            try:
                return int(cb.currentText())
            except ValueError:
                return default
        return SignalConfig(
            source=self.cb_source.currentData(),
            com_port=self.cb_port.currentText().strip(),
            com_baud=as_int(self.cb_baud, 115200),
            com_databits=self.cb_databits.currentData(),
            com_parity=self.cb_parity.currentData(),
            com_stopbits=self.cb_stop.currentData(),
            ftdi_serial=self.cb_ftdi.currentText().strip(),
            ftdi_baud=as_int(self.cb_ftdi_baud, 3_000_000),
            ftdi_mode=self.cb_ftdi_mode.currentData(),
            ftdi_latency_ms=self.sp_latency.value(),
            encoding=self.cb_encoding.currentData(),
            sync_hex=self.ed_sync.text().strip(),
            end_hex=self.ed_end.text().strip(),
            trigger_mode=self.cb_trig.currentData(),
            trigger_hex=self.ed_trig.text().strip(),
            byte_order=self.cb_order.currentData(),
            delimiter=self.cb_delim.currentData(),
            byte_aligned=bool(self.cb_layout.currentData()),
            sample_rate=self.sp_rate.value(),
            time_base=self.cb_time.currentData(),
            memory_mode=self.cb_mem.currentData(),
            scope_mb=self.sp_mem.value(),
            counter_channel=self.cb_counter.currentData()
            if self.cb_counter.currentData() is not None else -1,
            gap_stop=self.chk_gap_stop.isChecked(),
            channels=[e.channel() for e in self.editors])


# ── channel display panel ────────────────────────────────────────────────────
class ChannelViewBox(QFrame):
    changed = pyqtSignal()
    autoRequested = pyqtSignal(int)

    def __init__(self, idx):
        super().__init__()
        self.idx = idx
        color = ALL_COLORS[idx]
        self.setObjectName("chView")
        self.setStyleSheet(f"QFrame#chView{{border:1px solid #3b424d;border-left:4px solid {color};"
                           f"border-radius:3px;background:#24282f;}}")
        lay = QGridLayout(self)
        lay.setContentsMargins(8, 5, 6, 5)
        lay.setVerticalSpacing(3)
        self.chk = QCheckBox()
        self.chk.setChecked(True)
        self.chk.setToolTip("Show this channel on the screen")
        self.tag = "MATH" if idx == MATH else f"CH{idx + 1}"
        self.lbl_name = QLabel(self.tag)
        self.lbl_name.setStyleSheet(f"color:{color};font-weight:bold;background:transparent;")
        self.lbl_name.setMaximumWidth(130)       # a long name is cut, the dock stays narrow
        self.lbl_value = QLabel("—")
        self.lbl_value.setAlignment(Qt.AlignRight | Qt.AlignVCenter)
        self.lbl_value.setStyleSheet(f"color:{color};font: bold 13pt 'Consolas';background:transparent;")
        self.sp_scale = EngSpin(1e-9, 1e12, 1.0, steps125=True)
        self.sp_scale.setToolTip("Scale: units per division (arrows / wheel: 1-2-5 steps)")
        self.lbl_unit = QLabel("V/div")
        self.lbl_unit.setStyleSheet("color:#aab2bd;background:transparent;")
        self.sp_pos = QDoubleSpinBox()
        self.sp_pos.setRange(-1e12, 1e12)     # a large DC offset needs a position far away
        self.sp_pos.setDecimals(2)
        self.sp_pos.setSingleStep(0.1)
        self.sp_pos.setSuffix(" div")
        self.sp_pos.setToolTip("Vertical position of the zero line (also: drag the marker at "
                               "the left edge of the screen)")
        self.btn_auto = QPushButton("Auto")
        self.btn_auto.setToolTip("Fit the scale and position to the visible data")
        self.btn_interp = QToolButton()
        self.btn_interp.setCheckable(True)
        self.btn_interp.setAutoRaise(True)
        self.btn_interp.setFixedSize(22, 20)
        self.btn_interp.setIconSize(QSize(16, 12))
        self.btn_interp.setStyleSheet("QToolButton{border:0;padding:0;background:transparent;}"
                                      "QToolButton:hover{background:#363d47;}")
        self._color = color
        self._show_interp()
        self.btn_interp.toggled.connect(self._interp_toggled)
        head = QHBoxLayout()
        head.addWidget(self.chk)
        head.addWidget(self.lbl_name)
        head.addWidget(self.btn_interp)
        head.addStretch(1)
        head.addWidget(self.lbl_value)
        lay.addLayout(head, 0, 0, 1, 3)
        lab = QLabel("Scale"); lab.setStyleSheet("color:#aab2bd;background:transparent;")
        lay.addWidget(lab, 1, 0)
        lay.addWidget(self.sp_scale, 1, 1)
        lay.addWidget(self.lbl_unit, 1, 2)
        lab = QLabel("Position"); lab.setStyleSheet("color:#aab2bd;background:transparent;")
        lay.addWidget(lab, 2, 0)
        lay.addWidget(self.sp_pos, 2, 1)
        lay.addWidget(self.btn_auto, 2, 2)
        lay.setColumnStretch(3, 1)
        set_widths(field_width(self.sp_pos, "-10.00 div"), self.sp_scale, self.sp_pos)
        self.btn_auto.setFixedWidth(self.btn_auto.sizeHint().width())
        self.grid = lay
        self.chk.toggled.connect(lambda *_: self.changed.emit())
        self.sp_scale.valueChanged.connect(lambda *_: self.changed.emit())
        self.sp_pos.valueChanged.connect(lambda *_: self.changed.emit())
        self.btn_auto.clicked.connect(lambda: self.autoRequested.emit(self.idx))

    def _interp_toggled(self, *_):
        self._show_interp()
        self.changed.emit()

    def _show_interp(self):
        steps = self.btn_interp.isChecked()
        self.btn_interp.setIcon(interp_icon(steps, self._color))
        self.btn_interp.setToolTip(
            "Interpolation: steps — each value is held until the next sample (click: linear)"
            if steps else
            "Interpolation: linear — straight lines between the samples (click: steps)")

    def set_view(self, v: ChannelView):
        for w in (self.chk, self.sp_scale, self.sp_pos, self.btn_interp):
            w.blockSignals(True)
        self.chk.setChecked(v.show)
        self.sp_scale.setValue(v.scale)
        self.sp_pos.setValue(v.pos)
        self.btn_interp.setChecked(v.steps)
        for w in (self.chk, self.sp_scale, self.sp_pos, self.btn_interp):
            w.blockSignals(False)
        self._show_interp()

    def view(self):
        return ChannelView(self.chk.isChecked(), self.sp_scale.value(), self.sp_pos.value(),
                           self.btn_interp.isChecked())

    def set_channel(self, c: ChannelConfig):
        self.lbl_name.setText(f"{self.tag}  {c.name}" if c.name and c.name != self.tag
                              else self.tag)
        self.lbl_name.setToolTip(self.lbl_name.text() + (f"  [{c.unit}]" if c.unit else ""))
        self.lbl_unit.setText(f"{c.unit}/div" if c.unit else "/div")


class MathEditor(QFrame):
    """Definition of the math channel (below the channels in the Signal dock)."""
    changed = pyqtSignal()

    def __init__(self):
        super().__init__()
        self.setObjectName("mathEd")
        self.setStyleSheet(f"QFrame#mathEd{{border:1px solid #3b424d;border-left:4px solid "
                           f"{MATH_COLOR};border-radius:3px;background:#24282f;}}"
                           "QLabel{background:transparent;}")
        g = QGridLayout(self)
        g.setContentsMargins(8, 5, 6, 6)
        g.setVerticalSpacing(4)
        self.chk = QCheckBox("MATH")
        self.chk.setStyleSheet(f"QCheckBox{{color:{MATH_COLOR};font-weight:bold;"
                               "background:transparent;}")
        self.chk.setToolTip("Show a calculated channel M (violet)")
        self.ed_name = QLineEdit()
        self.ed_name.setPlaceholderText("Name")
        self.ed_unit = QLineEdit()
        self.ed_unit.setPlaceholderText("Unit")
        self.ed_unit.setMaximumWidth(60)
        self.cb_op = QComboBox()
        for k, v in MATH_OPS.items():
            self.cb_op.addItem(v, k)
        self.cb_a = QComboBox()
        self.cb_b = QComboBox()
        for i in range(MAX_CHANNELS):
            self.cb_a.addItem(f"CH{i + 1}", i)
            self.cb_b.addItem(f"CH{i + 1}", i)
        self.cb_b.addItem("Constant", -1)
        self.sp_const = EngSpin(-1e15, 1e15, 1.0)
        self.sp_const.setToolTip("Constant used as B")
        self.cb_order = QComboBox()
        for k, v in FILTER_ORDERS.items():
            self.cb_order.addItem(v, k)
        self.cb_order.setToolTip("Butterworth filter; the 4th order is built from two "
                                 "2nd-order sections")
        self.sp_cut = EngSpin(1e-6, MAX_SAMPLE_RATE / 2, 10.0)
        self.sp_cut.setSuffix(" Hz")
        self.sp_cut.setToolTip("Cut-off frequency (−3 dB), below half the sample rate")
        self.sp_gain = EngSpin(-1e15, 1e15, 1.0)
        self.sp_gain.setToolTip("M = result × gain + offset")
        self.sp_off = EngSpin(-1e15, 1e15, 0.0)
        self.sp_off.setToolTip("M = result × gain + offset")
        self.lbl_formula = QLabel()
        self.lbl_formula.setWordWrap(True)
        self.lbl_formula.setStyleSheet(f"color:{MATH_COLOR};font-size:9pt;")
        self.lbl_status = QLabel()
        self.lbl_status.setWordWrap(True)
        self.lbl_status.setStyleSheet("color:#ff8060;font-size:9pt;")
        self.lbl_status.hide()

        def lab(t):
            w = QLabel(t)
            w.setStyleSheet("color:#aab2bd;background:transparent;")
            return w
        # the same columns as the channel editors above (label | field | label | field)
        g.addWidget(self.chk, 0, 0)
        g.addWidget(self.ed_name, 0, 1)
        g.addWidget(self.ed_unit, 0, 3)
        g.addWidget(lab("Operation"), 1, 0)
        g.addWidget(self.cb_op, 1, 1, 1, 3)
        g.addWidget(lab("A"), 2, 0)
        g.addWidget(self.cb_a, 2, 1)
        self.lab_b = lab("B")
        g.addWidget(self.lab_b, 3, 0)
        g.addWidget(self.cb_b, 3, 1)
        g.addWidget(self.sp_const, 3, 3)
        self.lab_f = lab("Filter")
        g.addWidget(self.lab_f, 4, 0)
        g.addWidget(self.cb_order, 4, 1)
        g.addWidget(self.sp_cut, 4, 3)
        g.addWidget(lab("Gain"), 5, 0)
        g.addWidget(self.sp_gain, 5, 1)
        g.addWidget(lab("Offset"), 5, 2)
        g.addWidget(self.sp_off, 5, 3)
        g.addWidget(self.lbl_formula, 6, 0, 1, 5)
        g.addWidget(self.lbl_status, 7, 0, 1, 5)
        g.setColumnStretch(4, 1)
        set_widths(field_width(self.sp_gain), self.ed_name, self.cb_a, self.cb_b, self.cb_order,
                   self.sp_gain)
        set_widths(field_width(self.sp_cut, "10000 Hz"), self.ed_unit, self.sp_const,
                   self.sp_cut, self.sp_off)
        self.grid = g
        self.chk.toggled.connect(self._changed)
        for w in (self.ed_name, self.ed_unit):
            w.textChanged.connect(self._changed)
        for w in (self.cb_op, self.cb_a, self.cb_b, self.cb_order):
            w.currentIndexChanged.connect(self._changed)
        for w in (self.sp_const, self.sp_cut, self.sp_gain, self.sp_off):
            w.valueChanged.connect(self._changed)
        self._loading = False
        self._update_enabled()

    def _changed(self, *_):
        self._update_enabled()
        if not self._loading:
            self.changed.emit()

    def _update_enabled(self):
        on = self.chk.isChecked()
        m = self.math()
        filt = m.is_filter()
        for w in (self.ed_name, self.ed_unit, self.cb_op, self.cb_a, self.sp_gain, self.sp_off):
            w.setEnabled(on)
        for w in (self.lab_b, self.cb_b):
            w.setEnabled(on and not filt)
        self.sp_const.setEnabled(on and not filt and m.b < 0)
        for w in (self.lab_f, self.cb_order, self.sp_cut):
            w.setEnabled(on and filt)
        self.lbl_formula.setText(simplelog_math.formula(m) if on else
                                 "Off — tick to calculate a channel from CH1 … CH8")
        self.lbl_formula.setStyleSheet(f"color:{MATH_COLOR if on else '#7d8590'};font-size:9pt;")

    def set_status(self, text, color="#ff8060"):
        self.lbl_status.setText(text)
        self.lbl_status.setStyleSheet(f"color:{color};font-size:9pt;")
        self.lbl_status.setVisible(bool(text))

    def set_math(self, m: MathConfig):
        self._loading = True
        try:
            self.chk.setChecked(m.enabled)
            self.ed_name.setText(m.name)
            self.ed_unit.setText(m.unit)
            self.cb_op.setCurrentIndex(max(0, self.cb_op.findData(m.op)))
            self.cb_a.setCurrentIndex(max(0, self.cb_a.findData(m.a)))
            self.cb_b.setCurrentIndex(max(0, self.cb_b.findData(m.b)))
            self.sp_const.setValue(m.const)
            self.cb_order.setCurrentIndex(max(0, self.cb_order.findData(m.order)))
            self.sp_cut.setValue(m.cutoff)
            self.sp_gain.setValue(m.gain)
            self.sp_off.setValue(m.offset)
        finally:
            self._loading = False
        self._update_enabled()

    def math(self):
        return MathConfig(self.chk.isChecked(), self.ed_name.text().strip(),
                          self.ed_unit.text().strip(), self.cb_op.currentData() or "add",
                          self.cb_a.currentData() if self.cb_a.currentData() is not None else 0,
                          self.cb_b.currentData() if self.cb_b.currentData() is not None else 1,
                          self.sp_const.value(), self.cb_order.currentData() or 2,
                          self.sp_cut.value(), self.sp_gain.value(), self.sp_off.value())


class Cursors:
    """Measuring cursors: two time cursors (seconds) and two voltage cursors (values of the
    source channel, so they stay on the signal when the scale or position changes)."""

    def __init__(self):
        self.t_on = False
        self.v_on = False
        self.t = [0.0, 0.0]
        self.v = [0.0, 0.0]
        self.source = 0             # channel of the voltage cursors


class MeasurePanel(QFrame):
    """Cursor switches and read-out (Channels dock)."""
    toggled = pyqtSignal(str, bool)          # ("t" | "v", on)
    sourceChosen = pyqtSignal(int)
    placeRequested = pyqtSignal()

    def __init__(self):
        super().__init__()
        self.setObjectName("measure")
        self.setStyleSheet("QFrame#measure{border:1px solid #3b424d;border-left:4px solid "
                           "#e2e5e9;border-radius:3px;background:#24282f;}"
                           "QLabel,QCheckBox{background:transparent;}")
        g = QGridLayout(self)
        g.setContentsMargins(8, 5, 6, 6)
        g.setVerticalSpacing(5)
        title = QLabel("Cursors")
        title.setStyleSheet("font-weight:bold;")
        self.chk_t = QCheckBox("Time")
        self.chk_t.setToolTip("Two time cursors T1 / T2: drag them on the screen (C)")
        self.chk_v = QCheckBox("Voltage")
        self.chk_v.setToolTip("Two level cursors V1 / V2 of one channel: drag them on the "
                              "screen (V)")
        self.cb_source = QComboBox()
        self.cb_source.setToolTip("Channel the voltage cursors measure (its unit and scale)")
        self.btn_place = QPushButton("Place in view")
        self.btn_place.setToolTip("Bring the active cursors back to the visible part")
        self.lbl = QLabel()
        self.lbl.setTextFormat(Qt.RichText)
        self.lbl.setTextInteractionFlags(Qt.TextSelectableByMouse)
        self.lbl.setStyleSheet("font-size:8pt;")
        lab = QLabel("V source")
        lab.setStyleSheet("color:#aab2bd;")
        g.addWidget(title, 0, 0)
        g.addLayout(_row(self.chk_t, self.chk_v), 0, 1, 1, 2)
        g.addWidget(lab, 1, 0)
        g.addWidget(self.cb_source, 1, 1)
        g.addWidget(self.btn_place, 2, 1, 1, 2, Qt.AlignRight)
        g.addWidget(self.lbl, 3, 0, 1, 4)
        g.setColumnStretch(3, 1)
        self.btn_place.setFixedWidth(self.btn_place.sizeHint().width())
        self.grid = g
        self.chk_t.toggled.connect(lambda on: self.toggled.emit("t", on))
        self.chk_v.toggled.connect(lambda on: self.toggled.emit("v", on))
        self.cb_source.activated.connect(
            lambda i: self.sourceChosen.emit(self.cb_source.itemData(i)))
        self.btn_place.clicked.connect(self.placeRequested.emit)
        self._items = None
        self._text = None

    def show_state(self, cur, sources_, source, text):
        """sources_: [(channel, label)]"""
        for w, on in ((self.chk_t, cur.t_on), (self.chk_v, cur.v_on)):
            w.blockSignals(True)
            w.setChecked(on)
            w.blockSignals(False)
        if sources_ != self._items:
            self._items = sources_
            self.cb_source.clear()
            for ch, label in sources_:
                self.cb_source.addItem(label, ch)
        i = self.cb_source.findData(source)
        if i >= 0 and i != self.cb_source.currentIndex() \
                and not self.cb_source.view().isVisible():
            self.cb_source.setCurrentIndex(i)
        self.cb_source.setEnabled(cur.v_on)
        self.btn_place.setEnabled(cur.t_on or cur.v_on)
        if text != self._text:
            self._text = text
            self.lbl.setText(text)
            self.lbl.setVisible(bool(text))         # no empty row while the cursors are off


def _box_style(name, color):
    return (f"QFrame#{name}{{border:1px solid #3b424d;border-left:4px solid {color};"
            f"border-radius:3px;background:#24282f;}}QLabel,QCheckBox{{background:transparent;}}")


class StatsPanel(QWidget):
    """Automatic measurements of the shown channels over the screen or T1 … T2 (panel below
    the screen): one row per channel, one column per value."""
    changed = pyqtSignal()
    resized = pyqtSignal()

    def __init__(self, keys):
        super().__init__()
        lay = QHBoxLayout(self)
        lay.setContentsMargins(8, 4, 8, 6)
        lay.setSpacing(14)
        self.btn = QToolButton()
        self.btn.setText("Values")
        self.btn.setPopupMode(QToolButton.InstantPopup)
        self.btn.setToolTip("Choose the values that are measured")
        menu = QMenu(self.btn)
        self.actions_ = []
        for key, label in QUANTITIES:
            a = menu.addAction(label)
            a.setCheckable(True)
            a.setChecked(key in keys)
            a.setData(key)
            a.toggled.connect(lambda *_: self.changed.emit())
            self.actions_.append(a)
        self.btn.setMenu(menu)
        self.lbl_range = QLabel()
        self.lbl_range.setStyleSheet("color:#8a929d;")
        self.lbl_range.setToolTip("Measured over the screen, or between T1 and T2 while the "
                                  "time cursors are on. ≈: a long range is measured on evenly "
                                  "spread parts of it.")
        side = QVBoxLayout()
        side.setSpacing(4)
        side.addWidget(self.btn, 0, Qt.AlignLeft)
        side.addWidget(self.lbl_range)
        side.addStretch(1)
        lay.addLayout(side)
        self.lbl = QLabel()
        self.lbl.setTextFormat(Qt.RichText)
        self.lbl.setTextInteractionFlags(Qt.TextSelectableByMouse)
        self.lbl.setAlignment(Qt.AlignLeft | Qt.AlignTop)
        # the table must not make the window wider: two columns are only used when they fit
        self.lbl.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Preferred)
        lay.addWidget(self.lbl, 1)
        self._text = None
        self.set_text("", "")

    def keys(self):
        return [a.data() for a in self.actions_ if a.isChecked()]

    def set_text(self, table, where):
        self.lbl_range.setText(where)
        if table != self._text:
            self._text = table
            self.lbl.setText(table)
            self.resized.emit()


class TriggerPanel(QFrame):
    """Signal trigger settings (Channels dock)."""
    changed = pyqtSignal()
    singleRequested = pyqtSignal()

    def __init__(self):
        super().__init__()
        self.setObjectName("trigger")
        self.setStyleSheet(_box_style("trigger", "#ff9d2e"))
        g = QGridLayout(self)
        g.setContentsMargins(8, 5, 6, 6)
        g.setVerticalSpacing(4)
        title = QLabel("Scope trigger")
        title.setStyleSheet("font-weight:bold;")
        self.cb_mode = QComboBox()
        for key, label in TRIG_MODES:
            self.cb_mode.addItem(label, key)
        self.cb_mode.setToolTip(
            "Off: the screen runs along with the data.\n"
            "Auto: each sweep starts at the trigger point; without a trigger the screen runs "
            "along.\n"
            "Normal: the screen shows the newest triggered sweep and waits for the next.\n"
            "Single: one triggered sweep, then the acquisition stops (a recording keeps "
            "running, only the screen holds).")
        self.btn_single = QPushButton("Single")
        self.btn_single.setToolTip("Wait for one trigger, show it and stop (S); starts the "
                                   "acquisition when it is stopped")
        self.cb_source = QComboBox()
        self.cb_source.setToolTip("Channel whose level crossings trigger")
        self.cb_edge = QComboBox()
        self.cb_edge.addItem("Rising", True)
        self.cb_edge.addItem("Falling", False)
        self.cb_edge.setToolTip("Rising: the signal crosses the level upwards")
        self.sp_level = EngSpin(-1e12, 1e12, 0.0)
        self.sp_level.setToolTip("Trigger level in the units of the source channel (also: drag "
                                 "the marker at the right edge of the screen)")
        self.lbl_unit = QLabel("V")
        self.lbl_unit.setStyleSheet("color:#aab2bd;")
        self.sp_pre = QDoubleSpinBox()
        self.sp_pre.setRange(0, 100)
        self.sp_pre.setDecimals(0)
        self.sp_pre.setSingleStep(10)
        self.sp_pre.setSuffix(" %")
        self.sp_pre.setToolTip("Where the trigger point lies on the screen: 0 % left edge, "
                               "50 % centre, 100 % right edge (the time before it is the "
                               "pre-trigger part)")
        g.addWidget(title, 0, 0, 1, 2)
        g.addWidget(self.btn_single, 0, 2)
        for row, (text, w) in enumerate((("Mode", self.cb_mode), ("Source", self.cb_source), ("Edge", self.cb_edge),
                                          ("Level", self.sp_level), ("Position", self.sp_pre)), 1):
            lab = QLabel(text)
            lab.setStyleSheet("color:#aab2bd;")
            g.addWidget(lab, row, 0)
            g.addWidget(w, row, 1)
        g.addWidget(self.lbl_unit, 4, 2)
        g.setColumnStretch(3, 1)
        set_widths(field_width(self.sp_level, "-10.00 div"), self.cb_mode, self.cb_source,
                   self.cb_edge, self.sp_level, self.sp_pre)
        self.btn_single.setFixedWidth(self.btn_single.sizeHint().width())
        self.grid = g
        self._items = None
        for w in (self.cb_mode, self.cb_source, self.cb_edge):
            w.activated.connect(lambda *_: self.changed.emit())
        self.sp_level.valueChanged.connect(lambda *_: self.changed.emit())
        self.sp_pre.valueChanged.connect(lambda *_: self.changed.emit())
        self.btn_single.clicked.connect(self.singleRequested.emit)

    def show_state(self, t: TriggerSettings, sources_, source, unit):
        """sources_: [(channel, label)]"""
        ws = (self.cb_mode, self.cb_source, self.cb_edge, self.sp_level, self.sp_pre)
        for w in ws:
            w.blockSignals(True)
        if sources_ != self._items:
            self._items = sources_
            self.cb_source.clear()
            for ch, label in sources_:
                self.cb_source.addItem(label, ch)
        for cb, data in ((self.cb_mode, t.mode), (self.cb_source, source),
                         (self.cb_edge, t.rising)):
            i = cb.findData(data)
            if i >= 0 and i != cb.currentIndex() and not cb.view().isVisible():
                cb.setCurrentIndex(i)
        if not self.sp_level.hasFocus() and self.sp_level.value() != t.level:
            self.sp_level.setValue(t.level)
        if not self.sp_pre.hasFocus() and self.sp_pre.value() != t.pre:
            self.sp_pre.setValue(t.pre)
        for w in ws:
            w.blockSignals(False)
        self.lbl_unit.setText(unit)

    def settings(self, old: TriggerSettings):
        src = self.cb_source.currentData()
        return TriggerSettings(self.cb_mode.currentData(),
                               old.source if src is None else src,
                               bool(self.cb_edge.currentData()), self.sp_level.value(),
                               self.sp_pre.value())


class LimitPanel(QFrame):
    """Limit alarms (Channels dock): the limits of one channel at a time, what an alarm
    does, the alarms so far."""
    changed = pyqtSignal()
    channelChosen = pyqtSignal(int)
    clearRequested = pyqtSignal()
    jumpRequested = pyqtSignal(int)          # -1 previous, +1 next

    def __init__(self):
        super().__init__()
        self.setObjectName("limits")
        self.setStyleSheet(_box_style("limits", ALARM_COLOR))
        g = QGridLayout(self)
        g.setContentsMargins(8, 5, 6, 6)
        g.setVerticalSpacing(4)
        title = QLabel("Limits")
        title.setStyleSheet("font-weight:bold;")
        self.btn_clear = QPushButton("Clear")
        self.btn_clear.setToolTip("Remove all alarm marks")
        self.cb_channel = QComboBox()
        self.cb_channel.setToolTip("Channel whose limits are shown and edited (every channel "
                                   "has its own)")
        self.chk_upper = QCheckBox("Upper")
        self.chk_upper.setToolTip("Alarm when the channel rises above the upper limit")
        self.chk_lower = QCheckBox("Lower")
        self.chk_lower.setToolTip("Alarm when the channel falls below the lower limit")
        self.sp_upper = EngSpin(-1e12, 1e12, 1.0)
        self.sp_lower = EngSpin(-1e12, 1e12, -1.0)
        for w in (self.sp_upper, self.sp_lower):
            w.setToolTip("Limit in the units of the channel")
        self.lbl_unit_u = QLabel("V")
        self.lbl_unit_l = QLabel("V")
        for w in (self.lbl_unit_u, self.lbl_unit_l):
            w.setStyleSheet("color:#aab2bd;")
        self.cb_action = QComboBox()
        for key, label in LIMIT_ACTIONS:
            self.cb_action.addItem(label, key)
        self.cb_action.setToolTip(
            "What an alarm does besides marking the time (the same for all channels):\n"
            "Start recording: a recording starts at the alarm, if none is running.\n"
            "Stop recording: a running recording is ended and saved.\n"
            "Stop acquisition: the acquisition (and a recording) stops.")
        self.btn_prev = QToolButton()
        self.btn_prev.setArrowType(Qt.LeftArrow)
        self.btn_prev.setToolTip("Show the previous alarm (Shift+N)")
        self.btn_next = QToolButton()
        self.btn_next.setArrowType(Qt.RightArrow)
        self.btn_next.setToolTip("Show the next alarm (N)")
        self.lbl_count = QLabel("0")
        self.lbl_count.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Preferred)  # no wider dock
        for b in (self.btn_prev, self.btn_next):
            b.setFixedSize(24, 20)
        self.lbl_last = QLabel()
        self.lbl_last.setTextFormat(Qt.RichText)
        self.lbl_last.setStyleSheet("font-size:8pt;")
        self.lbl_last.setWordWrap(True)         # a long alarm text must not widen the dock
        self.lbl_last.setTextInteractionFlags(Qt.TextSelectableByMouse)
        g.addWidget(title, 0, 0, 1, 2)
        g.addWidget(self.btn_clear, 0, 2)
        lab = QLabel("Channel")
        lab.setStyleSheet("color:#aab2bd;")
        g.addWidget(lab, 1, 0)
        g.addWidget(self.cb_channel, 1, 1)
        g.addWidget(self.chk_upper, 2, 0)
        g.addWidget(self.sp_upper, 2, 1)
        g.addWidget(self.lbl_unit_u, 2, 2)
        g.addWidget(self.chk_lower, 3, 0)
        g.addWidget(self.sp_lower, 3, 1)
        g.addWidget(self.lbl_unit_l, 3, 2)
        lab = QLabel("Action")
        lab.setStyleSheet("color:#aab2bd;")
        g.addWidget(lab, 4, 0)
        g.addWidget(self.cb_action, 4, 1, 1, 2)     # spans the unit column: a long item
        lab = QLabel("Alarms")
        lab.setStyleSheet("color:#aab2bd;")
        g.addWidget(lab, 5, 0)
        row = QHBoxLayout()
        row.setSpacing(6)
        row.addWidget(self.btn_prev)
        row.addWidget(self.btn_next)
        row.addWidget(self.lbl_count, 1)
        g.addLayout(row, 5, 1, 1, 3)
        g.addWidget(self.lbl_last, 6, 0, 1, 4)
        g.setColumnStretch(3, 1)
        set_widths(field_width(self.sp_upper, "-10.00 div"), self.cb_channel, self.sp_upper,
                   self.sp_lower)
        set_widths(0, self.cb_action)
        self.btn_clear.setFixedWidth(self.btn_clear.sizeHint().width())
        self.grid = g
        self._items = None
        self.chk_upper.toggled.connect(lambda *_: self._edited())
        self.chk_lower.toggled.connect(lambda *_: self._edited())
        self.sp_upper.valueChanged.connect(lambda *_: self._edited())
        self.sp_lower.valueChanged.connect(lambda *_: self._edited())
        self.cb_action.activated.connect(lambda *_: self.changed.emit())
        self.cb_channel.activated.connect(
            lambda i: self.channelChosen.emit(self.cb_channel.itemData(i)))
        self.btn_clear.clicked.connect(self.clearRequested.emit)
        self.btn_prev.clicked.connect(lambda: self.jumpRequested.emit(-1))
        self.btn_next.clicked.connect(lambda: self.jumpRequested.emit(1))

    def _edited(self):
        self.sp_upper.setEnabled(self.chk_upper.isChecked())
        self.sp_lower.setEnabled(self.chk_lower.isChecked())
        self.changed.emit()

    def show_state(self, lim: ChannelLimits, items, channel, unit, action, count, last):
        """items: [(channel, label)]; last: text of the newest alarm."""
        ws = (self.cb_channel, self.chk_upper, self.chk_lower, self.sp_upper, self.sp_lower,
              self.cb_action)
        for w in ws:
            w.blockSignals(True)
        if items != self._items:
            self._items = items
            self.cb_channel.clear()
            for ch, label in items:
                self.cb_channel.addItem(label, ch)
        for cb, data in ((self.cb_channel, channel), (self.cb_action, action)):
            i = cb.findData(data)
            if i >= 0 and i != cb.currentIndex() and not cb.view().isVisible():
                cb.setCurrentIndex(i)
        self.chk_upper.setChecked(lim.upper_on)
        self.chk_lower.setChecked(lim.lower_on)
        for sp, v in ((self.sp_upper, lim.upper), (self.sp_lower, lim.lower)):
            if not sp.hasFocus() and sp.value() != v:
                sp.setValue(v)
        for w in ws:
            w.blockSignals(False)
        self.sp_upper.setEnabled(lim.upper_on)
        self.sp_lower.setEnabled(lim.lower_on)
        self.lbl_unit_u.setText(unit)
        self.lbl_unit_l.setText(unit)
        self.lbl_count.setText(count)
        for w in (self.btn_clear, self.btn_prev, self.btn_next):
            w.setEnabled(count != "0")
        if last != self.lbl_last.text():
            self.lbl_last.setText(last)
        self.lbl_last.setVisible(bool(last))

    def limits(self, old: ChannelLimits):
        return replace(old, upper_on=self.chk_upper.isChecked(), upper=self.sp_upper.value(),
                       lower_on=self.chk_lower.isChecked(), lower=self.sp_lower.value())

    def action(self):
        return self.cb_action.currentData()


class MarkerPanel(QFrame):
    """Event markers (Channels dock): the list, Add. Click: show it, double-click: note."""
    addRequested = pyqtSignal()
    chosen = pyqtSignal(int)
    editRequested = pyqtSignal(int)
    deleteRequested = pyqtSignal(int)

    def __init__(self):
        super().__init__()
        self.setObjectName("markers")
        self.setStyleSheet(_box_style("markers", MARKER_COLOR))
        g = QGridLayout(self)
        g.setContentsMargins(8, 5, 6, 6)
        g.setVerticalSpacing(4)
        title = QLabel("Markers")
        title.setStyleSheet("font-weight:bold;")
        self.btn_add = QPushButton("Add")
        self.btn_add.setToolTip("Set a numbered marker with a note (M): while running at the "
                                "newest data, else under the mouse or in the middle of the "
                                "screen")
        self.list = QListWidget()
        self.list.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        self.list.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Fixed)
        self.list.setToolTip("Click: show the marker, double-click: edit its note, Del: delete")
        self.list.setStyleSheet("QListWidget{font-size:8pt;background:#1b1e23;"
                                "border:1px solid #3b424d;}")
        g.addWidget(title, 0, 0, 1, 2)
        g.addWidget(self.btn_add, 0, 2)
        g.addWidget(self.list, 1, 0, 1, 4)
        g.setColumnStretch(3, 1)
        self.btn_add.setFixedWidth(self.btn_add.sizeHint().width())
        self.grid = g
        self._rows = None
        self.btn_add.clicked.connect(self.addRequested.emit)
        self.list.itemClicked.connect(lambda it: self.chosen.emit(it.data(Qt.UserRole)))
        self.list.itemDoubleClicked.connect(
            lambda it: self.editRequested.emit(it.data(Qt.UserRole)))
        self.list.installEventFilter(self)

    def eventFilter(self, obj, e):
        if obj is self.list and e.type() == QEvent.KeyPress and e.key() == Qt.Key_Delete:
            it = self.list.currentItem()
            if it is not None:
                self.deleteRequested.emit(it.data(Qt.UserRole))
            return True
        return False

    def show_markers(self, rows):
        """rows: [(index, text)]"""
        if rows == self._rows:
            return
        self._rows = rows
        self.list.clear()
        for i, text in rows:
            it = QListWidgetItem(text)
            it.setData(Qt.UserRole, i)
            it.setToolTip(text)
            self.list.addItem(it)
        self.list.setVisible(bool(rows))
        h = self.list.sizeHintForRow(0) if rows else 16
        self.list.setFixedHeight(min(len(rows), 6) * h + 4 if rows else 0)


class MarkerDialog(QDialog):
    """Note of a marker; Delete when it exists already."""

    def __init__(self, parent, title, note, can_delete):
        super().__init__(parent)
        self.setWindowTitle(title)
        self.deleted = False
        lay = QVBoxLayout(self)
        lab = QLabel("Note")
        lab.setStyleSheet("color:#aab2bd;")
        self.ed = QLineEdit(note)
        self.ed.setMaxLength(200)
        self.ed.setMinimumWidth(340)
        lay.addWidget(lab)
        lay.addWidget(self.ed)
        bb = QDialogButtonBox(QDialogButtonBox.Ok | QDialogButtonBox.Cancel)
        if can_delete:
            b = bb.addButton("Delete", QDialogButtonBox.DestructiveRole)
            b.clicked.connect(self._delete)
        bb.accepted.connect(self.accept)
        bb.rejected.connect(self.reject)
        lay.addWidget(bb)

    def _delete(self):
        self.deleted = True
        self.accept()


class SpectrumView(QWidget):
    """Amplitude spectrum of one channel (the Spectrum pane below the screen). Wheel: zoom
    the frequency axis, drag: move along it, double-click: all frequencies."""
    LEFT, RIGHT, TOP, BOTTOM = 62, 16, 10, 22

    def __init__(self):
        super().__init__()
        self.setMouseTracking(True)
        self.setMinimumHeight(150)
        self.spec = None            # simplelog_fft.spectrum() result
        self.peak = None            # (f, amplitude)
        self.unit = ""
        self.name = ""
        self.color = QColor(ALL_COLORS[0])
        self.db = True
        self.log_f = False
        self.f_view = None          # zoomed (f0, f1), None: all frequencies
        self.message = "No data"
        self.hover = None
        self._drag = None
        self._db = None             # (bottom, top) of the dB axis, kept while it fits
        self._lin = None            # top of the linear axis
        self.font_small = QFont("Segoe UI", 8)
        self.font_mono = QFont("Consolas", 9)
        self.font_badge = QFont("Segoe UI", 9, QFont.Bold)

    def plot_rect(self):
        r = self.rect()
        return QRectF(self.LEFT, self.TOP, r.width() - self.LEFT - self.RIGHT,
                      r.height() - self.TOP - self.BOTTOM)

    def set_spectrum(self, spec, unit, color):
        self.spec, self.unit, self.color = spec, unit, QColor(color)
        self.peak = fft.peak(spec)
        self._rescale()
        self.update()

    def set_scale(self, db, log_f):
        if (db, log_f) != (self.db, self.log_f):
            if log_f != self.log_f:
                self.f_view = None
            self.db, self.log_f = db, log_f
            self._db = self._lin = None
            self._rescale()
            self.update()

    def _rescale(self):
        """Value axis to the data: dB top on 10 dB, bottom below the noise floor; both stay
        while the data move less than 20 dB, so the picture does not jump while running."""
        s = self.spec
        if s is None or not len(s["amp"]):
            return
        a = s["amp"]
        if self.db:
            d = fft.to_db(a)
            top = math.ceil(float(d.max()) / 10) * 10
            low = math.floor(float(np.percentile(d, 2)) / 10) * 10 - 10
            low = min(max(low, top - 160), top - 40)
            old = self._db
            if old is None or top > old[1] or top < old[1] - 20 or abs(low - old[0]) >= 20:
                self._db = (low, top)
        else:
            m = float(a.max()) * 1.05 or 1.0
            if self._lin is None or m > self._lin or m < self._lin / 3:
                step = nice_step(m, 5)
                self._lin = math.ceil(m / step) * step

    def y_range(self):
        if self.db:
            return self._db or (-120.0, 0.0)
        return 0.0, self._lin or 1.0

    def f_full(self):
        s = self.spec
        if s is None or len(s["f"]) < 2:
            return (1.0, 1000.0) if self.log_f else (0.0, 1.0)
        f = s["f"]
        return (float(f[1]), float(f[-1])) if self.log_f else (0.0, float(f[-1]))

    def f_range(self):
        lo, hi = self.f_full()
        if self.f_view is None:
            return lo, hi
        a, b = max(lo, self.f_view[0]), min(hi, self.f_view[1])
        return (a, b) if b > a else (lo, hi)

    def _u(self, f, rng):
        """0 … 1 across the plot for frequency f (array)."""
        a, b = rng
        if self.log_f:
            with np.errstate(divide="ignore", invalid="ignore"):
                return (np.log10(f) - math.log10(a)) / (math.log10(b) - math.log10(a))
        return (np.asarray(f, np.float64) - a) / (b - a)

    def f_to_x(self, f, g, rng=None):
        return g.left() + self._u(f, rng or self.f_range()) * g.width()

    def x_to_f(self, x, g, rng=None):
        a, b = rng or self.f_range()
        u = (x - g.left()) / g.width()
        if self.log_f:
            return 10 ** (math.log10(a) + u * (math.log10(b) - math.log10(a)))
        return a + u * (b - a)

    def v_to_y(self, v, g):
        lo, hi = self.y_range()
        return g.bottom() - (np.asarray(v, np.float64) - lo) / (hi - lo) * g.height()

    def values(self):
        s = self.spec
        return fft.to_db(s["amp"]) if self.db else s["amp"]

    def unit_text(self):
        return f"dB{self.unit}" if self.db else self.unit

    def value_text(self, v_amp):
        t = si(v_amp, self.unit, 4)
        return f"{t}  ({float(fft.to_db(v_amp)):.1f} {self.unit_text() if self.db else 'dB' + self.unit})"

    # -- painting --
    def paintEvent(self, _):
        p = QPainter(self)
        p.fillRect(self.rect(), QColor("#08090b"))
        g = self.plot_rect()
        p.setPen(QPen(QColor("#14171c")))
        p.setBrush(QColor("#0b0d10"))
        p.drawRect(g)
        rng = self.f_range()
        self._paint_axes(p, g, rng)
        if self.spec is None:
            p.setPen(QColor("#5d6673"))
            p.setFont(QFont("Segoe UI", 11))
            p.drawText(g, Qt.AlignCenter, self.message)
        else:
            self._paint_trace(p, g, rng)
            self._paint_peak(p, g, rng)
            self._paint_hover(p, g, rng)
        p.setPen(QPen(QColor("#4a5360"), 1))
        p.setBrush(Qt.NoBrush)
        p.drawRect(g)
        p.end()

    def _paint_axes(self, p, g, rng):
        grid = QPen(QColor("#262c35"), 1, Qt.DotLine)
        p.setFont(self.font_small)
        fm = QFontMetrics(self.font_small)
        # frequency axis
        a, b = rng
        ticks = []
        if self.log_f:
            for e in range(math.floor(math.log10(a)), math.ceil(math.log10(b)) + 1):
                for m in range(1, 10):
                    f = m * 10.0 ** e
                    if a <= f <= b:
                        ticks.append((f, m == 1 or (m in (2, 5) and b / a < 1e3)))
        else:
            step = nice_step(b - a, max(2, int(g.width() / 90)))
            f = math.ceil(a / step) * step
            while f <= b + 1e-9 * step:
                ticks.append((f, True))
                f += step
        last_x = -1e9
        for f, label in ticks:
            x = float(self.f_to_x(f, g, rng))
            p.setPen(grid if label else QPen(QColor("#1b1f26"), 1, Qt.DotLine))
            p.drawLine(QPointF(x, g.top()), QPointF(x, g.bottom()))
            if label:
                text = si(f, "Hz", 3)
                w = fm.width(text)
                if x - w / 2 > last_x + 6:
                    p.setPen(QColor("#8a929d"))
                    p.drawText(QRectF(x - w / 2 - 2, g.bottom() + 3, w + 4, 14),
                               Qt.AlignCenter, text)
                    last_x = x + w / 2
        # value axis
        lo, hi = self.y_range()
        step = nice_step(hi - lo, max(2, int(g.height() / 30))) if not self.db else \
            (10.0 if (hi - lo) / 10 <= g.height() / 22 else 20.0)
        v = math.ceil(lo / step) * step
        while v <= hi + 1e-9 * step:
            y = float(self.v_to_y(v, g))
            p.setPen(grid)
            p.drawLine(QPointF(g.left(), y), QPointF(g.right(), y))
            p.setPen(QColor("#8a929d"))
            text = f"{v:.0f}" if self.db else si(v, self.unit, 3)
            p.drawText(QRectF(0, y - 8, g.left() - 5, 16), Qt.AlignRight | Qt.AlignVCenter, text)
            v += step
        if self.db:
            p.setPen(QColor("#aab2bd"))
            p.drawText(QRectF(2, 0, g.left() - 5, self.TOP + 2), Qt.AlignLeft | Qt.AlignTop,
                       self.unit_text())

    def _paint_trace(self, p, g, rng):
        s = self.spec
        f, y = s["f"], self.values()
        i0 = max(0, int(np.searchsorted(f, rng[0])) - 1)
        i1 = min(len(f), int(np.searchsorted(f, rng[1], "right")) + 1)
        f, y = f[i0:i1], y[i0:i1]
        if self.log_f:
            keep = f > 0
            f, y = f[keep], y[keep]
        if len(f) < 2:
            return
        xs = self.f_to_x(f, g, rng)
        if len(xs) > 2 * g.width():         # many lines per pixel: the highest of each column
            col = np.floor(xs - g.left()).astype(np.int64)
            starts = np.flatnonzero(np.r_[True, np.diff(col) != 0])
            y = np.maximum.reduceat(y, starts)
            xs = g.left() + col[starts] + 0.5
        ys = np.clip(self.v_to_y(y, g), g.top() - 1e4, g.bottom() + 1e4)
        p.save()
        p.setClipRect(g.adjusted(1, 1, -1, -1))
        p.setRenderHint(QPainter.Antialiasing, len(xs) < g.width())
        p.setPen(QPen(self.color, 1.0))
        p.drawPolyline(fast_polygon(xs, ys))
        p.restore()

    def _paint_peak(self, p, g, rng):
        if self.peak is None:
            return
        fp, ap = self.peak
        p.setFont(self.font_badge)
        text = f"{self.name}   Peak  {si(fp, 'Hz', 5)}   {self.value_text(ap)}".strip()
        fm = QFontMetrics(self.font_badge)
        r = QRectF(g.left() + 8, g.top() + 6, fm.width(text) + 14, 20)
        p.setPen(QPen(QColor("#3b424d")))
        p.setBrush(QColor(20, 23, 28, 225))
        p.drawRoundedRect(r, 3, 3)
        p.setPen(self.color)
        p.drawText(r, Qt.AlignCenter, text)
        if rng[0] <= fp <= rng[1]:
            x = float(self.f_to_x(fp, g, rng))
            y = float(self.v_to_y(fft.to_db(ap) if self.db else ap, g))
            y = min(max(y, g.top() + 12), g.bottom())
            p.setRenderHint(QPainter.Antialiasing, True)
            p.setPen(Qt.NoPen)
            p.setBrush(self.color)
            p.drawPolygon(QPolygonF([QPointF(x, y - 3), QPointF(x + 5, y - 11),
                                     QPointF(x - 5, y - 11)]))
            p.setRenderHint(QPainter.Antialiasing, False)

    def _paint_hover(self, p, g, rng):
        if self.hover is None or not g.contains(self.hover) or self._drag:
            return
        s = self.spec
        fm_ = self.x_to_f(self.hover.x(), g, rng)
        f = s["f"]
        i = int(np.clip(np.searchsorted(f, fm_), 1, len(f) - 1))
        if abs(f[i - 1] - fm_) < abs(f[i] - fm_):
            i -= 1
        x = float(self.f_to_x(f[i], g, rng)) if f[i] > 0 or not self.log_f else self.hover.x()
        p.setPen(QPen(QColor(220, 225, 232, 120), 1, Qt.DashLine))
        p.drawLine(QPointF(x, g.top()), QPointF(x, g.bottom()))
        a = float(s["amp"][i])
        v = float(self.values()[i])
        y = float(self.v_to_y(v, g))
        if g.top() <= y <= g.bottom():
            p.setRenderHint(QPainter.Antialiasing, True)
            p.setPen(QPen(self.color, 1))
            p.setBrush(Qt.NoBrush)
            p.drawEllipse(QPointF(x, y), 3.5, 3.5)
            p.setRenderHint(QPainter.Antialiasing, False)
        lines = [(QColor("#e2e5e9"), si(float(f[i]), "Hz", 6)),
                 (self.color, self.value_text(a))]
        p.setFont(self.font_mono)
        fm = QFontMetrics(self.font_mono)
        w = max(fm.width(t) for _, t in lines) + 14
        h = len(lines) * (fm.height() + 1) + 8
        bx = x + 12 if x + 12 + w < g.right() else x - 12 - w
        by = min(max(g.top() + 4, self.hover.y() - h / 2), g.bottom() - h - 4)
        p.setPen(QPen(QColor("#3b424d")))
        p.setBrush(QColor(20, 23, 28, 225))
        p.drawRoundedRect(QRectF(bx, by, w, h), 4, 4)
        for k, (col, text) in enumerate(lines):
            p.setPen(col)
            p.drawText(QRectF(bx + 7, by + 4 + k * (fm.height() + 1), w, fm.height()),
                       Qt.AlignLeft | Qt.AlignVCenter, text)

    # -- mouse --
    def _set_view(self, a, b):
        lo, hi = self.f_full()
        if self.log_f:
            la, lb, llo, lhi = (math.log10(v) for v in (a, b, lo, hi))
            w = min(lb - la, lhi - llo)
            la = min(max(la, llo), lhi - w)
            a, b = 10 ** la, 10 ** (la + w)
        else:
            w = min(b - a, hi - lo)
            a = min(max(a, lo), hi - w)
            b = a + w
        full = abs(a - lo) <= 1e-9 * (hi - lo + 1) and abs(b - hi) <= 1e-9 * (hi - lo + 1)
        self.f_view = None if full else (a, b)
        self.update()

    def wheelEvent(self, e):
        d = e.angleDelta().y()
        g = self.plot_rect()
        if not d or self.spec is None:
            return
        k = 0.8 if d > 0 else 1.25
        a, b = self.f_range()
        fm_ = self.x_to_f(min(max(e.pos().x(), g.left()), g.right()), g)
        if self.log_f:
            la, lb, lm = math.log10(a), math.log10(b), math.log10(fm_)
            self._set_view(10 ** (lm - (lm - la) * k), 10 ** (lm + (lb - lm) * k))
        else:
            span = (b - a) * k
            lo, hi = self.f_full()
            span = max(span, 4 * (self.spec["f"][1] if len(self.spec["f"]) > 1 else 1e-9))
            u = (fm_ - a) / (b - a)
            self._set_view(fm_ - u * span, fm_ - u * span + span)

    def mousePressEvent(self, e):
        if e.button() == Qt.LeftButton and self.plot_rect().contains(QPointF(e.pos())):
            self._drag = (e.pos().x(), self.f_range())
            self.setCursor(Qt.ClosedHandCursor)

    def mouseMoveEvent(self, e):
        self.hover = QPointF(e.pos())
        if self._drag:
            x0, rng = self._drag
            g = self.plot_rect()
            a = self.x_to_f(g.left() - (e.pos().x() - x0), g, rng)
            b = self.x_to_f(g.right() - (e.pos().x() - x0), g, rng)
            self._set_view(a, b)
        else:
            self.setCursor(Qt.CrossCursor if self.plot_rect().contains(self.hover)
                           else Qt.ArrowCursor)
        self.update()

    def mouseReleaseEvent(self, e):
        self._drag = None
        self.setCursor(Qt.CrossCursor)
        self.update()

    def mouseDoubleClickEvent(self, e):
        self.f_view = None
        self.update()

    def leaveEvent(self, _):
        self.hover = None
        self.update()


class SpectrumPane(QWidget):
    """Spectrum below the screen: settings in a head row, the plot below."""
    changed = pyqtSignal()

    def __init__(self):
        super().__init__()
        lay = QVBoxLayout(self)
        lay.setContentsMargins(0, 0, 0, 0)
        lay.setSpacing(0)
        head = QWidget()
        head.setObjectName("specHead")
        head.setStyleSheet("QWidget#specHead{background:#202329;border-top:1px solid #3b424d;}"
                           "QLabel,QCheckBox{background:transparent;}")
        h = QHBoxLayout(head)
        h.setContentsMargins(8, 4, 8, 4)
        h.setSpacing(6)
        title = QLabel("Spectrum")
        title.setStyleSheet("font-weight:bold;")
        self.cb_source = QComboBox()
        self.cb_source.setToolTip("Channel whose spectrum is shown")
        self.cb_window = QComboBox()
        for key, label in fft.WINDOWS:
            self.cb_window.addItem(label, key)
        self.cb_window.setToolTip(
            "Window applied before the FFT:\n"
            "Rectangular: sharpest lines, but only for whole periods.\n"
            "Hann, Hamming: a good general choice.\n"
            "Blackman-Harris: small lines next to big ones.\n"
            "Flat top: exact amplitudes, wide lines.")
        self.cb_scale = QComboBox()
        self.cb_scale.addItem("dB", True)
        self.cb_scale.addItem("Linear", False)
        self.cb_scale.setToolTip("dB: 20 log10 of the amplitude (0 dB = 1 unit, e.g. dBV); "
                                 "Linear: the amplitude in the units of the channel")
        self.chk_logf = QCheckBox("Log f")
        self.chk_logf.setToolTip("Logarithmic frequency axis")
        self.chk_mean = QCheckBox("Remove mean")
        self.chk_mean.setToolTip("Subtract the mean value before the FFT (no DC line)")
        self.lbl_info = QLabel()
        self.lbl_info.setStyleSheet("color:#8a929d;")
        self.lbl_info.setToolTip("Spectrum of the screen, or of T1 … T2 while the time cursors "
                                 "are on. Δf: line spacing. A long range is the average of "
                                 "evenly spread parts; time stamped samples are resampled "
                                 "at their mean rate.")
        h.addWidget(title)
        h.addSpacing(10)
        for text, w in (("Source", self.cb_source), ("Window", self.cb_window),
                        ("Scale", self.cb_scale)):
            lab = QLabel(text)
            lab.setStyleSheet("color:#aab2bd;")
            h.addWidget(lab)
            h.addWidget(w)
            h.addSpacing(8)
        h.addWidget(self.chk_logf)
        h.addSpacing(8)
        h.addWidget(self.chk_mean)
        h.addSpacing(16)
        h.addWidget(self.lbl_info, 1)
        for cb in (self.cb_source, self.cb_window, self.cb_scale):
            set_widths(0, cb)
        lay.addWidget(head)
        self.view = SpectrumView()
        lay.addWidget(self.view, 1)
        self._items = None
        for cb in (self.cb_source, self.cb_window, self.cb_scale):
            cb.activated.connect(lambda *_: self.changed.emit())
        for chk in (self.chk_logf, self.chk_mean):
            chk.toggled.connect(lambda *_: self.changed.emit())

    def show_state(self, fs: FftSettings, items, source):
        ws = (self.cb_source, self.cb_window, self.cb_scale, self.chk_logf, self.chk_mean)
        for w in ws:
            w.blockSignals(True)
        if items != self._items:
            self._items = items
            self.cb_source.clear()
            for ch, label in items:
                self.cb_source.addItem(label, ch)
            set_widths(0, self.cb_source)
        for cb, data in ((self.cb_source, source), (self.cb_window, fs.window),
                         (self.cb_scale, fs.db)):
            i = cb.findData(data)
            if i >= 0 and i != cb.currentIndex() and not cb.view().isVisible():
                cb.setCurrentIndex(i)
        self.chk_logf.setChecked(fs.log_f)
        self.chk_mean.setChecked(fs.remove_mean)
        for w in ws:
            w.blockSignals(False)
        self.view.set_scale(fs.db, fs.log_f)

    def settings(self, old: FftSettings):
        src = self.cb_source.currentData()
        return replace(old, source=old.source if src is None else src,
                       window=self.cb_window.currentData(), db=bool(self.cb_scale.currentData()),
                       log_f=self.chk_logf.isChecked(), remove_mean=self.chk_mean.isChecked())


class XYView(QWidget):
    """One channel against another (the XY pane right of the screen). Wheel: zoom (Shift:
    only X, Ctrl: only Y), drag: move, double-click: fit to the data."""
    LEFT, RIGHT, TOP, BOTTOM = 62, 14, 10, 22
    hoverTime = pyqtSignal(object)          # time of the point under the mouse, or None

    def __init__(self):
        super().__init__()
        self.setMouseTracking(True)
        self.setMinimumSize(240, 150)
        self.segs = []              # [(times, x, y)] from simplelog_xy.pairs
        self.names = ("", "")
        self.units = ("", "")
        self.colors = (QColor(ALL_COLORS[0]), QColor(ALL_COLORS[1]))
        self.draw = "auto"
        self.view = None            # zoomed (x0, x1, y0, y1), None: fitted to the data
        self._auto = None           # fitted ranges, kept while the data stay inside
        self.message = "No data"
        self.hover = None
        self.point = None           # (t, x, y) of the point under the mouse
        self._drag = None
        self.font_small = QFont("Segoe UI", 8)
        self.font_mono = QFont("Consolas", 9)
        self.font_badge = QFont("Segoe UI", 9, QFont.Bold)

    def plot_rect(self):
        r = self.rect()
        return QRectF(self.LEFT, self.TOP, r.width() - self.LEFT - self.RIGHT,
                      r.height() - self.TOP - self.BOTTOM)

    def n_points(self):
        return sum(len(s[0]) for s in self.segs)

    def mode(self):
        """lines or dots (Auto: lines for few points)."""
        if self.draw != "auto":
            return self.draw
        return "lines" if self.n_points() <= xy.LINES_MAX else "dots"

    def set_data(self, segs, names, units, colors, draw):
        if (names, units) != (self.names, self.units):
            self._auto = self.view = None       # other channels: fit them anew
        self.segs, self.names, self.units, self.draw = segs, names, units, draw
        self.colors = tuple(QColor(c) for c in colors)
        self._rescale()
        if self.hover is not None and self._drag is None:
            self._find_point()
        self.update()

    def _rescale(self):
        """Ranges to the data, on 1-2-5 steps; an axis stays while the data stay inside it and
        fill more than a third of it, so the picture does not jump while running."""
        b = xy.bounds(self.segs)
        if b is None:
            return

        def fit(lo, hi):
            span = hi - lo
            if not span > abs(hi) * 1e-9:
                span = abs(hi) * 0.2 or 1.0
                lo, hi = lo - span / 2, hi + span / 2
            else:
                lo, hi = lo - 0.05 * span, hi + 0.05 * span
            step = nice_step(hi - lo, 4)
            return math.floor(lo / step) * step, math.ceil(hi / step) * step

        new = fit(b[0], b[1]) + fit(b[2], b[3])
        old = self._auto
        if old is None:
            self._auto = new
            return
        out = []
        for k in (0, 2):
            o0, o1, n0, n1 = old[k], old[k + 1], new[k], new[k + 1]
            keep = o0 <= n0 and n1 <= o1 and (o1 - o0) < 3 * (n1 - n0)
            out += [o0, o1] if keep else [n0, n1]
        self._auto = tuple(out)

    def ranges(self):
        return self.view or self._auto or (-1.0, 1.0, -1.0, 1.0)

    def to_px(self, x, y, g, r):
        px = g.left() + (np.asarray(x, np.float64) - r[0]) / (r[1] - r[0]) * g.width()
        py = g.bottom() - (np.asarray(y, np.float64) - r[2]) / (r[3] - r[2]) * g.height()
        return px, py

    def from_px(self, px, py, g, r):
        return (r[0] + (px - g.left()) / g.width() * (r[1] - r[0]),
                r[2] + (g.bottom() - py) / g.height() * (r[3] - r[2]))

    # -- painting --
    def paintEvent(self, _):
        p = QPainter(self)
        p.fillRect(self.rect(), QColor("#08090b"))
        g = self.plot_rect()
        p.setPen(QPen(QColor("#14171c")))
        p.setBrush(QColor("#0b0d10"))
        p.drawRect(g)
        r = self.ranges()
        self._paint_axes(p, g, r)
        if not self.n_points():
            p.setPen(QColor("#5d6673"))
            p.setFont(QFont("Segoe UI", 11))
            p.drawText(g, Qt.AlignCenter, self.message)
        else:
            self._paint_points(p, g, r)
            self._paint_names(p, g)
            self._paint_hover(p, g, r)
        p.setPen(QPen(QColor("#4a5360"), 1))
        p.setBrush(Qt.NoBrush)
        p.drawRect(g)
        p.end()

    @staticmethod
    def _ticks(lo, hi, n):
        step = nice_step(hi - lo, n)
        v = math.ceil(lo / step) * step
        out = []
        while v <= hi + 1e-9 * step:
            out.append((0.0 if abs(v) < 1e-9 * step else v, step))
            v += step
        return out

    def _paint_axes(self, p, g, r):
        grid = QPen(QColor("#262c35"), 1, Qt.DotLine)
        zero = QPen(QColor("#3a424e"), 1)
        p.setFont(self.font_small)
        fm = QFontMetrics(self.font_small)
        last = -1e9
        for v, step in self._ticks(r[0], r[1], max(2, int(g.width() / 90))):
            x = g.left() + (v - r[0]) / (r[1] - r[0]) * g.width()
            p.setPen(zero if v == 0 else grid)
            p.drawLine(QPointF(x, g.top()), QPointF(x, g.bottom()))
            text = si(v, self.units[0], 3)
            w = fm.width(text)
            if x - w / 2 > last + 6 and x + w / 2 < self.width():
                p.setPen(QColor("#8a929d"))
                p.drawText(QRectF(x - w / 2 - 2, g.bottom() + 3, w + 4, 14), Qt.AlignCenter,
                           text)
                last = x + w / 2
        for v, step in self._ticks(r[2], r[3], max(2, int(g.height() / 30))):
            y = g.bottom() - (v - r[2]) / (r[3] - r[2]) * g.height()
            p.setPen(zero if v == 0 else grid)
            p.drawLine(QPointF(g.left(), y), QPointF(g.right(), y))
            p.setPen(QColor("#8a929d"))
            p.drawText(QRectF(0, y - 8, g.left() - 5, 16), Qt.AlignRight | Qt.AlignVCenter,
                       si(v, self.units[1], 3))

    def _paint_points(self, p, g, r):
        col = self.colors[1]
        n = self.n_points()
        lim = 1e5
        p.save()
        p.setClipRect(g.adjusted(1, 1, -1, -1))
        if self.mode() == "dots":
            # points per pixel; the more, the brighter (logarithmic)
            W, H = max(1, int(g.width())), max(1, int(g.height()))
            xs = np.concatenate([s[1] for s in self.segs])
            ys = np.concatenate([s[2] for s in self.segs])
            c = xy.density(xs, ys, (r[0], r[1]), (r[2], r[3]), W, H)
            top = int(c.max())
            if top > 0:
                a = (150 + 105 * np.log1p(c) / math.log1p(top)).astype(np.uint32)
                argb = np.where(c > 0, (a << 24) | (col.red() << 16) | (col.green() << 8)
                                | col.blue(), 0).astype(np.uint32)
                img = QImage(argb.tobytes(), W, H, W * 4, QImage.Format_ARGB32).copy()
                p.drawImage(QPointF(g.left(), g.top()), img)
        else:
            # the older samples paler, the newest one marked
            p.setRenderHint(QPainter.Antialiasing, n <= 5000)
            done = 0
            for t, x, y in self.segs:
                px, py = self.to_px(x, y, g, r)
                px, py = np.clip(px, -lim, lim), np.clip(py, -lim, lim)
                ok = np.isfinite(px) & np.isfinite(py)
                m = len(px)
                cuts = np.linspace(0, m, 7).astype(np.int64) if m > 60 else np.array([0, m])
                for a, b in zip(cuts[:-1], cuts[1:]):
                    e = min(m, b + 1)                   # overlap: the pieces join
                    alpha = 255 if n <= 60 else int(70 + 185 * (done + b) / n)
                    p.setPen(QPen(QColor(col.red(), col.green(), col.blue(), alpha), 1.0))
                    for ra, rb in _runs(ok[a:e]):
                        if rb - ra >= 2:
                            p.drawPolyline(fast_polygon(px[a + ra:a + rb], py[a + ra:a + rb]))
                done += m
            px, py = self.to_px(self.segs[-1][1], self.segs[-1][2], g, r)
            good = np.flatnonzero(np.isfinite(px) & np.isfinite(py))
            if len(good):
                p.setRenderHint(QPainter.Antialiasing, True)
                p.setPen(Qt.NoPen)
                p.setBrush(col)
                p.drawEllipse(QPointF(float(px[good[-1]]), float(py[good[-1]])), 3, 3)
        p.restore()

    def _paint_names(self, p, g):
        p.setFont(self.font_badge)
        fm = QFontMetrics(self.font_badge)
        tx, ty = f"X  {self.names[0]}", f"Y  {self.names[1]}"
        r = QRectF(g.left() + 8, g.top() + 6, fm.width(tx) + fm.width(ty) + 36, 20)
        p.setPen(QPen(QColor("#3b424d")))
        p.setBrush(QColor(20, 23, 28, 225))
        p.drawRoundedRect(r, 3, 3)
        p.setPen(self.colors[0])
        p.drawText(r.adjusted(8, 0, 0, 0), Qt.AlignLeft | Qt.AlignVCenter, tx)
        p.setPen(self.colors[1])
        p.drawText(r.adjusted(fm.width(tx) + 26, 0, 0, 0), Qt.AlignLeft | Qt.AlignVCenter, ty)

    def _paint_hover(self, p, g, r):
        if self.hover is None or not g.contains(self.hover) or self._drag:
            return
        if self.point is not None:
            t, x, y = self.point
            px, py = self.to_px(x, y, g, r)
            p.setRenderHint(QPainter.Antialiasing, True)
            p.setPen(QPen(QColor("#e2e5e9"), 1))
            p.setBrush(Qt.NoBrush)
            p.drawEllipse(QPointF(float(px), float(py)), 4, 4)
            p.setRenderHint(QPainter.Antialiasing, False)
            head = (QColor("#e2e5e9"), si(t, "s", 6))
        else:
            x, y = self.from_px(self.hover.x(), self.hover.y(), g, r)
            head = None
            px = self.hover.x()
        w_name = max(len(self.names[0]), len(self.names[1]))
        dim = 1.0 if self.point is not None else 0.6
        lines = ([head] if head else []) + [
            (QColor(self.colors[0]).darker(int(100 / dim)),
             f"X {self.names[0]:<{w_name}}  {si(x, self.units[0], 5)}"),
            (QColor(self.colors[1]).darker(int(100 / dim)),
             f"Y {self.names[1]:<{w_name}}  {si(y, self.units[1], 5)}")]
        p.setFont(self.font_mono)
        fm = QFontMetrics(self.font_mono)
        w = max(fm.width(t) for _, t in lines) + 14
        h = len(lines) * (fm.height() + 1) + 8
        hx = float(px)
        bx = hx + 12 if hx + 12 + w < g.right() else max(2.0, hx - 12 - w)
        by = min(max(g.top() + 4, self.hover.y() - h / 2), g.bottom() - h - 4)
        p.setPen(QPen(QColor("#3b424d")))
        p.setBrush(QColor(20, 23, 28, 225))
        p.drawRoundedRect(QRectF(bx, by, w, h), 4, 4)
        for k, (c, text) in enumerate(lines):
            p.setPen(c)
            p.drawText(QRectF(bx + 7, by + 4 + k * (fm.height() + 1), w, fm.height()),
                       Qt.AlignLeft | Qt.AlignVCenter, text)

    def _find_point(self):
        """The point nearest to the mouse (within 15 px) and its time, for the read-out and
        the line on the screen."""
        old = self.point
        self.point = None
        g = self.plot_rect()
        if self.hover is not None and g.contains(self.hover) and self.n_points():
            r = self.ranges()
            best = None
            for t, x, y in self.segs:
                px, py = self.to_px(x, y, g, r)
                d = (px - self.hover.x()) ** 2 + (py - self.hover.y()) ** 2
                d = np.where(np.isfinite(d), d, np.inf)
                i = int(np.argmin(d))
                if d[i] <= 15 ** 2 and (best is None or d[i] < best[0]):
                    best = (d[i], (float(t[i]), float(x[i]), float(y[i])))
            if best is not None:
                self.point = best[1]
        t_new = self.point[0] if self.point else None
        if (old[0] if old else None) != t_new:
            self.hoverTime.emit(t_new)

    # -- mouse --
    def wheelEvent(self, e):
        d = e.angleDelta().y()
        if not d or not self.n_points():
            return
        g = self.plot_rect()
        r = self.ranges()
        k = 0.8 if d > 0 else 1.25
        mx, my = self.from_px(min(max(e.pos().x(), g.left()), g.right()),
                              min(max(e.pos().y(), g.top()), g.bottom()), g, r)
        kx = 1.0 if e.modifiers() & Qt.ControlModifier else k
        ky = 1.0 if e.modifiers() & Qt.ShiftModifier else k
        self.view = (mx - (mx - r[0]) * kx, mx + (r[1] - mx) * kx,
                     my - (my - r[2]) * ky, my + (r[3] - my) * ky)
        self._find_point()
        self.update()

    def mousePressEvent(self, e):
        if e.button() == Qt.LeftButton and self.plot_rect().contains(QPointF(e.pos())):
            self._drag = (QPointF(e.pos()), self.ranges())
            self.setCursor(Qt.ClosedHandCursor)

    def mouseMoveEvent(self, e):
        self.hover = QPointF(e.pos())
        g = self.plot_rect()
        if self._drag:
            p0, r = self._drag
            dx = (self.hover.x() - p0.x()) / g.width() * (r[1] - r[0])
            dy = (self.hover.y() - p0.y()) / g.height() * (r[3] - r[2])
            self.view = (r[0] - dx, r[1] - dx, r[2] + dy, r[3] + dy)
        else:
            self.setCursor(Qt.CrossCursor if g.contains(self.hover) else Qt.ArrowCursor)
            self._find_point()
        self.update()

    def mouseReleaseEvent(self, e):
        self._drag = None
        self.setCursor(Qt.CrossCursor)
        self.update()

    def mouseDoubleClickEvent(self, e):
        self.view = self._auto = None
        self._rescale()
        self._find_point()
        self.update()

    def leaveEvent(self, _):
        self.hover = None
        self._find_point()
        self.update()


class XYPane(QWidget):
    """XY right of the screen: the channels in a head (two rows, so it can be narrow), the
    plot below."""
    changed = pyqtSignal()

    def __init__(self):
        super().__init__()
        lay = QVBoxLayout(self)
        lay.setContentsMargins(0, 0, 0, 0)
        lay.setSpacing(0)
        head = QWidget()
        head.setObjectName("xyHead")
        head.setStyleSheet("QWidget#xyHead{background:#202329;border-left:1px solid #3b424d;}"
                           "QLabel{background:transparent;}")
        g = QGridLayout(head)
        g.setContentsMargins(8, 4, 8, 4)
        g.setHorizontalSpacing(6)
        g.setVerticalSpacing(4)
        title = QLabel("XY")
        title.setStyleSheet("font-weight:bold;")
        self.cb_x = QComboBox()
        self.cb_x.setToolTip("Channel on the horizontal axis")
        self.cb_y = QComboBox()
        self.cb_y.setToolTip("Channel on the vertical axis")
        self.cb_draw = QComboBox()
        for key, label in xy.DRAW_MODES:
            self.cb_draw.addItem(label, key)
        self.cb_draw.setToolTip(
            "Lines: the samples joined in time order, older ones paler, the newest marked.\n"
            "Dots: every sample a point, brighter where many fall on the same place.\n"
            f"Auto: lines up to {xy.LINES_MAX:,} samples, dots above.")
        self.lbl_info = QLabel()
        self.lbl_info.setStyleSheet("color:#8a929d;")
        self.lbl_info.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Preferred)
        self.lbl_info.setToolTip("XY of the screen, or of T1 … T2 while the time cursors are "
                                 "on. A long range is shown by evenly spread parts. With the "
                                 "math channel, its values are taken at the times of the "
                                 "other channel.")
        g.addWidget(title, 0, 0)
        for col, (text, w) in enumerate((("X", self.cb_x), ("Y", self.cb_y))):
            lab = QLabel(text)
            lab.setStyleSheet("color:#aab2bd;")
            g.addWidget(lab, 0, 1 + 2 * col)
            g.addWidget(w, 0, 2 + 2 * col)
        lab = QLabel("Draw")
        lab.setStyleSheet("color:#aab2bd;")
        g.addWidget(lab, 1, 0)
        g.addWidget(self.cb_draw, 1, 1, 1, 2)
        g.addWidget(self.lbl_info, 1, 3, 1, 3)
        g.setColumnStretch(5, 1)
        set_widths(0, self.cb_draw)
        lay.addWidget(head)
        self.view = XYView()
        lay.addWidget(self.view, 1)
        self._items = None
        for cb in (self.cb_x, self.cb_y, self.cb_draw):
            cb.activated.connect(lambda *_: self.changed.emit())

    def show_state(self, s: XySettings, items, x, y):
        ws = (self.cb_x, self.cb_y, self.cb_draw)
        for w in ws:
            w.blockSignals(True)
        if items != self._items:
            self._items = items
            for cb in (self.cb_x, self.cb_y):
                cb.clear()
                for ch, label in items:
                    cb.addItem(label, ch)
            set_widths(field_width(self.cb_x, "CH2  Motor"), self.cb_x, self.cb_y)
            for cb in (self.cb_x, self.cb_y):
                cb.setFixedWidth(min(cb.width(), field_width(cb, "CH2  Motor curr")))
        for cb, data in ((self.cb_x, x), (self.cb_y, y), (self.cb_draw, s.draw)):
            i = cb.findData(data)
            if i >= 0 and i != cb.currentIndex() and not cb.view().isVisible():
                cb.setCurrentIndex(i)
        for w in ws:
            w.blockSignals(False)

    def settings(self, old: XySettings):
        x, y = self.cb_x.currentData(), self.cb_y.currentData()
        return replace(old, x=old.x if x is None else x, y=old.y if y is None else y,
                       draw=self.cb_draw.currentData())


class ReferencePanel(QFrame):
    """Reference traces (Channels dock): Freeze, Load, Delete, the list (check: shown), the
    shift of the selected one and whether it stays fixed on the screen."""
    freezeRequested = pyqtSignal()
    loadRequested = pyqtSignal()
    deleteRequested = pyqtSignal(int)
    shownChanged = pyqtSignal(int, bool)
    selected = pyqtSignal(int)
    edited = pyqtSignal()

    def __init__(self):
        super().__init__()
        self.setObjectName("refs")
        self.setStyleSheet(_box_style("refs", REF_COLOR))
        g = QGridLayout(self)
        g.setContentsMargins(8, 5, 6, 6)
        g.setVerticalSpacing(4)
        title = QLabel("References")
        title.setStyleSheet("font-weight:bold;")
        self.btn_freeze = QPushButton("Freeze")
        self.btn_freeze.setToolTip("Copy the shown channels of the screen (or of T1 … T2) as a "
                                   "reference trace, drawn pale behind the live ones")
        self.btn_load = QPushButton("Load")
        self.btn_load.setToolTip("Load a recording (.slog) as a reference trace")
        self.btn_delete = QPushButton("Delete")
        self.btn_delete.setToolTip("Delete the selected reference (Del)")
        self.list = QListWidget()
        self.list.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        self.list.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Fixed)
        self.list.setToolTip("Tick: shown. Select one to set its shift. Del: delete.")
        self.list.setStyleSheet("QListWidget{font-size:8pt;background:#1b1e23;"
                                "border:1px solid #3b424d;}")
        self.sp_shift = EngSpin(-1e9, 1e9, 0.0)
        self.sp_shift.setToolTip("Moves the selected reference in time (+: later)")
        self.lbl_s = QLabel("s")
        self.lbl_s.setStyleSheet("color:#aab2bd;")
        self.chk_screen = QCheckBox("Fixed on the screen")
        self.chk_screen.setToolTip(
            "On: the reference stays at its place on the screen while the time axis moves; "
            "its time counts from the trigger point (Position in Scope trigger), so it lines "
            "up with triggered sweeps.\nOff: it stays at its time on the time axis.")
        g.addWidget(title, 0, 0, 1, 3)
        row = QHBoxLayout()
        row.setSpacing(6)
        for b in (self.btn_freeze, self.btn_load, self.btn_delete):
            b.setFixedWidth(b.sizeHint().width())
            row.addWidget(b)
        row.addStretch(1)
        g.addLayout(row, 1, 0, 1, 4)
        g.addWidget(self.list, 2, 0, 1, 4)
        lab = QLabel("Shift")
        lab.setStyleSheet("color:#aab2bd;")
        g.addWidget(lab, 3, 0)
        g.addWidget(self.sp_shift, 3, 1)
        g.addWidget(self.lbl_s, 3, 2)
        g.addWidget(self.chk_screen, 4, 0, 1, 4)
        g.setColumnStretch(3, 1)
        set_widths(field_width(self.sp_shift, "-10.00 div"), self.sp_shift)
        self.grid = g
        self._rows = None
        self.btn_freeze.clicked.connect(self.freezeRequested.emit)
        self.btn_load.clicked.connect(self.loadRequested.emit)
        self.btn_delete.clicked.connect(self._delete)
        self.list.itemChanged.connect(
            lambda it: self.shownChanged.emit(it.data(Qt.UserRole),
                                              it.checkState() == Qt.Checked))
        self.list.currentRowChanged.connect(
            lambda i: self.selected.emit(self.list.item(i).data(Qt.UserRole)) if i >= 0 else None)
        self.sp_shift.valueChanged.connect(lambda *_: self.edited.emit())
        self.chk_screen.toggled.connect(lambda *_: self.edited.emit())
        self.list.installEventFilter(self)

    def _delete(self):
        it = self.list.currentItem()
        if it is not None:
            self.deleteRequested.emit(it.data(Qt.UserRole))

    def eventFilter(self, obj, e):
        if obj is self.list and e.type() == QEvent.KeyPress and e.key() == Qt.Key_Delete:
            self._delete()
            return True
        return False

    def show_refs(self, rows, sel, shift, screen, can_freeze):
        """rows: [(index, text, tooltip, shown)]; sel: selected index or None."""
        ws = (self.list, self.sp_shift, self.chk_screen)
        for w in ws:
            w.blockSignals(True)
        if rows != self._rows:
            self._rows = rows
            self.list.clear()
            for i, text, tip, shown in rows:
                it = QListWidgetItem(text)
                it.setData(Qt.UserRole, i)
                it.setToolTip(tip)
                it.setFlags(it.flags() | Qt.ItemIsUserCheckable)
                it.setCheckState(Qt.Checked if shown else Qt.Unchecked)
                self.list.addItem(it)
            h = self.list.sizeHintForRow(0) if rows else 16
            self.list.setFixedHeight(len(rows) * h + 4 if rows else 0)
        self.list.setVisible(bool(rows))
        self.list.setCurrentRow(-1 if sel is None else sel)
        if not self.sp_shift.hasFocus() and self.sp_shift.value() != shift:
            self.sp_shift.setValue(shift)
        self.chk_screen.setChecked(screen)
        for w in ws:
            w.blockSignals(False)
        for w in (self.sp_shift, self.chk_screen, self.btn_delete):
            w.setEnabled(sel is not None)
        self.btn_freeze.setEnabled(can_freeze)
        self.btn_load.setEnabled(can_freeze)

    def edits(self):
        return self.sp_shift.value(), self.chk_screen.isChecked()


class DisplayPanel(QWidget):
    """Right dock: per channel show / scale / position / value."""

    def __init__(self):
        super().__init__()
        lay = QVBoxLayout(self)
        lay.setContentsMargins(6, 4, 6, 6)
        lay.setSpacing(6)
        self.boxes = [ChannelViewBox(i) for i in range(NVIEWS)]
        for b in self.boxes:
            lay.addWidget(b)
        self.measure = MeasurePanel()
        lay.addWidget(self.measure)
        self.trigger = TriggerPanel()
        lay.addWidget(self.trigger)
        self.limits = LimitPanel()
        lay.addWidget(self.limits)
        self.markers = MarkerPanel()
        lay.addWidget(self.markers)
        self.refs = ReferencePanel()
        lay.addWidget(self.refs)
        lay.addStretch(1)
        grids = [b.grid for b in self.boxes] + [self.measure.grid, self.trigger.grid,
                                                self.limits.grid, self.markers.grid,
                                                self.refs.grid]
        align_grid_columns(grids, label_cols=(0, 2), field_cols=(1,))
        # the value read-out in the head row: room for "-12.345 mV"
        for b in self.boxes:
            b.lbl_value.setMinimumWidth(b.lbl_value.fontMetrics().horizontalAdvance("-12.345 mV/"))


# ── settings dialog ──────────────────────────────────────────────────────────
class SettingsDialog(QDialog):
    def __init__(self, parent, settings):
        super().__init__(parent)
        self.setWindowTitle("Settings")
        self.setMinimumWidth(560)
        lay = QVBoxLayout(self)
        f = QFormLayout()
        self.ed_rec = QLineEdit(settings.get("recording_dir", ""))
        b1 = self._browse_button("Choose the recording folder")
        b1.clicked.connect(lambda: self._pick(self.ed_rec))
        row = QHBoxLayout(); row.addWidget(self.ed_rec, 1); row.addWidget(b1)
        f.addRow("Recording folder", row)
        self.ed_buf = QLineEdit(settings.get("buffer_dir", ""))
        self.ed_buf.setPlaceholderText(f"System temp folder")
        b2 = self._browse_button("Choose the buffer folder")
        b2.clicked.connect(lambda: self._pick(self.ed_buf))
        row = QHBoxLayout(); row.addWidget(self.ed_buf, 1); row.addWidget(b2)
        f.addRow("Buffer folder", row)
        self.ed_shot = QLineEdit(settings.get("screenshot_dir", ""))
        self.ed_shot.setPlaceholderText("Same as the recording folder")
        b3 = self._browse_button("Choose the screenshot folder")
        b3.clicked.connect(lambda: self._pick(self.ed_shot))
        row = QHBoxLayout(); row.addWidget(self.ed_shot, 1); row.addWidget(b3)
        f.addRow("Screenshot folder", row)
        self.chk_auto = QCheckBox("Auto scale the channels when a new acquisition starts")
        self.chk_auto.setChecked(settings.get("auto_scale_start", True))
        f.addRow("", self.chk_auto)
        lay.addLayout(f)
        bb = QDialogButtonBox(QDialogButtonBox.Ok | QDialogButtonBox.Cancel)
        bb.accepted.connect(self.accept)
        bb.rejected.connect(self.reject)
        lay.addWidget(bb)

    @staticmethod
    def _browse_button(tip):
        """Folder icon button, like the refresh buttons in the panel."""
        b = QToolButton()
        b.setIcon(icon("open"))
        b.setToolTip(tip)
        return b

    def _pick(self, edit):
        d = QFileDialog.getExistingDirectory(self, "Choose folder", edit.text() or APP_DIR)
        if d:
            edit.setText(d)


class ExportDialog(QDialog):
    """All data, the visible range, or T1 … T2 (n_cur: only while the time cursors are on;
    then it is chosen first)."""

    def __init__(self, parent, title, n_all, n_vis, bytes_per_sample, n_cur=None,
                 cur_text=""):
        super().__init__(parent)
        self.setWindowTitle(title)
        lay = QVBoxLayout(self)

        def size(n):
            return f"{n:,} samples, ≈ {si(n * bytes_per_sample, 'B', 3)}"
        self.rb_all = QRadioButton(f"All data ({size(n_all)})")
        self.rb_vis = QRadioButton(f"Visible range ({size(n_vis)})")
        self.rb_cur = QRadioButton(f"T1 – T2{' ' + cur_text if cur_text else ''} "
                                   f"({size(n_cur or 0)})")
        self.rb_all.setChecked(True)
        self.rb_vis.setEnabled(n_vis > 0)
        lay.addWidget(self.rb_all)
        lay.addWidget(self.rb_vis)
        lay.addWidget(self.rb_cur)
        self.rb_cur.setVisible(n_cur is not None)
        self.rb_cur.setEnabled(bool(n_cur))
        if n_cur:
            self.rb_cur.setChecked(True)
        bb = QDialogButtonBox(QDialogButtonBox.Ok | QDialogButtonBox.Cancel)
        bb.accepted.connect(self.accept)
        bb.rejected.connect(self.reject)
        lay.addWidget(bb)


# ── main window ──────────────────────────────────────────────────────────────
class MainWindow(QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowIcon(icon("app"))
        self.settings = self._load_settings()
        self.cfg = SignalConfig.from_dict(self.settings.get("config", {}))
        # settings from the time of 4 channels have the math channel at number 4
        mi = int(self.settings.get("math_index", OLD_MATH))
        self.views = remap_views([ChannelView(**v) for v in self.settings.get("views", [])],
                                 mi, ChannelView)
        self.cursors = Cursors()
        self.trig = TriggerSettings.from_dict(self.settings.get("trigger"))
        self.trig.source = remap_channel(self.trig.source, mi)
        self.trig_state = ""            # wait | trig | auto | done (badge on the screen)
        self._trig_level_time = 0.0     # when the level was last changed
        self._tr = {}
        self.measure_keys = [k for k in self.settings.get("measure", DEFAULT_QUANTITIES)
                             if k in QUANTITY_LABELS]
        self._stats_key, self._stats_time = None, 0.0
        self._stats_results = {}         # {channel: {quantity: value}} last measured
        lim = self.settings.get("limits", {})
        self.limits = remap_views([ChannelLimits.from_dict(d) for d in lim.get("channels", [])],
                                  mi, ChannelLimits)
        self.limit_action = lim.get("action", "mark")
        if self.limit_action not in dict(LIMIT_ACTIONS):
            self.limit_action = "mark"
        self.limit_edit = remap_channel(int(lim.get("edit", 0)), mi)  # shown in the Limits box
        self.alarms = []                # [(time, channel, "upper" | "lower", value)] by time
        self.alarm_total = 0            # alarms since the last Clear (more than kept)
        self.alarm_sel = None           # index of the alarm shown with Previous / Next
        self._alarm_t = None            # their times as an array (cache)
        self._al = {"ptr": {}, "state": {}}
        self.markers = []               # [[time, number, note]] by time
        self._marker_n = 0              # number of the last marker set
        self.fft_set = FftSettings.from_dict(self.settings.get("fft"))
        self.fft_set.source = remap_channel(self.fft_set.source, mi)
        self._spec_key, self._spec_time = None, 0.0
        self.xy_set = XySettings.from_dict(self.settings.get("xy"))
        self.xy_set.x = remap_channel(self.xy_set.x, mi)
        self.xy_set.y = remap_channel(self.xy_set.y, mi)
        self._xy_key, self._xy_time = None, 0.0
        self.xy_hover_t = None          # time of the point under the mouse in the XY view
        self.refs = []                  # [Reference], kept until deleted (also over Clear)
        self._ref_n = 0                 # number of the last reference made
        self.ref_sel = None             # index of the reference selected in the box
        self.warnings = []              # texts of the overload / disk warnings
        self._disk_checked = 0.0
        self._disk_lines = []
        self.store = SampleStore(1, self.settings.get("buffer_dir") or None)
        self.math = simplelog_math.MathEngine(self.settings.get("buffer_dir") or None)
        self._math_auto = False
        self.store.reset(len(self.cfg.enabled_channels()), self.cfg.sample_rate,
                         self.cfg.enabled_channels(), store_dtypes(self.cfg),
                         timed=self.cfg.timed)
        self.acq = None
        self.recorder = None
        self.running = False
        self.config_path = self.settings.get("config_path", "")
        self.data_path = ""
        self.data_saved = True
        self._auto_pending = False
        self._rate_hist = (time.perf_counter(), 0)
        self._rate = 0.0
        self._hover_idx = None

        self.scope = ScopeView(self)
        self.spectrum = SpectrumPane()
        self.xy = XYPane()
        self.split_top = QSplitter(Qt.Horizontal)    # the screen and the XY view right of it
        self.split_top.addWidget(self.scope)
        self.split_top.addWidget(self.xy)
        self.split_top.setStretchFactor(0, 3)
        self.split_top.setStretchFactor(1, 1)
        self.split = QSplitter(Qt.Vertical)          # … and the spectrum below
        self.split.addWidget(self.split_top)
        self.split.addWidget(self.spectrum)
        self.split.setStretchFactor(0, 3)
        self.split.setStretchFactor(1, 2)
        for sp in (self.split, self.split_top):
            sp.setChildrenCollapsible(False)
            sp.setHandleWidth(5)
            sp.setStyleSheet("QSplitter::handle{background:#202329;}")
        self.spectrum.setVisible(self.fft_set.shown)
        self.xy.setVisible(self.xy_set.shown)
        self._xy_sized = False
        self.setCentralWidget(self.split)
        if "tdiv" in self.settings:
            i = int(np.searchsorted(TDIV_STEPS, float(self.settings["tdiv"]) * 0.9999))
        elif "tdiv_i" in self.settings:             # older settings: the list started at 10 µs
            i = int(self.settings["tdiv_i"]) + TDIV_STEPS.index(1e-5)
        else:
            i = self.scope.tdiv_i
        self.scope.tdiv_i = min(len(TDIV_STEPS) - 1, max(0, i))
        self._build_docks()
        self._build_actions()
        self._build_menus()
        self._build_toolbar()
        self._build_status()

        self.panel.math_editor.set_math(self.cfg.math)
        self.panel.math_editor.changed.connect(self._math_changed)
        self.display.measure.toggled.connect(self.set_cursors)
        self.display.measure.sourceChosen.connect(self.set_cursor_source)
        self.display.measure.placeRequested.connect(self.place_cursors)
        self.stats.changed.connect(self._stats_changed)
        self.display.trigger.changed.connect(self._trigger_changed)
        self.display.trigger.singleRequested.connect(self.arm_single)
        lp = self.display.limits
        lp.changed.connect(self._limits_changed)
        lp.channelChosen.connect(self._limit_channel_chosen)
        lp.clearRequested.connect(self.clear_alarms)
        lp.jumpRequested.connect(self.jump_alarm)
        mp = self.display.markers
        mp.addRequested.connect(lambda: self.add_marker())
        mp.chosen.connect(self.show_marker)
        mp.editRequested.connect(self.edit_marker)
        mp.deleteRequested.connect(self.delete_marker)
        self.spectrum.changed.connect(self._fft_changed)
        self.xy.changed.connect(self._xy_changed)
        self.xy.view.hoverTime.connect(self._xy_hover)
        rp = self.display.refs
        rp.freezeRequested.connect(lambda: self.freeze_reference())
        rp.loadRequested.connect(lambda: self.load_reference())
        rp.deleteRequested.connect(self.delete_reference)
        rp.shownChanged.connect(self._ref_shown)
        rp.selected.connect(self._ref_selected)
        rp.edited.connect(self._ref_edited)
        self.panel.buffer_dir = self.settings.get("buffer_dir", "")
        self.panel.set_config(self.cfg)
        self.panel.changed.connect(self._config_changed)
        self.panel.triggerRequested.connect(self.send_trigger)
        for i, b in enumerate(self.display.boxes):
            b.set_view(self.views[i])
            b.changed.connect(lambda i=i: self._view_changed(i))
            b.autoRequested.connect(self.auto_scale)
        self._config_changed()
        self.scope.viewChanged.connect(self._scope_view_changed)
        self.scope.hoverChanged.connect(self._hover)
        self._trigger_reset()
        self.update_measure()

        self.timer = QTimer(self)
        self.timer.timeout.connect(self._tick)
        self.timer.start(33)
        self.slow_timer = QTimer(self)
        self.slow_timer.timeout.connect(self._slow_tick)
        self.slow_timer.start(250)

        geo = self.settings.get("geometry")
        if geo:
            self.restoreGeometry(QByteArray.fromHex(geo.encode()))
        else:
            self.resize(1500, 900)
        st = self.settings.get("state")
        if st:
            self.restoreState(QByteArray.fromHex(st.encode()))
        sp = self.settings.get("split")
        if sp:
            self.split.restoreState(QByteArray.fromHex(sp.encode()))
        sp = self.settings.get("split_xy")
        if sp:
            self.split_top.restoreState(QByteArray.fromHex(sp.encode()))
            self._xy_sized = True
        self.spectrum.setVisible(self.fft_set.shown)
        self.xy.setVisible(self.xy_set.shown)
        self._show_refs()
        for dock in self._dock_states:
            dock.show()
        folded = self.settings.get("docks_collapsed", {})
        for dock, state in self._dock_states.items():
            if folded.get(dock.objectName()) and not state["collapsed"]:
                state["toggle"]()
        self.insertToolBarBreak(self.tb_gap)    # a saved layout may not know the gap yet
        self.tb_gap.show()
        self._update_title()
        self._update_actions()

    # -- settings --
    def _load_settings(self):
        try:
            with open(SETTINGS_PATH, "r", encoding="utf-8") as f:
                return json.load(f)
        except (OSError, ValueError):
            return {}

    def _save_settings(self):
        s = self.settings
        s["config"] = self.cfg.to_dict()
        s["views"] = [asdict(v) for v in self.views]
        s["math_index"] = MATH
        s["trigger"] = asdict(self.trig)
        s["measure"] = list(self.measure_keys)
        s["limits"] = {"channels": [asdict(x) for x in self.limits],
                       "action": self.limit_action, "edit": self.limit_edit}
        s["fft"] = asdict(self.fft_set)
        s["xy"] = asdict(self.xy_set)
        s["split"] = bytes(self.split.saveState().toHex()).decode()
        if self._xy_sized:
            s["split_xy"] = bytes(self.split_top.saveState().toHex()).decode()
        s["geometry"] = bytes(self.saveGeometry().toHex()).decode()
        s["state"] = bytes(self.saveState().toHex()).decode()
        s["docks_collapsed"] = {d.objectName(): st["collapsed"]
                                for d, st in self._dock_states.items()}
        s["tdiv"] = TDIV_STEPS[self.scope.tdiv_i]
        s.pop("tdiv_i", None)
        s["config_path"] = self.config_path
        try:
            with open(SETTINGS_PATH, "w", encoding="utf-8") as f:
                json.dump(s, f, indent=1)
        except OSError:
            pass

    def recording_dir(self):
        d = self.settings.get("recording_dir") or os.path.join(
            os.path.expanduser("~"), "Documents", "SimpleLog")
        return d

    # -- UI construction --
    def _build_docks(self):
        self.panel = ConfigPanel()
        sa = QScrollArea()
        sa.setWidgetResizable(True)
        sa.setWidget(self.panel)
        sa.setFrameShape(QFrame.NoFrame)
        sa.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        d = QDockWidget("Signal configuration", self)
        d.setObjectName("dock_signal")
        d.setWidget(sa)
        d.setFeatures(QDockWidget.DockWidgetMovable | QDockWidget.DockWidgetFloatable)
        self.addDockWidget(Qt.LeftDockWidgetArea, d)
        self.dock_signal = d
        self.display = DisplayPanel()
        sa = QScrollArea()
        sa.setWidgetResizable(True)
        sa.setWidget(self.display)
        sa.setFrameShape(QFrame.NoFrame)
        sa.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        d = QDockWidget("Channels", self)
        d.setObjectName("dock_channels")
        d.setWidget(sa)
        d.setFeatures(QDockWidget.DockWidgetMovable | QDockWidget.DockWidgetFloatable)
        self.addDockWidget(Qt.RightDockWidgetArea, d)
        self.dock_channels = d
        self.stats = StatsPanel(self.measure_keys)
        d = QDockWidget("Measurements", self)
        d.setObjectName("dock_measure")
        d.setWidget(self.stats)
        d.setFeatures(QDockWidget.NoDockWidgetFeatures)
        self.addDockWidget(Qt.BottomDockWidgetArea, d)
        self.dock_measure = d
        self.setCorner(Qt.BottomLeftCorner, Qt.LeftDockWidgetArea)
        self.setCorner(Qt.BottomRightCorner, Qt.RightDockWidgetArea)
        self._dock_states = {}
        for d in (self.dock_signal, self.dock_channels):
            self._install_dock_title(d)
        self._install_dock_title(self.dock_measure, bottom=True)
        self.stats.resized.connect(self._dock_states[self.dock_measure]["fit"])

    def _install_dock_title(self, dock, bottom=False):
        """Title bar with a collapse arrow. A side dock keeps the width of its content (it
        cannot be dragged wider) and collapses to a narrow strip with the arrow; the bottom
        dock keeps the height of its content and collapses to its title bar."""
        content = dock.widget()
        bar = QWidget(dock)
        bar.setObjectName("dockTitleBar")
        bar.setStyleSheet(
            "QWidget#dockTitleBar { background: #292e36; border-bottom: 1px solid #3b424d; }"
            "QLabel { color: #e2e5e9; background: transparent; }"
            "QToolButton { padding: 0; margin: 0; border: 0; background: transparent; }"
            "QToolButton:hover { background: #363d47; }")
        lay = QHBoxLayout(bar)
        lay.setContentsMargins(6, 3, 4, 3)
        lay.setSpacing(4)
        title = QLabel(dock.windowTitle(), bar)
        title.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Preferred)
        lay.addWidget(title)
        btn = QToolButton(bar)
        btn.setFixedSize(18, 18)
        btn.setAutoRaise(True)
        btn.setArrowType(Qt.DownArrow)
        btn.setToolTip("Collapse panel")
        lay.addWidget(btn)
        dock.setTitleBarWidget(bar)
        frame = dock.style().pixelMetric(QStyle.PM_DockWidgetFrameWidth)
        state = {"collapsed": False,
                 "narrow": lay.contentsMargins().left() + btn.width()
                 + lay.contentsMargins().right() + 2 * frame}
        self._dock_states[dock] = state
        vbar = None if bottom else content.verticalScrollBar()

        def fit():
            """Side dock: as wide as the panel, with room for the scroll bar only while it is
            shown (when the window is too low for the panel). Bottom dock: as high as the
            panel."""
            if bottom:
                h = bar.sizeHint().height() + 2 * frame
                if not state["collapsed"]:
                    h += content.sizeHint().height()
                dock.setFixedHeight(h)
                return
            if state["collapsed"]:
                dock.setFixedWidth(state["narrow"])
                return
            width = content.widget().minimumSizeHint().width()
            if vbar.maximum() > 0:
                width += vbar.sizeHint().width()
            content.setMinimumWidth(width)
            dock.setFixedWidth(width + 2 * frame)

        def toggle():
            state["collapsed"] = not state["collapsed"]
            folded = state["collapsed"]
            content.setVisible(not folded)
            if not bottom:
                title.setVisible(not folded)
            fit()
            btn.setArrowType(Qt.RightArrow if folded else Qt.DownArrow)
            btn.setToolTip("Expand panel" if folded else "Collapse panel")
            if bottom and not folded:
                self._stats_key = None
                self._update_stats(force=True)
        btn.clicked.connect(toggle)
        if vbar is not None:
            vbar.rangeChanged.connect(lambda *_: fit())
        state["toggle"] = toggle
        state["fit"] = fit
        fit()

    def _act(self, text, slot, shortcut=None, tip=None, ic=None, checkable=False):
        a = QAction(text, self)
        if ic:
            a.setIcon(icon(ic))
        if shortcut:
            a.setShortcut(QKeySequence(shortcut))
        if tip:
            a.setStatusTip(tip)
            a.setToolTip(f"{tip} ({shortcut})" if shortcut else tip)
        a.setCheckable(checkable)
        if checkable:
            a.toggled.connect(slot)
        else:
            a.triggered.connect(lambda _=False: slot())
        return a

    def _build_actions(self):
        A = self._act
        self.a_start = A("Start", self.toggle_run, "Space", "Start / stop the acquisition", "start")
        self.a_record = A("Record", self.toggle_record, "R",
                          "Record to a .slog file in the recording folder (starts the "
                          "acquisition when stopped)", "record")
        self.a_clear = A("Clear", self.clear, "Ctrl+Del", "Delete all data in memory (time "
                         "starts at zero again)", "clear")
        self.a_trigger = A("Send trigger", self.send_trigger, "T",
                           "Send one trigger byte to the device (while running)")
        self.a_single = A("Single", self.arm_single, "S",
                          "Wait for one signal trigger, show it and stop", "start")
        self.a_fft = A("Spectrum", self.show_spectrum, "F",
                       "Show the spectrum (FFT) of one channel below the screen", "spectrum",
                       True)
        self.a_fft.setChecked(self.fft_set.shown)
        self.a_xy = A("XY", self.show_xy, "X",
                      "Show one channel against another (XY) right of the screen", "xy", True)
        self.a_xy.setChecked(self.xy_set.shown)
        self.a_ref_freeze = A("Freeze Reference", self.freeze_reference, None,
                              "Copy the shown channels of the screen (or of T1 … T2) as a "
                              "reference trace")
        self.a_ref_load = A("Load Reference", self.load_reference, None,
                            "Load a recording (.slog) as a reference trace")
        self.a_marker = A("Marker", lambda: self.add_marker(), "M",
                          "Set a numbered marker with a note: while running at the newest "
                          "data, else under the mouse or in the middle of the screen", "marker")
        self.a_next_alarm = A("Next Alarm", lambda: self.jump_alarm(1), "N",
                              "Show the next alarm mark (limit crossing)")
        self.a_prev_alarm = A("Previous Alarm", lambda: self.jump_alarm(-1), "Shift+N",
                              "Show the previous alarm mark (limit crossing)")
        self.a_fit = A("Fit all", self.scope.fit_all, "Home", "Show all data", "fit")
        self.a_follow = A("Follow", self.scope.set_follow, "End",
                          "Keep the newest data on the screen while running", "follow", True)
        self.a_follow.setChecked(True)
        self.a_auto = A("Auto scale", lambda: self.auto_scale(None), "A",
                        "Fit scale and position of every shown channel to the visible data",
                        "autoscale")
        self.a_cur_t = A("T cursors", lambda on: self.set_cursors("t", on), "C",
                         "Two time cursors: measure time differences", "cursor_t", True)
        self.a_cur_v = A("V cursors", lambda on: self.set_cursors("v", on), "V",
                         "Two level cursors: measure voltage differences", "cursor_v", True)
        self.a_zoom_in = A("Zoom in", lambda: self.scope.set_tdiv_index(self.scope.tdiv_i - 1),
                           "+", "Shorter time per division", "zoom_in")
        self.a_zoom_out = A("Zoom out", lambda: self.scope.set_tdiv_index(self.scope.tdiv_i + 1),
                            "-", "Longer time per division", "zoom_out")
        self.a_shot = A("Screenshot", self.screenshot, "P",
                        "Save a picture of the screen (JPG in the screenshot folder, named "
                        "yymmdd_simplelog_001.jpg, 002, …)", "screenshot")
        self.a_new_cfg = A("&New Configuration", self.new_config, None,
                           "Reset the signal configuration to the defaults", "new_file")
        self.a_open_cfg = A("&Open Configuration", self.open_config, "Ctrl+O",
                            "Load a signal configuration (.slcfg)", "open")
        self.a_save_cfg = A("&Save Configuration", self.save_config, "Ctrl+S",
                            "Save the signal configuration", "save")
        self.a_save_cfg_as = A("Save Configuration &As", lambda: self.save_config(True),
                               "Ctrl+Shift+S", "Save the signal configuration under a new name",
                               "save_as")
        self.a_open_data = A("Open &Data", self.open_data, "Ctrl+Shift+O",
                             "Load a recording (.slog) into memory", "import")
        self.a_save_data = A("Save Data &As", self.save_data, None,
                             "Save the data in memory as a recording (.slog)", "save_as")
        self.a_export = A("&Export CSV", self.export_csv, "Ctrl+E",
                          "Export time and scaled values as CSV", "export")
        self.a_settings = A("Se&ttings", self.edit_settings, None,
                            "Recording, buffer and screenshot folders", "settings")
        self.a_rec_folder = A("Open Recording Folder", self.open_recording_folder, None,
                              "Show the recording folder in the file manager", "open")
        self.a_exit = A("E&xit", self.close, None, "Quit SimpleLog", "exit")
        self.a_about = A("&About SimpleLog", self.about, None, "Version information", "about")

    def _build_menus(self):
        mb = self.menuBar()
        m = mb.addMenu("&File")
        for a in (self.a_new_cfg, self.a_open_cfg, self.a_save_cfg, self.a_save_cfg_as, None,
                  self.a_open_data, self.a_save_data, self.a_export, None, self.a_rec_folder,
                  None, self.a_exit):
            m.addSeparator() if a is None else m.addAction(a)
        m = mb.addMenu("&Acquisition")
        for a in (self.a_start, self.a_record, self.a_clear, None, self.a_single,
                  self.a_trigger):
            m.addSeparator() if a is None else m.addAction(a)
        m = mb.addMenu("&View")
        for a in (self.a_fit, self.a_follow, self.a_auto, None, self.a_zoom_in, self.a_zoom_out,
                  None, self.a_cur_t, self.a_cur_v, self.a_fft, self.a_xy, None, self.a_marker,
                  self.a_prev_alarm, self.a_next_alarm, None, self.a_ref_freeze,
                  self.a_ref_load, None, self.a_shot):
            m.addSeparator() if a is None else m.addAction(a)
        m = mb.addMenu("&Edit")
        m.addAction(self.a_settings)
        m = mb.addMenu("&Help")
        m.addAction(self.a_about)

    def _build_toolbar(self):
        tb = QToolBar("Main")
        tb.setObjectName("tb_main")
        tb.setIconSize(QSize(28, 28))
        tb.setToolButtonStyle(Qt.ToolButtonTextUnderIcon)
        tb.setMovable(False)
        tb.setStyleSheet("QToolBar#tb_main{margin:0;padding:5px 6px 8px 6px;border:0;"
                         "border-bottom:1px solid #3b424d;spacing:4px;}")
        self.addToolBar(tb)
        self.addToolBarBreak()
        gap = QToolBar("Tool bar gap")              # free space below the tool bar
        gap.setObjectName("tb_gap")
        gap.setMovable(False)
        gap.setFixedHeight(10)
        gap.setStyleSheet("QToolBar#tb_gap{background:#202329;border:0;padding:0;margin:0;}")
        gap.toggleViewAction().setEnabled(False)
        gap.toggleViewAction().setVisible(False)
        gap.setContextMenuPolicy(Qt.PreventContextMenu)
        self.addToolBar(gap)
        self.tb_gap = gap
        for a in (self.a_start, self.a_record, self.a_clear, None, self.a_fit, self.a_follow,
                  self.a_auto, None, self.a_zoom_in, self.a_zoom_out, None, self.a_cur_t,
                  self.a_cur_v, self.a_fft, self.a_xy, self.a_marker, None, self.a_shot, None,
                  self.a_open_cfg,
                  self.a_save_cfg, self.a_export):
            tb.addSeparator() if a is None else tb.addAction(a)
        self.btn_record = tb.widgetForAction(self.a_record)
        self.btn_start = tb.widgetForAction(self.a_start)

    def _build_status(self):
        sb = self.statusBar()
        self.st_samples = QLabel()
        self.st_rate = QLabel()
        self.st_mem = QLabel()
        self.st_link = QLabel()
        self.st_rec = QLabel()
        for w in (self.st_samples, self.st_rate, self.st_mem, self.st_link, self.st_rec):
            w.setStyleSheet("padding:0 8px;color:#aab2bd;")
            sb.addPermanentWidget(w)

    # -- config / views --
    def _config_changed(self):
        new = self.panel.config()
        new.math = self.panel.math_editor.math()
        self.cfg = new
        st = self.store
        for i, b in enumerate(self.display.boxes):
            b.set_channel(self.channel_cfg(i))
            if i == MATH:
                b.setVisible(new.math.enabled)
            else:
                b.setVisible(bool(new.channels[i].enabled or (st.count and i in st.channels)))
        self.scope.update()
        self._update_title()

    def _math_changed(self):
        old = self.cfg.math
        m = self.panel.math_editor.math()
        if m.enabled and (not old.enabled or (m.op, m.a, m.b) != (old.op, old.a, old.b)):
            self._math_auto = True          # fit the new trace once it is calculated
        self._config_changed()
        self.math.configure(self.cfg.math, self.cfg, self.store)

    # -- channels incl. MATH --
    def display_channels(self):
        """Channel indices on the screen: the stored ones (or the enabled ones before any
        data), and MATH when the math channel is on."""
        st = self.store
        chans = list(st.channels if st.count else self.cfg.enabled_channels())
        if self.cfg.math.enabled:
            chans.append(MATH)
        return chans

    def channel_cfg(self, ch):
        return self.cfg.math.channel() if ch == MATH else self.cfg.channels[ch]

    def channel_label(self, ch):
        return "M" if ch == MATH else str(ch + 1)

    def channel_tag(self, ch):
        return "MATH" if ch == MATH else f"CH{ch + 1}"

    def channel_title(self, ch):
        """"CH2 Motor current", or "CH2" without a name of its own."""
        tag, name = self.channel_tag(ch), self.channel_cfg(ch).name
        return f"{tag} {name}" if name and name != tag else tag

    def channel_name(self, ch):
        return self.channel_cfg(ch).name or ("MATH" if ch == MATH else f"CH{ch + 1}")

    def channel_source(self, ch):
        """(store, column) with the raw values of channel ch, or (None, -1)."""
        if ch == MATH:
            ok = self.cfg.math.enabled and self.math.store.count
            return (self.math.store, 0) if ok else (None, -1)
        st = self.store
        return (st, st.channels.index(ch)) if st.count and ch in st.channels else (None, -1)

    def value_at(self, ch, idx):
        """Scaled value of channel ch at sample idx (nan when there is none)."""
        store, k = self.channel_source(ch)
        if store is None or not store.first <= idx < store.count:
            return float("nan")
        row = store.read(idx, idx + 1)
        return float(self.channel_cfg(ch).scale(row[0, k])) if len(row) else float("nan")

    def visible_range(self, ch):
        """(smallest, largest) scaled value of ch on the screen (all data when nothing of it
        is visible), or None."""
        store, k = self.channel_source(ch)
        if store is None:
            return None
        sc = self.scope
        t0, t1 = sc.t_left, sc.t_left + sc.span()
        if t1 <= store.t_first() or t0 >= store.duration():
            t0, t1 = store.t_first(), store.duration()
        env = store.envelope_time(t0, t1, 2000)
        lo = env[2][:, k]
        hi = lo if env[0] == "raw" else env[3][:, k]
        c = self.channel_cfg(ch)
        vals = np.concatenate([c.scale(lo), c.scale(hi)])
        vals = vals[np.isfinite(vals)]
        return (float(vals.min()), float(vals.max())) if len(vals) else None

    def _view_changed(self, i):
        old, new = self.views[i], self.display.boxes[i].view()
        self.views[i] = new
        if new.scale != old.scale and new.pos == old.pos:
            mid = self._trace_middle(i)
            if mid is not None:
                # keep the middle of the visible trace where it is; if it was off the
                # screen, bring it to the centre
                y = mid / old.scale + old.pos
                if abs(y) > GRID_Y / 2:
                    y = 0.0
                self.set_channel_pos(i, round((y - mid / new.scale) * 100) / 100)
        self.scope.update()

    def _trace_middle(self, ch):
        """Middle between the smallest and largest visible value of a channel (all data when
        none is visible), or None without data."""
        r = self.visible_range(ch)
        return None if r is None else (r[0] + r[1]) / 2

    def step_channel_scale(self, ch, steps):
        """Move the units per division of a channel by whole 1-2-5 steps."""
        v = self.views[ch].scale
        if steps > 0:
            i = int(np.searchsorted(VDIV_STEPS, v * 1.0001)) + steps - 1
        else:
            i = int(np.searchsorted(VDIV_STEPS, v * 0.9999)) + steps
        self.display.boxes[ch].sp_scale.setValue(
            VDIV_STEPS[max(0, min(len(VDIV_STEPS) - 1, i))])

    def set_channel_pos(self, ch, pos):
        self.views[ch].pos = pos
        self.display.boxes[ch].set_view(self.views[ch])
        self.scope.update()

    # -- measuring cursors --
    def cursor_source(self):
        """Channel of the voltage cursors (the chosen one while it is on the screen)."""
        chans = [c for c in self.display_channels() if self.views[c].show]
        if self.cursors.source in chans:
            return self.cursors.source
        return chans[0] if chans else None

    def set_cursor_source(self, ch):
        """Measure another channel; the cursor lines keep their place on the screen."""
        old = self.cursor_source()
        if old is not None and ch is not None:
            a, b = self.views[old], self.views[ch]
            self.cursors.v = [(v / a.scale + a.pos - b.pos) * b.scale for v in self.cursors.v]
        self.cursors.source = ch
        self.update_measure()
        self.scope.update()

    def set_cursors(self, kind, on):
        cur = self.cursors
        if kind == "t":
            cur.t_on = on
        else:
            if on and self.cursor_source() is not None:
                cur.source = self.cursor_source()
            cur.v_on = on
        if on:
            self.place_cursors(kind)
        for a, state in ((self.a_cur_t, cur.t_on), (self.a_cur_v, cur.v_on)):
            a.blockSignals(True)
            a.setChecked(state)
            a.blockSignals(False)
        self.update_measure()
        self.scope.update()

    def place_cursors(self, kind=None):
        """Put the cursors (kind "t", "v" or both) into the visible part of the screen."""
        cur, sc = self.cursors, self.scope
        if kind in (None, "t") and cur.t_on:
            sc.update_follow()
            end = sc.t_left + sc.span()
            if sc.duration() > sc.t_left:
                end = min(end, sc.duration())
            width = end - sc.t_left
            cur.t = [sc.t_left + 0.3 * width, sc.t_left + 0.7 * width]
            if self.store.count:
                st = self.store
                cur.t = [st.time_of(st.nearest(t)) for t in cur.t]
        src = self.cursor_source()
        if kind in (None, "v") and cur.v_on and src is not None:
            view = self.views[src]
            cur.v = [(d - view.pos) * view.scale for d in (-2.0, 2.0)]     # V1 below V2
        self.update_measure()
        sc.update()

    def _measure_text(self):
        cur = self.cursors
        if not (cur.t_on or cur.v_on):
            return ""

        def row(cells, color="#e2e5e9"):
            out = f"<tr><td style='color:{color}'><b>{cells[0]}</b>&nbsp;</td>"
            for c in cells[1:]:
                out += f"<td align='right' style='color:{color}'>&nbsp;{c}</td>"
            return out + "</tr>"
        out = ""
        if cur.t_on:
            t1, t2 = cur.t
            dt = t2 - t1
            out += "<table>" + row(["", "T1", "T2", "Δ"], "#aab2bd")
            out += row(["t", f"{t1:.4f} s", f"{t2:.4f} s", si(dt, "s", 5)])
            st = self.store
            idx = [st.nearest(t) if st.count and
                   st.t_first() - 1e-6 <= t <= st.duration() + 1e-6 else -1 for t in cur.t]
            for ch in self.display_channels():
                if not self.views[ch].show:
                    continue
                a, b = (self.value_at(ch, i) for i in idx)
                unit = self.channel_cfg(ch).unit
                out += row(["M" if ch == MATH else f"CH{ch + 1}", si(a, unit, 4),
                            si(b, unit, 4), si(b - a, unit, 4)], ALL_COLORS[ch])
            out += "</table>"
            out += f"1/Δt = {si(1 / abs(dt), 'Hz', 5) if dt else '—'}"
        src = self.cursor_source()
        if cur.v_on and src is not None:
            unit = self.channel_cfg(src).unit
            v1, v2 = cur.v
            out += "<table>" + row(["", "V1", "V2", "Δ"], "#aab2bd")
            out += row(["M" if src == MATH else f"CH{src + 1}", si(v1, unit, 4),
                        si(v2, unit, 4), si(v2 - v1, unit, 4)], ALL_COLORS[src])
            out += "</table>"
        return out

    def update_measure(self):
        items = [(c, "MATH" if c == MATH else f"CH{c + 1}  {self.channel_cfg(c).name}"
                  if self.channel_cfg(c).name not in ("", f"CH{c + 1}") else f"CH{c + 1}")
                 for c in self.display_channels() if self.views[c].show]
        self.display.measure.show_state(self.cursors, items, self.cursor_source(),
                                        self._measure_text())
        all_items = [(c, "MATH" if c == MATH else f"CH{c + 1}  {self.channel_cfg(c).name}"
                      if self.channel_cfg(c).name not in ("", f"CH{c + 1}") else f"CH{c + 1}")
                     for c in self.display_channels()]
        src = self.trigger_source()
        self.display.trigger.show_state(self.trig, all_items, src,
                                        self.channel_cfg(src).unit if src is not None else "")
        ch = self.limit_channel()
        count = f"{self.alarm_total:,}"
        if self.alarm_sel is not None and self.alarm_sel < len(self.alarms):
            count = f"{self.alarm_sel + 1:,} / {count}"
        last = ""
        if self.alarms:
            a = self.alarms[-1]
            last = (f"<span style='color:{ALARM_COLOR}'>Last:</span> "
                    f"<span style='color:{ALL_COLORS[a[1]]}'>{html.escape(self.alarm_text(a))}"
                    "</span>")
        self.display.limits.show_state(
            self.limits[ch] if ch is not None else ChannelLimits(), all_items, ch,
            self.channel_cfg(ch).unit if ch is not None else "", self.limit_action, count, last)
        self.spectrum.show_state(self.fft_set, all_items, self.fft_source())
        self.xy.show_state(self.xy_set, all_items, *self.xy_sources())
        self._update_stats()
        self._update_spectrum()
        self._update_xy()

    # -- automatic measurements --
    def _stats_changed(self):
        self.measure_keys = self.stats.keys()
        self._stats_key = None
        self._update_stats(force=True)

    def stats_range(self):
        """(t0, t1, name) the measurements are made over."""
        cur, sc = self.cursors, self.scope
        if cur.t_on:
            t0, t1 = sorted(cur.t)
            return t0, t1, "T1 – T2"
        return sc.t_left, sc.t_left + sc.span(), "Screen"

    def _update_stats(self, force=False):
        panel = self.stats
        keys = self.measure_keys
        chans = [c for c in self.display_channels()
                 if self.views[c].show and self.channel_source(c)[0] is not None]
        if not keys or not chans:
            panel.set_text("<span style='color:#5d6673'>No data</span>" if keys else
                           "<span style='color:#5d6673'>No values chosen</span>", "")
            self._stats_key = None
            return
        if self._dock_states[self.dock_measure]["collapsed"] or \
                not self.dock_measure.isVisible():
            return
        now = time.perf_counter()
        if not force and self.running and now - self._stats_time < 0.5:
            return
        t0, t1, where = self.stats_range()
        room = panel.width() - panel.lbl.x() - 8         # for the table(s)
        key = (t0, t1, where, tuple(chans), tuple(keys), id(self.store), self.store.count,
               self.store.first, self.math.store.count, room,
               tuple((self.channel_cfg(c).gain, self.channel_cfg(c).offset,
                      self.channel_cfg(c).unit, self.channel_cfg(c).name) for c in chans))
        if key == self._stats_key:
            return
        self._stats_key, self._stats_time = key, now
        samples, approx_any = {}, False
        self._stats_results = {}
        pad = "&nbsp;&nbsp;&nbsp;"
        head = "<tr><td></td>" + "".join(
            f"<td align='right' style='color:#8a929d'>{pad}{QUANTITY_LABELS[q]}</td>"
            for q in keys) + "</tr>"
        ch_rows = []
        for ch in chans:
            rows = ""
            store, k = self.channel_source(ch)
            if id(store) not in samples:
                samples[id(store)] = gather(store, t0, t1)
            segs, approx = samples[id(store)]
            approx_any |= approx
            c = self.channel_cfg(ch)
            res = compute([(t, c.scale(raw[:, k])) for t, raw in segs], store.timed)
            self._stats_results[ch] = res
            color = ALL_COLORS[ch]
            name = self.channel_name(ch)
            tag = "MATH" if ch == MATH else f"CH{ch + 1}"
            rows += (f"<tr><td style='color:{color}'><b>{tag}</b>"
                     f"{'&nbsp;&nbsp;' + html.escape(name) if name != tag else ''}</td>")
            pre = "≈" if approx else ""
            for q in keys:
                v = fmt_quantity(q, res[q], c.unit)
                rows += (f"<td align='right' style='color:{color}'>{pad}"
                         f"{pre if v != '—' else ''}{v}</td>")
            ch_rows.append(rows + "</tr>")
        where = f"{where}: {si(t1 - t0, 's', 4)}" + ("\n≈ sampled" if approx_any else "")

        def table(rs):
            return "<table cellspacing='0' cellpadding='1'>" + head + "".join(rs) + "</table>"
        text = table(ch_rows)
        if len(ch_rows) > 4:
            # many channels: two tables side by side when they fit, so the panel takes less
            # of the screen's height
            half = (len(ch_rows) + 1) // 2
            doc = QTextDocument()
            doc.setDefaultFont(panel.lbl.font())
            doc.setHtml(table(ch_rows[:half]))
            if 2 * doc.idealWidth() + 40 <= room:
                text = ("<table cellspacing='0' cellpadding='0'><tr><td valign='top'>"
                        + table(ch_rows[:half]) + "</td><td width='40'></td><td valign='top'>"
                        + table(ch_rows[half:]) + "</td></tr></table>")
        panel.set_text(text, where)

    # -- limit alarms --
    def limit_channel(self):
        """Channel shown in the Limits box."""
        chans = self.display_channels()
        if self.limit_edit in chans:
            return self.limit_edit
        return chans[0] if chans else None

    def _limit_channel_chosen(self, ch):
        self.limit_edit = ch
        self.update_measure()

    def _limits_changed(self):
        lp = self.display.limits
        self.limit_action = lp.action()
        ch = self.limit_channel()
        if ch is not None:
            new = lp.limits(self.limits[ch])
            if new != self.limits[ch]:
                self.limits[ch] = new
                for kind in ("upper", "lower"):     # a new limit: judged afresh
                    self._al["state"].pop((ch, kind), None)
        self.scope.update()

    def _alarm_reset(self):
        """Scan only samples from now on, every limit judged afresh (a signal already beyond
        a limit then gives an alarm at once)."""
        ptr = {}
        for store in (self.store, self.math.store):
            ptr[id(store)] = store.count
        self._al = {"ptr": ptr, "state": {}}
        # gap check: from the next sample on, the first one not compared with an older one
        self._gap = {"ptr": self.store.count, "last": None, "ch": None, "on": True}

    def clear_alarms(self):
        self.alarms, self.alarm_total, self.alarm_sel, self._alarm_t = [], 0, None, None
        self.update_measure()
        self.scope.update()

    def alarm_times(self):
        if self._alarm_t is None or len(self._alarm_t) != len(self.alarms):
            self._alarm_t = np.array([a[0] for a in self.alarms], np.float64)
        return self._alarm_t

    def alarm_text(self, a, short=False):
        t, ch, kind, value = a[:4]
        if kind == "gap":
            text = f"{self.channel_title(ch)} {gap_text(value, a[4] if len(a) > 4 else None)}"
            if short:
                return text
            when = f"{t:.4f} s"
            st = self.store
            if value > 0 and not st.timed and st.rate:
                when += f"; later samples appear {si(value / st.rate, 's', 3)} early"
            return f"{text} at {when}"
        unit = self.channel_cfg(ch).unit
        level = a[4] if len(a) > 4 else \
            (self.limits[ch].upper if kind == "upper" else self.limits[ch].lower)
        sign = ">" if kind == "upper" else "<"
        text = f"{self.channel_title(ch)} {si(value, unit, 4)} {sign} {si(level, unit, 4)}"
        if short:
            return text
        st = self.store
        when = f"{t:.4f} s"
        if st.timed and st.origin is not None:
            when += f" ({clock_text(st.origin + t)})"
        return f"{text} at {when}"

    def _limit_tick(self):
        """Look for limit crossings in the new samples: mark them, then do the action."""
        if not self.running:
            return
        groups = {}
        for ch in self.display_channels():
            lim = self.limits[ch]
            store, k = self.channel_source(ch)
            if store is not None and (lim.upper_on or lim.lower_on):
                groups.setdefault(id(store), (store, []))[1].append((ch, k, lim))
        al, new = self._al, []
        for store in (self.store, self.math.store):
            sid = id(store)
            ptr = al["ptr"].get(sid, store.count)
            if store.count < ptr:           # cleared, or the math channel calculated anew
                ptr = store.first if store is self.store else store.count
                for key in [key for key in al["state"] if (key[0] == MATH) == (store is not self.store)]:
                    al["state"].pop(key)
            a = max(ptr, store.first, store.count - TRIG_SCAN)
            b = store.count
            al["ptr"][sid] = b
            if sid not in groups or b <= a:
                continue
            rows, times = store.read(a, b), store.times(a, b)
            m = min(len(rows), len(times))
            rows, t = rows[len(rows) - m:], times[len(times) - m:]
            for ch, k, lim in groups[sid][1]:
                x = self.channel_cfg(ch).scale(rows[:, k])
                hyst = TRIG_HYST * abs(self.views[ch].scale)
                for kind, on, level, rising in (("upper", lim.upper_on, lim.upper, True),
                                                ("lower", lim.lower_on, lim.lower, False)):
                    if not on:
                        continue
                    state = al["state"].get((ch, kind), (True, None, None))   # armed
                    et, ei, al["state"][(ch, kind)] = find_edges(t, x, level, rising, hyst,
                                                                 state)
                    new += [(float(tt), ch, kind, float(x[i]), float(level))
                            for tt, i in zip(et, ei)]
        if not new:
            return
        new.sort()
        self.alarms = sorted(self.alarms + new)[-ALARM_MAX:]
        self.alarm_total += len(new)
        self.alarm_sel = None
        self._alarm_t = None
        text = "Alarm: " + self.alarm_text(new[0]) + (f" (+{len(new) - 1:,} more)"
                                                      if len(new) > 1 else "")
        act = self.limit_action
        if act == "record" and self.recorder is None:
            self._start_recorder()
            text += "; recording started"
        elif act == "stop_rec" and self.recorder is not None:
            self._stop_recorder()
            text += "; recording stopped"
        elif act == "stop":
            self.stop()
            text += "; the acquisition was stopped"
        self.statusBar().showMessage(text, 15000)
        self.update_measure()

    def _gap_tick(self):
        """Gap check: compare the counter channel's new raw values; each jump is marked like
        an alarm (kind "gap", value = samples missing, limit field = the counter before)."""
        g = getattr(self, "_gap", None)
        cfg = self.cfg
        ch = cfg.counter_channel
        st = self.store
        if g is None or not g["on"]:
            return
        if ch < 0 or ch not in st.channels or not st.count:
            g.update(ptr=st.count, last=None, ch=None)
            g["on"] = self.running
            return
        if g["ch"] != ch:                       # another counter: start comparing anew
            g.update(ch=ch, last=None)
        a = g["ptr"]
        if a < st.first or a > st.count:        # overwritten (ring buffer) or cleared
            a, g["last"] = max(st.first, min(a, st.count)), None
        b = min(st.count, a + GAP_SCAN)         # more next tick when far behind
        if b > a:
            rows, times = st.read(a, b), st.times(a, b)
            m = min(len(rows), len(times))
            rows, t = rows[len(rows) - m:], times[len(times) - m:]
            col = rows[:, st.channels.index(ch)]
            before = g["last"]
            idx, steps, g["last"] = find_gaps(col, before, cfg.counter_modulus())
            g["ptr"] = b
            if len(idx):
                new = [(float(t[i]), ch, "gap", float(s - 1),
                        float(col[i - 1]) if i > 0 else float(before))
                       for i, s in zip(idx, steps)]
                self.alarms = sorted(self.alarms + new)[-ALARM_MAX:]
                self.alarm_total += len(new)
                self.alarm_sel = None
                self._alarm_t = None
                text = "Gap: " + self.alarm_text(new[0]) + \
                    (f" (+{len(new) - 1:,} more)" if len(new) > 1 else "")
                if self.running:
                    self.data_saved = False
                    if cfg.gap_stop:
                        self.stop()
                        text += "; the acquisition was stopped"
                self.statusBar().showMessage(text, 30000)
                self.update_measure()
        if not self.running and g["ptr"] >= st.count:
            g["on"] = False                     # the last samples after Stop are checked

    def jump_alarm(self, step):
        """Centre the screen on the next (step 1) or previous (-1) alarm after / before the
        middle of the screen."""
        if not self.alarms:
            self.statusBar().showMessage("No alarms.", 3000)
            return
        sc = self.scope
        times = self.alarm_times()
        if self.alarm_sel is not None and self.alarm_sel < len(times):
            i = self.alarm_sel + step
        else:
            mid = sc.t_left + sc.span() / 2
            eps = 1e-9 * max(1.0, abs(mid))
            i = int(np.searchsorted(times, mid + eps)) if step > 0 else \
                int(np.searchsorted(times, mid - eps)) - 1
        if not 0 <= i < len(times):
            self.statusBar().showMessage("No more alarms in this direction.", 3000)
            return
        self.alarm_sel = i
        sc.follow = False
        sc.t_left = times[i] - sc.span() / 2
        sc.clamp()
        sc.viewChanged.emit()
        sc.update()
        self.statusBar().showMessage(f"Alarm {i + 1:,} of {len(times):,}: "
                                     + self.alarm_text(self.alarms[i]), 8000)
        self.update_measure()

    # -- event markers --
    def _show_markers(self):
        self.display.markers.show_markers(
            [(i, f"M{n}   {si(t, 's', 6)}   {note}".rstrip())
             for i, (t, n, note) in enumerate(self.markers)])

    def add_marker(self, note=None, t=None):
        """Set marker number n + 1 at t (default: the newest data while running, else under
        the mouse or the middle of the screen); note None: ask for it."""
        sc = self.scope
        if not self.store.count:
            self.statusBar().showMessage("No data to mark.", 4000)
            return None
        if t is None:
            if self.running:
                t = sc.duration()
            elif sc.hover is not None and sc.grid_rect().contains(sc.hover):
                t = sc.x_to_time(sc.hover.x())
            else:
                t = sc.t_left + sc.span() / 2
        n = self._marker_n + 1
        if note is None:
            dlg = MarkerDialog(self, f"Marker M{n} at {si(t, 's', 6)}", "", False)
            if dlg.exec_() != QDialog.Accepted:
                return None
            note = dlg.ed.text().strip()
        self._marker_n = n
        self.markers = sorted(self.markers + [[float(t), n, note]], key=lambda m: m[0])
        if self.running:
            self.data_saved = False
        self._show_markers()
        self.statusBar().showMessage(f"Marker M{n} at {si(t, 's', 6)}" +
                                     (f": {note}" if note else ""), 5000)
        sc.update()
        return n

    def show_marker(self, i):
        if not 0 <= i < len(self.markers):
            return
        sc = self.scope
        sc.follow = False
        sc.t_left = self.markers[i][0] - sc.span() / 2
        sc.clamp()
        sc.viewChanged.emit()
        sc.update()

    def edit_marker(self, i):
        if not 0 <= i < len(self.markers):
            return
        t, n, note = self.markers[i]
        dlg = MarkerDialog(self, f"Marker M{n} at {si(t, 's', 6)}", note, True)
        if dlg.exec_() != QDialog.Accepted:
            return
        if dlg.deleted:
            self.delete_marker(i)
            return
        self.markers[i][2] = dlg.ed.text().strip()
        self.data_saved = False
        self._show_markers()
        self.scope.update()

    def delete_marker(self, i):
        if 0 <= i < len(self.markers):
            del self.markers[i]
            self.data_saved = False
            self._show_markers()
            self.scope.update()

    def clear_markers(self):
        self.markers, self._marker_n = [], 0
        self._show_markers()
        self.scope.update()

    def events_payload(self, shift=0.0):
        """Markers and alarm marks for a .slog file, times moved by -shift."""
        return {"markers": [[t - shift, n, note] for t, n, note in self.markers],
                "alarms": [[a[0] - shift, a[1], a[2], a[3],
                            a[4] if len(a) > 4 else float("nan")] for a in self.alarms]}

    def _load_events(self, ev):
        self.markers = sorted([[float(m[0]), int(m[1]), str(m[2])]
                               for m in ev.get("markers", [])], key=lambda m: m[0])
        self._marker_n = max((m[1] for m in self.markers), default=0)
        mi = int(ev.get("math_index", OLD_MATH))      # files of the 4-channel time: 4
        self.alarms = sorted(tuple([float(a[0]), remap_channel(int(a[1]), mi), str(a[2]),
                                    float(a[3]), float(a[4])]) for a in ev.get("alarms", []))
        self.alarm_total, self.alarm_sel, self._alarm_t = len(self.alarms), None, None
        self._show_markers()
        self.update_measure()

    def csv_events(self, st, a, b):
        """[(time, text)] of the markers and alarms in the samples [a, b) of st, or None
        when there are none at all (no events column then)."""
        if not self.markers and not self.alarms:
            return None
        tol = 0.0 if st.timed else 0.5 / st.rate
        lo = -math.inf if a <= st.first else st.time_of(a) - tol
        hi = math.inf if b >= st.count else st.time_of(b - 1) + tol
        out = [(t, f"M{n} {note}".rstrip()) for t, n, note in self.markers if lo <= t <= hi]
        out += [(al[0], ("GAP " if al[2] == "gap" else "ALARM ") + self.alarm_text(al, short=True))
                for al in self.alarms if lo <= al[0] <= hi]
        return out

    # -- spectrum --
    def fft_source(self):
        chans = self.display_channels()
        if self.fft_set.source in chans:
            return self.fft_set.source
        return chans[0] if chans else None

    def show_spectrum(self, on):
        self.fft_set = replace(self.fft_set, shown=bool(on))
        self.spectrum.setVisible(bool(on))
        if on:
            self._spec_key = None
            self.update_measure()
            self._update_spectrum(force=True)

    def _fft_changed(self):
        new = self.spectrum.settings(self.fft_set)
        if new != self.fft_set:
            self.fft_set = new
            self.spectrum.view.set_scale(new.db, new.log_f)
            self._spec_key = None
            self._update_spectrum(force=True)

    def _update_spectrum(self, force=False):
        pane = self.spectrum
        if not pane.isVisible():
            return
        now = time.perf_counter()
        if not force and self.running and now - self._spec_time < 0.25:
            return
        fs = self.fft_set
        src = self.fft_source()
        store, k = self.channel_source(src) if src is not None else (None, -1)
        if store is None:
            if self._spec_key != "none":
                self._spec_key = "none"
                pane.view.message = "No data"
                pane.view.set_spectrum(None, "", ALL_COLORS[0])
                pane.lbl_info.setText("")
            return
        t0, t1, where = self.stats_range()
        c = self.channel_cfg(src)
        key = (t0, t1, where, src, fs.window, fs.remove_mean, id(store), store.count,
               store.first, c.gain, c.offset, c.unit)
        if key == self._spec_key and not force:
            return
        self._spec_key, self._spec_time = key, now
        segs, _ = gather(store, t0, t1, fft.LIMIT, fft.BLOCKS)
        spec = fft.spectrum([(t, c.scale(raw[:, k])) for t, raw in segs],
                            None if store.timed else store.rate, fs.window, fs.remove_mean)
        pane.view.message = "Too few samples in this range" if segs else "No data in this range"
        pane.view.name = self.channel_title(src)
        pane.view.set_spectrum(spec, c.unit, ALL_COLORS[src])
        if spec is None:
            pane.lbl_info.setText(f"{where}: {si(t1 - t0, 's', 4)}")
            return
        info = (f"{where}: {si(t1 - t0, 's', 4)}   {spec['n'] * spec['pieces']:,} samples   "
                f"Δf {si(spec['df'], 'Hz', 4)}")
        if spec["pieces"] > 1:
            info += f"   ≈ average of {spec['pieces']} parts"
        if store.timed:
            info += f"   resampled at {si(spec['rate'], 'S/s', 4)}"
        pane.lbl_info.setText(info)

    # -- XY --
    def xy_sources(self):
        """(x channel, y channel) shown in the XY view, or (None, None)."""
        chans = self.display_channels()
        if not chans:
            return None, None
        x = self.xy_set.x if self.xy_set.x in chans else chans[0]
        y = self.xy_set.y if self.xy_set.y in chans else \
            next((c for c in chans if c != x), chans[0])
        return x, y

    def show_xy(self, on):
        self.xy_set = replace(self.xy_set, shown=bool(on))
        self.xy.setVisible(bool(on))
        if on:
            if not self._xy_sized:              # first time: about as wide as it is high
                total = sum(self.split_top.sizes())
                w = max(self.xy.minimumSizeHint().width(),
                        min(self.split_top.height(), total // 3))
                self.split_top.setSizes([max(1, total - w), w])
                self._xy_sized = True
            self._xy_key = None
            self.update_measure()
            self._update_xy(force=True)
        else:
            self._xy_hover(None)

    def _xy_changed(self):
        new = self.xy.settings(self.xy_set)
        if new != self.xy_set:
            self.xy_set = new
            self._xy_key = None
            self._update_xy(force=True)

    def _xy_hover(self, t):
        if t != self.xy_hover_t:
            self.xy_hover_t = t
            self.scope.update()

    def _update_xy(self, force=False):
        pane = self.xy
        if not pane.isVisible():
            return
        now = time.perf_counter()
        if not force and self.running and now - self._xy_time < 0.25:
            return
        cx, cy = self.xy_sources()
        sx = self.channel_source(cx) if cx is not None else (None, -1)
        sy = self.channel_source(cy) if cy is not None else (None, -1)
        if sx[0] is None or sy[0] is None:
            if self._xy_key != "none":
                self._xy_key = "none"
                pane.view.message = "No data"
                pane.view.set_data([], pane.view.names, pane.view.units,
                                   (ALL_COLORS[0], ALL_COLORS[1]), self.xy_set.draw)
                pane.lbl_info.setText("")
            return
        t0, t1, where = self.stats_range()
        c_x, c_y = self.channel_cfg(cx), self.channel_cfg(cy)
        key = (t0, t1, where, cx, cy, self.xy_set.draw, id(sx[0]), sx[0].count, sx[0].first,
               id(sy[0]), sy[0].count, c_x.gain, c_x.offset, c_x.unit, c_y.gain, c_y.offset,
               c_y.unit, c_x.name, c_y.name)
        if key == self._xy_key and not force:
            return
        self._xy_key, self._xy_time = key, now
        segs, approx = xy.pairs((sx[0], sx[1], c_x.scale), (sy[0], sy[1], c_y.scale), t0, t1)
        pane.view.message = "No data in this range"
        pane.view.set_data(segs, (self.channel_title(cx), self.channel_title(cy)),
                           (c_x.unit, c_y.unit), (ALL_COLORS[cx], ALL_COLORS[cy]),
                           self.xy_set.draw)
        n = pane.view.n_points()
        info = f"{where}: {si(t1 - t0, 's', 4)}   {n:,} samples"
        if approx:
            info += "   ≈ evenly spread parts"
        pane.lbl_info.setText(info)

    # -- reference traces --
    def ref_anchor(self):
        """Screen time of the trigger point (Position %): where a reference fixed on the
        screen has its time 0."""
        sc = self.scope
        return sc.t_left + self.trig.pre / 100.0 * sc.span()

    def ref_offset(self, r):
        """Added to the times of reference r to place it on the time axis."""
        return r.shift + (self.ref_anchor() if r.screen else 0.0)

    def _show_refs(self):
        rows = []
        for i, r in enumerate(self.refs):
            chans = " ".join(r.titles[ch].split(" ")[0] for ch, _, _ in r.traces)
            tip = "\n".join([f"R{r.n}  {r.name}"] + [
                f"{r.titles[ch]}" + (f" [{r.units[ch]}]" if r.units.get(ch) else "")
                for ch, _, _ in r.traces] + [
                f"{si(r.span, 's', 4)}" + ("  (min / max of the samples)" if r.reduced else "")])
            rows.append((i, f"R{r.n}  {r.name}   {chans}", tip, r.show))
        if self.ref_sel is not None and not 0 <= self.ref_sel < len(self.refs):
            self.ref_sel = len(self.refs) - 1 if self.refs else None
        r = self.refs[self.ref_sel] if self.ref_sel is not None else None
        self.display.refs.show_refs(rows, self.ref_sel, r.shift if r else 0.0,
                                    bool(r and r.screen), len(self.refs) < REF_MAX)
        self.scope.update()

    def _add_ref(self, name, traces, units, titles, span, reduced, screen):
        """A new reference; screen: fixed on the screen (its times then count from the
        trigger point)."""
        if screen:
            anchor = self.ref_anchor()
            moved = {}
            for ch, t, v in traces:             # channels of one store share their times
                if id(t) not in moved:
                    moved[id(t)] = t - anchor
            traces = [(ch, moved[id(t)], v) for ch, t, v in traces]
        self._ref_n += 1
        self.refs.append(Reference(self._ref_n, name, traces, units, titles, span, reduced,
                                   screen=screen))
        self.ref_sel = len(self.refs) - 1
        self._show_refs()
        self.statusBar().showMessage(f"Reference R{self._ref_n}: {name}", 5000)
        return self._ref_n

    def freeze_reference(self):
        """The shown channels over the screen (or T1 … T2) as a reference; while running it
        stays fixed on the screen."""
        if len(self.refs) >= REF_MAX:
            self.statusBar().showMessage(f"At most {REF_MAX} references: delete one first.", 5000)
            return None
        t0, t1, where = self.stats_range()
        chans = [c for c in self.display_channels()
                 if self.views[c].show and self.channel_source(c)[0] is not None]
        groups = {}
        for ch in chans:
            store, k = self.channel_source(ch)
            groups.setdefault(id(store), (store, []))[1].append((ch, k))
        traces, reduced = [], False
        for store, items in groups.values():
            res = ref_capture(store, [k for _, k in items],
                              [self.channel_cfg(ch).scale for ch, _ in items], t0, t1)
            if res is None:
                continue
            t, vals, red = res
            reduced |= red
            traces += [(ch, t, v) for (ch, _), v in zip(items, vals)]
        if not traces:
            self.statusBar().showMessage("No data to freeze on the screen.", 5000)
            return None
        traces.sort(key=lambda x: x[0])
        name = datetime.datetime.now().strftime("%H:%M:%S") + \
            ("  T1–T2" if where != "Screen" else "")
        return self._add_ref(name, traces,
                             {ch: self.channel_cfg(ch).unit for ch, _, _ in traces},
                             {ch: self.channel_title(ch) for ch, _, _ in traces},
                             t1 - t0, reduced, screen=self.running)

    def load_reference(self, path=None):
        """All channels of a recording as a reference, at its own time axis."""
        if len(self.refs) >= REF_MAX:
            self.statusBar().showMessage(f"At most {REF_MAX} references: delete one first.", 5000)
            return None
        if not path:
            path, _ = QFileDialog.getOpenFileName(self, "Load reference", self.recording_dir(),
                                                  "SimpleLog recording (*.slog)")
        if not path:
            return None
        res = None
        dlg, step = self._progress("Loading reference…")
        try:
            st = SampleStore(1, self.settings.get("buffer_dir") or None)
            try:
                cfg, _ = read_recording(path, st, step)
                chs = list(st.channels)
                res = ref_capture(st, list(range(len(chs))),
                                  [cfg.channels[ch].scale for ch in chs],
                                  st.t_first(), st.duration())
                span = st.duration() - st.t_first()
            finally:
                st.close()
        except (OSError, ValueError, MemoryError) as ex:
            dlg.close()
            QMessageBox.critical(self, "Load reference", f"Cannot read {path}:\n{ex}")
            return None
        dlg.close()
        if res is None:
            QMessageBox.information(self, "Load reference", f"{path} holds too few samples.")
            return None
        t, vals, reduced = res
        traces = [(ch, t, v) for ch, v in zip(chs, vals)]

        def title(ch):
            tag, name = f"CH{ch + 1}", cfg.channels[ch].name
            return f"{tag} {name}" if name and name != tag else tag
        return self._add_ref(os.path.basename(path), traces,
                             {ch: cfg.channels[ch].unit for ch in chs},
                             {ch: title(ch) for ch in chs}, span, reduced, screen=False)

    def delete_reference(self, i):
        if 0 <= i < len(self.refs):
            del self.refs[i]
            if self.ref_sel is not None and self.ref_sel >= len(self.refs):
                self.ref_sel = len(self.refs) - 1 if self.refs else None
            self._show_refs()

    def _ref_shown(self, i, on):
        if 0 <= i < len(self.refs):
            self.refs[i].show = on
            self.scope.update()

    def _ref_selected(self, i):
        if 0 <= i < len(self.refs) and i != self.ref_sel:
            self.ref_sel = i
            self._show_refs()

    def _ref_edited(self):
        """Shift or Fixed on the screen of the selected reference. Switching Fixed keeps it
        where it is now (the shift takes up the difference)."""
        if self.ref_sel is None:
            return
        r = self.refs[self.ref_sel]
        shift, screen = self.display.refs.edits()
        if screen != r.screen:
            anchor = self.ref_anchor()
            shift = r.shift - anchor if screen else r.shift + anchor
        r.shift, r.screen = shift, screen
        self._show_refs()

    # -- signal trigger --
    def trigger_source(self):
        chans = self.display_channels()
        if self.trig.source in chans:
            return self.trig.source
        return chans[0] if chans else None

    def trig_point(self):
        """Time of the trigger point of the sweep on the screen, or None."""
        return self._tr.get("shown") if self.trig.mode != "off" else None

    def _trigger_reset(self, keep_ptr=False):
        """Arm the trigger again: only samples from now on (keep_ptr: from where the scan
        is) can trigger."""
        old = self._tr
        src = self.trigger_source()
        store = self.channel_source(src)[0] if src is not None else None
        ptr = store.count if store is not None else 0
        if keep_ptr and old.get("store") == id(store):
            ptr = old.get("ptr", ptr)
        now = time.perf_counter()
        self._tr = {"store": id(store) if store is not None else None, "ptr": ptr,
                    "state": None, "pending": [], "shown": old.get("shown") if keep_ptr else None,
                    "last": now, "seen": now, "done": False}
        self.trig_state = "wait" if self.trig.mode != "off" else ""

    def _trigger_changed(self):
        old = self.trig
        new = self.display.trigger.settings(old)
        if new == old:
            return
        self.trig = new
        if new.level != old.level:
            self._trig_level_time = time.perf_counter()     # show the level line a moment
        if new.source != old.source:
            self.update_measure()
        self._trigger_reset(keep_ptr=True)
        if new.mode == "off" and old.mode != "off" and self.running:
            self.scope.set_follow(True)
        self.scope.update()

    def set_trigger_level(self, level):
        """Level from dragging the marker on the screen."""
        self._trig_level_time = time.perf_counter()
        self.trig = replace(self.trig, level=float(f"{level:.4g}"))
        self._trigger_reset(keep_ptr=True)
        self.update_measure()
        self.scope.update()

    def arm_single(self):
        """Single sweep: wait for one trigger, show it, stop. Starts when stopped."""
        if self.trig.mode != "single":
            self.trig = replace(self.trig, mode="single")
            self.update_measure()
        if self.running:
            self._trigger_reset()
            self.scope.follow = False
            self._scope_view_changed()
        else:
            self.start()
        self.scope.update()

    def _trigger_tick(self):
        """Look for level crossings in the new samples and show the newest complete sweep:
        trigger point at Position % of the screen, the rest of the screen filled with data."""
        ts, tr = self.trig, self._tr
        if ts.mode == "off" or not self.running or not tr or tr["done"]:
            return
        src = self.trigger_source()
        store, k = self.channel_source(src) if src is not None else (None, -1)
        if store is None:
            return
        sc = self.scope
        span = sc.span()
        pre = ts.pre / 100.0 * span
        post = span - pre
        now = time.perf_counter()
        if tr["store"] != id(store) or store.count < tr["ptr"]:     # new or cleared memory
            tr.update(store=id(store), ptr=store.first, state=None, pending=[], shown=None)
        a = max(tr["ptr"], store.first, store.count - TRIG_SCAN)
        b = store.count
        if b > a:
            rows = store.read(a, b)
            times = store.times(a, b)
            m = min(len(rows), len(times))
            if m:
                x = self.channel_cfg(src).scale(rows[len(rows) - m:, k])
                t = times[len(times) - m:]
                hyst = TRIG_HYST * abs(self.views[src].scale)
                et, _, tr["state"] = find_edges(t, x, ts.level, ts.rising, hyst, tr["state"])
                if len(et):
                    tr["pending"] = (tr["pending"] + et.tolist())[-1000:]
                    tr["seen"] = now
            tr["ptr"] = b
        end = sc.duration() if store is self.store else store.duration()
        lo = store.t_first()
        tr["pending"] = [t for t in tr["pending"] if t - pre >= lo - 1e-12]
        ready = [t for t in tr["pending"] if t + post <= end + 1e-12]
        wait = max(1.0, 1.2 * span)
        if ready:
            t_tr = ready[-1]
            tr["pending"] = [t for t in tr["pending"] if t > t_tr]
            tr["shown"], tr["last"] = t_tr, now
            sc.follow = False
            sc.t_left = t_tr - pre
            self._scope_view_changed()
            self.trig_state = "trig"
            if ts.mode == "single":
                tr["done"] = True
                self.trig_state = "done"
                if self.recorder is None:
                    self.stop()
                    self.statusBar().showMessage(
                        f"Single: triggered at {si(t_tr, 's', 6)}; the acquisition was "
                        "stopped.", 8000)
                else:
                    self.statusBar().showMessage(
                        f"Single: triggered at {si(t_tr, 's', 6)}; the screen holds, the "
                        "recording goes on.", 8000)
        elif ts.mode == "auto":
            if not tr["pending"] and now - max(tr["last"], tr["seen"]) > wait:
                if not sc.follow:
                    sc.set_follow(True)
                self.trig_state = "auto"
        else:                       # normal / single: the screen holds while waiting
            if sc.follow and tr["shown"] is None:
                sc.follow = False
                self._scope_view_changed()
            if self.trig_state == "trig" and now - tr["last"] > wait:
                self.trig_state = "wait"

    def _scope_view_changed(self):
        self.a_follow.blockSignals(True)
        self.a_follow.setChecked(self.scope.follow)
        self.a_follow.blockSignals(False)

    def auto_scale(self, ch=None):
        """Fit scale (1-2-5) and position of channel ch to the visible data (all data when
        nothing is visible): it fills 6 of the 8 divisions. ch=None: every shown channel gets a
        band of its own (CH1 at the top), so the traces do not lie on top of each other."""
        if not self.store.count:
            return
        chans = [c for c in self.display_channels() if self.channel_source(c)[0] is not None]
        if ch is None:
            targets = [c for c in chans if self.views[c].show]
        else:
            targets = [ch] if ch in chans else []
        band = GRID_Y / max(1, len(targets))
        for slot, c_idx in enumerate(targets):
            centre = 0.0 if len(targets) == 1 else GRID_Y / 2 - band * (slot + 0.5)
            fill = 6.0 if len(targets) == 1 else band * 0.8
            r = self.visible_range(c_idx)
            if r is None:
                continue
            lo, hi = r
            rng = hi - lo
            if rng <= 0:
                rng = abs(hi) * 0.2 or 1.0
            want = rng / fill
            i = int(np.searchsorted(VDIV_STEPS, want * 0.9999))
            scale = VDIV_STEPS[min(i, len(VDIV_STEPS) - 1)]
            mid = (hi + lo) / 2
            pos = round((centre - mid / scale) * 10) / 10
            self.views[c_idx] = replace(self.views[c_idx], scale=scale, pos=pos)
            self.display.boxes[c_idx].set_view(self.views[c_idx])
        self.scope.update()

    # -- acquisition --
    def toggle_run(self):
        if self.running:
            self.stop()
        else:
            self.start()

    def send_trigger(self):
        """Send one trigger byte to the device (manual trigger, button or T)."""
        if not self.running or self.acq is None:
            self.statusBar().showMessage("Start the acquisition first to send a trigger byte.",
                                         5000)
            return
        if self.acq.cfg.trigger_mode == "off":
            self.statusBar().showMessage("Trigger mode is Off (Signal → Trigger).", 5000)
            return
        self.acq.request_trigger()

    def start(self, record=False):
        if self.running:
            return True
        cfg = self.panel.config()
        problems = cfg.validate()
        if problems:
            QMessageBox.warning(self, "Start", "\n".join(problems))
            return False
        cols = cfg.enabled_channels()
        dtypes = store_dtypes(cfg)
        budget = cfg.scope_budget()
        try:
            free = shutil.disk_usage(self.store.dir).free
        except OSError:
            free = None
        if not budget and free is not None and free < DISK_STOP:
            QMessageBox.warning(self, "Start", f"Only {si(free, 'B', 3)} free for the sample "
                                "memory. Free disk space or choose another buffer folder "
                                "(Edit → Settings).")
            return False
        st = self.store
        if st.count and (st.channels != cols or st.timed != cfg.timed
                         or (not cfg.timed and abs(st.rate - cfg.sample_rate) > 1e-9)
                         or st.dtypes != dtypes or st.budget != budget):
            r = QMessageBox.question(
                self, "Start",
                "The enabled channels, their sizes, the time base, the sample rate or the kind "
                "or size of the memory differ from the data in memory.\n"
                "Clear the data in memory and start a new acquisition?",
                QMessageBox.Yes | QMessageBox.Cancel)
            if r != QMessageBox.Yes:
                return False
            if not self._clear_store():
                return False
        if not st.count:
            cfg.math = self.panel.math_editor.math()
            if not self._reset_store(cfg, cols, cfg.sample_rate, dtypes):
                return False
            st = self.store
            if self.scope.tdiv() >= 100:        # new data would be thinner than a pixel
                self.scope.tdiv_i = TDIV_STEPS.index(1.0)
            elif cfg.timed and self.scope.tdiv() < 1.0:     # data may come rarely
                self.scope.tdiv_i, self.scope.tdiv_free = TDIV_STEPS.index(1.0), None
            self._auto_pending = self.settings.get("auto_scale_start", True)
            self.data_path = ""
            self.clear_alarms()
            self.clear_markers()
        else:
            st.mark_segment()
        self.warnings = []
        self._disk_checked, self._disk_lines = 0.0, []
        self.acq = simplelog_process.create_acquisition(copy.deepcopy(cfg), st)
        QApplication.setOverrideCursor(Qt.WaitCursor)     # the process takes a moment
        try:
            self.acq.start()
            self.acq.opened.wait(30.0 if self.acq.uses_process else 3.0)
        finally:
            QApplication.restoreOverrideCursor()
        if self.acq.uses_process and not self.acq.opened.is_set():
            self.acq.error = self.acq.error or "The acquisition process did not start."
        if self.acq.error:
            err = self.acq.error
            self.acq.stop()
            self.acq.join(1.0)
            self.acq = None
            QMessageBox.critical(self, "Start", err)
            return False
        self.running = True
        self.data_saved = False
        self._rate_hist = (time.perf_counter(), 0)
        self._rate = 0.0
        self._started_at = time.perf_counter()
        self._bad_windows, self._bad_side = 0, 0
        self._seen_dropped, self._drop_time = 0, 0.0
        self.panel.set_running(True)
        self.scope.set_follow(True)
        self._trigger_reset()
        self._alarm_reset()
        self._config_changed()
        self._update_actions()
        if record and self.recorder is None:
            self._start_recorder()
        return True

    def stop(self):
        lost = 0
        if self.acq is not None:
            self.acq.stop()
            self.acq.join(15.0 if self.acq.uses_process else 2.0)  # samples still on the way
            err, lost = self.acq.error, self.acq.lost
        if self.recorder is not None:
            self._stop_recorder()
        if self.acq is not None:
            self.acq = None
            if err:
                self.statusBar().showMessage(err, 10000)
        if lost:
            gone = ("they are missing in the data" if self.store.timed else
                    "the time axis is shortened by them")
            self.statusBar().showMessage(f"Overload: {lost:,} samples were discarded in this "
                                         f"run; {gone}.", 30000)
        self.warnings = []
        self.running = False
        self.panel.set_running(False)
        self._update_actions()
        self.scope.viewChanged.emit()
        self.scope.update()

    def toggle_record(self):
        if self.recorder is not None:
            self._stop_recorder()
            self._update_actions()
            return
        if not self.running:
            if not self.start(record=True):
                return
        else:
            self._start_recorder()
        self._update_actions()

    def _start_recorder(self):
        d = self.recording_dir()
        try:
            os.makedirs(d, exist_ok=True)
            free = shutil.disk_usage(d).free
            if free < DISK_STOP:
                raise OSError(f"Only {si(free, 'B', 3)} free on this drive.")
            path = os.path.join(d, f"SimpleLog_{datetime.datetime.now():%Y%m%d_%H%M%S}.slog")
            self.recorder = Recorder(path, copy.deepcopy(self.cfg), self.store.channels,
                                     self.store.count, self.store.dtypes, self.store.timed)
        except OSError as ex:
            QMessageBox.critical(self, "Record", f"Could not create the recording file:\n{ex}")
            self.recorder = None
            return
        if self.acq is not None:
            self.acq.recorder = self.recorder
        self.statusBar().showMessage(f"Recording to {path}", 5000)
        self._update_actions()

    def _stop_recorder(self):
        rec = self.recorder
        if rec is None:
            return
        if self.acq is not None:
            self.acq.recorder = None
        self.recorder = None
        st = self.store
        if rec.timed:
            shift = (rec.origin - st.origin) if rec.origin is not None and \
                st.origin is not None else None
        else:
            shift = rec.start_index / st.rate if st.rate else 0.0
        rec.close(copy.deepcopy(self.cfg),
                  self.events_payload(shift) if shift is not None else None)
        self.statusBar().showMessage(
            f"Recording saved: {rec.path} ({rec.count:,} samples, "
            f"{fmt_duration(rec.seconds())})", 15000)
        self._update_actions()

    def _reset_store(self, cfg, cols, rate, dtypes, keep=False):
        """Empty the sample memory and make it of the kind cfg asks for (keep: of the kind
        it is now, while running). False, with a message, when the RAM cannot be had."""
        st = self.store
        capacity, budget = 0, 0
        timed = st.timed if keep else cfg.timed
        if keep:
            capacity, budget = st.capacity, st.budget
        elif cfg.scope_budget():
            budget = cfg.scope_budget()
            capacity = cfg.scope_samples()
            free = available_ram()
            if free is not None and budget > free + st.reserved_bytes() - RAM_SPARE:
                QMessageBox.warning(self, "Scope memory",
                                    f"{si(free, 'B', 3)} of RAM are free: not enough for "
                                    f"{cfg.scope_mb:,} MB of scope memory. Choose a smaller "
                                    "memory size.")
                return False
        QApplication.setOverrideCursor(Qt.WaitCursor)
        try:
            st.reset(len(cols), rate, cols, dtypes, capacity, budget, timed)
            if keep and timed:
                st.origin = time.time()         # cleared while running: t = 0 is now
        except MemoryError:
            QApplication.restoreOverrideCursor()
            QMessageBox.warning(self, "Scope memory", f"Cannot reserve {budget // MB:,} MB of "
                                "RAM. Choose a smaller memory size.")
            return False
        QApplication.restoreOverrideCursor()
        return True

    def _clear_store(self):
        """Empty the memory (keeps running / recording)."""
        st = self.store
        buf_dir = self.settings.get("buffer_dir") or None
        if buf_dir and os.path.normcase(os.path.dirname(st.dir)) != os.path.normcase(buf_dir) \
                and not self.running:
            try:
                new = SampleStore(1, buf_dir)
                st.close()
                self.store = st = new
            except OSError as ex:
                QMessageBox.warning(self, "Buffer folder", f"Cannot use {buf_dir}:\n{ex}")
        cols = self.cfg.enabled_channels() if not self.running else st.channels
        rate = self.cfg.sample_rate if not self.running else st.rate
        dtypes = store_dtypes(self.cfg) if not self.running else st.dtypes
        if not self._reset_store(self.cfg, cols, rate, dtypes, keep=self.running):
            return False
        if self.acq is not None:
            self.acq.store = st
        self.data_path = ""
        self.data_saved = True
        self.clear_alarms()
        self.clear_markers()
        self._alarm_reset()
        self.scope.t_left = 0.0
        self.scope.update_follow()
        self._config_changed()
        self.scope.update()
        return True

    def clear(self):
        st = self.store
        if st.count and not self.data_saved and st.held_duration() > 60 \
                and self.recorder is None:
            r = QMessageBox.question(
                self, "Clear",
                f"Delete {fmt_duration(st.held_duration())} of data that is not saved?",
                QMessageBox.Yes | QMessageBox.Cancel)
            if r != QMessageBox.Yes:
                return
        self._clear_store()
        if self.running:
            self._auto_pending = False

    # -- timers --
    def _tick(self):
        busy = self.math.busy()
        self.math.configure(self.cfg.math, self.cfg, self.store)
        self._trigger_tick()
        self._limit_tick()
        self._gap_tick()
        self._update_spectrum()
        self._update_xy()
        if self.running or (self.recorder is not None) or busy or \
                time.perf_counter() - self._trig_level_time < 2.0:
            self.scope.update()
        if self._math_auto and self.cfg.math.enabled and self.math.store.count and \
                not self.math.busy():
            self._math_auto = False
            self.auto_scale(MATH)
        if self.acq is not None and self.acq.error and self.running:
            err = self.acq.error
            self.stop()
            QMessageBox.critical(self, "Acquisition", err)

    def _disk_warnings(self):
        """[(free bytes, text)] for the drives the sample memory and the recording go to."""
        st = self.store
        rate = self._rate if st.timed else st.rate
        buffer_rate = rate * st.sample_bytes()
        if self.cfg.math.enabled:
            buffer_rate += rate * self.math.store.sample_bytes()
        uses = [] if st.capacity else [(st.dir, buffer_rate, "sample memory")]
        if self.recorder is not None:
            uses.append((os.path.dirname(os.path.abspath(self.recorder.path)),
                         rate * self.recorder.rec_dtype.itemsize, "recording"))
        drives = {}
        for path, per_second, what in uses:
            key = os.path.splitdrive(os.path.abspath(path))[0].lower() or "/"
            entry = drives.setdefault(key, [path, 0.0, []])
            entry[1] += per_second
            entry[2].append(what)
        out = []
        for path, per_second, what in drives.values():
            try:
                free = shutil.disk_usage(path).free
            except OSError:
                continue
            left = free / per_second if per_second else float("inf")
            if free < DISK_WARN or left < DISK_WARN_S:
                out.append((free, f"Disk nearly full ({' + '.join(what)}): {si(free, 'B', 3)} "
                                  f"free ≈ {fmt_left(left)} left, stops at "
                                  f"{si(DISK_STOP, 'B', 2)}"))
        return out

    def _update_warnings(self):
        """Is the input behind, are samples being lost, is a disk filling up?"""
        if not self.running or self.acq is None:
            self.warnings = []
            return
        acq, now = self.acq, time.perf_counter()
        cfg = acq.cfg
        lines = []
        if self._bad_windows >= 2:
            word = "slower" if self._rate < cfg.sample_rate else "faster"
            lines.append(f"Input is {word} than configured: {si(self._rate, 'S/s', 4)} of "
                         f"{si(cfg.sample_rate, 'S/s', 4)} — the time axis is not right")
        if acq.source_backlog > 0.25:
            lines.append(f"Reading falls behind: receive buffer / source "
                         f"{100 * acq.source_backlog:.0f} % behind — data may get lost")
        acq.source_backlog = 0.0            # the next value is the highest from now on
        if acq.queue_bytes > 32 << 20:
            lines.append(f"Processing falls behind: {si(acq.queue_bytes, 'B', 3)} waiting "
                         f"(data are discarded above "
                         f"{si(simplelog_process.QUEUE_LIMIT, 'B', 3)})")
        if acq.lost:
            lines.append(f"OVERLOAD: {acq.lost:,} samples discarded — " +
                         ("they are missing in the data" if cfg.timed else
                          "the time axis is shortened by them"))
        d = acq.decoder
        if not d.ascii and d.dropped_bytes > self._seen_dropped + 2 * d.frame_len \
                and now - self._started_at > 1.0:
            self._seen_dropped, self._drop_time = d.dropped_bytes, now
        if (cfg.fast or cfg.timed) and now - self._drop_time < 5.0:
            lines.append(f"Bytes are being lost: {d.dropped_bytes:,} skipped — check the "
                         "interface and the frame format")
        if now - self._disk_checked >= 2.0:
            self._disk_checked = now
            disks = self._disk_warnings()
            self._disk_lines = [text for _, text in disks]
            if any(free < DISK_STOP for free, _ in disks):
                text = "\n".join(self._disk_lines)
                if self.store.capacity:             # only the recording writes to disk
                    self._stop_recorder()
                    self._update_actions()
                    self._disk_lines = []
                    QMessageBox.warning(self, "Disk full", "The recording was stopped: the "
                                        "disk is nearly full. The scope keeps running.\n" + text)
                    return
                self.stop()
                QMessageBox.warning(self, "Disk full",
                                    "The acquisition was stopped: a disk is nearly full.\n" + text)
                return
        self.warnings = lines + self._disk_lines

    def _slow_tick(self):
        st = self.store
        if self.running and self.acq is not None:
            now = time.perf_counter()
            t0, n0 = self._rate_hist
            if now - t0 >= 1.0:
                # what the interface delivered, so a pause of the screen (saving) and the
                # catching up after it do not look like a wrong input rate
                self._rate = (self.acq.produced - n0) / (now - t0)
                self._rate_hist = (now, self.acq.produced)
                # two bad seconds in a row (not during the start; triggered input has no rate)
                if self.acq.cfg.trigger_mode == "off" and not self.acq.cfg.timed \
                        and now - self._started_at > 2.5:
                    off = (self._rate - self.acq.cfg.sample_rate) / self.acq.cfg.sample_rate
                    side = 0 if abs(off) <= 0.05 else (1 if off > 0 else -1)
                    same = side and side == self._bad_side
                    self._bad_windows = self._bad_windows + 1 if same else abs(side)
                    self._bad_side = side
            if st.timed:                # enough samples, or a few over some time
                ready = st.held >= 20 or (st.held >= 2 and st.held_duration() >= 2.0)
            else:
                ready = st.duration() >= min(0.3, self.scope.span())
            if self._auto_pending and ready:
                self._auto_pending = False
                self.auto_scale(None)
        self._update_warnings()
        self.st_samples.setText(f"Samples: {st.held:,}   "
                                f"Time: {fmt_duration(st.held_duration())}")
        if st.capacity:
            ram = st.reserved_bytes() + self.math.store.reserved_bytes()
            self.st_mem.setText(f"Scope memory: {st.budget // MB:,} MB, "
                                f"{100 * st.held / st.capacity:.0f} % filled")
            gone = f"{st.first:,} older samples are overwritten. " if st.first else ""
            length = "" if st.timed else f" ({fmt_length(st.capacity / st.rate)})"
            self.st_mem.setToolTip(f"Holds {st.capacity:,} samples{length}. {gone}"
                                   f"RAM in use: {ram / MB:,.0f} MB")
        else:
            self.st_mem.setText(f"Memory: {si(st.bytes_used(), 'B', 3)}")
            self.st_mem.setToolTip(f"{st.sample_bytes()} bytes per sample on disk; the zoom "
                                   f"overview uses {si(st.ram_used(), 'B', 3)} of RAM")
        if self.running and st.timed:
            text = f"Arriving: {self._rate:,.{0 if self._rate >= 100 else 1}f} samples/s"
            if st.count and st.origin is not None:
                quiet = time.time() - st.origin - st.duration()
                if quiet >= 2.0:
                    text += f"   last data {fmt_left(quiet) if quiet >= 90 else f'{quiet:.0f} s'} ago"
            self.st_rate.setText(text)
            self.st_rate.setStyleSheet("padding:0 8px;color:#aab2bd;")
            self.st_rate.setToolTip("Time stamp on arrival: each sample lies at the time at "
                                    "which it arrived.")
        elif self.running:
            cfg_rate = self.acq.cfg.sample_rate if self.acq else self.cfg.sample_rate
            dev = abs(self._rate - cfg_rate) / cfg_rate if cfg_rate and self._rate else 0
            col = "#ffc850" if dev > 0.05 else "#aab2bd"
            self.st_rate.setText(f"Measured: {self._rate:,.0f} S/s")
            self.st_rate.setStyleSheet(f"padding:0 8px;color:{col};")
            self.st_rate.setToolTip(f"Configured: {cfg_rate:g} S/s. The time axis uses the "
                                    "configured rate; a different measured rate means the "
                                    "device sends faster / slower.")
        if self.running:
            d = self.acq.decoder if self.acq else None
            if d is not None:
                lost = d.dropped_bytes if not d.ascii else d.bad_lines
                text = (f"{self.acq.source.describe()}   "
                        f"{'skipped bytes' if not d.ascii else 'bad lines'}: {lost:,}")
                if self.acq.timeouts:
                    text += f"   no reply: {self.acq.timeouts:,}"
                color = "#ffc850" if lost else "#aab2bd"
                tip = ""
                got = None if d.ascii else d.received_frame_len()
                if lost and got and got != d.frame_len:
                    tip = (f"The device sends {got} bytes per frame, but the configuration "
                           f"expects {d.frame_len} ({len(d.sync)} sync + "
                           f"{d.frame_len - len(d.sync) - len(getattr(d, 'end', b''))} data"
                           + (f" + {len(d.end)} end" if getattr(d, 'end', b'') else "") +
                           "). Check the channel types / sizes.")
                    text = f"\u26a0 Frame length: received {got}, configured {d.frame_len} bytes"
                    color = "#ff6060"
                    self.statusBar().showMessage(tip, 1000)
                self.st_link.setText(text)
                self.st_link.setToolTip(tip)
                self.st_link.setStyleSheet(f"padding:0 8px;color:{color};")
        else:
            self.st_rate.setText("Stopped")
            self.st_rate.setStyleSheet("padding:0 8px;color:#aab2bd;")
            self.st_link.setText("")
        if self.recorder is not None:
            self.st_rec.setText(f"● REC {os.path.basename(self.recorder.path)}  "
                                f"{si(self.recorder.bytes_written(), 'B', 3)}")
            self.st_rec.setStyleSheet("padding:0 8px;color:#ff6060;")
        else:
            self.st_rec.setText("")
        m = self.math
        if not self.cfg.math.enabled:
            self.panel.math_editor.set_status("")
        elif m.error:
            self.panel.math_editor.set_status(m.error)
        elif m.busy() and m.total > 200_000:
            self.panel.math_editor.set_status(f"Calculating {100 * m.done / m.total:.0f} %",
                                         "#aab2bd")
        else:
            self.panel.math_editor.set_status("")
        self._update_readout()
        self.update_measure()

    def _hover(self, idx):
        self._hover_idx = idx
        self._update_readout()

    def _update_readout(self):
        st = self.store
        if not st.count:
            for b in self.display.boxes:
                b.lbl_value.setText("—")
            return
        sc = self.scope
        t = None
        if sc.hover is not None and sc.grid_rect().contains(sc.hover):
            t = sc.x_to_time(sc.hover.x())                    # the view may scroll under the mouse
        if t is None or t < st.t_first() or t > sc.duration():
            i = held = st.count - 1
        else:
            i, held = st.nearest(t), st.held_index(t)     # held: for channels drawn as steps
        for b in self.display.boxes:
            b.lbl_value.setText("—")
        for ch in self.display_channels():
            v = self.value_at(ch, held if self.views[ch].steps else i)
            if np.isfinite(v):
                self.display.boxes[ch].lbl_value.setText(si(v, self.channel_cfg(ch).unit, 5))

    def _update_actions(self):
        run = self.running
        self.a_start.setText("Stop" if run else "Start")
        self.a_start.setIcon(icon("stop" if run else "start"))
        self.a_start.setToolTip("Stop the acquisition (Space)" if run else
                                "Start the acquisition (Space)")
        rec = self.recorder is not None
        self.a_record.setText("Stop Rec." if rec else "Record")
        if self.btn_record is not None:
            self.btn_record.setStyleSheet(
                "QToolButton{background:#5a1c1e;border:1px solid #ff3b3b;}" if rec else "")
        for a in (self.a_open_data, self.a_open_cfg, self.a_new_cfg):
            a.setEnabled(not run)
        self.a_save_data.setEnabled(not run or bool(self.store.capacity))

    def _update_title(self):
        name = os.path.basename(self.data_path or self.config_path) or "untitled"
        self.setWindowTitle(f"{APP_NAME} {APP_VERSION} — {name}")

    # -- files --
    def _last_dir(self, key="last_dir"):
        return self.settings.get(key) or APP_DIR

    def new_config(self):
        self.config_path = ""
        self.panel.math_editor.set_math(MathConfig())
        self.panel.set_config(SignalConfig())
        self._update_title()

    def open_config(self, path=None):
        if self.running:
            return
        if not path:
            path, _ = QFileDialog.getOpenFileName(self, "Open configuration", self._last_dir(),
                                                  "SimpleLog configuration (*.slcfg *.json)")
        if not path:
            return
        try:
            cfg = SignalConfig.load(path)
            with open(path, "r", encoding="utf-8") as f:
                extra = json.load(f)
        except (OSError, ValueError, TypeError, KeyError) as ex:
            QMessageBox.critical(self, "Open configuration", f"Cannot read {path}:\n{ex}")
            return
        self.settings["last_dir"] = os.path.dirname(path)
        self.config_path = path
        self.panel.math_editor.set_math(cfg.math)
        self.panel.set_config(cfg)
        mi = int(extra.get("math_index", OLD_MATH))     # 4: saved with 4 channels
        display = extra.get("display", [])
        for i, v in enumerate(display[:mi + 1]):
            j = remap_channel(i, mi)
            try:
                self.views[j] = ChannelView(**v)
                self.display.boxes[j].set_view(self.views[j])
            except TypeError:
                pass
        self._update_title()
        self.statusBar().showMessage(f"Configuration loaded: {path}", 5000)

    def save_config(self, save_as=False):
        path = self.config_path
        if save_as or not path:
            path, _ = QFileDialog.getSaveFileName(
                self, "Save configuration", os.path.join(self._last_dir(), "signal.slcfg"),
                "SimpleLog configuration (*.slcfg)")
            if not path:
                return
        try:
            self.cfg.save(path)
            with open(path, "r", encoding="utf-8") as f:
                d = json.load(f)
            d["display"] = [asdict(v) for v in self.views]
            d["math_index"] = MATH
            with open(path, "w", encoding="utf-8") as f:
                json.dump(d, f, indent=2)
        except OSError as ex:
            QMessageBox.critical(self, "Save configuration", f"Cannot write {path}:\n{ex}")
            return
        self.settings["last_dir"] = os.path.dirname(path)
        self.config_path = path
        self._update_title()
        self.statusBar().showMessage(f"Configuration saved: {path}", 5000)

    def _progress(self, title):
        dlg = QProgressDialog(title, None, 0, 100, self)
        dlg.setWindowModality(Qt.WindowModal)
        dlg.setMinimumDuration(300)
        dlg.setAutoClose(True)

        def step(v):
            dlg.setValue(v)
            QApplication.processEvents()
        return dlg, step

    def open_data(self, path=None):
        if self.running:
            return
        if not path:
            path, _ = QFileDialog.getOpenFileName(self, "Open data", self.recording_dir(),
                                                  "SimpleLog recording (*.slog)")
        if not path:
            return
        st = self.store
        if st.count and not self.data_saved:
            r = QMessageBox.question(self, "Open data",
                                     "Replace the data in memory (not saved)?",
                                     QMessageBox.Yes | QMessageBox.Cancel)
            if r != QMessageBox.Yes:
                return
        dlg, step = self._progress("Loading recording…")
        try:
            cfg, meta = read_recording(path, st, step)
        except (OSError, ValueError) as ex:
            dlg.close()
            QMessageBox.critical(self, "Open data", f"Cannot read {path}:\n{ex}")
            return
        dlg.close()
        self._load_events(meta.get("events") or {})
        # keep the interface settings, take channels and sample rate from the file
        cur = self.panel.config()
        cur.channels = cfg.channels
        cur.time_base = cfg.time_base
        if not st.timed:
            cur.sample_rate = st.rate
        for i, ch in enumerate(cur.channels):
            ch.enabled = i in st.channels
        cur.encoding, cur.sync_hex, cur.byte_order, cur.delimiter = \
            cfg.encoding, cfg.sync_hex, cfg.byte_order, cfg.delimiter
        cur.end_hex = cfg.end_hex
        cur.byte_aligned = cfg.byte_aligned
        if cfg.math.enabled:
            self.panel.math_editor.set_math(cfg.math)
        self.panel.set_config(cur)
        self.data_path = path
        self.data_saved = True
        self.scope.fit_all()
        self.auto_scale(None)
        self._update_title()
        self.statusBar().showMessage(
            f"Loaded {path}: {st.count:,} samples, {fmt_duration(st.duration())}, "
            f"recorded {meta.get('started', '?')}", 10000)

    def cursor_range(self, st):
        """[a, b) of the samples of st from T1 to T2 and a text "(12.5 ms)", or None while
        the time cursors are off."""
        if not self.cursors.t_on:
            return None
        t0, t1 = sorted(self.cursors.t)
        a, b = st.index_range(t0, t1)
        a, b = max(a, st.first), min(b, st.count)
        return a, max(a, b), f"({si(t1 - t0, 's', 4)})"

    def _frozen(self, store):
        """What to save or export: a running ring buffer overwrites itself, so a copy of what
        it holds at this moment; else the store itself."""
        return store.snapshot() if self.running and store.capacity else store

    def save_data(self):
        if not self.store.count:
            QMessageBox.information(self, "Save data", "There is no data in memory.")
            return
        if self.running and not self.store.capacity:
            return
        running = self.running
        try:
            st = self._frozen(self.store)           # before the dialog: what is on screen now
        except MemoryError:
            QMessageBox.warning(self, "Save data", "Not enough free RAM for a copy of the "
                                "scope memory. Stop the acquisition, then save.")
            return
        a, b = st.first, st.count
        cur = self.cursor_range(st)
        if cur is not None:                     # the time cursors are on: which part?
            left, span = self.scope.t_left, self.scope.span()
            va, vb = st.index_range(left, left + span)
            dlg = ExportDialog(self, "Save data", st.held, max(0, vb - va),
                               st.rec_dtype.itemsize, cur[1] - cur[0], cur[2])
            if dlg.exec_() != QDialog.Accepted:
                return
            if dlg.rb_vis.isChecked():
                a, b = max(va, st.first), min(vb, st.count)
            elif dlg.rb_cur.isChecked():
                a, b = cur[0], cur[1]
        whole = (a, b) == (st.first, st.count)
        path, _ = QFileDialog.getSaveFileName(
            self, "Save data", os.path.join(self.recording_dir(),
                                            f"SimpleLog_{datetime.datetime.now():%Y%m%d_%H%M%S}.slog"),
            "SimpleLog recording (*.slog)")
        if not path:
            return
        dlg, step = self._progress("Saving data…")
        try:
            write_recording(path, st, self.cfg, a, b, progress=step,
                            events=self.events_payload())
        except OSError as ex:
            dlg.close()
            QMessageBox.critical(self, "Save data", f"Cannot write {path}:\n{ex}")
            return
        dlg.close()
        if not running and whole:       # a running scope has newer data already; a part
            self.data_path = path       # leaves the rest unsaved
            self.data_saved = True
            self._update_title()
        length = st.time_of(b - 1) - st.time_of(a) if b > a else 0.0
        self.statusBar().showMessage(
            f"Data saved: {path} ({b - a:,} samples, {fmt_length(length)})", 8000)

    def export_csv(self):
        st = self.store
        if not st.count:
            QMessageBox.information(self, "Export CSV", "There is no data in memory.")
            return
        left, span = self.scope.t_left, self.scope.span()
        extra = 1 if self.cfg.math.enabled else 0
        math_store = self.math.store if extra else None
        try:
            if math_store is not None:
                math_store = self._frozen(math_store)
            st = self._frozen(st)
        except MemoryError:
            QMessageBox.warning(self, "Export CSV", "Not enough free RAM for a copy of the "
                                "scope memory. Stop the acquisition, then export.")
            return
        a, b = st.index_range(left, left + span)
        cur = self.cursor_range(st)
        columns = st.nch + 1 + extra + (2 if st.timed else 0)     # about 24 bytes: date time
        dlg = ExportDialog(self, "Export CSV", st.held, max(0, b - a), 12 * columns,
                           None if cur is None else cur[1] - cur[0],
                           "" if cur is None else cur[2])
        if dlg.exec_() != QDialog.Accepted:
            return
        if dlg.rb_all.isChecked():
            a, b = st.first, st.count
        elif dlg.rb_cur.isChecked():
            a, b = cur[0], cur[1]
        if b - a > 5_000_000:
            size = (b - a) * 12 * columns
            r = QMessageBox.question(
                self, "Export CSV", f"{b - a:,} rows make a CSV file of about "
                f"{si(size, 'B', 3)} and take about {fmt_left((b - a) / 150_000)}. Continue?",
                QMessageBox.Yes | QMessageBox.Cancel)
            if r != QMessageBox.Yes:
                return
        path, _ = QFileDialog.getSaveFileName(
            self, "Export CSV", os.path.join(self._last_dir("csv_dir"), "simplelog.csv"),
            "CSV (*.csv)")
        if not path:
            return
        self.settings["csv_dir"] = os.path.dirname(path)
        pd, step = self._progress("Exporting CSV…")
        try:
            if self.math.busy():
                self.statusBar().showMessage("The math channel is still being calculated: its "
                                             "column stays empty where it is not ready.", 8000)
            write_csv(path, st, self.cfg, a, b, step, math_store, self.csv_events(st, a, b))
        except OSError as ex:
            pd.close()
            QMessageBox.critical(self, "Export CSV", f"Cannot write {path}:\n{ex}")
            return
        pd.close()
        self.statusBar().showMessage(f"Exported {b - a:,} samples to {path}", 8000)

    def edit_settings(self):
        dlg = SettingsDialog(self, self.settings)
        if dlg.exec_() == QDialog.Accepted:
            self.settings["recording_dir"] = dlg.ed_rec.text().strip()
            self.settings["buffer_dir"] = dlg.ed_buf.text().strip()
            self.settings["screenshot_dir"] = dlg.ed_shot.text().strip()
            self.panel.buffer_dir = self.settings["buffer_dir"]
            self.settings["auto_scale_start"] = dlg.chk_auto.isChecked()
            self._save_settings()

    def screenshot_dir(self):
        return self.settings.get("screenshot_dir") or self.recording_dir()

    def screenshot(self):
        """The scope screen as a JPG in the screenshot folder: yymmdd_simplelog_001.jpg, the
        number one higher than the highest of that day already there."""
        d = self.screenshot_dir()
        try:
            os.makedirs(d, exist_ok=True)
            prefix = datetime.datetime.now().strftime("%y%m%d") + "_simplelog_"
            pat = re.compile(re.escape(prefix) + r"(\d+)\.jpg$", re.IGNORECASE)
            nums = [int(m.group(1)) for m in map(pat.match, os.listdir(d)) if m]
            path = os.path.join(d, f"{prefix}{max(nums, default=0) + 1:03d}.jpg")
            # without the hover box and the warning box ("Input is slower …")
            sv, xv = self.spectrum.view, self.xy.view
            hover, self.scope.hover = self.scope.hover, None
            s_hover, sv.hover = sv.hover, None
            x_hover, xv.hover = xv.hover, None
            x_time, self.xy_hover_t = self.xy_hover_t, None
            warnings, self.warnings = self.warnings, []
            try:
                if self.spectrum.isVisible():
                    widget = self.split
                elif self.xy.isVisible():
                    widget = self.split_top
                else:
                    widget = self.scope
                picture = widget.grab()
            finally:
                self.scope.hover = hover
                sv.hover = s_hover
                xv.hover = x_hover
                self.xy_hover_t = x_time
                self.warnings = warnings
            if not save_jpg(picture.toImage(), path):
                raise OSError("the picture could not be written")
        except OSError as ex:
            QMessageBox.critical(self, "Screenshot", f"Cannot save the screenshot in {d}:\n{ex}")
            return None
        self.statusBar().showMessage(f"Screenshot saved: {path}", 8000)
        return path

    def open_recording_folder(self):
        d = self.recording_dir()
        os.makedirs(d, exist_ok=True)
        from PyQt5.QtGui import QDesktopServices
        from PyQt5.QtCore import QUrl
        QDesktopServices.openUrl(QUrl.fromLocalFile(d))

    def about(self):
        versions = [f"Python {sys.version.split()[0]}", f"Qt {QT_VERSION_STR} / PyQt {PYQT_VERSION_STR}",
                    f"numpy {np.__version__}"]
        if qt_modern_style is not None:
            versions.append(f"qt-modern-style {getattr(qt_modern_style, '__version__', '?')}")
        versions.append("pyserial " + (getattr(sources.serial, "__version__", "?") if sources.serial
                                       else "not installed"))
        ft = sources._load_ftd2xx()
        versions.append("ftd2xx " + ("available" if ft else "not available"))
        QMessageBox.about(
            self, "About SimpleLog",
            f"<h3>{APP_NAME} {APP_VERSION}</h3>"
            "<p>Data logger with an oscilloscope style screen: up to 8 channels from COM ports "
            "or the FTDI D2XX driver, up to 1 MS/s, with a long record on disk or a scope "
            "ring buffer in RAM, at a fixed sample rate or time stamped on arrival.</p>"
            f"<p style='color:#aab2bd'>{'<br>'.join(html.escape(v) for v in versions)}</p>")

    # -- close --
    def closeEvent(self, e):
        if self.running:
            self.stop()
        if self.store.count and not self.data_saved and self.store.held_duration() > 60:
            r = QMessageBox.question(
                self, "Exit", f"{fmt_duration(self.store.held_duration())} of data in memory are not "
                "saved. Exit anyway?", QMessageBox.Yes | QMessageBox.Cancel)
            if r != QMessageBox.Yes:
                e.ignore()
                return
        self._save_settings()
        self.timer.stop()               # nothing may read the memory once it is closed
        self.slow_timer.stop()
        self.math.close()
        self.store.close()
        e.accept()


def main():
    multiprocessing.freeze_support()        # the acquisition process in the built .exe
    sys.excepthook = _excepthook
    if sys_platform.system() == "Windows":
        try:
            ctypes.windll.shell32.SetCurrentProcessExplicitAppUserModelID("SimpleLog.App")
        except Exception:
            pass
    app = QApplication(sys.argv)
    app.setStyle("Fusion")
    apply_dark_theme(app)
    if sys_platform.system() == "Windows":
        app._dark_title_bar_filter = _DarkTitleBarFilter(app)
        app.installEventFilter(app._dark_title_bar_filter)
    app._decimal_filter = _DecimalPointFilter(app)
    app.installEventFilter(app._decimal_filter)
    win = MainWindow()
    win.show()
    for arg in sys.argv[1:]:
        if arg.lower().endswith(".slog"):
            win.open_data(arg)
        elif arg.lower().endswith((".slcfg", ".json")):
            win.open_config(arg)
    sys.exit(app.exec_())


if __name__ == "__main__":
    main()
