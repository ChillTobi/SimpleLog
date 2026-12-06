# SimpleLog
SimpleLog is a data logger with an oscilloscope style screen, built in the style of SimpleCAD.
It reads up to 8 channels from a COM port or the FTDI D2XX driver and shows them like an
oscilloscope (CH1 yellow, CH2 blue, CH3 green, CH4 red, CH5 orange, CH6 cyan, CH7 pink, CH8 lime;
the math channel violet). Unlike an oscilloscope, the memory is not
limited to one screen: the data start at t = 0 and every sample is kept until **Clear**.

## Features
- **Sources**: COM port (pyserial), FTDI D2XX (UART, 245 FIFO, 245 synchronous FIFO), and a demo generator that needs no hardware (for debugging; listed only when SimpleLog is started with `--demo`)
- **Frame format**: binary frames (optional sync and end bytes, little / big endian) or ASCII text lines (values separated by comma, semicolon, tab or space; each line ends with a line feed or the **End bytes**, e.g. `3B` for `12.5;`)
- **Sample rate**: up to 1 MS/s (1 µs steps); see *High sample rates*. The time axis is sample index ÷ rate, and the status bar shows the measured rate
- **Time stamp on arrival**: instead of a fixed sample rate, every sample is added with the time at which it arrived (see *Time base*)
- **Channels**: enable, name and unit (e.g. *Motor current*, *A*: shown on the screen, in the read-outs and in the CSV header), data type `int` / `uint` (any size from 1 to 64 bit) / `float` / `double`, gain and offset (`value = raw × gain + offset`)
- **Memory**, two kinds: a **long record** on disk, limited only by free disk space, or a **scope** ring buffer in RAM (see *Memory*). Every value is stored in its own size (8 bit data take 1 byte). Any zoom level draws in a few milliseconds
- **Controls**: Start / Stop, Record (.slog file), Clear, Fit all, Follow, Auto scale, zoom in / out
- **Analysis**: cursors, automatic measurements, a scope-style signal trigger, limit alarms, a spectrum (FFT) view and XY mode (one channel against another)
- **Markers**: numbered event markers with a note (`M`), saved with the data and listed in the CSV export
- **Reference traces**: freeze the screen or load a recording, shown pale behind the live traces for comparison
- **Files**: signal configuration (.slcfg, JSON, includes the display scales), recordings (.slog), CSV export (all data, the visible range or T1 … T2)

## Screen
| Action | Mouse / key |
|---|---|
| Zoom the timeline (around the cursor; 1 µs … 20 s per division in 1-2-5 steps, then 30 s, 1, 2, 5, 10, 20, 30 min, 1, 2, 3, 6, 12, 24 h) | mouse wheel, `+` / `-` |
| Move along the timeline | drag, Shift + wheel (one division) |
| Time cursors · voltage cursors (drag the lines) | `C` · `V` |
| Zoom to a selected time range | right-drag (or Ctrl + drag) across the screen, Esc cancels |
| Jump to a position | click / drag in the bar above the screen |
| Show all data | double-click, `Home` |
| Follow the newest data | `End` (dragging back in time pauses it) |
| Move a channel vertically | drag its marker at the left edge |
| Change a channel's V/div (1-2-5 steps) | wheel on its label below the screen or on its marker, or the **Scale** field. The trace stays in place, and an off-screen trace is brought to the centre |
| Interpolation of a channel: linear (straight lines between the samples) or steps (each value held until the next sample, for digital signals) | the small trace button next to the channel's name in the Channels dock. It matters when single samples are visible; zoomed out, every pixel column shows the samples' min … max either way |
| Screenshot of the screen (JPG at full quality in the screenshot folder, see *Edit → Settings*; it defaults to the recording folder: `yymmdd_simplelog_001.jpg`, `002`, … numbered per day) | **Screenshot** button, `P` |
| Start / Stop · Record · Clear | `Space` · `R` · `Ctrl+Del` |
| Auto scale (each channel in its own band) | `A` |
| Signal trigger: single sweep (wait for one trigger, show it, stop) | `S` or **Single** in the Scope trigger box |
| Trigger level | drag its marker at the right edge of the screen, or the **Level** field |
| Spectrum below the screen on / off | `F` or **Spectrum** |
| XY right of the screen on / off | `X` or **XY** |
| Previous · next alarm (centred on the screen) | `Shift+N` · `N`, or the arrows in the Limits box |
| Set a marker with a note · edit or delete it | `M` or **Marker** · double-click its flag, or its line in the Markers box |

Hovering over the screen shows the time and the value of every channel at the cursor: the
nearest sample, or for a channel drawn as steps, the value held at the cursor (the last sample
before it).

## Cursors
- **Time (T1 / T2):** the cursors sit on the sample grid. The Cursors box shows t, Δt, 1/Δt and every shown channel's value at T1 and T2 with its difference.
- **Voltage (V1 / V2):** these belong to one channel (**V source**) and use its unit. They stay on the signal when the scale or position changes.

An off-screen cursor shows its label at the edge, pointing the way. **Place in view** brings the cursors back.

**Saving a part:** while the time cursors are on, **Export CSV** and **Save Data As** offer
*T1 – T2* (chosen first) besides *All data* and *Visible range*, with its length, sample count and
size. That cuts one event out of a long recording. The CSV keeps the times of the screen; the
.slog file starts at t = 0 at T1, like a recording. Both hold only the markers and alarm marks
within the range. Saving a part leaves the data in memory marked as not saved. With the cursors
off, **Save Data As** saves everything without asking, as before.

## Measurements
The **Measurements** panel below the screen (collapsible with its arrow) has one row per shown channel (with more than 4 channels in two columns when the window is wide enough) and measures over the screen, or
between T1 and T2 while the time cursors are on. **Values** chooses what is shown: Min, Max, Pk-pk,
Mean, RMS, AC RMS (without the mean), Freq, Period and Duty + (time above the middle level).
Frequency, period and duty use the crossings of the middle between min and max, with a hysteresis
of 10 % of pk-pk, averaged over all whole periods in the range. With time stamps, every sample
counts for the time until the next one. A range of more than 524,288 samples is measured on 32
evenly spread parts of it; the values are then marked ≈.

## Signal trigger
The **Scope trigger** box in the Channels dock places the screen at a level crossing of one channel
(Source, Edge rising / falling, Level in the channel's unit). **Position** is where the trigger
point lies on the screen: 0 % left edge, 50 % centre. While the trigger is on, an orange flag **T**
at the top marks the trigger point, and a flag **T** in the source channel's colour at the right edge
marks the level (an arrow at the top / bottom when the level is off the screen; a dashed line
while it is dragged or just changed). The badge next to RUN shows the state (WAIT, TRIG'D, AUTO).

| Mode | Screen |
|---|---|
| Off | runs along with the data (Follow) |
| Auto | the newest complete sweep; without a trigger for 1 s (or 1.2 screens) it runs along |
| Normal | the newest complete sweep, held until the next trigger |
| Single | one sweep, then the acquisition stops. While recording, only the screen holds and the recording goes on |

The trigger only arranges the screen: every sample is still stored and recorded. It is not the
*Trigger (byte sent to the device)* of the signal configuration, which requests frames.

## Limit alarms
The **Limits** box in the Channels dock gives every channel (MATH too) an **Upper** and a
**Lower** limit; **Channel** chooses whose limits the box shows. An enabled limit is drawn as a
dashed line in the channel's colour, named at the right end.

While the acquisition runs, every new sample is checked. When a channel rises above its upper
limit or falls below its lower limit, the time is marked: a red line with a triangle at the
bottom of the screen and a red tick in the bar above it. The badge **ALARM n** next to RUN counts
the alarms, and the box shows the last one. Hovering over a mark shows its channel, value and
limit. A hysteresis of 0.05 divisions keeps noise at the limit from giving a burst of alarms,
and a signal that is already beyond a limit when the acquisition starts gives one alarm at once.

**Action** says what an alarm does besides marking: *Mark only*, *Start recording* (when none is
running), *Stop recording* or *Stop acquisition*. The arrows step through the alarms, and
**Clear** removes the marks. Clearing the data removes them too. The marks are saved in the .slog
file with the markers and listed in the CSV export (see *Markers*). A recording started by an
alarm begins at the alarm, without the samples before it.

## Gap check
With a fixed sample rate the time axis comes from counting samples, so a sample lost on the way
(a buffer overflow in the device, a lost USB packet) cannot be seen by itself: everything after it
just appears too early. A **frame counter** makes it visible: let the device send a channel that
goes up by 1 in every frame, and choose it under **Gap check** in the Channels group of the
signal configuration.

While the acquisition runs, every new value of that channel is compared with the one before.
Where it does not go up by exactly 1, the time is marked in amber, like an alarm: *CH1 Counter
gap: 7 samples missing after counter 203*; the status bar adds how much too early the later
samples appear (7 missing at 1 kS/s: 7 ms). A counter that repeats or goes back is marked too.
An integer counter may wrap around at its bit size (255 → 0 with `uint8`, 127 → −128 with `int8`),
so an 8-bit counter is enough; float values and ASCII lines are compared without wrapping.

**Stop on a gap** (next to the field, on by default) stops the acquisition at the first gap; a
running recording ends with it, with the gap mark in the file. Off, gaps are only marked.

Gap marks are counted in the **ALARM** badge and the Limits box, reached with `N` / `Shift+N`,
saved in the .slog file and written to the CSV `events` column as `GAP …`. The limits' **Action**
does not apply to them. The first sample after
**Start** is not compared with the last one before it. The demo generator sends a counter on the
chosen channel (above 10 kS/s it runs on without a jump only up to 8 bit).

## Channel names
Each channel's name and unit are set in its row of the signal configuration (the field next to
CH1 … CH8; the math channel has its own; a channel that is off shows only this row). The name appears with the channel's number wherever the
channel is shown: in the Channels dock, below the screen, in the value read-out under the mouse,
the measurements, on limit lines, in alarm texts and with the spectrum's peak. The CSV header
uses `name [unit]`. A long name is cut in the narrow Channels dock; its tooltip shows it whole.

## Markers
**Marker** (`M`, or **Add** in the Markers box of the Channels dock) sets a numbered marker
(M1, M2, …) and asks for a short note, for example *load switched on*. While running, it marks the
newest data. While stopped, it marks the time under the mouse, or the middle of the screen when
the mouse is not on it. A marker is a dashed line with its flag and note at the top of the
screen, and a light tick in the bar above it. The Markers box lists all markers by time: click one
to bring it to the middle of the screen, double-click to edit the note, `Del` to delete it.
Double-clicking a flag on the screen also edits it.

Markers and alarm marks belong to the data in memory. **Clear** and a new acquisition remove
them. They are saved in the .slog file, by **Save Data As** and by a recording (those within
its time), and come back with **Open Data**. **Export CSV** adds a last column `events`:
in the row of the sample nearest to each marker or alarm it holds `M3 load switched on` or
`ALARM CH2 Motor current 2.31 A > 2 A` (several in one row joined by ` | `, quoted when needed).
The column is only there when there are markers or alarms.

## Spectrum
**Spectrum** (`F`) opens a pane below the screen with the amplitude spectrum (FFT) of one channel
(**Source**). It covers the screen, or T1 … T2 while the time cursors are on, like the
measurements, and follows the data while running. Drag the border above it to change its height.

- **Window**: Rectangular, Hann, Hamming, Blackman-Harris or Flat top (exact amplitudes even between two lines)
- **Scale**: dB (20 log10 of the amplitude, 0 dB = 1 unit, e.g. dBV) or Linear (in the channel's unit). A sine of amplitude A shows a line of height A
- **Log f**: logarithmic frequency axis
- **Remove mean**: no DC line

The highest line above DC is marked and named (**Peak**), its frequency refined between the
lines. Hovering shows frequency and amplitude, the wheel zooms the frequency axis, dragging moves
along it, and a double-click shows all frequencies. Up to 1,048,576 samples are transformed in
one piece; a longer range is the average of 16 evenly spread parts (with a coarser Δf). Time
stamped samples are resampled at their mean rate first. A screenshot includes the spectrum
while it is shown.

## XY mode
**XY** (`X`) opens a pane right of the screen that draws one channel (**X**) against another
(**Y**): Lissajous figures, I/V curves, hysteresis loops, or any "this against that". Like the
spectrum, it covers the screen, or T1 … T2 while the time cursors are on, and follows the data
while running. Drag the border left of it to change its width.

- **Draw**: *Lines* joins the samples in time order, older ones paler, the newest marked with a dot. *Dots* draws every sample as a point, brighter where many fall on the same place. *Auto* uses lines up to 20,000 samples and dots above
- The axes fit the data on round steps and stay while the data stay inside them. The wheel zooms (Shift + wheel only X, Ctrl + wheel only Y), dragging moves, and a double-click fits the data again
- Hovering near a point shows its time and both values, and a dashed line **XY** marks that time on the screen

Up to 262,144 samples are drawn; a longer range is shown by 16 evenly spread parts. With the math
channel as X or Y, its values are taken at the times of the other channel. A screenshot includes
the XY pane while it is shown.

## Reference traces
The **References** box in the Channels dock keeps up to 4 references (R1, R2, …) for comparison:
before and after a change in the circuit, a good unit against the one under test, today against
yesterday's recording. A reference is drawn pale in its channel's colour behind the live traces,
with the same scale and position as the channel, and is named where it enters the screen.

- **Freeze** (or *View → Freeze Reference*) copies the shown channels of the screen, or of T1 … T2 while the time cursors are on
- **Load** (or *View → Load Reference*) takes all channels of a .slog recording
- The tick in the list shows or hides a reference, **Delete** or `Del` removes the selected one
- **Shift** moves the selected reference in time (+: later)
- **Fixed on the screen**: on, the reference stays at its place on the screen while the time axis moves; its time counts from the trigger point (**Position** in the Scope trigger box), so it lines up with triggered sweeps. Off, it stays at its time on the time axis. A reference frozen while running starts fixed on the screen; one frozen while stopped, or loaded, starts on the time axis. Switching it keeps the reference where it is

Hovering shows the references' values with the live ones. Up to 400,000 points per reference are
kept with every sample; a longer range is kept as the min / max of 200,000 columns (exact down to
that zoom). References stay over **Clear**, a new acquisition and **Open Data**, but are not
saved: they are gone when SimpleLog is closed. To keep one, save the data it came from.

## Math channel
The violet channel **M** is set up below the channels in the Signal configuration dock:

- **Arithmetic:** `A + B`, `A − B`, `A × B` or `A ÷ B`. A is a channel, and B is a channel or a constant.
- **Filter:** Butterworth low-pass or high-pass of A, 1st, 2nd or 4th order (the 4th order runs as two 2nd-order sections), with a cut-off frequency in Hz below half the sample rate.

The result is multiplied by its **gain** and its **offset** is added. A and B use the scaled values of the
channels, so their gain and offset are included. M is calculated in the background from all data
in memory and is recalculated when its definition or a source channel's gain / offset changes.
It is included in the CSV export, but not in recordings: a recording stores the definition, and M is
calculated again when the recording is opened. The filters need scipy.

## Time base
Choose it under *Signal configuration → Sampling → Time base*.

- **Fixed sample rate** (default): the device sends at a steady rate, and sample n lies at n ÷ rate.
- **Time stamp on arrival**: the sample rate isn't used. Every sample is added as it arrives,
  with the time at which it arrived. Data may come at any time: irregularly, in bursts or with long
  pauses, and they appear on the screen as they happened.

With time stamps:
- **t = 0** is the moment the interface opened, or the moment you pressed Clear. A new run after
  Stop goes on along the same time axis, so the pause stays visible.
- While running, the time axis runs on with the clock, even when no data arrive. The status bar
  shows how many samples per second arrive and how long ago the last data came.
- Hovering over the screen also shows the **time of day** of the sample.
- A sample's time is when the PC read its last byte. Driver buffers make it a little late and
  uneven: a few ms with a COM port, up to the latency timer with FTDI (set it low, e.g. 1–2 ms).
  Several samples read in one piece get the same time.
- No size limit per channel and no sample rate checks. ASCII lines and *Every frame* triggering
  work; with *Every frame*, the next trigger is sent as soon as the reply arrives.
- **Math channel:** `+`, `−`, `×`, `÷` work. The **filters don't**, because they need a fixed sample rate.
- **Memory:** each sample takes 8 more bytes for its time. The panel shows the record length in
  samples, and how long that is at 10 and 1000 samples per second.
- **Files:** `.slog` recordings keep the time stamps (`SLOG0003`). The CSV export adds a first
  column with the date and time of arrival (to the µs).
- The interface is read in a **separate process**, so screen updates can't delay the time stamps.
- The **Demo generator** sends at irregular times in this mode: usually one sample every
  20–150 ms, sometimes a burst, sometimes a pause of 1–2 s.

## Binary frame
**Value layout** (Frame format) sets how the values follow each other:

- **Bit packed** (default): values follow each other bit by bit, and the frame ends on a whole byte (5 bit + 3 bit = 1 byte, 2 × 12 bit = 3 bytes). With **little endian**, each byte fills from bit 0, so CH1 uses bits 4…0 and CH2 bits 7…5 (like the first two members of a C bit field on a little-endian MCU). With **big endian**, it fills from bit 7, so CH1 uses bits 7…3 and CH2 bits 2…0.
- **Byte aligned:** each value takes whole bytes of its own (12 bit = 2 bytes) with its bits right-aligned. The unused upper bits are ignored, and `int` is sign-extended from its highest used bit.

For sizes that are whole bytes (8, 16, 32 …), both layouts are identical. For other sizes, the Frame format box shows where each channel sits.

```
[sync bytes] [CH1 value] [CH2 value] … [end bytes] (enabled channels only, in channel order)
```
Example: sync `AA 55`, CH1 `int` 16 bit, CH2 `float`, little endian → `AA 55 lo hi f0 f1 f2 f3` (8 bytes).

**Sync bytes** go in front of every frame and **end bytes** behind it (both optional, hex, e.g.
end `3B` for a `;` or `0D 0A` for CR LF). Example: a device sending a `uint32` and a `;` →
sync empty, end `3B`, CH1 `uint` 32 bit: `v0 v1 v2 v3 3B` (5 bytes).

- With sync bytes only, a frame is accepted when the next frame also starts with them, or when the line goes quiet right after it.
- With end bytes, a frame's own end bytes confirm it, so it is taken at once (once the first two frames have confirmed the frame grid). Without sync bytes, the end bytes show where the frames are: the frame before the first one received is dropped (the decoder cannot know where it began).
- With **ASCII text lines**, the end bytes are what ends a line (empty: a line feed, a CR before it is ignored). Example: `12.5;-3;` with end `3B` gives 2 samples of 1 channel; `1,2;3,4;` with delimiter comma gives 2 samples of 2 channels. With more than one channel the line end must differ from the delimiter.
- After lost bytes the decoder finds the frame grid again, and the skipped bytes are counted in the status bar. A marker of one byte can also occur inside the values; a frame is only taken where the marker sits in every frame, so a wrong grid is soon left, but two marker bytes (or sync and end) are safer.

## Trigger (request / reply devices)
| Mode | Behaviour |
|---|---|
| Off | the device sends on its own |
| Manual | one trigger byte per click on **Send trigger now** (or `T`) |
| Every frame | one trigger byte per frame, paced to the sample rate. The next one is sent after the reply arrives, or is repeated after 0.25 s of silence ("no reply" in the status bar) |

With **Every frame**, the device may be slower than the configured sample rate. The time axis still
uses the configured rate, so set it no higher than the *Measured* rate in the status bar.

If the channel sizes don't match what the device sends, the status bar shows
**Frame length: received N, configured M bytes** (this check needs sync bytes).

## Memory
Choose it under *Signal configuration → Sampling → Memory*. The panel shows the record length for
the current sample rate, channels and math channel.

**Long record (on disk)**, the default: every sample is kept until you press Clear. The size limits
under *High sample rates* apply.

**Scope (ring buffer in RAM)**, like the memory of an oscilloscope:
- *Memory size* (16 … 8192 MB, default **256 MB**; 1 MB = 1024² bytes) is reserved when you press
  Start. It holds the samples, the zoom overview and, when on, the math channel.
- Once it is full, **new samples overwrite the oldest**. The time axis keeps counting; you can move
  between the oldest and the newest sample held. Stop to examine the data.
- **Keeping data:** *File → Save Data As* saves what the buffer holds, as a `.slog` file. It works
  when stopped and while running (it saves the content at the moment you choose it; this briefly
  needs the same amount of RAM again). *Export CSV* works the same way. **Record** writes every
  sample from that moment on to disk, however long it takes.
- No size limit per channel: 4 × 32 bit (or 4 × 64 bit) at 1 MS/s works.
- The math channel switched on during a run comes **on top** of the memory size. It becomes part
  of it after Clear while stopped, or when a new acquisition starts with empty memory, which
  shortens the record.

Record length at **1 MS/s** with **256 MB** (it scales with the size, and at other rates with
1 / rate):

| Channels | Stored per sample | Math off | Math on |
|---|---|---|---|
| 4 × 64 bit | 32 bytes | 8.13 s | 7.23 s |
| 4 × 32 bit (also 4 × 24 bit) | 16 bytes | 16.3 s | 13.0 s |
| 4 × 16 bit | 8 bytes | 32.5 s | 21.7 s |
| 4 × 8 bit | 4 bytes | 65.0 s | 32.5 s |
| 2 × 32 bit | 8 bytes | 32.5 s | 21.7 s |
| 1 × 32 bit | 4 bytes | 65.0 s | 32.5 s |

Formula: samples = memory size ÷ ((bytes per sample + math bytes) × 1.032). Values are stored as
1, 2, 4 or 8 bytes (24 bit takes 4); the math channel takes 4 bytes above 10 kS/s and 8 bytes up
to 10 kS/s; 3.2 % is the zoom overview.

## High sample rates
Above **10 kS/s** (up to 1 MS/s), in a **long record**:

| Channels | Largest size per channel | Stored per sample | Disk per hour at 1 MS/s |
|---|---|---|---|
| 1 | 32 bit (int, uint or float) | 4 bytes | 14.4 GB |
| 2 | 16 bit | 4 bytes | 14.4 GB |
| 3 to 8 | 8 bit | 3 to 8 bytes | 10.8 to 28.8 GB |

- The editors cut larger sizes to the limit, and your setting returns when you lower the rate again
  or choose the scope memory.

With either kind of memory:
- Use **binary frames**. ASCII and *Every frame* triggering stop at 10 kS/s.
- The interface is read and decoded in a **separate process**, so screen updates can't hold it up. Starting takes about a second.
- The math channel adds 4 MB/s (14.4 GB per hour) of temporary disk space at 1 MS/s. A recording adds a second copy of the data.
- The zoom overview is kept in RAM: about 3 % of the data size (about 0.5 GB per hour at 1 MS/s).
- **Warnings** appear in red at the top of the screen when the input is slower or faster than configured, reading or processing falls behind, samples are discarded or bytes lost, or a disk is nearly full. The acquisition stops when less than 1 GB is free.
- The interface must be fast enough: 1 MS/s with 4 × 8 bit and 2 sync bytes is 6 MB/s, with 8 × 8 bit 10 MB/s. That is beyond any UART; an FTDI 245 FIFO (synchronous mode for headroom) can carry it.

- With the scope memory, 4 × 32 bit at 1 MS/s with 2 sync bytes is 18 MB/s on the interface
  (4 × 64 bit: 34 MB/s).

Tested at 1 MS/s with the demo source only (up to 8 × 8 bit, every sample checked), not with
1 MS/s hardware.

## Recording file (.slog)
A 64 KiB header (`SLOG0002`, a 32-bit length, then JSON with the configuration, sample rate,
start time, stored channels and their types `dtypes`) is followed by the raw samples, little
endian: the stored channels packed without gaps, each as `int8 … int64`, `uint8 … uint64`,
`float32` or `float64` (the smallest type that holds the channel; ASCII input: `float64`).
Older `SLOG0001` files (all `float64`) can still be opened. The sample count follows from the file
size, so a recording cut short by a crash can still be read.

With time stamps the magic is `SLOG0003`: every sample starts with its time as `float64` in seconds
since `origin` (in the JSON header, as Unix time), followed by the values as above.

Markers and alarm marks follow the samples as a block of their own: `SLOGEVT1`, a 32-bit length,
then JSON `{"markers": [[t, number, note]], "alarms": [[t, channel, "upper" | "lower", value,
limit]]}` with the times on the file's time axis. The header's `events_bytes` gives the block's
size, so the sample count still follows from the file size; files without it read as before.
`"math_index": 8` says which channel number is the math channel in the alarm marks; files from
the time of 4 channels lack it and used 4, which is read as the math channel. Settings and
`.slcfg` files of that time are translated the same way (their display scales of the math
channel move to it, CH5 … CH8 start off).

## Install / run
```
python build.py --venv      # .venv with numpy, PyQt5, qt-modern-style, pyserial, ftd2xx, scipy, pillow
run.bat                     # or: python SimpleLog.py [file.slog | file.slcfg] [--demo]
python build.py --exe       # single-file executable (dist/SimpleLog.exe)
```
FTDI devices also need FTDI's D2XX driver (ftd2xx.dll), which is installed with the FTDI driver package.
