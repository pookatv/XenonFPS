# XenonFPS

DashLaunch plugin for Xbox 360 that draws an FPS counter on top of any game as well as the dashboard. It has four display modes: a small FPS box, a one-line FPS and frame-time readout, a frame-rate statistics panel with live frame-time and FPS graphs, and a sensor panel with real-time GPU and CPU load, temperatures, shared RAM usage and the live frame rate. It hooks the kernel's `VdSwap` call and has the GPU draw the overlay into the front buffer, so there is no extra work on the game's own render path.

_Here are examples of the overlay running on Forza Horizon (top left of screen):_

![FPS overlay](images/FPSOVERLAYMODE0.png)
![Detailed overlay](images/FPSOVERLAYMODE1.png)
![Graphs overlay](images/FPSOVERLAYMODE2.png)

## Setup

1. Download `XenonFPS.xex` from the [latest release](../../releases/latest) and copy it to the root of your USB stick or console drive.
2. Add it to `launch.ini` (example):

```
[Plugins]
plugin1 = Usb:\Xbdm.xex
plugin2 = Usb:\xbGuard.xex
plugin3 = Usb:\XenonFPS.xex
```

3. Run BadUpdate or BadAvatar as usual. The counter appears about 15 seconds after the plugin loads, in the top-left corner of the screen. Until then the plugin does nothing at all which gives the system time to set up.

> [!IMPORTANT]
> The hook patches the first four instructions of `VdSwap` at `0x800C8B90` and refuses to install unless they match the kernel it was written against. On a different kernel it does nothing and sets `D_PATCH` to `0xBAD` (see Diagnostics). Tested on: 2.0.17559.0 (BadUpdate)

> [!WARNING]
> For games with an unlocked framerate (no V-Sync), be mindful that the overlay may tear/flicker when the screen tears.

## Controls

Press the buttons together on any of the four controllers. Each combo acts once per press, not while held.

| Combo | What it does |
|---|---|
| Right stick click + D-Pad Up | Show / hide the overlay |
| Right stick click + D-Pad Left | Move the overlay to the next corner (top left, top right, bottom left, bottom right) |
| Right stick click + D-Pad Right | Next display mode: 0 → 1 → 2 → 3 → 0 (see below) |

The buttons are `#define`s and can be changed (see Settings). Set `CONTROLLER_INPUT` to 0 and XInput is never called; the overlay then stays at its start-up corner in FPS mode (mode 0).

## Display modes

| Mode | Name | Shows |
|---|---|---|
| 0 | FPS | FPS counter only: a small box with the frame rate |
| 1 | FT line | One line: `FPS: 47.3  21.1 ms`, the frame rate and the average frame time |
| 2 | Stats + graphs | FPS statistics (FPS, MIN, AVG, MAX, 1% Low) above the FTIME and FPS graphs |
| 3 | Sensors | GPU, CPU and RAM sensor panel with the live frame rate |

**Mode 1 (FT line):** the FPS and frame time come from the same frame-time ring as the other modes. Values below 100 show a tenth ("47.3", "21.1"), larger ones are whole numbers ("123").

**Mode 2 (stats + graphs):**

- **FPS, MIN, AVG, MAX, 1% Low**: statistics over the last 512 frames.
- 1% Low is the rate of the average of the worst 1% of frames, like RTSS. MIN and MAX are the lowest and highest FPS readouts over that window.
- **FTIME** graph is the frame time (top of the scale is 50 ms, grid lines at 16.7 and 33.3 ms), and each column shows the longest frame of its 100 ms so hitches appear as spikes.
- **FPS** graph is the frame rate (the axis picks 30, 60, 120 or 240 FPS as its top to fit the peak). One column covers 100 ms of history.

**Mode 3 (sensors) rows:**

- **GPU**: usage in %, and temperature
- **CPU0 to CPU5**: usage per hardware thread in %
- **CPU**: average usage in %, and temperature
- **RAM**: used shared memory in MB
- **FPS**: the live frame rate

How the numbers are measured:

- **GPU usage** comes from GPU performance counters that the GPU samples itself through packets in the overlay stream.
- **CPU usage** comes from the kernel's per-thread idle counters. The layout is validated once and if it does not match, the CPU rows stay at 0.
- **Temperatures** come from the SMC and are read once every 10 seconds (`DETAIL_TEMP_EVERY`). UNVERIFIED: compare against a known-good tool before trusting them.

Nothing is sampled that the visible mode does not show: modes 0 and 1 read no sensors and keep no statistics, mode 2 computes frame statistics and graphs only, and the sensors (GPU, CPU, RAM, SMC) are read only in mode 3, and only while the overlay is visible. This saves console resources.

## Settings

All settings are `#define`s at the top of `XenonFPS.cpp`. Change them and rebuild.

**Position and look**

| Setting | Default | What it does |
|---|---|---|
| `BOX_CORNER` | `CORNER_TOP_LEFT` | Starting corner: `CORNER_TOP_LEFT`, `CORNER_TOP_RIGHT`, `CORNER_BOTTOM_LEFT`, `CORNER_BOTTOM_RIGHT` (the corner combo cycles it in game) |
| `BOX_MARGIN_TILES` | `0` | Moves the overlay inward from the screen edges, 32 px per step (0..10). Useful if your TV crops the edges |
| `BOX_EDGE_GAP` | `6` | Gap in pixels between the screen corner and the overlay's background (0..8) |
| `BG_MARGIN_X` / `BG_MARGIN_Y` | `2` / `2` | Background margin around the FPS digits in mode 0 (0..10 and 0..6 px). A smaller margin means fewer pixels for the GPU to write |
| `BOX_BACKGROUND` | `1` | Mode 0: 1 = solid background, 0 = digit pixels only (fewer writes, no box) |
| `BOX_BG_COLOR` / `BOX_TEXT_COLOR` | `0x000000` / `0xFFFFFF` | Colors as `0xRRGGBB`, opaque. The background color is also used (as the text outline and graph background) by modes 1, 2 and 3 |
| `DETAIL_*_COLOR`, `GRAPH_*_COLOR` | see source | Label, value, graph line, grid and border colors of modes 1, 2 and 3 |

**Controls and modes**

| Setting | Default | What it does |
|---|---|---|
| `CONTROLLER_INPUT` | `1` | 0 = XInput is never called |
| `OVERLAY_START_ON` | `1` | 1 = shown at start, 0 = hidden until toggled on |
| `TOGGLE_BUTTONS` / `CORNER_BUTTONS` / `MODE_BUTTONS` | RS + Up / Left / Right | Button combos, built from `XINPUT_GAMEPAD_*` values joined with `\|` |
| `DISPLAY_MODES` | `4` | Number of modes the mode combo cycles through. Fixed at 4 (0 FPS, 1 FT line, 2 stats + graphs, 3 sensors); the build stops with an error for any other value |
| `INPUT_POLL_MS` / `PAD_RESCAN_MS` | `50` / `1000` | Pad poll interval, and how often pads that did not answer are checked again |

**Timing and threads**

| Setting | Default | What it does |
|---|---|---|
| `START_DELAY_MS` | `15000` | How long the plugin waits before allocating memory and patching `VdSwap` |
| `WORKER_THREAD` | `5` | Hardware thread (0..5) the Worker runs on. Pick the one your game leaves idle |
| `WORKER_PRIORITY` | `THREAD_PRIORITY_BELOW_NORMAL` | Worker thread priority |

**Modes 1, 2 and 3 and diagnostics**

| Setting | Default | What it does |
|---|---|---|
| `DETAIL_TEMP_EVERY` | `20` | SMC temperatures are read once per this many mode 3 updates (0.5 s each) |
| `GRAPH_FT_TOP_MS` | `50` | Top of the frame-time graph in ms (longer frames clip) |
| `GRAPH_COL_TICKS` | `4987500` | Timebase ticks per graph column (100 ms) |
| `DETAIL_DYN_MAX` | `5500` | Budget in packets of the dynamic (changing) part of a detailed overlay. The measured peak is about 4,050 (see Memory). Regions that do not fit are left out and counted in `D_DYN_DROP`, which should stay 0 |
| `DIAG_ENABLED` | `0` | 0 drops the hook's timing reads and counters, and the GPU probe then runs only in mode 3. The numbers in Performance were measured with 1 |

**Frozen frame guard**

| Setting | Default | What it does |
|---|---|---|
| `FREEZE_GUARD` | `1` | 0 turns the guard off (see Frozen frame guard below) |
| `FREEZE_FILL_SAMPLE` | `1` | 1 = cover boxes use the game's own background color, 0 = black |
| `FREEZE_HOLD_BUSY` | `1` | 1 = on a multi-color scene leave the overlay untouched while frozen, 0 = draw a black cover |
| `FREEZE_WAIT_FRAMES` / `FREEZE_WAIT_MS` / `FREEZE_FILL_TOL` / `FREEZE_MIN_PIX` / `FREEZE_MIN_INK` | see source | Detection timing and thresholds |

The overlay is solid colors only: the GPU can overwrite pixels but cannot blend with what the game drew, so there is no real transparency.

## Performance

The overlay is drawn by the GPU, so its cost is almost entirely GPU time spent executing the overlay's `MEM_WRITE` packets. The cost follows the packet count: the GPU command processor spends about 100 ns per packet, and the measured frame-time cost is about 0.11 to 0.15 ms per 1000 packets.

Reference benchmark in a GPU-heavy title: one fixed scene, 40 seconds per run, one run per mode, and an OFF run (overlay hidden) as the baseline. Be sure to note the cost of the overlay itself when trying to track performance of a title.

| Stats | OFF | 0 - FPS | 1 - FT line | 2 - Stats + graphs | 3 - Sensors |
|---|---|---|---|---|---|
| Average Framerate | 47.54 fps | 47.31 fps | 47.25 fps | 45.70 fps | 46.05 fps |
| Average Frametime | 21.037 ms | 21.137 ms | 21.165 ms | 21.880 ms | 21.716 ms |
| **Cost per frame** | | **+0.100 ms** (+0.48%) | **+0.128 ms** (+0.61%) | **+0.844 ms** (+4.01%) | **+0.679 ms** (+3.23%) |
| Run-to-run noise | | ±0.075 ms | ±0.070 ms | ±0.038 ms | ±0.072 ms |
| MEM_WRITE packets per frame | | 768 | 832 | 7,346 | 5,856 |
| GPU command processor time | | 74 µs | 77 µs | 740 µs | 601 µs |

- **Modes 0 and 1:** the cost is about 0.1 ms per frame (roughly 0.5%), only just above the noise of the measurement. It is a few hundred packets per frame.
- **Modes 2 and 3:** these draw many more pixels, so they cost a measurable 0.7 to 0.85 ms per frame. Stats + graphs cost 1.24x the sensor panel for 1.25x the packets, so the cost tracks the packet count. Only writing fewer pixels helps (a text-only or stippled background, shorter plots).
- **Frame pacing:** unaffected. In every mode all frames landed between 18 and 25 ms, with a frame-interval standard deviation of about 0.6 ms and a worst frame of 23.7 ms.
- **The game's CPU threads:** the hook adds about 6 µs per frame in total in mode 0 and about 9 µs in modes 2 and 3 (roughly 2.6 to 3.7 µs before the real `VdSwap` and 3.6 to 5.7 µs after it), which is about 0.03 to 0.04% of a frame. On a normal frame it only rewrites a few ring dwords.
- **The Worker thread:** it runs on its own hardware thread and uses at most about 0.7 ms of thread time per second (stats + graphs; sensors 0.5, FT line 0.3, FPS 0.3), of which about 0.23 ms is the controller poll. Rebuilding a stream takes about 17 µs (mode 0), 28 µs (mode 1), 84 µs (mode 3) or 147 µs (mode 2).

## Memory

Memory is allocated after `START_DELAY_MS`, and most of the GPU memory only when a mode first draws into a front buffer:

| Memory | Size | What it holds |
|---|---|---|
| Write-combined GPU command memory, probe | 128 bytes | The GPU probe words, allocated at start-up |
| Write-combined GPU command memory, FPS | 27,648 bytes per front buffer | The mode 0 command streams (2 parities), allocated the first time mode 0 draws into a buffer |
| Write-combined GPU command memory, detailed | 235,008 bytes per front buffer | The mode 1, 2 and 3 command streams: 2 static (51,456 bytes each) and 2 dynamic (66,048 bytes each), allocated the first time a detailed mode draws into a buffer |
| Cached CPU work memory | 108,512 bytes (about 106 KB) | The overlay images, write masks and worker tables |

The plugin remembers up to 3 front buffers, which is what a triple-buffered game uses. In mode 0 only that is about 190 KB in total. With a detailed mode used in all three buffers it is about 0.9 MB (about 770 KB of GPU memory plus the CPU work memory). That is well under the roughly 1.5 MB at which the console was seen to freeze, leaving support for other demanding plugins.

If the detailed memory cannot be allocated, the plugin falls back to FPS mode only. If no memory can be allocated at all, it stays idle.

`DETAIL_DYN_MAX` was measured against a peak of 4,043 dynamic packets in the benchmark scene. It could come down to about 4,500 to save memory, but do not lower it on one scene alone: spikes, more digits and taller plots in a busy scene were not measured.

## How it works

1. A worker thread waits for `START_DELAY_MS`, allocates memory, then patches the first four instructions of `VdSwap` to jump to `HookVdSwap`.
2. `HookVdSwap` counts frames, calls the real `VdSwap` through a trampoline, then edits the GPU ring buffer. It turns the start of the ring's NOP area into one or more `INDIRECT_BUFFER` packets that point at command streams of `MEM_WRITE` packets. The GPU runs those writes in order with the game's own commands, and the overlay lands in the front buffer.
3. Command streams are cached per front buffer (3 remembered) and image version, so on a normal frame the hook only rewrites a few ring dwords. The hook never builds a stream itself. If a stream is not ready, the overlay skips that frame and the worker builds the stream within one poll.
4. The worker measures FPS twice a second from the CPU timebase and builds the new image into the spare one of two images (stored as 8-bit palette indexes to save memory). It then prebuilds the streams for that image and flips the version number, so the hook never reads a half-built image.
5. The detailed modes (1, 2 and 3) split an overlay into a static stream (labels, titles, borders, the frame-time axis) and a packed dynamic stream (numbers, axis labels and plots, split into fixed regions). When the content changes, only the regions that changed are rewritten.
6. The detailed stream is queued in three groups of (static, dynamic) segments in top-to-bottom order. The CP runs the packets around vblank, while the display is already scanning out the new front buffer from the top, so the top rows must be written first or they would be cut off or flicker at the top corners.
7. In mode 3 the GPU also samples its own counters through the overlay stream, which is where the GPU usage comes from.

The patch lives in memory only. Nothing is written to storage, so a reboot starts clean. The overlay accepts any 32-bit tiled frame buffer from 640x480 to 1920x1080 with a width that is a multiple of 32, in either 8:8:8:8 or 2:10:10:10 format. The pixel layout is read from every frame, so colors are right in both.

### Frozen frame guard

If a game stops repainting a front buffer (a hang, or some loading screens), old overlay pixels stay on it and every new image would pile up on top of them. The worker detects this by reading the buffer back and checking that the previous image's pixels are still there. Only then does it draw cover images, which paint the changing areas solid. On a flat-colored scene the cover uses the game's own background color. On a multi-colored scene it stops building new images instead, so nothing is drawn over the frozen frame, and it resumes as soon as the game repaints.

> [!WARNING]
> This edits the GPU command ring. A bad packet can crash the GPU or hang the console. The one-dword `MEM_WRITE` packets used here are known to work; multi-dword `MEM_WRITE` packets caused the console to crash.

> [!WARNING]
> Do not pad a detailed stream with one long NOP packet. A single long NOP (thousands of dwords) froze the console the moment the panel was switched on, so detailed streams contain no NOP packets at all. The only NOP is the one the hook writes over the rest of `VdSwap`'s ring block, which is at most 62 dwords, a size the command processor handles. Also do not merge the static and dynamic segments back into one stream each (see step 6 above).

## Build

You need the Xbox 360 XDK. Point `XEDK` at the SDK folder and run `./build.sh` from Git Bash. The result is `build/XenonFPS.xex`.

```
export XEDK="C:\Program Files (x86)\Microsoft Xbox 360 SDK"
./build.sh
```

If your XDK ships extra plain C headers in a separate folder, set `CRT_INC` to it before building.

The script compiles `XenonFPS.cpp`, links it, and builds the `.xex` with `imagexex` using the `XenonFPS.xex.xml` config (a DashLaunch sysdll plugin, base address `0x91D80000`). It also writes `build/XenonFPS.map`.

## Diagnostics

The plugin keeps a diagnostics block in memory (`g_diag`). Search the console's memory for the magic `0xD1A60100` with `getmem` and read the values by index. The indices below are for `DIAG_ENABLED 1` builds, which is what the source ships with; set it to 0 for a release build.

| Index | Name | Meaning |
|---|---|---|
| 0 | `D_MAGIC` | `0xD1A60100` |
| 1 | `D_STATE` | 1 = worker started, 2 = command memory allocated |
| 2 | `D_PATCH` | `0xBAD` = `VdSwap` did not match (nothing patched), 2 = trampoline ready, 3 = patch installed |
| 5 | `D_FRAMES` | `VdSwap` calls seen |
| 6 | `D_FPS` | Last measured FPS |
| 7 | `D_QUEUED` | Frames that got the overlay |
| 8 | `D_SKIPPED` | Accepted frames that got nothing (no stream, memory or image, ring mismatch, exception) |
| 14 | `D_REJ_GATE` | Frames rejected by the frame check (unsupported size or format) |
| 27 | `D_EXC` | Exceptions inside the hook |
| 46 | `D_ENABLED` | 1 = overlay shown, 0 = hidden |
| 47 | `D_TOGGLES` | Times the show / hide combo was used |
| 48 | `D_PADS` | Controllers XInput can see (bit 0 = pad 1) |
| 49 | `D_HIDDEN` | Frames not drawn because the overlay was hidden, or the image was in another pixel layout |
| 60 | `D_CORNER` | 0 top left, 1 top right, 2 bottom left, 3 bottom right |
| 62 | `D_MODE` | Display mode 0 to 3 |
| 63 | `D_MODE_SW` | Mode switches |
| 64 | `D_DET_MEM` | Detailed memory: 1 = ready, 2 = unavailable |
| 65 to 68 | `D_ST_MIN`, `D_ST_AVG`, `D_ST_MAX`, `D_ST_LOW` | Last statistics shown in mode 2 (FPS) |
| 70 | `D_WBEAT` | Worker 0.5 s ticks (stops counting if the worker is stuck) |
| 159 | `D_STREAM_MISS` | Frames skipped with no ready stream |
| 171 | `D_DYN_PEAK` | Highest dynamic packet count of any published image (compare with `DETAIL_DYN_MAX`) |
| 172 | `D_DYN_DROP` | Regions left out for lack of `DETAIL_DYN_MAX` budget (should stay 0) |
| 193 | `D_FRZ_STATE` | 1 = the frozen frame guard is active |

The rest of the block holds hook and worker timing statistics (sum, max, count), the GPU command processor time on the overlay stream, frame pacing, packet and memory use, an allocation log of every GPU and CPU block, and the hook and trampoline addresses. They are listed in the `D_*` enum in the source, and they are what the benchmark numbers above are made of.
