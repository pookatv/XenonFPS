# XenonFPS

DashLaunch plugin for Xbox 360 that draws an FPS counter on top of any game as well as the dashboard. It can also show a detailed panel (GPU and CPU load, temperatures, RAM, frame rate statistics) and live frame-time and FPS graphs. It hooks the kernel's `VdSwap` call and has the GPU draw the overlay into the front buffer, so there is no extra work on the game's own render path.

<img width="1920" height="1080" alt="image" src="https://github.com/user-attachments/assets/4e96c76e-102e-4746-b645-e3a5230f958e" />

_An example of the FPS counter visible on Forza Horizon_

## Setup

1. Download `XenonFPS.xex` from the [latest release](../../releases/latest) and copy it to the root of your USB stick or console drive.
2. Add it to `launch.ini` (example):

```
[Plugins]
plugin1 = Usb:\Xbdm.xex
plugin2 = Usb:\xbGuard.xex
plugin3 = Usb:\XenonFPS.xex
```

3. Run BadUpdate or BadAvatar as usual. The counter appears about 15 seconds after the plugin loads, in the top-left corner of the screen. Until then the plugin does nothing at all (no memory, no input polling, no hook), which gives the video system time to come up.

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
| Right stick click + D-Pad Right | Next display mode (see below) |

The buttons are `#define`s and can be changed (see Settings). Set `CONTROLLER_INPUT` to 0 and XInput is never called: the overlay then stays at its start-up corner, in FPS mode.

## Display modes

| Mode | Shows |
|---|---|
| 0 | FPS counter only: a small box with the frame rate |
| 1 | Detailed panel |
| 2 | Detailed panel plus the FTIME and FPS graphs |

**Detailed panel rows:**

- **GPU**: usage in %, and temperature
- **CPU0 to CPU5**: usage per hardware thread in %
- **CPU**: average usage in %, and temperature
- **RAM**: used memory in MB
- **FPS, MIN, AVG, MAX, 1% Low**: statistics over the last 512 frames

1% Low is the rate of the average of the worst 1% of frames, like RTSS. MIN and MAX are the lowest and highest FPS readouts over that window.

**Graphs (mode 2):** FTIME is the frame time (top of the scale is 50 ms, grid lines at 16.7 and 33.3 ms) and FPS is the frame rate. One column covers 100 ms of history.

How the numbers are measured:

- **GPU usage** comes from GPU performance counters that the GPU samples itself through packets in the overlay stream.
- **CPU usage** comes from the kernel's per-thread idle counters. The layout is validated once, and if it does not match the CPU rows stay at 0.
- **Temperatures** come from the SMC and are read once every 10 seconds (`DETAIL_TEMP_EVERY`). They are marked UNVERIFIED in the source, so compare them with a known-good tool before trusting them.
- **Sensors and statistics** are only read while a detailed mode is visible. In FPS mode nothing is sampled.

The overlay accepts any 32-bit tiled frame buffer from 640x480 to 1920x1080 with a width that is a multiple of 32, in either 8:8:8:8 or 2:10:10:10 format. The pixel layout is read from every frame, so colors are right in both.

## Settings

All settings are `#define`s at the top of `XenonFPS.cpp`. Change them and rebuild.

**Position and look**

| Setting | Default | What it does |
|---|---|---|
| `BOX_CORNER` | `CORNER_TOP_LEFT` | Starting corner: `CORNER_TOP_LEFT`, `CORNER_TOP_RIGHT`, `CORNER_BOTTOM_LEFT`, `CORNER_BOTTOM_RIGHT` (the corner combo cycles it in game) |
| `BOX_MARGIN_TILES` | `0` | Moves the overlay inward from the screen edges, 32 px per step (0..10). Useful if your TV crops the edges |
| `BOX_EDGE_GAP` | `6` | Gap in pixels between the screen corner and the overlay's background (0..8) |
| `BG_MARGIN_X` / `BG_MARGIN_Y` | `2` / `2` | Background margin around the FPS digits (0..10 and 0..6 px). A smaller margin means fewer pixels for the GPU to write |
| `BOX_BACKGROUND` | `1` | FPS mode: 1 = solid background, 0 = digit pixels only (fewer writes, no box) |
| `BOX_BG_COLOR` / `BOX_TEXT_COLOR` | `0x000000` / `0xFFFFFF` | Colors as `0xRRGGBB`, opaque. The background color is also used by the panel and graphs |
| `DETAIL_*_COLOR`, `GRAPH_*_COLOR` | see source | Label, value, graph line, grid and border colors of the detailed panel and graphs |

**Controls and modes**

| Setting | Default | What it does |
|---|---|---|
| `CONTROLLER_INPUT` | `1` | 0 = XInput is never called |
| `OVERLAY_START_ON` | `1` | 1 = shown at start, 0 = hidden until toggled on |
| `TOGGLE_BUTTONS` / `CORNER_BUTTONS` / `MODE_BUTTONS` | RS + Up / Left / Right | Button combos, built from `XINPUT_GAMEPAD_*` values joined with `\|` |
| `DISPLAY_MODES` | `3` | Number of modes the mode combo cycles through (3 = FPS, panel, graphs; 2 drops the graphs) |
| `INPUT_POLL_MS` / `PAD_RESCAN_MS` | `50` / `1000` | Pad poll interval, and how often pads that did not answer are checked again |

**Timing and threads**

| Setting | Default | What it does |
|---|---|---|
| `START_DELAY_MS` | `15000` | How long the plugin waits before allocating memory and patching `VdSwap` |
| `WORKER_THREAD` | `5` | Hardware thread (0..5) the Worker runs on. Pick the one your game leaves idle |
| `WORKER_PRIORITY` | `THREAD_PRIORITY_BELOW_NORMAL` | Worker thread priority |

**Detailed mode and diagnostics**

| Setting | Default | What it does |
|---|---|---|
| `DETAIL_TEMP_EVERY` | `20` | SMC temperatures are read once per this many panel updates (0.5 s each) |
| `GRAPH_FT_TOP_MS` | `50` | Top of the frame-time graph in ms (longer frames clip) |
| `GRAPH_COL_TICKS` | `4987500` | Timebase ticks per graph column (100 ms) |
| `DIAG_ENABLED` | `1` | 0 drops the hook's timing reads and counters. The numbers in Performance were measured with 1 |

The overlay is solid colors only: the GPU can overwrite pixels but cannot blend with what the game drew, so there is no real transparency.

## Performance

The overlay is drawn by the GPU, so its cost is almost entirely GPU time spent executing the overlay's `MEM_WRITE` packets. The cost follows the packet count, at roughly 100 ns per packet (about 0.1 ms per 1000 packets).

Reference benchmark: one fixed scene, 40 seconds per run, one run per mode, and an OFF run (overlay hidden) as the baseline.

| | OFF | FPS only | Panel | Panel + graphs |
|---|---|---|---|---|
| Frame rate | 47.47 fps | 47.36 fps | 45.52 fps | 44.87 fps |
| Frame time | 21.067 ms | 21.116 ms | 21.968 ms | 22.285 ms |
| **Cost per frame** | | **+0.049 ms** (+0.23%) | **+0.901 ms** (+4.28%) | **+1.218 ms** (+5.78%) |
| Run-to-run noise | | ±0.071 ms | ±0.039 ms | ±0.105 ms |
| MEM_WRITE packets per frame | | 768 | 8,179 | 12,690 |
| GPU command processor time | | 74 µs | 829 µs | 1,289 µs |

- **FPS mode:** the cost is inside the noise of the measurement. It is a few hundred packets per frame.
- **Panel and graphs:** these draw many more pixels, so they cost a measurable 1 to 1.2 ms per frame. Graphs cost 1.35x the panel for 1.55x the packets.
- **The game's CPU threads:** the hook adds about 6 µs per frame in total (about 2.7 µs before the real `VdSwap` and 3.3 µs after it), which is roughly 0.03% of a frame. On a normal frame it only rewrites a few ring dwords.
- **The Worker thread:** it runs on its own hardware thread and uses at most about 0.5 ms of thread time per second in graphs mode (panel 0.22 ms, FPS 0.08 ms). Rebuilding a stream takes about 17 µs (FPS), 48 µs (panel) or 166 µs (graphs).
- **Reliability:** in every run the overlay was drawn on 100% of frames, with zero gate rejects, ring mismatches, exceptions or frames without a ready stream.

How to read these numbers: they come from one scene on one console, and that scene kept the GPU 99 to 100% busy, so every overlay packet added to a saturated GPU. A game with GPU headroom may hide part of the cost, but that has not been measured. The runs used a `DIAG_ENABLED 1` build, which adds a few timing reads per frame, so a `DIAG_ENABLED 0` build is at most marginally cheaper. If you need to lower the cost further, the only lever is writing fewer pixels: use FPS mode, turn off the FPS background (`BOX_BACKGROUND 0`), or trim `BG_MARGIN_X` / `BG_MARGIN_Y`.

## Memory

Memory is allocated once, after `START_DELAY_MS`:

| Memory | Size | What it holds |
|---|---|---|
| Write-combined GPU command memory | about 1.4 MB | The command streams the GPU reads (FPS and detailed, 6 slots each) and the GPU probe words |
| Cached CPU work memory | about 390 KB | The overlay images, write masks and Worker tables |

That is about 1.8 MB with the default settings. If the detailed memory cannot be allocated, the plugin falls back to FPS mode only. If no memory can be allocated at all, it stays idle.

## How it works

1. A worker thread waits for `START_DELAY_MS`, allocates memory, then patches the first four instructions of `VdSwap` to jump to `HookVdSwap`.
2. `HookVdSwap` counts frames, calls the real `VdSwap` through a trampoline, then edits the GPU ring buffer. It turns the start of the ring's NOP area into an `INDIRECT_BUFFER` packet that points at a command stream of `MEM_WRITE` packets. The GPU runs those writes in order with the game's own commands, and the overlay lands in the front buffer.
3. Command streams are cached per front buffer (3 remembered) and image version, so on a normal frame the hook only rewrites a few ring dwords. The hook never builds a stream itself. If a stream is not ready the overlay skips that frame and the worker builds the stream within one poll.
4. The worker measures FPS twice a second from the CPU timebase and builds the new image into the spare one of two images. It then prebuilds the streams for that image and flips the version number, so the hook never reads a half-built image.
5. In the detailed modes a stream is split into fixed-size regions (static labels, one region per number field, three per graph). When the content changes, only the regions that changed are rewritten.
6. The GPU also samples its own counters through the overlay stream, which is where the GPU usage on the panel comes from.

The patch lives in memory only. Nothing is written to storage, so a reboot starts clean.

> [!WARNING]
> This edits the GPU command ring. A bad packet can crash the GPU or hang the console. The one-dword `MEM_WRITE` packets used here are known to work; multi-dword `MEM_WRITE` packets did not on the console this was developed on, so don't try to merge writes into larger packets.

> [!WARNING]
> Do not raise `DET_NOP_MAX` or pad a detailed stream with one long NOP packet. A single long NOP (thousands of dwords) froze the console the moment the panel was switched on. The command processor handles the short NOPs the ring already uses (up to 62 dwords), so every pad is split into packets of at most 60 dwords.

## Build

You need the Xbox 360 XDK. Point `XEDK` at the SDK folder and run `./build.sh` from Git Bash. The result is `build/XenonFPS.xex`.

```
export XEDK="C:\Program Files (x86)\Microsoft Xbox 360 SDK"
./build.sh
```

If your XDK ships extra plain C headers in a separate folder, set `CRT_INC` to it before building.

The script compiles `XenonFPS.cpp`, links it, and builds the `.xex` with `imagexex` using the `XenonFPS.xex.xml` config (a DashLaunch sysdll plugin, base address `0x91D80000`). It also writes `build/XenonFPS.map`.

It then checks the size of the `.data` section and fails the build if it is above `0x4000`. A larger `.data` caused boot red dots. The Worker's tables are allocated at run time instead of living in `.data` for this reason, so keep new globals small.

## Diagnostics

The plugin keeps a diagnostics block in memory (`g_diag`). Search the console's memory for the magic `0xD1A60100` with `getmem` and read the values by index. The indices below are for `DIAG_ENABLED 1` builds.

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
| 62 | `D_MODE` | Display mode 0 to 2 |
| 63 | `D_MODE_SW` | Mode switches |
| 64 | `D_DET_MEM` | Detailed memory: 1 = ready, 2 = unavailable |
| 65 to 68 | `D_ST_MIN`, `D_ST_AVG`, `D_ST_MAX`, `D_ST_LOW` | Last statistics shown on the panel (FPS) |
| 70 | `D_WBEAT` | Worker 0.5 s ticks (stops counting if the worker is stuck) |
| 159 | `D_STREAM_MISS` | Frames skipped with no ready stream |

The rest of the block holds hook and worker timing statistics (sum, max, count), the GPU command processor time on the overlay stream, frame pacing, packet and memory use, and the hook and trampoline addresses. They are listed in the `D_*` enum in the source, and they are what the benchmark numbers above are made of.
