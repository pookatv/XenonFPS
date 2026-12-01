// XenonFPS.xex: Fast GPU-drawn FPS overlay (DashLaunch plugin)
//
//  1. The Worker thread waits START_DELAY_MS, allocates memory, then patches the first 4 instructions of the
//     kernel's VdSwap to jump to HookVdSwap
//  2. HookVdSwap counts frames, calls the real VdSwap through a trampoline, then turns the start of the NOP area
//     in VdSwap's 64-dword ring block into an INDIRECT_BUFFER to a stream of MEM_WRITE packets: the GPU writes
//     the overlay into the front buffer after the game's own commands
//  3. Streams are cached per (front buffer, display kind, image version parity); a normal frame rewrites only a
//     few ring dwords. A detailed overlay is two INDIRECT_BUFFERs: a static stream (labels, borders; one per front
//     buffer, shared by both parities) and a packed dynamic stream (numbers, plots; one per parity). Detailed
//     memory is allocated per front buffer, the first time a detailed mode needs it
//  4. The Worker measures FPS every 0.5 s, builds the new image into the spare of two, prebuilds its streams,
//     then bumps the version, so the hook never reads a half built image
//  5. Modes (MODE_BUTTONS): 0 = FPS only, 1 = "FPS: x  y ms" line, 2 = FPS statistics (FPS / MIN / AVG / MAX /
//     1% Low) + frame-time / frame-rate graphs, 3 = sensor panel (GPU / CPU / RAM / live FPS)
//     Sensors are read only in mode 3, frame statistics and graphs only in mode 2
//
// Every MEM_WRITE carries exactly one data dword: the console writes only the first dword of a longer packet
// Diagnostics: read g_diag with getmem (magic 0xD1A60100, indices D_*)

#include <xtl.h>

// ======== Settings ========
#define CORNER_TOP_LEFT       0
#define CORNER_TOP_RIGHT      1
#define CORNER_BOTTOM_LEFT    2
#define CORNER_BOTTOM_RIGHT   3
#define BOX_CORNER            CORNER_TOP_LEFT   // starting corner (CORNER_BUTTONS cycles it in game)
#define BOX_MARGIN_TILES      0                 // inward offset from the screen edges, in 32 px tiles (overscan)
#define BG_MARGIN_X           2                 // FPS box background margin left / right of the digits, 0..10 px
#define BG_MARGIN_Y           2                 // above / below the digits, 0..6 px
#define BOX_EDGE_GAP          6                 // gap between the screen corner and the background rectangle, 0..8 px
#define BOX_BACKGROUND        1                 // mode 0 (FPS box): 1 = solid background, 0 = digit pixels only (fewer writes)
#define BOX_BG_COLOR          0x000000          // 0xRRGGBB, opaque; also the text outline and graph background of modes 1, 2 and 3
#define BOX_TEXT_COLOR        0xFFFFFF

#if BOX_CORNER < 0 || BOX_CORNER > 3
  #error BOX_CORNER must be one of the CORNER_* values
#endif
#if BOX_MARGIN_TILES < 0 || BOX_MARGIN_TILES > 10
  #error BOX_MARGIN_TILES must be 0..10
#endif
#if BG_MARGIN_X < 0 || BG_MARGIN_X > 10 || BG_MARGIN_Y < 0 || BG_MARGIN_Y > 6
  #error BG_MARGIN_X must be 0..10 and BG_MARGIN_Y 0..6 so the rectangle stays inside the box
#endif
#if BOX_EDGE_GAP < 0 || BOX_EDGE_GAP > 8 || \
    BOX_EDGE_GAP + 44 + 2 * BG_MARGIN_X > 64 || BOX_EDGE_GAP + 20 + 2 * BG_MARGIN_Y > 32
  #error BOX_EDGE_GAP does not fit: the rectangle for three digits plus the gap must stay inside the 64x32 box
#endif
#if (BOX_BG_COLOR) > 0xFFFFFF || (BOX_TEXT_COLOR) > 0xFFFFFF
  #error BOX_BG_COLOR and BOX_TEXT_COLOR must be 0xRRGGBB
#endif

#define BOX_BG_PIX        ColorToPixel(BOX_BG_COLOR)
#define BOX_TEXT_PIX      ColorToPixel(BOX_TEXT_COLOR)

// ---- Controller (any of the 4 pads; join XINPUT_GAMEPAD_* values with |) ----
#define CONTROLLER_INPUT  1     // 0 = XInput is never called: overlay stays at OVERLAY_START_ON / BOX_CORNER / mode 0
#define OVERLAY_START_ON  1
#define TOGGLE_BUTTONS    (XINPUT_GAMEPAD_RIGHT_THUMB | XINPUT_GAMEPAD_DPAD_UP)      // show / hide
#define CORNER_BUTTONS    (XINPUT_GAMEPAD_RIGHT_THUMB | XINPUT_GAMEPAD_DPAD_LEFT)    // next corner
#define MODE_BUTTONS      (XINPUT_GAMEPAD_RIGHT_THUMB | XINPUT_GAMEPAD_DPAD_RIGHT)   // next display mode
#define DISPLAY_MODES     4   // 0 FPS box, 1 FPS / frame time line, 2 FPS stats + graphs, 3 sensors
#if DISPLAY_MODES != 4
  #error The mode numbers (0 FPS, 1 FT line, 2 stats + graphs, 3 sensors) assume 4 display modes
#endif
#define INPUT_POLL_MS     50    // pad poll interval
#define PAD_RESCAN_MS     1000  // pads that did not answer are re-checked this often
#if CONTROLLER_INPUT != 0 && CONTROLLER_INPUT != 1
  #error CONTROLLER_INPUT must be 0 or 1
#endif

// ---- Worker ----
#define START_DELAY_MS  15000                         // before this: no allocation, sensors, input or hook
#define WORKER_THREAD   5                             // hardware thread 0..5 (4 and 5 share a core); pick the game's idlest
#define WORKER_PRIORITY THREAD_PRIORITY_BELOW_NORMAL

// ---- Diagnostics ----
#define DIAG_ENABLED      0     // 0 = drop the hook's timing reads and counters (keep 1 in development builds)
#define SLOW_US           50    // a hook pass longer than this counts as slow
#define SLOW_TICKS        ((SLOW_US * 49875) / 1000)    // timebase ticks (49.875 MHz)

// ---- Accepted frame sizes ----
#define MODE_MIN_W        640
#define MODE_MAX_W        1920
#define MODE_MIN_H        480
#define MODE_MAX_H        1080

// ---- Detailed modes: 1 = FPS / frame time line, 2 = FPS statistics + graphs, 3 = sensor panel ----
// A detailed overlay is two streams per front buffer. The STATIC stream (labels, titles, borders, the frame-time axis)
// is shared by both image parities; its size is measured from the real layout at start-up (+ DET_STATIC_SLACK
// packets). A DYNAMIC stream exists per parity (numbers, readouts, frame-rate axis, graph plots) and is packed with no
// padding, so it needs only what its regions really use. DETAIL_DYN_MAX is its budget in packets: a region that does
// not fit is left out of that image (plots first, see DET_RG_*) and counted in D_DYN_DROP. Tune it with D_DYN_PEAK
// (highest dynamic packet count of any published image) and D_DYN_DROP (keep it 0)
// There are no NOP packets inside detailed streams any more (one long NOP once froze the console)
#define DETAIL_DYN_MAX      5500    // measured peak 3,994 (graphs / sensors, alignment included); keep D_DYN_DROP at 0
#define DET_STATIC_SLACK    128
#define DRAIN_FRAMES        4       // before a live static stream is rewritten: wait this many VdSwap calls ...
#define DRAIN_MAX_MS        250     // ... or this long, so the GPU has finished the frames queued with the old content
#define DETAIL_TEMP_EVERY   20          // SMC temperatures are read once per this many mode 3 updates (0.5 s each)
#define DETAIL_GPU_COLOR    0x3CB44B    // GPU labels
#define DETAIL_CPU_COLOR    0x2F9BE3    // CPU labels
#define DETAIL_RAM_COLOR    0xB57BFF
#define DETAIL_FPS_COLOR    0xD9A19B    // frame rate labels and graph titles
#define DETAIL_VAL_COLOR    0xFF8C1A    // usage, memory and temperature values
#define DETAIL_FPSVAL_COLOR 0xFFFFFF    // frame rate values, graph readouts and axis labels

// ---- Frozen frame guard (all modes) ----
// If the game stops repainting a front buffer, old overlay pixels stay and new images pile up on them. The Worker
// detects that by reading the buffer, and only then draws "cover" images (changing areas painted solid)
#define FREEZE_GUARD        1
#define FREEZE_MIN_PIX      6       // pixels a buffer must show before it can count as frozen
#define FREEZE_MIN_INK      2       // ... of which at least this many are text / graph pixels
#define FREEZE_WAIT_FRAMES  8       // frames an image (or the lack of one) must have been out before a buffer is judged
#define FREEZE_WAIT_MS      250     // ... or at most this long
#define FREEZE_FILL_SAMPLE  1       // cover boxes use the game's own background colour (0 = BOX_BG_COLOR, black)
#define FREEZE_FILL_TOL     24      // 0..255 per channel: the sampled points must agree this closely to count as a flat scene
#define FREEZE_HOLD_BUSY    1       // 1 = on a multi-colour scene freeze the overlay (no cover drawn), 0 = black cover

// ---- Graphs (mode 2) ----
#define GRAPH_FT_TOP_MS     50          // top of the frame-time graph (longer frames clip); grid at 16.7 and 33.3 ms
#define GRAPH_COL_TICKS     4987500     // timebase ticks per graph column (100 ms)
#define GRAPH_LINE_COLOR    0x3CB44B
#define GRAPH_GRID_COLOR    0x404040
#define GRAPH_BORDER_COLOR  0x909090

// ======== Derived sizes ========

// FPS box: 64x32 px = 2 tiles, built at tile (0,0); the screen position is applied per frame
#define BOX_DWORDS        2048

// Worst case MEM_WRITE packets per stream: the background rectangle around 3 digits, or 3 x '8' lit pixels
#if BOX_BACKGROUND
  #define BOX_MAX_WRITES  ((44 + 2 * BG_MARGIN_X) * (20 + 2 * BG_MARGIN_Y))
#else
  #define BOX_MAX_WRITES  (3 * 13 * 16)
#endif
#define STREAM_DWORDS     (BOX_MAX_WRITES * 3)
#define SLOT_BYTES        (((STREAM_DWORDS * 4) + 127) & ~127)

// Panel layout: the 5x7 font at 1.25x (6x9 glyphs, advances alternate 7 and 8 px). TEXT_W(n) = width of n characters
#define DET_ROWS        18      // 16 panel rows + the FPS and frame time numbers of mode 1
#define DET_CHARS       12
#define DET_GLYPH_W     6
#define DET_GLYPH_H     9
#define TEXT_W(n)       ((n) ? (((n) - 1) * 15 / 2 + DET_GLYPH_W) : 0)
#define DET_PITCH       12                                  // row advance: 9 px glyph + 3 px gap
#define DET_PAD         4
#define DET_RECT_W      (TEXT_W(DET_CHARS) + 2 * DET_PAD)

// Mode 3 (sensors) shows rows 0..11 (GPU .. FPS) = DET_P1_*, mode 2 shows rows 11..15 (FPS .. 1% Low) above the
// graphs = DET_P2_*, mode 1 shows the two numbers DV_FPST / DV_FTT
#define DET_P1_ROWS     12
#define DET_P2_FIRST    11
#define DET_P2_ROWS     5
#define DET_RECT_H_N(n) (((n) - 1) * DET_PITCH + DET_GLYPH_H + 2 * DET_PAD)
#define DET_RECT_H1     DET_RECT_H_N(DET_P1_ROWS)
#define DET_RECT_H2     DET_RECT_H_N(DET_P2_ROWS)

// Mode 1 line: "FPS:" label, FPS number, frame time number, "ms". Numbers are 4 characters wide ("99.9" or "123")
#define FT_LBL_W        TEXT_W(4)
#define FT_FLD_W        TEXT_W(4)
#define FT_GAP_L        4       // label -> FPS number
#define FT_GAP_M        8       // FPS number -> frame time
#define FT_GAP_U        4       // frame time -> "ms"
#define FT_RECT_W       (2 * DET_PAD + FT_LBL_W + FT_GAP_L + FT_FLD_W + FT_GAP_M + FT_FLD_W + FT_GAP_U + TEXT_W(2))
#define FT_RECT_H       DET_RECT_H_N(1)

// Graph blocks: title row, bordered plot, axis labels to the right
#define GB_PAD          DET_PAD
#define GB_LBL_W        TEXT_W(3)
#define GB_LBL_GAP      4
#define GB_PLOT_W       (DET_RECT_W - 2 * GB_PAD)           // including the border
#define GB_RECT_W       (2 * GB_PAD + GB_PLOT_W + GB_LBL_GAP + GB_LBL_W)
#define GB_PLOT_H       33
#define GB_IN_W         (GB_PLOT_W - 2)
#define GB_IN_H         (GB_PLOT_H - 2)
#define GB_TITLE_GAP    3                                   // between title row and plot
#define GB_H            (GB_PAD + DET_GLYPH_H + GB_TITLE_GAP + GB_PLOT_H + GB_PAD)
#define GB_GAP          5                                   // above each block
#define GRAPH_COLS      GB_IN_W                             // one history column per plot pixel
#define DET_STACK_H     (DET_RECT_H2 + 2 * (GB_GAP + GB_H))  // FPS stats panel + both blocks

// Detailed box in whole 32x32 tiles: the largest of the mode 3 sensor panel, the mode 2 stack (statistics + graphs) and the mode 1 line
#if DISPLAY_MODES >= 3
  #define DET_BOX_W     ((GB_RECT_W > FT_RECT_W) ? GB_RECT_W : FT_RECT_W)
  #define DET_BOX_H     ((DET_RECT_H1 > DET_STACK_H) ? DET_RECT_H1 : DET_STACK_H)
#else
  #define DET_BOX_W     DET_RECT_W
  #define DET_BOX_H     DET_RECT_H1
#endif

#define DET_TILES_W     ((DET_BOX_W + BOX_EDGE_GAP + 31) / 32)
#define DET_TILES_H     ((DET_BOX_H + BOX_EDGE_GAP + 31) / 32)
#define DET_W           (DET_TILES_W * 32)
#define DET_H           (DET_TILES_H * 32)
#define DET_IMG_DWORDS  (DET_TILES_W * DET_TILES_H * 1024)
#define DET_MASK_DWORDS (DET_H * DET_TILES_W)               // one bit per pixel

// A detailed image is split into regions: static content (labels, units, titles, borders, the frame-time axis) in one
// region per 32 px band, then one dynamic region per number field and five for the graphs. The static bands go to the
// static stream; the dynamic regions are packed back to back (in the order below, which is also the order they are
// dropped in when DETAIL_DYN_MAX is exceeded: plots last) into a dynamic stream. A dynamic region's packet count is the
// number of outline pixels in its rectangle, so nothing is padded
#define DET_STATIC_RGNS DET_TILES_H                         // static content: one region per 32 px band
#define DET_GRAPH_BASE  (DET_STATIC_RGNS + DET_P2_ROWS)     // first graph region (mode 2)
#define DET_RG_FT_READ  (DET_GRAPH_BASE + 0)                // frame-time readout
#define DET_RG_FPS_READ (DET_GRAPH_BASE + 1)                // frame-rate readout
#define DET_RG_FPS_AXIS (DET_GRAPH_BASE + 2)                // frame-rate axis labels (the frame-time axis never changes: static)
#define DET_RG_FT_PLOT  (DET_GRAPH_BASE + 3)                // frame-time plot
#define DET_RG_FPS_PLOT (DET_GRAPH_BASE + 4)                // frame-rate plot
#define DET_REGIONS_M2  (DET_GRAPH_BASE + 5)                // regions in mode 2 (statistics + graphs)
#define DET_REGIONS_M3  (DET_STATIC_RGNS + DET_P1_ROWS)     // regions in mode 3 (sensors); mode 1 uses only 2 number fields
#define DET_REGIONS     ((DET_REGIONS_M3 > DET_REGIONS_M2) ? DET_REGIONS_M3 : DET_REGIONS_M2)
// WHY THE STREAM IS GROUPED IN SCAN ORDER: the hook appends the overlay's INDIRECT_BUFFERs after VdSwap's fence, so
// on a GPU-bound frame the CP runs them right around vblank, while the display is already scanning out the new
// front buffer from the top. The CP executes MEM_WRITE packets strictly in stream order (about 7,000 static plus
// up to 8,000 dynamic), so a pixel written after scanout has passed its row only shows on the next refresh. With
// all static packets first, the top row's numbers landed thousands of packets in and missed scanout: the top of
// the overlay was cut off or flickered at the top corners (bottom corners are scanned later and were fine).
// So the stream is queued as 3 groups of (static segment, dynamic segment) in top-to-bottom order, and every row
// is finished before the display reaches it: group 0 = box rows 0..31, group 1 = rows 32..95, group 2 = the rest.
// Each segment starts on a DET_SEG_ALIGN packet boundary (384 bytes), so every INDIRECT_BUFFER base stays
// 128-byte aligned. Do not merge the segments back into one static + one dynamic stream
#define DET_GROUPS      3
#define DET_SEG_ALIGN   32
#define DET_BAND_GROUP(b)  ((b) == 0 ? 0u : ((b) < 3 ? 1u : 2u))   // stream group of a 32 px box band
#if DET_STATIC_RGNS < 4
  #error The detailed box needs at least 4 tile rows for the 3 stream groups
#endif
#define DET_DYN_BYTES   (((DETAIL_DYN_MAX * 3 * 4) + 127) & ~127)
#if DET_H + 32 * BOX_MARGIN_TILES > MODE_MIN_H
  #error The detailed panel plus BOX_MARGIN_TILES does not fit the smallest accepted frame height
#endif
#if DET_IMG_DWORDS > 65536
  #error The pixel lists hold image dword indexes in a WORD
#endif

// Frame statistics
#define FT_RING         512                   // frame times kept (power of two)
#define FT_WORST        8                     // 1% low averages the worst n/100 frames, at most this many
#define FT_MAX_TICKS    24937500              // a gap of 0.5 s or more (pause, loading) is not a frame time
#define FPS_HIST        64                   // FPS readouts kept for MIN / MAX

// Stream slots: FB_ENTRIES front buffers x 2 image parities, once for mode 0 and once for the detailed modes (1, 2 and 3)
// Keep 3: with 2 (saves ~454 KiB of GPU memory) a title cycling 3 buffers evicts and rebuilds a stream on every
// return, the hook skips frames without a ready stream (D_STREAM_MISS) and the overlay flickers
#define FB_ENTRIES      3
#define SLOT_COUNT      (FB_ENTRIES * 2)
#define DET_SLOT_COUNT  SLOT_COUNT      // dynamic detailed streams: entry x parity (the static stream is per entry)

// GPU memory, three kinds of write-combined blocks:
//   probe block    PROBE_BYTES of GPU probe words, allocated at start-up
//   FPS block      one per front buffer, allocated the first time mode 0 draws into it (EnsureFpsMem):
//                  [stream, parity 0][stream, parity 1], SLOT_BYTES each
//   detailed block one per front buffer, allocated the first time a detailed mode draws into it (EnsureDetMem):
//                  [static, parity 0][static, parity 1][dynamic, parity 0][dynamic, parity 1]. Each parity has its
//                  own static stream, so the next image's can be built while the live one is still being drawn
// The static stream's size is measured at start-up (g_statBytes)
#define PROBE_BYTES         128

// Cached CPU memory, detailed part: 2 images, 3 masks per image, then the Worker's tables
#define DET_IMGS_BYTES      (2 * DET_IMG_DWORDS)      // 8-bit palette indexes, one byte per pixel (was 4: see MEMORY LIMIT in Worker())
#define DET_MASKS_BYTES     (((6 * DET_MASK_DWORDS * 4) + 127) & ~127)   // outline, lit, static

// Worker-only tables and region state live in this cached allocation instead of .data (its size limit is tight).
// Detailed part, after the masks: both images' region tables, per detailed dynamic slot the region stamps and the
// stream offsets they were written at, and the palettes. Zeroed at start
#define DET_RGN_BYTES       (2 * DET_REGIONS * sizeof(DetRgn))
#define DET_SLOTTAB_BYTES   (DET_SLOT_COUNT * DET_REGIONS * 4)    // one DWORD table per detailed slot
#define DET_PAL_BYTES       (2 * 256 * 4)                         // one 256-entry palette per image
#define DET_STATE_BYTES     (DET_RGN_BYTES + 2 * DET_SLOTTAB_BYTES + DET_PAL_BYTES)
#define DET_WORK_BYTES      (DET_IMGS_BYTES + DET_MASKS_BYTES + DET_STATE_BYTES)

// FPS part: 2 images, 2 write masks, pixel lists, then the two pixel tables (WORD each, used by the Worker only)
#define WK_BOXIMGS_BYTES    (2 * BOX_DWORDS * 4)
#define WK_WMASK_BYTES      (2 * 64 * 4)
#define WK_SLOTPIX_BYTES    (((SLOT_COUNT * BOX_MAX_WRITES * 2) + 127) & ~127)
#define WK_TABS_BYTES       (BOX_DWORDS * 2 + 1024 * 2)
#define FPS_WORK_BYTES      (WK_BOXIMGS_BYTES + WK_WMASK_BYTES + WK_SLOTPIX_BYTES + WK_TABS_BYTES)

typedef LONG NTSTATUS;
extern "C" {
    NTSTATUS ExCreateThread(PHANDLE, DWORD, LPDWORD, PVOID, LPTHREAD_START_ROUTINE, LPVOID, DWORD);
    NTSTATUS KeDelayExecutionThread(CHAR WaitMode, BOOL Alertable, PLARGE_INTEGER Interval);
    VOID XapiThreadStartup(VOID (__cdecl *)(VOID *), PVOID, DWORD);
    VOID HalSendSMCMessage(PVOID Command, PVOID Response);
}

// Kernel-only sleep: Sleep() needs xapi runtime state
static VOID DelayMs(DWORD ms) {
    LARGE_INTEGER t;
    t.QuadPart = -(LONGLONG)ms * 10000;   // negative = relative, 100 ns units
    KeDelayExecutionThread(0, FALSE, &t); // 0 = KernelMode
}

// Allocation log slots (see D_BLK0): which block each pair of dwords describes
#define BLK_WORK    0                       // cached CPU work memory
#define BLK_PROBE   1                       // GPU probe block
#define BLK_FPS0    2                       // + entry: FPS block
#define BLK_DET0    (BLK_FPS0 + FB_ENTRIES) // + entry: detailed block
#define BLK_SLOTS   (BLK_DET0 + FB_ENTRIES)

// ======== Diagnostics ========
#if !DIAG_ENABLED
// Release build: only the entries the non-diagnostic code writes (g_frames needs D_FRAMES)
enum {
    D_MAGIC, D_STATE, D_PATCH, D_HOOKADDR, D_TRAMP, D_FRAMES, D_FPS, D_CMDVA, D_CMDPHYS,
    D_BUILDS, D_VERSION, D_ENABLED, D_TOGGLES, D_PADS, D_RUNS, D_STREAMLEN,
    D_CORNER, D_MODE, D_MODE_SW, D_DET_MEM, D_WSTAGE, D_WBEAT, D_SMC_N,
    D_COUNT
};
#else
enum {
    D_MAGIC,                                            // 0xD1A60100
    D_STATE,                                            // 1 = worker started, 2 = command memory allocated
    D_PATCH,                                            // 0xBAD = VdSwap mismatch (unpatched), 2 = trampoline ready, 3 = installed
    D_HOOKADDR, D_TRAMP,                                // addresses of HookVdSwap and the trampoline
    D_FRAMES, D_FPS,                                    // VdSwap calls seen (g_frames itself), last measured FPS
    D_QUEUED,                                           // frames that got the overlay
    D_SKIPPED,                                          // accepted frames that got nothing (no stream / memory / image, ring mismatch, exception)
    D_FB,                                               // front buffer of the last accepted frame (set when the gate record is recomputed)
    D_BUILDS, D_VERSION,                                // images published, current image version
    D_CMDVA, D_CMDPHYS,                                 // command memory: CPU and physical address
    D_REJ_GATE,                                         // frames rejected by the frame check
    D_LAST_D0, D_LAST_D1, D_LAST_D2, D_LAST_FB,         // fetch dwords and front buffer of the last rejected frame
    D_REJ_PTR, D_LAST_A,                                // accepted frames with a bad ring pointer, and that pointer
    D_REJ_NOCMD, D_REJ_NOIMG, D_REJ_FB, D_REJ_RING,     // skipped: no memory, no image, front buffer < 0xA0000000, ring mismatch
    D_LAST_RB0, D_LAST_RB4,                             // rb[0], rb[4] at the last ring mismatch
    D_EXC,                                              // exceptions inside the hook
    D_OK_D1,                                            // fetch dword 1 of the last accepted frame (set with D_FB)
    D_BAD_A,                                            // ring pointer at the last ring mismatch
    D_BAD0, D_BAD_LAST = D_BAD0 + 15,                   // rb[0..15] at the last ring mismatch
    D_ENABLED, D_TOGGLES,                               // 1 = shown; show / hide presses
    D_PADS,                                             // controllers XInput sees (bit 0 = pad 1)
    D_HIDDEN,                                           // frames not drawn: overlay hidden, or image in another pixel layout
    D_RUNS, D_STREAMLEN,                                // MEM_WRITE packets of the last published image, its stream length in dwords
    D_HOOK_TB_SUM, D_HOOK_TB_MAX, D_HOOK_TB_N,          // hook time after the real VdSwap (ticks, 49.875 MHz): sum, max, passes
    D_PREBUILT,                                         // streams prebuilt by the Worker
    D_PRE_TB_SUM, D_PRE_TB_MAX,                         // hook time before the real VdSwap: sum, max (ticks)
    D_SLOW_POST, D_SLOW_PRE,                            // after / before swap sections longer than SLOW_US
    D_CORNER,                                           // 0 top left, 1 top right, 2 bottom left, 3 bottom right
    D_FAST_MISS,                                        // StreamFor calls that missed both fast records
    D_MODE, D_MODE_SW,                                  // display mode 0..3, mode switches
    D_DET_MEM,                                          // detailed memory: 0 not tried, 1 ready, 2 unavailable
    D_ST_MIN, D_ST_AVG, D_ST_MAX, D_ST_LOW,             // last frame statistics (fps)
    D_WSTAGE,                                           // Worker: 1 idle, 4 stats, 5 RAM, 6 SMC, 7 detailed image, 8 prebuilding, 9 done
    D_WBEAT,                                            // Worker 0.5 s ticks (stops if it is stuck)
    D_SMC_N,                                            // SMC temperature reads
    D_PRB_CLK, D_PRB_B0, D_PRB_B1,                      // GPU probe: last raw words (CP clock, RBBM 0, RBBM 1)
    D_PRB_DCLK, D_PRB_DB0, D_PRB_DB1,                   // their deltas between the last two reads
    D_PRB_DTB,                                          // timebase delta of that interval (dClk ~ dTb * 10.02)
    D_PRB_PCT0, D_PRB_PCT1,                             // 100 * dB / dClk
    D_PRB_SETUP,                                        // counter setup packets sent
    D_OK_D3,                                            // fetch dword 3 of the last accepted frame (bits 1-12 = swizzle)
    D_LAST_B, D_LAST_F,                                 // VdSwap args b and f of the last rejected frame
    // Timing statistics, 3 dwords each (sum, max, count), in timebase ticks (D_G_IB: GPU CP clock, ~500 MHz)
    // Hook phases: pacing + fetch reads, gate check / recompute + RecordFrame, the real VdSwap (for scale), ring
    // signature check, StreamFor, writing the ring packets, barrier after the ring edit
    D_T_PEEK, D_T_GATE = D_T_PEEK + 3, D_T_SWAP = D_T_GATE + 3, D_T_RINGCHK = D_T_SWAP + 3,
    D_T_STREAM = D_T_RINGCHK + 3, D_T_WRITE = D_T_STREAM + 3, D_T_FENCE = D_T_WRITE + 3,
    // Worker: one 0.5 s tick; GatherDetail with its parts (FrameStats + GraphUpdate, ProbeGpu, CpuUsageUpdate,
    // ReadRamMB, ReadTemps on reading ticks only); image build; PrebuildStreams after a build; one fill inside it; PollToggle
    D_T_W_TICK = D_T_FENCE + 3, D_T_W_GATHER = D_T_W_TICK + 3, D_T_W_FSTATS = D_T_W_GATHER + 3,
    D_T_W_PROBE = D_T_W_FSTATS + 3, D_T_W_CPU = D_T_W_PROBE + 3, D_T_W_RAM = D_T_W_CPU + 3, D_T_W_SMC = D_T_W_RAM + 3,
    D_T_W_BUILD = D_T_W_SMC + 3, D_T_W_PREBUILD = D_T_W_BUILD + 3, D_T_W_FILL = D_T_W_PREBUILD + 3,
    D_T_W_POLL = D_T_W_FILL + 3,
    D_G_IB         = D_T_W_POLL + 3,       // GPU: CP clock ticks on the overlay stream
    // Frame pacing, measured in the hook while the overlay is shown
    D_F_SUM        = D_G_IB + 3,           // sum of frame intervals (0.1 ms units, intervals over 1 s excluded)
    D_F_SUMSQ,                             // sum of their squares
    D_F_MAX,                               // longest interval in ticks (never reset by the plugin)
    D_F_B0, D_F_B1, D_F_B2, D_F_B3, D_F_B4, D_F_B5,   // histogram: <= 18, 25, 34, 50, 100 ms, longer
    // Event counters: gate record recomputed; stream fills that rewrote everything; partial fills (FPS data only, or
    // only the changed detailed regions); detailed regions replayed from a cached list (no tile walk); prebuilds
    // skipped (buffer inactive); detailed images built from scratch / updated incrementally; FPS-only images built;
    // frames skipped with no ready stream (the Worker is asked to build it)
    D_GATE_MISS, D_FILL_FULL, D_FILL_DATA, D_FILL_LIST, D_PRE_SKIP, D_IMG_FULL, D_IMG_INCR, D_IMG_FPS, D_STREAM_MISS,
    // Packet and memory use (DIAG_ENABLED only)
    D_PKT_PEAK0, D_PKT_PEAK1, D_PKT_PEAK2, D_PKT_PEAK3,  // highest packet count of any published image, per mode: 0 FPS box, 1 FT line, 2 stats + graphs, 3 sensors
    D_MEM_WORK,                            // bytes requested for the cached CPU work memory
    D_MEM_CMD,                             // bytes requested for the write-combined GPU command memory
    D_DET_CLAMP,                           // unused (stays 0): regions cannot exceed their capacity
    D_W_STALL_N, D_W_STALL_SUM,            // Worker timed sections over W_STALL_TICKS (preempted, kept out of the averages): count, ticks
    D_FILL_PKTS,                           // MEM_WRITE packets written by detailed fills
    // Detailed stream split: static packets of the last built image, highest dynamic packet count of any published image
    // (compare with DETAIL_DYN_MAX), regions left out for lack of budget (should stay 0), static stream rewrites, how many
    // of them waited for the GPU, images never published because the static part did not fit, entries with memory
    D_DET_STATIC, D_DYN_PEAK, D_DYN_DROP, D_STAT_FILL, D_STAT_WAIT, D_STAT_OVER, D_DET_ENTS,
    // Where every allocation landed, 2 dwords per block slot (BLK_*): D_BLK0 + 2 * slot = physical address,
    // + 1 = bytes asked for; both 0 = not allocated. Sort the blocks by address: the gap to the next block is what
    // the block really took (page rounding included), provided the allocator placed them back to back
    D_BLK0, D_BLK_END = D_BLK0 + 2 * BLK_SLOTS - 1,
    // Frozen frame guard: 1 = frozen now, times it was entered, pixels read / matching in the last buffer tested
    D_FRZ_STATE, D_FRZ_ENTER, D_FRZ_READS, D_FRZ_MATCH,
    D_FRZ_RAW, D_FRZ_FILL, D_FRZ_XF,                    // sampled game pixel as read, the cover colour made from it, learned read-back order
    D_COUNT
};
#endif

static volatile DWORD g_diag[D_COUNT] = { 0xD1A60100 };
#define COUNT(i)    (g_diag[i] = g_diag[i] + 1)     // always on
#define STAGE(n)    (g_diag[D_WSTAGE] = (n))        // Worker only, always on

// Switchable diagnostics. TMARK starts a timer, TSTAT adds a duration to the 3 dwords at i, TLAP adds the time
// since the timer and restarts it from the same timebase read
#if DIAG_ENABLED
  static __forceinline void DiagMax(DWORD i, DWORD v) { if (v > g_diag[i]) g_diag[i] = v; }
  static __forceinline void DiagStat(DWORD i, DWORD ticks) {
      g_diag[i] = g_diag[i] + ticks;
      if (ticks > g_diag[i + 1]) g_diag[i + 1] = ticks;
      COUNT(i + 2);
  }

  #define DIAG_SET(i, v)  (g_diag[i] = (v))
  #define DIAG_MAX(i, v)  DiagMax((i), (DWORD)(v))
  #define DIAG_ADD(i)     COUNT(i)
  #define TNOW()          ((DWORD)__mftb())
  #define TMARK(v)        DWORD v = TNOW(); (void)v
  #define TSTAT(i, ticks) DiagStat((i), (DWORD)(ticks))
  static __forceinline void DiagLap(DWORD i, DWORD &v) {
      DWORD n = TNOW(); DiagStat(i, n - v); v = n;
  }

  #define TLAP(i, v)      DiagLap((i), (v))
  // Worker timers: a sample over W_STALL_TICKS is a preemption and updates only the max. leaf = also count it in
  // D_W_STALL_* (outer timers pass false, so one stall is not counted at every nesting level)
  #define W_STALL_TICKS   199500                    // 4 ms
  static __forceinline void DiagWork(DWORD i, DWORD ticks, bool leaf) {
      if (ticks <= W_STALL_TICKS) { DiagStat(i, ticks); return; }
      DiagMax(i + 1, ticks);
      if (leaf) { COUNT(D_W_STALL_N); g_diag[D_W_STALL_SUM] = g_diag[D_W_STALL_SUM] + ticks; }
  }

  static __forceinline void DiagWorkLap(DWORD i, DWORD &v) {
      DWORD n = TNOW(); DiagWork(i, n - v, true); v = n;
  }

  #define WSTAT(i, ticks)       DiagWork((i), (DWORD)(ticks), true)
  #define WSTAT_OUTER(i, ticks) DiagWork((i), (DWORD)(ticks), false)
  #define WLAP(i, v)            DiagWorkLap((i), (v))
#else
  #define DIAG_SET(i, v)  ((void)0)
  #define DIAG_MAX(i, v)  ((void)0)
  #define DIAG_ADD(i)     ((void)0)
  #define TNOW()          0
  #define TMARK(v)        DWORD v = 0; (void)v
  #define TSTAT(i, ticks) ((void)0)
  #define TLAP(i, v)      ((void)0)
  #define WSTAT(i, ticks)       ((void)0)
  #define WSTAT_OUTER(i, ticks) ((void)0)
  #define WLAP(i, v)            ((void)0)
#endif

// ======== State ========
// The frame counter lives in g_diag (D_FRAMES) so the hook does one store per frame. It drives the FPS number, so
// it is not part of the diagnostics switch
#define g_frames    (g_diag[D_FRAMES])
#if DIAG_ENABLED
// Hook-entry intervals of shown frames: sum and sum of squares, histogram, maximum. Hidden frames are not timed
// (the hook clears g_fLast), so the first shown frame is not an interval
static DWORD g_fLast = 0;
static __forceinline void FramePacing(DWORD now) {
    DWORD had = g_fLast; DWORD dt = now - had; g_fLast = now;
    if (!had) return;
    // 0.1 ms units without a divide: floor((dt + 1) * 861060 / 2^32) = dt / 4988 exactly up to 268 M ticks (5.4 s);
    // beyond that it may be one low, which only lands in the last bucket and the excluded sums
    DWORD ms10 = (DWORD)((((ULONGLONG)dt + 1) * 861060ULL) >> 32);
    DWORD bkt  = (ms10 <= 180) ? 0 : (ms10 <= 250) ? 1 : (ms10 <= 340) ? 2 : (ms10 <= 500) ? 3 : (ms10 <= 1000) ? 4 : 5;
    COUNT(D_F_B0 + bkt);
    if (dt > g_diag[D_F_MAX]) g_diag[D_F_MAX] = dt;
    if (ms10 <= 10000) {
        g_diag[D_F_SUM] = g_diag[D_F_SUM] + ms10; g_diag[D_F_SUMSQ] = g_diag[D_F_SUMSQ] + ms10 * ms10;
    }
}
#endif

// Frame times: written by the hook while the overlay is shown, read by the Worker
static volatile DWORD g_ftRing[FT_RING];
static volatile DWORD g_ftIdx  = 0;     // frames recorded since the last reset
static DWORD          g_ftLast = 0;     // timebase low word of the previous recorded frame

// Worker only: past FPS readouts, each with the ring index where its window ended
static DWORD g_fpsIdx = 0;              // ring index the next FPS window starts at
static WORD  g_fhFps[FPS_HIST];
static DWORD g_fhEnd[FPS_HIST];
static DWORD g_fhN    = 0;              // entries pushed since the last reset
__declspec(align(128)) static volatile DWORD g_tramp[32];
static volatile DWORD g_cmdVa = 0;      // probe block (write combined); nonzero = the GPU memory exists at all
static volatile DWORD g_fEntVa[FB_ENTRIES];    // per front buffer entry: its FPS block (0 = not allocated)
static DWORD  g_fEntBad = 0;            // entries whose FPS block allocation failed (retried at a mode change)

// Stream cache: slot = ((detailed ? FB_ENTRIES : 0) + entry) * 2 + (version & 1); FPS-only slots come first
//   entry[e]  a front buffer and its shape: geom = height | tiles per memory row << 12 | endian << 20 | whole visible tiles << 22
//   slot[s]   what the stream was written for: fb, key = boxOff | boxYo << 2 | endian (see BoxPos),
//             key2 = boxOff1 (detailed: | tiles across), ver = image version of its data (0 = unusable),
//             lay = pixel set of its headers
//   fast[0..1]  the hook's last two (fb, ver, key, key2) -> slot answers, so a game alternating two buffers always
//             hits. At most one record per slot; the Worker refills only invalid slots, so a matching record is never stale
struct FbEntry { volatile DWORD fb; volatile DWORD geom; };
struct SlotTag { volatile DWORD fb; volatile DWORD key; volatile DWORD key2; volatile DWORD ver; volatile DWORD lay; };

// phys = the slot's (dynamic) stream physical address (fixed once the entry's memory exists); sphys / scnt = the
// static stream of a detailed record (sphys 0 = none: FPS mode) and its packet count
struct FastRec { DWORD fb; DWORD ver; DWORD key; DWORD key2; DWORD slot; DWORD phys; DWORD sphys; DWORD scnt; };

// Verdict for the last frame, reused while the five raw dwords and the image cfg are unchanged. A zeroed record
// is a valid "rejected" answer
struct GateRec {
    DWORD fb, d0, d1, d2, d3;            // raw inputs
    DWORD cfg;                           // image cfg the box position was computed for
    DWORD ok;                            // passed the frame check
    DWORD pf;                            // PixDescOf(fmt, d3)
    DWORD geom;
    DWORD boxOff, boxOff1, boxYo;
};

// Everything the hook reads on a normal frame. The first 112 bytes (header 32, gate 48, fast[0] 32) are one cache
// line; fast[1] is only read when fast[0] misses. HotLineCheck breaks the build if a field pushes them out of it
struct HotState {
    volatile DWORD overlayOn;     // 1 = shown
    volatile DWORD boxVer;        // current image version, 0 = none yet
    volatile DWORD cmdPhys;       // physical address of the command memory, 0 = none
    volatile DWORD listCnt[2];    // packets per stream, per image parity
    volatile DWORD imgCfg[2];     // per parity: corner (bits 0-1) | display mode << 2 the image was laid out for
    volatile DWORD seen;          // bit (slot >> 1): buffer drawn this tick (set by the hook, cleared by the Worker)
    GateRec        gate;
    FastRec        fast[2];
    FbEntry        entry[FB_ENTRIES];
    SlotTag        slot[SLOT_COUNT * 2];
    volatile DWORD slotPhys[SLOT_COUNT * 2];    // stream physical address, 0 = no memory
    SlotTag        stat[SLOT_COUNT];            // static streams, index entry * 2 + parity: fb, key, key2, lay = image identity, ver = usable flag
    volatile DWORD statPhys[SLOT_COUNT];        // their physical addresses, 0 = no memory
    volatile DWORD imgLay[2];                   // per parity: identity of the image's static content (its g_detKey), 0 = none
    volatile DWORD statCnt[2];                  // per parity: packets of the image's static stream
    volatile DWORD seg[2][4 * DET_GROUPS];      // per parity, in packets: static start[3], static length[3], dynamic start[3], dynamic length[3]
};

__declspec(align(128)) static HotState g_hot = { OVERLAY_START_ON, 0, 0, { 0, 0 } };
typedef char HotLineCheck[(8 * 4 + sizeof(GateRec) + sizeof(FastRec) <= 128) ? 1 : -1];
static volatile DWORD g_corner = BOX_CORNER;             // corner the user asked for (Worker only)
#define g_overlayOn   (g_hot.overlayOn)
#define g_boxVer      (g_hot.boxVer)
#define g_cmdPhys     (g_hot.cmdPhys)
#define g_listCnt     (g_hot.listCnt)
static DWORD g_fbNext = 0;                              // round robin entry replacement
#define ALLOC_MISSES 2                                  // stream misses an entry must log before it gets GPU memory
static volatile DWORD g_entMiss[FB_ENTRIES];            // per entry, hook only: misses so far, saturates at ALLOC_MISSES
static volatile DWORD g_missReq = 0;                    // hook -> Worker: a frame found no ready stream
static volatile DWORD g_frzMute = 0;                    // Worker -> hook: queue no overlay (freeze probe)
static volatile DWORD g_frzSeen = 0;                    // hook -> Worker: buffers presented while muted
static bool           g_frz     = false;                // Worker: the frame is frozen, build cover images
static bool           g_imgCover = false;               // Worker: the published image is a cover image
static DWORD          g_pubFrame = 0;                   // Worker: frame count when that image was published
static DWORD          g_frzFill   = 0;                  // Worker: colour sampled next to the box when the freeze began
static bool           g_frzFillOk = false;              // ... and whether there is one
static DWORD          g_frzXf     = 0;                  // Worker: how this front buffer reads back, 1 + 0 as written / 1 byte swap per 16 bit / 2 full byte reverse / 3 half swap, 0 = not learned yet
static bool           g_frzHold   = false;              // Worker: multi-colour scene, so no new images are built while frozen
static bool           g_holdSkipped = false;            // Worker: a build was skipped by the hold, so rebuild once the game repaints
#define FROZEN_BG     (g_frzFillOk ? g_frzFill : BOX_BG_PIX)   // background of cover areas

// Buffers the Worker prebuilds for: HotState::seen of the last two ticks (all while hidden)
static volatile DWORD g_activeMask = 0xFFFFFFFF;
static DWORD          g_seenPrev   = 0xFFFFFFFF;

// Pointers into the Worker's cached CPU allocation. The current image is index g_boxVer & 1
static DWORD *g_boxImgs[2] = { 0, 0 };     // FPS box images, BOX_DWORDS each
static DWORD *g_wMask[2] = { 0, 0 };       // pixels to write: bit (x & 31) of [(y << 1) | (x >> 5)]
static DWORD  g_listLay[2];                // FPS image layout (digit count and corner), fixes the pixel set
static WORD  *g_slotPix = 0;               // per slot: image dword of each packet, for data-only rebuilds
static BYTE  *g_detImgs = 0;               // two images of DET_IMG_DWORDS bytes: palette indexes, tiled like the frame buffer
static DWORD *g_detPal[2] = { 0, 0 };      // per image: index -> pixel value (Worker's cached allocation)
static DWORD  g_detPalN[2] = { 0, 0 };     // entries in use
static DWORD *g_detMask[2] = { 0, 0 };     // pixels that get packets: lit grown by the 1 px halo
static DWORD *g_detLit[2] = { 0, 0 };      // text and graph pixels
static DWORD *g_detStat[2] = { 0, 0 };     // g_detMask without the dynamic regions

// One region of a detailed image: box rectangle (x1 / y1 excluded), place in its stream (off, in packets), packets
// written to it (cnt: used, or 0 when left out), packets its content needs (used), and a stamp that changes whenever
// its content does
struct DetRgn { DWORD x0, y0, x1, y1, off, cnt, used, stamp; };

// Region tables and slot state live in the Worker's cached allocation (see DET_STATE_BYTES); set up in Worker()
// before g_dCmdVa is published, and only used once a detailed mode exists
static DetRgn (*g_rgn)[DET_REGIONS] = 0;
static DWORD  g_rgnN[2];                   // regions in each image: static bands + the mode's number fields (+ graph regions in mode 2)
static DWORD  g_detLayId[2];               // changes on every full build of that image (never 0 once built)
static DWORD  g_detStampCtr = 0;
static DWORD  (*g_slotStamp)[DET_REGIONS] = 0;   // region stamps each detailed dynamic slot holds
static DWORD  (*g_slotUsed)[DET_REGIONS] = 0;    // stream offset + 1 each region of a detailed dynamic slot was written at (0 = none)
static DWORD  g_detStatN[2];               // static packets of each image (its static bands, packed)
static DWORD  g_statBytes = 0;             // static stream bytes per entry, measured at start-up (DetMeasureStatic)
static DWORD  g_statCap   = 0;             // ... and in packets
static DWORD  g_dynBytes  = DET_DYN_BYTES; // dynamic stream bytes per entry and parity
static volatile DWORD g_detReady = 0;      // 1 = the CPU side of the detailed mode exists (images, masks, tables)
static volatile DWORD g_dEntVa[FB_ENTRIES];    // per front buffer entry: its detailed block (0 = not allocated)
static DWORD  g_dEntBad = 0;               // entries whose allocation failed (retried when a detailed mode is chosen)
static WORD  *g_tiledTab = 0;              // byte offset of each pixel of a 64x32 (2 tile) block, see InitTiledTab (BOX_DWORDS entries)
static WORD  *g_invTab = 0;                // inverse for one tile: dword offset -> (y << 5) | x (1024 entries)

// GPU probe: four dwords written by the GPU in the spare end of the detailed memory (so unavailable without it):
// [0] CP clock after the stream, [1] RBBM 0, [2] RBBM 1, [3] CP clock before
static volatile DWORD *g_probeVa   = 0;
static volatile DWORD  g_probePhys = 0;
static volatile DWORD  g_probeArm  = 0;                  // send the counter setup packets with the next sample (set when mode 3 starts, the only mode that reads them; at start-up only with DIAG_ENABLED)
static volatile DWORD  g_probeWant = 1;                  // Worker wants a sample (one per tick); cleared by the hook
static volatile DWORD  g_probeSel[2] = { 1, 13 };        // RBBM events: NRT_BUSY (1), SX_BUSY (13)
static DWORD     g_prbClk, g_prbB0, g_prbB1, g_prbHave;
static ULONGLONG g_prbTb;
static DWORD     g_prbPct0, g_prbPct1;
static DWORD g_mode = 0;        // display mode, owned by the Worker (the hook sees it through imgCfg)

// ======== Pixel layout ========
// The layout is read from each frame. Descriptor: bit 0 = kind (0: 8:8:8:8, formats 6/50; 1: A2:10:10:10, formats
// 7/54), bits 1-2 / 3-4 / 5-6 = channel slot of red / green / blue (0 = lowest bits). Alpha takes the top bits, always
// opaque. PIX_DEFAULT = 8:8:8:8 as 0xAARRGGBB
#define PIX_DEFAULT  ((2u << 1) | (1u << 3) | (0u << 5))
static volatile DWORD g_pixFmt = PIX_DEFAULT;                              // last accepted frame (set by the hook)
static DWORD          g_buildFmt = PIX_DEFAULT;                            // latched once per image build
static volatile DWORD g_imgFmt[2] = { PIX_DEFAULT, PIX_DEFAULT };          // layout of each published image
static DWORD Ch10(DWORD c8) { return ((c8 << 2) | (c8 >> 6)) & 0x3FF; }

// d3 bits 1-12 = swizzle, 3 bits per output (R, G, B, A) naming the source slot. Unless R, G, B use three different
// slots among 0..2, the default order is assumed
static DWORD PixDescOf(DWORD fmt, DWORD d3) {
    DWORD kind = (fmt == 7 || fmt == 54) ? 1u : 0u; DWORD sw = (d3 >> 1) & 0xFFF;
    DWORD sR = sw & 7, sG = (sw >> 3) & 7, sB = (sw >> 6) & 7;
    if (sR > 2 || sG > 2 || sB > 2 || sR == sG || sR == sB || sG == sB) return kind | PIX_DEFAULT;
    return kind | (sR << 1) | (sG << 3) | (sB << 5);
}

// 0xRRGGBB -> frame buffer dword in the layout being built
static DWORD ColorToPixel(DWORD rgb) {
    DWORD p = g_buildFmt; DWORD kind = p & 1; DWORD bits = kind ? 10 : 8;
    DWORD r = (rgb >> 16) & 0xFF, g = (rgb >> 8) & 0xFF, b = rgb & 0xFF;
    if (kind) { r = Ch10(r); g = Ch10(g); b = Ch10(b); }
    DWORD out = kind ? 0xC0000000u : 0xFF000000u; out |= r << (((p >> 1) & 3) * bits);
    out |= g << (((p >> 3) & 3) * bits); out |= b << (((p >> 5) & 3) * bits);
    return out;
}

// ======== Frame access ========
// CPU address -> GPU physical address, 0 if unknown (0xE0000000+ needs an extra 0x1000)
static DWORD PhysOf(DWORD va) {
    if (va >= 0xA0000000u && va < 0xE0000000u) return va & 0x1FFFFFFFu;
    if (va >= 0xE0000000u)                     return (va & 0x1FFFFFFFu) + 0x1000u;
    return 0;
}

// Refuses unaligned addresses, the null page and the register window (reads there can have side effects)
static __forceinline bool PeekOk(DWORD a) {
    return !((a & 3) || a < 0x10000 || (a >= 0x7FC00000 && a < 0x80000000));
}

// ======== Streams ========
// Box position for an image cfg (corner | mode << 2). Horizontally whole tiles; vertically the top edge may fall
// inside a tile row (720 and 1080 are not multiples of 32): boxYo = pixels down inside the first row, boxOff1 = the
// next tile row (0 if boxYo is 0). Offsets are in bytes. cols = tiles per memory row (pitch / 32, the stride),
// vis = whole tiles of the visible width (width / 32, rounded down; less than cols when the rows are padded)
static __forceinline void BoxPos(DWORD cfg, DWORD cols, DWORD vis, DWORD hgt, DWORD &boxOff, DWORD &boxOff1, DWORD &boxYo) {
    DWORD corner = cfg & 3;
    DWORD bw   = (cfg >> 2) ? DET_TILES_W : 2;           // width in tiles
    DWORD bh   = (cfg >> 2) ? DET_H : 32;                // height in pixels
    DWORD col  = (corner & 1) ? (vis - bw - BOX_MARGIN_TILES) : BOX_MARGIN_TILES;
    DWORD y0 = (corner & 2) ? (hgt - bh - 32 * BOX_MARGIN_TILES) : (32 * BOX_MARGIN_TILES); DWORD tr0 = y0 >> 5;
    boxYo   = y0 & 31;
    boxOff  = (tr0 * cols + col) << 12;                  // 4096 bytes per tile
    boxOff1 = boxYo ? (((tr0 + 1) * cols + col) << 12) : 0;
}

// One frame-time sample; now = timebase low word at hook entry
static __forceinline void RecordFrame(DWORD now) {
    DWORD dt = now - g_ftLast; g_ftLast = now;
    if (dt < FT_MAX_TICKS) {                             // drops the first frame after a pause or restart
        DWORD i = g_ftIdx; g_ftRing[i & (FT_RING - 1)] = dt; g_ftIdx = i + 1;
    }
}

static bool SlotValid(DWORD slot, DWORD fb, DWORD ver, DWORD key, DWORD key2) {
    const SlotTag &t = g_hot.slot[slot];
    return t.fb == fb && t.key == key && t.key2 == key2 && t.ver == ver;
}

// Static stream s (entry * 2 + parity) holds this buffer, position and image layout (lay = the image's g_detKey). Its
// ver is only a "usable" flag (0 while the stream is being rewritten)
static bool StatValid(DWORD s, DWORD fb, DWORD key, DWORD key2, DWORD lay) {
    const SlotTag &t = g_hot.stat[s];
    return t.ver != 0 && t.fb == fb && t.key == key && t.key2 == key2 && t.lay == lay;
}

static __forceinline void CommitSlot(SlotTag &t, bool hdrOk, DWORD fb, DWORD key, DWORD key2, DWORD lay, DWORD ver) {
    __sync();                               // drain the write-combine buffers
    if (!hdrOk) { t.fb = fb; t.key = key; t.key2 = key2; t.lay = lay; }
    t.ver = ver;                            // written last: marks the slot usable
}

// Index of the lowest set bit of a nonzero dword (de Bruijn)
static const BYTE kLowBit[32] = {
    0, 1, 28, 2, 29, 14, 24, 3, 30, 22, 20, 15, 25, 17, 4, 8, 31, 27, 13, 23, 21, 19, 16, 7, 26, 12, 18, 6, 11, 5, 10, 9
};

static __forceinline DWORD LowBit(DWORD m) { return kLowBit[((m & (0u - m)) * 0x077CB531u) >> 27]; }
// Fills an FPS-only slot (Worker prebuild). off0 / off1 / yo: see BoxPos. A full build walks destination memory in
// address order, one packet per masked pixel. With a background the pixel set is fixed per layout, so later versions
// rewrite data only
static void FillSlot(DWORD slot, DWORD fb, DWORD ver, DWORD off0, DWORD off1, DWORD yo, DWORD endian) {
    volatile DWORD *cb = (volatile DWORD *)(g_fEntVa[slot >> 1] + (slot & 1) * SLOT_BYTES); const DWORD *img = g_boxImgs[ver & 1];
    WORD *pix = g_slotPix + slot * BOX_MAX_WRITES; DWORD cnt = g_listCnt[ver & 1];
    DWORD lay = g_listLay[ver & 1];
    DWORD key = off0 | (yo << 2) | endian;  // off0 is a multiple of 4096, so the low bits are free
    SlotTag &t = g_hot.slot[slot];
#if BOX_BACKGROUND
    bool hdrOk = (t.fb == fb && t.key == key && t.key2 == off1 && t.lay == lay);
#else
    bool hdrOk = false;                     // the lit pixels change with the number
#endif
    t.ver = 0;                              // data is about to change
    if (hdrOk) {
        DIAG_ADD(D_FILL_DATA);
        for (DWORD w = 0; w < cnt; w++) cb[w * 3 + 2] = img[pix[w]];
    } else {
        DIAG_ADD(D_FILL_FULL); t.fb = 0; const DWORD *mask = g_wMask[ver & 1];
        DWORD base[2] = { PhysOf(fb + off0), off1 ? PhysOf(fb + off1) : 0 };
        DWORD rows = yo ? 2 : 1;            // tile rows touched
        DWORD n = 0, w = 0;
        for (DWORD r = 0; r < rows; r++) {
            for (DWORD tile = 0; tile < 2; tile++) {
                DWORD any = 0;                      // nothing masked in this tile: no packets
                for (DWORD ly = 0; ly < 32; ly++) {
                    DWORD by = ly + (r ? 32 : 0) - yo;
                    if (by < 32) any |= mask[(by << 1) | tile];
                }
                if (!any) continue;
                DWORD tb = base[r] + tile * 4096;
                for (DWORD o = 0; o < 1024; o++) {
                    DWORD inv = g_invTab[o]; DWORD lx = inv & 31;
                    DWORD by  = (inv >> 5) + (r ? 32 : 0) - yo;   // box row; out of range (wraps) outside the box
                    if (by >= 32) continue;
                    if (!((mask[(by << 1) | tile] >> lx) & 1)) continue;
                    DWORD ii = g_tiledTab[(by << 6) | (tile << 5) | lx] >> 2; pix[w++] = (WORD)ii;
                    cb[n++]  = 0xC0013D00;                    // MEM_WRITE, one data dword
                    cb[n++]  = (tb + (o << 2)) | endian;      // physical address | frame endian bits
                    cb[n++]  = img[ii];
                }
            }
        }
    }
    CommitSlot(t, hdrOk, fb, key, off1, lay, ver);
}

// Bits of mask word w that lie inside columns x0..x1-1 (the word must overlap them)
static __forceinline DWORD ColMask(DWORD w, DWORD x0, DWORD x1) {
    DWORD base = w << 5; DWORD lo = (x0 > base) ? x0 - base : 0; DWORD hi = (x1 < base + 32) ? x1 - base : 32;
    return (0xFFFFFFFFu >> (32 - (hi - lo))) << lo;
}

// Writes one packet per masked pixel of a region, tile by tile in address order, and returns the count
static DWORD WalkRegion(volatile DWORD *cb, const BYTE *img, const DWORD *pal, const DWORD *mask, const DetRgn &g, DWORD yo, DWORD endian, const DWORD *tbase) {
    DWORD n = 0;
    for (DWORD r = (g.y0 + yo) >> 5; r <= (g.y1 - 1 + yo) >> 5; r++) {
        for (DWORD tx = g.x0 >> 5; tx <= (g.x1 - 1) >> 5; tx++) {
            // occ: one bit per dword offset of this destination tile that gets a packet
            DWORD occ[32]; DWORD any = 0; DWORD cm = ColMask(tx, g.x0, g.x1);
            for (DWORD q = 0; q < 32; q++) occ[q] = 0;
            for (DWORD ly = 0; ly < 32; ly++) {
                DWORD by = ly + (r << 5) - yo;
                if (by < g.y0 || by >= g.y1) continue;
                DWORD m = mask[by * DET_TILES_W + tx] & cm; any |= m;
                while (m) {
                    DWORD o = g_tiledTab[(ly << 6) | LowBit(m)] >> 2; occ[o >> 5] |= 1u << (o & 31); m &= m - 1;
                }
            }
            if (!any) continue;                                 // empty tile
            DWORD tile = r * DET_TILES_W + tx; DWORD tb = tbase[tile];
            for (DWORD q = 0; q < 32; q++) {                    // ascending offsets = address order
                DWORD m = occ[q];
                while (m) {
                    DWORD o = (q << 5) | LowBit(m); m &= m - 1; DWORD inv = g_invTab[o]; DWORD lx = inv & 31;
                    DWORD by  = (inv >> 5) + (r << 5) - yo;
                    DWORD ii  = ((by >> 5) * DET_TILES_W + tx) * 1024 + (g_tiledTab[((by & 31) << 6) | lx] >> 2);
                    cb[n * 3 + 0] = 0xC0013D00;                 // MEM_WRITE, one data dword
                    cb[n * 3 + 1] = (tb + (o << 2)) | endian; cb[n * 3 + 2] = pal[img[ii]]; n++;
                }
            }
        }
    }
    return n;
}

// Physical address of each tile of the box (tpr = tiles per memory row), starting at the box's first tile
static void TileBases(DWORD *tbase, DWORD fb, DWORD off0, DWORD yo, DWORD tpr) {
    DWORD p0 = PhysOf(fb + off0); DWORD rows = DET_TILES_H + (yo ? 1 : 0);
    for (DWORD r = 0; r < rows; r++)
        for (DWORD tx = 0; tx < DET_TILES_W; tx++) tbase[r * DET_TILES_W + tx] = p0 + (r * tpr + tx) * 4096;
}

// Waits until the GPU cannot still be executing an overlay stream the hook queued before this call (the hook must
// already refuse to queue it): DRAIN_FRAMES more VdSwap calls, or DRAIN_MAX_MS
static void DrainWait() {
    DWORD f0 = g_frames;
    for (DWORD ms = 0; ms < DRAIN_MAX_MS && (g_frames - f0) < DRAIN_FRAMES; ms += 10) DelayMs(10);
}

// FillSlot for the detailed box's DYNAMIC stream; tpr = tiles per memory row. A slot already holding this layout for
// this buffer gets only the regions whose content or place in the stream changed, otherwise all of them. Regions are
// packed back to back with no padding (the stream length is exact), so a region written earlier stays valid while its
// offset and stamp are unchanged. Only the Worker fills streams
static void FillDetailSlot(DWORD slot, DWORD fb, DWORD ver, DWORD off0, DWORD off1, DWORD yo, DWORD endian, DWORD tpr) {
    DWORD ds = slot - SLOT_COUNT; DWORD par = ver & 1;
    volatile DWORD *cb = (volatile DWORD *)(g_dEntVa[ds >> 1] + 2 * g_statBytes + par * g_dynBytes);
    const BYTE *img = g_detImgs + par * DET_IMG_DWORDS; const DWORD *pal = g_detPal[par]; DWORD lay = g_detLayId[par];
    DWORD key = off0 | (yo << 2) | endian; DWORD key2 = off1 | tpr; SlotTag &t = g_hot.slot[slot];
    DWORD *have = g_slotStamp[ds]; DWORD *haveOff = g_slotUsed[ds];
    bool hdrOk = (t.fb == fb && t.key == key && t.key2 == key2 && t.lay == lay);
    bool live  = (t.ver != 0);                      // the hook may still have frames queued that read this stream
    t.ver = 0; __sync();                            // unusable: the hook skips the overlay until this is committed
    if (live && !hdrOk) DrainWait();                // let the GPU finish them before the stream is re-addressed
    if (hdrOk) {
        DIAG_ADD(D_FILL_DATA);
    } else {
        DIAG_ADD(D_FILL_FULL); t.fb = 0;
        for (DWORD r = 0; r < DET_REGIONS; r++) { have[r] = 0; haveOff[r] = 0; }   // content unknown
    }
    DWORD tbase[(DET_TILES_H + 1) * DET_TILES_W]; TileBases(tbase, fb, off0, yo, tpr);
    for (DWORD r = DET_STATIC_RGNS; r < g_rgnN[par]; r++) {
        const DetRgn &g = g_rgn[par][r];
        if (!g.cnt) { have[r] = 0; haveOff[r] = 0; continue; }          // left out of this image
        if (have[r] == g.stamp && haveOff[r] == g.off + 1) continue;    // the slot already holds this content here
        DWORD n = WalkRegion(cb + g.off * 3, img, pal, g_detMask[par], g, yo, endian, tbase);
        DIAG_SET(D_FILL_PKTS, g_diag[D_FILL_PKTS] + n); (void)n;   // n is only read by the diagnostics
        have[r] = g.stamp; haveOff[r] = g.off + 1;
    }
    CommitSlot(t, hdrOk, fb, key, key2, lay, ver);
}

// The static stream of entry e, built from image ver's static bands (the other parity's are identical while it holds
// the same layout). live = the hook may still have frames queued that use the old content: the stream is marked
// unusable first, then DrainWait() lets the GPU finish them before it is overwritten
static void FillDetailStatic(DWORD e, DWORD fb, DWORD ver, DWORD off0, DWORD off1, DWORD yo, DWORD endian, DWORD tpr, bool live) {
    DWORD par = ver & 1; volatile DWORD *cb = (volatile DWORD *)(g_dEntVa[e] + par * g_statBytes);
    const BYTE *img = g_detImgs + par * DET_IMG_DWORDS; const DWORD *pal = g_detPal[par];
    DWORD key = off0 | (yo << 2) | endian; DWORD key2 = off1 | tpr; SlotTag &t = g_hot.stat[e * 2 + par];
    t.ver = 0; __sync();                            // unusable: the hook skips the overlay until this is committed
    if (live) { DrainWait(); DIAG_ADD(D_STAT_WAIT); }
    DWORD tbase[(DET_TILES_H + 1) * DET_TILES_W]; TileBases(tbase, fb, off0, yo, tpr);
    for (DWORD b = 0; b < DET_STATIC_RGNS; b++) {
        const DetRgn &g = g_rgn[par][b];
        if (g.cnt) WalkRegion(cb + g.off * 3, img, pal, g_detStat[par], g, yo, endian, tbase);
    }
    DIAG_ADD(D_STAT_FILL);
    CommitSlot(t, false, fb, key, key2, g_hot.imgLay[par], 1);
}

static __forceinline DWORD SlotIndex(DWORD mode, DWORD e, DWORD ver) {
    return ((mode ? 1 : 0) * FB_ENTRIES + e) * 2 + (ver & 1);
}

static PVOID PhysAlloc(DWORD bytes, DWORD protect);     // defined with the Worker

// Records where a block landed (D_BLK0): physical address and the bytes asked for, or zeros for a failed / freed block
static __forceinline void LogBlock(DWORD slot, PVOID p, DWORD bytes) {
    DIAG_SET(D_BLK0 + 2 * slot,     p ? PhysOf((DWORD)p) : 0);
    DIAG_SET(D_BLK0 + 2 * slot + 1, p ? bytes : 0);
}

// Write combined GPU block, logged in its slot
static PVOID GpuAlloc(DWORD bytes, DWORD slot) {
    PVOID p = PhysAlloc(bytes, PAGE_READWRITE | PAGE_WRITECOMBINE);
    LogBlock(slot, p, bytes);
    return p;
}

// The FPS block of front buffer entry e, allocated on first need (Worker only): [stream, parity 0][stream, parity 1]
static bool EnsureFpsMem(DWORD e) {
    if (g_fEntVa[e]) return true;
    if (g_fEntBad & (1u << e)) return false;
    DWORD bytes = 2 * SLOT_BYTES;
    PVOID p = GpuAlloc(bytes, BLK_FPS0 + e); DWORD va = (DWORD)p; DWORD ph = p ? PhysOf(va) : 0;
    if (!ph) {
        if (p) XPhysicalFree(p);
        LogBlock(BLK_FPS0 + e, 0, 0);
        g_fEntBad |= 1u << e; return false;
    }
    g_hot.slotPhys[e * 2 + 0] = ph;
    g_hot.slotPhys[e * 2 + 1] = ph + SLOT_BYTES;
    __sync();
    g_fEntVa[e] = va; DIAG_SET(D_MEM_CMD, g_diag[D_MEM_CMD] + bytes);
    return true;
}

// The detailed block of front buffer entry e, allocated on first need (Worker only):
// [static 0][static 1][dynamic 0][dynamic 1]
static bool EnsureDetMem(DWORD e) {
    if (g_dEntVa[e]) return true;
    if (g_dEntBad & (1u << e)) return false;
    DWORD bytes = 2 * g_statBytes + 2 * g_dynBytes;
    PVOID p = GpuAlloc(bytes, BLK_DET0 + e); DWORD va = (DWORD)p; DWORD ph = p ? PhysOf(va) : 0;
    if (!ph) {
        if (p) XPhysicalFree(p);
        LogBlock(BLK_DET0 + e, 0, 0);
        g_dEntBad |= 1u << e; return false;
    }
    g_hot.statPhys[e * 2 + 0] = ph;
    g_hot.statPhys[e * 2 + 1] = ph + g_statBytes;
    g_hot.slotPhys[SLOT_COUNT + e * 2 + 0] = ph + 2 * g_statBytes;
    g_hot.slotPhys[SLOT_COUNT + e * 2 + 1] = ph + 2 * g_statBytes + g_dynBytes;
    __sync();
    g_dEntVa[e] = va; DIAG_SET(D_MEM_CMD, g_diag[D_MEM_CMD] + bytes); DIAG_ADD(D_DET_ENTS);
    return true;
}

// Hook side, slow path (both fast records missed): finds or assigns this buffer's entry. Returns the fast record
// holding the slot and its stream address, or 0 when the buffer has no stream for this image version yet. The hook
// never builds streams (a full detailed fill is thousands of packets): it sets g_missReq, the Worker builds the
// stream within one poll, and the overlay is skipped for those frames
static const FastRec *StreamSlow(DWORD fb, DWORD ver, DWORD mode, DWORD key, DWORD key2, DWORD geom) {
    DIAG_ADD(D_FAST_MISS);
    DWORD e = 0;                            // find or assign this buffer's entry
    for (; e < FB_ENTRIES; e++) if (g_hot.entry[e].fb == fb) break;
    if (e == FB_ENTRIES) {
        e = g_fbNext++ % FB_ENTRIES;
        g_hot.fast[0].fb    = 0;            // the Worker may now rebuild this entry's slots for the new buffer,
        g_hot.fast[1].fb    = 0;            // so no record may still point at them
        g_hot.entry[e].fb   = 0;            // unpublish, so the Worker never pairs the old buffer with the new shape
        g_entMiss[e]        = 0;            // a new buffer starts with no history
        __sync();
        g_hot.entry[e].geom = geom;
        __sync();
        g_hot.entry[e].fb   = fb;           // published last
    } else if (g_hot.entry[e].geom != geom) {
        g_hot.entry[e].geom = geom;
    }
    DWORD slot = SlotIndex(mode, e, ver);
    // A detailed frame needs both its dynamic stream and the entry's static stream (for this image's layout)
    DWORD st = e * 2 + (ver & 1);
    if (!SlotValid(slot, fb, ver, key, key2) || (mode && !StatValid(st, fb, key, key2, g_hot.imgLay[ver & 1]))) {
        if (g_entMiss[e] < ALLOC_MISSES) g_entMiss[e] = g_entMiss[e] + 1;   // before g_missReq, so the Worker sees it
        g_missReq = 1; DIAG_ADD(D_STREAM_MISS);
        return 0;
    }
    // Remember the answer: f0 moves down to f1 unless it is for the same slot
    FastRec &f0 = g_hot.fast[0]; FastRec &f1 = g_hot.fast[1];
    if (f0.slot != slot) {
        f1.fb = f0.fb; f1.ver = f0.ver; f1.key = f0.key; f1.key2 = f0.key2; f1.slot = f0.slot; f1.phys = f0.phys;
        f1.sphys = f0.sphys; f1.scnt = f0.scnt;
    }
    f0.fb = fb; f0.ver = ver; f0.key = key; f0.key2 = key2; f0.slot = slot; f0.phys = g_hot.slotPhys[slot];
    f0.sphys = mode ? g_hot.statPhys[st] : 0; f0.scnt = mode ? g_hot.statCnt[ver & 1] : 0;
    return &f0;
}

// Hook side: the fast record (slot + stream address) for this buffer and image version, 0 if there is no stream yet
static __forceinline const FastRec *StreamFor(DWORD fb, DWORD ver, DWORD mode, DWORD boxOff, DWORD boxOff1, DWORD boxYo, DWORD endian, DWORD geom) {
    DWORD key = boxOff | (boxYo << 2) | endian; DWORD key2 = boxOff1 | (mode ? ((geom >> 12) & 0xFF) : 0);
    const FastRec &f0 = g_hot.fast[0];
    if (f0.fb == fb && f0.ver == ver && f0.key == key && f0.key2 == key2) return &f0;
    const FastRec &f1 = g_hot.fast[1];
    if (f1.fb == fb && f1.ver == ver && f1.key == key && f1.key2 == key2) return &f1;
    return StreamSlow(fb, ver, mode, key, key2, geom);
}

// Worker side: builds streams of one image version for the known buffers. Called with ver + 1 after a build (those
// slots have the other parity, last used at least 0.5 s ago) and with the current version for invalid slots only.
// force = also while hidden and for inactive buffers
static void PrebuildStreams(DWORD ver, bool force) {
    if (!g_cmdVa || !ver || !g_listCnt[ver & 1]) return;
    if (!force && !g_overlayOn) return;
    DWORD cfg = g_hot.imgCfg[ver & 1]; DWORD mode = cfg >> 2;
    if (mode && !g_detReady) return;
    DWORD active = g_activeMask;
    DWORD pending = 0;                      // slots to fill: pass 0 counts them, pass 1 fills
    bool drained = false;                   // one DrainWait covers every entry rewritten in this call
    for (DWORD pass = 0; pass < 2; pass++) {
        for (DWORD e = 0; e < FB_ENTRIES; e++) {
            DWORD fb = g_hot.entry[e].fb;
            if (!fb) continue;
            // skip buffers not presented lately (either mode's bit counts, so a mode switch still prebuilds)
            if (!force && !(((active >> e) | (active >> (FB_ENTRIES + e))) & 1)) {
                if (pass) DIAG_ADD(D_PRE_SKIP);
                continue;
            }
            DWORD geom = g_hot.entry[e].geom; DWORD cols = (geom >> 12) & 0xFF; DWORD vis = (geom >> 22) & 0xFF;
            if (!cols || !vis) continue;
            DWORD hgt = geom & 0xFFF; DWORD endi = (geom >> 20) & 3; DWORD off, off1, yo;
            BoxPos(cfg, cols, vis, hgt, off, off1, yo); // position for this image's corner and mode
            DWORD key = off | (yo << 2) | endi; DWORD slot = SlotIndex(mode, e, ver);
            DWORD key2 = off1 | (mode ? cols : 0);
            bool dynOk  = SlotValid(slot, fb, ver, key, key2);
            DWORD st    = e * 2 + (ver & 1);
            bool statOk = !mode || StatValid(st, fb, key, key2, g_hot.imgLay[ver & 1]);
            if (dynOk && statOk) continue;
            if (!pass) { pending++; continue; }
            // No memory yet and the hook has not missed on this buffer twice: it was presented once (stale), so it gets none
            if (!(mode ? g_dEntVa[e] : g_fEntVa[e]) && g_entMiss[e] < ALLOC_MISSES) continue;
            TMARK(tf);
            if (mode) {
                if (!EnsureDetMem(e)) continue;
                if (!statOk) {
                    // Each parity has its own static stream, so the next image's is built while the live one keeps
                    // drawing. A used stream may still be queued on the GPU: drain once before rewriting it
                    bool used = g_hot.stat[st].ver != 0;
                    FillDetailStatic(e, fb, ver, off, off1, yo, endi, cols, used && !drained);
                    if (used) drained = true;
                }
                if (!dynOk) FillDetailSlot(slot, fb, ver, off, off1, yo, endi, cols);
            } else {
                if (!EnsureFpsMem(e)) continue;
                FillSlot(slot, fb, ver, off, off1, yo, endi);
            }
            WSTAT(D_T_W_FILL, TNOW() - tf); DIAG_ADD(D_PREBUILT);
        }
    }
}

// ======== Hook ========
typedef DWORD (*VdSwapFn)(PVOID, PVOID, PVOID, PVOID, PVOID, PVOID, PVOID, PVOID, PVOID, PVOID);
// REG_TO_MEM: the GPU copies one register to physical address dst (| 2 = endian bits)
static __forceinline void RegToMem(volatile DWORD *q, DWORD &u, DWORD reg, DWORD dst) {
    q[u++] = 0xC0013E00; q[u++] = reg; q[u++] = dst | 2;
}

// a = VdSwap's 64-dword ring block, b = front buffer texture fetch constant, f = front buffer address pointer
static DWORD HookVdSwap(PVOID a, PVOID b, PVOID c, PVOID d, PVOID e, PVOID f, PVOID g, PVOID h, PVOID i, PVOID j) {
    g_frames = g_frames + 1;                     // D_FRAMES
    if (!g_overlayOn) {                          // hidden: count the frame and let VdSwap run untouched
        DIAG_ADD(D_HIDDEN);
#if DIAG_ENABLED
        g_fLast = 0;                             // pacing is timed only while shown
#endif
        return ((VdSwapFn)(PVOID)&g_tramp[0])(a, b, c, d, e, f, g, h, i, j);
    }
#if DIAG_ENABLED
    ULONGLONG tp0 = __mftb();   // hook entry
    DWORD tl = (DWORD)tp0;      // lap timer (TLAP)
    FramePacing((DWORD)tp0);
#endif
    // *f (front buffer address) and the four fetch constant dwords at b are read in one guarded block inline (no
    // call or by-reference outputs: __forceinline is often refused for a function holding __try). A bad address
    // leaves 0xDEADDEAD in all five, which the frame check rejects. All loads are issued before any store, so
    // their cache misses overlap
    DWORD fb = 0xDEADDEAD, d0 = 0xDEADDEAD, d1 = 0xDEADDEAD, d2 = 0xDEADDEAD, d3 = 0xDEADDEAD;
    {
        DWORD fa = (DWORD)f, ba = (DWORD)b;
        if (PeekOk(fa) && PeekOk(ba) && PeekOk(ba + 12)) {
            __try {
                volatile DWORD *bp = (volatile DWORD *)ba; DWORD tf = *(volatile DWORD *)fa;
                DWORD t0 = bp[0], t1 = bp[1], t2 = bp[2], t3 = bp[3]; fb = tf; d0 = t0; d1 = t1; d2 = t2; d3 = t3;
            } __except (EXCEPTION_EXECUTE_HANDLER) {
                fb = d0 = d1 = d2 = d3 = 0xDEADDEAD;
            }
        }
    }
    TLAP(D_T_PEEK, tl);
    DWORD ver = g_boxVer;                        // read once: image, cfg and stream tags must agree
    DWORD cfg = g_hot.imgCfg[ver & 1]; GateRec &gr = g_hot.gate;
    if (gr.fb != fb || gr.d0 != d0 || gr.d1 != d1 || gr.d2 != d2 || gr.d3 != d3 || gr.cfg != cfg) {
        DIAG_ADD(D_GATE_MISS); DWORD pitch = ((d0 >> 22) & 0x1FF) * 32; DWORD fmt = d1 & 0x3F;
        DWORD wid = (d2 & 0x1FFF) + 1; DWORD hgt = ((d2 >> 13) & 0x1FFF) + 1;
        // Frame check: tiled 32-bit supported format, pitch at least the width (rows may be padded to whole tiles),
        // size within MODE_*
        bool okNew = ((d0 >> 31) == 1 && (fmt == 6 || fmt == 50 || fmt == 7 || fmt == 54) &&
                      pitch >= wid && pitch <= MODE_MAX_W && wid >= MODE_MIN_W && wid <= MODE_MAX_W &&
                      hgt >= MODE_MIN_H && hgt <= MODE_MAX_H &&
                      fb >= 0xA0000000 && (fb & 0xFFF) == 0 && fb == (d1 & 0xFFFFF000));
        DWORD cols = pitch >> 5;                 // tiles per memory row (the stride)
        DWORD vis  = wid >> 5;                   // whole tiles of the visible width
        DWORD bo = 0, bo1 = 0, byo = 0;
        if (okNew) BoxPos(cfg, cols, vis, hgt, bo, bo1, byo);
        gr.ok = okNew ? 1 : 0; gr.pf = okNew ? PixDescOf(fmt, d3) : 0;
        gr.geom = hgt | (cols << 12) | (((d1 >> 6) & 3) << 20) | (vis << 22); gr.boxOff = bo; gr.boxOff1 = bo1;
        gr.boxYo   = byo;
        gr.fb = fb; gr.d0 = d0; gr.d1 = d1; gr.d2 = d2; gr.d3 = d3; gr.cfg = cfg;   // key last
#if DIAG_ENABLED
        if (okNew) { g_diag[D_OK_D1] = d1; g_diag[D_OK_D3] = d3; g_diag[D_FB] = fb; }   // they only change with the record
#endif
    }
    bool ok = (gr.ok != 0); DWORD pf = gr.pf; DWORD geom = gr.geom;
    DWORD boxOff = gr.boxOff, boxOff1 = gr.boxOff1, boxYo = gr.boxYo; DWORD mode = cfg >> 2;
    DWORD fbEndian = (geom >> 20) & 3;
    bool  fmtOk    = true;                       // false = the image was built for another pixel layout
    if (ok) {
        if (g_pixFmt != pf) g_pixFmt = pf;       // the Worker rebuilds the image for it
        fmtOk = (g_imgFmt[ver & 1] == pf);
        // The overlay is shown here (the hidden case returned at the top), so it is not read again
#if DIAG_ENABLED
        RecordFrame((DWORD)tp0);
#else
        RecordFrame((DWORD)__mftb());
#endif
    }
    TLAP(D_T_GATE, tl);
#if DIAG_ENABLED
    if (!ok) {
        COUNT(D_REJ_GATE);
        g_diag[D_LAST_D0] = d0; g_diag[D_LAST_D1] = d1; g_diag[D_LAST_D2] = d2; g_diag[D_LAST_FB] = fb;
        g_diag[D_LAST_B] = (DWORD)b; g_diag[D_LAST_F] = (DWORD)f;
    }
    ULONGLONG tpre = __mftb(); DWORD pre = (DWORD)(tpre - tp0); g_diag[D_PRE_TB_SUM] = g_diag[D_PRE_TB_SUM] + pre;
    if (pre > g_diag[D_PRE_TB_MAX]) g_diag[D_PRE_TB_MAX] = pre;
    if (pre > SLOW_TICKS) COUNT(D_SLOW_PRE);
    tl = (DWORD)tpre;
#endif
    DWORD ret = ((VdSwapFn)(PVOID)&g_tramp[0])(a, b, c, d, e, f, g, h, i, j);
#if DIAG_ENABLED
    ULONGLONG tb0 = __mftb();   // from here on only the overlay's own work is timed
    TSTAT(D_T_SWAP, (DWORD)tb0 - tl); tl = (DWORD)tb0;
#endif
    if (ok && !fmtOk) {
        DIAG_ADD(D_HIDDEN);
    } else if (ok && (((DWORD)a) & 3) == 0 && ((DWORD)a) >= 0xA0000000) {
        __try {
            volatile DWORD *rb = (volatile DWORD *)a; DWORD r0 = rb[0]; DWORD r4 = rb[4];
            // Where VdSwap put its fence packet (kernel VdSwap dump, 0x800C8B90):
            //   k = 0   normal: rb[0..3] fence, rb[4] NOP header (C03A1000)
            //   k = 10  D3D passed its own swap command buffer: rb[0..6] fetch constant 15 write,
            //           rb[7..9] INDIRECT_BUFFER, rb[10..13] fence, rb[14] NOP header (C0301000)
            DWORD k = 0xFFFFFFFF;
            if (r0 == 0xC0025800 && r4 == 0xC03A1000) k = 0;
            else if (rb[7] == 0xC0013F00 && rb[10] == 0xC0025800 && rb[14] == 0xC0301000) k = 10;
            TLAP(D_T_RINGCHK, tl);
            const FastRec *sr = 0;                          // slot and stream address of this frame's stream
            if (g_cmdPhys && ver && fb >= 0xA0000000u && k != 0xFFFFFFFF)
                sr = StreamFor(fb, ver, mode, boxOff, boxOff1, boxYo, fbEndian, geom);
            if (sr && g_frzMute) {                          // freeze probe: this frame gets no overlay
                g_frzSeen |= 1u << (sr->slot >> 1);
            } else if (sr) {
                TLAP(D_T_STREAM, tl);
                volatile DWORD *q = rb + k;                 // q[0..3] = fence packet, q[4] = NOP header
                DWORD u = 4;                                // next free dword
                // One probe sample per Worker tick: CP clock before and after the stream, RBBM counters after
#if DIAG_ENABLED
                bool sample = (g_probePhys != 0) && (g_probeWant || g_probeArm);          // every mode, so mode 0 gets a G_IB sample too
#else
                bool sample = (g_probePhys != 0) && mode && (g_probeWant || g_probeArm);   // release: only the detailed modes
#endif
                if (sample) {
                    if (g_probeArm) {                       // counter setup as D3D's P_SPCE sends it (header = register)
                        g_probeArm = 0;
                        q[u++] = 0x000001E6; q[u++] = 0;                            // CP counter 0: CP_COUNT
                        q[u++] = 0x00000395; q[u++] = g_probeSel[0] & 0xFF;         // RBBM counter 0 event
                        q[u++] = 0x00000396; q[u++] = g_probeSel[1] & 0xFF;         // RBBM counter 1 event
                        q[u++] = 0x000001F5; q[u++] = 0;                            // CP_PERFMON_CNTL = 0
                        q[u++] = 0x000021F9; q[u++] = 23;                           // PERFCOUNTER_START
                        q[u++] = 0x000001F5; q[u++] = 1;                            // CP_PERFMON_CNTL = 1
                        DIAG_ADD(D_PRB_SETUP);
                    }
                    g_probeWant = 0; RegToMem(q, u, 0x1E7, g_probePhys + 12);
                }
                // Segments alternate static / dynamic in scan order so the top rows reach the frame buffer before
                // scanout does (see DET_GROUPS). Up to 6 IBs = 18 dwords; the ring block has room for them
                if (sr->sphys) {                            // detailed: (static, dynamic) segments in scan order, top rows first
                    const volatile DWORD *sg = g_hot.seg[ver & 1];
                    for (DWORD gi = 0; gi < DET_GROUPS; gi++) {
                        DWORD sl = sg[DET_GROUPS + gi], dl = sg[3 * DET_GROUPS + gi];
                        if (sl) { q[u++] = 0xC0013F00; q[u++] = sr->sphys + sg[gi] * 12;                  q[u++] = sl * 3; }
                        if (dl) { q[u++] = 0xC0013F00; q[u++] = sr->phys  + sg[2 * DET_GROUPS + gi] * 12; q[u++] = dl * 3; }
                    }
                } else {
                    q[u++] = 0xC0013F00;                    // INDIRECT_BUFFER
                    q[u++] = sr->phys;
                    q[u++] = g_listCnt[ver & 1] * 3;        // length in dwords
                }
                if (sample) {
                    RegToMem(q, u, 0x1E7, g_probePhys + 0); RegToMem(q, u, 0x397, g_probePhys + 4);
                    RegToMem(q, u, 0x399, g_probePhys + 8);
                }
                q[u] = 0xC0001000 | ((62 - k - u) << 16);   // NOP over the rest, up to rb[63]
                TLAP(D_T_WRITE, tl);
                __sync();                                   // always the full barrier: __lwsync / __eieio measured no faster and risk missed frames or flicker
                TLAP(D_T_FENCE, tl);
                DWORD sb = 1u << (sr->slot >> 1);           // tell the Worker this buffer is live
                if (!(g_hot.seen & sb)) g_hot.seen |= sb;
                DIAG_ADD(D_QUEUED);
            } else {
#if DIAG_ENABLED
                COUNT(D_SKIPPED);
                if (!g_cmdPhys)             COUNT(D_REJ_NOCMD);
                else if (!ver)              COUNT(D_REJ_NOIMG);
                else if (fb < 0xA0000000u)  COUNT(D_REJ_FB);
                else if (k != 0xFFFFFFFF)   { }     // no ready stream yet: counted as D_STREAM_MISS in StreamSlow
                else {
                    COUNT(D_REJ_RING); g_diag[D_LAST_RB0] = r0; g_diag[D_LAST_RB4] = r4;
                    g_diag[D_BAD_A]    = (DWORD)a;
                    for (DWORD q = 0; q < 16; q++) g_diag[D_BAD0 + q] = rb[q];
                }
#endif
            }
        } __except (EXCEPTION_EXECUTE_HANDLER) {
            DIAG_ADD(D_SKIPPED); DIAG_ADD(D_EXC);
        }
    } else if (ok) {
        DIAG_ADD(D_REJ_PTR); DIAG_SET(D_LAST_A, (DWORD)a);
    }
#if DIAG_ENABLED
    DWORD dt = (DWORD)(__mftb() - tb0); g_diag[D_HOOK_TB_SUM] = g_diag[D_HOOK_TB_SUM] + dt; COUNT(D_HOOK_TB_N);
    if (dt > g_diag[D_HOOK_TB_MAX]) g_diag[D_HOOK_TB_MAX] = dt;
    if (dt > SLOW_TICKS) COUNT(D_SLOW_POST);
#endif
    return ret;
}

// ======== FPS image ========
// 3x5 digits, 15 bits each, top left = bit 14, drawn at 4x
static const DWORD kDigits[10] = {
    0x7B6F, 0x2C97, 0x73E7, 0x73CF, 0x5BC9, 0x79CF, 0x79EF, 0x7249, 0x7BEF, 0x7BCF
};

// Byte offset of pixel (x, y) in a 32-bit tiled surface (Xenia texture_address.h Tiled2D)
static DWORD TiledOffCalc(DWORD x, DWORD y) {
    DWORD outer = ((y >> 5) * 40 + (x >> 5)) << 6; DWORD inner = (((y >> 1) & 7) << 3) | (x & 7);
    DWORD oib = (outer | inner) << 2; DWORD bank = (y >> 4) & 1;
    DWORD pipe  = ((x >> 3) & 3) ^ (((y >> 3) & 1) << 1);
    return ((y & 1) << 4) | (pipe << 6) | (bank << 11)
         | (oib & 15) | (((oib >> 4) & 1) << 5) | (((oib >> 5) & 7) << 8)
         | ((oib >> 8) << 12);
}

static void InitTiledTab() {
    for (DWORD y = 0; y < 32; y++)
        for (DWORD x = 0; x < 64; x++) g_tiledTab[(y << 6) | x] = (WORD)TiledOffCalc(x, y);
    for (DWORD y = 0; y < 32; y++)
        for (DWORD x = 0; x < 32; x++) g_invTab[g_tiledTab[(y << 6) | x] >> 2] = (WORD)((y << 5) | x);
}

// Builds the 64x32 image (tiled order) and its write mask. The digits plus margins form a rectangle BOX_EDGE_GAP px
// from the corner's screen edges. Returns the mask pixel count; *lay = digits | corner << 2
static DWORD BuildImage(DWORD *img, DWORD *mask, DWORD fps, DWORD corner, DWORD *lay) {
    DWORD d[3]  = { (fps / 100) % 10, (fps / 10) % 10, fps % 10 };
    DWORD first = (fps >= 100) ? 0 : ((fps >= 10) ? 1 : 2);   // skip leading zeros
    DWORD n     = 3 - first;
    DWORD rw    = (g_frz ? 3 : n) * 16 - 4 + 2 * BG_MARGIN_X; // 12 px digits, 4 px gaps, plus margins (frozen: 3 digits)
    DWORD rh = 20 + 2 * BG_MARGIN_Y; DWORD rx0 = (corner & 1) ? 64 - BOX_EDGE_GAP - rw : BOX_EDGE_GAP;
    DWORD ry0   = (corner & 2) ? 32 - BOX_EDGE_GAP - rh : BOX_EDGE_GAP;
    DWORD sx    = (corner & 1) ? 64 - BOX_EDGE_GAP - BG_MARGIN_X - (n * 16 - 4) : BOX_EDGE_GAP + BG_MARGIN_X;   // top left of the digits
    DWORD sy = ry0 + BG_MARGIN_Y; DWORD cnt = 0;
    const DWORD textPix = BOX_TEXT_PIX, bgPix = g_frz ? FROZEN_BG : BOX_BG_PIX;   // converted once, not per pixel
    for (DWORD i = 0; i < 64; i++) mask[i] = 0;
    for (DWORD y = 0; y < 32; y++) {
        for (DWORD x = 0; x < 64; x++) {
            bool lit = false;
            if (y >= sy && y < sy + 20) {
                DWORD row = (y - sy) >> 2;
                for (DWORD k = first; k < 3; k++) {
                    DWORD x0 = sx + (k - first) * 16;
                    if (x >= x0 && x < x0 + 12) {
                        DWORD c = (x - x0) >> 2;
                        if ((kDigits[d[k]] >> (14 - (row * 3 + c))) & 1) lit = true;
                    }
                }
            }
            img[g_tiledTab[(y << 6) | x] >> 2] = lit ? textPix : bgPix;
#if BOX_BACKGROUND
            bool inList = (x >= rx0 && x < rx0 + rw && y >= ry0 && y < ry0 + rh);
#else
            bool inList = lit;
#endif
            if (inList) { mask[(y << 1) | (x >> 5)] |= 1u << (x & 31); cnt++; }
        }
    }
    *lay = n | (corner << 2) | (g_frz ? 16 : 0);              // a cover box has its own pixel set
    return cnt;
}

// Publishes the image just built into the spare parity: records its metadata, prebuilds its streams, flips the
// version. cnt = (dynamic) stream length in packets, used = MEM_WRITE packets of the whole image, scnt = packets of
// the static stream (detailed images; 0 = none) and slay = its identity (the image's g_detKey, 0 = none)
static void PublishImage(DWORD cnt, DWORD used, DWORD lay, DWORD cfg, DWORD scnt, DWORD slay) {
    DWORD ver = g_boxVer; DWORD nxt = (ver + 1) & 1; g_listCnt[nxt] = cnt; g_listLay[nxt] = lay;
    g_hot.statCnt[nxt] = scnt; g_hot.imgLay[nxt] = slay;
    g_hot.imgCfg[nxt] = cfg; g_imgFmt[nxt] = g_buildFmt; g_diag[D_RUNS] = used;
    g_diag[D_STREAMLEN] = (cnt + scnt) * 3;
#if DIAG_ENABLED
    {
        DWORD pm = (cfg >> 2) & 3;          // display mode 0..3 of this image (mode 0 images pass the corner alone)
        DIAG_MAX(D_PKT_PEAK0 + pm, used);
    }
#endif
    __sync();
    STAGE(8); TMARK(tp); PrebuildStreams(ver + 1, false); WSTAT_OUTER(D_T_W_PREBUILD, TNOW() - tp); STAGE(9);
    __sync();
    g_boxVer = ver + 1; g_diag[D_VERSION] = ver + 1; COUNT(D_BUILDS);
    g_pubFrame = g_frames;
    g_holdSkipped = false;
}

static void BuildBoxImage(DWORD fps, DWORD corner) {
    g_buildFmt = g_pixFmt; DWORD nxt = (g_boxVer + 1) & 1; DWORD lay = 0; TMARK(tb);
    DWORD cnt = BuildImage(g_boxImgs[nxt], g_wMask[nxt], fps, corner, &lay); WSTAT(D_T_W_BUILD, TNOW() - tb);
    DIAG_ADD(D_IMG_FPS);
    g_imgCover = g_frz;
    PublishImage(cnt, cnt, lay, corner, 0, 0);   // cfg = corner, mode 0, no static stream
}

// ======== Detailed image (modes 1, 2 and 3) ========
// Panel row order
enum { DV_GPU, DV_GPUT, DV_CPU0, DV_CPU1, DV_CPU2, DV_CPU3, DV_CPU4, DV_CPU5, DV_CPU, DV_CPUT, DV_RAM, DV_FPS, DV_MIN, DV_AVG, DV_MAX, DV_LOW,
       DV_FPST, DV_FTT };       // mode 1: FPS in 0.1 FPS, frame time in 0.1 ms
#if DET_ROWS != 18
  #error DET_ROWS must match the DV_* rows
#endif
// The panels must split the rows exactly at DV_FPS / DV_FPST
typedef char DetRowSplitCheck[(DV_FPS == DET_P1_ROWS - 1 && DV_FPS == DET_P2_FIRST &&
                               DV_LOW == DET_P2_FIRST + DET_P2_ROWS - 1 && DV_FPST == DET_ROWS - 2) ? 1 : -1];
struct DetailData { DWORD v[DET_ROWS]; };
static DetailData g_dd;             // what the current detailed mode should show (Worker only)
static DetailData g_ddBuilt;        // values of the latest detailed build
static DetailData g_detShown[2];    // values each image holds
static DWORD      g_detKey[2];      // layout of each image (corner, pixel format, mode), 0 = never built
static bool       g_detCover[2];    // image was built as a cover image
static DWORD      g_detFill[2];     // cover colour that image was built with (0 = not a cover image)
static DWORD      g_frzPass = 0;    // mode 2 cover images alternate between two halves to fit DETAIL_DYN_MAX
static DWORD      g_shCur[2][2];    // graph readout, axis top and history sequence each image holds
static DWORD      g_shTop[2][2];
static DWORD      g_shSeq[2];
static DWORD      g_dTick = 0;      // paces the SMC reads

// No struct assignment: it could pull in memcpy
static void CopyData(DetailData &dst, const DetailData &src) { for (DWORD i = 0; i < DET_ROWS; i++) dst.v[i] = src.v[i]; }

// The rows of DetailData each detailed mode shows: 1 = the FPS / frame time line, 2 = FPS statistics (+ graphs),
// 3 = sensors + live FPS. Row i of the mode owns number region DET_STATIC_RGNS + i
static __forceinline void ModeRows(DWORD mode, DWORD &first, DWORD &n) {
    if (mode == 2)      { first = DET_P2_FIRST; n = DET_P2_ROWS; }
    else if (mode == 1) { first = DV_FPST;      n = 2; }
    else                { first = 0;            n = DET_P1_ROWS; }
}

// 5x7 glyphs, one byte per row, bit 4 = leftmost; '^' is the degree sign
struct Glyph { char ch; BYTE row[7]; };
static const Glyph kGlyphs[] = {
    { ' ', { 0x00,0x00,0x00,0x00,0x00,0x00,0x00 } }, { '0', { 0x0E,0x11,0x13,0x15,0x19,0x11,0x0E } },
    { '1', { 0x04,0x0C,0x04,0x04,0x04,0x04,0x0E } }, { '2', { 0x0E,0x11,0x01,0x02,0x04,0x08,0x1F } },
    { '3', { 0x0E,0x11,0x01,0x06,0x01,0x11,0x0E } }, { '4', { 0x02,0x06,0x0A,0x12,0x1F,0x02,0x02 } },
    { '5', { 0x1F,0x10,0x1E,0x01,0x01,0x11,0x0E } }, { '6', { 0x06,0x08,0x10,0x1E,0x11,0x11,0x0E } },
    { '7', { 0x1F,0x01,0x02,0x04,0x08,0x08,0x08 } }, { '8', { 0x0E,0x11,0x11,0x0E,0x11,0x11,0x0E } },
    { '9', { 0x0E,0x11,0x11,0x0F,0x01,0x02,0x0C } }, { 'A', { 0x0E,0x11,0x11,0x1F,0x11,0x11,0x11 } },
    { 'B', { 0x1E,0x11,0x11,0x1E,0x11,0x11,0x1E } }, { 'C', { 0x0E,0x11,0x10,0x10,0x10,0x11,0x0E } },
    { 'E', { 0x1F,0x10,0x10,0x1E,0x10,0x10,0x1F } }, { 'F', { 0x1F,0x10,0x10,0x1E,0x10,0x10,0x10 } },
    { 'G', { 0x0E,0x11,0x10,0x17,0x11,0x11,0x0F } }, { 'I', { 0x0E,0x04,0x04,0x04,0x04,0x04,0x0E } },
    { 'L', { 0x10,0x10,0x10,0x10,0x10,0x10,0x1F } }, { 'M', { 0x11,0x1B,0x15,0x15,0x11,0x11,0x11 } },
    { 'N', { 0x11,0x19,0x15,0x13,0x11,0x11,0x11 } }, { 'P', { 0x1E,0x11,0x11,0x1E,0x10,0x10,0x10 } },
    { 'R', { 0x1E,0x11,0x11,0x1E,0x14,0x12,0x11 } }, { 'S', { 0x0F,0x10,0x10,0x0E,0x01,0x01,0x1E } },
    { 'T', { 0x1F,0x04,0x04,0x04,0x04,0x04,0x04 } }, { 'U', { 0x11,0x11,0x11,0x11,0x11,0x11,0x0E } },
    { 'V', { 0x11,0x11,0x11,0x11,0x11,0x0A,0x04 } }, { 'X', { 0x11,0x11,0x0A,0x04,0x0A,0x11,0x11 } },
    { 'o', { 0x00,0x00,0x0E,0x11,0x11,0x11,0x0E } }, { 'w', { 0x00,0x00,0x11,0x11,0x15,0x15,0x0A } },
    { 'm', { 0x00,0x00,0x1A,0x15,0x15,0x15,0x15 } }, { 's', { 0x00,0x00,0x0F,0x10,0x0E,0x01,0x1E } },
    { '.', { 0x00,0x00,0x00,0x00,0x00,0x0C,0x0C } }, { '%', { 0x19,0x1A,0x02,0x04,0x08,0x0B,0x13 } },
    { '^', { 0x0C,0x12,0x12,0x0C,0x00,0x00,0x00 } }, { ':', { 0x00,0x0C,0x0C,0x00,0x0C,0x0C,0x00 } },
};

// 1.25x font: the glyphs are resampled to 6x9 once (InitGlyphTab) by doubling the middle column and rows 1 and 5,
// which stays symmetric and keeps the horizontal bars of E, F, S, 8 etc. 1 px thick
static const BYTE kSrcCol[DET_GLYPH_W] = { 0, 1, 2, 2, 3, 4 };
static const BYTE kSrcRow[DET_GLYPH_H] = { 0, 1, 1, 2, 3, 4, 5, 5, 6 };
static BYTE g_glyphIdx[128];            // glyph number + 1 per character code, 0 = none
static BYTE g_glyphScaled[sizeof(kGlyphs) / sizeof(kGlyphs[0])][DET_GLYPH_H];   // 6x9 rows, bit 0 = leftmost column
static void InitGlyphTab() {
    for (DWORD i = 0; i < sizeof(kGlyphs) / sizeof(kGlyphs[0]); i++) {
        g_glyphIdx[(BYTE)kGlyphs[i].ch & 127] = (BYTE)(i + 1);
        for (DWORD ry = 0; ry < DET_GLYPH_H; ry++) {
            DWORD src = kGlyphs[i].row[kSrcRow[ry]]; DWORD out = 0;
            for (DWORD cx = 0; cx < DET_GLYPH_W; cx++)
                if ((src >> (4 - kSrcCol[cx])) & 1) out |= 1u << cx;
            g_glyphScaled[i][ry] = (BYTE)out;
        }
    }
}

static __forceinline const BYTE *GlyphRows(char ch) {
    DWORD i = ((BYTE)ch < 128) ? g_glyphIdx[(BYTE)ch] : 0;
    return i ? g_glyphScaled[i - 1] : 0;
}

struct DetRow { const char *label; const char *unit; DWORD labelRgb; DWORD valRgb; };
#define ROW_GPU(l, u) { l, u, DETAIL_GPU_COLOR, DETAIL_VAL_COLOR }
#define ROW_CPU(l, u) { l, u, DETAIL_CPU_COLOR, DETAIL_VAL_COLOR }
#define ROW_FPS(l)    { l, "FPS", DETAIL_FPS_COLOR, DETAIL_FPSVAL_COLOR }
static const DetRow kDetRows[DET_ROWS] = {
    ROW_GPU("GPU", "%"),   ROW_GPU("TEMP", "^C"),
    ROW_CPU("CPU0", "%"),  ROW_CPU("CPU1", "%"),  ROW_CPU("CPU2", "%"),
    ROW_CPU("CPU3", "%"),  ROW_CPU("CPU4", "%"),  ROW_CPU("CPU5", "%"),
    ROW_CPU("CPU", "%"),   ROW_CPU("TEMP", "^C"),
    { "RAM", "MB", DETAIL_RAM_COLOR, DETAIL_VAL_COLOR },
    ROW_FPS("FPS"), ROW_FPS("MIN"), ROW_FPS("AVG"), ROW_FPS("MAX"), ROW_FPS("1% Low"),
    { "FPS:", "",   DETAIL_FPSVAL_COLOR, DETAIL_FPSVAL_COLOR },     // mode 1: label before the FPS number
    { "",     "ms", DETAIL_FPSVAL_COLOR, DETAIL_FPSVAL_COLOR },     // mode 1: unit after the frame time
};

// img = tiled pixel data, lit = text and graph pixels, out = lit grown by 1 px (the pixels that get packets)
// pal / palN = the image's palette: img holds one palette index per pixel
struct Canvas { BYTE *img; DWORD *lit; DWORD *out; DWORD *pal; DWORD *palN; };

// Index of a pixel value in the image's palette, added when new. The panel uses about a dozen colours; if 256 ever
// ran out, the last entry is reused (wrong colour, never out of range)
static BYTE PalIdx(const Canvas &c, DWORD pix) {
    DWORD n = *c.palN;
    for (DWORD i = 0; i < n; i++) if (c.pal[i] == pix) return (BYTE)i;
    if (n >= 256) return 255;
    c.pal[n] = pix; *c.palN = n + 1;
    return (BYTE)n;
}

// Pixel (x, y) of the detailed box -> image dword (tiled like the frame buffer)
static __forceinline DWORD DetIdx(DWORD x, DWORD y) {
    return ((y >> 5) * DET_TILES_W + (x >> 5)) * 1024 + (g_tiledTab[((y & 31) << 6) | (x & 31)] >> 2);
}

static void DetPlot(Canvas &c, DWORD x, DWORD y, DWORD pix) {
    if (x >= DET_W || y >= DET_H) return;
    c.img[DetIdx(x, y)] = PalIdx(c, pix); c.lit[y * DET_TILES_W + (x >> 5)] |= 1u << (x & 31);
}

// Turns lit pixels off; their image data is replaced when the rectangle is outlined again
static void LitClear(Canvas &c, DWORD x0, DWORD y0, DWORD w, DWORD h) {
    for (DWORD wd = x0 >> 5; wd <= (x0 + w - 1) >> 5; wd++) {
        DWORD keep = ~ColMask(wd, x0, x0 + w);
        for (DWORD y = y0; y < y0 + h; y++) c.lit[y * DET_TILES_W + wd] &= keep;
    }
}

static void HLine(Canvas &c, DWORD x0, DWORD y, DWORD w, DWORD pix) { for (DWORD x = 0; x < w; x++) DetPlot(c, x0 + x, y, pix); }

// The mask is updated once per glyph row, the image once per lit pixel
static void DetChar(Canvas &c, DWORD x, DWORD y, char ch, DWORD pix) {
    const BYTE *g = GlyphRows(ch);          // 9 pre-scaled rows, bit 0 = leftmost of 6 columns
    if (!g || x + DET_GLYPH_W > DET_W) return;
    BYTE *img = c.img; DWORD wd = x >> 5, sh = x & 31; const BYTE pidx = PalIdx(c, pix);
    for (DWORD ry = 0; ry < DET_GLYPH_H; ry++) {
        DWORD bits = g[ry];
        if (!bits) continue;
        DWORD py = y + ry;
        if (py >= DET_H) continue;
        DWORD *m = c.lit + py * DET_TILES_W + wd; m[0] |= bits << sh;
        if (sh > 32 - DET_GLYPH_W) m[1] |= bits >> (32 - sh);   // the row crosses a mask word
        const WORD *rt   = &g_tiledTab[(py & 31) << 6];  // row address data, once per pixel row
        DWORD       base = (py >> 5) * DET_TILES_W * 1024;
        do {
            DWORD px = x + LowBit(bits); bits &= bits - 1; img[base + ((px >> 5) << 10) + (rt[px & 31] >> 2)] = pidx;
        } while (bits);
    }
}

// Character i starts at x + i * 7.5 (integer division: advances alternate 7 and 8 px)
static void DetText(Canvas &c, DWORD x, DWORD y, const char *t, DWORD pix) {
    for (DWORD i = 0; *t; t++, i++) DetChar(c, x + (i * 15) / 2, y, *t, pix);
}

static DWORD DetTextW(const char *t) {
    DWORD n = 0;
    while (t[n]) n++;
    return TEXT_W(n);
}

static DWORD FmtNum(DWORD v, char *out) {
    char tmp[12]; DWORD n = 0;
    do { tmp[n++] = (char)('0' + v % 10); v /= 10; } while (v);
    for (DWORD i = 0; i < n; i++) out[i] = tmp[n - 1 - i];
    out[n] = 0;
    return n;
}

static DWORD FmtTenths(DWORD v, char *out)      // 167 -> "16.7"
{
    DWORD n = FmtNum(v / 10, out); out[n++] = '.'; out[n++] = (char)('0' + v % 10); out[n] = 0;
    return n;
}

// ---- Graph history and drawing (mode 2) ----
// One column per GRAPH_COL_TICKS, fed from the frame-time ring only in mode 2. Frame time plots each column's
// longest frame (hitches show as spikes), frame rate plots frames / time
static WORD  g_gFt[GRAPH_COLS];     // 0.1 ms units (capped at 9999)
static WORD  g_gFps[GRAPH_COLS];    // 0.1 FPS units (capped at 9999)
static DWORD g_gN     = 0;          // columns filled
static DWORD g_gStart = 0;          // oldest column (0 until the history is full)
static DWORD g_gIdx   = 0;          // g_ftIdx consumed so far
static DWORD g_gbSum  = 0;          // column being filled: ticks, longest frame, frame count
static DWORD g_gbMax  = 0;
static DWORD g_gbCnt  = 0;
static bool  g_gDirty = false;      // history changed since the last image build
static DWORD g_gCurFt = 0;          // average frame time since the last update, 0.1 ms
static DWORD g_gSeq   = 1;          // changes with the history: images redraw their plots when it differs

static void GraphReset(DWORD startIdx)      // startIdx = first ring frame to read next
{
    g_gN = 0; g_gStart = 0; g_gIdx = startIdx; g_gbSum = g_gbMax = g_gbCnt = 0; g_gDirty = true; g_gSeq++;
}

static void GraphUpdate() {
    const ULONGLONG TB = 49875000ULL; DWORD idx = g_ftIdx;
    if (idx < g_gIdx) GraphReset(0);                   // the ring was restarted
    DWORD have = idx - g_gIdx;
    if (have > FT_RING) { g_gIdx = idx - FT_RING; have = FT_RING; }   // fell behind: oldest frames are gone
    ULONGLONG tsum = 0;
    for (DWORD i = 0; i < have; i++) {
        DWORD dt = g_ftRing[(g_gIdx + i) & (FT_RING - 1)];
        if (!dt) dt = 1;
        tsum += dt; g_gbSum += dt; g_gbCnt++;
        if (dt > g_gbMax) g_gbMax = dt;
        if (g_gbSum >= GRAPH_COL_TICKS) {
            DWORD ft = g_gbMax / 4988;
            if (ft > 9999) ft = 9999;
            DWORD fp = (DWORD)(((ULONGLONG)g_gbCnt * TB * 10 + g_gbSum / 2) / g_gbSum);
            if (fp > 9999) fp = 9999;
            DWORD gs;
            if (g_gN == GRAPH_COLS) {                  // full: overwrite the oldest
                gs = g_gStart; g_gStart = (gs + 1 == GRAPH_COLS) ? 0 : gs + 1;
            } else {
                gs = g_gN++;
            }
            g_gFt[gs] = (WORD)ft; g_gFps[gs] = (WORD)fp; g_gbSum = g_gbMax = g_gbCnt = 0; g_gDirty = true; g_gSeq++;
        }
    }
    if (have) {
        DWORD cf = (DWORD)((tsum / have + 2494) / 4988); g_gCurFt = (cf > 9999) ? 9999 : cf;
    }
    g_gIdx = idx;
}

// Plot row (0 = top) of value v on a 0..top axis, clipped at the top
static DWORD GraphRow(DWORD v, DWORD top) {
    DWORD h = (DWORD)(((ULONGLONG)(v > top ? top : v) * (GB_IN_H - 1)) / top);
    return (GB_IN_H - 1) - h;
}

// Title and plot border; (bx, by) = block top left
static void GraphStatic(Canvas &c, DWORD bx, DWORD by, const char *title) {
    DWORD px = bx + GB_PAD; DWORD py = by + GB_PAD + DET_GLYPH_H + GB_TITLE_GAP;
    DWORD bd = ColorToPixel(GRAPH_BORDER_COLOR); DetText(c, px, by + GB_PAD, title, ColorToPixel(DETAIL_FPS_COLOR));
    for (DWORD x = 0; x < GB_PLOT_W; x++) { DetPlot(c, px + x, py, bd); DetPlot(c, px + x, py + GB_PLOT_H - 1, bd); }
    for (DWORD y = 0; y < GB_PLOT_H; y++) { DetPlot(c, px, py + y, bd); DetPlot(c, px + GB_PLOT_W - 1, py + y, bd); }
}

// Axis top in 0.1 units. Frame rate: the first of 30/60/120 that holds the peak with 5% headroom, else 240
static DWORD GraphTop(bool rate) {
    if (!rate) return GRAPH_FT_TOP_MS * 10;
    DWORD mx = 0;
    for (DWORD i = 0; i < g_gN; i++) if (g_gFps[i] > mx) mx = g_gFps[i];
    DWORD t = 30;
    while (t < 240 && mx > t * 10 + t / 2) t *= 2;
    return t * 10;
}

// Current value right aligned in the title row (room for 6 characters). rate: false = frame time (cur in 0.1 ms),
// true = frame rate (cur in FPS); g = this readout's region
static void GraphReadout(Canvas &c, const DetRgn &g, bool rate, DWORD cur) {
    char num[16]; DWORD n;
    if (rate) {
        n = FmtNum(cur, num);
    } else {
        n = (cur >= 1000) ? FmtNum(cur / 10, num) : FmtTenths(cur, num);   // "16.7ms", "123ms" from 100 ms
        num[n++] = 'm'; num[n++] = 's'; num[n] = 0;
    }
    DetText(c, g.x1 - 1 - TEXT_W(n), g.y0 + 1, num, ColorToPixel(DETAIL_FPSVAL_COLOR));
}

// Axis labels: top, middle, 0
static void GraphAxis(Canvas &c, const DetRgn &g, DWORD top) {
    DWORD ax = g.x0 + 1, ay = g.y0 + 1; DWORD lc = ColorToPixel(DETAIL_FPSVAL_COLOR);
    DWORD yBot = ay + GB_PLOT_H - DET_GLYPH_H; DWORD yMid = (ay + yBot) / 2; char lbl[12];
    FmtNum(top / 10, lbl); DetText(c, ax, ay, lbl, lc);
    FmtNum(top / 20, lbl); DetText(c, ax, yMid, lbl, lc);
    FmtNum(0, lbl); DetText(c, ax, yBot, lbl, lc);
}

// Grid and line inside the border (the region is the plot including its border)
static void GraphPlot(Canvas &c, const DetRgn &g, bool rate, DWORD top) {
    DWORD px = g.x0 + 1, py = g.y0 + 1; const WORD *vals = rate ? g_gFps : g_gFt;
    DWORD grid = ColorToPixel(GRAPH_GRID_COLOR);
    HLine(c, px, py + GraphRow(rate ? top / 2 : 167, top), GB_IN_W, grid);        // half scale, or 16.7 ms
    if (!rate) HLine(c, px, py + GraphRow(333, top), GB_IN_W, grid);              // 33.3 ms
    DWORD ln    = ColorToPixel(GRAPH_LINE_COLOR);
    DWORD x0    = GB_IN_W - g_gN;                                  // newest column at the right edge
    DWORD yPrev = 0;
    for (DWORD i = 0; i < g_gN; i++) {
        DWORD si = g_gStart + i;
        if (si >= GRAPH_COLS) si -= GRAPH_COLS;
        DWORD y = GraphRow(vals[si], top);
        DWORD a = (i && yPrev < y) ? yPrev : y;                    // vertical run joining the previous column
        DWORD b = (i && yPrev > y) ? yPrev : y;
        for (DWORD yy = a; yy <= b; yy++) DetPlot(c, px + x0 + i, py + yy, ln);
        yPrev = y;
    }
}

static __forceinline DWORD PopCount32(DWORD v) {
    v = v - ((v >> 1) & 0x55555555u); v = (v & 0x33333333u) + ((v >> 2) & 0x33333333u);
    return (((v + (v >> 4)) & 0x0F0F0F0Fu) * 0x01010101u) >> 24;
}

// Recomputes the outline mask inside a rectangle (lit pixels grown by 1 px in all 8 directions), writes the
// background colour into the halo pixels only, and returns the rectangle's packet count. Lit pixels already hold
// their colour and pixels outside the outline are never read, so the image is never cleared
static DWORD OutlineRect(Canvas &c, DWORD x0, DWORD y0, DWORD x1, DWORD y1, bool solid = false) {
    const BYTE bg = PalIdx(c, solid ? FROZEN_BG : BOX_BG_PIX); BYTE *img = c.img; DWORD w0 = x0 >> 5, w1 = (x1 - 1) >> 5; DWORD cnt = 0;
    for (DWORD y = y0; y < y1; y++) {
        const DWORD *mid = c.lit + y * DET_TILES_W; const DWORD *up = y ? mid - DET_TILES_W : mid;
        const DWORD *dn = (y + 1 < DET_H) ? mid + DET_TILES_W : mid; DWORD *out = c.out + y * DET_TILES_W;
        const WORD *rt = &g_tiledTab[(y & 31) << 6]; DWORD base = (y >> 5) * DET_TILES_W * 1024;
        DWORD prev = w0 ? (up[w0 - 1] | mid[w0 - 1] | dn[w0 - 1]) : 0; DWORD cur = up[w0] | mid[w0] | dn[w0];
        for (DWORD w = w0; w <= w1; w++) {
            DWORD next = (w + 1 < DET_TILES_W) ? (up[w + 1] | mid[w + 1] | dn[w + 1]) : 0;
            DWORD cm   = ColMask(w, x0, x1);
            DWORD v    = solid ? cm : ((cur | (cur << 1) | (cur >> 1) | (prev >> 31) | (next << 31)) & cm);
            out[w] = (out[w] & ~cm) | v; cnt += PopCount32(v);
            for (DWORD halo = v & ~mid[w]; halo; halo &= halo - 1) {
                DWORD b = LowBit(halo); img[base + (w << 10) + (rt[b] >> 2)] = bg;
            }
            prev = cur; cur = next;
        }
    }
    return cnt;
}

// Incremental redraw of a dynamic region: RgnClear erases its lit pixels before the content is redrawn, RgnDone
// re-outlines and restamps it afterwards. Full builds do neither (they outline everything at the end)
static void RgnClear(Canvas &c, const DetRgn &g, DWORD w, DWORD h, bool full) {
    if (!full) LitClear(c, g.x0 + 1, g.y0 + 1, w, h);
}

static void RgnDone(Canvas &c, DetRgn &g, bool full) {
    if (!full) { g.used = OutlineRect(c, g.x0, g.y0, g.x1, g.y1, g_frz); g.stamp = ++g_detStampCtr; }
}

static void SetRgn(DetRgn &g, DWORD x0, DWORD y0, DWORD x1, DWORD y1) {
    g.x0 = x0; g.y0 = y0; g.x1 = x1; g.y1 = y1; g.cnt = 0;
}

// The number of row r (modes 1, 2 and 3), right aligned in its region
static void DetNumber(Canvas &c, const DetRgn &g, DWORD r, DWORD v) {
    char num[12]; DWORD n;
    if (r >= DV_FPST) {                                         // mode 1: tenths ("24.5"), whole numbers from 100 ("123")
        if (v > 9999) v = 9999;
        n = (v >= 1000) ? FmtNum(v / 10, num) : FmtTenths(v, num);
    } else {
        DWORD vmax = (r == DV_RAM) ? 9999 : 999; n = FmtNum(v > vmax ? vmax : v, num);
    }
    DetText(c, g.x1 - 1 - TEXT_W(n), g.y0 + 1, num, ColorToPixel(kDetRows[r].valRgb));
}

// Region rectangles of a layout and the static content. A dynamic region covers everything its content can light
// plus 1 px for the halo, so redrawing it never changes pixels of another region. Region 0's count is set later.
// Mode 1: one line, "FPS:" number number "ms". Mode 2: rows 11..15 (FPS statistics) + the two graph blocks.
// Mode 3: rows 0..11 (sensors + live FPS)
static void DetLayout(Canvas &c, DWORD corner, DWORD par, DWORD mode) {
    DWORD first, nrows; ModeRows(mode, first, nrows);
    DWORD panelW = (mode == 1) ? FT_RECT_W : DET_RECT_W;
    DWORD stackH = (mode == 2) ? DET_STACK_H : (mode == 1) ? FT_RECT_H : DET_RECT_H1;
    DWORD rx0    = (corner & 1) ? DET_W - BOX_EDGE_GAP - panelW : BOX_EDGE_GAP;
    DWORD ry0 = (corner & 2) ? DET_H - BOX_EDGE_GAP - stackH : BOX_EDGE_GAP; DWORD left = rx0 + DET_PAD;
    DWORD right  = rx0 + panelW - DET_PAD;
    DWORD gx0    = (corner & 1) ? DET_W - BOX_EDGE_GAP - GB_RECT_W : BOX_EDGE_GAP;   // blocks are wider than the panel
    DetRgn *rg = g_rgn[par];
    for (DWORD b = 0; b < DET_STATIC_RGNS; b++) SetRgn(rg[b], 0, b * 32, DET_W, b * 32 + 32);   // static bands
    if (mode == 1) {
        DWORD y  = ry0 + DET_PAD;
        const DetRow &lb = kDetRows[DV_FPST], &ut = kDetRows[DV_FTT];        // "FPS:" and "ms"
        DWORD x1 = left + FT_LBL_W + FT_GAP_L + FT_FLD_W;                    // right edge of the FPS number
        DWORD x2 = x1 + FT_GAP_M + FT_FLD_W;                                 // right edge of the frame time
        DetText(c, left, y, lb.label, ColorToPixel(lb.labelRgb));
        DetText(c, x2 + FT_GAP_U, y, ut.unit, ColorToPixel(ut.valRgb));
        SetRgn(rg[DET_STATIC_RGNS + 0], x1 - FT_FLD_W - 1, y - 1, x1 + 1, y + DET_GLYPH_H + 1);
        SetRgn(rg[DET_STATIC_RGNS + 1], x2 - FT_FLD_W - 1, y - 1, x2 + 1, y + DET_GLYPH_H + 1);
    } else {
        for (DWORD i = 0; i < nrows; i++) {
            DWORD r = first + i;                                // panel row index into kDetRows / DetailData
            const DetRow &row = kDetRows[r]; DWORD y = ry0 + DET_PAD + i * DET_PITCH;
            DWORD ux = right - DetTextW(row.unit);
            DWORD nr = ux - 3;                                  // right edge of the number
            DWORD nw = (r == DV_RAM) ? TEXT_W(4) : TEXT_W(3);
            SetRgn(rg[DET_STATIC_RGNS + i], nr - nw - 1, y - 1, nr + 1, y + DET_GLYPH_H + 1);
            DetText(c, left, y, row.label, ColorToPixel(row.labelRgb));
            DetText(c, ux,   y, row.unit,  ColorToPixel(row.valRgb));
        }
    }
    g_rgnN[par] = DET_STATIC_RGNS + nrows;
    if (mode == 2) {
        for (DWORD gi = 0; gi < 2; gi++) {
            DWORD by = ry0 + DET_RECT_H2 + GB_GAP + gi * (GB_H + GB_GAP);   // frame-time block, frame-rate block
            DWORD px = gx0 + GB_PAD; DWORD ly = by + GB_PAD; DWORD py = ly + DET_GLYPH_H + GB_TITLE_GAP;
            DWORD ax = px + GB_PLOT_W + GB_LBL_GAP;
            SetRgn(rg[gi ? DET_RG_FPS_READ : DET_RG_FT_READ], px + GB_PLOT_W - TEXT_W(6) - 1, ly - 1, px + GB_PLOT_W + 1, ly + DET_GLYPH_H + 1);
            SetRgn(rg[gi ? DET_RG_FPS_PLOT : DET_RG_FT_PLOT], px, py, px + GB_PLOT_W, py + GB_PLOT_H);
            if (gi) {
                SetRgn(rg[DET_RG_FPS_AXIS], ax - 1, py - 1, ax + GB_LBL_W + 1, py + GB_PLOT_H + 1);
            } else {                                    // the frame-time axis never changes: static content, no region
                DetRgn axis; SetRgn(axis, ax - 1, py - 1, ax + GB_LBL_W + 1, py + GB_PLOT_H + 1);
                GraphAxis(c, axis, GRAPH_FT_TOP_MS * 10);
            }
            GraphStatic(c, gx0, by, gi ? "FPS" : "FTIME");
        }
        g_rgnN[par] = DET_REGIONS_M2;
    }
}

// Updates image par to the values in d. With the same layout the image already holds, only regions whose content
// changed are redrawn, outlined and restamped; otherwise everything is built
static void BuildDetailImg(const DetailData &d, DWORD corner, DWORD par, DWORD mode) {
    Canvas c = { g_detImgs + par * DET_IMG_DWORDS, g_detLit[par], g_detMask[par], g_detPal[par], &g_detPalN[par] };
    DetRgn *rg = g_rgn[par]; DWORD key = corner | (g_buildFmt << 2) | (1u << 20) | (mode << 21);   // every mode is its own layout
    bool  full  = (g_detKey[par] != key) || (g_detCover[par] != g_frz) || (g_detFill[par] != (g_frz ? FROZEN_BG : 0));
    if (full) {
        DIAG_ADD(D_IMG_FULL);
        g_detPalN[par] = 0;         // everything is redrawn, so colours are collected afresh
        for (DWORD i = 0; i < DET_MASK_DWORDS; i++) { c.lit[i] = 0; c.out[i] = 0; }
        DetLayout(c, corner, par, mode); g_detLayId[par] = ++g_detStampCtr;
    } else {
        DIAG_ADD(D_IMG_INCR);
    }
    DWORD pFirst, pRows; ModeRows(mode, pFirst, pRows);
    for (DWORD i = 0; i < pRows; i++) {
        DWORD r = pFirst + i;
        if (!full && d.v[r] == g_detShown[par].v[r]) continue;
        DetRgn &g = rg[DET_STATIC_RGNS + i]; RgnClear(c, g, g.x1 - g.x0 - 2, DET_GLYPH_H, full); DetNumber(c, g, r, d.v[r]);
        RgnDone(c, g, full);
    }
    if (mode == 2) {
        for (DWORD gi = 0; gi < 2; gi++) {
            bool rate = (gi != 0); DWORD cur = rate ? d.v[DV_FPS] : g_gCurFt; DWORD top = GraphTop(rate);
            DetRgn &rd = rg[rate ? DET_RG_FPS_READ : DET_RG_FT_READ]; DetRgn &pl = rg[rate ? DET_RG_FPS_PLOT : DET_RG_FT_PLOT];
            if (full || cur != g_shCur[par][gi]) {
                RgnClear(c, rd, rd.x1 - rd.x0 - 2, DET_GLYPH_H, full); GraphReadout(c, rd, rate, cur);
                RgnDone(c, rd, full);
            }
            if (rate && (full || top != g_shTop[par][gi])) {      // only the frame-rate axis changes; the frame-time axis is static
                DetRgn &ax = rg[DET_RG_FPS_AXIS];
                RgnClear(c, ax, GB_LBL_W, GB_PLOT_H, full); GraphAxis(c, ax, top); RgnDone(c, ax, full);
            }
            if (full || g_gSeq != g_shSeq[par] || top != g_shTop[par][gi]) {
                RgnClear(c, pl, GB_IN_W, GB_IN_H, full); GraphPlot(c, pl, rate, top); RgnDone(c, pl, full);
            }
            g_shCur[par][gi] = cur; g_shTop[par][gi] = top;
        }
        g_shSeq[par] = g_gSeq;
    }
    if (full) {
        OutlineRect(c, 0, 0, DET_W, DET_H); DWORD *st = g_detStat[par];
        for (DWORD i = 0; i < DET_MASK_DWORDS; i++) st[i] = c.out[i];
        for (DWORD r = DET_STATIC_RGNS; r < g_rgnN[par]; r++) { // count each dynamic region and cut it out of the static bands
            DetRgn &g = rg[r]; DWORD used = 0;
            if (g_frz) OutlineRect(c, g.x0, g.y0, g.x1, g.y1, true);
            for (DWORD w = g.x0 >> 5; w <= (g.x1 - 1) >> 5; w++) {
                DWORD cm = ColMask(w, g.x0, g.x1);
                for (DWORD y = g.y0; y < g.y1; y++) {
                    used += PopCount32(c.out[y * DET_TILES_W + w] & cm); st[y * DET_TILES_W + w] &= ~cm;
                }
            }
            g.used = used; g.stamp = ++g_detStampCtr;
        }
        for (DWORD b = 0; b < DET_STATIC_RGNS; b++) {           // static bands: what is left after the cut
            DetRgn &s = rg[b]; DWORD used = 0;
            for (DWORD i = b * 32 * DET_TILES_W; i < (b + 1) * 32 * DET_TILES_W; i++) used += PopCount32(st[i]);
            s.used = used; s.cnt = used;                        // static: written as is
            s.stamp = ++g_detStampCtr;
        }
        // Static stream = the bands back to back. (Dynamic regions are placed by PackDynamic at every publish)
        DWORD off = 0;
        for (DWORD b = 0; b < DET_STATIC_RGNS; b++) {
            if (b == 1 || b == 3) off = (off + DET_SEG_ALIGN - 1) & ~(DWORD)(DET_SEG_ALIGN - 1);   // groups 1 and 2 start aligned
            rg[b].off = off; off += rg[b].cnt;
        }
        g_detStatN[par] = off;
        g_hot.seg[par][0] = rg[0].off; g_hot.seg[par][DET_GROUPS + 0] = rg[0].cnt;                      // group 0: band 0
        g_hot.seg[par][1] = rg[1].off; g_hot.seg[par][DET_GROUPS + 1] = rg[1].cnt + rg[2].cnt;          // group 1: bands 1, 2
        g_hot.seg[par][2] = rg[3].off; g_hot.seg[par][DET_GROUPS + 2] = off - rg[3].off;                // group 2: bands 3..end
    }
    g_detKey[par] = key; g_detCover[par] = g_frz; g_detFill[par] = g_frz ? FROZEN_BG : 0; CopyData(g_detShown[par], d);
}

// Places the dynamic regions of image par in the dynamic stream, grouped in scan order (the regions that start in box
// rows 0..31, then 32..95, then the rest; index order inside a group, so numbers before plots). Each group starts on
// a DET_SEG_ALIGN boundary and its segment table entry is written for the hook. A region that would push the stream
// past DETAIL_DYN_MAX is left out of this image (cnt 0). Returns the dynamic stream extent in packets
// pass 0 or 1 = only that half of a mode 2 cover image, 2 = every region
static DWORD PackDynamic(DWORD par, DWORD pass) {
    DetRgn *rg = g_rgn[par]; DWORD n = 0;
    for (DWORD gi = 0; gi < DET_GROUPS; gi++) {
        n = (n + DET_SEG_ALIGN - 1) & ~(DWORD)(DET_SEG_ALIGN - 1); DWORD start = n;
        for (DWORD r = DET_STATIC_RGNS; r < g_rgnN[par]; r++) {
            DetRgn &g = rg[r];
            if (DET_BAND_GROUP(g.y0 >> 5) != gi) continue;
            // left out of this half: the frozen buffer keeps what the other half drew there
            if (pass < 2 && pass != ((r < DET_GRAPH_BASE || r == DET_RG_FT_PLOT) ? 0u : 1u)) { g.off = 0; g.cnt = 0; continue; }
            if (n + g.used <= DETAIL_DYN_MAX) { g.off = n; g.cnt = g.used; n += g.used; }
            else                              { g.off = 0; g.cnt = 0; DIAG_ADD(D_DYN_DROP); }
        }
        g_hot.seg[par][2 * DET_GROUPS + gi] = start; g_hot.seg[par][3 * DET_GROUPS + gi] = n - start;
    }
    return n;
}

static void BuildDetailImage(DWORD corner, DWORD mode) {
    g_buildFmt = g_pixFmt; DWORD nxt = (g_boxVer + 1) & 1; STAGE(7); TMARK(tb);
    BuildDetailImg(g_dd, corner, nxt, mode);
    DWORD dyn = PackDynamic(nxt, (g_frz && mode == 2) ? (g_frzPass++ & 1) : 2); DWORD stat = g_detStatN[nxt];
    g_imgCover = g_frz;
    WSTAT(D_T_W_BUILD, TNOW() - tb); CopyData(g_ddBuilt, g_dd); g_gDirty = false;
    DIAG_SET(D_DET_STATIC, stat); DIAG_MAX(D_DYN_PEAK, dyn);
    if (stat > g_statCap) { DIAG_ADD(D_STAT_OVER); return; }   // would overflow the static stream: never publish it
    PublishImage(dyn, stat + dyn, 0, corner | (mode << 2), stat, g_detKey[nxt]);
}

// Only the rows the current mode shows count (otherwise hidden MIN / AVG / sensor changes would force rebuilds)
static bool DetailChanged() {
    DWORD first, n; ModeRows(g_mode, first, n);
    for (DWORD i = first; i < first + n; i++)
        if (g_dd.v[i] != g_ddBuilt.v[i]) return true;
    return false;
}

// ======== Statistics and sensors ========
static DWORD Cap999(ULONGLONG v) { return v > 999 ? 999 : (DWORD)v; }

// The FPS readout of one tick: frames recorded since the previous tick over the sum of their frame times, so it is
// not quantised to whole frames per window. counted (frames / elapsed) is used when the ring covers less than half
// of the elapsed time (stall, loading). While shown, ring readings are remembered for MIN / MAX
static DWORD g_fpsTenths = 0, g_ftTenths = 0;   // latest tick: FPS in 0.1 FPS, average frame time in 0.1 ms (mode 1)
static DWORD CapTenths(ULONGLONG v) { return v > 9999 ? 9999 : (DWORD)v; }

static DWORD RingFps(DWORD counted, ULONGLONG elapsed) {
    DWORD idx = g_ftIdx;
    if (idx < g_fpsIdx) g_fpsIdx = 0;                   // the ring was restarted
    DWORD have = idx - g_fpsIdx;
    if (have > FT_RING) have = FT_RING;
    g_fpsIdx = idx; ULONGLONG sum = 0;
    for (DWORD i = 0; i < have; i++) sum += g_ftRing[(idx - have + i) & (FT_RING - 1)];
    if (!sum || sum * 2 < elapsed) {
        g_fpsTenths = CapTenths((ULONGLONG)counted * 10); g_ftTenths = counted ? CapTenths(10000 / counted) : 9999;
        return counted;
    }
    DWORD fps = (DWORD)(((ULONGLONG)have * 49875000ULL + sum / 2) / sum);
    g_fpsTenths = CapTenths(((ULONGLONG)have * 49875000ULL * 10 + sum / 2) / sum);
    g_ftTenths  = CapTenths((sum * 10 + (ULONGLONG)have * 24937) / ((ULONGLONG)have * 49875));
    if (g_overlayOn) {
        DWORD j = g_fhN++ % FPS_HIST; g_fhFps[j] = (WORD)Cap999(fps); g_fhEnd[j] = idx;
    }
    return fps;
}

// Over the last FT_RING frames. AVG and 1% Low use single frames (1% Low = rate of the average of the worst 1%, like
// RTSS). MIN / MAX are the lowest and highest FPS readout whose window has frames among those, including the current
// one, so MIN <= FPS <= MAX always holds
static void FrameStats(DetailData &d, DWORD fps) {
    const ULONGLONG TB = 49875000ULL; DWORD idx = g_ftIdx; DWORD n = (idx < FT_RING) ? idx : FT_RING;
    DWORD f = Cap999(fps); d.v[DV_FPS] = f;
    if (n < 2) { d.v[DV_MIN] = d.v[DV_AVG] = d.v[DV_MAX] = d.v[DV_LOW] = f; return; }
    DWORD k = n / 100;
    if (k < 1) k = 1;
    if (k > FT_WORST) k = FT_WORST;
    DWORD worst[FT_WORST];
    for (DWORD i = 0; i < k; i++) worst[i] = 0;
    // One pass: total time and the k longest frames
    DWORD first = idx - n; ULONGLONG sum = 0;
    for (DWORD i = 0; i < n; i++) {
        DWORD dt = g_ftRing[(first + i) & (FT_RING - 1)];
        if (!dt) dt = 1;
        sum += dt;
        if (dt > worst[k - 1]) {                      // keep the k largest, sorted descending
            DWORD j = k - 1;
            while (j > 0 && worst[j - 1] < dt) { worst[j] = worst[j - 1]; j--; }
            worst[j] = dt;
        }
    }
    ULONGLONG ws = 0;
    for (DWORD i = 0; i < k; i++) ws += worst[i];
    DWORD lo = f, hi = f; DWORD hn = (g_fhN < FPS_HIST) ? g_fhN : FPS_HIST;
    for (DWORD j = 0; j < hn; j++) {
        if (idx - g_fhEnd[j] >= n) continue;          // its frames have left the ring
        if (g_fhFps[j] < lo) lo = g_fhFps[j];
        if (g_fhFps[j] > hi) hi = g_fhFps[j];
    }
    DWORD avg = Cap999((TB * n + sum / 2) / sum);
    if (avg < lo) avg = lo;
    if (avg > hi) avg = hi;
    d.v[DV_MAX] = hi; d.v[DV_MIN] = lo; d.v[DV_AVG] = avg; d.v[DV_LOW] = Cap999((TB * k + ws / 2) / ws);
    DIAG_SET(D_ST_MIN, d.v[DV_MIN]); DIAG_SET(D_ST_AVG, d.v[DV_AVG]);
    DIAG_SET(D_ST_MAX, d.v[DV_MAX]); DIAG_SET(D_ST_LOW, d.v[DV_LOW]);
}

static DWORD ReadRamMB()        // used physical memory
{
    MEMORYSTATUS ms; ms.dwLength = sizeof(ms); GlobalMemoryStatus(&ms);
    return (DWORD)((ms.dwTotalPhys - ms.dwAvailPhys) >> 20);
}

// SMC command 0x07 (temperature sensors): little-endian 8.8 fixed point, CPU at bytes 1-2, GPU at 3-4 (EDRAM 5-6,
// board 7-8). UNVERIFIED: compare against a known-good tool before trusting it
static void ReadTemps(DWORD *cpu, DWORD *gpu) {
    __declspec(align(16)) BYTE msg[16]; __declspec(align(16)) BYTE resp[16];
    for (DWORD i = 0; i < 16; i++) { msg[i] = 0; resp[i] = 0; }
    msg[0] = 0x07; HalSendSMCMessage(msg, resp); *cpu = (DWORD)(resp[1] | (resp[2] << 8)) >> 8;
    *gpu = (DWORD)(resp[3] | (resp[4] << 8)) >> 8;
}

// CPU usage: each hardware thread has a kernel control block at 0x801B0000 + n * 0x1000 (idle thread at +0x300);
// +0x358 counts its idle milliseconds. Matched polling within a few points on console. The layout is validated
// once; on a mismatch the CPU rows stay 0
#define CPU_BLOCK_BASE   0x801B0000u
#define CPU_BLOCK_STEP   0x1000u
#define CPU_IDLE_MS_OFF  0x358u
#define CPU_HW           6
static DWORD     g_cpuIdlePrev[CPU_HW];
static ULONGLONG g_cpuTickPrev = 0;
static bool      g_cpuHavePrev = false;
static DWORD     g_cpuChecked  = 0;          // 0 = unchecked, 1 = layout ok, 2 = wrong
static DWORD     g_cpuBusy[CPU_HW];          // busy percent
static bool CpuBlockOk(DWORD n) {
    DWORD pcr = CPU_BLOCK_BASE + n * CPU_BLOCK_STEP; bool ok = false;
    __try {
        ok = (*(volatile BYTE *)(pcr + 0x10C) == n) && (*(volatile DWORD *)(pcr + 0x108) == pcr + 0x300);
    } __except (EXCEPTION_EXECUTE_HANDLER) {
        ok = false;
    }
    return ok;
}

static bool CpuReadIdle(DWORD n, DWORD *out) {
    __try {
        *out = *(volatile DWORD *)(CPU_BLOCK_BASE + n * CPU_BLOCK_STEP + CPU_IDLE_MS_OFF);
        return true;
    } __except (EXCEPTION_EXECUTE_HANDLER) {
        return false;
    }
}

// Busy % = 100 - idle ms / elapsed ms since the previous sample
static void CpuUsageUpdate() {
    if (g_cpuChecked == 0) {
        g_cpuChecked = 1;
        for (DWORD n = 0; n < CPU_HW; n++)
            if (!CpuBlockOk(n)) g_cpuChecked = 2;
    }
    if (g_cpuChecked != 1) return;
    DWORD idle[CPU_HW]; ULONGLONG now = __mftb();
    for (DWORD n = 0; n < CPU_HW; n++) {
        if (!CpuReadIdle(n, &idle[n])) { g_cpuHavePrev = false; return; }
    }
    if (g_cpuHavePrev) {
        DWORD ms = (DWORD)((now - g_cpuTickPrev) / 49875);
        if (ms < 250) return;                                  // too short: keep the old baseline
        if (ms <= 3000) {                                      // a longer gap (mode was off) only sets a new baseline
            for (DWORD n = 0; n < CPU_HW; n++) {
                DWORD dIdle = idle[n] - g_cpuIdlePrev[n];      // unsigned: handles wrap
                DWORD idlePm = (DWORD)(((ULONGLONG)dIdle * 1000) / ms);
                if (idlePm > 1000) idlePm = 1000;
                g_cpuBusy[n] = (1000 - idlePm + 5) / 10;
            }
        }
    }
    for (DWORD n = 0; n < CPU_HW; n++) g_cpuIdlePrev[n] = idle[n];
    g_cpuTickPrev = now; g_cpuHavePrev = true;
}

// GPU usage = RBBM counter 0 over CP clock, from the words the hook had the GPU write
static void ProbeGpu() {
    if (!g_probeVa) return;
    DWORD clk = g_probeVa[0], b0 = g_probeVa[1], b1 = g_probeVa[2]; ULONGLONG tb = __mftb();
    DIAG_SET(D_PRB_CLK, clk); DIAG_SET(D_PRB_B0, b0); DIAG_SET(D_PRB_B1, b1); ULONGLONG dTb = tb - g_prbTb;
    if (g_prbHave && dTb < 74812500ULL) {                    // under 1.5 s, else counters may have wrapped unseen
        DWORD dClk = clk - g_prbClk, dB0 = b0 - g_prbB0, dB1 = b1 - g_prbB1;
        DIAG_SET(D_PRB_DCLK, dClk); DIAG_SET(D_PRB_DB0, dB0); DIAG_SET(D_PRB_DB1, dB1); DIAG_SET(D_PRB_DTB, (DWORD)dTb);
        if (dClk >= 800000000) {
            // restarted, wrapped or sentinel: new baseline only
        } else if (dClk) {
            g_prbPct0 = (DWORD)((ULONGLONG)dB0 * 100 / dClk); g_prbPct1 = (DWORD)((ULONGLONG)dB1 * 100 / dClk);
            DIAG_SET(D_PRB_PCT0, g_prbPct0); DIAG_SET(D_PRB_PCT1, g_prbPct1);
        }
        else if (!g_probeWant) g_probeArm = 1;               // a sample was taken but the clock is stuck: set up again
    }
    g_prbClk = clk; g_prbB0 = b0; g_prbB1 = b1; g_prbTb = tb; g_prbHave = 1;
}

#if DIAG_ENABLED
// CP clock (~500 MHz) spent on the overlay stream: reading it and issuing its writes, not memory completion
static DWORD g_ibLastAfter = 0;
static void ReadGpuIb() {
    if (!g_probeVa) return;
    DWORD after = g_probeVa[0], before = g_probeVa[3];
    // If the hook took the last request but nothing new arrived, the CP clock is stopped (a game owning
    // CP_PERFMON_CNTL can do that): request the setup again. This also covers modes 1 and 2, which skip ProbeGpu
    bool taken = (g_probeWant == 0);                 // diagnostics builds sample in every mode, so re-arm in every mode
    if (after == 0xDEADBEEF || before == 0xDEADBEEF) { if (taken) g_probeArm = 1; return; }   // never written
    if (after == g_ibLastAfter)                      { if (taken) g_probeArm = 1; return; }   // no new sample
    g_ibLastAfter = after; DWORD dt = after - before;
    if (dt > 50000000) return;                                 // implausible (over 100 ms): wrapped
    TSTAT(D_G_IB, dt);
}
#endif

// Collects what the current detailed mode shows (modes 1, 2 and 3; sensors only in mode 3)
static void GatherDetail(DWORD fps) {
    TMARK(tg); TMARK(ts); DWORD t = g_dTick++; STAGE(4);
    if (g_mode == 1) {                              // FPS / frame time line: the numbers come straight from RingFps
        g_dd.v[DV_FPST] = g_fpsTenths; g_dd.v[DV_FTT] = g_ftTenths;
        WSTAT_OUTER(D_T_W_GATHER, TNOW() - tg);
        return;
    }
    if (g_mode == 2) {                              // FPS statistics + graphs: no sensors are read
        FrameStats(g_dd, fps); GraphUpdate(); WLAP(D_T_W_FSTATS, ts);
        WSTAT_OUTER(D_T_W_GATHER, TNOW() - tg);
        return;
    }
    g_dd.v[DV_FPS] = Cap999(fps); WLAP(D_T_W_FSTATS, ts);   // mode 3 shows only the live FPS: no MIN / AVG / MAX / 1% Low
    ProbeGpu(); g_dd.v[DV_GPU] = (g_prbPct0 > 100) ? 100 : g_prbPct0; WLAP(D_T_W_PROBE, ts);
    CpuUsageUpdate(); DWORD busy = 0;
    for (DWORD n = 0; n < CPU_HW; n++) { g_dd.v[DV_CPU0 + n] = g_cpuBusy[n]; busy += g_cpuBusy[n]; }
    g_dd.v[DV_CPU] = (busy + 3) / CPU_HW; WLAP(D_T_W_CPU, ts); STAGE(5); g_dd.v[DV_RAM] = ReadRamMB();
    WLAP(D_T_W_RAM, ts);
    if ((t % DETAIL_TEMP_EVERY) == 0) {          // the SMC is shared with the system: read rarely
        STAGE(6); ReadTemps(&g_dd.v[DV_CPUT], &g_dd.v[DV_GPUT]); COUNT(D_SMC_N); WLAP(D_T_W_SMC, ts);
    }
    WSTAT_OUTER(D_T_W_GATHER, TNOW() - tg);
}

// Rebuilds the image for the current mode
static void BuildCurrent(DWORD fps, DWORD corner) {
    if (g_mode) { GatherDetail(fps); BuildDetailImage(corner, g_mode); }
    else        BuildBoxImage(fps, corner);
}

// Counts the static packets of the largest detailed layout (mode 3 or mode 2, whichever has more; mode 1 is tiny; the
// same for every corner and pixel format) by building it once into image 0, which is then forgotten (g_detKey 0 =
// full rebuild). Start-up only, before any stream exists
static DWORD DetMeasureStatic() {
    DetailData z; for (DWORD i = 0; i < DET_ROWS; i++) z.v[i] = 0;
    g_buildFmt = g_pixFmt; BuildDetailImg(z, 0, 0, 3);      // the sensor panel
    DWORD n = g_detStatN[0];
#if DISPLAY_MODES >= 3
    BuildDetailImg(z, 0, 0, 2);                     // different mode = different key: a full rebuild
    if (g_detStatN[0] > n) n = g_detStatN[0];
#endif
    g_detKey[0] = 0; g_detPalN[0] = 0;
    return n;
}

// ======== Frozen frame guard (Worker only) ========
// The Worker's 50 ms poll does not run while FreezeCheck sleeps, so a stream the hook asked for (new buffers after a
// loading screen) would wait for the whole check. The waits below build it themselves. Not used inside DrainWait,
// because PrebuildStreams calls that
static void ServiceMiss() {
    if (g_missReq) { g_missReq = 0; PrebuildStreams(g_boxVer, true); }
}

// Waits until FREEZE_WAIT_FRAMES frames have passed since frame count f0, or FREEZE_WAIT_MS
static void FreezeWait(DWORD f0) {
    for (DWORD ms = 0; ms < FREEZE_WAIT_MS && (g_frames - f0) < FREEZE_WAIT_FRAMES; ms += 10) { DelayMs(10); ServiceMiss(); }
}

// Does a front buffer dword hold this pixel? Any of the four endian orders is accepted
static __forceinline bool SamePix(DWORD v, DWORD p) {
    DWORD s16 = ((p & 0x00FF00FFu) << 8) | ((p >> 8) & 0x00FF00FFu);
    DWORD h32 = (p << 16) | (p >> 16);
    DWORD s32 = (s16 << 16) | (s16 >> 16);
    return v == p || v == s16 || v == s32 || v == h32;
}

// The four forms a pixel can take when read back (see SamePix); t = 0 as written, 1 byte swap per 16 bit, 2 full byte
// reverse, 3 half swap. Each is its own inverse
static __forceinline DWORD PixXf(DWORD p, DWORD t) {
    DWORD s16 = ((p & 0x00FF00FFu) << 8) | ((p >> 8) & 0x00FF00FFu);
    if (t == 0) return p;
    if (t == 1) return s16;
    if (t == 2) return (s16 << 16) | (s16 >> 16);
    return (p << 16) | (p >> 16);
}

// [0] background pixels, [1] text / graph pixels: read, still matching. xf = 1 + the read-back form seen on a pixel
// whose four forms all differ, 0 = none seen
struct FrzCount { DWORD n[2], hit[2], xf; };

static void FreezeRead(FrzCount &k, DWORD a, DWORD pix, DWORD ink) {
    if (!PeekOk(a)) return;
    __dcbf(0, (void *)a); __sync();             // never judge a stale cache line
    DWORD v = *(volatile DWORD *)a;
    k.n[ink]++;
    if (SamePix(v, pix)) {
        k.hit[ink]++;
        if (!k.xf) {                            // learn how this buffer reads back, only from a pixel that tells the forms apart
            DWORD c0 = pix, c1 = PixXf(pix, 1), c2 = PixXf(pix, 2), c3 = PixXf(pix, 3);
            if (c0 != c1 && c0 != c2 && c0 != c3 && c1 != c2 && c1 != c3 && c2 != c3)
                k.xf = (v == c0) ? 1u : (v == c1) ? 2u : (v == c2) ? 3u : 4u;
        }
    }
}

// True if front buffer entry e still holds the pixels of image p that image q does not write (q = 2: all of p's
// changing pixels). A game that repainted the buffer has replaced them
static bool FreezeHolds(DWORD e, DWORD p, DWORD q) {
    DWORD fb = g_hot.entry[e].fb; DWORD geom = g_hot.entry[e].geom;
    DWORD cols = (geom >> 12) & 0xFF, vis = (geom >> 22) & 0xFF, hgt = geom & 0xFFF;
    if (!fb || !cols || !vis) return false;
    DWORD cfg = g_hot.imgCfg[p], off0, off1, yo;
    BoxPos(cfg, cols, vis, hgt, off0, off1, yo);
    FrzCount k = { { 0, 0 }, { 0, 0 } };
    __try {
        if (!(cfg >> 2)) {                      // mode 0
            DWORD bg = BOX_BG_PIX;
            for (DWORD y = 0; y < 32; y++) {
                for (DWORD x = 0; x < 64; x++) {
                    DWORD w = (y << 1) | (x >> 5), bit = 1u << (x & 31);
                    if (!(g_wMask[p][w] & bit) || (q < 2 && (g_wMask[q][w] & bit))) continue;
                    DWORD pix = g_boxImgs[p][g_tiledTab[(y << 6) | x] >> 2]; DWORD yy = y + yo;
                    DWORD a = fb + ((yy >> 5) ? off1 : off0) + ((x >> 5) << 12) + g_tiledTab[((yy & 31) << 6) | (x & 31)];
                    FreezeRead(k, a, pix, (pix != bg) ? 1u : 0u);
                }
            }
        } else {                                // modes 1..3: only the dynamic regions change
            const BYTE *img = g_detImgs + p * DET_IMG_DWORDS;
            for (DWORD r = DET_STATIC_RGNS; r < g_rgnN[p]; r++) {
                const DetRgn &g = g_rgn[p][r];
                if (!g.cnt) continue;
                bool inQ = (q < 2) && g_rgn[q][r].cnt;
                for (DWORD y = g.y0; y < g.y1; y++) {
                    for (DWORD x = g.x0; x < g.x1; x++) {
                        DWORD w = y * DET_TILES_W + (x >> 5), bit = 1u << (x & 31);
                        if (!(g_detMask[p][w] & bit) || (inQ && (g_detMask[q][w] & bit))) continue;
                        DWORD yy = y + yo;
                        DWORD a = fb + off0 + (((yy >> 5) * cols + (x >> 5)) << 12) + g_tiledTab[((yy & 31) << 6) | (x & 31)];
                        FreezeRead(k, a, g_detPal[p][img[DetIdx(x, y)]], (g_detLit[p][w] & bit) ? 1u : 0u);
                    }
                }
            }
        }
    } __except (EXCEPTION_EXECUTE_HANDLER) {
        return false;
    }
    DIAG_SET(D_FRZ_READS, k.n[0] + k.n[1]); DIAG_SET(D_FRZ_MATCH, k.hit[0] + k.hit[1]);
    if (k.xf) g_frzXf = k.xf;
    // text and background must each match at least 90% (a plain black or white game screen matches only one of them)
    return k.n[0] + k.n[1] >= FREEZE_MIN_PIX && k.n[1] >= FREEZE_MIN_INK &&
           k.hit[0] * 10 >= k.n[0] * 9 && k.hit[1] * 10 >= k.n[1] * 9;
}

// True if two pixels (already in the frame buffer's own layout) are within FREEZE_FILL_TOL on every colour channel
static bool ColorNear(DWORD p, DWORD q) {
    DWORD bits = (g_pixFmt & 1) ? 10 : 8; DWORD mask = (1u << bits) - 1;
    for (DWORD s = 0; s < 3; s++) {
        DWORD a = (p >> (s * bits)) & mask, b = (q >> (s * bits)) & mask;
        if (bits == 10) { a >>= 2; b >>= 2; }
        if ((a > b ? a - b : b - a) > FREEZE_FILL_TOL) return false;
    }
    return true;
}

// Raw front buffer dword at absolute pixel (x, y); the caller wraps this in __try
static bool ReadGamePix(DWORD fb, DWORD cols, DWORD x, DWORD y, DWORD *out) {
    DWORD a = fb + (((y >> 5) * cols + (x >> 5)) << 12) + g_tiledTab[((y & 31) << 6) | (x & 31)];
    if (!PeekOk(a)) return false;
    __dcbf(0, (void *)a); __sync();
    *out = *(volatile DWORD *)a;
    return true;
}

// Called once when a freeze is confirmed. Reads one game pixel in the gap between the screen corner and the overlay,
// plus four down the tile beside the box (never drawn on). If they agree, the scene is flat: its colour becomes the
// cover colour (g_frzFillOk). If they disagree it is a multi-colour scene: g_frzHold stops new images so nothing
// is drawn over the frozen frame. If the sample cannot be taken (read-back order unknown, read failed), the cover is black
static void SampleFrozenBg(DWORD e, DWORD cfg) {
#if FREEZE_FILL_SAMPLE
    g_frzFillOk = false; g_frzHold = false;
    if (!g_frzXf) return;
    DWORD fb = g_hot.entry[e].fb; DWORD geom = g_hot.entry[e].geom;
    DWORD cols = (geom >> 12) & 0xFF, vis = (geom >> 22) & 0xFF, hgt = geom & 0xFFF;
    if (!fb || !cols || !vis) return;
    DWORD mode = cfg >> 2, corner = cfg & 3;
    DWORD bw = mode ? DET_TILES_W : 2, bh = mode ? DET_H : 32;
    DWORD col = (corner & 1) ? vis - bw - BOX_MARGIN_TILES : BOX_MARGIN_TILES;
    DWORD y0  = (corner & 2) ? hgt - bh - 32 * BOX_MARGIN_TILES : 32 * BOX_MARGIN_TILES;
    DWORD inset = (BOX_EDGE_GAP >= 3) ? 2 : 0;
    DWORD gx = col * 32 + ((corner & 1) ? bw * 32 - 1 - inset : inset);
    DWORD gy = y0 + ((corner & 2) ? bh - 1 - inset : inset);
    DWORD ox = (corner & 1) ? (col - 1) * 32 + 16 : (col + bw) * 32 + 16;   // a column of the tile just outside the box
    __try {
        DWORD v;
        if (!ReadGamePix(fb, cols, gx, gy, &v)) return;
        DIAG_SET(D_FRZ_RAW, v); DIAG_SET(D_FRZ_XF, g_frzXf);
        DWORD ref = PixXf(v, g_frzXf - 1);
        for (DWORD k = 1; k < 8; k += 2) {
            DWORD s;
            if (!ReadGamePix(fb, cols, ox, y0 + bh * k / 8, &s)) return;
            if (!ColorNear(ref, PixXf(s, g_frzXf - 1))) {           // a multi-colour scene
                g_frzHold = (FREEZE_HOLD_BUSY != 0);
                return;
            }
        }
        g_frzFill = ref; g_frzFillOk = true; DIAG_SET(D_FRZ_FILL, ref);
    } __except (EXCEPTION_EXECUTE_HANDLER) {
        g_frzFillOk = false; g_frzHold = false;
    }
#else
    (void)e; (void)cfg;
#endif
}

static __forceinline bool InMask(DWORD m, DWORD e) { return (((m >> e) | (m >> (FB_ENTRIES + e))) & 1) != 0; }

// Cover images come in two halves, and each front buffer must receive both. Waits until every buffer presented last
// tick has been presented again since the half just published (so it drew it), or FREEZE_DRAW_MS. HotState::seen is
// cleared for the wait and its old bits put back, so the active-buffer logic is not disturbed
#define FREEZE_DRAW_MS  600
static void FreezeDrawWait() {
    DWORD need = g_seenPrev, keep = g_hot.seen;
    g_hot.seen = 0; __sync();
    for (DWORD ms = 0; ms < FREEZE_DRAW_MS; ms += 10) {
        DWORD s = g_hot.seen; bool all = true;
        for (DWORD e = 0; e < FB_ENTRIES; e++)
            if (InMask(need, e) && !InMask(s, e)) all = false;
        if (all) break;
        DelayMs(10); ServiceMiss();
    }
    g_hot.seen |= keep;
}

// Once per tick, before the new image is built. Returns true while the frame is frozen
static bool FreezeCheck(bool usable) {
#if FREEZE_GUARD
    DWORD ver = g_boxVer, cur = ver & 1;
    if (!usable || ver < 2) return false;
    FreezeWait(g_pubFrame);                     // every buffer in use has had the current image
    if (!g_frz) {
        // Normal play, nothing visible happens: does a buffer still show pixels only the PREVIOUS image drew?
        DWORD old = cur ^ 1;
        if (g_hot.imgCfg[0] != g_hot.imgCfg[1] || g_imgFmt[0] != g_imgFmt[1]) return false;
        // g_hot.seen was cleared at the start of this tick, so let a few frames go by for it to fill again
        { DWORD fw = g_frames; for (DWORD ms = 0; ms < 60 && (g_frames - fw) < 3; ms += 10) { DelayMs(10); ServiceMiss(); } }
        for (DWORD e = 0; e < FB_ENTRIES; e++) {
            // Presented last tick AND again just now. A buffer whose game has quit is neither, and its memory may already
            // be freed: reading it faults, and each fault costs seconds
            if (InMask(g_seenPrev, e) && InMask(g_hot.seen, e) && FreezeHolds(e, old, cur)) {
                SampleFrozenBg(e, g_hot.imgCfg[cur]); DIAG_ADD(D_FRZ_ENTER); return true;
            }
        }
        return false;
    }
    // Frozen: stop drawing for a few frames. A repainting game wipes the cover image, a frozen one keeps it (so
    // nothing changes on screen)
    g_frzSeen = 0; __sync(); g_frzMute = 1; __sync();
    FreezeWait(g_frames);
    DWORD seen = g_frzSeen; bool frozen = true;
    for (DWORD e = 0; e < FB_ENTRIES; e++)
        if (InMask(seen, e) && !FreezeHolds(e, cur, 2)) frozen = false;
    g_frzMute = 0; __sync();
    return frozen;
#else
    (void)usable;
    return false;
#endif
}

// ======== Worker ========
// Patches the first 4 instructions of VdSwap, only if they match the dumped kernel
static void InstallHook() {
    volatile DWORD *kp = (volatile DWORD *)0x800C8B90;
    if (kp[0] != 0x7D8802A6 || kp[1] != 0x48044021 ||
        kp[2] != 0x9421FF40 || kp[3] != 0x3D608017) {
        g_diag[D_PATCH] = 0xBAD;
        return;
    }
    // Cache flush helper at g_tramp[16..19]: icbi 0,r3 ; sync ; isync ; blr
    g_tramp[16] = 0x7C001FAC; g_tramp[17] = 0x7C0004AC; g_tramp[18] = 0x4C00012C; g_tramp[19] = 0x4E800020;
    // Trampoline: replays the 4 overwritten instructions, then jumps to 0x800C8BA0
    g_tramp[0]  = 0x7D8802A6;   // mflr r12
    g_tramp[1]  = 0x3D608010;   // lis r11,0x8010
    g_tramp[2]  = 0x616BCBB4;   // ori r11,r11,0xCBB4  (register-save helper)
    g_tramp[3]  = 0x7D6903A6;   // mtctr r11
    g_tramp[4]  = 0x4E800421;   // bctrl  (replaces the original bl)
    g_tramp[5]  = 0x9421FF40;   // stwu r1,-0xC0(r1)
    g_tramp[6]  = 0x3D608017;   // lis r11,0x8017
    g_tramp[7]  = 0x3D80800C;   // lis r12,0x800C
    g_tramp[8]  = 0x618C8BA0;   // ori r12,r12,0x8BA0
    g_tramp[9]  = 0x7D8903A6;   // mtctr r12
    g_tramp[10] = 0x4E800420;   // bctr
    __dcbst(0, (void *)&g_tramp[0]);
    __sync();
    typedef VOID (*FlushFn)(PVOID); FlushFn flush = (FlushFn)(PVOID)&g_tramp[16]; flush((PVOID)&g_tramp[0]);
    DWORD hk = (DWORD)(PVOID)&HookVdSwap; g_diag[D_HOOKADDR] = hk; g_diag[D_TRAMP] = (DWORD)&g_tramp[0];
    g_diag[D_PATCH]    = 2;
    kp[1] = 0x616B0000 | (hk & 0xFFFF);    // ori r11,r11,lo
    kp[2] = 0x7D6903A6;                    // mtctr r11
    kp[3] = 0x4E800420;                    // bctr
    kp[0] = 0x3D600000 | (hk >> 16);       // lis r11,hi  (written last)
    __dcbst(0, (void *)kp);
    __sync();
    flush((PVOID)kp); g_diag[D_PATCH] = 3;
}
#if CONTROLLER_INPUT
static bool  g_comboWasHeld  = false;
static bool  g_cornerWasHeld = false;
static bool  g_modeWasHeld   = false;
static DWORD g_padMask  = 0;    // pads that answered last time
static DWORD g_padPolls = 0;

// Acts once per press of the toggle, corner or mode combo
static void PollToggle() {
    bool rescan = (g_padPolls++ % (PAD_RESCAN_MS / INPUT_POLL_MS)) == 0; DWORD pads = 0;
    bool held = false, cornerHeld = false, modeHeld = false;
    for (DWORD u = 0; u < 4; u++) {
        if (!rescan && !(g_padMask & (1u << u))) continue;
        XINPUT_STATE st;
        if (XInputGetState(u, &st) == ERROR_SUCCESS) {
            pads |= (1u << u); DWORD b = st.Gamepad.wButtons;
            if ((b & TOGGLE_BUTTONS) == TOGGLE_BUTTONS)       held = true;
            else if ((b & CORNER_BUTTONS) == CORNER_BUTTONS)  cornerHeld = true;
            else if ((b & MODE_BUTTONS) == MODE_BUTTONS)      modeHeld = true;
        }
    }
    g_padMask = pads; g_diag[D_PADS] = pads;
    if (held && !g_comboWasHeld) {
        // Turning on: restart frame stats and prebuild while still hidden, so the first frame is ready
        if (!g_overlayOn) { g_ftIdx = 0; g_fpsIdx = 0; g_fhN = 0; GraphReset(0); PrebuildStreams(g_boxVer, true); }
        g_overlayOn = g_overlayOn ? 0 : 1; g_diag[D_ENABLED] = g_overlayOn; COUNT(D_TOGGLES);
    }
    g_comboWasHeld = held;
    if (cornerHeld && !g_cornerWasHeld) {
        g_corner = (g_corner + 1) & 3; g_diag[D_CORNER] = g_corner;
    }
    g_cornerWasHeld = cornerHeld;
    if (modeHeld && !g_modeWasHeld) {
        DWORD next = (g_mode + 1) % DISPLAY_MODES;
        if (next >= 1 && !g_detReady) next = 0;          // no detailed memory
        g_fEntBad = 0;                                   // allocations that failed earlier are tried again
        if (next >= 1) g_dEntBad = 0;
        if (next >= 1 && g_mode == 0) {                  // leaving mode 0: fresh stats and graphs
            g_ftIdx = 0; g_fpsIdx = 0; g_fhN = 0; GraphReset(0);
            g_probeArm = 1;                              // GPU counters get set up now, not before
        } else if (next == 2) {                          // mode 1 -> mode 2: start the graphs from the recorded frames
            DWORD have = (g_ftIdx < FT_RING) ? g_ftIdx : FT_RING; GraphReset(g_ftIdx - have);
        }
        if (next == 3) { g_dTick = 0; g_probeArm = 1; }  // sensors were not read in modes 1 / 2: temperatures and GPU counters at once
        g_mode = next; g_diag[D_MODE] = next; COUNT(D_MODE_SW);
    }
    g_modeWasHeld = modeHeld;
}

#else
static void PollToggle() {}
#endif

static PVOID PhysAlloc(DWORD bytes, DWORD protect) { return XPhysicalAlloc(bytes, (ULONG_PTR)(~(ULONG_PTR)0), 0, protect); }

static DWORD WINAPI Worker(LPVOID) {
    DelayMs(START_DELAY_MS);        // nothing at all happens before this returns
    g_diag[D_STATE] = 1; g_diag[D_ENABLED] = g_overlayOn; g_diag[D_CORNER] = g_corner;
    g_diag[D_DET_MEM] = 2;          // until everything for the detailed mode is allocated
    // Cached CPU work memory for all modes, allocated up front (read a lot, so not write combined)
    PVOID wk = PhysAlloc(FPS_WORK_BYTES + DET_WORK_BYTES, PAGE_READWRITE);
    bool haveDet = (wk != 0);       // the detailed part of the CPU work memory exists
    DIAG_SET(D_MEM_WORK, wk ? (FPS_WORK_BYTES + DET_WORK_BYTES) : FPS_WORK_BYTES);
    if (!wk) wk = PhysAlloc(FPS_WORK_BYTES, PAGE_READWRITE);
    LogBlock(BLK_WORK, wk, haveDet ? (FPS_WORK_BYTES + DET_WORK_BYTES) : FPS_WORK_BYTES);
    if (!wk) return 0;                                  // the plugin stays idle
    BYTE *wb = (BYTE *)wk;
    g_boxImgs[0] = (DWORD *)wb; g_boxImgs[1] = g_boxImgs[0] + BOX_DWORDS; wb += WK_BOXIMGS_BYTES;
    g_wMask[0] = (DWORD *)wb; g_wMask[1] = g_wMask[0] + 64; wb += WK_WMASK_BYTES;
    g_slotPix = (WORD *)wb; wb += WK_SLOTPIX_BYTES;
    g_tiledTab = (WORD *)wb; wb += BOX_DWORDS * 2;      // pixel tables (Worker only); InitTiledTab writes every entry
    g_invTab   = (WORD *)wb; wb += 1024 * 2;            // wb now points at the detailed part
    for (DWORD i = 0; i < 2 * BOX_DWORDS; i++) g_boxImgs[0][i] = 0;
    for (DWORD i = 0; i < 128; i++) g_wMask[0][i] = 0;
    InitTiledTab(); InitGlyphTab();     // pixel tables: before the first image build (DetMeasureStatic uses them)
    // Fixes so far: detailed images as 8-bit palette indexes (DET_IMGS_BYTES) and, now, detailed streams that
    // are (a) per front buffer, allocated only when a detailed mode first needs them (EnsureDetMem), (b) one static
    // stream per buffer shared by both parities + two packed dynamic streams (DETAIL_DYN_MAX). Raising DETAIL_DYN_MAX
    // or FB_ENTRIES raises the total again. FB_ENTRIES stays 3 (2 flickers)
    // One small write-combined GPU block: the probe words. The FPS and detailed streams are allocated per front
    // buffer, when a mode first draws into it (EnsureFpsMem / EnsureDetMem)
    PVOID cb = GpuAlloc(PROBE_BYTES, BLK_PROBE);
    if (cb) DIAG_SET(D_MEM_CMD, PROBE_BYTES);
    DWORD va = (DWORD)cb;
    if (cb && PhysOf(va)) {
        g_cmdVa = va; g_cmdPhys = PhysOf(va);
        // GPU probe words (diagnostics builds sample the CP clock in every mode, release builds only in mode 3)
        g_probeVa = (volatile DWORD *)va;
        for (DWORD i = 0; i < 8; i++) g_probeVa[i] = 0xDEADBEEF;   // sentinel: never written by the GPU
        __sync();
#if DIAG_ENABLED
        g_probeArm  = 1;                                // armed at start-up so mode 0 can sample the CP clock from the first frame
#endif
        g_probePhys = g_cmdPhys;
        if (haveDet) {
            g_detImgs = (BYTE *)wb;
            g_detMask[0] = (DWORD *)(wb + DET_IMGS_BYTES);
            g_detMask[1] = g_detMask[0] + DET_MASK_DWORDS; g_detLit[0] = g_detMask[1] + DET_MASK_DWORDS;
            g_detLit[1] = g_detLit[0] + DET_MASK_DWORDS; g_detStat[0] = g_detLit[1] + DET_MASK_DWORDS;
            g_detStat[1] = g_detStat[0] + DET_MASK_DWORDS;
            BYTE *sp = wb + DET_IMGS_BYTES + DET_MASKS_BYTES;
            for (DWORD i = 0; i < DET_STATE_BYTES / 4; i++) ((DWORD *)sp)[i] = 0;
            g_rgn       = (DetRgn (*)[DET_REGIONS])sp; sp += DET_RGN_BYTES;
            g_slotStamp = (DWORD (*)[DET_REGIONS])sp;  sp += DET_SLOTTAB_BYTES;
            g_slotUsed  = (DWORD (*)[DET_REGIONS])sp;  sp += DET_SLOTTAB_BYTES;
            g_detPal[0] = (DWORD *)sp; g_detPal[1] = g_detPal[0] + 256;
            g_statCap   = DetMeasureStatic() + DET_STATIC_SLACK;       // the real static packet count of the largest layout
            g_statBytes = ((g_statCap * 3 * 4) + 127) & ~127;
            __sync();
            g_detReady  = 1;                            // last: PrebuildStreams and PollToggle test it
            g_diag[D_DET_MEM] = 1;
        }
        __sync();
        g_diag[D_CMDVA] = va; g_diag[D_CMDPHYS] = g_cmdPhys; g_diag[D_STATE] = 2;
    }
    InstallHook();
    // FPS from the timebase (49.875 MHz) over 0.5 s windows, polling the pads in between
    ULONGLONG t0 = __mftb(); DWORD f0 = g_frames;
    DWORD     imgFps    = 0xFFFFFFFF;       // number the current image stands for, 0xFFFFFFFF = none yet
    DWORD imgCorner = 0xFFFFFFFF; DWORD imgMode = 0; DWORD imgPixFmt = 0;
    DWORD     lastShown = 0xFFFFFFFF;       // newest measurement, built or not
    for (;;) {
        ULONGLONG t = __mftb(); ULONGLONG el = t - t0;
        if (el < 24937500ULL) {
            DWORD left = (DWORD)(((24937500ULL - el) * 1000ULL) / 49875000ULL) + 1;
            DelayMs(left < INPUT_POLL_MS ? left : INPUT_POLL_MS);   // also the latency for a stream the hook asked for
            TMARK(tpl); PollToggle(); WSTAT(D_T_W_POLL, TNOW() - tpl);
            if (g_missReq) {                    // the hook found no ready stream: fill the invalid slots now
                g_missReq = 0;                  // (valid ones are skipped, so nothing the hook uses is touched)
                PrebuildStreams(g_boxVer, true);
            }
            // Rebuild at once on a corner, mode or pixel layout change, or when shown again in mode 0 with an old number
            DWORD cn = g_corner, md = g_mode; DWORD pfNow = g_pixFmt;
            bool stale = g_overlayOn && md == 0 && imgFps != 0xFFFFFFFF && lastShown != imgFps;
            if (imgFps != 0xFFFFFFFF && (cn != imgCorner || md != imgMode || pfNow != imgPixFmt || stale)) {
                g_frz = false;
                BuildCurrent(lastShown, cn);
                imgPixFmt = pfNow;              // if the hook changed it during the build, the next poll rebuilds
                imgCorner = cn; imgMode = md; imgFps = lastShown;
            }
            continue;
        }
        TMARK(twk); DWORD f = g_frames;
        DWORD fps = (DWORD)(((ULONGLONG)(f - f0) * 49875000ULL + (t - t0) / 2) / (t - t0));
        fps = RingFps(fps, t - t0); g_diag[D_FPS] = fps; COUNT(D_WBEAT); f0 = f; t0 = t;
        // Active buffers = those drawn in the last two ticks (all while hidden, since nothing is recorded)
        if (g_overlayOn) {
            DWORD sn = g_hot.seen; g_hot.seen = 0; g_activeMask = sn | g_seenPrev; g_seenPrev = sn;
        } else {
            g_activeMask = 0xFFFFFFFF; g_seenPrev = 0xFFFFFFFF;
        }
        DWORD shown = (fps > 999) ? 999 : fps; lastShown = shown; DWORD cn = g_corner, md = g_mode;
        DWORD pf = g_pixFmt;
        g_frz = FreezeCheck(g_overlayOn && md == imgMode && cn == imgCorner && pf == imgPixFmt);
        if (!g_frz) g_frzHold = false;
        bool hold = g_frz && g_frzHold;         // multi-colour scene: leave the overlay as it is
        DIAG_SET(D_FRZ_STATE, g_frz ? 1 : 0);
        bool redo = g_frz || g_imgCover || g_holdSkipped;   // frozen: new cover image each tick; recovered: normal image at once
        if (hold) {
            g_holdSkipped = true;               // the numbers stay frozen; rebuilt as soon as the game repaints
        } else if (md) {
            // Sensors and statistics are read only while visible (or for a corner / mode change)
            if (g_overlayOn || md != imgMode || cn != imgCorner) {
                GatherDetail(shown);
                if (redo || md != imgMode || cn != imgCorner || pf != imgPixFmt || DetailChanged() || (md == 2 && g_gDirty)) {
                    BuildDetailImage(cn, md); imgPixFmt = pf;
                    if (g_frz && md == 2) { FreezeDrawWait(); BuildDetailImage(cn, md); FreezeDrawWait(); }   // cover images: both halves reach every buffer before the tick ends
                }
            }
            imgFps = shown;
        } else if (g_overlayOn || cn != imgCorner || md != imgMode || pf != imgPixFmt) {
            // Hidden and unchanged: nothing is built and imgFps keeps the number the image really holds
            if (redo || shown != imgFps || cn != imgCorner || md != imgMode || pf != imgPixFmt) {
                BuildBoxImage(shown, cn); imgPixFmt = pf;
            }
            imgFps = shown;
        }
        imgCorner = cn; imgMode = md;
#if DIAG_ENABLED
        ReadGpuIb();
#endif
#if DIAG_ENABLED
        g_probeWant = 1;                        // ask the hook for the next probe sample (diagnostics builds: any mode)
#else
        if (md == 3) g_probeWant = 1;           // only mode 3 (sensors) uses the GPU probe sample
#endif
        WSTAT_OUTER(D_T_W_TICK, TNOW() - twk); STAGE(1);
    }
}

extern "C" BOOL WINAPI DllMain(HANDLE, DWORD reason, LPVOID) {
    if (reason != DLL_PROCESS_ATTACH)
        return TRUE;
    HANDLE h = NULL; DWORD tid = 0;
    if (ExCreateThread(&h, 0, &tid, (PVOID)XapiThreadStartup, (LPTHREAD_START_ROUTINE)Worker, NULL, 2 | CREATE_SUSPENDED) >= 0 && h != NULL) {
        XSetThreadProcessor(h, WORKER_THREAD); SetThreadPriority(h, WORKER_PRIORITY); ResumeThread(h); CloseHandle(h);
    }
    return TRUE;
}
