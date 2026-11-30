# P4 link: ESP32-C5 tuner + ESP32-P4 display

The C5VRX-5 receiver runs on an ESP32-C5 board without PSRAM exactly as on
the XIAO (gain, AFC, calibration, DC servo, decoders, menu). Its
six-bit DAC codes leave on six pins with the PARLIO TX clock, and a UART
carries status and commands: nine wires plus ground. Two C5 boards are
supported: a board with the header rows 15, TX, RX, 10, 9, 8, 7, 6, 5 and
0, 1, 2, 3, 4, RST, 3V3, GND, 5V (the default build), and the DFRobot
FireBeetle 2 ESP32-C5 (DFR1284, ESP32-C5-WROOM-1U-N4: 4 MB flash, U.FL
antenna). A Guition JC1060P470C (ESP32-P4, 1024 x 600 MIPI-DSI LCD, GT911
touch) samples that bus, decodes the composite signal, shows the picture
4:3 on the left 800 x 600 of its screen with a touch settings and status
column on the right 224 px, and streams the same picture as a USB webcam
(UVC, MJPEG 800 x 600) on its high-speed USB port.

Status (2026-11-30): the raw-IQ link (decoder RAW, the P4 demodulating
with its own BitScrambler, 2026-11-01) is retired: it showed no benefit
over the C5's own demodulation (operator) and needed two more wires and the
C5's BOOT and LED pads for the IQ loopback. The link is again the code bus
below. The row board's pins (GPIO5..10, clock GPIO4) and its IQ loopback
are built but not yet checked over the link; see [Open items](#open-items). The
raw-IQ results stay in `docs/RESEARCH_LEDGER.md` ("Raw IQ to the P4") and
in git history (commits caa50718..7e5057af).

Status (2026-11-01, raw IQ, retired since): the P4's BitScrambler ran
U80P64-R1 on the C5's raw ring; PAL and NTSC locked with the same levels
as the C5's own P64, and RAW looked the same as the C5's P64 by eye
(operator). NTSC (a second camera/VTX, B5): 60 fields / 30 frames/s, line
63.552 us, fields alternating 262/263 lines with 240 rows, colour on ~99 %
of lines, a shallow sync (5.6 codes) locked. The P4 decoder is the same on
the code bus.

Status (2026-10-31, code bus, bench, one FireBeetle + one JC1060P470C, PAL
VTX on B5): the UART link, status column and touch controls work; the P4 shows a
stable PAL colour picture at the full rate (15,625 lines/s, 50 fields/s,
25 pictures/s shown, no overruns; decode task ~75 % of core 1), and the
C5's own menu (progressive) at 50 fields/s. UVC at full rate and range are
not checked yet. The P4 decoder also passes a host test on synthetic PAL
and NTSC (`p4/test/test_cvbs.c`: lock, standard, field parity and row
order, levels, horizontal position, colour bars, +-300 ppm clock, noise).

## Why this split

The C5 keeps all of C5VRX-5: the control loop (Direct Gain/LEVEL, AFC, DC
servo, calibration, profiles) is hardware-proven on the C5's own IQ ring
and stays there, unchanged, and so does the demodulator: the C5's decoder
setting (console `m`, menu DEMOD, the P4's decoder row: D32-R2, the
default, U50P64-R1, U80P64-R1 or U85Q)
runs in the C5's TX BitScrambler as on the XIAO, and the bus carries its
six-bit DAC codes. A resistor DAC on the same six pins still gives a
composite output.

The bus is source-synchronous (data and clock from the same PARLIO TX
unit, data changing on the falling edge): no sampling-phase search on the
P4, unlike raw MODEM_DIAG lanes that change at 80 MS/s. zerowidth's
`p4usb` fork moves raw 7+7 IQ lanes with its own minimal C5 firmware; this
project tried raw IQ to the P4 as well (2026-11-01, retired 2026-11-30:
`docs/RESEARCH_LEDGER.md`, "Raw IQ to the P4").

No C5VRX-5 code path changes outside `#ifdef C5VRX_P4LINK`: no gain-tick,
task-priority or AFC-period changes as in the Waveshare LCD build.

## Pipeline

```text
C5:  MODEM_DIAG Q4/I4 40 MS/s -> PARLIO RX -> raw 32 KiB ring              (unchanged)
       -> TX BitScrambler decoder (D32-R2 default; two lookups, unique CVBS20 as [D,D])
       -> PARLIO TX 40 MHz: 6 bits, clock out
          (row board: GPIO5..10, clock GPIO4; FireBeetle: GPIO2..7, clock GPIO8)
     p4link.c: UART1 115200 on GPIO11/12, status every 250 ms, commands -> s_commands
     (P4 side: UART1 on GPIO45/46)
P4:  PARLIO RX, external 40 MHz clock, 8-bit unit with six pins
       -> 24 x 4032 B ring (2.4 ms, internal RAM)
       -> core 0 fill task (PIE, fill.S): even bytes = 20 MS/s codes (raw history),
          pair sums = 10 MS/s samples (history)
       -> core 1 decode task: sync slicer, line PLL, broad pulses / field parity on the
          10 MS/s samples; per line chroma from the burst (PIE correlations, corr.S) and
          Y (PIE, luma.S) at source resolution (512 pixels) -> YUV420 rows
       -> core 0 copier task: rows into woven YUV420 frames (PSRAM, 3 buffers),
          written back in 32-row blocks
       -> PPA: YUV420 -> RGB565, 512 -> 800 columns (25/16), 480 -> 600 / 564 -> 600 rows
          (20/16, 17/16; a progressive field 240/282 rows, 40/16, 34/16) into one of two DPI
          frame buffers swapped on the panel's refresh (and the UVC frame); core 0 adds
          overlays and the settings column
       -> UVC task: hardware JPEG (q80) of the newest frame, 30 fps paced
```

- Source/tap: the C5's TX output, its DAC codes. Acquired rate 40 MHz bus,
  six bits; 20 MS/s unique codes. Ring: 94.5 KiB of whole 4032-byte DMA
  nodes, partial receive, EOF every eight nodes. It is allocated first at
  boot: it needs one block of internal DMA memory (32 nodes no longer fitted
  next to the colour histories: `capture=ESP_ERR_NO_MEM`).
- Ownership: the CPU never touches the IQ or the codes before the ring on
  either chip. P4 core 0 fills the
  histories, copies rows to PSRAM and renders; core 1 decodes. The P4 never
  paces the C5.
- Boundaries: a C5 verified restart (OUTPUT, DEMOD, profile) or its menu
  stops TX and the clock; the P4 ring then stalls, the picture holds and
  `NO VIDEO DATA` shows until the clock returns. A DMA lap (decoder late by
  more than a ring) drops the line lock and searches again.
- A reset through USB (flashing) does not clear the P4's BitScrambler
  routing (`HP_SYSTEM.bitscrambler_peri_sel`): after a raw-IQ firmware the
  code bus then went into a stopped BitScrambler and no data came until a
  reset by the button (2026-11-01). `cvbs_start` still clears it (log:
  `receive still routed through the BitScrambler`).

### Decoder

Six-bit codes, 0 = sync tip, about 20 = blanking (`DAC_IDLE_CODE`):

- Slice level: midpoint of the measured sync tip (1.5-3.5 us into each valid
  hsync) and blanking (8-9.2 us, after the burst), on 4-sample sums.
- Valid hsync: a falling crossing with the line still low 0.4-4 us later and
  blanking at 8-9.2 us, which rejects equalising (2.35 us) and broad pulses.
- Line clock: searched within +-1.5 us of the prediction; phase pulled half
  way to each valid edge, period by 1/32 of the error; it coasts through the
  vertical interval and missing pulses, unlocks after 40 missed lines.
- Vertical sync: accepted near the expected line count (+-6 lines) only,
  so dark picture or dropouts read as broad pulses cannot restart a field;
  after three fields without one, or a capture restart or lost line lock,
  the next one anywhere. Until 2026-11-01 that re-acquisition still ignored
  a field's first 100 lines: after a C5 menu on/off the progressive menu
  could stay shifted for good, and video crawled half a line a field
  until its vsync passed line 100 (host test `g_start_line`).
- Field start: a line more than 35 % below the slice level; a broad-pulse
  run starting mid-line marks the half-line field. PAL: the whole-line field
  is the top one; NTSC: the half-line field. A frame is published after its
  second field (or every field if the parity does not alternate). Menu
  FIELDS swaps the two. Fields that keep one parity (the C5's menu raster,
  progressive in this build) go into the frame as their own rows and the
  PPA scales them twice as much; doubling their lines on the CPU doubled the
  rows to copy and the decoder fell behind.
- Standard from the line period (64 vs 63.56 us): PAL 576 rows from line
  23/336, NTSC 480 rows from line 21/283.
- Levels: black at blanking, white at blanking + 2.33 (PAL) / 2.5 (NTSC)
  times the sync depth; CONTRAST and BRIGHTNESS on top, as fixed-point
  weights for the PIE routine. Each line starts at its nearest sample
  (+-25 ns); `[1 2 1]` on colour lines damps the subcarrier (-30 dB at
  4.43 MHz, -15 dB at 3.58 MHz).
- 10 MS/s for sync and luma: each history sample is the sum of two
  successive 20 MS/s codes, a free low-pass (about 5 MHz of luma).
- Clicks (black streaks in highlights, 2026-11-01): U80P64-R1 clicks,
  the same with the C5 or the P4 decoding. In the host model
  (`research/p4_clicks.py`, `research/p4_luma_clicks.py`) a click is one
  20 MS/s code ~13 low with ~5 high on either side (phase kept), which a
  `[1 3 3 1]` history and `[1 6 1]` on lines without a burst cancel. On 84
  real C5 snapshots (`research/p4_board_clicks.py`, gains 50-69, VTX at the
  bench) dips of 10+ codes hit ~3 % of picture samples, a third of them 2-5
  codes long, and the longer ones carry 0.7-1.4 turns of phase, about half
  still 0.5 turn or more net: FM threshold clicks (cycle slips), which a
  linear filter only spreads. That filter was tried on the board and showed
  no visible gain (operator), so it is not in. Another camera/VTX pair
  shows hardly any (operator): the first one's signal may be the cause
  (its deviation read 1.24). Remedies, if needed: concealment
  (a dip far below both sides, flagged by the IQ radius) or a demodulator
  with a lower threshold (in the C5's TX BitScrambler since the raw-IQ link
  is retired).
- Colour (PAL and NTSC), on the 20 MS/s codes (at 10 MS/s the demodulated
  chroma's 2 fsc image would alias to about 1 MHz): per line the burst and 64
  windows across the active line (one per 8 pixels), each correlated with
  zero-mean sin/cos tables over two subcarrier cycles, so luma and the 2 fsc
  term cancel. The line's own burst gives the carrier phase; PAL's V switch
  comes from the burst's +-45 degree swing between successive lines (a vote
  keeps the alternation), then the PAL delay line (two lines' mean) cancels
  phase errors. The burst amplitude sets the colour gain; a line without a
  usable burst stays grey. YUV420 keeps Cb on even rows and Cr on odd ones,
  so the two fields of a frame carry one each. SATURATION defaults to 30 %:
  the FPV link's chroma is noisy, and at 100 % (nominal) the noise showed
  (operator, 2026-10-31).
- CPU: a P4 load costs several cycles (p4usb found ~3-5), so scalar
  per-pixel loops ran 10-20 times slower than their instruction counts
  (the luma row ~23 cycles a pixel, a chroma multiply-accumulate ~17). The
  hot loops use the P4's PIE vector unit, 16 bytes an instruction: the
  fill (55 -> 30 % of core 0), the chroma correlations and the luma row.
  Rows go to PSRAM through a copier task on core 0, since a 768-byte copy
  into busy PSRAM stalled the decoder 3.3-5k cycles (esp_async_memcpy cost
  39k cycles a call). Scaling on the CPU managed 11 pictures/s; the PPA does
  it in ~17 ms, so the panel shows all 25.

PSRAM bandwidth (board, 2026-10-31): the panel scans its frame buffer out
of PSRAM 61 times a second (then; 50 for PAL since 2026-11-30). With the PPA running, writing the decoder's
whole 590 KB frame back from the cache in one burst at the end of each frame
starved the scanout now and then: a panel frame took 31.7 ms instead of
16.4 and showed white (about 6 a minute; 0 in 90 s without that burst).
The frame now goes back in 32-row blocks as fields finish them (0 late
frames in 2 minutes). Not the cause: the 1.2 MB cache invalidates (19 us
each). No help: rate-limiting the PPA's DMA2D, 32-byte PPA bursts (worse).
The console's `PANEL late_frames=` line counts frames that ended more than
1 ms late.

The continuous receive and the DMA position follow zerowidth's `p4usb`
decoder: the AXI-GDMA descriptor register names the next node as soon as
the current one starts, so data is complete up to the start of the node
before it (the same effect was measured on the C5's own RX ring with a
marker probe on the `waveshare-c5-lcd-1.47` branch).

## Wiring

| Signal | C5 row board GPIO | C5 FireBeetle GPIO | P4 GPIO | P4 header JP1 pin |
|---|---|---|---|---|
| D0 (LSB) | 5 | 2 | 2 | 9 |
| D1 | 6 | 3 | 3 | 11 |
| D2 | 7 | 4 | 4 | 13 |
| D3 | 8 | 5 | 32 | 19 |
| D4 | 9 | 6 | 33 | 21 |
| D5 (MSB) | 10 | 7 | 47 | 10 |
| Clock | 4 | 8 | 20 | 17 |
| UART C5 TX -> P4 RX | 11 (TX) | 11 | 45 | 14 |
| UART P4 TX -> C5 RX | 12 (RX) | 12 | 46 | 12 |
| GND | GND | GND | GND | 5, 6 or 16 |

On the row board the data and UART leave from the row 15, TX, RX, 10, 9,
8, 7, 6, 5 (GPIO15 stays free: it sits next to the antenna), the clock and
power from the other row 0, 1, 2, 3, 4, RST, 3V3, GND, 5V: GPIO4 is the
clock, GPIO0..3 are IQ loopback pads (next section), leave them
unconnected.

All link wires are on the P4's header JP1 again: the UART is back on P4
GPIO45/46 (JP1 pins 14/12, the raw-IQ link's bits 7/6), driven by UART1
through the GPIO matrix; GPIO37/38 (UART0, the other header) are no longer
used. The P4's console stays UART0 primary with USB-Serial-JTAG secondary
(read there): USB-Serial-JTAG as the primary console boot-looped the first
board (cache error during startup, 2026-11-01).

Keep the wires short (a few cm) and run a ground with the bundle, ideally
next to the clock. The P4 pins avoid what the JC1060P470C already uses:
GPIO0/5 (LCD reset), 1 (the power button of the camera example), 7/8
(touch/codec I2C), 21-23 (touch INT/RST, backlight), 26/27 (RS-485), 9-13
and 48 (audio), 28-31/34/35/49-52 (Ethernet), 39-44 (TF card).

GPIO39-48 of the P4 are powered by its on-chip LDO VO4 (also the TF card's
supply); the P4 firmware sets it to 3.3 V before it uses GPIO45-47.

Power: the C5 board from its own USB-C, or 3.3 V from JP1 pin 1/3 to its
3V3 pin with its USB-C unplugged. Power both boards together: the C5's
outputs should not drive an unpowered P4.

### The C5 side in this build

The link takes six data pins, the clock and UART GPIO11/12 (U0TXD/U0RXD:
the C5's ROM boot log also goes out on GPIO11; the P4 ignores it). USB
(GPIO13/14: console, web menu, `tools/flash.py`) stays free, and so do the
BOOT button (GPIO28, which works again) and the LED pads.

- **Row board** (default, `CONFIG_C5VRX_BOARD_ROW_P4LINK`; an
  ESP32-C5HF4, 4 MB flash in package, no PSRAM): data GPIO5..10, clock
  GPIO4 (not GPIO15: next to the antenna). IQ loopback (`RF_IQ_GPIO_NUMS`
  in `main/rf.h`): Q = 1/0/25/2 and I = 24/23/3/26, the XIAO's set with
  I0/I1/I3 on GPIO24/23/26 in place of the XIAO's GPIO27 (LED, strapping
  pin), GPIO5 and GPIO4 (link pins here). GPIO0..3 are on the second
  header row: leave them unconnected. Board 2026-11-30, link unwired:
  boot and `--check` pass, SPHASE settled (excess 42 mc2, limit 300; 43
  with the earlier I3 on GPIO4), `heap_min` 8484 B. Not checked: the C5
  boot with the P4 wired (GPIO7 is a C5 strapping pin and goes to P4
  GPIO4), and the link itself.
- **FireBeetle 2** (`CONFIG_C5VRX_BOARD_FIREBEETLE_P4LINK`, add
  `sdkconfig.p4link-firebeetle.defaults`): data GPIO2..7, clock GPIO8, the
  code-bus set of 2026-10-31. IQ loopback Q = 1/9/10/23, I = 27/24/25/26:
  the GDI display connector's SPI/I2C/control lines (no display fitted) and
  IO1; GPIO26/27 are on the IO board, leave them unconnected. Not GPIO0
  (3V3_C switch), 15 (LED), 28 (BOOT). The LSBs take the two loaded pads,
  IO1 (battery divider) and GPIO27 (GDI LCD_CS). GPIO2 is a C5 strapping
  pin and goes to P4 GPIO2; if the C5 ever fails to boot normally with the
  link wired, check that pin first. An XIAO-network resistor DAC may hang on
  GPIO2..7 for a composite output.

The C5 menu and boot screen always use the progressive raster in this
build (`menu.c`): the interlaced descriptor chain, when it fitted, left the
gain tasks no heap at boot on the FireBeetle (no PSRAM; `gain_obs`/
`gain_fast` `ESP_ERR_NO_MEM` boot loops). With it, and the UART link started
after the splash, `heap_min` is about 9.8 KB (2026-10-31). The P4
line-doubles progressive fields. Build from `sdkconfig.p4link.defaults`
with a fresh `sdkconfig.p4link` (delete a stale one, also when switching
boards): `CONFIG_FREERTOS_IN_IRAM=y` from an older configuration also
boot-looped it, and an old file keeps its board choice.

A saved decoder RAW (NVS key `p4demod` of the raw-IQ builds) is ignored:
the decoder comes from the normal decoder key (`TRANSPORT_DEMOD_KEY`,
D32-R2 when unset).

## Build and flash

C5 (ESP-IDF 6.0.2, as CI), the row board:

```sh
idf.py -B build-p4link -DSDKCONFIG=sdkconfig.p4link "-DSDKCONFIG_DEFAULTS=sdkconfig.defaults;sdkconfig.p4link.defaults" build
python tools/flash.py PORT --build build-p4link
```

A FireBeetle 2:

```sh
idf.py -B build-p4link-fb -DSDKCONFIG=sdkconfig.p4link-fb "-DSDKCONFIG_DEFAULTS=sdkconfig.defaults;sdkconfig.p4link.defaults;sdkconfig.p4link-firebeetle.defaults" build
python tools/flash.py PORT --build build-p4link-fb
```

P4 (ESP-IDF 5.5, as the board vendor's examples), for a P4 of revision 3
or later:

```sh
cd p4
idf.py build
idf.py -p PORT flash monitor
```

An early-revision P4 (the first JC1060P470C, as the vendor example) needs
`CONFIG_ESP32P4_SELECTS_REV_LESS_V3`: build it from a fresh `sdkconfig`
with `"-DSDKCONFIG_DEFAULTS=sdkconfig.defaults;sdkconfig.rev-less-v3.defaults"`.
A V3 image refuses to boot on an early chip and the reverse.

Flash the P4 through its full-speed USB-C (USB-Serial-JTAG, the console as
well). The other USB-C (the P4's high-speed PHY) is the webcam "C5VRX
Receiver", MJPEG 800 x 600 at 30 fps (PAL pictures repeat to fill 30).

Host test of the P4 decoder:

```sh
cd p4/test
cc -O2 -std=c11 -Istub -I../main test_cvbs.c -lm -o test_cvbs && ./test_cvbs
```

## Screen

Left 800 x 600: the picture (PAL 576 or NTSC 480 lines onto 600 rows; the
800 columns cover the 52 us active line, so 4:3). Short notices at the bottom:
`NO C5 LINK`, `NO VIDEO DATA` (no bus clock), `NO SYNC`, `SCANNING`.

Right 224 px, status: channel and MHz, VIDEO/NO VIDEO and the detected
standard, signal bar, C/N and gain index, AFC state and offset, decoded
pictures per second (and USB frames per second while a host streams).

Touch rows (receiver page; each sends a command to the C5, which saves its
settings as before):

| Row | Action | C5 command |
|---|---|---|
| CHANNEL - / + | channel within the band | `C<idx>` (new, tunes directly) |
| BAND - / + | band, same channel number | `C<idx>` |
| GAIN | next gain model | `G` |
| FILTER | next filter profile | `f` |
| VIDEO STANDARD | AUTO / PAL / NTSC | `v` |
| SCAN, AFC | band scan; AFC on/off | `s`; `A` (new) |
| C5 MENU, MORE > | opens the C5's own menu, which then shows in the picture | `o` |

While the C5 menu is open the rows become NEXT (`n`), SELECT (`x`) and EXIT
(`e`), so every C5VRX-5 menu item stays reachable.

MORE > (display page, kept in the P4's NVS unless noted; the bus clock
edge, CLK RISE/FALL, keeps its saved value but left the page for DEINT): BACKLIGHT,
CONTRAST, BRIGHTNESS, SATURATION (0 = B/W, default 30 %), CAL QUICK / CAL
FULL (`F` / `B` on the C5), DEINT (OFF: the two fields woven into one
picture; BOB: every field shown alone, line-doubled by the PPA, the bottom
one an output row lower) and FIELDS (swap the field order; also which
field bob shifts), the decoder (`m` on the C5:
cycles the C5's decoders) and BACK. OUTPUT stays in the C5's own menu.

Panel refresh rate and cadence. The vendor timing refreshes the panel at
60.9 Hz; the render task sets 50 Hz for PAL and 59.94 Hz for NTSC (the
vertical front porch on the DSI host and bridge, `display_set_refresh`,
after the operator's `esp32_usb_cd_player`, `board_lcd_set_refresh`,
CC0) as soon as a picture of the other standard arrives. The decoder's
copier wakes the render task once a picture is in PSRAM
(`cvbs_set_ready_task`), and the settings column redraws its status block
(every status line) apart from its button rows (only when they change).
The console's `PANEL hz= cadence=a/b/c/d/e` counts the pictures shown for
1, 2, 3, 4, 5+ refreshes. Board, 2026-11-30, PAL, v3.2 P4, 60 s each:

| Setup | Weave: pictures held 1/2/3/4 refreshes | Irregular |
|---|---|---|
| 60.9 Hz, 5 ms poll | 62 / 719 / 605 / 38 | 7.0 % |
| 60.9 Hz, copier wake | 68 / 742 / 618 / 47 | 7.8 % |
| 50 Hz | 134 / 1208 / 134 / 0 | 9.1 % |
| 50 Hz, column split | 27 / 1373 / 23 / 0 | 1.9 % |

At 60.9 Hz a 25/s picture stays 2 or 3 refreshes by nature; the 1s and 4s
are hitches. At 50 Hz every picture should stay 2: the whole column took
~12 ms of CPU drawing into PSRAM, 8 times a second, and a picture drawn
with it missed its refresh (the 1/3 pairs); the status block alone is
~3 ms. The rest (~25 a minute) is the phase between the free-running panel
(49.97 Hz) and the source drifting through a refresh boundary; locking the
panel to the source (nudging the porch) would remove it, not done. Bob at
50 Hz: 3052 of 3052 fields shown exactly one refresh each, PPA ~6 ms a
field, no late panel frames; FIELDS STD is the right order (operator).
NTSC at 59.94 Hz is not checked yet.

## Link protocol

UART, 115200 8N1, text lines (`main/p4link.c`, `p4/main/link.c`):

- C5 -> P4: `S idx= ch= f= lk= vid= std= det= sig= gm= g= menu= busy= scan= sp= prof= dem= out= cn= afc= cfo= dc= up=` every 250 ms
  and on `?`; `L <idx> <band> <MHz>` for each channel on `L`.
- P4 -> C5: `K<key>` (a console key from the set `o e v f n x c b s g G m`,
  or `F`/`B` for calibration), `C<idx>` (tune), `A` (AFC on/off), `?`, `L`.

Unknown lines are ignored on both sides (the C5's ROM boot log also goes
out on GPIO11). The C5 acts only on whole lines (`A`,
`?`, `L` alone, `K` plus one key, `C` plus digits). Commands go through the
same `s_commands` queue as the USB console, so the same busy/calibration
refusals apply.

## Open items

Board checks, in order:

1. Row board: boot with the P4 wired, `P4LINK ... ready`, `T` heap
   (`heap_min`) and the C5 menu opening, the IQ sampling phase on its
   loopback pads (`T` SPHASE), the BOOT button, reception against a XIAO.
2. P4: the picture on the row board's bus (`NO VIDEO DATA` gone; then CLK
   RISE vs FALL over the new wires).
3. Picture: lock, field parity (FIELDS), vertical/horizontal position,
   levels with each OUTPUT setting, both standards, the C5 menu raster.
4. UVC on the high-speed port with a host (Windows/macOS/Linux).

Then weak signal and range.

Clicks (black streaks in highlights) were FM threshold clicks of U80P64-R1
on that VTX's signal (see Decoder); the C5's D32-R2 (the default since
2026-11-15) suppresses clicks: not yet compared on the P4.

Not done: CI for the `p4/` project.

## Credits

- C5VRX-5 receiver: Twotoz and the C5VRX contributors.
- zerowidth's `p4usb` fork (https://github.com/zerowidth/C5VRX, branch
  `p4usb`, commit 3dfac08): the continuous PARLIO RX receive on the P4 with
  the descriptor-register DMA position (`p4usb/main/decode.c`), adapted in
  `p4/main/cvbs.c`; its use of the P4's BitScrambler in that receive
  path (`start_bs`), followed by the retired raw-IQ link; its decoder's
  4-sample sync sums; its PIE kernels
  (`chroma.S`, `luma.S`) as the model for `corr.S` and `luma.S`; the P4
  USB/UVC and revision settings as a reference. Its architecture (raw IQ to the P4,
  own C5 firmware) is the alternative discussed above.
- Panel init sequence, DSI timing, MIPI LDO and backlight: Guition's
  JC1060P470C `video_lcd_display` example (Espressif example code,
  CC0-1.0). The settings column's style and 5x7 font follow the board
  owner's settings panel in that example (`ui_panel.c`).
