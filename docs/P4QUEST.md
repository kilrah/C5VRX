# P4 Quest: C5VRX picture in a Meta Quest

A variant of the [P4 link](P4LINK.md) build for a Waveshare ESP32-P4-Module-DEV-KIT
(no display): the P4 decodes the C5's bus exactly as on the JC1060P470C, but
instead of building frames for an LCD it sends **every line as soon as it is
decoded**, uncompressed, as UDP to a Meta Quest. No encoder, no frame buffer,
no waiting for a field: a line leaves the P4 about a millisecond after the C5
received it.

Status (2026-11-23, bench, PAL VTX on E5, C5 decoder U80P64-R1 codes): the
Quest receives all 14,400 lines a second (50 fields/s), none dropped on the
P4, none lost on the link; colour picture in the PC receiver's snapshot, not
later looked at in the headset (operator: fine). Raw IQ (`dem=RAW`, the P4's
BitScrambler demodulates) and U85Q: also full rate, locked, after a bad D0
(GPIO2) wire was replaced; before that raw IQ found almost no hsyncs. (Raw IQ
is retired since 2026-11-30.)

## Pipeline

```text
C5 (FireBeetle, C5VRX-5 P4-link build, unchanged)
  -> 8-bit bus + clock, UART status/commands            (docs/P4LINK.md)
P4 (Waveshare): PARLIO RX -> fill (core 0) -> decoder (core 1, cvbs.c)
  -> per line: Y 512 + Cb 64 + Cr 64 bytes into a 96-row ring (stream.c)
  -> sender (core 0): Ethernet/IP/UDP headers written by hand, two lines a
     frame, a millisecond's lines in one USB transfer (ncm_host.c)
  -> USB high-speed host -> board hub -> Type-A -> Quest (CDC-NCM, 192.168.7.x)
Quest: app "C5VRX FPV" (DJI-on-Quest repository, quest-view flavor fpv): rows
  into textures as they arrive, YCbCr -> RGB in a shader, 4:3, drawn at every
  display refresh; deinterlacing "bob" (default) shows the newest field
  everywhere (the field being received above its newest line, the previous one
  below, each interpolated to full height) or "weave"; buttons for channel,
  band, scan, AFC and the C5's menu
```

- 14,400 lines/s (PAL 288 x 50, NTSC 240 x 60) x 644 bytes = ~75 Mbit/s with
  headers. The P4's USB host carries ~93 Mbit/s of UDP to the Quest once it
  packs several frames into one NCM transfer.
- Chroma: the decoder's 64 colour windows across the line, both Cb and Cr on
  every line (the LCD build keeps one per row, YUV420), window i centred on
  pixel 8i + 4; the Quest's linear texture filtering interpolates.
- Through lwIP a UDP send cost 70 us on an idle P4 and 250-600 us next to the
  capture and decoder: only half the lines got out. To the Quest the rows go
  past lwIP (headers by hand, UDP checksum 0, allowed in IPv4); status and
  commands still use lwIP, which also keeps the Quest's ARP entry.
- Ethernet (PC tools, 100 Mbit/s): to a client on the P4's Ethernet subnet
  the same two-row frames go straight to the EMAC driver (`esp_eth_transmit`).
  Its DMA buffers are 1408 B (one frame each), 30 for TX (~4 ms of rows),
  with the transmit mutex on, since lwIP's task sends too; when all are
  queued the sender waits a tick (`eth_full` in the `STREAM` line).
  Through lwIP only ~10,400 of the 14,400 rows/s got out (the P4's ring
  overflowed, ~4,000 rows/s); past lwIP all of them, nothing lost, 30 s
  (2026-11-24, PAL, PC on the LAN). A client behind a router still goes
  through lwIP.
- The sender runs on core 0 next to the fill task. On core 1, below the
  decoder, the decoder's bursts held it off long enough to overflow the ring.

## Latency

Test built in (command `T`, the Quest app's "Latency test" button): an LED
on P4 GPIO7 (low = on), held right in front of the FPV camera's lens, blinks
250 ms on / 250 ms off. Every decoded row carries its decode time; the P4
compares each row's mean luma with that row's while the LED was dark, and
the first row 24 levels brighter after a switch-on gives the latency from
the LED to the decoded line (camera, VTX, C5, P4). A result datagram follows
that row's frame, and the Quest app times its arrival to the end of the next
frame it draws (glFinish).

Bench, 2026-11-23 (PAL camera/VTX on B5, D32-R2 on the C5, Quest 3 at
90 Hz, USB):

| Part | Median | Range |
|---|---|---|
| LED -> line decoded on the P4 | 1.9 ms | 0-3.5 ms (another run 3.6-3.8 ms) |
| P4 -> Quest, drawn by the app | 5 ms | 1.6-29 ms |
| Quest compositor and display (2D panel) | ~50 ms | the rest of glass to glass |
| **Glass to glass** (phone filming the LED and a Quest lens at 480 fps) | **~60 ms** | 29 frames; the same with "bob, newest lines" and "bob, whole fields" |

The camera is a rolling shutter: whatever row it scans when the LED lights
brightens within a few milliseconds, and that line leaves the P4 at once
(the first bright row varied between ~130 and ~350). The app part includes
waiting for the next frame of a 90 Hz display (up to 11 ms).

## Wiring

As [P4LINK.md](P4LINK.md), on the Waveshare 40-pin header (Raspberry Pi
numbering: the 3V3 row is the odd pins), except the UART:

| Signal | C5 row board GPIO | C5 FireBeetle GPIO | P4 GPIO | Header pin |
|---|---|---|---|---|
| D0..D2 | 5, 6, 7 | 2, 3, 4 | 2, 3, 4 | 21, 19, 18 |
| D3, D4 | 8, 9 | 5, 6 | 32, 33 | 26, 29 |
| D5 | 10 | 7 | 47 | 37 |
| Clock | 4 | 8 | 20 | 13 (GND 14 next to it) |
| C5 TX -> P4 RX | 11 (TX) | 11 | **21** | **11** |
| P4 TX -> C5 RX | 12 (RX) | 12 | **22** | **12** |
| GND | GND | GND | GND | 14, 30, 34, 39 |

Since 2026-11-30 the bus is the C5's six code bits only (the raw-IQ link,
with D6/D7 on P4 GPIO46/45, header pins 36/40, is retired: P4LINK.md); the
row board is the C5 board P4LINK.md describes.

GPIO37/38 (header TXD/RXD) carry the board's own CH343 USB-UART: its TX held
GPIO38 against the C5's even with its USB unplugged, and the P4 never heard
the C5 (2026-11-23). Each board on its own USB power; no 5 V between them.

USB_SEL jumper in the position labelled "device" (it routes the high-speed
port to the hub and the Type-A ports). The Quest goes into a Type-A port with
its default USB function set to NCM once:

```sh
adb shell svc usb setScreenUnlockedFunctions ncm
```

## Build and flash

```sh
cd p4
idf.py -B build-quest -DSDKCONFIG=build-quest/sdkconfig "-DSDKCONFIG_DEFAULTS=sdkconfig.defaults;sdkconfig.quest.defaults" build
idf.py -B build-quest -p PORT flash
```

`p4/sdkconfig.defaults` now targets a P4 of revision 3 or later. The
existing `build-quest/sdkconfig` keeps the early-revision setting it was
made with; from a fresh one, add `sdkconfig.rev-less-v3.defaults` to the
defaults if this board's P4 is older than v3 (esptool prints the chip
revision when it flashes).

Console on the board's USB Serial/JTAG Type-C port (opening it resets the
board). `STREAM` lines: client, `raw=1` (rows past lwIP), rows sent,
`ring_full` (rows dropped because the sender fell behind).

## Wire format

UDP from the P4's port 30210 to whoever last sent `H` there (at least every
3 s); see `p4/main/stream.h`. Type 1: rows (`u16 row, u8 flags, Y[512],
Cb[64], Cr[64]`), type 2: the C5's and the decoder's status as text, 4/s.
Commands to the P4: `K<key>`, `C<idx>`, `A` as the link's (`link.h`).

PC receiver: `python p4/tools/stream_view.py P4_ADDRESS` (rates, the P4's
status, a PNG of the newest picture).

PC viewer: `python p4/tools/video_view.py P4_ADDRESS` (numpy, OpenCV):
the live picture in a window, deinterlaced as the Quest app (F2: "bob,
whole fields", the default, "bob, newest lines", "weave"), the status underneath with
rows/s at the PC, rows the P4 dropped and missing datagrams; arrows tune
channel/band, `a` AFC, `t` latency test, the C5 console keys (`o` menu,
`n`/`x`/`e` inside it, `G`, `f`, `v`, `s`, `m`, ...), F5 PNG, F11 full
screen. Over Ethernet (c5vrx-p4.local) it shows all 14,400 rows/s.

## Open items

- Latency: ~50 of the ~60 ms glass to glass are the Quest's 2D panel path
  (Android buffering, Horizon OS compositor, display). An OpenXR app drawing
  the picture as its own layer would skip the panel path.
- Horizontal sync tears on sharp transitions to white with one camera
  (operator: probably a too-hot signal); compare with other systems.
