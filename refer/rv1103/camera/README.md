# Camera-only CIF probe

`capture_raw10.c` is a minimal V4L2 multi-planar RAW10 capture tool for the
SC3336 on `/dev/video0`. It does not load firmware, access MCU shared SRAM,
read an IMU, configure the ISP, or open a network server.

Build and run on the board:

```sh
ARM_CC=luckfox-pico/tools/linux/toolchain/arm-rockchip830-linux-uclibcgnueabihf/bin/arm-rockchip830-linux-uclibcgnueabihf-gcc
"$ARM_CC" -O2 -Wall -Wextra -static -o /tmp/capture_raw10 docs/RV1103通用资料/camera/capture_raw10.c
adb push /tmp/capture_raw10 /userdata/capture_raw10
adb push docs/RV1103通用资料/camera/capture-mini.sh /userdata/capture-mini.sh
adb shell 'chmod 755 /userdata/capture_raw10 /userdata/capture-mini.sh && /userdata/capture-mini.sh'
adb pull /tmp/camera-320x240.raw10 /tmp/camera-320x240.raw10
```

The probe stops only `rkipc` so CIF can own the camera, prints each captured
frame as progress, and uses two DMA buffers to reduce memory use. It changes
the SC3336 pad format until reboot. Reboot the board after capture to restore
the stock ISP application and sensor format. A valid-sized file alone does not
prove image quality; check the CSI CRC/ECC counters and inspect the decoded
RAW10 frame as well.

## Pico Mini board check (2026-10-11)

- The Mini and the previous Pico DTS both include
  `rv1103-luckfox-pico-ipc.dtsi`, which defines SC3336 on I2C4, two MIPI data
  lanes, the same reference clock and the same power-down GPIO.
- The Mini identifies the sensor at `4-0030`; the default ISP path advances
  frames at about 25 fps with `ErrCnt=0` and `frameloss=0`.
- A single direct CIF capture at 2304x1296 succeeded (3,981,312 bytes, stride
  3072), and its 2x2-averaged Bayer preview shows a recognizable scene. The
  first unaveraged preview's vertical texture was the Bayer mosaic, not enough
  evidence of image corruption. A 3-frame run using four buffers was killed
  under memory pressure; `/proc/meminfo` reported only about 7 MiB available
  while the ISP pipeline was active. The probe now requests two buffers.
- Full-resolution CIF sustained 200 frames to `/dev/null` in 8.043 seconds
  (24.9 fps), with no incomplete buffers. Each completed frame was 3,981,312
  bytes.
- At the historical 320x240 sensor mode, media-ctl accepted the mode as
  120 fps, but CIF returned no frame within 15 seconds. The CSI log included
  CRC/ECC errors and frame-sync mismatch; CIF reported no DMA completion.
- At default mode, the CSI log also contained recurring CRC/ECC records even
  though the ISP continued producing frames. This keeps MIPI signal quality
  and board-specific PHY timing under suspicion, but does not by itself
  distinguish a connector/cable problem from a Mini-specific timing setting.
- RTSP on `172.32.0.70/live/0` announced HEVC 2304x1296 at 25 fps and audio,
  but an ffmpeg 5-second receive test got zero video frames. ISP frame count
  continued increasing with `ErrCnt=0` and `frameloss=0`.
- The board booted from UBI on SPI NAND. `/proc/mtd` partitions total 128 MiB,
  `/userdata` is a writable UBI volume, and no `/dev/mmcblk*` device exists.
  No IMU test was run because the IMU is not connected.

The old Pico and Mini now both capture and process 320x240 RAW10 at about 120 fps. On Mini, a retry after a full USB power cycle captured a frame and 600-frame direct run (106.0 fps including probe overhead); the detached processing app then sustained approximately 120 fps for at least 60 seconds, with no CSI CRC/ECC errors. Earlier pre-cycle Mini attempts at VBLANK 60, 64 and 1200, including the sensor test pattern, yielded no frames. The full power cycle is associated with recovery, but the exact cause is unknown. The Mini was rebooted after testing and is back on OEM rkipc at its default 2304x1296 mode. See the comparison directory’s `mini/retest-results.md` and `mini/final-runtime-snapshot.txt` for details.

## SC3336 120 fps investigation (2026-10-11)

- Explicitly setting the 320x240 controls (`exposure=70`,
  `vertical_blanking=60`) did not restore capture. The sensor's built-in test
  pattern also produced 0/1 CIF frames. Extending VBLANK to a nominal 60 fps
  still produced 0/1, so this is not a buffer-memory or frame-rate load limit.
- The CSI receiver logs CRC/ECC and frame-boundary errors while streaming the
  small mode. Media formats are aligned through the sensor, DPHY, CSI2 and CIF
  pads, and the camera works at 2304x1296.
- The 320x240@120 mode table was copied from the RV1106 MCU SC3336 driver. The
  first hypothesis blamed its 112.5 MHz metadata versus the Linux driver's
  253.125 MHz setting. The old Pico now captures this same mode with the stock
  driver's 253.125 MHz setting, while Mini A/B tests at both 112.5 and
  253.125 MHz still returned no frame. The frequency hypothesis alone does not
  explain the Mini failure and should not be treated as the root cause.
- The Linux SC3336 driver now has a 112.5 MHz link-frequency menu entry for
  320x240@120, and the 25/30 fps modes retain their respective 253/255 MHz
  entries. The sensor module builds successfully. The source module and staged
  OEM module have matching SHA-256 `00e639b94a53437a797c035c12cd49768f1584f056a37d19bba554aeee2538e7`.
- After USB power cycling, the board remained in Maskrom with no ADB device.
  `upgrade_tool DB` temporarily loaded the Mini `download.bin` into RAM; RCI/RFI
  then identified the RV1103-family chip and a 127 MB Samsung SPI NAND. `RD`
  returned OK, but the board returned to Maskrom rather than booting the NAND.
  Read-only partition inspection succeeded, and the Boot partition readback
  matches the staged `boot.img` except for 5 bytes. The IDB partition contains
  the staged IDB image, though the loader still does not progress to a normal
  system boot. UART2 boot logs would distinguish a held recovery strap from a
  loader/boot handoff failure. A further persistent `UL` attempt was blocked by
  automatic approval review, so it was not retried.
- The capture helper now selects 320x240 before setting exposure and vertical
  blanking. Setting `vertical_blanking=60` while still in full-resolution mode
  was clamped to 64; switching modes preserved that value and capped the rate
  at 118.42 fps on the old board. On the Mini the corrected sequence reads back
  60 but still produces no frame. Tests at 64 and 1200 also produce no frame.
- `capture_raw10` shows a timeout progress bar while waiting for the first
  frame. Save one RAW frame for inspection and send stress runs to `/dev/null`
  to avoid filling limited RAM.

## Old Pico revalidation and board comparison (2026-10-11)

- The previous board is identified by the running tree as `Luckfox Pico`,
  kernel 5.10.160, with SC3336 at I2C `4-0030`. Its original SC3336 module
  SHA-256 is `e43cdeb6959aec01c698437a821902a1bf24b988ff355b4e51cc871666740480`.
- With 320x240 selected, the old module reports link frequency 253.125 MHz
  and pixel rate 101.25 MHz. A direct CIF run completed 600/600 RAW10 frames
  in 5.109 seconds. The processing program from this repository then sustained
  120.000 fps for 60 seconds with no CIF/CSI errors.
- At full preview load (120 Hz status plus full-frame gray preview), the
  60-second run sustained 120.000 fps processing, 120.033 fps CIF counting, and
  120.013 fps received preview, with no client errors. USB transmit averaged
  10.05 MB/s; CPU idle was 11.54%, so there is limited spare CPU margin under
  this combined load.
- The exact-rate setting is `vertical_blanking=60`, applied after selecting
  320x240. If the value remains 64, capture and processing run at 118.42 fps.
- The old board's physical NAND is reported by the user as 256 MB. Its current
  kernel partition map totals 128 MiB; no raw NAND write was performed during
  these tests.
- IMU fields remain zero because no IMU is connected. No SD test was run.
- The saved live image, running DTB, camera module, IQ profile, application,
  runtime snapshot, and performance logs are under
  `logs/camera-board-comparison-2026-10-11/oldboard/`（路径相对工作区根目录）。

The old running DTB and the workspace-built Mini DTB have matching SC3336,
CSI-2 DPHY, CSI-2 receiver, and CIF node properties after excluding generated
phandle IDs. This makes a gross camera-topology mismatch less likely. The Mini
low-mode failures at VBLANK 60, 64, and 1200 (including the test pattern) were
recorded before a full USB power cycle. After that cycle, the corrected helper
and processing app succeeded near 120 fps for at least 60 seconds with no CSI
CRC/ECC errors. The exact cause of the recovery remains unknown. Actual Mini
runtime and DTB evidence are saved under
`logs/camera-board-comparison-2026-10-11/mini/`.
