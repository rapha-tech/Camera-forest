# OV64A40 snapshot

Takes one photograph with a Omnivision OV64A40 on
an ESP32-P4 and sends it over the console serial link as a JPEG. No SD card needed.


## Build and run

```bash
idf.py set-target esp32p4
```

The JPEG lands in `shot/ov64a40.jpg`. `capture.py` owns the serial port for
the whole run — flashing, resetting once, and reading the framed payload back
out — so close any other monitor first or esptool fails with `Access is denied`.
Choose a sensor window with `python capture.py --window-num 12`; valid window
numbers are 0-55, and the default is 6. The number is sent over USB Serial/JTAG
when the board prompts, so use that interface's port (for example,
`/dev/ttyACM0` on Linux).

Capture multiple windows in sequence without rebooting between them with
`python capture.py --windows 0,1,2,3`. The firmware prompts for each window
after the previous capture has been transferred. The camera stream and buffers
stay active for the whole sequence; only the sensor window control changes
between captures.

Capture and assemble the complete 8×7 window mosaic with:

```bash
python capture_mosaic.py --port /dev/ttyACM0 --flash
```

`--flash` flashes once before the first tile; omit it if the current firmware
is already flashed. All tiles are captured over one serial session, with no
ESP32 reboot or stream stop/start between windows. A Tk canvas fills in with
each 1156×992 tile. The
full-resolution PNG is saved to `../captures/ov64a40_mosaic/ov64a40_mosaic.png`
by default, alongside the individual tile captures. Pillow is required
(`python -m pip install pillow`).

Board defaults target the FireBeetle AI ESP32-P4: camera SCCB on I2C port 0,
SCL `GPIO8` / SDA `GPIO7`, and no reset or power-down routed (the Pi 15-pin CSI
connector carries neither, and the sensor free-runs on its own oscillator, so
there is no host XCLK either). Re-check `CAM_*` in
[`main/ov64a40_snapshot_main.c`](main/ov64a40_snapshot_main.c) for a different
board.

## Reading the output

```
ov64a40: detected OV64A40, PID=0x0219
ov64a40_snapshot: fixed settings: exposure=1200 lines, gain index=9, red gain=1.000, blue gain=1.000
ov64a40_snapshot:    t (ms) | luma | exp | gain_idx
ov64a40_snapshot:        50 |   34 | 1200 | 9
ov64a40_snapshot: keeper frame luma=42, exposure=1200 lines, gain index=9
```
## Fixed image settings

Every tile uses the same manual sensor exposure, sensor gain, and ISP red/blue
white-balance gains. The starting values are in
[`main/ov64a40_snapshot_main.c`](main/ov64a40_snapshot_main.c):
`FIXED_EXPOSURE_LINES` (1200), `FIXED_GAIN_INDEX` (9),
`FIXED_RED_GAIN` (1.0), and `FIXED_BLUE_GAIN` (1.0). Adjust these constants
and reflash to tune the mosaic. Automatic exposure and white balance are
disabled in the default ISP configuration so they cannot override these
settings. The fixed 1.0 white-balance gains are neutral, not a color
calibration; the OV64A40 CCM remains the identity matrix and has not been
measured against a color chart. With a NoIR module, infrared can contaminate
all three channels, so final color calibration must use the lighting under
which the camera will operate.

## Switches in the source

| Macro | Default | What it does |
| ----- | ------- | ------------ |
| `AIM_SECONDS` | 1 | warm-up time before selecting the keeper frame; exposure, gain, and white balance are fixed |
| `IMAGE_OUT_SERIAL` | 1 | send the frame down the console as JPEG |
| `IMAGE_OUT_SD` | 0 | also write a 24-bit BMP to `/sdcard/ov64a40.bmp`; costs ~8 s |
| `TEST_PATTERN` | 0 | sensor colour bars. Clean bars mean the MIPI/CSI/ISP transport is healthy and a bad picture is optics or tuning |
| `POISON_BUFFERS` | 0 | fill capture buffers with `0xA5` first and count survivors. Proves a frame is live DMA rather than untouched PSRAM — worth having because untouched PSRAM averages mid-scale and is easy to mistake for a real exposure |
