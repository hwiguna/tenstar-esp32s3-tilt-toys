# Tilt toys for the TENSTAR ESP32-S3 1.14" TFT

Three physics toys for the **TENSTAR TS-ESP32-S3** board (a clone of the Adafruit Feather ESP32-S3
TFT, with a 240×135 ST7789 IPS display and a QMI8658C accelerometer). Tilt the board and the
contents of the screen respond to real gravity.

![Liquid bead rolling around the pan, splashing into droplets and merging again](docs/blob.gif)

*The `blob` build, captured from the device's own renderer (frames dumped over USB serial while a
scripted tilt-and-shake sequence runs).*

| Build | Source | What it is |
|---|---|---|
| `tenstar` | `src/main.cpp` | **Falling sand**: one grain per 2×2 pixels, layered sand-art colours, piles at the angle of repose. Hold it upright and rotate it like an hourglass. |
| `liquid` | `src/liquid.cpp` | **Water**: the same engine, but droplets that can't fall flow sideways, so the liquid levels out. Rendered as one smooth, shaded body instead of individual grains. |
| `blob` | `src/blob.cpp` | **A liquid bead in a baking pan**: the screen is the bottom of a non-stick pan seen from above. Hold the board roughly flat and tilt it. The bead rolls, squashes against the walls without clinging, splits into droplets when shaken, and the droplets merge when they touch. |

All three use no graphics library. They drive the display over raw ESP-IDF SPI at 80 MHz with
ping-pong DMA buffers, and use both cores: the simulation runs on one core and the
renderer/IMU on the other.

## Building and flashing

Requires [PlatformIO](https://platformio.org/).

```sh
pio run -e blob -t upload      # liquid bead in a pan
pio run -e liquid -t upload    # water
pio run -e tenstar -t upload   # falling sand
```

`platformio.ini` sets `upload_port` / `monitor_port` to `COM13`. Change that to your board's port,
or delete those lines to auto-detect it. The board uses the ESP32-S3's built-in USB-Serial/JTAG
(not TinyUSB), so uploads auto-reset into the bootloader without pressing any buttons.

## Controls

**Sand and liquid**
- BOOT short press: refill
- BOOT hold 1 s: calibrate the tilt axes. A white bar appears; hold the board so the bar is the
  lowest edge and press BOOT. Repeat for the second bar. Saved to flash.
- Serial (115200): `r` refill, `c` calibrate, `p` print the accelerometer, `b` benchmark

**Blob**
- **First lay the board flat and hold BOOT for 1 s** to set "level" (saved to flash).
- BOOT short press: new bead
- Serial (115200): `r` new bead, `l` set level, `c` calibrate the screen axes (then BOOT for
  each bar), `p` print the accelerometer and axes, `t` per-stage timing
- Capture mode, used to make the animation above: `C` enters it (display paused). Each `X`
  advances a scripted demo by 1/15 s and sends `FRAME` plus a newline, then 240�135 big-endian
  RGB565 pixels. `D` resends the last frame, and `E` exits.

The axis calibration is shared by all three builds.

## How it works

### Sand (`main.cpp`)
- A cellular automaton on a 120×67 grid. Gravity comes from the accelerometer at any angle: grains
  fall in a blend of the two nearest of the 8 lattice directions and slide down 45° slopes. Each
  grain has its own velocity, so it accelerates while falling.
- An occupancy bitboard finds the grains that can actually move, 32 at a time, so settled sand
  costs almost nothing. A per-row "awake" mask skips quiet regions entirely.
- Both cores share the simulation. Each owns a band of rows or columns, and the split moves every
  step so no seam is visible.

### Liquid (`liquid.cpp`)
- Same engine as the sand. A droplet that is blocked below flows sideways along the surface,
  keeps going the same way, reverses at obstacles, and drips through gaps.
- Sideways moves are only allowed if they aren't uphill relative to the true gravity vector, so
  the surface settles level at any tilt, not only at 45° steps.
- Rendering: occupancy is blurred into a density field, smoothed over time, upsampled bilinearly
  and thresholded. That gives one continuous body with an anti-aliased edge and a bright surface
  highlight. Lone droplets still show as spray.

### Blob (`blob.cpp`)
- About 200 particles in a position-based fluid. They repel when closer than their rest spacing
  and attract a little beyond it. Particle sizes vary by ±30% so they never lock into a crystal
  and the liquid stays fluid.
- **Surface tension:** each particle is pulled toward the weighted centroid of its neighbours
  within 16 px, which rounds every droplet. Computing that over all pairs was too slow, so it's
  done on a coarse grid: particles are splatted into a 5 px grid and convolved with separable
  kernels, which gives the centroid sums for every point at once.
- **Non-wetting pan:** the walls bounce the bead back and gently push it away, so it never clings
  to the edges.
- **Tilt:** tilt is measured relative to a saved level plane. Each screen axis responds only to
  rotation around the other axis, and the response is amplified so about 6° of tilt gives full
  acceleration.
- **Speed:** the ESP32-S3 has no fast sqrt or divide, so the hot loops use the fast
  inverse-square-root trick. The simulation runs at a fixed 240 steps/s, about 3.2 ms per step.
- **Rendering:** particles are splatted into a density field, blurred, thresholded and shaded
  from the field's slope (light from the top-left), which gives the bead a lit rim, a shadowed
  side and a glint.

The main settings are `#define`s at the top of each source file. For the blob: `TILT_FULL`
(sensitivity), `KC` / `HC` / `KA` (how round it is and how easily it tears), `SHAKE_*` (splashing)
and `DAMP` (how quickly it coasts to a stop).

## Hardware notes

- Display: ST7789, 240×135 landscape (`MADCTL 0xA0`), offset (40, 53), inverted colours (IPS)
- IMU: QMI8658C at I²C 0x6B (or 0x6A), SDA 42 / SCL 41
- GPIO 21 powers the TFT and I²C sensors. It is power-cycled at boot so a reset in the middle of an
  I²C transfer can't leave the IMU hung.
