// Liquid bead in a baking pan, for TENSTAR TS-ESP32-S3 (1.14" ST7789 240x135 + QMI8658C IMU)
//
// The screen is the bottom of a pan seen from above; the board is held roughly flat and tilted.
// A bead of liquid sits on a water-repellent (non-wetting) surface: surface tension keeps it
// round, it rolls toward whichever way the pan dips, squashes and bounces off the walls without
// clinging to them, and a hard shake splits it into droplets that merge again when they touch.
//
//  * Core 1: particle sim (~200 particles, cohesive pair forces + long-range surface tension)
//  * Core 0: renderer - splats particles into a smoothed density field, thresholds it into a
//            continuous blob with slope-based shading, streams it over SPI DMA at 80 MHz
//
// BOOT button: short press = new bead, hold 1 s = set "level" (lay the board flat first).
// Serial (115200): r = new bead, l = set level, c = calibrate screen axes (then press BOOT for
//   each bar, as in the sand build), p = print accel

#include <Arduino.h>
#include <Wire.h>
#include <Preferences.h>
#include "driver/spi_master.h"
#include "driver/gpio.h"
#include "esp_heap_caps.h"
#include "esp_task_wdt.h"
#include "esp_system.h"

// ---------------- Board pins (Adafruit Feather ESP32-S3 TFT compatible) ----------------
#define PIN_MOSI   35
#define PIN_SCLK   36
#define PIN_CS     7
#define PIN_DC     39
#define PIN_RST    40
#define PIN_BL     45
#define PIN_PWR    21   // TFT + I2C power enable (active high)
#define PIN_SDA    42
#define PIN_SCL    41
#define PIN_PIXEL  33
#define PIN_BOOT   0

#define SPI_HZ     80000000
#define LCD_MADCTL 0xA0  // landscape (MV|MY)
#define X_OFF      40
#define Y_OFF      53
#define SW  240
#define SH  135

// ---------------- Bead physics (units: screen px, one sim step) ----------------
#define NP        200        // particles in the bead
#define SIM_HZ    240        // fixed sim step rate (all constants below are per step)
#define HR        8.0f       // short-range interaction radius
#define R0        (0.62f * HR)   // rest spacing (per pair scaled by the particles' sizes)
#define POLY      0.3f       // +-30% particle size spread: stops them locking into a crystal
#define KR        0.8f       // repulsion stiffness (incompressibility)
#define KA        0.03f      // short-range cohesion (low: the bead tears apart readily)
#define VISC      0.1f       // pair viscosity
#define ITERS     2          // constraint passes per step
#define HC        16.0f      // surface-tension range: droplets further apart than this stay separate
#define KC        0.04f      // surface-tension strength (rounds each droplet)
#define SHAKE_MIN  0.20f    // shake level where splashing starts
#define SHAKE_GAIN 6.0f
#define SHAKE_MAX  4.0f
#define DAMP      0.0067f     // rolling friction on the pan
#define BOUNCE    0.3f       // wall restitution
#define MARGIN    2.0f       // wall position
#define WALL_ZONE 3.0f       // walls gently repel within this distance (non-wetting: no clinging)
#define WALL_K    0.15f
#define G_STEP    0.022f      // acceleration (px/step^2) at full tilt
#define TILT_FULL 0.10f      // in-plane g (~6 deg of tilt) that gives full acceleration
#define TILT_DEAD 0.012f     // ignore tilts below ~0.7 deg (sensor noise / imperfect level)
#define TILT_MAX  1.6f       // tilting harder than TILT_FULL accelerates up to this multiple
#define MAXPAIRS  (NP * 12)

static float px[NP], py[NP], vx[NP], vy[NP], rad[NP];
static float sxA[NP], syA[NP], swA[NP];
static uint16_t pA[MAXPAIRS], pB[MAXPAIRS];
static float pR0[MAXPAIRS];
static int npairs;

static volatile float g_x = 0, g_y = 0, g_shake = 0;   // in-plane gravity in screen space (g units)
static volatile float lvlX = 0, lvlY = 0;              // (unused, always 0: level is a plane now)
// The pan's "level" plane, as its normal in the IMU frame. The screen axes used for tilt are the
// calibrated axes projected into this plane, so lying level reads exactly zero tilt and each
// screen axis only responds to rotation about the other one (no cross-talk, no offset).
static float nrm[3] = {0, 0, -1};
static float pex[3] = {1, 0, 0}, pey[3] = {0, -1, 0};
static volatile uint32_t simSteps = 0, simUsAccum = 0, simUsMax = 0, frames = 0;

static Preferences prefs;
static float ex[3] = {1, 0, 0}, ey[3] = {0, -1, 0};   // IMU-frame unit vectors of screen +x / +y
static volatile int calStage = 0;

static uint32_t rngState = 0x9E3779B9;
static inline uint32_t xr() { uint32_t x = rngState; x ^= x << 13; x ^= x >> 17; x ^= x << 5; return rngState = x; }
// fast 1/sqrt (bit trick + 2 Newton steps, ~1e-5 rel. error): the chip has no fast sqrt/div
static inline float rsq(float x) {
  union { float f; uint32_t u; } c = {x};
  c.u = 0x5F3759DF - (c.u >> 1);
  float y = c.f;
  y *= 1.5f - 0.5f * x * y * y;
  y *= 1.5f - 0.5f * x * y * y;
  return y;
}
static inline float frand() { return (xr() & 0xFFFFFF) * (1.0f / 16777216.0f); }

static void newBead() {
  // hex-packed disc in the middle of the pan
  const float sp = R0;
  float R = 1;
  for (;;) {
    int n = 0;
    for (int j = 0; ; j++) {
      const float yy = -R + j * sp * 0.866f;
      if (yy >= R) break;
      for (float xx = -R + ((j & 1) ? sp / 2 : 0); xx < R; xx += sp)
        if (xx * xx + yy * yy < R * R && n < NP) { px[n] = SW / 2 + xx; py[n] = SH / 2 + yy; n++; }
    }
    if (n >= NP) break;
    R += 0.5f;
  }
  for (int i = 0; i < NP; i++) { vx[i] = vy[i] = 0; rad[i] = 1 + POLY * (frand() * 2 - 1); }
}

// cell list for neighbour search
#define NGX ((int)(SW / HR) + 1)
#define NGY ((int)(SH / HR) + 1)
static int16_t cellHead[NGX * NGY], cellNext[NP], cellOf[NP];
static float pInv[MAXPAIRS];

// Surface tension on a coarse grid. For every particle we need
//   sum_j (x_j - x_i) w(x_j - x_i)   and   sum_j w(x_j - x_i),   w = (1 - dx^2/HC^2)(1 - dy^2/HC^2)
// Splatting particles into a grid and convolving with the (separable) kernels w and t*w gives both
// for every grid point at once - O(N + grid) instead of O(N^2) pairs.
#define CS 5.0f
#define GW ((int)(SW / CS) + 2)
#define GH ((int)(SH / CS) + 2)
#define KT ((int)(HC / CS))
static float rho[GH][GW], cA[GH][GW], cT[GH][GW], gF[GH][GW], gMx[GH][GW], gMy[GH][GW];
static float kA[2 * KT + 1], kTt[2 * KT + 1];
static void tensionInit() {
  for (int k = 0; k <= 2 * KT; k++) {
    const float t = (k - KT) * CS, a = 1 - t * t / (HC * HC);
    kA[k] = a > 0 ? a : 0; kTt[k] = t * kA[k];
  }
}
static void IRAM_ATTR tension() {
  memset(rho, 0, sizeof(rho)); memset(cA, 0, sizeof(cA)); memset(cT, 0, sizeof(cT));
  memset(gF, 0, sizeof(gF)); memset(gMx, 0, sizeof(gMx)); memset(gMy, 0, sizeof(gMy));
  static int16_t ixs[NP], iys[NP]; static float fxs[NP], fys[NP];
  for (int i = 0; i < NP; i++) {
    const float cx = px[i] * (1.0f / CS), cy = py[i] * (1.0f / CS);
    int ix = (int)cx, iy = (int)cy;
    if (ix > GW - 2) ix = GW - 2;
    if (iy > GH - 2) iy = GH - 2;
    const float fx = cx - ix, fy = cy - iy;
    ixs[i] = ix; iys[i] = iy; fxs[i] = fx; fys[i] = fy;
    rho[iy][ix] += (1 - fx) * (1 - fy); rho[iy][ix + 1] += fx * (1 - fy);
    rho[iy + 1][ix] += (1 - fx) * fy;   rho[iy + 1][ix + 1] += fx * fy;
  }
  // rows: scatter each non-empty cell (target sees source at offset t = src - target)
  for (int y = 0; y < GH; y++)
    for (int x = 0; x < GW; x++) {
      const float r = rho[y][x];
      if (r == 0) continue;
      for (int k = 0; k <= 2 * KT; k++) {
        const int tx = x - (k - KT);
        if (tx < 0 || tx >= GW) continue;
        cA[y][tx] += r * kA[k]; cT[y][tx] += r * kTt[k];
      }
    }
  // columns
  for (int y = 0; y < GH; y++)
    for (int x = 0; x < GW; x++) {
      const float a = cA[y][x], t = cT[y][x];
      if (a == 0 && t == 0) continue;
      for (int k = 0; k <= 2 * KT; k++) {
        const int ty = y - (k - KT);
        if (ty < 0 || ty >= GH) continue;
        gF[ty][x] += a * kA[k]; gMx[ty][x] += t * kA[k]; gMy[ty][x] += a * kTt[k];
      }
    }
  for (int i = 0; i < NP; i++) {
    const int ix = ixs[i], iy = iys[i]; const float fx = fxs[i], fy = fys[i];
    const float w00 = (1 - fx) * (1 - fy), w10 = fx * (1 - fy), w01 = (1 - fx) * fy, w11 = fx * fy;
#define SAMP(G) (G[iy][ix] * w00 + G[iy][ix + 1] * w10 + G[iy + 1][ix] * w01 + G[iy + 1][ix + 1] * w11)
    sxA[i] = SAMP(gMx); syA[i] = SAMP(gMy); swA[i] = SAMP(gF) - 1;
#undef SAMP
  }
}

static uint32_t prof[8];
#define PT(k) { uint32_t _t = micros(); prof[k] += _t - _pt; _pt = _t; }
static void IRAM_ATTR simStep(float gx, float gy, float kick) {
  uint32_t _pt = micros();
  // 1) external forces, rolling friction, optional shake kick
  for (int i = 0; i < NP; i++) {
    vx[i] = (vx[i] + gx) * (1 - DAMP);
    vy[i] = (vy[i] + gy) * (1 - DAMP);
    if (kick > 0) { vx[i] += (frand() - 0.5f) * kick; vy[i] += (frand() - 0.5f) * kick; }
  }
  PT(0);
  // 2) short-range neighbour pairs via a cell list (cell = HR, half stencil)
  const float h2 = HR * HR;
  for (int c = 0; c < NGX * NGY; c++) cellHead[c] = -1;
  for (int i = 0; i < NP; i++) {
    int cx = (int)(px[i] * (1.0f / HR)), cy = (int)(py[i] * (1.0f / HR));
    cx = cx < 0 ? 0 : (cx >= NGX ? NGX - 1 : cx); cy = cy < 0 ? 0 : (cy >= NGY ? NGY - 1 : cy);
    const int c = cy * NGX + cx;
    cellOf[i] = c; cellNext[i] = cellHead[c]; cellHead[c] = i;
  }
  npairs = 0;
  static const int8_t SX[4] = {1, -1, 0, 1}, SY[4] = {0, 1, 1, 1};
  for (int i = 0; i < NP; i++) {
    const int c = cellOf[i], cx = c % NGX, cy = c / NGX;
    const float xi = px[i], yi = py[i];
    auto tryPair = [&](int j) {
      const float dx = px[j] - xi, dy = py[j] - yi;
      if (dx * dx + dy * dy < h2 && npairs < MAXPAIRS) {
        const float r0 = R0 * 0.5f * (rad[i] + rad[j]);
        pA[npairs] = i; pB[npairs] = j; pR0[npairs] = r0; pInv[npairs] = KA * rsq((HR - r0) * (HR - r0)); npairs++;
      }
    };
    for (int j = cellNext[i]; j >= 0; j = cellNext[j]) tryPair(j);        // same cell, later in list
    for (int k = 0; k < 4; k++) {
      const int nx = cx + SX[k], ny = cy + SY[k];
      if (nx < 0 || nx >= NGX || ny >= NGY) continue;
      for (int j = cellHead[ny * NGX + nx]; j >= 0; j = cellNext[j]) tryPair(j);
    }
  }
  PT(1);
  // 3) viscosity: damp relative motion of neighbours
  for (int k = 0; k < npairs; k++) {
    const int i = pA[k], j = pB[k];
    const float dx = px[j] - px[i], dy = py[j] - py[i];
    const float r2 = dx * dx + dy * dy + 1e-9f;
    const float r = r2 * rsq(r2);
    const float w = (1 - r * (1.0f / HR)) * VISC * 0.5f;
    const float dvx = (vx[j] - vx[i]) * w, dvy = (vy[j] - vy[i]) * w;
    vx[i] += dvx; vy[i] += dvy; vx[j] -= dvx; vy[j] -= dvy;
  }
  PT(2);
  // 4) advance, remembering where everything was
  static float ox[NP], oy[NP], ivx[NP], ivy[NP];
  for (int i = 0; i < NP; i++) {
    ox[i] = px[i]; oy[i] = py[i]; ivx[i] = vx[i]; ivy[i] = vy[i];
    px[i] += vx[i]; py[i] += vy[i];
  }
  PT(3);
  // 5) pair constraints: push apart below rest spacing, pull together up to HR
  for (int it = 0; it < ITERS; it++) {
    for (int k = 0; k < npairs; k++) {
      const int i = pA[k], j = pB[k];
      float dx = px[j] - px[i], dy = py[j] - py[i];
      float r2 = dx * dx + dy * dy;
      if (r2 < 1e-6f) { dx = frand() - 0.5f; dy = frand() - 0.5f; r2 = dx * dx + dy * dy + 1e-6f; }
      if (r2 >= h2) continue;
      const float ir = rsq(r2), r = r2 * ir, r0 = pR0[k];
      const float push = r < r0 ? KR * (r0 - r) : -pInv[k] * (r - r0) * (HR - r);
      const float s = push * 0.5f * ir;
      px[i] -= dx * s; py[i] -= dy * s; px[j] += dx * s; py[j] += dy * s;
    }
  }
  PT(4);
  // 6) surface tension (pull toward the local centroid), non-wetting walls, velocities
  tension();
  PT(5);
  const float lo = MARGIN, hx = SW - 1 - MARGIN, hy = SH - 1 - MARGIN;
  for (int i = 0; i < NP; i++) {
    const float inv = KC * rsq((swA[i] + 1) * (swA[i] + 1));
    float x = px[i] + sxA[i] * inv, y = py[i] + syA[i] * inv;   // (sw includes self: F - 1 + 1)
    if (x < lo + WALL_ZONE) x += WALL_K * (lo + WALL_ZONE - x);
    if (x > hx - WALL_ZONE) x -= WALL_K * (x - (hx - WALL_ZONE));
    if (y < lo + WALL_ZONE) y += WALL_K * (lo + WALL_ZONE - y);
    if (y > hy - WALL_ZONE) y -= WALL_K * (y - (hy - WALL_ZONE));
    bool hitX = false, hitY = false;
    if (x < lo) { x = lo; hitX = ivx[i] < 0; } else if (x > hx) { x = hx; hitX = ivx[i] > 0; }
    if (y < lo) { y = lo; hitY = ivy[i] < 0; } else if (y > hy) { y = hy; hitY = ivy[i] > 0; }
    px[i] = x; py[i] = y;
    vx[i] = hitX ? -BOUNCE * ivx[i] : x - ox[i];
    vy[i] = hitY ? -BOUNCE * ivy[i] : y - oy[i];
  }
}

// ---------------- LCD (raw SPI + DMA) ----------------
static spi_device_handle_t lcd;
#define LINES_PER_CHUNK 27
#define NCHUNK (SH / LINES_PER_CHUNK)
static uint16_t *dmaBuf[2];
static spi_transaction_t trans[2];

static void lcdCmd(uint8_t cmd, const uint8_t *data = nullptr, int len = 0) {
  spi_transaction_t t = {};
  gpio_set_level((gpio_num_t)PIN_DC, 0);
  t.length = 8; t.flags = SPI_TRANS_USE_TXDATA; t.tx_data[0] = cmd;
  spi_device_polling_transmit(lcd, &t);
  if (len) {
    gpio_set_level((gpio_num_t)PIN_DC, 1);
    spi_transaction_t d = {};
    d.length = len * 8;
    if (len <= 4) { d.flags = SPI_TRANS_USE_TXDATA; memcpy(d.tx_data, data, len); }
    else d.tx_buffer = data;
    spi_device_polling_transmit(lcd, &d);
  }
}

// Black out the controller's whole 320x240 frame memory once. Only our 240x135 window is ever
// redrawn, so any panel row/column just outside it (offsets differ between panel batches) would
// otherwise show power-on garbage.
static void lcdClearRam() {
  uint8_t ca[4] = {0, 0, 319 >> 8, 319 & 0xFF}, ra[4] = {0, 0, 0, 239};
  lcdCmd(0x2A, ca, 4);
  lcdCmd(0x2B, ra, 4);
  lcdCmd(0x2C);
  gpio_set_level((gpio_num_t)PIN_DC, 1);
  memset(dmaBuf[0], 0, SW * LINES_PER_CHUNK * 2);
  int left = 320 * 240 * 2;
  while (left > 0) {
    const int n = left < SW * LINES_PER_CHUNK * 2 ? left : SW * LINES_PER_CHUNK * 2;
    spi_transaction_t t = {};
    t.length = n * 8; t.tx_buffer = dmaBuf[0];
    spi_device_polling_transmit(lcd, &t);
    left -= n;
  }
  uint8_t ca2[4] = {0, X_OFF, (uint8_t)((X_OFF + SW - 1) >> 8), (uint8_t)((X_OFF + SW - 1) & 0xFF)};
  uint8_t ra2[4] = {0, Y_OFF, 0, (uint8_t)(Y_OFF + SH - 1)};
  lcdCmd(0x2A, ca2, 4);
  lcdCmd(0x2B, ra2, 4);
}

static void lcdInit() {
  spi_bus_config_t bus = {};
  bus.mosi_io_num = PIN_MOSI; bus.miso_io_num = -1; bus.sclk_io_num = PIN_SCLK;
  bus.quadwp_io_num = -1; bus.quadhd_io_num = -1;
  bus.max_transfer_sz = SW * LINES_PER_CHUNK * 2 + 16;
  spi_bus_initialize(SPI2_HOST, &bus, SPI_DMA_CH_AUTO);
  spi_device_interface_config_t dev = {};
  dev.clock_speed_hz = SPI_HZ; dev.mode = 0; dev.spics_io_num = PIN_CS;
  dev.queue_size = 2; dev.flags = SPI_DEVICE_NO_DUMMY;
  spi_bus_add_device(SPI2_HOST, &dev, &lcd);

  pinMode(PIN_DC, OUTPUT);
  pinMode(PIN_RST, OUTPUT);
  digitalWrite(PIN_RST, 0); delay(10); digitalWrite(PIN_RST, 1); delay(120);

  lcdCmd(0x01); delay(150);                         // SWRESET
  lcdCmd(0x11); delay(120);                         // SLPOUT
  uint8_t v = 0x55; lcdCmd(0x3A, &v, 1);            // 16-bit colour
  v = LCD_MADCTL; lcdCmd(0x36, &v, 1);
  lcdCmd(0x21);                                     // INVON (IPS panel)
  lcdCmd(0x13);                                     // NORON
  uint8_t ca[4] = {0, X_OFF, (uint8_t)((X_OFF + SW - 1) >> 8), (uint8_t)((X_OFF + SW - 1) & 0xFF)};
  uint8_t ra[4] = {0, Y_OFF, 0, (uint8_t)(Y_OFF + SH - 1)};
  lcdCmd(0x2A, ca, 4);
  lcdCmd(0x2B, ra, 4);
  lcdCmd(0x29); delay(20);                          // DISPON

  for (int i = 0; i < 2; i++) {
    dmaBuf[i] = (uint16_t *)heap_caps_malloc(SW * LINES_PER_CHUNK * 2, MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
    memset(&trans[i], 0, sizeof(spi_transaction_t));
    trans[i].length = SW * LINES_PER_CHUNK * 16;
    trans[i].tx_buffer = dmaBuf[i];
  }
  lcdClearRam();
  pinMode(PIN_BL, OUTPUT); digitalWrite(PIN_BL, 1);
}

// ---------------- Blob rendering ----------------
// Particles are splatted (bilinear) into a half-resolution density grid, blurred twice with
// [1 2 1], clipped, upsampled bilinearly and thresholded: one smooth body, anti-aliased edge.
// The local slope of the density field picks one of 8 brightness levels (light from top-left),
// giving the bead a lit rim, a shadowed side and a little specular glint.
#define FW (SW / 2)
#define FH ((SH + 1) / 2)
#define LQ_T   80
#define LQ_AA  18
#define SPLAT  1400
static uint16_t accA[FH + 2][FW + 2], accB[FH + 2][FW + 2];
static uint8_t fld[FH + 2][FW + 2], shd[FH + 2][FW + 2];
static uint16_t lut[8][256];

static uint16_t rgb565s(uint8_t r, uint8_t g, uint8_t b) {
  uint16_t c = ((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3);
  return (c >> 8) | (c << 8);
}

static void buildLut() {
  static const float bg[3] = {6, 8, 16}, rim[3] = {170, 235, 255}, mid[3] = {30, 140, 235}, deep[3] = {8, 55, 165};
  for (int v = 0; v < 256; v++) {
    float c[3];
    for (int i = 0; i < 3; i++) {
      if (v < LQ_T - LQ_AA) c[i] = bg[i];
      else if (v < LQ_T) c[i] = bg[i] + (rim[i] - bg[i]) * (v - (LQ_T - LQ_AA)) / (float)LQ_AA;
      else if (v < LQ_T + 50) c[i] = rim[i] + (mid[i] - rim[i]) * (v - LQ_T) / 50.0f;
      else c[i] = mid[i] + (deep[i] - mid[i]) * min(1.0f, (v - LQ_T - 50) / (float)(255 - LQ_T - 50));
    }
    for (int s = 0; s < 8; s++) {
      float o[3];
      for (int i = 0; i < 3; i++) {
        if (v < LQ_T - LQ_AA) { o[i] = c[i]; continue; }
        float cc = c[i] * (0.55f + s * 0.09f);                   // lit / shadowed side
        if (s >= 6) cc += (255 - cc) * 0.25f * (s - 5);          // specular glint
        o[i] = min(255.0f, cc);
      }
      lut[s][v] = rgb565s((uint8_t)o[0], (uint8_t)o[1], (uint8_t)o[2]);
    }
  }
}

static void IRAM_ATTR buildField() {
  memset(accA, 0, sizeof(accA));
  for (int i = 0; i < NP; i++) {
    const float cx = px[i] * 0.5f - 0.5f, cy = py[i] * 0.5f - 0.5f;
    int ix = (int)floorf(cx), iy = (int)floorf(cy);
    const float fx = cx - ix, fy = cy - iy;
    ix += 1; iy += 1;
    if (ix < 0 || iy < 0 || ix > FW || iy > FH) continue;
    accA[iy][ix]         += (uint16_t)(SPLAT * (1 - fx) * (1 - fy));
    accA[iy][ix + 1]     += (uint16_t)(SPLAT * fx * (1 - fy));
    accA[iy + 1][ix]     += (uint16_t)(SPLAT * (1 - fx) * fy);
    accA[iy + 1][ix + 1] += (uint16_t)(SPLAT * fx * fy);
  }
  for (int pass = 0; pass < 2; pass++) {                       // [1 2 1] blur, x then y
    for (int y = 0; y < FH + 2; y++) {
      accB[y][0] = accA[y][0]; accB[y][FW + 1] = accA[y][FW + 1];
      for (int x = 1; x <= FW; x++) accB[y][x] = (accA[y][x - 1] + 2 * accA[y][x] + accA[y][x + 1]) >> 2;
    }
    memcpy(accA[0], accB[0], sizeof(accA[0])); memcpy(accA[FH + 1], accB[FH + 1], sizeof(accA[0]));
    for (int y = 1; y <= FH; y++)
      for (int x = 0; x < FW + 2; x++) accA[y][x] = (accB[y - 1][x] + 2 * accB[y][x] + accB[y + 1][x]) >> 2;
  }
  for (int y = 0; y < FH + 2; y++)
    for (int x = 0; x < FW + 2; x++) fld[y][x] = accA[y][x] > 255 ? 255 : accA[y][x];
  for (int y = 1; y <= FH; y++)
    for (int x = 1; x <= FW; x++) {
      const int g = (fld[y][x + 1] - fld[y][x - 1]) + (fld[y + 1][x] - fld[y - 1][x]);
      int s = 4 + g / 83;
      shd[y][x] = s < 0 ? 0 : (s > 7 ? 7 : s);
    }
}

// one screen line (byte-swapped RGB565) from the current density field
static inline void IRAM_ATTR renderLine(int py_, uint16_t *dst) {
  uint8_t L[FW + 2];
  const int cy = py_ >> 1;
  const uint8_t *A = fld[cy + 1], *B = fld[(py_ & 1) ? cy + 2 : cy];
  for (int x = 0; x < FW + 2; x++) L[x] = (uint8_t)((3 * A[x] + B[x]) >> 2);
  const uint8_t *S = shd[cy + 1];
  for (int x = 0; x < FW; x++) {
    const int v0 = (3 * L[x + 1] + L[x]) >> 2, v1 = (3 * L[x + 1] + L[x + 2]) >> 2;
    const uint16_t *lt = lut[S[x + 1]];
    dst[0] = lt[v0]; dst[1] = lt[v1];
    dst += 2;
  }
}

static void IRAM_ATTR renderFrame() {
  buildField();
  lcdCmd(0x2C);                                     // RAMWR - restarts at window origin
  gpio_set_level((gpio_num_t)PIN_DC, 1);
  spi_transaction_t *done;
  for (int ch = 0; ch < NCHUNK; ch++) {
    int b = ch & 1;
    if (ch >= 2) spi_device_get_trans_result(lcd, &done, portMAX_DELAY);
    for (int ly = 0; ly < LINES_PER_CHUNK; ly++)
      renderLine(ch * LINES_PER_CHUNK + ly, dmaBuf[b] + ly * SW);
    if (calStage) {                                  // calibration bar overlay
      uint16_t *d = dmaBuf[b];
      for (int ly = 0; ly < LINES_PER_CHUNK; ly++) {
        const int y = ch * LINES_PER_CHUNK + ly;
        for (int x = 0; x < SW; x++)
          if ((calStage == 1 && y >= SH - 8) || (calStage == 2 && x >= SW - 8)) d[ly * SW + x] = 0xFFFF;
      }
    }
    spi_device_queue_trans(lcd, &trans[b], portMAX_DELAY);
  }
  for (int i = 0; i < 2; i++) spi_device_get_trans_result(lcd, &done, portMAX_DELAY);
}

static TaskHandle_t renderHandle;
static void renderTask(void *) {
  for (;;) { renderFrame(); frames++; vTaskDelay(1); }
}

// ---------------- QMI8658C IMU ----------------
static uint8_t imuAddr = 0;

static void imuWrite(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(imuAddr); Wire.write(reg); Wire.write(val); Wire.endTransmission();
}

static bool imuInit() {
  for (uint8_t a : {0x6B, 0x6A}) {
    Wire.beginTransmission(a); Wire.write(0x00);
    if (Wire.endTransmission(false) != 0) continue;
    Wire.requestFrom(a, (uint8_t)1);
    if (Wire.available() && Wire.read() == 0x05) { imuAddr = a; break; }
  }
  if (!imuAddr) return false;
  imuWrite(0x60, 0xB0); delay(20);    // soft reset
  imuWrite(0x02, 0x40);               // CTRL1: address auto-increment, little endian
  imuWrite(0x03, 0x13);               // CTRL2: accel +-4g, ODR 1 kHz
  imuWrite(0x06, 0x00);               // CTRL5: no LPF (we filter ourselves)
  imuWrite(0x08, 0x01);               // CTRL7: accel enable
  delay(20);
  return true;
}

static bool imuRead(float &ax, float &ay, float &az) {
  Wire.beginTransmission(imuAddr); Wire.write(0x35);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(imuAddr, (uint8_t)6) != 6) return false;
  int16_t v[3];
  for (int i = 0; i < 3; i++) { uint8_t lo = Wire.read(), hi = Wire.read(); v[i] = (int16_t)(lo | (hi << 8)); }
  ax = v[0] / 8192.0f; ay = v[1] / 8192.0f; az = v[2] / 8192.0f;
  return true;
}

static float fax = 0, fay = 0, faz = 1, rax = 0, ray = 0, raz = 0;

static void updateGravity() {
  float ax, ay, az;
  if (!imuAddr || !imuRead(ax, ay, az)) return;
  rax = ax; ray = ay; raz = az;
  const float k = 0.25f;
  fax += (ax - fax) * k; fay += (ay - fay) * k; faz += (az - faz) * k;
  // accelerometer reads the reaction to gravity (points up), so gravity = -a
  g_x = -(fax * pex[0] + fay * pex[1] + faz * pex[2]);
  g_y = -(fax * pey[0] + fay * pey[1] + faz * pey[2]);
  float dx = ax - fax, dy = ay - fay, dz = az - faz;
  float s = sqrtf(dx * dx + dy * dy + dz * dz);
  g_shake = g_shake * 0.85f + s * 0.15f * 4.0f;
}

static volatile bool imuPause = false;
static void imuTask(void *) {
  for (;;) { if (!imuPause) updateGravity(); vTaskDelay(2); }
}

// ---------------- Level + axis calibration ----------------
static void computeAxes() {
  auto dot = [](const float *a, const float *b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; };
  float d = dot(ex, nrm);
  for (int i = 0; i < 3; i++) pex[i] = ex[i] - d * nrm[i];
  float n = sqrtf(dot(pex, pex)); for (int i = 0; i < 3; i++) pex[i] /= n;
  d = dot(ey, nrm);
  for (int i = 0; i < 3; i++) pey[i] = ey[i] - d * nrm[i];
  d = dot(pey, pex);
  for (int i = 0; i < 3; i++) pey[i] -= d * pex[i];
  n = sqrtf(dot(pey, pey)); for (int i = 0; i < 3; i++) pey[i] /= n;
}

static void setLevel() {
  // average the accelerometer while the pan lies level: that direction is the pan's normal
  float s[3] = {0, 0, 0};
  imuPause = true; delay(10);
  for (int i = 0; i < 32; i++) { float a, b, c; if (imuRead(a, b, c)) { s[0] += a; s[1] += b; s[2] += c; } delay(3); }
  imuPause = false;
  const float n = sqrtf(s[0] * s[0] + s[1] * s[1] + s[2] * s[2]);
  if (n < 1e-3f) return;
  for (int i = 0; i < 3; i++) nrm[i] = s[i] / n;
  prefs.putBytes("nrm", nrm, sizeof(nrm));
  computeAxes();
  Serial.printf("level set: normal (%.3f, %.3f, %.3f)\n", nrm[0], nrm[1], nrm[2]);
}

static void startCal() { calStage = 1; Serial.println("calibrate: make the white bar the LOWEST edge, press BOOT"); }

static void calConfirm() {
  float s[3] = {0, 0, 0};
  imuPause = true; delay(10);
  for (int i = 0; i < 32; i++) { float a, b, c; if (imuRead(a, b, c)) { s[0] += a; s[1] += b; s[2] += c; } delay(3); }
  imuPause = false;
  float n = sqrtf(s[0] * s[0] + s[1] * s[1] + s[2] * s[2]);
  if (n < 1e-3f) return;
  float *e = (calStage == 1) ? ey : ex;
  for (int i = 0; i < 3; i++) e[i] = -s[i] / n;
  if (calStage == 1) { calStage = 2; Serial.println("calibrate: now make the RIGHT bar the lowest edge, press BOOT"); return; }
  float d = ex[0] * ey[0] + ex[1] * ey[1] + ex[2] * ey[2];
  for (int i = 0; i < 3; i++) ex[i] -= d * ey[i];
  n = sqrtf(ex[0] * ex[0] + ex[1] * ex[1] + ex[2] * ex[2]);
  for (int i = 0; i < 3; i++) ex[i] /= n;
  prefs.putBytes("ex", ex, sizeof(ex)); prefs.putBytes("ey", ey, sizeof(ey));
  Serial.printf("calibrated: ex=(%.2f,%.2f,%.2f) ey=(%.2f,%.2f,%.2f)\n", ex[0], ex[1], ex[2], ey[0], ey[1], ey[2]);
  calStage = 0;
  computeAxes();
}

// ---------------- Capture mode (for making the README animation) ----------------
// Serial 'C' enters capture mode (display paused, new bead), each 'X' advances the sim by
// CAP_STEPS steps of a scripted tilt/shake demo and dumps the frame as "FRAME\n" + 240*135
// big-endian RGB565 pixels, 'E' leaves capture mode.
#define CAP_STEPS (SIM_HZ / 15)          // 15 fps animation
static bool capMode = false;
static uint32_t capStep = 0;

// scripted tilt (in g, screen axes) and shake kick for demo time t (seconds)
static void demoInput(float t, float &tx, float &ty, float &kick) {
  tx = ty = 0; kick = 0;
  if (t < 0.5f) return;                                        // rest
  if (t < 4.5f) {                                              // roll it around the pan
    const float a = (t - 0.5f) * (2 * PI / 4.0f);
    tx = 0.09f * cosf(a); ty = 0.09f * sinf(a); return;
  }
  if (t < 5.0f) return;
  if (t < 5.09f) { kick = 3.0f; return; }                      // sharp shake: splash
  if (t < 6.8f) return;                                        // droplets drift apart
  if (t < 9.3f) { tx = -0.06f; ty = 0.05f; return; }           // tilt: droplets gather and merge
  tx = 0.08f; ty = -0.02f;                                     // merged bead rolls away
}

static void capFrame() {
  for (int k = 0; k < CAP_STEPS; k++, capStep++) {
    float tx, ty, kick;
    demoInput(capStep / (float)SIM_HZ, tx, ty, kick);
    const float m = sqrtf(tx * tx + ty * ty);
    float gx = 0, gy = 0;
    if (m > TILT_DEAD) {
      const float a = min(TILT_MAX, (m - TILT_DEAD) / (TILT_FULL - TILT_DEAD)) * G_STEP / m;
      gx = tx * a; gy = ty * a;
    }
    simStep(gx, gy, kick);
  }
  buildField();
}

// dump the current frame (resendable with 'D' if the host lost bytes)
static void capDump() {
  static uint16_t line[SW];
  Serial.print("FRAME\n");
  for (int y = 0; y < SH; y++) {
    renderLine(y, line);
    const uint8_t *p = (const uint8_t *)line;
    size_t left = sizeof(line);
    while (left) {                                   // the USB FIFO can accept less than asked
      const size_t n = Serial.write(p, left);
      p += n; left -= n;
      if (!n) { esp_task_wdt_reset(); delay(1); }
    }
  }
  Serial.flush();
}

// ---------------- Setup / loop ----------------
void setup() {
  Serial.begin(115200);
  Serial.setTxTimeoutMs(5);
  pinMode(PIN_PWR, OUTPUT); digitalWrite(PIN_PWR, 0); delay(30); digitalWrite(PIN_PWR, 1);
  neopixelWrite(PIN_PIXEL, 0, 0, 0);
  pinMode(PIN_BOOT, INPUT_PULLUP);
  delay(50);

  prefs.begin("sand", false);   // shares the axis calibration with the sand/liquid builds
  if (prefs.getBytesLength("ex") == sizeof(ex)) { prefs.getBytes("ex", ex, sizeof(ex)); prefs.getBytes("ey", ey, sizeof(ey)); }
  if (prefs.getBytesLength("nrm") == sizeof(nrm)) prefs.getBytes("nrm", nrm, sizeof(nrm));
  computeAxes();

  buildLut();
  tensionInit();
  newBead();
  lcdInit();

  Wire.begin(PIN_SDA, PIN_SCL, 400000);
  bool ok = imuInit();
  Serial.printf("QMI8658 %s (addr 0x%02X)\n", ok ? "OK" : "NOT FOUND", imuAddr);
  esp_task_wdt_init(3, true);
  esp_task_wdt_add(NULL);

  disableCore0WDT();
  xTaskCreatePinnedToCore(renderTask, "render", 4096, nullptr, 4, &renderHandle, 0);
  xTaskCreatePinnedToCore(imuTask, "imu", 4096, nullptr, 6, nullptr, 0);
}

void loop() {
  esp_task_wdt_reset();
  static uint32_t simT = micros(), lastReport = millis();
  const uint32_t period = 1000000 / SIM_HZ;
  uint32_t now = micros();

  if (calStage || capMode) simT = now;
  else {
    int n = 0;
    while ((int32_t)(now - simT) >= (int32_t)period && n < 4) {
      // tilt -> acceleration: subtract level, dead zone, then amplify so small tilts matter
      float tx = g_x - lvlX, ty = g_y - lvlY;
      const float m = sqrtf(tx * tx + ty * ty);
      float gx = 0, gy = 0;
      if (m > TILT_DEAD) {
        const float a = min(TILT_MAX, (m - TILT_DEAD) / (TILT_FULL - TILT_DEAD)) * G_STEP / m;
        gx = tx * a; gy = ty * a;
      }
      const float sh = g_shake;
      const float kick = sh > SHAKE_MIN ? min(SHAKE_MAX, (sh - SHAKE_MIN) * SHAKE_GAIN) : 0;
      const uint32_t t0 = micros();
      simStep(gx, gy, kick);
      const uint32_t el = micros() - t0;
      simUsAccum += el; if (el > simUsMax) simUsMax = el;
      simSteps++;
      simT += period; n++;
    }
    if ((int32_t)(now - simT) > (int32_t)(period * 8)) simT = now;   // can't keep up: slow-mo, don't spiral
  }

  // BOOT: short press = new bead / confirm calibration step, hold 1 s = set level
  static uint32_t pressT = 0; static bool pressed = false, longDone = false;
  bool down = !digitalRead(PIN_BOOT);
  if (down && !pressed) { pressed = true; pressT = millis(); longDone = false; }
  if (down && pressed && !longDone && !calStage && millis() - pressT > 1000) { longDone = true; setLevel(); }
  if (!down && pressed) {
    pressed = false;
    if (!longDone && millis() - pressT > 30) { if (calStage) calConfirm(); else newBead(); }
  }

  while (Serial.available()) {
    switch (Serial.read()) {
      case 'c': startCal(); break;
      case 'C': if (!capMode) { vTaskSuspend(renderHandle); delay(30); Serial.setTxTimeoutMs(2000);
                                newBead(); capStep = 0; capMode = true; } break;
      case 'X': if (capMode) { capFrame(); capDump(); } break;
      case 'D': if (capMode) capDump(); break;
      case 'E': if (capMode) { capMode = false; Serial.setTxTimeoutMs(5); vTaskResume(renderHandle); } break;
      case 'l': setLevel(); break;
      case 'r': newBead(); break;
      case 't': Serial.printf("prof us: forces %u pairs %u visc %u adv %u cons %u tens %u (of %u steps)\n", prof[0], prof[1], prof[2], prof[3], prof[4], prof[5], simSteps);
                memset(prof, 0, sizeof(prof)); break;
      case 'p': Serial.printf("raw accel x=%.2f y=%.2f z=%.2f -> screen g=(%.3f, %.3f) level=(%.3f, %.3f) pex=(%.2f,%.2f,%.2f) pey=(%.2f,%.2f,%.2f) n=(%.2f,%.2f,%.2f)\n",
                              rax, ray, raz, g_x, g_y, lvlX, lvlY, pex[0], pex[1], pex[2], pey[0], pey[1], pey[2], nrm[0], nrm[1], nrm[2]); break;
    }
  }

  if (!capMode && millis() - lastReport >= 1000) {
    lastReport = millis();
    uint32_t st = simSteps, us = simUsAccum, fr = frames, wmax = simUsMax;
    simSteps = 0; simUsAccum = 0; frames = 0; simUsMax = 0;
    if (Serial.availableForWrite() >= 200)
      Serial.printf("LCD %u fps | sim %u steps/s, %.0f us/step (worst %u us) | pairs %d | tilt=(%.3f,%.3f) shake=%.2f\n",
                    fr, st, st ? (float)us / st : 0.f, wmax, npairs, g_x - lvlX, g_y - lvlY, g_shake);
  }
}
