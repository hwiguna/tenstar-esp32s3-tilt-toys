// Fast liquid simulation for TENSTAR TS-ESP32-S3 (1.14" ST7789 240x135 + QMI8658C IMU)
// (liquid variant of main.cpp: same engine, but particles that can't fall flow sideways along
//  the surface with a persistent direction, so the liquid levels out perpendicular to gravity)
//
//  * Core 1: cellular-automaton liquid sim (one droplet per cell), gravity from the IMU
//  * Core 0: renderer - converts the grid to RGB565 and streams it to the LCD with
//            ping-pong DMA buffers over raw ESP-IDF SPI at 80 MHz (no graphics library)
//
// BOOT button: short press = refill liquid, hold 1 s = calibrate tilt axes
//   (a white bar appears: hold the board so that bar is the LOWEST edge, press BOOT; repeat
//    for the second bar). Calibration is saved to flash.
// Serial (115200): r = refill, c = calibrate, p = print accel, b = benchmark

#include <Arduino.h>
#include <Wire.h>
#include <Preferences.h>
#include "driver/spi_master.h"
#include "driver/gpio.h"
#include "esp_heap_caps.h"
#include "esp_task_wdt.h"
#include "esp_system.h"

// survives a watchdog reboot: where the sim core was when it froze (printed at boot)
RTC_NOINIT_ATTR static uint32_t dbgStage, dbgStageMagic;
#define STAGE(n) (dbgStage = (n))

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

// ---------------- Simulation config ----------------
#define SW  240                  // screen size (landscape)
#define SH  135
#define SCALE 2                  // (liquid renderer assumes 2) grain size in screen pixels (SCALE x SCALE)
#define W   (SW / SCALE)         // simulation grid
#define H   (SH / SCALE)
#define XO  4                    // first data column (keeps 4-byte words aligned to data)
#define WS  (W + 8)              // padded stride: wall at XO-1 and XO+W, rows 0 and H+1 are walls
#define MIN_STEP_US 1000         // run sim steps at most 1000/s (variable timestep below that)
#define MAX_STEP_US 25000        // clamp dt if a step ever takes longer
#define ACCEL_PX_S2 (3000.0f / SCALE)  // acceleration at 1 g in cells/s^2 (falls the screen in ~0.3 s)
#define VUNIT 16                 // velocity stored in 1/16 px/s
#define VMAX (1800 / SCALE * VUNIT)  // terminal velocity 1800 screen px/s
#define DUAL_MIN_WORDS (H * OW / 8)  // use both cores when at least this many 32-cell words are awake
#define NMAX (24 / SCALE)        // max cells a grain travels in one step
#define FLOW_PX_S 2400.0f        // sideways flow speed of liquid along a surface (screen px/s at 1 g)
#define GMIN 0.03f               // tilt (g) below which the liquid stops moving
#define TILT_GAIN 4.0f           // in-plane gravity amplification: ~15 deg of tilt acts like full 1 g
#define LAT_TOL 0.12f            // sideways moves allowed unless they go this much "uphill" (cos)
#define DIRBIT 0x8000            // vel bit 15: current sideways flow direction of the droplet

static uint8_t grid[(H + 2) * WS] __attribute__((aligned(4)));  // 0 = empty, bit7 = parity, bits0-6 colour
static uint16_t vel[(H + 2) * WS];   // per-cell grain speed along gravity, 1/256 cell per step
static uint16_t pal[256];            // byte-swapped RGB565, indexed by raw cell byte

static volatile float g_x = 0, g_y = 1, g_shake = 0;   // gravity in screen space (g units)
static volatile uint32_t simUsMax = 0;
static volatile uint32_t simSteps = 0, simUsAccum = 0, frames = 0;
static volatile bool refillReq = false;

// IMU -> screen mapping (runtime adjustable, persisted)
static Preferences prefs;
static float ex[3] = {1, 0, 0}, ey[3] = {0, -1, 0};   // IMU-frame unit vectors of screen +x / +y
static volatile int calStage = 0;                     // 0 = off, 1 = bottom bar, 2 = right bar

// ---------------- RNG ----------------
static uint32_t rngState = 0x9E3779B9;
static inline uint32_t IRAM_ATTR xr() {
  uint32_t x = rngState;
  x ^= x << 13; x ^= x >> 17; x ^= x << 5;
  return rngState = x;
}

// ---------------- Palette / fill ----------------
static uint16_t rgb565s(uint8_t r, uint8_t g, uint8_t b) {
  uint16_t c = ((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3);
  return (c >> 8) | (c << 8);
}

static void buildPalette() {
  // 8 bands x 16 shades of water blues (the bands mix as the liquid sloshes, showing the flow)
  static const uint8_t base[8][3] = {
    {90, 200, 255}, {40, 150, 240}, {20, 110, 220}, {10, 80, 190},
    {30, 170, 210}, {20, 130, 200}, {10, 95, 175},  {5, 60, 150}};
  pal[0] = rgb565s(6, 8, 16);  // background
  for (int i = 1; i < 128; i++) {
    int band = ((i - 1) >> 4) & 7, shade = (i - 1) & 15;
    float k = 0.80f + shade * 0.015f;
    uint8_t r = min(255, (int)(base[band][0] * k));
    uint8_t g = min(255, (int)(base[band][1] * k));
    uint8_t b = min(255, (int)(base[band][2] * k));
    pal[i] = rgb565s(r, g, b);
  }
}

// Occupancy bitboard: 256 bits per row, data x -> bit x+8, walls/padding set.
// Lets us find the (few) grains that can actually move 32 at a time; settled sand costs ~nothing.
#define OW ((W + 8 + 31) / 32)    // 32-bit words per bitboard row
// rows -1..H+2 valid (extra solid guard row top/bottom), word index +1 (guard word each side)
static uint32_t occStore[H + 4][OW + 2];
static uint32_t (*const occ)[OW + 2] = occStore + 1;
static uint32_t mvd[H + 2][OW];      // grains that already moved this step
static uint32_t dataMask[OW];

static inline void occSet(int x, int y)   { occ[y][((x + 8) >> 5) + 1] |=  (1u << ((x + 8) & 31)); }
static inline void occClr(int x, int y)   { occ[y][((x + 8) >> 5) + 1] &= ~(1u << ((x + 8) & 31)); }
static inline void mvdSet(int x, int y)   { mvd[y][(x + 8) >> 5] |=  (1u << ((x + 8) & 31)); }

static void wakeAll();
static void fillSand() {
  wakeAll();
  memset(grid, 0, sizeof(grid));
  memset(vel, 0, sizeof(vel));
  for (int y = 0; y < H + 2; y++) { grid[y * WS + XO - 1] = 0xFF; grid[y * WS + XO + W] = 0xFF; }
  for (int x = 0; x < WS; x++) { grid[x] = 0xFF; grid[(H + 1) * WS + x] = 0xFF; }
  for (int w = 0; w < OW; w++) dataMask[w] = 0;
  for (int x = 0; x < W; x++) dataMask[(x + 8) >> 5] |= 1u << ((x + 8) & 31);
  for (int y = -1; y < H + 3; y++)
    for (int w = 0; w < OW + 2; w++)
      occ[y][w] = (y <= 0 || y >= H + 1 || w == 0 || w == OW + 1) ? 0xFFFFFFFF : ~dataMask[w - 1];
  // A block of liquid filling the top ~55% of the screen, depth-shaded bands
  for (int y = 0; y < H * 55 / 100; y++)
    for (int x = 0; x < W; x++) {
      int band = ((y * SCALE + (int)(4 * sinf(x * SCALE * 0.04f))) / 9) & 7;
      grid[(y + 1) * WS + x + XO] = 1 + band * 16 + (xr() & 15);
      vel[(y + 1) * WS + x + XO] = (xr() & 1) ? DIRBIT : 0;
      occSet(x, y + 1);
    }
}

// ---------------- Sand step ----------------
static const int8_t DX[8] = {1, 1, 0, -1, -1, -1, 0, 1};
static const int8_t DY[8] = {0, 1, 1, 1, 0, -1, -1, -1};
static int OFF[8];
static volatile uint32_t dbgActive, dbgMoved, dbgWords, dbgDual;
// per-row bitmask of 32-cell words that may contain a movable grain (settled sand is skipped).
// Each core writes its own "next" mask (no shared read-modify-write); they're OR-ed each step.
static uint8_t awk[H + 2], awkNextStore[2][H + 4];
static bool wasIdle = true;
static void wakeAll() { memset(awkNextStore[0], 0xFF, sizeof(awkNextStore[0])); }
// a grain left/arrived at (x,y): anything within 2 cells may now be able to move
static inline void wake5(uint8_t *an, int x, int y) {
  const uint32_t m = ((7u << ((x + 8) >> 5)) >> 1) & 0xFF;
  an[y - 2] |= m; an[y - 1] |= m; an[y] |= m; an[y + 1] |= m; an[y + 2] |= m;
}
static int lastDn = -1;

static inline uint32_t rnd(uint32_t &x) { x ^= x << 13; x ^= x >> 17; x ^= x << 5; return x; }

// occupancy of the neighbour at (x+dx) for every bit of word w in a row
// (row points at the padded row, w is the unpadded word index)
static inline uint32_t nbWord(const uint32_t *row, int w, int dx) {
  const uint32_t c = row[w + 1];
  switch (dx) {
    case 1:  return (c >> 1) | (row[w + 2] << 31);
    case -1: return (c << 1) | (row[w] >> 31);
    case 2:  return (c >> 2) | (row[w + 2] << 30);
    case -2: return (c << 2) | (row[w] >> 30);
    default: return c;
  }
}

// Everything a step needs, computed once and shared read-only by both cores
struct StepCtx {
  uint32_t gInc, dtK, pShake, pFrac, flow256;
  int sA, sB;
  bool latOK[2];                 // sideways direction k is level/downhill enough to flow along
  int dirs[3], offs[3], dxs[3], dys[3];
  int offP[2], offT[2], dxP[2], dyP[2], dxT[2], dyT[2];
  bool yDown, xFixed, xRevFixed;
};
static StepCtx ctx;
static uint32_t rngC[2] = {0x9E3779B9, 0x7F4A7C15};
static uint32_t cntAct[2], cntMov[2], cntWords[2];

// A unit of sim work: rows [y0,y1] x 32-cell words [w0,w1]. Grains may only land inside rows
// [y0,y1] this step (lets two cores own disjoint row bands); the band split moves every step so
// nothing is held back at a fixed line.
struct Job { int x0, x1, y0, y1; };

// Column-strip mode: grains move at most NMAX cells and look 2 cells further, so strips two words
// (64 cells) apart never touch the same memory word and can run on both cores at once.
static void IRAM_ATTR processStrip(int core, const Job &J) {
  const StepCtx &C = ctx;
  const int w0 = (J.x0 + 8) >> 5, w1 = (J.x1 + 8) >> 5;
  uint8_t *const lo = grid + J.y0 * WS, *const hi = grid + (J.y1 + 1) * WS;
  const uint32_t cLo = XO + J.x0, cSpan = J.x1 - J.x0;     // allowed landing columns
#define INWIN(q) ((q) >= lo && (q) < hi && (uint32_t)(((q) - grid) % WS - cLo) <= cSpan)
  uint8_t *an = awkNextStore[core] + 1;
  uint32_t rs = rngC[core];
  uint32_t nAct = 0, nMov = 0, nWords = 0;
  uint32_t stripMask = 0;
  for (int w = w0; w <= w1; w++) stripMask |= 1u << w;
  const int nw = w1 - w0 + 1;

  const int nRows = J.y1 - J.y0 + 1;
  for (int i = 0; i < nRows; i++) {
    const int y = C.yDown ? (J.y1 - i) : (J.y0 + i);
    const uint32_t aw = awk[y] & stripMask;
    if (!aw) continue;
    const bool xrev = C.xFixed ? C.xRevFixed : (rnd(rs) & 1);
    uint8_t *row = grid + y * WS + XO;
    for (int ww = 0; ww < nw; ww++) {
      const int w = xrev ? (w1 - ww) : (w0 + ww);
      if (!(aw & (1u << w))) continue;
      nWords++;
      const uint32_t grains = occ[y][w + 1] & dataMask[w];
      if (!grains) continue;
      uint32_t cand;
      if (C.pShake) cand = grains;
      else {
        const uint32_t b3 = nbWord(occ[y + C.dys[0]], w, C.dxs[0]) & nbWord(occ[y + C.dys[1]], w, C.dxs[1]) &
                            nbWord(occ[y + C.dys[2]], w, C.dxs[2]);
        // a droplet can move if any cell below is free, or a permitted sideways neighbour is free
        uint32_t lat = 0xFFFFFFFF;
        if (C.latOK[0]) lat &= nbWord(occ[y + C.dyP[0]], w, C.dxP[0]);
        if (C.latOK[1]) lat &= nbWord(occ[y + C.dyP[1]], w, C.dxP[1]);
        cand = grains & ~(b3 & lat);
      }
      if (cand) an[y] |= 1u << w;                    // something here can still move
      cand &= ~mvd[y][w];
      // wake bookkeeping batched per word: rows spanned by moves, and the word columns touched
      int wyMin = 1 << 20, wyMax = -1; uint32_t wMask = 0;
      while (cand) {
        int b;
        if (xrev) b = 31 - __builtin_clz(cand); else b = __builtin_ctz(cand);
        cand &= ~(1u << b);
        const int x = w * 32 + b - 8;
        uint8_t *p = row + x;
        const uint8_t c = *p;
        if (!c) continue;                                  // vacated earlier this step
        uint16_t *vp = vel + (p - grid);
        uint32_t r = rnd(rs);
        nAct++;

        uint8_t *cur = p;
        uint32_t v;
        int k = (*vp & DIRBIT) ? 1 : 0;                    // sideways flow direction
        if (C.pShake && (r & 0xFFFF) < C.pShake) {         // shaken: random kick
          const int d = (r >> 16) & 7;
          uint8_t *q = p + OFF[d];
          if (!*q && INWIN(q)) cur = q;
          v = 0; k = (r >> 19) & 1;
        } else {
          v = (*vp & ~DIRBIT) + C.gInc;
          if (v > VMAX) v = VMAX;
          const uint32_t d256 = (uint32_t)(((uint64_t)v * C.dtK) >> 16);   // distance this step, 1/256 cells
          int n = (d256 >> 8) + (((r >> 24) & 0xFF) < (d256 & 0xFF));
          if (n > NMAX) n = NMAX;
          int budget = NMAX;
          bool stop = false;
          // 1) fall: one cell per iteration, 16 random bits per iteration (2 per rnd call)
          uint32_t bits = r >> 16; int nb = 1;
          while (n-- > 0) {
            if (!nb) { bits = rnd(rs); nb = 2; }
            const uint32_t h = bits & 0xFFFF; bits >>= 16; nb--;
            const int sl = ((h & 0x7FFF) < C.pFrac) ? C.sB : C.sA;
            int off = C.offs[sl];
            if (cur[off]) {
              int s1, s2;
              if (sl == 1) { s1 = (h & 0x8000) ? 2 : 0; s2 = 2 - s1; } else { s1 = 1; s2 = 2 - sl; }
              if (!cur[C.offs[s1]]) off = C.offs[s1];
              else if (!cur[C.offs[s2]]) off = C.offs[s2];
              else break;                                  // resting on something: spread instead
              v -= v >> 4;
            }
            uint8_t *q = cur + off;
            if (!INWIN(q)) { stop = true; break; }         // other core's area this step
            cur = q; budget--;
          }
          // 2) spread: nothing below -> flow sideways along the surface (direction persists,
          //    reverses at obstacles), dripping down again wherever an opening appears
          if (!stop && cur[C.offs[0]] && cur[C.offs[1]] && cur[C.offs[2]]) {
            // splash: a droplet landing with speed carries that momentum sideways this step
            const int impact = (int)(((uint64_t)v * C.dtK) >> 24);
            v = 0;
            const uint32_t r2 = rnd(rs);
            int nf = (C.flow256 >> 8) + ((r2 & 0xFF) < (C.flow256 & 0xFF)) + impact;
            if (nf > budget) nf = budget;
            while (nf-- > 0) {
              int off;
              if (!cur[C.offs[1]]) off = C.offs[1];
              else if (!cur[C.offs[2 * k]]) off = C.offs[2 * k];          // drip, same side first
              else if (!cur[C.offs[2 - 2 * k]]) off = C.offs[2 - 2 * k];
              else if (C.latOK[k] && !cur[C.offP[k]]) off = C.offP[k];
              else if (C.latOK[k ^ 1] && !cur[C.offP[k ^ 1]]) { k ^= 1; off = C.offP[k]; }
              else { if (!C.latOK[k]) k ^= 1; break; }       // boxed in
              uint8_t *q = cur + off;
              if (!INWIN(q)) break;
              cur = q;
            }
          }
        }
        if (cur != p) {
          const int idx = cur - grid;
          const int cy = idx / WS, cx = idx - cy * WS - XO;
          *cur = c; *p = 0; vel[idx] = v | (k ? DIRBIT : 0);
          occClr(x, y); occSet(cx, cy); mvdSet(cx, cy);
          wMask |= 1u << ((cx + 8) >> 5);
          if (cy < wyMin) wyMin = cy;
          if (cy > wyMax) wyMax = cy;
          nMov++;
        } else *vp = v | (k ? DIRBIT : 0);
      }
      if (wyMax >= 0) {
        // a grain left/arrived: anything within 2 cells (rows +-2, neighbouring words) may move now
        wMask |= 1u << w;
        const uint8_t m = (uint8_t)(wMask | (wMask << 1) | (wMask >> 1));
        int ya = min(wyMin, y) - 2, yb = max(wyMax, y) + 2;
        if (ya < -1) ya = -1;
        if (yb > H + 2) yb = H + 2;
        for (int yy = ya; yy <= yb; yy++) an[yy] |= m;
      }
    }
  }
  rngC[core] = rs;
  cntAct[core] += nAct; cntMov[core] += nMov; cntWords[core] += nWords;
}

// ---- second-core worker ----
static TaskHandle_t workerHandle;
static Job workJobs[2];
static volatile int workN = 0;
static volatile bool workDone = true;
static void IRAM_ATTR workerTask(void *) {
  for (;;) {
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    __sync_synchronize();
    for (int i = 0; i < workN; i++) processStrip(0, workJobs[i]);
    __sync_synchronize();
    workDone = true;
  }
}

// run jobs A here (core 1) and jobs B on core 0 at the same time (or all here if !dual)
static void IRAM_ATTR runPhase(bool dual, const Job *A, int nA, const Job *B, int nB) {
  if (dual && nA && nB) {
    for (int i = 0; i < nB; i++) workJobs[i] = B[i];
    workN = nB; workDone = false;
    __sync_synchronize();
    xTaskNotifyGive(workerHandle);
    for (int i = 0; i < nA; i++) processStrip(1, A[i]);
    STAGE(3);
    while (!workDone) { }
    STAGE(4);
    __sync_synchronize();
    dbgDual++;
  } else {
    for (int i = 0; i < nA; i++) processStrip(1, A[i]);
    for (int i = 0; i < nB; i++) processStrip(1, B[i]);
  }
}

static uint32_t stepRng = 12345;

static void IRAM_ATTR simStep(uint32_t dtUs) {
  const float gx = g_x, gy = g_y, shake = g_shake;
  const float mag = sqrtf(gx * gx + gy * gy);
  StepCtx &C = ctx;

  // variable timestep: velocity gain this step (1/16 px/s) and px/s -> cells/step scale (16.16)
  // amplify the tilt so small wrist movements slosh the liquid (direction is unchanged)
  const float magE = min(1.2f, mag * TILT_GAIN);
  const float a = mag < GMIN ? 0.f : magE * ACCEL_PX_S2 * VUNIT * (dtUs * 1e-6f);
  C.gInc = (uint32_t)(a + 0.5f);
  C.dtK = (uint32_t)(dtUs * (65536.0f * 256.0f / (VUNIT * 1e6f)));   // v*dtK>>16 = 1/256 cells
  C.pShake = shake < 0.25f ? 0 : (uint32_t)(min(0.5f, (shake - 0.25f) * 0.8f) * 65535.0f);
  if (!C.gInc && !C.pShake) { wasIdle = true; return; }
  if (wasIdle || C.pShake) { wasIdle = false; wakeAll(); }

  // gravity angle: primary direction blends between octants o0/o1; grains may only ever move
  // within +-45 deg of the nearest octant dn (so they never creep uphill)
  float ang = atan2f(gy, gx);
  if (ang < 0) ang += 2.0f * PI;
  const float oct = ang * (4.0f / PI);
  int o0 = (int)oct;
  C.pFrac = (uint32_t)(min(1.f, max(0.f, oct - o0)) * 32767.0f);
  o0 &= 7;
  const int o1 = (o0 + 1) & 7;
  int dn = lastDn;
  {
    float rel = oct - (dn < 0 ? 0 : dn);
    while (rel < -4) rel += 8;
    while (rel > 4) rel -= 8;
    if (dn < 0 || fabsf(rel) > 0.6f) dn = ((int)(oct + 0.5f)) & 7;   // hysteresis
  }
  if (dn != lastDn) wakeAll();
  lastDn = dn;
  C.dirs[0] = (dn + 7) & 7; C.dirs[1] = dn; C.dirs[2] = (dn + 1) & 7;
  for (int k = 0; k < 3; k++) { C.offs[k] = OFF[C.dirs[k]]; C.dxs[k] = DX[C.dirs[k]]; C.dys[k] = DY[C.dirs[k]]; }
  auto slot = [&](int d) { int r = (d - dn) & 7; return r == 7 ? 0 : (r == 1 ? 2 : 1); };
  C.sA = slot(o0); C.sB = slot(o1);

  // sideways flow directions (perpendicular to the gravity octant). A direction is only usable if
  // it isn't noticeably uphill relative to the true gravity vector - that's what lets the surface
  // settle tilted at any angle instead of snapping to the 45-degree lattice directions.
  for (int k = 0; k < 2; k++) {
    const int sg = k ? 1 : -1;
    const int pd = (dn + 2 * sg) & 7, qd = (dn + sg) & 7;
    C.offP[k] = OFF[pd]; C.offT[k] = OFF[pd] + OFF[qd];
    C.dxP[k] = DX[pd]; C.dyP[k] = DY[pd]; C.dxT[k] = DX[pd] + DX[qd]; C.dyT[k] = DY[pd] + DY[qd];
    const float len = (DX[pd] && DY[pd]) ? 1.41421356f : 1.0f;
    C.latOK[k] = (DX[pd] * gx + DY[pd] * gy) / (len * mag) >= -LAT_TOL;
  }
  C.flow256 = (uint32_t)(sqrtf(min(magE, 1.0f)) * (FLOW_PX_S / SCALE) * 256.0f * (dtUs * 1e-6f));
  C.yDown = gy >= 0;
  C.xFixed = fabsf(gx) > 0.25f * mag;
  C.xRevFixed = gx > 0;

  memset(mvd, 0, sizeof(mvd));
  uint32_t awkOr = 0, awkCount = 0;
  for (int y = 0; y < H + 2; y++) {
    awk[y] = awkNextStore[0][y + 1] | awkNextStore[1][y + 1];
    awkOr |= awk[y]; awkCount += __builtin_popcount(awk[y]);
  }
  const bool dual = awkCount >= DUAL_MIN_WORDS;   // waking the other core costs more than tiny steps
  memset(awkNextStore, 0, sizeof(awkNextStore));
  cntAct[0] = cntAct[1] = cntMov[0] = cntMov[1] = cntWords[0] = cntWords[1] = 0;

  (void)awkOr;
  const uint32_t sr = rnd(stepRng);
  if (fabsf(gx) > fabsf(gy)) {
    // Mostly sideways gravity: grains flow along rows, so each core owns a band of whole rows
    // (row order downstream-first is preserved). The split row is random every step.
    const int split = H / 3 + (int)(sr % (H / 3 + 1));
    const Job A[1] = {{0, W - 1, 1, split}}, B[1] = {{0, W - 1, split + 1, H}};
    runPhase(dual, A, 1, B, 1);
  } else {
    // Mostly vertical gravity: each core owns a band of whole columns, split on a bitboard word
    // boundary (so the cores never share a memory word); the split position changes every step.
    const int k = 1 + (int)(sr % (OW - 1));
    const int split = 32 * k - 8;                                  // first column of core 0's band
    const Job A[1] = {{0, split - 1, 1, H}}, B[1] = {{split, W - 1, 1, H}};
    runPhase(dual, A, 1, B, 1);
  }

  dbgActive = cntAct[0] + cntAct[1]; dbgMoved = cntMov[0] + cntMov[1]; dbgWords = cntWords[0] + cntWords[1];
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

// ---- liquid rendering ----
// Droplets are never drawn individually: the renderer turns occupancy into a smoothed density
// field (3x3 [1 2 1] blur + a little temporal smoothing), upsamples it bilinearly to screen
// pixels and thresholds it, so the liquid shows as one continuous body with a soft, anti-aliased
// surface and a bright highlight band along its edge. Lone droplets (spray) still show as dots.
#define LQ_T    80               // density threshold of the surface (0..255)
#define LQ_AA   18               // anti-alias ramp below the threshold
#define LQ_DROP (LQ_T + 30)      // minimum level drawn for an occupied cell (keeps spray visible)
static uint8_t fld[H + 2][W + 2];    // smoothed density, 1-cell replicated border
static uint8_t hb[H][W];             // horizontal blur pass
static uint16_t lqLut[256];          // density -> byte-swapped RGB565

static void buildLiquidLut() {
  auto mix = [](const uint8_t *a, const uint8_t *b, float t, uint8_t *o) {
    for (int i = 0; i < 3; i++) o[i] = (uint8_t)(a[i] + (b[i] - a[i]) * t);
  };
  static const uint8_t bg[3] = {6, 8, 16}, rim[3] = {170, 235, 255}, mid[3] = {30, 140, 235},
                       deep[3] = {8, 55, 165};
  for (int v = 0; v < 256; v++) {
    uint8_t c[3];
    if (v < LQ_T - LQ_AA) memcpy(c, bg, 3);
    else if (v < LQ_T) mix(bg, rim, (v - (LQ_T - LQ_AA)) / (float)LQ_AA, c);
    else if (v < LQ_T + 70) mix(rim, mid, (v - LQ_T) / 70.0f, c);
    else mix(mid, deep, min(1.0f, (v - LQ_T - 70) / (float)(235 - LQ_T - 70)), c);
    lqLut[v] = rgb565s(c[0], c[1], c[2]);
  }
}

static void IRAM_ATTR buildField() {
  for (int y = 0; y < H; y++) {
    const uint8_t *src = grid + (y + 1) * WS + XO;
    int p = src[0] != 0, c = p;
    for (int x = 0; x < W; x++) {
      const int n = (x + 1 < W) ? (src[x + 1] != 0) : c;
      hb[y][x] = p + 2 * c + n;
      p = c; c = n;
    }
  }
  for (int y = 0; y < H; y++) {
    const uint8_t *u = hb[y > 0 ? y - 1 : 0], *m = hb[y], *d = hb[y < H - 1 ? y + 1 : H - 1];
    uint8_t *f = &fld[y + 1][1];
    for (int x = 0; x < W; x++) {
      int v = (u[x] + 2 * m[x] + d[x]) * 16;               // 0..256
      if (v > 255) v = 255;
      f[x] = (uint8_t)((f[x] + v + 1) >> 1);              // temporal smoothing (kills flicker)
    }
    f[-1] = f[0]; f[W] = f[W - 1];
  }
  memcpy(fld[0], fld[1], W + 2);
  memcpy(fld[H + 1], fld[H], W + 2);
}

static void IRAM_ATTR renderFrame() {
  buildField();
  lcdCmd(0x2C);                                     // RAMWR - restarts at window origin
  gpio_set_level((gpio_num_t)PIN_DC, 1);
  spi_transaction_t *done;
  static uint8_t L[W + 2];
  const uint16_t bgc = lqLut[0];
  for (int ch = 0; ch < NCHUNK; ch++) {
    int b = ch & 1;
    if (ch >= 2) spi_device_get_trans_result(lcd, &done, portMAX_DELAY);
    uint16_t *dst = dmaBuf[b];
    for (int ly = 0; ly < LINES_PER_CHUNK; ly++) {
      const int py = ch * LINES_PER_CHUNK + ly;
      const int cy = py >> 1;                       // grid row for this screen line (SCALE 2)
      if (cy >= H) { for (int x = 0; x < SW; x++) *dst++ = bgc; continue; }
      // vertical interpolation (3:1 toward the nearer neighbouring row)
      const uint8_t *A = fld[cy + 1], *B = fld[(py & 1) ? cy + 2 : cy];
      for (int x = 0; x < W + 2; x++) L[x] = (uint8_t)((3 * A[x] + B[x]) >> 2);
      const uint8_t *src = grid + (cy + 1) * WS + XO;
      for (int x = 0; x < W; x++) {
        int v0 = (3 * L[x + 1] + L[x]) >> 2, v1 = (3 * L[x + 1] + L[x + 2]) >> 2;
        if (src[x]) { if (v0 < LQ_DROP) v0 = LQ_DROP; if (v1 < LQ_DROP) v1 = LQ_DROP; }
        dst[0] = lqLut[v0]; dst[1] = lqLut[v1];
        dst += 2;
      }
      for (int x = W * 2; x < SW; x++) *dst++ = bgc;
    }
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
  for (;;) { renderFrame(); frames++; }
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

static volatile int flipG = 0;   // debug: 'g' over serial rotates gravity 0/90/180/270 deg (pour test)
static void updateGravity() {
  float ax, ay, az;
  if (!imuAddr || !imuRead(ax, ay, az)) return;
  rax = ax; ray = ay; raz = az;
  const float k = 0.25f;
  fax += (ax - fax) * k; fay += (ay - fay) * k; faz += (az - faz) * k;
  // accelerometer reads the reaction to gravity (points up), so gravity = -a
  g_x = -(fax * ex[0] + fay * ex[1] + faz * ex[2]);
  g_y = -(fax * ey[0] + fay * ey[1] + faz * ey[2]);
  for (int r = 0; r < flipG; r++) { float t = g_x; g_x = -g_y; g_y = t; }
  float dx = ax - fax, dy = ay - fay, dz = az - faz;
  float s = sqrtf(dx * dx + dy * dy + dz * dz);
  g_shake = g_shake * 0.85f + s * 0.15f * 4.0f;
}

// IMU polled on core 0 (~500 Hz) so I2C transfers never stall the simulation core
static volatile bool imuPause = false;
static void imuTask(void *) {
  for (;;) { if (!imuPause) updateGravity(); vTaskDelay(2); }
}

// ---------------- Tilt calibration ----------------
static void startCal() { calStage = 1; Serial.println("calibrate: make the white bar the LOWEST edge, press BOOT"); }

static void calConfirm() {
  // average a few readings; the measured vector points opposite to the edge facing down
  float s[3] = {0, 0, 0};
  imuPause = true; delay(10);
  for (int i = 0; i < 32; i++) { float a, b, c; if (imuRead(a, b, c)) { s[0] += a; s[1] += b; s[2] += c; } delay(3); }
  imuPause = false;
  float n = sqrtf(s[0] * s[0] + s[1] * s[1] + s[2] * s[2]);
  if (n < 1e-3f) return;
  float *e = (calStage == 1) ? ey : ex;
  for (int i = 0; i < 3; i++) e[i] = -s[i] / n;      // screen axis pointing down = -a
  if (calStage == 1) { calStage = 2; Serial.println("calibrate: now make the RIGHT bar the lowest edge, press BOOT"); return; }
  // orthogonalise ex against ey
  float d = ex[0] * ey[0] + ex[1] * ey[1] + ex[2] * ey[2];
  for (int i = 0; i < 3; i++) ex[i] -= d * ey[i];
  n = sqrtf(ex[0] * ex[0] + ex[1] * ex[1] + ex[2] * ex[2]);
  for (int i = 0; i < 3; i++) ex[i] /= n;
  prefs.putBytes("ex", ex, sizeof(ex)); prefs.putBytes("ey", ey, sizeof(ey));
  Serial.printf("calibrated: ex=(%.2f,%.2f,%.2f) ey=(%.2f,%.2f,%.2f)\n", ex[0], ex[1], ex[2], ey[0], ey[1], ey[2]);
  calStage = 0;
  wakeAll();
}

// ---------------- Setup / loop ----------------
void setup() {
  Serial.begin(115200);
  Serial.setTxTimeoutMs(5);   // short timeout: never stall long if nobody is reading the USB serial port
  Serial.printf("boot: reset reason %d, last stage %u\n", (int)esp_reset_reason(), dbgStageMagic == 0x5A17 ? dbgStage : 0);
  // power-cycle the TFT + I2C sensors so a reset mid-I2C-transfer can never leave the IMU hung
  pinMode(PIN_PWR, OUTPUT); digitalWrite(PIN_PWR, 0); delay(30); digitalWrite(PIN_PWR, 1);
  neopixelWrite(PIN_PIXEL, 0, 0, 0);
  pinMode(PIN_BOOT, INPUT_PULLUP);
  delay(50);

  prefs.begin("sand", false);
  if (prefs.getBytesLength("ex") == sizeof(ex)) { prefs.getBytes("ex", ex, sizeof(ex)); prefs.getBytes("ey", ey, sizeof(ey)); }

  for (int d = 0; d < 8; d++) OFF[d] = DY[d] * WS + DX[d];
  buildPalette();
  buildLiquidLut();
  fillSand();
  lcdInit();

  Wire.begin(PIN_SDA, PIN_SCL, 400000);
  bool ok = imuInit();
  Serial.printf("QMI8658 %s (addr 0x%02X)\n", ok ? "OK" : "NOT FOUND", imuAddr);
  Serial.printf("reset reason %d, last stage %u\n", (int)esp_reset_reason(), dbgStageMagic == 0x5A17 ? dbgStage : 0);
  dbgStageMagic = 0x5A17; dbgStage = 0;
  // if the sim core ever hangs, reboot after 3 s instead of staying frozen
  esp_task_wdt_init(3, true);
  esp_task_wdt_add(NULL);

  disableCore0WDT();
  // core 0: IMU (highest, short I2C bursts), sim worker and renderer share priority so neither starves
  xTaskCreatePinnedToCore(renderTask, "render", 4096, nullptr, 4, &renderHandle, 0);
  xTaskCreatePinnedToCore(workerTask, "simWorker", 4096, nullptr, 4, &workerHandle, 0);
  xTaskCreatePinnedToCore(imuTask, "imu", 4096, nullptr, 6, nullptr, 0);
}

void loop() {
  esp_task_wdt_reset();
  STAGE(1);
  static uint32_t lastStep = micros(), lastReport = millis(), lastBoot = 0;
  uint32_t now = micros();


  if (calStage) lastStep = now;                   // sim paused while calibrating
  else if (now - lastStep >= MIN_STEP_US) {
    uint32_t dt = now - lastStep;
    if (dt > MAX_STEP_US) dt = MAX_STEP_US;
    lastStep = now;
    uint32_t t0 = micros();
    STAGE(2);
    simStep(dt);
    STAGE(1);
    uint32_t el = micros() - t0;
    simUsAccum += el;
    if (el > simUsMax) simUsMax = el;
    simSteps++;
  }

  if (refillReq) { refillReq = false; fillSand(); }
  // BOOT button: short press = refill / confirm calibration step, long press = start calibration
  static uint32_t pressT = 0; static bool pressed = false, longDone = false;
  bool down = !digitalRead(PIN_BOOT);
  if (down && !pressed) { pressed = true; pressT = millis(); longDone = false; }
  if (down && pressed && !longDone && !calStage && millis() - pressT > 1000) { longDone = true; startCal(); }
  if (!down && pressed) {
    pressed = false;
    if (!longDone && millis() - pressT > 30) { if (calStage) calConfirm(); else fillSand(); }
  }

  while (Serial.available()) {
    char c = Serial.read();
    bool save = true;
    switch (c) {
      case 'c': startCal(); save = false; break;
      case 'g': flipG = (flipG + 1) & 3; save = false; break;
      case 'k': { save = false; uint32_t n = 0; for (int y = 1; y <= H; y++) for (int x = 0; x < W; x++) n += grid[y * WS + XO + x] != 0; Serial.printf("grains %u\n", n); break; }
      case 'r': fillSand(); save = false; break;
      case 'b': {
        save = false;
        Serial.printf("cpu %u MHz\n", getCpuFrequencyMhz());
        uint32_t t0 = micros(); for (int i = 0; i < 20; i++) simStep(1000); uint32_t t1 = micros();
        vTaskSuspend(renderHandle); delay(20);
        uint32_t t2 = micros(); for (int i = 0; i < 20; i++) simStep(1000); uint32_t t3 = micros();
        vTaskResume(renderHandle);
        { uint32_t ta = micros(); uint32_t sum = 0; for (int k = 0; k < 10; k++) for (int i = 0; i < (int)sizeof(grid); i++) sum += grid[i];
          uint32_t tb = micros(); Serial.printf("10x grid byte scan %u us (sum %u)\n", tb - ta, sum); }
        volatile uint32_t acc = 0; uint32_t t4 = micros(); for (int i = 0; i < 1000000; i++) acc += i; uint32_t t5 = micros();
        Serial.printf("step w/ render %u us, w/o render %u us, 1M loop %u us\n",(t1 - t0) / 20, (t3 - t2) / 20, t5 - t4);
        break; }
      case 'p': save = false; Serial.printf("raw accel x=%.2f y=%.2f z=%.2f  -> screen g=(%.2f, %.2f)\n", rax, ray, raz, g_x, g_y); break;
      default: save = false;
    }
    (void)save;
  }

  if (millis() - lastReport >= 1000) {
    lastReport = millis();
    uint32_t st = simSteps, us = simUsAccum, fr = frames, wmax = simUsMax, dual = dbgDual;
    simSteps = 0; simUsAccum = 0; frames = 0; dbgDual = 0; simUsMax = 0;
    STAGE(5);
    if (Serial.availableForWrite() >= 200)     // never queue output nobody is reading
    Serial.printf("LCD %u fps | sim %u steps/s, %.0f us/step (worst %u us) | active %u moved %u | words %u dual %u | g=(%.2f,%.2f) shake=%.2f\n",
                  fr, st, st ? (float)us / st : 0.f, wmax, dbgActive, dbgMoved, dbgWords, dual, g_x, g_y, g_shake);
  }
}
