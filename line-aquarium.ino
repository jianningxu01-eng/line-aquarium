#include <SPI.h>
#include <esp_heap_caps.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ST7789.h>

// ST7789 240x320 wired as:
//   MOSI 11, SCLK 12, CS 10, DC 9, RST 8, BL 13, VCC 3V3, GND GND
#define TFT_MOSI 11
#define TFT_SCLK 12
#define TFT_CS   10
#define TFT_DC   9
#define TFT_RST  8
#define TFT_BL   13

#define TFT_W 240
#define TFT_H 320
#define SCR_W 320
#define SCR_H 240
#define FEED_BUTTON 0
#define SAND_Y (SCR_H - 8)

static Adafruit_ST7789 tft = Adafruit_ST7789(TFT_CS, TFT_DC, TFT_RST);
static GFXcanvas16* canvas = nullptr;

static inline uint16_t C(uint8_t r, uint8_t g, uint8_t b) {
  return (uint16_t)(((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3));
}
static inline uint16_t shade(uint16_t c, float k) {
  int r = (int)(((c >> 11) & 0x1F) * k), g = (int)(((c >> 5) & 0x3F) * k), b = (int)((c & 0x1F) * k);
  return (uint16_t)((r << 11) | (g << 5) | b);
}
static const uint16_t BLACK     = 0x0000;
static const uint16_t PLANT_A   = C(62, 165, 128);
static const uint16_t PLANT_B   = C(42, 120, 96);
static const uint16_t PLANT_C   = C(30, 88, 76);
static const uint16_t SAND_TOP  = C(74, 66, 52);
static const uint16_t SAND_MID  = C(52, 47, 38);
static const uint16_t SAND_LOW  = C(32, 30, 26);
static const uint16_t BUBBLE_C  = C(78, 112, 128);
static const uint16_t FOOD_C    = C(255, 205, 80);
static const uint16_t FOOD_HI   = C(255, 245, 200);

struct Rect {
  int16_t x, y, w, h;
};
static inline bool rectHit(const Rect& a, const Rect& b) {
  return a.x < b.x + b.w && b.x < a.x + a.w && a.y < b.y + b.h && b.y < a.y + a.h;
}
static inline Rect rectUnion(const Rect& a, const Rect& b) {
  int16_t x0 = a.x < b.x ? a.x : b.x, y0 = a.y < b.y ? a.y : b.y;
  int16_t x1 = a.x + a.w > b.x + b.w ? a.x + a.w : b.x + b.w;
  int16_t y1 = a.y + a.h > b.y + b.h ? a.y + a.h : b.y + b.h;
  return { x0, y0, (int16_t)(x1 - x0), (int16_t)(y1 - y0) };
}
static inline void rectClamp(Rect& r) {
  int16_t x2 = r.x + r.w, y2 = r.y + r.h;
  r.x = r.x < 0 ? 0 : r.x;
  r.y = r.y < 0 ? 0 : r.y;
  x2 = x2 > SCR_W ? SCR_W : x2;
  y2 = y2 > SCR_H ? SCR_H : y2;
  r.w = (int16_t)(x2 - r.x);
  r.h = (int16_t)(y2 - r.y);
}

static inline float clampf(float v, float a, float b) {
  return v < a ? a : (v > b ? b : v);
}
static inline float rndf(float a, float b) {
  return a + (float)esp_random() / 4294967296.0f * (b - a);
}
static inline float wrapAng(float a) {
  while (a > (float)M_PI) a -= 2.0f * (float)M_PI;
  while (a <= -(float)M_PI) a += 2.0f * (float)M_PI;
  return a;
}

// Fast sin/cos: 1024-entry table with linear interpolation. The tail fan
// evaluates a few thousand sines per frame, and the libm calls dominated
// the frame budget once the fan went to 20x20.
static float gSinTab[1025];
static void fastTrigInit() {
  for (int i = 0; i <= 1024; i++)
    gSinTab[i] = sinf(2.0f * (float)M_PI * (float)i / 1024.0f);
}
static inline float fsin(float x) {
  float s = x * (1024.0f / (2.0f * (float)M_PI));
  int i = (int)s;
  float f = s - (float)i;
  i &= 1023;
  return gSinTab[i] + (gSinTab[i + 1] - gSinTab[i]) * f;
}
static inline float fcos(float x) {
  return fsin(x + 1.5707963f);
}

// ---------------------------------------------------------------- food
static const int MAX_FOOD = 16;
struct Food {
  float x, y;
  float vy;
  float drift;
  float ph;
  float delay;   // seconds before the flake appears
  float rest;    // seconds sitting on the sand
  int8_t r;
  bool  alive;
  Rect  prev;
};
static Food food[MAX_FOOD];

// ---------------------------------------------------------------- fish
static const int N_FISH = 3;
static const int TAIL_N = 20;      // radial cross-sections from root to tip
struct Fish {
  float x, y;
  float pitch;       // -~0.6 (up) .. +0.6 (down)
  float speed;
  float cruise;      // px/s
  float chase;       // px/s
  float len;         // body length px
  float phase;       // tail wag phase
  float freq;        // tail wag Hz
  float tx, ty;      // wander target
  float retarget;    // countdown
  float notice;      // countdown before reacting to new food
  float pause;       // nibble time after eating
  float yaw;         // body heading, rad: 0 = right, +pi/2 = toward viewer, +/-pi = left
  float yawTarget;   // unwrapped target yaw (continuous through turns)
  float yawV;        // body turn angular velocity
  float tailLag;     // tail yaw lagging behind the body (spring), rad
  float tailLagV;
  float tailRing[TAIL_N + 1];   // radial follow chain: root -> tip (soft lag)
  float tailBank;    // tail roll about the body axis during a turn, rad
  float tailBankV;
  int   turnPref;    // which way round it swings when reversing (+1/-1)
  int   dir;         // +1 right, -1 left (movement intent)
  uint16_t color;
  Rect  prev;
};
static Fish fish[N_FISH];

static const float ACC_PX_S2 = 70.0f;    // speeding up
static const float BRK_PX_S2 = 170.0f;   // slowing down

// ---------------------------------------------------------------- plants
static const int N_PLANTS = 5;
// 3-D pose of a fish: heading yaw (about world vertical) and pitch
struct FishPose {
  float cy, sy;      // cos/sin(yaw): rotates body x into the depth axis
  float cp, sp;      // cos/sin(pitch): tips nose up/down in the body plane
};
static const float CAM_D = 320.0f;   // camera distance, px (mild perspective)

struct Plant {
  float x;
  float h;
  float amp;
  float phase;
  float freq;
  int   blades;
};
static Plant plants[N_PLANTS];

static const int N_PEBBLES = 26;
static struct { int16_t x, y; uint16_t c; } pebbles[N_PEBBLES];

// ---------------------------------------------------------------- bubbles
static const int N_BUBBLES = 6;
struct Bubble {
  float x, y, r, vy, ph;
  Rect prev;
};
static Bubble bubbles[N_BUBBLES];

// ---------------------------------------------------------------- jellyfish
static const int N_JELLY = 2;
struct Jelly {
  float x, y;        // bell centre (base of the dome)
  float r;           // bell radius
  float pulse;       // bell pulse phase
  float pFreq;       // pulse frequency Hz
  float tx, ty;      // slow wander / food target
  float retarget;
  float vx, vy;
  float phase;       // tentacle wave phase
  float angle;       // bell orientation, rad: 0 = head up, any direction allowed
  float angleTarget; // where the slow rotation is heading
  float tryCool;     // cooldown for the "couldn't eat" log
  uint16_t color;
  Rect prev;
};
static Jelly jelly[N_JELLY];

static float gTime = 0.0f;

// The Arduino builder inserts prototypes after the "canvas" line, above these
// type definitions, so every function that uses them is declared here.
static inline uint16_t C(uint8_t r, uint8_t g, uint8_t b);
static inline bool rectHit(const Rect& a, const Rect& b);
static inline Rect rectUnion(const Rect& a, const Rect& b);
static inline void rectClamp(Rect& r);
static inline float clampf(float v, float a, float b);
static inline float rndf(float a, float b);
static inline float wrapAng(float a);
static inline FishPose makePose(const Fish& f);
static inline void projPt(const Fish& f, const FishPose& m, float lx, float ly, float lz,
                          int16_t* ox, int16_t* oy, float* dep);
static inline void fishPt(const Fish& f, const FishPose& m, float lx, float ly, int16_t* ox, int16_t* oy);
static void startTurn(Fish& f, int newDir);
static void spawnFood(float cx);
static void pickWanderTarget(int self, float& ox, float& oy);
static void initScene();
static void drawPlants(const Rect* clip);
static void drawSand(const Rect& r);
static inline float plantHalfW(const Plant& p);
static bool clipSeg(float& x0, float& y0, float& x1, float& y1, const Rect& r);
static void xform(const Fish& f, float lx, float ly, int16_t* ox, int16_t* oy);
static Rect fishRect(const Fish& f);
static inline void fastLine(int16_t x0, int16_t y0, int16_t x1, int16_t y1, uint16_t c);
static void fillQuadFast(const int16_t* qx, const int16_t* qy, uint16_t col);
static void drawFish(const Fish& f);
static void drawFood(const Rect* clip);
static void drawBubbles(const Rect* clip);
static void composeFull();
static void drawObjects(const Rect* clip);
static void renderFrame();
static Rect foodRect(const Food& fd);
static Rect bubbleRect(const Bubble& b);
static void markDirty(Rect r);
static void markMoved(Rect& prev, const Rect& cur);
static void pushRect(const Rect& r);
static void restoreRect(const Rect& r);
static void rememberRects();
static void sendShot();
static void updateFood(float dt);
static int  nearestFood(const Fish& f, float sight);
static void updateFish(float dt);
static void updateJelly(float dt);
static void updateBubbles(float dt);
static void pollButton();
static void pollConsole();
static void drawJelly(const Jelly& j);
static Rect jellyRect(const Jelly& j);

// ---------------------------------------------------------------- feeding
static void spawnFood(float cx) {
  int n = 5 + (int)(esp_random() % 3);
  int spawned = 0;
  for (int k = 0; k < MAX_FOOD && spawned < n; k++) {
    Food& fd = food[k];
    if (fd.alive) continue;
    float spread = (esp_random() % 100) < 15 ? rndf(35, 70) : rndf(4, 30);
    fd.x = clampf(cx + ((esp_random() & 1) ? spread : -spread), 14, SCR_W - 14);
    fd.y = rndf(6, 26);
    fd.delay = rndf(0, 1.4);
    fd.vy = rndf(9, 22);
    fd.drift = rndf(-7, 7);
    fd.ph = rndf(0, 6.28f);
    fd.r = (esp_random() % 3 == 0) ? 2 : 1;
    fd.rest = 0;
    fd.alive = true;
    fd.prev = { 0, 0, 0, 0 };
    spawned++;
  }
  for (int i = 0; i < N_FISH; i++) {
    if (nearestFood(fish[i], 160.0f) < 0) fish[i].notice = rndf(0.05f, 0.7f);
  }
  Serial.printf("fed at %.0f (%d flakes)\n", cx, spawned);
}

static void initScene() {
  for (int i = 0; i < MAX_FOOD; i++) {
    food[i].alive = false;
    food[i].prev = { 0, 0, 0, 0 };
  }

  static const uint16_t FCOL[3] = { C(236, 92, 82), C(96, 146, 240), C(236, 226, 255) };
  // spread the three fish across the tank at boot so they do not open on
  // top of one another
  static const float BOOT_X[3] = { 70.0f, 160.0f, 250.0f };
  static const float BOOT_Y[3] = { 70.0f, 140.0f, 80.0f };
  for (int i = 0; i < N_FISH; i++) {
    Fish& f = fish[i];
    f.len    = rndf(15, 19);
    f.x      = BOOT_X[i % 3] + rndf(-18, 18);
    f.y      = BOOT_Y[i % 3] + rndf(-14, 14);
    f.dir    = (i & 1) ? 1 : -1;
    f.yaw    = (f.dir > 0) ? 0.0f : (float)M_PI;
    f.yawTarget = f.yaw;
    f.yawV   = 0;
    f.tailLag = 0;
    f.tailLagV = 0;
    for (int j = 0; j <= TAIL_N; j++) f.tailRing[j] = 0;
    f.tailBank = 0;
    f.tailBankV = 0;
    f.turnPref = (esp_random() & 1) ? 1 : -1;
    f.pitch  = 0;
    f.cruise = rndf(4.0f, 6.0f) * (18.0f / f.len);
    f.chase  = f.cruise * 1.5f + 10.0f;
    f.speed  = f.cruise;
    f.phase  = rndf(0, 6.28f);
    f.freq   = rndf(0.42f, 0.62f);
    f.tx     = rndf(50, SCR_W - 50);
    f.ty     = rndf(36, 188);
    f.retarget = rndf(1, 5);
    f.notice = 0;
    f.pause  = 0;
    f.color  = FCOL[i % 4];
    f.prev   = { 0, 0, 0, 0 };
  }
  // now that every fish has a position, give each a well-separated target
  for (int i = 0; i < N_FISH; i++) pickWanderTarget(i, fish[i].tx, fish[i].ty);

  for (int i = 0; i < N_PLANTS; i++) {
    Plant& p = plants[i];
    p.x     = (float)(i + 1) * SCR_W / (N_PLANTS + 0.5f) + rndf(-12, 12);
    p.h     = rndf(38, 96);
    p.amp   = rndf(5, 12);
    p.phase = rndf(0, 6.28f);
    p.freq  = rndf(0.7f, 1.3f);
    p.blades = 3;
  }

  static const uint16_t PCOL[3] = { C(96, 88, 70), C(60, 72, 68), C(84, 76, 62) };
  for (int i = 0; i < N_PEBBLES; i++) {
    pebbles[i].x = (int16_t)rndf(6, SCR_W - 6);
    pebbles[i].y = (int16_t)rndf(SAND_Y + 3, SCR_H - 2);
    pebbles[i].c = PCOL[i % 3];
  }

  for (int i = 0; i < N_BUBBLES; i++) {
    Bubble& b = bubbles[i];
    b.x = rndf(20, SCR_W - 20);
    b.y = rndf(20, SCR_H - 20);
    b.r = rndf(1, 2.4f);
    b.vy = rndf(18, 34);
    b.ph = rndf(0, 6.28f);
    b.prev = { 0, 0, 0, 0 };
  }

  static const uint16_t JCOL[2] = { C(176, 210, 232), C(196, 188, 228) };
  static const float JX[2] = { 90.0f, 230.0f };
  for (int i = 0; i < N_JELLY; i++) {
    Jelly& j = jelly[i];
    j.r        = rndf(9, 12);
    j.x        = JX[i % 2] + rndf(-20, 20);
    j.y        = rndf(80, 150);
    j.pulse    = rndf(0, 6.28f);
    j.pFreq    = rndf(0.42f, 0.58f);
    j.tx       = rndf(50, SCR_W - 50);
    j.ty       = rndf(60, 165);
    j.retarget = rndf(2, 6);
    j.vx       = 0;
    j.vy       = 0;
    j.phase    = rndf(0, 6.28f);
    j.angle    = rndf(-0.5f, 0.5f);
    j.angleTarget = j.angle;
    j.tryCool  = 0;
    j.color    = JCOL[i];
    j.prev     = { 0, 0, 0, 0 };
  }
}

// ---------------------------------------------------------------- drawing
static uint16_t* fb = nullptr;  // canvas pixels, direct writes

static inline void fastLine(int16_t x0, int16_t y0, int16_t x1, int16_t y1, uint16_t c) {
  int dx = x0 < x1 ? x1 - x0 : x0 - x1, sx = x0 < x1 ? 1 : -1;
  int dy = -(y0 < y1 ? y1 - y0 : y0 - y1), sy = y0 < y1 ? 1 : -1;
  int err = dx + dy;
  for (;;) {
    if ((unsigned)x0 < SCR_W && (unsigned)y0 < SCR_H) fb[y0 * SCR_W + x0] = c;
    if (x0 == x1 && y0 == y1) break;
    int e2 = err * 2;
    if (e2 >= dy) { err += dy; x0 += sx; }
    if (e2 <= dx) { err += dx; y0 += sy; }
  }
}

static inline float plantHalfW(const Plant& p) {
  return 18.0f + p.amp * 1.2f;
}

// Liang-Barsky clip of a segment to an axis-aligned box
static bool clipSeg(float& x0, float& y0, float& x1, float& y1, const Rect& r) {
  const float dx = x1 - x0, dy = y1 - y0;
  float t0 = 0.0f, t1 = 1.0f;
  const float p[4] = { -dx, dx, -dy, dy };
  const float q[4] = { x0 - r.x, (float)(r.x + r.w) - x0, y0 - r.y, (float)(r.y + r.h) - y0 };
  for (int i = 0; i < 4; i++) {
    if (p[i] == 0.0f) {
      if (q[i] < 0.0f) return false;
    } else {
      float t = q[i] / p[i];
      if (p[i] < 0.0f) {
        if (t > t1) return false;
        if (t > t0) t0 = t;
      } else {
        if (t < t0) return false;
        if (t < t1) t1 = t;
      }
    }
  }
  x1 = x0 + t1 * dx;
  y1 = y0 + t1 * dy;
  x0 += t0 * dx;
  y0 += t0 * dy;
  return true;
}

static void drawPlants(const Rect* clip) {
  const float baseY = (float)SCR_H - 1;
  Rect box = { 0, 0, SCR_W, SCR_H };
  if (clip) box = { (int16_t)(clip->x - 1), (int16_t)(clip->y - 1),
                    (int16_t)(clip->w + 2), (int16_t)(clip->h + 2) };
  static const uint16_t BCOL[3] = { PLANT_A, PLANT_B, PLANT_C };

  for (int i = 0; i < N_PLANTS; i++) {
    const Plant& p = plants[i];
    if (clip) {
      Rect strip = { (int16_t)lroundf(p.x - plantHalfW(p)),
                     (int16_t)(SCR_H - (int)lroundf(p.h) - 3),
                     (int16_t)lroundf(2 * plantHalfW(p)),
                     (int16_t)(lroundf(p.h) + 3) };
      if (!rectHit(strip, box)) continue;
    }
    for (int b = 0; b < p.blades; b++) {
      float bx = p.x + (b - (p.blades - 1) * 0.5f) * 6.0f;
      float h  = p.h * (0.72f + 0.28f * (1.0f - (float)b / p.blades));
      float swaySide = (b - (p.blades - 1) * 0.5f) * 0.35f + 0.5f;
      uint16_t col = BCOL[b % 3];
      const int SEG = 12;
      float px = bx, py = baseY;
      for (int s = 1; s <= SEG; s++) {
        float u = (float)s / SEG;
        float x = bx + sinf(gTime * p.freq + p.phase + u * 2.2f) * p.amp * u * u * 1.2f
                     + swaySide * u * 6.0f;
        float y = baseY - h * u;
        if (!clip) {
          fastLine((int16_t)lroundf(px), (int16_t)lroundf(py),
                   (int16_t)lroundf(x), (int16_t)lroundf(y), col);
        } else {
          float ax = px, ay = py, bx2 = x, by2 = y;
          if (clipSeg(ax, ay, bx2, by2, box)) {
            fastLine((int16_t)lroundf(ax), (int16_t)lroundf(ay),
                     (int16_t)lroundf(bx2), (int16_t)lroundf(by2), col);
          }
        }
        px = x;
        py = y;
      }
    }
  }
}

static void drawSand(const Rect& r) {
  for (int y = SAND_Y; y < SCR_H; y++) {
    if (y < r.y || y >= r.y + r.h) continue;
    uint16_t c = (y == SAND_Y) ? SAND_TOP : (y == SAND_Y + 1 ? SAND_MID : SAND_LOW);
    canvas->drawFastHLine(r.x, y, r.w, c);
  }
  for (int i = 0; i < N_PEBBLES; i++) {
    if (pebbles[i].x >= r.x && pebbles[i].x < r.x + r.w &&
        pebbles[i].y >= r.y && pebbles[i].y < r.y + r.h) {
      canvas->drawPixel(pebbles[i].x, pebbles[i].y, pebbles[i].c);
    }
  }
}

static inline FishPose makePose(const Fish& f) {
  FishPose m;
  m.cy = cosf(f.yaw);
  m.sy = sinf(f.yaw);
  m.cp = cosf(f.pitch);
  m.sp = sinf(f.pitch);
  return m;
}

// local fish coordinates (x forward, y down, z toward the viewer): pitch in
// the body plane, then a yaw about the vertical so a turn swings the body
// through the depth axis, then a mild perspective so a fish coming round
// toward the glass grows a little and a receding one shrinks
static inline void projPt(const Fish& f, const FishPose& m, float lx, float ly, float lz,
                          int16_t* ox, int16_t* oy, float* dep) {
  float x0 = lx * m.cp - ly * m.sp;
  float y0 = lx * m.sp + ly * m.cp;
  float xw = x0 * m.cy - lz * m.sy;
  float zw = x0 * m.sy + lz * m.cy;
  float lim = CAM_D * 0.45f;
  float sc = CAM_D / (CAM_D - clampf(zw, -lim, lim));
  *ox = (int16_t)lroundf(f.x + xw * sc);
  *oy = (int16_t)lroundf(f.y + y0 * sc);
  if (dep) *dep = zw;
}

static inline void fishPt(const Fish& f, const FishPose& m, float lx, float ly, int16_t* ox, int16_t* oy) {
  projPt(f, m, lx, ly, 0.0f, ox, oy, nullptr);
}

static void xform(const Fish& f, float lx, float ly, int16_t* ox, int16_t* oy) {
  fishPt(f, makePose(f), lx, ly, ox, oy);
}

static Rect fishRect(const Fish& f) {
  float hw = 1.85f * f.len, hh = 1.50f * f.len;
  float cp = fabsf(cosf(f.pitch)), sp = fabsf(sinf(f.pitch));
  int16_t ax = (int16_t)lroundf(hw * cp + hh * sp) + 3;
  int16_t ay = (int16_t)lroundf(hw * sp + hh * cp) + 3;
  int16_t x = (int16_t)lroundf(f.x), y = (int16_t)lroundf(f.y);
  return { (int16_t)(x - ax), (int16_t)(y - ay), (int16_t)(ax * 2), (int16_t)(ay * 2) };
}

// Scanline polygon fill straight into the framebuffer (even-odd). Small
// quads (a few pixels) are the common case for the tail membrane, so this
// stays far cheaper than a general triangle rasteriser.
// Fast convex-quad rasteriser: most tail quads are 1-3 pixels across, so
// incremental edge functions beat a general scanline fill by a wide margin.
static inline void fillTriFast(int16_t ax, int16_t ay, int16_t bx, int16_t by,
                               int16_t cx, int16_t cy, uint16_t col) {
  int minx = ax, maxx = ax, miny = ay, maxy = ay;
  if (bx < minx) minx = bx; if (bx > maxx) maxx = bx;
  if (cx < minx) minx = cx; if (cx > maxx) maxx = cx;
  if (by < miny) miny = by; if (by > maxy) maxy = by;
  if (cy < miny) miny = cy; if (cy > maxy) maxy = cy;
  if (maxx < 0 || maxy < 0 || minx >= SCR_W || miny >= SCR_H) return;
  if (minx < 0) minx = 0; if (miny < 0) miny = 0;
  if (maxx >= SCR_W) maxx = SCR_W - 1; if (maxy >= SCR_H) maxy = SCR_H - 1;

  const int ax2 = ax * 2, ay2 = ay * 2, bx2 = bx * 2, by2 = by * 2, cx2 = cx * 2, cy2 = cy * 2;
  const int dx0 = -(by2 - ay2) * 2, dy0 = (bx2 - ax2) * 2;
  const int dx1 = -(cy2 - by2) * 2, dy1 = (cx2 - bx2) * 2;
  const int dx2 = -(ay2 - cy2) * 2, dy2 = (ax2 - cx2) * 2;
  const int px = minx * 2 + 1, py = miny * 2 + 1;
  int e0 = (bx2 - ax2) * (py - ay2) - (by2 - ay2) * (px - ax2);
  int e1 = (cx2 - bx2) * (py - by2) - (cy2 - by2) * (px - bx2);
  int e2 = (ax2 - cx2) * (py - cy2) - (ay2 - cy2) * (px - cx2);
  for (int y = miny; y <= maxy; y++) {
    int f0 = e0, f1 = e1, f2 = e2;
    uint16_t* row = fb + (size_t)y * SCR_W;
    for (int x = minx; x <= maxx; x++) {
      if ((f0 >= 0 && f1 >= 0 && f2 >= 0) || (f0 <= 0 && f1 <= 0 && f2 <= 0)) row[x] = col;
      f0 += dx0; f1 += dx1; f2 += dx2;
    }
    e0 += dy0; e1 += dy1; e2 += dy2;
  }
}

static void fillQuadFast(const int16_t* qx, const int16_t* qy, uint16_t col) {
  fillTriFast(qx[0], qy[0], qx[1], qy[1], qx[2], qy[2], col);
  fillTriFast(qx[0], qy[0], qx[2], qy[2], qx[3], qy[3], col);
}

static void drawFish(const Fish& f) {
  const float L = f.len;
  const float H = L * 0.46f;
  const float ph = f.phase;
  const FishPose pose = makePose(f);
  const float faceK = 0.55f + 0.45f * fabsf(pose.cy);   // fins edge-on hide as the fish faces us

#define pt(...) fishPt(f, pose, __VA_ARGS__)
#define pt3(lx, ly, lz, ox, oy, dep) projPt(f, pose, lx, ly, lz, ox, oy, dep)
  // half-height profile of the body outline, nose to tail base
  static float lensShape[15];
  static bool lensReady = false;
  if (!lensReady) {
    for (int i = 0; i <= 14; i++) {
      lensShape[i] = powf(fmaxf(sinf((float)M_PI * i / 14.0f), 0.0f), 0.78f);
    }
    lensReady = true;
  }

  // rear-body bend: a small travelling wave so the body flexes into the
  // tail stroke instead of the tail pivoting on a rigid body
  const float speedK = 0.75f + 0.50f * clampf(f.speed / f.cruise, 0.0f, 2.0f);

  const uint16_t bright = f.color;
  const uint16_t mid = shade(bright, 0.72f);
  const uint16_t dim = shade(bright, 0.42f);
  const uint16_t deep = shade(bright, 0.26f);

  // Fins are drawn first and the body over their roots. Each fin is a dim
  // translucent-looking sheet with a bright outer edge; the wave amplitude
  // grows toward the free edge so the fins trail and roll behind the body.

  // ---- caudal fin: a 3-D veil fan, 20 sectors x 20 radial cuts ----------
  // A betta's tail is a tall vertical veil that swims in three dimensions.
  // The membrane is a warped sheet split into NSEC small fan sectors and
  // NRAD radial cross-sections (root -> tip). Each radial cut follows the
  // body through the tailRing cascade, so the root responds quickly and the
  // tip trails behind: the follow speed decreases smoothly from root to rim.
  // Every point is displaced in z by a lateral wave that runs out from the
  // peduncle, each sector carries its own travelling wave across the fan,
  // the whole fan swings (yaw) and rolls (tailBank) in a turn, and the free
  // rim billows in-plane.
  {
    const float A = 1.12f;                           // half-angle of the fan (narrower)
    const float bX = -L * 0.24f;
    const float bY = L * 0.045f * fsin(ph - 1.8f) * speedK;
    const float cBank = fcos(f.tailBank), sBank = fsin(f.tailBank);
    // base sway: a slow swimming sweep that trails the beat, so even a
    // straight run has the tail drifting left-right in depth
    const float sway = 0.17f * speedK * fsin(ph - 2.3f)
                     + 0.06f * fsin(gTime * 0.9f + ph * 0.3f);

    const int NSEC = 20;                             // 20 small sectors
    const int NR = NSEC + 1;                         // rays bounding the sectors
    const int NRAD = TAIL_N;                         // 20 radial cross-sections
    // static geometry tables: built once, same for every fish and frame
    static bool tailTabReady = false;
    static float kCA[NR], kSA[NR], kRim[NR], kAn[NR];
    static float kC24[NR], kS24[NR], kC85[NR], kS85[NR], kC11[NR], kS11[NR];
    static float jU[NRAD + 1], jP135[NRAD + 1], jP12[NRAD + 1], jLagU[NRAD + 1];
    static float jC16[NRAD + 1], jS16[NRAD + 1];
    if (!tailTabReady) {
      const float Ainv = 1.0f / A;
      for (int k = 0; k < NR; k++) {
        float a = A - 2.0f * A * (float)k / NSEC;
        float an = a * Ainv;
        kCA[k] = cosf(a);
        kSA[k] = sinf(a);
        kAn[k] = an;
        kRim[k] = 1.10f + 0.30f * powf(fabsf(an), 1.30f);
        kC24[k] = fcos(2.4f * a); kS24[k] = fsin(2.4f * a);
        kC85[k] = fcos(0.85f * an); kS85[k] = fsin(0.85f * an);
        kC11[k] = fcos(1.1f * an); kS11[k] = fsin(1.1f * an);
      }
      for (int j = 0; j <= NRAD; j++) {
        float u = (float)j / NRAD;
        jU[j] = u;
        jP135[j] = powf(u, 1.35f);
        jP12[j] = powf(u, 1.2f);
        jLagU[j] = u * 4.2f;
        jC16[j] = fcos(u * 1.6f); jS16[j] = fsin(u * 1.6f);
      }
      tailTabReady = true;
    }
    // phase tables that change every frame (depend on the wag phase)
    float kSecC[NR], kSecS[NR], kSecS08[NR];
    for (int k = 0; k < NR; k++) {
      float sp = ph - (float)k * 0.55f;             // kSecPh[k]
      kSecC[k] = fcos(sp); kSecS[k] = fsin(sp);
      kSecS08[k] = fsin(sp - 0.8f);
    }
    const float phP09c = fcos(ph * 0.9f), phP09s = fsin(ph * 0.9f);

    // vertex grid: [ring j][ray k]
    int16_t gx[NRAD + 1][NR], gy[NRAD + 1][NR];
    float gd[NRAD + 1][NR];
    for (int j = 0; j <= NRAD; j++) {
      const float u = jU[j];
      const float lagU = f.tailRing[j];
      const float p135 = jP135[j], p12 = jP12[j], lagu = jLagU[j];
      const float swayU = sway * (0.6f + 0.4f * u);
      const float sinYaw = 0.08f * fsin(ph - 1.0f - u * 2.0f);
      const float c16 = jC16[j], s16 = jS16[j];
      // ring-level wave phase: ph - 2.6 - lagu (ray term 0.85*an subtracted)
      const float wA = ph - 2.6f - lagu;
      const float wCA = fcos(wA), wSA = fsin(wA);
      // ring-level billow phase: ph - 3.6 - 2.4u (ray term 1.1*an subtracted)
      const float bA = ph - 3.6f - u * 2.4f;
      const float bCA = fcos(bA), bSA = fsin(bA);
      for (int k = 0; k < NR; k++) {
        const float an = kAn[k];
        const float a = A - 2.0f * A * (float)k / NSEC;
        // secWave = sin(kSecPh - 1.6u)
        const float secWave = kSecS[k] * c16 - kSecC[k] * s16;
        const float rimMod = 1.0f + 0.085f * p12 * secWave;
        const float r = kRim[k] * L * u * rimMod;
        const float dx = -kCA[k] * r;
        const float dy = kSA[k] * r;
        // wave = speedK * sin(ph - 2.6 - lagu - 0.85*an)
        const float wave = speedK * (wSA * kC85[k] - wCA * kS85[k]);
        // sin(2.4a + 0.9ph)
        const float s2 = kS24[k] * phP09c + kC24[k] * phP09s;
        const float z = L * 0.22f * p135 * wave
                      + L * 0.055f * u * s2
                      + L * 0.05f * p135 * secWave;
        // follow angle: ring's own lag + sway + beat-driven twist + sector wave
        const float yaw = lagU + swayU + 0.26f * wave * u + sinYaw
                        + 0.06f * p12 * kSecS08[k];
        const float cyy = fcos(yaw), syy = fsin(yaw);
        float ry = dy * cBank - z * sBank;
        float rz = dy * sBank + z * cBank;
        const float wx = dx * cyy + rz * syy;
        const float wz = -dx * syy + rz * cyy;
        // billow = sin(ph - 3.6 - 2.4u - 1.1an)
        ry += L * 0.065f * p12 * (bSA * kC11[k] - bCA * kS11[k]);
        pt3(bX + wx, bY + ry, wz, &gx[j][k], &gy[j][k], &gd[j][k]);
      }
    }

    // fill the membrane as quads, one per (sector, radial cut)
    for (int j = 0; j < NRAD; j++) {
      for (int k = 0; k < NSEC; k++) {
        int16_t qx[4] = { gx[j][k], gx[j][k + 1], gx[j + 1][k + 1], gx[j + 1][k] };
        int16_t qy[4] = { gy[j][k], gy[j][k + 1], gy[j + 1][k + 1], gy[j + 1][k] };
        float d = (gd[j][k] + gd[j][k + 1] + gd[j + 1][k] + gd[j + 1][k + 1]) * 0.25f;
        uint16_t fc = (d < -L * 0.04f) ? deep : dim;
        fillQuadFast(qx, qy, fc);
      }
    }
    // bright rim around the free edge, following the sector scallops
    for (int k = 0; k + 1 < NR; k++)
      fastLine(gx[NRAD][k], gy[NRAD][k], gx[NRAD][k + 1], gy[NRAD][k + 1], bright);
    // the two side edges from the peduncle out to the rim tips
    for (int k = 0; k < 2; k++) {
      int kk = k == 0 ? 0 : NR - 1;
      for (int j = 0; j < NRAD; j++)
        fastLine(gx[j][kk], gy[j][kk], gx[j + 1][kk], gy[j + 1][kk], mid);
    }
    // sector rays: one line per small sector boundary, following the
    // 20 radial cuts so the divisions read clearly and bend with the wave
    for (int k = 1; k < NR - 1; k++) {
      for (int j = 0; j < NRAD; j++) {
        fastLine(gx[j][k], gy[j][k], gx[j + 1][k], gy[j + 1][k],
                 (j >= NRAD - 1) ? mid : deep);
      }
    }
  }

  // dorsal and anal fins: a broad sheet between the body outline and a free
  // edge that rises toward the rear, sweeps back past the peduncle and ripples
  auto sheet = [&](float xFront, float xBack, float sign, float hmax, float lag) {
    const int NP = 8;
    int16_t sx[NP], sy[NP], ox[NP], oy[NP];
    for (int k = 0; k < NP; k++) {
      float t = (float)k / (NP - 1);
      float bx = xFront + (xBack - xFront) * t - L * 0.14f * t * t;
      float q = clampf(bx / (0.56f * L), -1.0f, 1.0f);
      float hb = H * 0.5f * sqrtf(1.0f - q * q) * 0.8f;
      float lift = L * hmax * (0.30f + 0.70f * t)
                 + L * 0.07f * speedK * t * sinf(ph - lag - t * 2.2f)
                 + L * 0.04f * t * sinf(3.0f * (float)M_PI * t + ph * 0.8f);
      pt(bx, sign * hb, &sx[k], &sy[k]);
      pt(bx, sign * (hb + lift), &ox[k], &oy[k]);
    }
    for (int k = 0; k + 1 < NP; k++) {
      canvas->fillTriangle(sx[k], sy[k], sx[k + 1], sy[k + 1], ox[k + 1], oy[k + 1], dim);
      canvas->fillTriangle(sx[k], sy[k], ox[k + 1], oy[k + 1], ox[k], oy[k], dim);
      fastLine(ox[k], oy[k], ox[k + 1], oy[k + 1], bright);
    }
    for (int k = 3; k <= 6; k += 3) fastLine(sx[k], sy[k], ox[k], oy[k], mid);
  };
  sheet(L * 0.20f, -L * 0.22f, -1.0f, 0.50f, 1.7f);  // dorsal
  sheet(L * 0.14f, -L * 0.22f, 1.0f, 0.42f, 0.9f);   // anal

  // ventral fins: two long streamers under the chest, curling with the beat
  {
    float wv = sinf(ph - 2.2f) * speedK;
    const float TX[2] = { 0.02f, 0.12f }, TY[2] = { 0.62f, 0.54f };
    for (int k = 0; k < 2; k++) {
      int16_t x0, y0, x1, y1, x2, y2;
      pt(L * (0.08f + 0.02f * k), H * 0.30f, &x0, &y0);
      pt(L * (TX[k] * 0.6f + 0.05f - 0.02f * wv), L * TY[k] * 0.5f, &x1, &y1);
      pt(L * (TX[k] + 0.045f * wv), L * TY[k], &x2, &y2);
      fastLine(x0, y0, x1, y1, bright);
      fastLine(x1, y1, x2, y2, bright);
    }
  }

  // body: a filled lens from nose (+0.5L) to tail base (-0.30L) with a small
  // travelling wave toward the rear so the body flexes into the tail stroke
  const int N = 14;
  int16_t topX[N + 1], topY[N + 1], botX[N + 1], botY[N + 1];
  for (int pass = 0; pass < 2; pass++) {
    float sign = pass == 0 ? -1.0f : 1.0f;  // top curve then bottom curve
    for (int i = 0; i <= N; i++) {
      float lx = L * 0.5f - (float)i / N * L * 0.80f;
      float bendK = clampf((L * 0.08f - lx) / (L * 0.38f), 0.0f, 1.0f);
      float flex = L * 0.040f * bendK * bendK * sinf(f.phase - 0.9f - bendK * 0.9f) * speedK;
      float ly = sign * H * 0.5f * lensShape[i] + flex;
      if (pass == 0) pt(lx, ly, &topX[i], &topY[i]);
      else           pt(lx, ly, &botX[i], &botY[i]);
    }
  }
  for (int i = 0; i < N; i++) {
    canvas->fillTriangle(topX[i], topY[i], topX[i + 1], topY[i + 1], botX[i], botY[i], bright);
    canvas->fillTriangle(botX[i], botY[i], topX[i + 1], topY[i + 1], botX[i + 1], botY[i + 1], bright);
  }

  // gill line
  {
    int16_t x0, y0, x1, y1, x2, y2;
    pt(L * 0.22f, -H * 0.30f, &x0, &y0);
    pt(L * 0.14f, 0.0f, &x1, &y1);
    pt(L * 0.22f, H * 0.30f, &x2, &y2);
    fastLine(x0, y0, x1, y1, dim);
    fastLine(x1, y1, x2, y2, dim);
  }

  // eye
  {
    int16_t ex, ey;
    pt(L * 0.34f, -H * 0.12f, &ex, &ey);
    canvas->drawPixel(ex, ey, BLACK);
  }

  // pectoral fin, sculling behind the tail beat
  {
    int16_t x0, y0, x1, y1;
    pt(L * 0.20f, H * 0.12f, &x0, &y0);
    const float pecY = H * (0.34f + 0.14f * sinf(ph * 0.8f + 0.9f) * speedK);
    pt(L * 0.08f, pecY, &x1, &y1);
    fastLine(x0, y0, x1, y1, mid);
  }

#undef pt
#undef pt3
}

static void drawJelly(const Jelly& j) {
  const float p = fsin(j.pulse);                    // +1 contracted .. -1 relaxed
  const float rw = j.r * (1.0f - 0.09f * p);        // bell width
  const float rh = j.r * (0.86f + 0.12f * p);       // bell height
  const float cx = j.x, baseY = j.y;
  const uint16_t dim = C(88, 108, 124);
  // the whole animal turns slowly: the bell is drawn upright in local
  // coordinates (dome up, tentacles hanging down) and rotated by j.angle
  // about the bell centre. angle 0 = head up; any direction is allowed.
  const float ca = fcos(j.angle), sa = fsin(j.angle);
  auto rot = [&](float lx, float ly, int16_t* ox, int16_t* oy) {
    *ox = (int16_t)lroundf(cx + lx * ca - ly * sa);
    *oy = (int16_t)lroundf(baseY + lx * sa + ly * ca);
  };

  // bell dome: semicircular outline with a slightly flattened top
  const int DSEG = 14;
  const uint16_t bellFill = C(30, 42, 56);
  int16_t px = 0, py = 0;
  int16_t bcx, bcy;
  rot(0.0f, 0.0f, &bcx, &bcy);
  for (int s = 0; s <= DSEG; s++) {
    float a = (float)M_PI * (1.0f - (float)s / DSEG);
    int16_t x, y;
    rot(fcos(a) * rw, -fsin(a) * rh, &x, &y);
    if (s > 0) {
      canvas->fillTriangle(bcx, bcy, px, py, x, y, bellFill);
      fastLine(px, py, x, y, j.color);
    }
    px = x; py = y;
  }
  // soft inner dome line for the bell's thickness
  {
    int16_t ix = 0, iy = 0;
    for (int s = 1; s < DSEG; s++) {
      float a = (float)M_PI * (1.0f - (float)s / DSEG);
      int16_t x, y;
      rot(fcos(a) * rw * 0.72f, -fsin(a) * rh * 0.70f - 1.0f, &x, &y);
      if (s > 1) fastLine(ix, iy, x, y, dim);
      ix = x; iy = y;
    }
  }
  // bell rim: scalloped underside, rippling as the bell pulses
  {
    int16_t rx0, ry0, rx1, ry1, mx, my;
    rot(-rw, 0.0f, &rx0, &ry0);
    rot(rw, 0.0f, &rx1, &ry1);
    rot(0.0f, -2.5f - 1.5f * p, &mx, &my);
    fastLine(rx0, ry0, mx, my, j.color);
    fastLine(mx, my, rx1, ry1, j.color);
  }

  // trailing tentacles: long, soft and fluffy - a curtain of curling strands,
  // each with a slow wave running down it plus a faster secondary curl so the
  // ends twist and billow, and the whole curtain trails the bell's drift.
  // Local y is down the tentacle; rot() turns the whole curtain with the bell.
  const int NT = 7;
  const float len = j.r * (2.1f + 0.9f * (1.0f - 0.5f * p));
  // drift of the bell expressed in the local (rotated) frame, so the curtain
  // trails behind the direction of motion whichever way the bell is tilted
  const float dvx = j.vx * ca + j.vy * sa;
  const float dvy = -j.vx * sa + j.vy * ca;
  for (int t = 0; t < NT; t++) {
    float u = (float)t / (NT - 1);                  // 0..1 across the bell
    float bx = (u - 0.5f) * rw * 1.50f;
    float by = 1.0f;
    float amp = j.r * (0.34f + 0.30f * (1.0f - fabsf(u - 0.5f) * 2.0f));
    float ph0 = j.phase + (float)t * 0.55f;
    float drop = 0.84f + 0.16f * (float)t / (NT - 1);
    const int SEG = 10;
    int16_t tx, ty;
    rot(bx, by, &tx, &ty);
    for (int s = 1; s <= SEG; s++) {
      float v = (float)s / SEG;
      // primary wave + faster curl near the tip (the strand twists)
      float sway = amp * v * sqrtf(v) * fsin(ph0 - v * 4.4f);
      float curl = amp * 0.42f * v * v * fsin(ph0 * 1.7f - v * 9.0f + (float)t * 0.8f);
      float lx = bx + sway + curl - dvx * 1.6f * v;
      float ly = by + len * v * drop - dvy * 1.6f * v;
      int16_t nx2, ny2;
      rot(lx, ly, &nx2, &ny2);
      fastLine(tx, ty, nx2, ny2, (t & 1) ? j.color : dim);
      tx = nx2; ty = ny2;
    }
  }
}

static Rect jellyRect(const Jelly& j) {
  // tight box around the rotated animal: in local coords the shape spans
  // x in [-1.15r, 1.15r] and y in [-1.05r, 2.85r] (dome top to tentacle tips);
  // rotate that rectangle's centre and half-extents into screen space
  const float r = j.r;
  const float ca = fabsf(fcos(j.angle)), sa = fabsf(fsin(j.angle));
  const float lcx = 0.0f, lcy = 1.0f * r;
  const float cxs = j.x + lcx * fcos(j.angle) - lcy * fsin(j.angle);
  const float cys = j.y + lcx * fsin(j.angle) + lcy * fcos(j.angle);
  const float hw = 1.75f * r, hh = 2.05f * r;
  int16_t hx = (int16_t)lroundf(hw * ca + hh * sa) + 5;
  int16_t hy = (int16_t)lroundf(hw * sa + hh * ca) + 5;
  int16_t x = (int16_t)lroundf(cxs), y = (int16_t)lroundf(cys);
  return { (int16_t)(x - hx), (int16_t)(y - hy), (int16_t)(hx * 2), (int16_t)(hy * 2) };
}

static Rect foodRect(const Food& fd) {
  int16_t x = (int16_t)lroundf(fd.x), y = (int16_t)lroundf(fd.y);
  return { (int16_t)(x - 4), (int16_t)(y - 4), 8, 8 };
}

static void drawFood(const Rect* clip) {
  for (int i = 0; i < MAX_FOOD; i++) {
    const Food& fd = food[i];
    if (!fd.alive || fd.delay > 0) continue;
    if (clip && !rectHit(*clip, foodRect(fd))) continue;
    int16_t x = (int16_t)lroundf(fd.x);
    int16_t y = (int16_t)lroundf(fd.y);
    canvas->fillCircle(x, y, fd.r, FOOD_C);
    canvas->drawPixel(x - fd.r, y - fd.r, FOOD_HI);
  }
}

static Rect bubbleRect(const Bubble& b) {
  int16_t x = (int16_t)lroundf(b.x), y = (int16_t)lroundf(b.y);
  return { (int16_t)(x - 4), (int16_t)(y - 4), 8, 8 };
}

static void drawBubbles(const Rect* clip) {
  for (int i = 0; i < N_BUBBLES; i++) {
    const Bubble& b = bubbles[i];
    if (clip && !rectHit(*clip, bubbleRect(b))) continue;
    int16_t x = (int16_t)lroundf(b.x);
    int16_t y = (int16_t)lroundf(b.y);
    canvas->drawCircle(x, y, (int8_t)(b.r + 0.5f), BUBBLE_C);
  }
}

static void drawObjects(const Rect* clip) {
  drawFood(clip);
  drawBubbles(clip);
  for (int i = 0; i < N_FISH; i++) {
    if (!clip || rectHit(*clip, fishRect(fish[i]))) drawFish(fish[i]);
  }
  for (int i = 0; i < N_JELLY; i++) {
    if (!clip || rectHit(*clip, jellyRect(jelly[i]))) drawJelly(jelly[i]);
  }
}

static void composeFull() {
  canvas->fillScreen(BLACK);
  drawPlants(nullptr);
  drawSand(Rect { 0, 0, SCR_W, SCR_H });
  drawObjects(nullptr);
}

// ---------------------------------------------------------------- dirty-rect rendering
static const int MAX_DIRTY = 48;
static Rect dirtyRects[MAX_DIRTY];
static int nDirty = 0;
static bool fullRedraw = true;
static bool dirtyMode = true;
static uint8_t frameParity = 0;

static uint32_t statFrames = 0;
static uint32_t statBytes = 0;
static uint32_t statCpuUs = 0;
static uint32_t statPushUs = 0;
static uint32_t statT0 = 0;

// staging buffer must hold whole pixels and stay 4-byte aligned for SPI
static uint32_t stageMem[2048];
static uint16_t* const stage = (uint16_t*)stageMem;
static const int STAGE_PX = 4096;

static void markDirty(Rect r) {
  rectClamp(r);
  if (r.w > 0 && r.h > 0 && nDirty < MAX_DIRTY) dirtyRects[nDirty++] = r;
}

static void markMoved(Rect& prev, const Rect& cur) {
  markDirty(prev.w > 0 ? rectUnion(prev, cur) : cur);
  prev = cur;
}

// overlapping regions are pushed as one so their fish are drawn only once
static void mergeRects() {
  bool again = true;
  while (again) {
    again = false;
    for (int i = 0; i < nDirty; i++) {
      for (int j = i + 1; j < nDirty; j++) {
        if (!rectHit(dirtyRects[i], dirtyRects[j])) continue;
        Rect u = rectUnion(dirtyRects[i], dirtyRects[j]);
        int32_t sum = (int32_t)dirtyRects[i].w * dirtyRects[i].h + (int32_t)dirtyRects[j].w * dirtyRects[j].h;
        if ((int32_t)u.w * u.h > sum + sum / 8) continue;
        dirtyRects[i] = u;
        dirtyRects[j] = dirtyRects[--nDirty];
        j--;
        again = true;
      }
    }
  }
}

static void pushRect(const Rect& r) {
  uint16_t* base = canvas->getBuffer();
  int used = 0;
  tft.startWrite();
  tft.setAddrWindow(r.x, r.y, r.w, r.h);
  for (int y = 0; y < r.h; y++) {
    const uint16_t* src = base + (int32_t)(r.y + y) * SCR_W + r.x;
    int done = 0;
    while (done < r.w) {
      int n = r.w - done;
      if (n > STAGE_PX - used) n = STAGE_PX - used;
      tft.swapBytes((uint16_t*)src + done, n, stage + used);
      used += n;
      done += n;
      if (used == STAGE_PX) {
        tft.writePixels(stage, used, true, true);
        used = 0;
      }
    }
  }
  if (used) tft.writePixels(stage, used, true, true);
  tft.endWrite();
  statBytes += (uint32_t)r.w * r.h * 2;
}

static void restoreRect(const Rect& r) {
  canvas->fillRect(r.x, r.y, r.w, r.h, BLACK);
  drawPlants(&r);
  drawSand(r);
}

static void rememberRects() {
  for (int i = 0; i < N_FISH; i++) fish[i].prev = fishRect(fish[i]);
  for (int i = 0; i < N_JELLY; i++) jelly[i].prev = jellyRect(jelly[i]);
  for (int i = 0; i < MAX_FOOD; i++) {
    food[i].prev = (food[i].alive && food[i].delay <= 0) ? foodRect(food[i]) : Rect { 0, 0, 0, 0 };
  }
  for (int i = 0; i < N_BUBBLES; i++) bubbles[i].prev = bubbleRect(bubbles[i]);
}

static void renderFrame() {
  if (!dirtyMode || fullRedraw) {
    uint32_t t1 = micros();
    composeFull();
    uint32_t t2 = micros();
    tft.drawRGBBitmap(0, 0, canvas->getBuffer(), SCR_W, SCR_H);
    statCpuUs += t2 - t1;
    statPushUs += micros() - t2;
    rememberRects();
    fullRedraw = false;
    statBytes += (uint32_t)SCR_W * SCR_H * 2;
  } else {
    nDirty = 0;
    for (int i = 0; i < N_FISH; i++) markMoved(fish[i].prev, fishRect(fish[i]));
    for (int i = 0; i < N_JELLY; i++) markMoved(jelly[i].prev, jellyRect(jelly[i]));
    for (int i = 0; i < MAX_FOOD; i++) {
      if (food[i].alive && food[i].delay <= 0) markMoved(food[i].prev, foodRect(food[i]));
    }
    for (int i = 0; i < N_BUBBLES; i++) markMoved(bubbles[i].prev, bubbleRect(bubbles[i]));
    frameParity ^= 1;
    if (frameParity) {
      for (int i = 0; i < N_PLANTS; i++) {
        const Plant& p = plants[i];
        Rect strip = { (int16_t)lroundf(p.x - plantHalfW(p)),
                       (int16_t)(SCR_H - (int)lroundf(p.h) - 4),
                       (int16_t)lroundf(2 * plantHalfW(p)),
                       (int16_t)(lroundf(p.h) + 4) };
        markDirty(strip);
      }
    }
    mergeRects();
    for (int i = 0; i < nDirty; i++) {
      uint32_t t1 = micros();
      restoreRect(dirtyRects[i]);
      drawObjects(&dirtyRects[i]);
      uint32_t t2 = micros();
      pushRect(dirtyRects[i]);
      statCpuUs += t2 - t1;
      statPushUs += micros() - t2;
    }
  }
  statFrames++;
  uint32_t now = millis();
  if (statT0 == 0) statT0 = now;
  if (now - statT0 >= 5000) {
    float fps = (float)statFrames * 1000.0f / (float)(now - statT0);
    Serial.printf("PERF fps=%.1f mode=%s push=%.1fKB/frame cpu=%.2fms spi=%.2fms\n", fps,
                  dirtyMode ? "dirty" : "full", (float)statBytes / statFrames / 1024.0f,
                  (float)statCpuUs / statFrames / 1000.0f, (float)statPushUs / statFrames / 1000.0f);
    statFrames = 0;
    statBytes = 0;
    statCpuUs = 0;
    statPushUs = 0;
    statT0 = now;
  }
}

// ---------------------------------------------------------------- simulation
static void updateFood(float dt) {
  for (int i = 0; i < MAX_FOOD; i++) {
    Food& fd = food[i];
    if (!fd.alive) continue;
    if (fd.delay > 0) {
      fd.delay -= dt;
      continue;
    }
    if (fd.rest > 0) {
      fd.rest += dt;
      if (fd.rest > 30.0f) {
        markDirty(fd.prev);
        fd.alive = false;
      }
      continue;
    }
    fd.y += fd.vy * dt;
    fd.x += fd.drift * dt + sinf(gTime * 1.5f + fd.ph) * 5.0f * dt;
    fd.x = clampf(fd.x, 12, SCR_W - 12);
    if (fd.y >= SCR_H - 10) {
      fd.y = SCR_H - 10;
      fd.rest = 0.001f;
    }
  }
}

// nearest live, visible food within sight; returns index or -1
static int nearestFood(const Fish& f, float sight) {
  int best = -1;
  float bestD = sight * sight;
  for (int i = 0; i < MAX_FOOD; i++) {
    if (!food[i].alive || food[i].delay > 0) continue;
    float dx = food[i].x - f.x, dy = food[i].y - f.y;
    float d2 = dx * dx + dy * dy;
    if (d2 < bestD) {
      bestD = d2;
      best = i;
    }
  }
  return best;
}

static void startTurn(Fish& f, int newDir) {  // The yaw is continuous (unwrapped), so heading right is any even multiple
  // of 2*pi and heading left is pi plus one. Pick the nearest target to the
  // current yaw: a fish turns the short way round, swinging its nose through
  // the depth axis instead of flipping like a card.
  const float base = (newDir > 0) ? 0.0f : (float)M_PI;
  const float cur = f.yawTarget;
  const float k = floorf((cur - base) / (2.0f * (float)M_PI) + 0.5f);
  float best = base + k * 2.0f * (float)M_PI;
  const float d = best - cur;
  // exactly a half-turn away (reversing from a side-on heading): break the
  // tie with the fish's own preference, so it turns toward or away from the
  // viewer the same way each time
  if (fabsf(fabsf(wrapAng(d)) - (float)M_PI) < 0.05f && f.turnPref < 0)
    best -= (d > 0 ? 1.0f : -1.0f) * 2.0f * (float)M_PI;
  f.yawTarget = best;
}

// Pick a wander target for fish `self` that keeps the three fish apart: try
// a few candidates and keep the one farthest from the other fish's positions
// and targets. If none is well separated, the best of the tries still wins,
// so the fish can pass close now and then - just far less often.
static void pickWanderTarget(int self, float& ox, float& oy) {
  float bestX = rndf(50, SCR_W - 50), bestY = rndf(36, 188);
  float bestScore = -1.0f;
  const float MIN_SEP = 105.0f;
  for (int attempt = 0; attempt < 8; attempt++) {
    float cx = rndf(50, SCR_W - 50);
    float cy = rndf(36, 188);
    float md = 1e9f;
    for (int j = 0; j < N_FISH; j++) {
      if (j == self) continue;
      float dx = fish[j].x - cx, dy = fish[j].y - cy;
      float d = sqrtf(dx * dx + dy * dy);
      if (d < md) md = d;
      float tx = fish[j].tx - cx, ty = fish[j].ty - cy;
      float td = sqrtf(tx * tx + ty * ty) * 0.7f;
      if (td < md) md = td;
    }
    if (md > bestScore) { bestScore = md; bestX = cx; bestY = cy; }
    if (md >= MIN_SEP) break;
  }
  ox = bestX;
  oy = bestY;
}

static void updateFish(float dt) {
  for (int i = 0; i < N_FISH; i++) {
    Fish& f = fish[i];
    int fi = -1;
    if (f.notice > 0) f.notice -= dt;
    if (f.pause > 0) {
      f.pause -= dt;
    } else {
      fi = nearestFood(f, 160.0f);
    }
    bool chasing = fi >= 0;
    float tx, ty, dist = 0.0f;

    if (chasing) {
      dist = sqrtf((food[fi].x - f.x) * (food[fi].x - f.x) + (food[fi].y - f.y) * (food[fi].y - f.y));
      float lead = fminf(dist / fmaxf(f.speed, 10.0f), 0.8f);
      tx = food[fi].x + food[fi].drift * lead;
      ty = food[fi].y + food[fi].vy * lead;
    } else {
      f.retarget -= dt;
      float dx = f.tx - f.x, dy = f.ty - f.y;
      if (f.retarget <= 0 || dx * dx + dy * dy < 144.0f) {
        f.retarget = rndf(4.0f, 9.0f);
        pickWanderTarget(i, f.tx, f.ty);
      }
      tx = f.tx;
      ty = f.ty;
      // gentle personal space: when cruising, a nearby fish nudges the
      // target away so the three tend to keep to their own stretch of tank
      for (int j = 0; j < N_FISH; j++) {
        if (j == i) continue;
        float rx = f.x - fish[j].x, ry = f.y - fish[j].y;
        float d2 = rx * rx + ry * ry;
        if (d2 < 70.0f * 70.0f && d2 > 1.0f) {
          float d = sqrtf(d2);
          float w = (70.0f - d) / 70.0f;
          tx += rx / d * w * 55.0f;
          ty += ry / d * w * 40.0f;
        }
      }
    }

    // facing direction with hysteresis; the yaw eases round nose-on
    int newDir = f.dir;
    if (tx < f.x - 3.0f) newDir = -1;
    else if (tx > f.x + 3.0f) newDir = 1;
    if (newDir != f.dir) {
      f.dir = newDir;
      startTurn(f, newDir);
    }
    // body yaws toward the target heading with a spring-like ease
    float yawErr = f.yawTarget - f.yaw;
    const float YAW_W = 5.5f, YAW_Z = 3.0f;
    f.yawV += (yawErr * YAW_W - f.yawV * YAW_Z) * dt;
    f.yaw += f.yawV * dt;

    // pitch toward target
    float wantPitch = clampf(atan2f(ty - f.y, fabsf(tx - f.x) + 8.0f), -0.62f, 0.62f);
    f.pitch += (wantPitch - f.pitch) * fminf(1.0f, dt * (chasing ? 5.0f : 2.2f));

    // speed: accelerate gradually, ease off near the food, stop to nibble
    float want;
    if (f.pause > 0) want = 0;
    else if (chasing) want = fminf(f.chase, 9.0f + 0.5f * dist);
    else want = f.cruise * (0.85f + 0.3f * sinf(gTime * 0.37f * (float)(i + 1)));
    float diff = want - f.speed;
    f.speed += clampf(diff, -BRK_PX_S2 * dt, ACC_PX_S2 * dt);

    // tail follows the body: a soft, under-damped lag spring driven by the
    // body's yaw velocity (the tail is dragged behind the peduncle in a turn).
    // The tail is a soft membrane, so the response is slow and bouncy.
    {
      const float TL_W = 7.0f, TL_Z = 2.0f;
      float drive = -f.yawV * 0.55f;
      float err = drive - f.tailLag;
      f.tailLagV += (err * TL_W - f.tailLagV * TL_Z) * dt;
      f.tailLag += f.tailLagV * dt;
      f.tailLag = clampf(f.tailLag, -1.1f, 1.1f);
      // radial follow chain: 20 cross-sections, each one an exponential
      // follower of the one before it. The root takes the spring value
      // directly; every ring further out lags a little more, so the follow
      // speed decreases from root to tip and the motion stays smooth.
      f.tailRing[0] = f.tailLag;
      const float kc = dt / (dt + 0.022f);
      for (int j = 1; j <= TAIL_N; j++)
        f.tailRing[j] += (f.tailRing[j - 1] - f.tailRing[j]) * kc;
    }
    // tail bank: rolls about the body axis as the fish turns (fins flare and
    // roll in a turn, like the body banking into a corner)
    {
      const float TB_W = 10.0f, TB_Z = 3.0f;
      float drive = f.yawV * 0.30f + 0.10f * sinf(gTime * 0.6f + (float)i);
      float err = drive - f.tailBank;
      f.tailBankV += (err * TB_W - f.tailBankV * TB_Z) * dt;
      f.tailBank += f.tailBankV * dt;
      f.tailBank = clampf(f.tailBank, -0.7f, 0.7f);
    }

    // integrate along the heading (a fish facing the glass moves less across it)
    float vx = f.speed * cosf(f.yaw) * cosf(f.pitch);
    float vy = f.speed * sinf(f.pitch);
    f.x += vx * dt;
    f.y += vy * dt;

    // walls: turn back through the depth axis rather than flipping
    const float minX = f.len * 1.25f + 4.0f;
    if (f.x < minX) {
      f.x = minX;
      if (f.dir != 1) { f.dir = 1; startTurn(f, 1); }
      f.tx = rndf(80, SCR_W - 40);
    }
    if (f.x > SCR_W - minX) {
      f.x = SCR_W - minX;
      if (f.dir != -1) { f.dir = -1; startTurn(f, -1); }
      f.tx = rndf(40, SCR_W - 80);
    }
    // a hunting fish may dip to the sand; the long tail would otherwise keep
    // it out of reach of flakes resting there
    float bot = chasing ? SCR_H - f.len * 0.75f - 2.0f : SCR_H - f.len * 1.34f - 3.0f;
    f.y = clampf(f.y, f.len * 0.95f + 4.0f, bot);

    // tail wag: the free swing is slower now (the tail is a soft veil that
    // undulates slowly rather than flicking)
    float rate = f.freq * (0.55f + 0.55f * f.speed / f.cruise);
    f.phase += dt * 6.2832f * rate;
    if (f.phase > 62.8f) f.phase -= 62.8f;

    // eat when the mouth (or body centre) reaches the flake
    if (chasing) {
      int16_t hx, hy;
      fishPt(f, makePose(f), f.len * 0.46f, 0.0f, &hx, &hy);
      float mdx = food[fi].x - (float)hx, mdy = food[fi].y - (float)hy;
      float cdx = food[fi].x - f.x, cdy = food[fi].y - f.y;
      if (mdx * mdx + mdy * mdy < 81.0f || cdx * cdx + cdy * cdy < 81.0f) {
        markDirty(food[fi].prev);
        food[fi].alive = false;
        f.pause = rndf(0.15f, 0.4f);
        Serial.printf("fish %d ate food %d at %.0f,%.0f\n", i, fi, food[fi].x, food[fi].y);
      }
    }
  }
}

// Jellyfish: slow, soft, and never gets there first. They drift toward the
// nearest flake (pulse by pulse) but at a fraction of a fish's speed, so the
// fish always beat them to it. They never eat.
static void updateJelly(float dt) {
  for (int i = 0; i < N_JELLY; i++) {
    Jelly& j = jelly[i];
    j.pulse += dt * 6.2832f * j.pFreq;
    if (j.pulse > 62.8f) j.pulse -= 62.8f;
    j.phase += dt * 1.1f;

    // slow rotation: the bell may point any direction (head up, sideways,
    // tilted); the target angle changes every so often and the body eases
    // round to it very slowly
    j.retarget -= dt;
    if (j.retarget <= 0) {
      j.retarget = rndf(6.0f, 14.0f);
      j.angleTarget = rndf(-(float)M_PI, (float)M_PI);
    }
    float angErr = wrapAng(j.angleTarget - j.angle);
    const float MAX_TURN = 0.22f;                    // rad/s, slow
    j.angle += clampf(angErr, -MAX_TURN, MAX_TURN) * dt;
    j.angle = wrapAng(j.angle);

    int fi = -1;
    float bestD = 190.0f * 190.0f;
    for (int k = 0; k < MAX_FOOD; k++) {
      if (!food[k].alive || food[k].delay > 0) continue;
      float dx = food[k].x - j.x, dy = food[k].y - j.y;
      float d2 = dx * dx + dy * dy;
      if (d2 < bestD) { bestD = d2; fi = k; }
    }
    bool chasing = (fi >= 0);
    float tx, ty;
    if (chasing) {
      tx = food[fi].x; ty = food[fi].y;
    } else {
      // wander target, kept away from the other jelly and the fish
      float bx = j.tx, by = j.ty;
      float wdx = j.tx - j.x, wdy = j.ty - j.y;
      if (wdx * wdx + wdy * wdy < 100.0f) {
        float bestScore = -1.0f;
        for (int attempt = 0; attempt < 8; attempt++) {
          float cx = rndf(50, SCR_W - 50);
          float cy = rndf(60, 165);
          float md = 1e9f;
          for (int k = 0; k < N_JELLY; k++) {
            if (k == i) continue;
            float dx = jelly[k].x - cx, dy = jelly[k].y - cy;
            float d = sqrtf(dx * dx + dy * dy);
            if (d < md) md = d;
          }
          for (int k = 0; k < N_FISH; k++) {
            float dx = fish[k].x - cx, dy = fish[k].y - cy;
            float d = sqrtf(dx * dx + dy * dy) * 1.2f;
            if (d < md) md = d;
          }
          if (md > bestScore) { bestScore = md; bx = cx; by = cy; }
          if (md >= 120.0f) break;
        }
        j.tx = bx; j.ty = by;
      }
      tx = j.tx; ty = j.ty;
      // personal space: keep clear of the other jelly and of the fish
      for (int k = 0; k < N_JELLY; k++) {
        if (k == i) continue;
        float rx = j.x - jelly[k].x, ry = j.y - jelly[k].y;
        float d2 = rx * rx + ry * ry;
        if (d2 < 85.0f * 85.0f && d2 > 1.0f) {
          float d = sqrtf(d2);
          float w = (85.0f - d) / 85.0f;
          tx += rx / d * w * 60.0f;
          ty += ry / d * w * 45.0f;
        }
      }
      for (int k = 0; k < N_FISH; k++) {
        float rx = j.x - fish[k].x, ry = j.y - fish[k].y;
        float d2 = rx * rx + ry * ry;
        if (d2 < 70.0f * 70.0f && d2 > 1.0f) {
          float d = sqrtf(d2);
          float w = (70.0f - d) / 70.0f;
          tx += rx / d * w * 40.0f;
          ty += ry / d * w * 30.0f;
        }
      }
    }

    // pulse-driven propulsion: each contraction pushes along the bell's
    // "head" direction (the local up axis rotated by j.angle), then the bell
    // sinks slowly while it relaxes; a slow sideways sway is added
    float dx = tx - j.x, dy = ty - j.y;
    float dist = sqrtf(dx * dx + dy * dy);
    float spd = chasing ? 3.4f : 2.2f;      // px/s, far slower than any fish
    float push = fmaxf(sinf(j.pulse), 0.0f);
    push *= push;
    float ca = cosf(j.angle), sa = sinf(j.angle);
    // bell head axis in screen coords: local up (0,-1) rotated by angle
    const float hx = sa, hy = -ca;
    float wx = sinf(gTime * 0.35f + j.phase) * 1.2f;
    float wy = 0.0f;
    // contraction thrusts along the head axis; between pulses the bell sinks
    // slowly back along its tail axis
    wx += hx * 6.5f * push - hx * 2.6f;
    wy += hy * 6.5f * push - hy * 2.6f;
    if (dist > 2.0f) { wx += dx / dist * spd; wy += dy / dist * spd * 0.7f; }
    j.vx += (wx - j.vx) * fminf(1.0f, dt * 0.9f);
    j.vy += (wy - j.vy) * fminf(1.0f, dt * 0.9f);
    j.x += j.vx * dt;
    j.y += j.vy * dt;

    // stay off the glass and above the sand so the tentacles hang free
    const float mx = j.r * 2.4f + 8.0f;
    j.x = clampf(j.x, mx, SCR_W - mx);
    j.y = clampf(j.y, j.r * 2.4f + 8.0f, SCR_H - j.r * 2.4f - 4.0f);

    // when a flake is close, its tentacles sweep over it and it just misses
    if (chasing && bestD < 30.0f * 30.0f && j.tryCool <= 0) {
      j.tryCool = 1.5f;
      Serial.printf("jelly %d reached for food %d but missed\n", i, fi);
    }
    if (j.tryCool > 0) j.tryCool -= dt;
  }
}

static void updateBubbles(float dt) {
  for (int i = 0; i < N_BUBBLES; i++) {
    Bubble& b = bubbles[i];
    b.y -= b.vy * dt;
    b.x += sinf(gTime * 2.0f + b.ph) * 6.0f * dt;
    if (b.y < 6.0f) {
      const Plant& p = plants[esp_random() % N_PLANTS];
      b.x = clampf(p.x + rndf(-8, 8), 10, SCR_W - 10);
      b.y = SAND_Y - 2.0f;
      b.r = rndf(1, 2.4f);
      b.vy = rndf(18, 34);
      b.ph = rndf(0, 6.28f);
    }
  }
}

// ---------------------------------------------------------------- input
static bool btnWasDown = false;
static uint32_t btnDownAt = 0;

static void pollButton() {
  bool down = (digitalRead(FEED_BUTTON) == LOW);
  uint32_t now = millis();
  if (down && !btnWasDown) {
    btnDownAt = now;
  } else if (!down && btnWasDown) {
    if (now - btnDownAt >= 30) spawnFood(rndf(40, SCR_W - 40));
  }
  btnWasDown = down;
}

static char cmdBuf[64];
static int cmdLen = 0;
static bool shotPending = false;

static void sendShot() {
  composeFull();
  Serial.print("SHOTBEGIN\n");
  Serial.flush();
  Serial.write((const uint8_t*)canvas->getBuffer(), (size_t)SCR_W * SCR_H * 2);
  Serial.print("\nSHOTEND\n");
  fullRedraw = true;
}

static void pollConsole() {
  while (Serial.available()) {
    char ch = (char)Serial.read();
    if (ch == '\n' || ch == '\r') {
      if (cmdLen > 0) {
        cmdBuf[cmdLen] = 0;
        cmdLen = 0;
        if (!strncasecmp(cmdBuf, "FEED", 4)) {
          float fx = 160.0f;
          if (cmdBuf[4] == ' ' || cmdBuf[4] == '\t') {
            int v = atoi(cmdBuf + 5);
            if (v > 0) fx = (float)v;
          } else {
            fx = rndf(40, SCR_W - 40);
          }
          spawnFood(fx);
        } else if (!strncasecmp(cmdBuf, "MODE", 4)) {
          dirtyMode = (atoi(cmdBuf + 4) != 0);
          fullRedraw = true;
          Serial.printf("mode: %s\n", dirtyMode ? "dirty-rect" : "full-frame");
        } else if (!strncasecmp(cmdBuf, "SPI", 3)) {
          long mhz = atol(cmdBuf + 3);
          if (mhz >= 20 && mhz <= 80) {
            tft.setSPISpeed((uint32_t)mhz * 1000000UL);
            Serial.printf("spi clock: %ld MHz\n", mhz);
          }
        } else if (!strncasecmp(cmdBuf, "SHOT", 4)) {
          shotPending = true;
        } else if (!strncasecmp(cmdBuf, "HELP", 4)) {
          Serial.println("Commands: FEED [x] | MODE 0|1 | SPI <MHz> | SHOT | press BOOT button to feed");
        } else {
          Serial.printf("unknown command '%s' (HELP)\n", cmdBuf);
        }
      }
    } else if (cmdLen < (int)sizeof(cmdBuf) - 1) {
      cmdBuf[cmdLen++] = ch;
    }
  }
}

// ---------------------------------------------------------------- arduino
void setup() {
  Serial.begin(115200);
  pinMode(FEED_BUTTON, INPUT_PULLUP);
  delay(150);

  pinMode(TFT_BL, OUTPUT);
  digitalWrite(TFT_BL, HIGH);

  SPI.begin(TFT_SCLK, -1, TFT_MOSI, TFT_CS);
  tft.init(TFT_W, TFT_H);
  tft.setSPISpeed(40000000);
  tft.setRotation(1);
  tft.fillScreen(BLACK);

  canvas = new GFXcanvas16(SCR_W, SCR_H);
  if (!canvas || !canvas->getBuffer()) {
    Serial.println("FATAL: canvas alloc failed");
    while (true) delay(1000);
  }
  fb = canvas->getBuffer();
  fastTrigInit();

  initScene();
  Serial.printf("line-aquarium ready (free heap %u KB, largest block %u KB)\n",
                (unsigned)(ESP.getFreeHeap() / 1024),
                (unsigned)(heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT) / 1024));
  Serial.println("FEED [x] or press BOOT to feed; MODE 0 = full-frame, 1 = dirty-rect; SHOT");
}

void loop() {
  static uint32_t last = micros();
  uint32_t now = micros();
  float dt = (now - last) / 1000000.0f;
  last = now;
  if (dt > 0.05f) dt = 0.05f;
  gTime += dt;

  pollConsole();
  pollButton();
  updateFood(dt);
  updateBubbles(dt);
  updateFish(dt);
  updateJelly(dt);
  renderFrame();
  if (shotPending) {
    shotPending = false;
    sendShot();
  }
}
