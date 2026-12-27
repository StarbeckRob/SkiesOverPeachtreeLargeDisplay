// SkyRadar
// Flight radar for the Waveshare ESP32-S3-Touch-LCD-7B (1024x600).
// The scope sits on the right, centered on ZIP 30269, Peachtree City, Georgia.
// A radius sweeps clockwise.
// The left column is the nearest airborne aircraft, in any direction:
// from, to, airline, type, then speed, direction and height.
// Speed is held. Direction and height coast from the last track rate and
// climb rate. Airborne traffic comes from adsb.fi over HTTPS. No API key.
// The fetch runs on the other core. A blip stays put until the beam
// passes it, then it steps forward by dead reckoning.

#include <Adafruit_GFX.h>
#include <ArduinoJson.h>
#include <HTTPClient.h>
#include <WiFi.h>
#include <math.h>
#include "esp_cache.h"
#include "esp_heap_caps.h"
#include "panel.h"
#include "secrets.h"

static constexpr int W = 1024;
static constexpr int H = 600;
static constexpr int SPLIT = 430;
static constexpr int CX = 724;
static constexpr int CY = 312;
static constexpr int RAD = 248;
static constexpr float RANGE_NM = 10.f;
static constexpr double HOME_LAT = 33.393891;
static constexpr double HOME_LON = -84.569301;
static constexpr unsigned long SWEEP_MS = 4000;
static constexpr unsigned long POLL_MS = 20000;
static constexpr int MAX_TARGETS = 40;
static constexpr int LABEL_COUNT = 16;
static constexpr int BODY_CAP = 180000;

static constexpr uint16_t COL_BG = 0x0200;
static constexpr uint16_t COL_RING = 0x05E0;
static constexpr uint16_t COL_TEXT = 0x07E0;
static constexpr uint16_t COL_DIM = 0x03E0;
static constexpr uint16_t COL_SWEEP = 0x07E0;
static constexpr uint16_t COL_HOME = 0xFFE0;
static constexpr uint16_t COL_BLIP = 0x07FF;
static constexpr uint16_t COL_LABEL = 0xFFFF;
static constexpr uint16_t COL_AMBER = 0xFE60;

static const uint16_t TRAIL[] = {
    0x04E0, 0x03E0, 0x02E0, 0x01E0, 0x0160, 0x00E0, 0x0060, 0x0020,
};
static constexpr int TRAIL_N = sizeof(TRAIL) / sizeof(TRAIL[0]);

struct Target {
  float fixEast;
  float fixNorth;
  float dispEast;
  float dispNorth;
  float dist2;
  float track;
  float gsKt;
  uint32_t fixMs;
  uint32_t movedMs;
  int altFt;
  char name[9];
  bool placed;
};

struct Fix {
  float east;
  float north;
  float dist2;
  float track;
  float gsKt;
  uint32_t fixMs;
  int altFt;
  char name[9];
};

enum GetStatus { GET_OK, GET_MISS, GET_ERR };

enum CardHave : uint8_t {
  CF_GS = 1u << 0,
  CF_TRACK = 1u << 1,
  CF_ALT = 1u << 2,
  CF_VS = 1u << 3,
  CF_TRATE = 1u << 4,
};

struct Card {
  bool valid;
  char name[9];
  char flight[10];
  char hex[8];
  char from[28];
  char to[28];
  char airline[28];
  char type[28];
  float lat;
  float lon;
  float distNm;
  float gs;
  float track;
  float trackRate;
  float altFt;
  float vsFpm;
  uint32_t fixMs;
  uint8_t have;
};

static uint16_t *fb = nullptr;
static uint16_t *base = nullptr;
static uint16_t *pix = nullptr;

static void markPixel(int x, int y);

class ScopeGfx : public Adafruit_GFX {
 public:
  ScopeGfx() : Adafruit_GFX(W, H) {}
  void drawPixel(int16_t x, int16_t y, uint16_t color) override {
    if ((uint16_t)x >= W || (uint16_t)y >= H) return;
    pix[(int)y * W + x] = color;
    if (pix == fb) markPixel(x, y);
  }
};

static ScopeGfx gfx;
static Target targets[MAX_TARGETS];
static Target scratch[MAX_TARGETS];
static int targetCount = 0;
static unsigned long lastFixMs = 0;
static bool haveFix = false;
static int lastNetwork = -1;
static char linkText[12] = "SEARCH";
static char lastStatus[48] = "";
static portMUX_TYPE linkMux = portMUX_INITIALIZER_UNLOCKED;
static Fix inbox[MAX_TARGETS];
static int inboxCount = 0;
static bool inboxReady = false;
static portMUX_TYPE inboxMux = portMUX_INITIALIZER_UNLOCKED;
static Card cardInbox;
static bool cardReady = false;
static portMUX_TYPE cardMux = portMUX_INITIALIZER_UNLOCKED;
static Card cardShown;
static bool cardDrawn = false;
static float prevHead = -1.f;
static uint32_t fetchWaitMs = 5000;
static constexpr int SWEEP_RAYS = TRAIL_N + 3;
struct SweepRay {
  float deg;
  uint16_t color;
};
static SweepRay drawnRays[SWEEP_RAYS];
static int drawnRayCount = 0;

static int16_t rowLo[H];
static int16_t rowHi[H];
static uint8_t rowOn[H];

static void markPixel(int x, int y) {
  if ((unsigned)x >= (unsigned)W || (unsigned)y >= (unsigned)H) return;
  if (!rowOn[y]) {
    rowOn[y] = 1;
    rowLo[y] = rowHi[y] = (int16_t)x;
  } else {
    if (x < rowLo[y]) rowLo[y] = (int16_t)x;
    if (x > rowHi[y]) rowHi[y] = (int16_t)x;
  }
}

void paintBase();
void blitBase();
void paintFrame();
void drawRay(float deg, uint16_t color);
void formatStatus(char *line, size_t n);
void paintStatus(const char *line);
bool joinWifi();
bool fetchTraffic();
void copyName(char *dst, const char *flight, const char *reg);
void flushFrame();
void publishLink(const char *text);
void netTask(void *arg);

void fillBuffer(uint16_t color) {
  uint32_t n = (uint32_t)W * H;
  for (uint32_t i = 0; i < n; i++) pix[i] = color;
}

void setup() {
  Serial.begin(115200);
  delay(200);
  Serial.println("[SKY] Skies Over Peachtree");

  base = static_cast<uint16_t *>(
      heap_caps_malloc((size_t)W * H * sizeof(uint16_t), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
  if (base) {
    pix = base;
    paintBase();
    paintCard();
    cardDrawn = true;
    Serial.println("[SKY] scope ready");
  } else {
    Serial.println("[SKY] no static buffer");
  }

  if (!panelStart(&fb)) {
    Serial.println("[SKY] panel failed");
    while (true) delay(1000);
  }
  panelLamp(true);
  if (base) blitBase();
  paintFrame();
  panelLamp(true);
  Serial.println("[SKY] scope on glass");

  WiFi.persistent(false);
  WiFi.mode(WIFI_STA);
  WiFi.setMinSecurity(WIFI_AUTH_WPA2_PSK);
  WiFi.setAutoReconnect(true);
  // Modem sleep wakes the radio every few seconds and stalls the panel bus, so the glass blinks.
  WiFi.setSleep(false);
  WiFi.setTxPower(WIFI_POWER_11dBm);
  if (xTaskCreatePinnedToCore(netTask, "adsb", 20480, nullptr, 1, nullptr, 0) != pdPASS) {
    Serial.println("[SKY] net task failed");
  }
}

void loop() {
  unsigned long frameStart = millis();
  paintFrame();
  unsigned long spent = millis() - frameStart;
  if (spent < 60) delay(60 - spent);
}

void paintBase() {
  fillBuffer(COL_BG);
  gfx.setTextWrap(false);
  gfx.drawCircle(CX, CY, RAD, COL_TEXT);
  for (int nm = 2; nm <= 8; nm += 2) {
    int rr = (int)lroundf(nm / RANGE_NM * RAD);
    gfx.drawCircle(CX, CY, rr, COL_RING);
    gfx.setTextSize(1);
    gfx.setTextColor(COL_DIM);
    gfx.setCursor(CX + rr + 4, CY - 4);
    gfx.print(nm);
  }
  for (int deg = 0; deg < 360; deg += 30) {
    float r = deg * DEG_TO_RAD;
    float s = sinf(r);
    float c = cosf(r);
    int x1 = CX + (int)lroundf(s * (RAD - 10));
    int y1 = CY - (int)lroundf(c * (RAD - 10));
    int x2 = CX + (int)lroundf(s * (RAD - 1));
    int y2 = CY - (int)lroundf(c * (RAD - 1));
    gfx.drawLine(x1, y1, x2, y2, COL_TEXT);
  }
  gfx.drawLine(CX - RAD, CY, CX + RAD, CY, COL_RING);
  gfx.drawLine(CX, CY - RAD, CX, CY + RAD, COL_RING);

  gfx.setTextSize(2);
  gfx.setTextColor(COL_TEXT);
  gfx.setCursor(CX - 3, CY - RAD + 8);
  gfx.print("N");
  gfx.setCursor(CX + RAD - 16, CY - 8);
  gfx.print("E");
  gfx.setCursor(CX - 3, CY + RAD - 24);
  gfx.print("S");
  gfx.setCursor(CX - RAD + 6, CY - 8);
  gfx.print("W");

  gfx.setTextSize(2);
  gfx.setTextColor(COL_TEXT);
  gfx.setCursor(CX - 54, 14);
  gfx.print("SKYRADAR");
  gfx.setCursor(CX + RAD - 78, 14);
  gfx.print("10 NM");
  gfx.drawFastVLine(SPLIT, 8, H - 16, COL_RING);

  gfx.fillCircle(CX, CY, 4, COL_HOME);
  gfx.drawLine(CX - 14, CY, CX + 14, CY, COL_HOME);
  gfx.drawLine(CX, CY - 14, CX, CY + 14, COL_HOME);
  gfx.drawRect(0, 0, W, H, COL_TEXT);
  gfx.drawRect(2, 2, W - 4, H - 4, COL_TEXT);
  gfx.drawRect(4, 4, W - 8, H - 8, COL_TEXT);

  gfx.setTextSize(2);
  gfx.setTextColor(COL_TEXT);
  gfx.setCursor(18, H - 28);
  gfx.print("KirkgateVibe");
}

static float wrapDeg(float deg) {
  while (deg < 0.f) deg += 360.f;
  while (deg >= 360.f) deg -= 360.f;
  return deg;
}

void drawRay(float deg, uint16_t color) {
  float r = deg * DEG_TO_RAD;
  int x2 = CX + (int)lroundf(sinf(r) * (RAD - 2));
  int y2 = CY - (int)lroundf(cosf(r) * (RAD - 2));
  gfx.drawLine(CX, CY, x2, y2, color);
}

void rayEnds(float deg, int *x2, int *y2) {
  float r = deg * DEG_TO_RAD;
  *x2 = CX + (int)lroundf(sinf(r) * (RAD - 2));
  *y2 = CY - (int)lroundf(cosf(r) * (RAD - 2));
}

// Same pixel walk as Adafruit_GFX::drawLine, so a restored ray covers the one that was drawn.
void restoreLine(int x0, int y0, int x1, int y1) {
  bool steep = abs(y1 - y0) > abs(x1 - x0);
  if (steep) {
    int t = x0;
    x0 = y0;
    y0 = t;
    t = x1;
    x1 = y1;
    y1 = t;
  }
  if (x0 > x1) {
    int t = x0;
    x0 = x1;
    x1 = t;
    t = y0;
    y0 = y1;
    y1 = t;
  }
  int dx = x1 - x0;
  int dy = abs(y1 - y0);
  int err = dx / 2;
  int ystep = (y0 < y1) ? 1 : -1;
  for (; x0 <= x1; x0++) {
    int px = steep ? y0 : x0;
    int py = steep ? x0 : y0;
    if ((unsigned)px < (unsigned)W && (unsigned)py < (unsigned)H) {
      fb[py * W + px] = base[py * W + px];
      markPixel(px, py);
    }
    err -= dy;
    if (err < 0) {
      y0 += ystep;
      err += dx;
    }
  }
}

void restoreRay(float deg) {
  int x2, y2;
  rayEnds(deg, &x2, &y2);
  restoreLine(CX, CY, x2, y2);
}

void restoreRect(int x, int y, int w, int h) {
  for (int yy = y; yy < y + h; yy++) {
    if ((unsigned)yy >= (unsigned)H) continue;
    for (int xx = x; xx < x + w; xx++) {
      if ((unsigned)xx >= (unsigned)W) continue;
      fb[yy * W + xx] = base[yy * W + xx];
      markPixel(xx, yy);
    }
  }
}

void blitBase() {
  const uint32_t flags = ESP_CACHE_MSYNC_FLAG_DIR_C2M | ESP_CACHE_MSYNC_FLAG_UNALIGNED;
  const int band = 4;
  for (int y = 0; y < H; y += band) {
    int rows = (y + band <= H) ? band : (H - y);
    volatile uint16_t *dst = fb + (size_t)y * W;
    const uint16_t *src = base + (size_t)y * W;
    uint32_t n = (uint32_t)rows * W;
    for (uint32_t i = 0; i < n; i++) dst[i] = src[i];
    esp_cache_msync(&fb[(size_t)y * W], n * sizeof(uint16_t), flags);
    delay(2);
  }
}

// The left column is not on the scan buffer while it is drawn. A single flush of
// those rows stalls PSRAM and the glass stays black, so the copy goes out in short bands.
static void copyColumn(int y0, int y1) {
  const uint32_t flags = ESP_CACHE_MSYNC_FLAG_DIR_C2M | ESP_CACHE_MSYNC_FLAG_UNALIGNED;
  if (y0 < 0) y0 = 0;
  if (y1 > H) y1 = H;
  for (int y = y0; y < y1; y++) {
    volatile uint16_t *dst = fb + (size_t)y * W;
    const uint16_t *src = base + (size_t)y * W;
    for (int x = 0; x < SPLIT; x++) dst[x] = src[x];
    esp_cache_msync(&fb[(size_t)y * W], (size_t)SPLIT * sizeof(uint16_t), flags);
    if ((y & 3) == 3) delay(2);
  }
}

void flushDirty() {
  // Write back only the changed pixels on each row. A band that spans whole rows
  // saturates PSRAM and the glass stays black. A short pause lets the scan catch up
  // when the beam is vertical, so a dropped line does not jump the picture.
  const uint32_t flags = ESP_CACHE_MSYNC_FLAG_DIR_C2M | ESP_CACHE_MSYNC_FLAG_UNALIGNED;
  int flushed = 0;
  for (int y = 0; y < H; y++) {
    if (!rowOn[y]) continue;
    int x0 = rowLo[y] & ~31;
    int x1 = rowHi[y] | 31;
    if (x0 < 0) x0 = 0;
    if (x1 >= W) x1 = W - 1;
    esp_cache_msync(&fb[y * W + x0], (size_t)(x1 - x0 + 1) * sizeof(uint16_t), flags);
    rowOn[y] = 0;
    if (++flushed >= 8) {
      flushed = 0;
      delay(1);
    }
  }
}

void buildSweep(float head, SweepRay *out, int *count) {
  int c = 0;
  for (int i = TRAIL_N - 1; i >= 0; i--) {
    out[c].deg = wrapDeg(head - (float)((i + 1) * 4));
    out[c].color = TRAIL[i];
    c++;
  }
  const float beam[3] = {-0.8f, 0.f, 0.8f};
  for (float extra : beam) {
    out[c].deg = wrapDeg(head + extra);
    out[c].color = COL_SWEEP;
    c++;
  }
  *count = c;
}

void drawHome() {
  gfx.fillCircle(CX, CY, 4, COL_HOME);
  gfx.drawLine(CX - 14, CY, CX + 14, CY, COL_HOME);
  gfx.drawLine(CX, CY - 14, CX, CY + 14, COL_HOME);
}

bool scopePoint(const Target &t, int *x, int *y) {
  int xx = CX + (int)lroundf(t.dispEast / RANGE_NM * RAD);
  int yy = CY - (int)lroundf(t.dispNorth / RANGE_NM * RAD);
  int dx = xx - CX;
  int dy = yy - CY;
  if (dx * dx + dy * dy > (RAD - 6) * (RAD - 6)) return false;
  *x = xx;
  *y = yy;
  return true;
}

void restoreTarget(const Target &t) {
  int x, y;
  if (!scopePoint(t, &x, &y)) return;
  int chars = 0;
  while (t.name[chars] && chars < 8) chars++;
  int textW = chars * 6 + 8;
  if (textW < 16) textW = 16;
  int left = (x + 6 > W - 72) ? x - (textW + 18) : x - 18;
  restoreRect(left, y - 14, textW + 36, 30);
}

void drawTraffic() {
  int labeled = 0;
  for (int i = 0; i < targetCount; i++) {
    const Target &t = targets[i];
    if (!t.placed) continue;
    int x, y;
    if (!scopePoint(t, &x, &y)) continue;
    if (t.track >= 0.f) {
      float r = t.track * DEG_TO_RAD;
      int hx = x + (int)lroundf(sinf(r) * 14);
      int hy = y - (int)lroundf(cosf(r) * 14);
      gfx.drawLine(x, y, hx, hy, COL_AMBER);
    }
    if (cardShown.valid && strcmp(t.name, cardShown.name) == 0) {
      gfx.drawCircle(x, y, 9, COL_AMBER);
    }
    gfx.fillCircle(x, y, 4, COL_BLIP);
    if (labeled >= LABEL_COUNT || t.name[0] == 0) continue;
    labeled++;
    int tx = x + 6;
    int ty = y - 8;
    if (tx > W - 72) tx = x - 70;
    if (ty < 8) ty = y + 8;
    gfx.setTextSize(1);
    gfx.setTextColor(COL_LABEL);
    gfx.setCursor(tx, ty);
    gfx.print(t.name);
    if (t.altFt >= 0) {
      char alt[8];
      if (t.altFt >= 18000) snprintf(alt, sizeof(alt), "FL%03d", t.altFt / 100);
      else snprintf(alt, sizeof(alt), "%d", t.altFt);
      gfx.setTextColor(COL_DIM);
      gfx.setCursor(tx, ty + 9);
      gfx.print(alt);
    }
  }
}

void formatStatus(char *line, size_t n) {
  char link[12];
  portENTER_CRITICAL(&linkMux);
  memcpy(link, linkText, sizeof(link));
  portEXIT_CRITICAL(&linkMux);
  int visible = 0;
  for (int i = 0; i < targetCount; i++) {
    if (targets[i].placed) visible++;
  }
  // No ticking seconds here. A changing line restores a wide strip and the glass blinks.
  if (haveFix) snprintf(line, n, "AIR %02d  %s", visible, link);
  else snprintf(line, n, "AIR --  %s", link);
}

static constexpr int STATUS_X = 196;

void paintStatus(const char *line) {
  gfx.setTextSize(2);
  gfx.setTextColor(COL_TEXT);
  gfx.setCursor(STATUS_X, H - 28);
  gfx.print(line);
}

static constexpr int CARD_VAL_X = 150;
static constexpr int CARD_NAME_Y = 202;
static constexpr int CARD_FROM_Y = 242;
static constexpr int CARD_LINE = 22;
static constexpr int CARD_SPEED_Y = 340;
static constexpr int CARD_DIR_Y = 362;
static constexpr int CARD_ALT_Y = 384;

static char shownGs[16];
static char shownDir[16];
static char shownAlt[16];

static void coastNow(const Card &c, float *gs, float *dir, float *alt) {
  // Ground speed has no acceleration in the feed, so it is held.
  // Track rate and climb rate carry direction and height forward.
  float sec = 0.f;
  uint32_t now = millis();
  if (c.fixMs != 0 && now >= c.fixMs) sec = (now - c.fixMs) / 1000.f;
  if (sec > 45.f) sec = 45.f;
  *gs = (c.have & CF_GS) ? c.gs : 0.f;
  *dir = (c.have & CF_TRACK) ? c.track : 0.f;
  if ((c.have & CF_TRACK) && (c.have & CF_TRATE)) *dir += c.trackRate * sec;
  while (*dir < 0.f) *dir += 360.f;
  while (*dir >= 360.f) *dir -= 360.f;
  *alt = (c.have & CF_ALT) ? c.altFt : 0.f;
  if (c.have & CF_VS) *alt += c.vsFpm * (sec / 60.f);
  if (*alt < 0.f) *alt = 0.f;
  if (*alt > 60000.f) *alt = 60000.f;
}

static void formatCoast(const Card &c, char *gs, char *dir, char *alt) {
  float g = 0.f;
  float d = 0.f;
  float a = 0.f;
  coastNow(c, &g, &d, &a);
  if (c.have & CF_GS) snprintf(gs, 16, "%.0f KT", g);
  else snprintf(gs, 16, "--");
  if (c.have & CF_TRACK) {
    int deg = (int)lroundf(d);
    deg %= 360;
    if (deg < 0) deg += 360;
    snprintf(dir, 16, "%03d", deg);
  } else {
    snprintf(dir, 16, "--");
  }
  if (c.have & CF_ALT) snprintf(alt, 16, "%.0f FT", a);
  else snprintf(alt, 16, "--");
}

static void cardLine(const char *label, const char *value, int y) {
  gfx.setTextSize(2);
  gfx.setTextColor(COL_DIM);
  gfx.setCursor(18, y);
  gfx.print(label);
  gfx.setTextColor(COL_LABEL);
  gfx.setCursor(CARD_VAL_X, y);
  gfx.print(value[0] ? value : "--");
}

static void blankValues(int y0, int y1) {
  if (y0 < 0) y0 = 0;
  if (y1 > H) y1 = H;
  for (int y = y0; y < y1; y++) {
    uint16_t *row = pix + (size_t)y * W;
    for (int x = CARD_VAL_X; x < SPLIT - 4; x++) row[x] = COL_BG;
  }
}

void paintCard() {
  gfx.setTextWrap(false);
  gfx.setTextSize(2);
  gfx.setTextColor(COL_TEXT);
  gfx.setCursor(18, 14);
  gfx.print("Skies Over Peachtree");
  if (!cardShown.valid) {
    gfx.setTextColor(COL_DIM);
    gfx.setCursor(18, CARD_NAME_Y);
    gfx.print("NO AIRCRAFT");
    gfx.setCursor(18, CARD_NAME_Y + 22);
    gfx.print("WITHIN 10 NM");
    shownGs[0] = shownDir[0] = shownAlt[0] = 0;
    return;
  }

  gfx.setTextSize(3);
  gfx.setTextColor(COL_LABEL);
  gfx.setCursor(18, CARD_NAME_Y);
  gfx.print(cardShown.flight[0] ? cardShown.flight : cardShown.name);

  cardLine("FROM", cardShown.from, CARD_FROM_Y);
  cardLine("TO", cardShown.to, CARD_FROM_Y + CARD_LINE);
  cardLine("AIRLINE", cardShown.airline, CARD_FROM_Y + CARD_LINE * 2);
  cardLine("TYPE", cardShown.type, CARD_FROM_Y + CARD_LINE * 3);
  formatCoast(cardShown, shownGs, shownDir, shownAlt);
  cardLine("SPEED", shownGs, CARD_SPEED_Y);
  cardLine("DIRECTION", shownDir, CARD_DIR_Y);
  cardLine("HEIGHT", shownAlt, CARD_ALT_Y);
}

void refreshCard() {
  Card next;
  bool ready = false;
  portENTER_CRITICAL(&cardMux);
  if (cardReady) {
    next = cardInbox;
    cardReady = false;
    ready = true;
  }
  portEXIT_CRITICAL(&cardMux);
  if (ready) {
    bool textChanged = !cardDrawn || next.valid != cardShown.valid ||
                       strcmp(next.name, cardShown.name) != 0 ||
                       strcmp(next.flight, cardShown.flight) != 0 ||
                       strcmp(next.from, cardShown.from) != 0 ||
                       strcmp(next.to, cardShown.to) != 0 ||
                       strcmp(next.airline, cardShown.airline) != 0 ||
                       strcmp(next.type, cardShown.type) != 0;
    if (textChanged) {
      cardShown = next;
      cardDrawn = false;
    } else {
      cardShown.gs = next.gs;
      cardShown.track = next.track;
      cardShown.trackRate = next.trackRate;
      cardShown.altFt = next.altFt;
      cardShown.vsFpm = next.vsFpm;
      cardShown.fixMs = next.fixMs;
      cardShown.have = next.have;
    }
  }
  if (cardDrawn) return;
  uint16_t *saved = pix;
  pix = base ? base : fb;
  if (base) {
    // Only the title and the detail block. A full-column write stalls the
    // scan and the glass sits on the last frame.
    for (int band = 0; band < 2; band++) {
      int y0 = band == 0 ? 8 : CARD_NAME_Y - 8;
      int y1 = band == 0 ? 36 : CARD_ALT_Y + 20;
      for (int y = y0; y < y1 && y < H; y++) {
        uint16_t *row = base + (size_t)y * W;
        for (int x = 12; x < SPLIT - 4; x++) row[x] = COL_BG;
      }
    }
  }
  paintCard();
  pix = saved;
  cardDrawn = true;
  if (base && fb) {
    copyColumn(8, 36);
    copyColumn(CARD_NAME_Y - 8, CARD_ALT_Y + 20);
  }
}

// The three coasting numbers change between polls. Copying the whole column
// each time saturates PSRAM, so only that short band is written back.
static void refreshMotion() {
  if (!cardDrawn || !cardShown.valid || !base || !fb) return;
  static uint32_t lastMs = 0;
  uint32_t now = millis();
  if (lastMs != 0 && now - lastMs < 1000) return;
  char gs[16];
  char dir[16];
  char alt[16];
  formatCoast(cardShown, gs, dir, alt);
  if (strcmp(gs, shownGs) == 0 && strcmp(dir, shownDir) == 0 && strcmp(alt, shownAlt) == 0) {
    lastMs = now;
    return;
  }
  uint16_t *saved = pix;
  pix = base;
  blankValues(CARD_SPEED_Y, CARD_ALT_Y + 16);
  cardLine("SPEED", gs, CARD_SPEED_Y);
  cardLine("DIRECTION", dir, CARD_DIR_Y);
  cardLine("HEIGHT", alt, CARD_ALT_Y);
  memcpy(shownGs, gs, sizeof(shownGs));
  memcpy(shownDir, dir, sizeof(shownDir));
  memcpy(shownAlt, alt, sizeof(shownAlt));
  pix = saved;
  copyColumn(CARD_SPEED_Y, CARD_ALT_Y + 16);
  lastMs = now;
}

void publishLink(const char *text) {
  portENTER_CRITICAL(&linkMux);
  strncpy(linkText, text, sizeof(linkText) - 1);
  linkText[sizeof(linkText) - 1] = 0;
  portEXIT_CRITICAL(&linkMux);
}

static bool nameEq(const char *a, const char *b) {
  return a[0] != 0 && strcmp(a, b) == 0;
}

static void placeContact(Target *t) {
  // One beam pass moves a blip by a short step on the glass, not across the scope.
  const float maxNm = 0.4f;
  if (!t->placed) {
    t->dispEast = t->fixEast;
    t->dispNorth = t->fixNorth;
    t->dist2 = t->dispEast * t->dispEast + t->dispNorth * t->dispNorth;
    t->placed = true;
    t->movedMs = millis();
    return;
  }
  restoreTarget(*t);
  uint32_t now = millis();
  float hours = (float)(now - t->movedMs) / 3600000.f;
  float sweepH = (float)SWEEP_MS / 3600000.f * 1.25f;
  if (hours < 0.f) hours = 0.f;
  if (hours > sweepH) hours = sweepH;
  float east = t->dispEast;
  float north = t->dispNorth;
  if (t->gsKt > 0.f && t->gsKt < 700.f && t->track >= 0.f) {
    float r = t->track * DEG_TO_RAD;
    east += t->gsKt * sinf(r) * hours;
    north += t->gsKt * cosf(r) * hours;
  }
  east += (t->fixEast - east) * 0.25f;
  north += (t->fixNorth - north) * 0.25f;
  float mx = east - t->dispEast;
  float my = north - t->dispNorth;
  float dist = sqrtf(mx * mx + my * my);
  if (dist > maxNm) {
    float k = maxNm / dist;
    east = t->dispEast + mx * k;
    north = t->dispNorth + my * k;
  }
  t->dispEast = east;
  t->dispNorth = north;
  t->dist2 = east * east + north * north;
  t->movedMs = now;
}

static float contactBearing(const Target &t) {
  float east = t.placed ? t.dispEast : t.fixEast;
  float north = t.placed ? t.dispNorth : t.fixNorth;
  if (east * east + north * north < 0.0004f) return -1.f;
  float deg = atan2f(east, north) * (180.f / (float)PI);
  if (deg < 0.f) deg += 360.f;
  return deg;
}

static bool beamPassed(float from, float to, float bearing) {
  if (bearing < 0.f) return false;
  if (to >= from) return bearing > from && bearing <= to;
  return bearing > from || bearing <= to;
}

static void applyFixes(const Fix *fresh, int n) {
  for (int i = 0; i < targetCount; i++) {
    if (!targets[i].placed) continue;
    bool keep = false;
    for (int j = 0; j < n; j++) {
      if (nameEq(targets[i].name, fresh[j].name)) {
        keep = true;
        break;
      }
    }
    if (!keep) restoreTarget(targets[i]);
  }

  int built = 0;
  for (int j = 0; j < n && built < MAX_TARGETS; j++) {
    Target t = {};
    t.fixEast = fresh[j].east;
    t.fixNorth = fresh[j].north;
    t.dispEast = fresh[j].east;
    t.dispNorth = fresh[j].north;
    t.dist2 = fresh[j].dist2;
    t.track = fresh[j].track;
    t.gsKt = fresh[j].gsKt;
    t.fixMs = fresh[j].fixMs;
    t.altFt = fresh[j].altFt;
    memcpy(t.name, fresh[j].name, sizeof(t.name));
    for (int i = 0; i < targetCount; i++) {
      if (!nameEq(t.name, targets[i].name)) continue;
      t.dispEast = targets[i].dispEast;
      t.dispNorth = targets[i].dispNorth;
      t.placed = targets[i].placed;
      t.movedMs = targets[i].movedMs;
      break;
    }
    scratch[built++] = t;
  }
  if (built > 0) memcpy(targets, scratch, sizeof(Target) * (size_t)built);
  targetCount = built;
  haveFix = true;
  lastFixMs = millis();
}

void takeFixes() {
  static Fix batch[MAX_TARGETS];
  int n = 0;
  bool ready = false;
  portENTER_CRITICAL(&inboxMux);
  if (inboxReady) {
    n = inboxCount;
    if (n > MAX_TARGETS) n = MAX_TARGETS;
    if (n > 0) memcpy(batch, inbox, sizeof(Fix) * (size_t)n);
    inboxReady = false;
    ready = true;
  }
  portEXIT_CRITICAL(&inboxMux);
  if (ready) applyFixes(batch, n);
}

void stepContacts(float head) {
  if (prevHead < 0.f) {
    prevHead = head;
    return;
  }
  for (int i = 0; i < targetCount; i++) {
    if (!beamPassed(prevHead, head, contactBearing(targets[i]))) continue;
    placeContact(&targets[i]);
  }
  prevHead = head;
}

void paintFrame() {
  if (!fb) return;

  float head = fmodf((millis() % SWEEP_MS) * 360.f / SWEEP_MS, 360.f);
  SweepRay rays[SWEEP_RAYS];
  int rayCount = 0;
  buildSweep(head, rays, &rayCount);
  pix = fb;
  takeFixes();
  stepContacts(head);
  refreshCard();
  refreshMotion();

  if (!base) {
    paintBase();
    paintCard();
    for (int i = 0; i < rayCount; i++) drawRay(rays[i].deg, rays[i].color);
    drawHome();
    drawTraffic();
    char status[48];
    formatStatus(status, sizeof(status));
    paintStatus(status);
    flushFrame();
    return;
  }

  char status[48];
  formatStatus(status, sizeof(status));
  bool statusChanged = strcmp(status, lastStatus) != 0;
  if (drawnRayCount > 0) {
    for (int i = 0; i < drawnRayCount; i++) restoreRay(drawnRays[i].deg);
    if (statusChanged) restoreRect(STATUS_X - 4, H - 36, 200, 28);
  }

  for (int i = 0; i < rayCount; i++) drawRay(rays[i].deg, rays[i].color);
  drawHome();
  drawTraffic();
  if (statusChanged || drawnRayCount == 0) paintStatus(status);
  if (statusChanged) memcpy(lastStatus, status, sizeof(lastStatus));
  flushDirty();

  for (int i = 0; i < rayCount; i++) drawnRays[i] = rays[i];
  drawnRayCount = rayCount;
}


void flushFrame() {
  esp_cache_msync(fb, (size_t)W * H * sizeof(uint16_t),
                  ESP_CACHE_MSYNC_FLAG_DIR_C2M | ESP_CACHE_MSYNC_FLAG_UNALIGNED);
}

bool tryJoin(int i) {
  Serial.print("[WIFI] joining ");
  Serial.println(knownNetworks[i].ssid);
  WiFi.disconnect(false, false);
  delay(50);
  WiFi.begin(knownNetworks[i].ssid, knownNetworks[i].pass);
  unsigned long start = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - start < 12000) delay(200);
  if (WiFi.status() == WL_CONNECTED) {
    lastNetwork = i;
    WiFi.setSleep(false);
    WiFi.setTxPower(WIFI_POWER_11dBm);
    Serial.print("[WIFI] connected ");
    Serial.println(knownNetworks[i].ssid);
    return true;
  }
  return false;
}

bool joinWifi() {
  if (WiFi.status() == WL_CONNECTED) return true;
  WiFi.mode(WIFI_STA);
  WiFi.setMinSecurity(WIFI_AUTH_WPA2_PSK);
  if (lastNetwork >= 0 && lastNetwork < NUM_NETWORKS && tryJoin(lastNetwork)) return true;
  for (int i = 0; i < NUM_NETWORKS; i++) {
    if (i == lastNetwork) continue;
    if (tryJoin(i)) return true;
  }
  Serial.println("[WIFI] join failed");
  return false;
}

void copyName(char *dst, const char *flight, const char *reg) {
  const char *src = flight;
  if (!src || src[0] == 0 || src[0] == '@') src = reg;
  if (!src) src = "";
  int j = 0;
  for (int i = 0; src[i] && j < 8; i++) {
    char c = src[i];
    if (c == ' ') break;
    if (c >= 'a' && c <= 'z') c = (char)(c - 32);
    dst[j++] = c;
  }
  dst[j] = 0;
}

void keepFix(Fix *list, int *count, const Fix &t) {
  if (*count < MAX_TARGETS) {
    list[(*count)++] = t;
    return;
  }
  int far = 0;
  for (int i = 1; i < *count; i++) {
    if (list[i].dist2 > list[far].dist2) far = i;
  }
  if (t.dist2 < list[far].dist2) list[far] = t;
}

void sortFixes(Fix *list, int count) {
  for (int i = 1; i < count; i++) {
    Fix key = list[i];
    int j = i - 1;
    while (j >= 0 && list[j].dist2 > key.dist2) {
      list[j + 1] = list[j];
      j--;
    }
    list[j + 1] = key;
  }
}

void publishCard(const Card &card) {
  portENTER_CRITICAL(&cardMux);
  cardInbox = card;
  cardReady = true;
  portEXIT_CRITICAL(&cardMux);
}

void publishFixes(const Fix *list, int count) {
  if (count > MAX_TARGETS) count = MAX_TARGETS;
  portENTER_CRITICAL(&inboxMux);
  if (count > 0) memcpy(inbox, list, sizeof(Fix) * (size_t)count);
  inboxCount = count;
  inboxReady = true;
  portEXIT_CRITICAL(&inboxMux);
}

class BufStream : public Stream {
 public:
  BufStream(uint8_t *b, size_t c) : buf(b), cap(c), n(0) {}
  int available() override { return 0; }
  int read() override { return -1; }
  int peek() override { return -1; }
  void flush() override {}
  size_t write(uint8_t c) override { return write(&c, 1); }
  size_t write(const uint8_t *data, size_t size) override {
    if (n + size >= cap) size = cap - 1 - n;
    if (size == 0) return 0;
    memcpy(buf + n, data, size);
    n += size;
    since += size;
    // Leave the PSRAM bus for the panel between chunks, or the glass blinks mid-fetch.
    if (since >= 512) {
      since = 0;
      vTaskDelay(pdMS_TO_TICKS(2));
    }
    return size;
  }
  size_t length() const { return n; }

 private:
  uint8_t *buf;
  size_t cap;
  size_t n;
  size_t since = 0;
};

static bool readNum(JsonVariant v, float *out) {
  if (v.isNull() || v.is<const char *>()) return false;
  *out = v.as<float>();
  return true;
}

static void copyWords(char *dst, size_t n, JsonVariant v) {
  dst[0] = 0;
  if (n == 0 || !v.is<const char *>()) return;
  const char *src = v.as<const char *>();
  if (!src) return;
  while (*src == ' ') src++;
  size_t i = 0;
  for (; *src && i + 1 < n; src++) {
    if (*src == ' ' && (i == 0 || dst[i - 1] == ' ')) continue;
    dst[i++] = *src;
  }
  while (i > 0 && dst[i - 1] == ' ') i--;
  dst[i] = 0;
}

static void copyToken(char *dst, size_t n, JsonVariant v) {
  dst[0] = 0;
  if (!v.is<const char *>()) return;
  const char *src = v.as<const char *>();
  if (!src) return;
  while (*src == ' ') src++;
  size_t i = 0;
  for (; *src && *src != ' ' && i + 1 < n; src++) {
    char c = *src;
    if (c >= 'a' && c <= 'z') c = (char)(c - 32);
    dst[i++] = c;
  }
  dst[i] = 0;
}

struct AirlineName {
  char code[4];
  const char *name;
};

static const AirlineName AIRLINES[] = {
    {"BAW", "British Airways"}, {"SHT", "British Airways"}, {"CFE", "BA CityFlyer"},
    {"EZY", "easyJet"},         {"EJU", "easyJet"},         {"EZS", "easyJet"},
    {"RYR", "Ryanair"},         {"RUK", "Ryanair"},         {"EXS", "Jet2"},
    {"TOM", "TUI"},             {"LOG", "Loganair"},        {"VIR", "Virgin Atlantic"},
    {"AFR", "Air France"},      {"KLM", "KLM"},             {"DLH", "Lufthansa"},
    {"EWG", "Eurowings"},       {"SWR", "Swiss"},           {"AUA", "Austrian"},
    {"BEL", "Brussels"},        {"SAS", "SAS"},             {"FIN", "Finnair"},
    {"NAX", "Norwegian"},       {"NOZ", "Norwegian"},       {"WZZ", "Wizz Air"},
    {"WUK", "Wizz Air"},        {"VLG", "Vueling"},         {"IBE", "Iberia"},
    {"TAP", "TAP"},             {"AAL", "American"},        {"UAL", "United"},
    {"DAL", "Delta"},           {"SIA", "Singapore"},       {"UAE", "Emirates"},
    {"QTR", "Qatar"},           {"ETD", "Etihad"},          {"THY", "Turkish"},
    {"AEE", "Aegean"},          {"EIN", "Aer Lingus"},      {"ICE", "Icelandair"},
    {"NJE", "NetJets"},         {"PGT", "Pegasus"},         {"TRA", "Transavia"},
    {"TVF", "Transavia"},       {"LOT", "LOT"},             {"QFA", "Qantas"},
    {"ANZ", "Air New Zealand"}, {"ACA", "Air Canada"},      {"CPA", "Cathay Pacific"},
    {"ETH", "Ethiopian"},       {"MSR", "EgyptAir"},        {"RAM", "Royal Air Maroc"},
    {"AFL", "Aeroflot"},        {"BER", "Flybe"},
};

static const char *airlineName(const char *code) {
  for (const AirlineName &row : AIRLINES) {
    if (strcmp(row.code, code) == 0) return row.name;
  }
  return nullptr;
}

static void clipText(char *s, size_t maxChars) {
  size_t n = 0;
  while (s[n] && n < maxChars) n++;
  s[n] = 0;
}

static void applyAirline(Card *card, const char *code) {
  if (!code || strlen(code) < 3) return;
  if (code[0] < 'A' || code[0] > 'Z' || code[1] < 'A' || code[1] > 'Z' ||
      code[2] < 'A' || code[2] > 'Z') {
    return;
  }
  char key[4] = {code[0], code[1], code[2], 0};
  const char *name = airlineName(key);
  if (name) snprintf(card->airline, sizeof(card->airline), "%s", name);
  else if (!card->airline[0] && strcmp(key, "BAT") != 0) {
    snprintf(card->airline, sizeof(card->airline), "%s", key);
  }
  clipText(card->airline, 22);
}

static char cachedFlight[10];
static char cachedFrom[28];
static char cachedTo[28];
static char cachedAirline[28];
static bool routeCached = false;
static char cachedHex[8];
static char cachedType[28];
static bool typeCached = false;

static GetStatus httpGet(const char *url, uint8_t *body, size_t cap, size_t *outLen) {
  HTTPClient http;
  http.useBuiltinCACertBundle();
  http.setTimeout(6000);
  http.setConnectTimeout(4000);
  http.setFollowRedirects(HTTPC_STRICT_FOLLOW_REDIRECTS);
  if (!http.begin(url)) return GET_ERR;
  int code = http.GET();
  if (code == 404 || code == 400) {
    http.end();
    return GET_MISS;
  }
  if (code != 200) {
    http.end();
    return GET_ERR;
  }
  BufStream sink(body, cap);
  int wrote = http.writeToStream(&sink);
  http.end();
  if (wrote <= 0 || sink.length() == 0) return GET_ERR;
  *outLen = sink.length();
  return GET_OK;
}

static bool callsignOk(const char *s) {
  int n = 0;
  for (; s[n]; n++) {
    char c = s[n];
    bool ok = (c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9');
    if (!ok || n >= 8) return false;
  }
  return n >= 2;
}

static float segDistNm(float lat, float lon, float alat, float alon, float blat, float blon) {
  float cosL = cosf(lat * DEG_TO_RAD);
  float ax = (alon - lon) * 60.f * cosL;
  float ay = (alat - lat) * 60.f;
  float bx = (blon - lon) * 60.f * cosL;
  float by = (blat - lat) * 60.f;
  float vx = bx - ax;
  float vy = by - ay;
  float len2 = vx * vx + vy * vy;
  float t = 0.f;
  if (len2 > 1.f) {
    t = -(ax * vx + ay * vy) / len2;
    if (t < 0.f) t = 0.f;
    if (t > 1.f) t = 1.f;
  }
  float px = ax + vx * t;
  float py = ay + vy * t;
  return sqrtf(px * px + py * py);
}

static void rememberRoute(const Card &card) {
  snprintf(cachedFlight, sizeof(cachedFlight), "%s", card.flight);
  snprintf(cachedFrom, sizeof(cachedFrom), "%s", card.from);
  snprintf(cachedTo, sizeof(cachedTo), "%s", card.to);
  snprintf(cachedAirline, sizeof(cachedAirline), "%s", card.airline);
  routeCached = true;
}

static void applyCachedRoute(Card *card) {
  if (!routeCached || strcmp(cachedFlight, card->flight) != 0) return;
  snprintf(card->from, sizeof(card->from), "%s", cachedFrom);
  snprintf(card->to, sizeof(card->to), "%s", cachedTo);
  if (cachedAirline[0]) snprintf(card->airline, sizeof(card->airline), "%s", cachedAirline);
}

static bool fetchRoute(Card *card) {
  if (!callsignOk(card->flight)) return false;
  if (routeCached && strcmp(cachedFlight, card->flight) == 0) return false;
  char url[96];
  snprintf(url, sizeof(url), "https://vrs-standing-data.adsb.lol/routes/%c%c/%s.json",
           card->flight[0], card->flight[1], card->flight);
  uint8_t *body = static_cast<uint8_t *>(
      heap_caps_malloc(16384, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
  if (!body) return false;
  size_t n = 0;
  GetStatus st = httpGet(url, body, 16384, &n);
  if (st != GET_OK) {
    heap_caps_free(body);
    if (st == GET_MISS) {
      card->from[0] = 0;
      card->to[0] = 0;
      rememberRoute(*card);
      Serial.printf("[ADS] route %s none\n", card->flight);
    }
    return false;
  }
  JsonDocument filter;
  filter["airline_code"] = true;
  filter["_airports"][0]["iata"] = true;
  filter["_airports"][0]["icao"] = true;
  filter["_airports"][0]["location"] = true;
  filter["_airports"][0]["lat"] = true;
  filter["_airports"][0]["lon"] = true;
  JsonDocument doc;
  DeserializationError err =
      deserializeJson(doc, body, n, DeserializationOption::Filter(filter));
  heap_caps_free(body);
  if (err) return false;

  struct Apt {
    char code[8];
    char place[16];
    float lat;
    float lon;
  };
  Apt apt[8];
  int nApt = 0;
  for (JsonObject p : doc["_airports"].as<JsonArray>()) {
    if (nApt >= 8) break;
    if (!readNum(p["lat"], &apt[nApt].lat) || !readNum(p["lon"], &apt[nApt].lon)) continue;
    apt[nApt].code[0] = 0;
    apt[nApt].place[0] = 0;
    copyToken(apt[nApt].code, sizeof(apt[nApt].code), p["iata"]);
    if (!apt[nApt].code[0]) copyToken(apt[nApt].code, sizeof(apt[nApt].code), p["icao"]);
    copyWords(apt[nApt].place, sizeof(apt[nApt].place), p["location"]);
    if (!apt[nApt].code[0]) continue;
    nApt++;
  }
  int best = -1;
  float bestD = 1.0e9f;
  for (int i = 0; i + 1 < nApt; i++) {
    float d = segDistNm(card->lat, card->lon, apt[i].lat, apt[i].lon, apt[i + 1].lat, apt[i + 1].lon);
    if (d < bestD) {
      bestD = d;
      best = i;
    }
  }
  card->from[0] = 0;
  card->to[0] = 0;
  if (best >= 0 && bestD <= 120.f) {
    if (apt[best].place[0]) {
      snprintf(card->from, sizeof(card->from), "%s %s", apt[best].code, apt[best].place);
    } else {
      snprintf(card->from, sizeof(card->from), "%s", apt[best].code);
    }
    if (apt[best + 1].place[0]) {
      snprintf(card->to, sizeof(card->to), "%s %s", apt[best + 1].code, apt[best + 1].place);
    } else {
      snprintf(card->to, sizeof(card->to), "%s", apt[best + 1].code);
    }
    clipText(card->from, 22);
    clipText(card->to, 22);
  } else if (nApt == 1) {
    if (apt[0].place[0]) snprintf(card->from, sizeof(card->from), "%s %s", apt[0].code, apt[0].place);
    else snprintf(card->from, sizeof(card->from), "%s", apt[0].code);
    clipText(card->from, 22);
  }
  char airlineCode[8];
  copyToken(airlineCode, sizeof(airlineCode), doc["airline_code"]);
  if (airlineCode[0]) applyAirline(card, airlineCode);
  rememberRoute(*card);
  Serial.printf("[ADS] route %s %s -> %s\n", card->flight,
                card->from[0] ? card->from : "--", card->to[0] ? card->to : "--");
  return true;
}

static void applyCachedType(Card *card) {
  if (!typeCached || strcmp(cachedHex, card->hex) != 0 || !cachedType[0]) return;
  snprintf(card->type, sizeof(card->type), "%s", cachedType);
}

static bool fetchType(Card *card) {
  if (strlen(card->hex) < 6) return false;
  // A description from the live feed is already the line on the card.
  if (strlen(card->type) > 6) return false;
  if (typeCached && strcmp(cachedHex, card->hex) == 0) return false;
  char url[64];
  snprintf(url, sizeof(url), "https://api.adsbdb.com/v0/aircraft/%s", card->hex);
  uint8_t *body = static_cast<uint8_t *>(
      heap_caps_malloc(8192, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
  if (!body) return false;
  size_t n = 0;
  GetStatus st = httpGet(url, body, 8192, &n);
  if (st != GET_OK) {
    heap_caps_free(body);
    if (st == GET_MISS) {
      snprintf(cachedHex, sizeof(cachedHex), "%s", card->hex);
      cachedType[0] = 0;
      typeCached = true;
    }
    return false;
  }
  JsonDocument filter;
  filter["response"]["aircraft"]["type"] = true;
  filter["response"]["aircraft"]["manufacturer"] = true;
  JsonDocument doc;
  DeserializationError err =
      deserializeJson(doc, body, n, DeserializationOption::Filter(filter));
  heap_caps_free(body);
  if (err) return false;
  JsonObject ac = doc["response"]["aircraft"];
  char made[24];
  char model[24];
  copyWords(made, sizeof(made), ac["manufacturer"]);
  copyWords(model, sizeof(model), ac["type"]);
  char pretty[28];
  pretty[0] = 0;
  if (made[0] && model[0]) snprintf(pretty, sizeof(pretty), "%s %s", made, model);
  else if (model[0]) snprintf(pretty, sizeof(pretty), "%s", model);
  clipText(pretty, 22);
  snprintf(cachedHex, sizeof(cachedHex), "%s", card->hex);
  snprintf(cachedType, sizeof(cachedType), "%s", pretty);
  typeCached = true;
  if (!pretty[0] || strcmp(pretty, card->type) == 0) return false;
  snprintf(card->type, sizeof(card->type), "%s", pretty);
  Serial.printf("[ADS] type %s %s\n", card->hex, card->type);
  return true;
}

static void fillCard(Card *card, JsonObject a, float d2) {
  memset(card, 0, sizeof(*card));
  card->valid = true;
  card->lat = a["lat"].as<float>();
  card->lon = a["lon"].as<float>();
  card->distNm = sqrtf(d2);
  card->altFt = a["alt_baro"].as<float>();
  card->have |= CF_ALT;
  card->fixMs = millis();
  copyToken(card->flight, sizeof(card->flight), a["flight"]);
  copyToken(card->type, sizeof(card->type), a["t"]);
  copyToken(card->hex, sizeof(card->hex), a["hex"]);
  copyName(card->name, card->flight[0] ? card->flight : card->hex, a["r"] | "");
  float num = 0.f;
  if (readNum(a["baro_rate"], &num) && fabsf(num) <= 8000.f) {
    card->vsFpm = num;
    card->have |= CF_VS;
  }
  if (readNum(a["gs"], &num) && num >= 0.f && num < 700.f) {
    card->gs = num;
    card->have |= CF_GS;
  }
  if (readNum(a["track"], &num)) {
    card->track = num;
    card->have |= CF_TRACK;
  }
  if (readNum(a["track_rate"], &num) && fabsf(num) <= 8.f) {
    card->trackRate = num;
    card->have |= CF_TRATE;
  }
  if (readNum(a["seen_pos"], &num) && num > 0.f && num < 120.f) {
    uint32_t ageMs = (uint32_t)(num * 1000.f);
    if (card->fixMs > ageMs) card->fixMs -= ageMs;
  }
  applyCachedRoute(card);
  // adsb.fi desc is a readable type. A short ICAO code still goes to adsbdb.
  char desc[40];
  copyWords(desc, sizeof(desc), a["desc"]);
  if (strlen(desc) > 6) {
    clipText(desc, 22);
    snprintf(card->type, sizeof(card->type), "%s", desc);
  } else {
    applyCachedType(card);
  }
  if (!card->airline[0]) applyAirline(card, card->flight);
  char op[40];
  copyWords(op, sizeof(op), a["ownOp"]);
  if (op[0]) {
    bool rawCode = false;
    if (strlen(card->airline) == 3 && strlen(card->flight) >= 3) {
      char key[4] = {card->flight[0], card->flight[1], card->flight[2], 0};
      rawCode = airlineName(key) == nullptr && strcmp(card->airline, key) == 0;
    }
    if (!card->airline[0] || rawCode) {
      clipText(op, 22);
      snprintf(card->airline, sizeof(card->airline), "%s", op);
    }
  }
  if (strcmp(card->airline, "BAT") == 0 || strcmp(card->airline, "BAT2") == 0 ||
      strcmp(card->airline, "bat") == 0 || strcmp(card->airline, "bat2") == 0) {
    card->airline[0] = 0;
  }
}

bool fetchTraffic() {
  HTTPClient http;
  http.useBuiltinCACertBundle();
  http.setTimeout(12000);
  http.setConnectTimeout(8000);
  http.setFollowRedirects(HTTPC_STRICT_FOLLOW_REDIRECTS);
  char url[96];
  snprintf(url, sizeof(url),
           "https://opendata.adsb.fi/api/v3/lat/%.6f/lon/%.6f/dist/%.0f",
           HOME_LAT, HOME_LON, RANGE_NM);
  if (!http.begin(url)) {
    Serial.println("[ADS] begin failed");
    publishLink("NO LINK");
    return false;
  }

  int code = http.GET();
  if (code != 200) {
    Serial.printf("[ADS] http %d\n", code);
    http.end();
    if (code == 429) {
      publishLink("WAIT");
      fetchWaitMs = 60000;
    } else {
      publishLink("NO LINK");
      fetchWaitMs = 5000;
    }
    return false;
  }
  fetchWaitMs = 5000;

  uint8_t *body = static_cast<uint8_t *>(
      heap_caps_malloc(BODY_CAP, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
  if (!body) {
    Serial.println("[ADS] no buffer");
    http.end();
    publishLink("NO LINK");
    return false;
  }
  BufStream sink(body, BODY_CAP);
  int wrote = http.writeToStream(&sink);
  http.end();
  if (wrote <= 0 || sink.length() == 0) {
    Serial.println("[ADS] empty");
    heap_caps_free(body);
    publishLink("NO LINK");
    return false;
  }

  JsonDocument filter;
  filter["ac"][0]["flight"] = true;
  filter["ac"][0]["r"] = true;
  filter["ac"][0]["t"] = true;
  filter["ac"][0]["desc"] = true;
  filter["ac"][0]["ownOp"] = true;
  filter["ac"][0]["hex"] = true;
  filter["ac"][0]["lat"] = true;
  filter["ac"][0]["lon"] = true;
  filter["ac"][0]["alt_baro"] = true;
  filter["ac"][0]["track"] = true;
  filter["ac"][0]["track_rate"] = true;
  filter["ac"][0]["gs"] = true;
  filter["ac"][0]["baro_rate"] = true;
  filter["ac"][0]["seen_pos"] = true;
  filter["ac"][0]["category"] = true;

  JsonDocument doc;
  DeserializationError err =
      deserializeJson(doc, body, sink.length(), DeserializationOption::Filter(filter));
  heap_caps_free(body);
  if (err) {
    Serial.printf("[ADS] json %s\n", err.c_str());
    publishLink("NO LINK");
    return false;
  }

  double cosLat = cos(HOME_LAT * DEG_TO_RAD);
  Fix list[MAX_TARGETS];
  int count = 0;
  uint32_t now = millis();
  Card nearest = {};
  float nearestD2 = 0.f;
  bool anyNear = false;
  JsonArray ac = doc["ac"].as<JsonArray>();
  for (JsonObject a : ac) {
    if (a["lat"].isNull() || a["lon"].isNull()) continue;
    JsonVariant alt = a["alt_baro"];
    int feet = -1;
    if (alt.is<const char *>()) continue;
    if (!alt.isNull()) {
      feet = alt.as<int>();
      if (feet < 100) continue;
    } else {
      continue;
    }
    // B6 is an unmanned aircraft. BAT2 is that drone's callsign, and the
    // first three letters were being shown as the airline.
    const char *cat = a["category"].is<const char *>() ? a["category"].as<const char *>() : "";
    if (strcmp(cat, "B6") == 0) continue;
    char flightId[10];
    copyToken(flightId, sizeof(flightId), a["flight"]);
    if (strcmp(flightId, "BAT") == 0 || strcmp(flightId, "BAT2") == 0) continue;
    double north = (a["lat"].as<double>() - HOME_LAT) * 60.0;
    double east = (a["lon"].as<double>() - HOME_LON) * 60.0 * cosLat;
    float d2 = (float)(north * north + east * east);
    if (d2 > RANGE_NM * RANGE_NM) continue;
    Fix t = {};
    t.east = (float)east;
    t.north = (float)north;
    t.dist2 = d2;
    t.altFt = feet;
    t.track = a["track"].isNull() ? -1.f : a["track"].as<float>();
    t.gsKt = -1.f;
    if (!a["gs"].isNull() && !a["gs"].is<const char *>()) t.gsKt = a["gs"].as<float>();
    t.fixMs = now;
    if (!a["seen_pos"].isNull() && !a["seen_pos"].is<const char *>()) {
      float seen = a["seen_pos"].as<float>();
      uint32_t ageMs = (uint32_t)(seen * 1000.f);
      if (seen > 0.f && seen < 120.f && now > ageMs) t.fixMs = now - ageMs;
    }
    copyName(t.name, a["flight"] | "", a["r"] | "");
    keepFix(list, &count, t);
    if (!anyNear || d2 < nearestD2) {
      anyNear = true;
      nearestD2 = d2;
      fillCard(&nearest, a, d2);
    }
  }
  sortFixes(list, count);
  publishFixes(list, count);
  publishCard(nearest);
  if (nearest.valid) {
    bool extra = fetchRoute(&nearest);
    if (fetchType(&nearest)) extra = true;
    if (extra) publishCard(nearest);
  }
  publishLink("ADS-B");
  if (nearest.valid) {
    Serial.printf("[ADS] %d airborne, nearest %s %.1f nm\n", count, nearest.name, nearest.distNm);
  } else {
    Serial.printf("[ADS] %d airborne, none\n", count);
  }
  return true;
}

void netTask(void *) {
  publishLink("SEARCH");
  for (;;) {
    if (WiFi.status() != WL_CONNECTED) {
      if (!joinWifi()) publishLink("NO WIFI");
    }
    uint32_t wait = fetchWaitMs;
    if (WiFi.status() == WL_CONNECTED && fetchTraffic()) wait = POLL_MS;
    else wait = fetchWaitMs;
    vTaskDelay(pdMS_TO_TICKS(wait));
  }
}
