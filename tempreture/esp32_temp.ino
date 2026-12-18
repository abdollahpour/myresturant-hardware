// Waveshare ESP32-C6 1.47" panel — chip temperature on a 172x320 display.
// One image runs on both boards. The plain LCD-1.47 is a 4MB ST7789.
// The Touch-LCD-1.47 is an 8MB JD9853. Boot picks the pins and init
// from the chip's real flash size.
// The board has no ambient sensor. The die reading runs hot, so the
// displayed value is the internal temperature minus 20 °C.
//
// The running screen is data/background.png (172 wide, up to 320 tall,
// 8-bit RGB or RGBA, not interlaced) read from LittleFS at boot, with the temperature and
// humidity drawn on top as seven-segment digits. The PNG goes up separately
// from the sketch, as a LittleFS image written to the "spiffs" partition.
//
// A tap on the touch panel clears the screen and draws a heart for three
// seconds, then the screen underneath comes back. The plain board has no
// touch controller.
//
// With no Wi-Fi saved, the panel shows a QR code for the TEMPSETUP hotspot,
// plus its name and password for a manual join. Scanning it joins that
// hotspot and the phone opens a page to pick a network, enter its
// password, and set the server address. The panel and the setup page show
// this board's device id (its Wi-Fi MAC, lowercase, without colons). After
// the sensor joins, the panel shows the temperature and the phone can open
// the same reading at the sensor's address on that network. Once a minute
// it posts that id, the whole-number temperature and a fake humidity to
// <server>/api/v1/sensors/tempretures as
// {"id":"<id>","tempreture":<c>,"humidity":<pct>}. The restaurant registers
// that id with a name before the server keeps the readings. Hold the BOOT
// button for 10 seconds,
// then release, to erase the saved network, server address and name and
// start setup again. The other button restarts the board in hardware.
//
// Arduino IDE: Board "ESP32C6 Dev Module", USB CDC On Boot = Enabled,
// Flash Size = 4MB, Partition Scheme = Huge APP (3MB No OTA/1MB SPIFFS),
// since the sketch is just over the default 1.25MB app partition.
// The touch module is 8MB; this 4MB table still fits it. Port = /dev/cu.usbmodem101.
// Background upload, from this folder:
//   mklittlefs -c data -p 256 -b 4096 -s 0xE0000 littlefs.bin
//   esptool --chip esp32c6 --port /dev/cu.usbmodem2101 write_flash 0x310000 littlefs.bin
// qrcode.c and qrcode.h live next to this sketch (MIT, Richard Moore / Nayuki).

#include <SPI.h>
#include <Wire.h>
#include <math.h>
#include "driver/temperature_sensor.h"
#include "driver/rmt_tx.h"
#include <WiFi.h>
#include <HTTPClient.h>
#include <WiFiClientSecure.h>
#include <WebServer.h>
#include <DNSServer.h>
#include <Preferences.h>
#include <esp_idf_version.h>
#include <esp_flash.h>
#include <LittleFS.h>
#include "miniz.h"
#include "qrcode.h"

// Filled in by selectBoard(). Both boards share the TF card's chip select.
static const int PIN_TF_CS = 4;
static const int PIN_TP_SDA = 18;
static const int PIN_TP_SCL = 19;
static const int PIN_TP_RST = 20;
static const int PIN_TP_INT = 21;
static const uint8_t TP_ADDR = 0x63;
static int PIN_MOSI;
static int PIN_SCLK;
static int PIN_MISO;
static int PIN_CS;
static int PIN_DC;
static int PIN_RST;
static int PIN_BL;
static int PIN_BOOT;
static int PIN_RGB;  // -1 when this board has no WS2812
static bool touchPanel;

static void selectBoard() {
  uint32_t flashBytes = 0;
  esp_flash_get_physical_size(nullptr, &flashBytes);
  // LCD-1.47 is the 4MB part. Touch-LCD-1.47 is the 8MB part.
  touchPanel = flashBytes > 4 * 1024 * 1024;
  if (touchPanel) {
    PIN_MOSI = 2;
    PIN_SCLK = 1;
    PIN_MISO = 3;
    PIN_CS = 14;
    PIN_DC = 15;
    PIN_RST = 22;
    PIN_BL = 23;
    PIN_BOOT = 8;
    PIN_RGB = -1;
  } else {
    PIN_MOSI = 6;
    PIN_SCLK = 7;
    PIN_MISO = 5;
    PIN_CS = 14;
    PIN_DC = 15;
    PIN_RST = 21;
    PIN_BL = 22;
    PIN_BOOT = 9;
    PIN_RGB = 8;
  }
  pinMode(PIN_TF_CS, OUTPUT);
  digitalWrite(PIN_TF_CS, HIGH);
  Serial.printf("panel %s, flash %u bytes\n", touchPanel ? "JD9853" : "ST7789", flashBytes);
}

static const int LCD_W = 172;
static const int LCD_H = 320;
static const int COL_OFFSET = 34;  // 172-wide glass sits inside 240-wide controller RAM

// Stay under 50%. Full backlight heats this panel until it shows dark shadows.
static const uint8_t BACKLIGHT_PERCENT = 40;

static const uint32_t SPI_HZ = 40000000;

static uint16_t rgb565(uint8_t r, uint8_t g, uint8_t b) {
  return ((uint16_t)(r & 0xF8) << 8) | ((uint16_t)(g & 0xFC) << 3) | (b >> 3);
}

static const uint16_t COL_BG = 0xFFFF;
static const uint16_t COL_INK = 0x0000;
static const uint16_t COL_BLUE = rgb565(72, 112, 240);
static const uint16_t COL_SCALE = rgb565(96, 122, 196);
static const uint16_t COL_RED = rgb565(214, 48, 52);
static const uint16_t COL_TEMP_INK = rgb565(251, 5, 2);
static const uint16_t COL_HUM_INK = rgb565(1, 78, 249);

// 5x7 glyphs, each row is the low 5 bits, bit 4 is the left pixel.
struct Glyph {
  char ch;
  uint8_t row[7];
};

static const Glyph FONT[] = {
    {' ', {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00}},
    {'-', {0x00, 0x00, 0x00, 0x1F, 0x00, 0x00, 0x00}},
    {'.', {0x00, 0x00, 0x00, 0x00, 0x00, 0x0C, 0x0C}},
    {'^', {0x0E, 0x11, 0x11, 0x0E, 0x00, 0x00, 0x00}},  // degree mark
    {'0', {0x0E, 0x11, 0x11, 0x11, 0x11, 0x11, 0x0E}},
    {'1', {0x04, 0x0C, 0x04, 0x04, 0x04, 0x04, 0x0E}},
    {'2', {0x0E, 0x11, 0x01, 0x02, 0x04, 0x08, 0x1F}},
    {'3', {0x0E, 0x11, 0x01, 0x06, 0x01, 0x11, 0x0E}},
    {'4', {0x02, 0x06, 0x0A, 0x12, 0x1F, 0x02, 0x02}},
    {'5', {0x1F, 0x10, 0x1E, 0x01, 0x01, 0x11, 0x0E}},
    {'6', {0x0E, 0x10, 0x1E, 0x11, 0x11, 0x11, 0x0E}},
    {'7', {0x1F, 0x01, 0x02, 0x04, 0x08, 0x08, 0x08}},
    {'8', {0x0E, 0x11, 0x11, 0x0E, 0x11, 0x11, 0x0E}},
    {'9', {0x0E, 0x11, 0x11, 0x0F, 0x01, 0x01, 0x0E}},
    {'A', {0x0E, 0x11, 0x11, 0x1F, 0x11, 0x11, 0x11}},
    {'C', {0x0E, 0x11, 0x10, 0x10, 0x10, 0x11, 0x0E}},
    {'E', {0x1F, 0x10, 0x10, 0x1E, 0x10, 0x10, 0x1F}},
    {'M', {0x11, 0x1B, 0x15, 0x15, 0x11, 0x11, 0x11}},
    {'P', {0x1E, 0x11, 0x11, 0x1E, 0x10, 0x10, 0x10}},
    {'R', {0x1E, 0x11, 0x11, 0x1E, 0x14, 0x12, 0x11}},
    {'T', {0x1F, 0x04, 0x04, 0x04, 0x04, 0x04, 0x04}},
    {'U', {0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x0E}},
    {'B', {0x1E, 0x11, 0x11, 0x1E, 0x11, 0x11, 0x1E}},
    {'D', {0x1E, 0x11, 0x11, 0x11, 0x11, 0x11, 0x1E}},
    {'F', {0x1F, 0x10, 0x10, 0x1E, 0x10, 0x10, 0x10}},
    {'G', {0x0E, 0x11, 0x10, 0x17, 0x11, 0x11, 0x0E}},
    {'H', {0x11, 0x11, 0x11, 0x1F, 0x11, 0x11, 0x11}},
    {'I', {0x0E, 0x04, 0x04, 0x04, 0x04, 0x04, 0x0E}},
    {'J', {0x07, 0x02, 0x02, 0x02, 0x02, 0x12, 0x0C}},
    {'K', {0x11, 0x12, 0x14, 0x18, 0x14, 0x12, 0x11}},
    {'L', {0x10, 0x10, 0x10, 0x10, 0x10, 0x10, 0x1F}},
    {'N', {0x11, 0x19, 0x15, 0x13, 0x11, 0x11, 0x11}},
    {'O', {0x0E, 0x11, 0x11, 0x11, 0x11, 0x11, 0x0E}},
    {'Q', {0x0E, 0x11, 0x11, 0x11, 0x15, 0x12, 0x0D}},
    {'S', {0x0E, 0x11, 0x10, 0x0E, 0x01, 0x11, 0x0E}},
    {'V', {0x11, 0x11, 0x11, 0x11, 0x0A, 0x0A, 0x04}},
    {'W', {0x11, 0x11, 0x11, 0x15, 0x15, 0x1B, 0x11}},
    {'X', {0x11, 0x11, 0x0A, 0x04, 0x0A, 0x11, 0x11}},
    {'Y', {0x11, 0x11, 0x0A, 0x04, 0x04, 0x04, 0x04}},
    {'Z', {0x1F, 0x01, 0x02, 0x04, 0x08, 0x10, 0x1F}},
};

static temperature_sensor_handle_t tempSensor = nullptr;

static const uint8_t *glyphRows(char ch) {
  for (const Glyph &g : FONT) {
    if (g.ch == ch) return g.row;
  }
  return FONT[0].row;
}

static void lcdWrite(uint8_t dcLevel, const uint8_t *data, size_t len) {
  SPI.beginTransaction(SPISettings(SPI_HZ, MSBFIRST, SPI_MODE0));
  digitalWrite(PIN_CS, LOW);
  digitalWrite(PIN_DC, dcLevel);
  SPI.transferBytes(data, nullptr, len);
  digitalWrite(PIN_CS, HIGH);
  SPI.endTransaction();
}

static void lcdCmd(uint8_t cmd) {
  lcdWrite(LOW, &cmd, 1);
}

static void lcdData(uint8_t data) {
  lcdWrite(HIGH, &data, 1);
}

static void lcdCmdData(uint8_t cmd, const uint8_t *data, size_t len) {
  lcdCmd(cmd);
  if (len) lcdWrite(HIGH, data, len);
}

// Portrait. MV swaps the axes so the 34-pixel offset lands on the short side.
// MY corrects the left-right mirror of this panel.
static void lcdWindow(int x, int y, int w, int h) {
  uint16_t x0 = x;
  uint16_t y0 = y;
  uint16_t x1 = x + w - 1;
  uint16_t y1 = y + h - 1;
  uint16_t col0 = x0 + COL_OFFSET;
  uint16_t col1 = x1 + COL_OFFSET;

  uint8_t caset[4] = {
      (uint8_t)(y0 >> 8), (uint8_t)y0,
      (uint8_t)(y1 >> 8), (uint8_t)y1};
  uint8_t raset[4] = {
      (uint8_t)(col0 >> 8), (uint8_t)col0,
      (uint8_t)(col1 >> 8), (uint8_t)col1};
  lcdCmdData(0x2A, caset, 4);
  lcdCmdData(0x2B, raset, 4);
  lcdCmd(0x2C);
}

static void fillRect(int x, int y, int w, int h, uint16_t color) {
  if (w <= 0 || h <= 0) return;
  if (x < 0) {
    w += x;
    x = 0;
  }
  if (y < 0) {
    h += y;
    y = 0;
  }
  if (x + w > LCD_W) w = LCD_W - x;
  if (y + h > LCD_H) h = LCD_H - y;
  if (w <= 0 || h <= 0) return;

  lcdWindow(x, y, w, h);

  uint8_t hi = color >> 8;
  uint8_t lo = color & 0xFF;
  static uint8_t line[LCD_W * 2];
  for (int i = 0; i < w; i++) {
    line[i * 2] = hi;
    line[i * 2 + 1] = lo;
  }

  SPI.beginTransaction(SPISettings(SPI_HZ, MSBFIRST, SPI_MODE0));
  digitalWrite(PIN_CS, LOW);
  digitalWrite(PIN_DC, HIGH);
  for (int row = 0; row < h; row++) {
    SPI.transferBytes(line, nullptr, w * 2);
  }
  digitalWrite(PIN_CS, HIGH);
  SPI.endTransaction();
}

static int textWidth(const char *s, int scale, int gap) {
  int n = strlen(s);
  if (n == 0) return 0;
  return n * (5 * scale) + (n - 1) * gap;
}

static void drawText(int x, int y, const char *s, uint16_t color, int scale, int gap) {
  int gw = 5 * scale;
  for (const char *p = s; *p; p++) {
    const uint8_t *rows = glyphRows(*p);
    for (int row = 0; row < 7; row++) {
      uint8_t bits = rows[row];
      for (int col = 0; col < 5; col++) {
        if (bits & (0x10 >> col)) {
          fillRect(x + col * scale, y + row * scale, scale, scale, color);
        }
      }
    }
    x += gw + gap;
  }
}

// Decoded from /background.png at boot. Null if that failed, and the screen
// is plain white instead.
static uint16_t *background = nullptr;

static uint16_t bgPixel(int x, int y) {
  return background ? background[y * LCD_W + x] : COL_BG;
}

static uint32_t be32(const uint8_t *p) {
  return (uint32_t)p[0] << 24 | (uint32_t)p[1] << 16 | (uint32_t)p[2] << 8 | p[3];
}

static uint8_t paeth(int a, int b, int c) {
  int p = a + b - c;
  int pa = abs(p - a), pb = abs(p - b), pc = abs(p - c);
  if (pa <= pb && pa <= pc) return a;
  return pb <= pc ? b : c;
}

// Collects inflated PNG scanlines, undoes the row filter and stores each row
// as RGB565. Alpha is blended over white.
struct PngRows {
  int bpp, stride;
  uint8_t *cur, *prev;  // filter byte, then `stride` bytes
  uint16_t *out;
  int fill, y;
  bool bad;

  void feed(const uint8_t *data, size_t n) {
    while (n > 0 && y < LCD_H && !bad) {
      size_t take = stride + 1 - fill;
      if (take > n) take = n;
      memcpy(cur + fill, data, take);
      fill += take;
      data += take;
      n -= take;
      if (fill == stride + 1) finishRow();
    }
  }

  void finishRow() {
    uint8_t *line = cur + 1;
    const uint8_t *up = prev + 1;
    for (int i = 0; i < stride; i++) {
      int a = i >= bpp ? line[i - bpp] : 0;
      int b = up[i];
      int c = i >= bpp ? up[i - bpp] : 0;
      switch (cur[0]) {
        case 0: break;
        case 1: line[i] += a; break;
        case 2: line[i] += b; break;
        case 3: line[i] += (a + b) / 2; break;
        case 4: line[i] += paeth(a, b, c); break;
        default: bad = true; return;
      }
    }
    for (int x = 0; x < LCD_W; x++) {
      const uint8_t *p = line + x * bpp;
      uint8_t r = p[0], g = p[1], b = p[2];
      if (bpp == 4) {
        int alpha = p[3];
        r = (r * alpha + 255 * (255 - alpha)) / 255;
        g = (g * alpha + 255 * (255 - alpha)) / 255;
        b = (b * alpha + 255 * (255 - alpha)) / 255;
      }
      out[y * LCD_W + x] = rgb565(r, g, b);
    }
    uint8_t *t = prev;
    prev = cur;
    cur = t;
    fill = 0;
    y++;
  }
};

// 172 wide and no taller than the panel, 8-bit RGB or RGBA, not interlaced.
// A shorter image sits at the top and the rest of the panel stays white.
// The IDAT payloads are packed to the front of `png` in place.
static bool decodePng(uint8_t *png, size_t size, uint16_t *out) {
  static const uint8_t SIG[8] = {0x89, 'P', 'N', 'G', 0x0D, 0x0A, 0x1A, 0x0A};
  if (size < 8 || memcmp(png, SIG, 8) != 0) return false;
  int bpp = 0;
  int height = 0;
  size_t zlen = 0;
  for (size_t pos = 8; pos + 12 <= size;) {
    uint32_t len = be32(png + pos);
    if (len > size - pos - 12) return false;
    const uint8_t *type = png + pos + 4;
    const uint8_t *body = png + pos + 8;
    if (memcmp(type, "IHDR", 4) == 0) {
      height = (int)be32(body + 4);
      if (len < 13 || be32(body) != LCD_W || height < 1 || height > LCD_H) return false;
      if (body[8] != 8 || body[12] != 0) return false;
      if (body[9] == 2) bpp = 3;
      else if (body[9] == 6) bpp = 4;
      else return false;
    } else if (memcmp(type, "IDAT", 4) == 0) {
      memmove(png + zlen, body, len);
      zlen += len;
    } else if (memcmp(type, "IEND", 4) == 0) {
      break;
    }
    pos += 12 + len;
  }
  if (bpp == 0 || height == 0 || zlen == 0) return false;
  memset(out, 0xFF, LCD_W * LCD_H * 2);

  PngRows rows = {};
  rows.bpp = bpp;
  rows.stride = LCD_W * bpp;
  rows.out = out;
  rows.cur = (uint8_t *)malloc(rows.stride + 1);
  rows.prev = (uint8_t *)calloc(rows.stride + 1, 1);
  tinfl_decompressor *inf = (tinfl_decompressor *)malloc(sizeof(tinfl_decompressor));
  uint8_t *dict = (uint8_t *)malloc(TINFL_LZ_DICT_SIZE);
  bool ok = rows.cur && rows.prev && inf && dict;
  if (ok) {
    tinfl_init(inf);
    size_t in = 0, at = 0;
    for (;;) {
      size_t inBytes = zlen - in;
      size_t outBytes = TINFL_LZ_DICT_SIZE - at;
      tinfl_status st = tinfl_decompress(inf, png + in, &inBytes, dict, dict + at, &outBytes,
                                         TINFL_FLAG_PARSE_ZLIB_HEADER);
      in += inBytes;
      rows.feed(dict + at, outBytes);
      at = (at + outBytes) & (TINFL_LZ_DICT_SIZE - 1);
      if (st == TINFL_STATUS_DONE) break;
      if (st != TINFL_STATUS_HAS_MORE_OUTPUT) {
        ok = false;
        break;
      }
    }
    ok = ok && !rows.bad && rows.y == height;
  }
  free(dict);
  free(inf);
  free(rows.prev);
  free(rows.cur);
  return ok;
}

static void loadBackground() {
  if (!LittleFS.begin(false)) {
    Serial.println("no file system, background is white");
    return;
  }
  File f = LittleFS.open("/background.png", "r");
  size_t size = f ? f.size() : 0;
  uint8_t *png = size ? (uint8_t *)malloc(size) : nullptr;
  bool read = png && f.read(png, size) == size;
  if (f) f.close();
  LittleFS.end();

  uint16_t *pixels = read ? (uint16_t *)malloc(LCD_W * LCD_H * 2) : nullptr;
  if (pixels && decodePng(png, size, pixels)) {
    background = pixels;
  } else {
    free(pixels);
    Serial.println("could not load /background.png, background is white");
  }
  free(png);
}

// Sends a w x h box where paint picks each pixel given the background color
// under it. The panel fills memory down each column, so the box goes out one
// screen column at a time.
static void drawOver(int x, int y, int w, int h,
                     uint16_t (*paint)(int x, int y, uint16_t under, const void *ctx), const void *ctx) {
  if (x < 0) {
    w += x;
    x = 0;
  }
  if (y < 0) {
    h += y;
    y = 0;
  }
  if (x + w > LCD_W) w = LCD_W - x;
  if (y + h > LCD_H) h = LCD_H - y;
  if (w <= 0 || h <= 0) return;

  lcdWindow(x, y, w, h);
  static uint8_t column[LCD_H * 2];
  SPI.beginTransaction(SPISettings(SPI_HZ, MSBFIRST, SPI_MODE0));
  digitalWrite(PIN_CS, LOW);
  digitalWrite(PIN_DC, HIGH);
  for (int cx = x; cx < x + w; cx++) {
    for (int i = 0; i < h; i++) {
      uint16_t under = bgPixel(cx, y + i);
      uint16_t c = paint ? paint(cx, y + i, under, ctx) : under;
      column[i * 2] = c >> 8;
      column[i * 2 + 1] = c & 0xFF;
    }
    SPI.transferBytes(column, nullptr, h * 2);
  }
  digitalWrite(PIN_CS, HIGH);
  SPI.endTransaction();
}

static void restoreBackground(int x, int y, int w, int h) {
  drawOver(x, y, w, h, nullptr, nullptr);
}

// Icon color functions return this where the background should show.
static const int SEE_THROUGH = -1;

struct IconCtx {
  int x, y;
  int (*colorAt)(float px, float py);
};

// Paints a w x h box from a per-pixel color function, sampled at pixel
// centers in box coordinates.
static void drawIcon(int x, int y, int w, int h, int (*colorAt)(float px, float py)) {
  IconCtx ctx = {x, y, colorAt};
  drawOver(x, y, w, h, [](int px, int py, uint16_t under, const void *p) -> uint16_t {
    const IconCtx *c = (const IconCtx *)p;
    int color = c->colorAt(px - c->x + 0.5f, py - c->y + 0.5f);
    return color == SEE_THROUGH ? under : (uint16_t)color;
  }, &ctx);
}

// (x^2 + y^2 - 1)^3 - x^2 y^3 <= 0, y upward. The curve spans about
// 2.27 by 2.23 units, so this scale fills the 172-wide glass.
static const float HEART_SCALE = 72.f;
static const int HEART_W = 164;
static const int HEART_H = 162;

static int heartColor(float px, float py) {
  float x = (px - HEART_W / 2.f) / HEART_SCALE;
  float y = (HEART_H / 2.f - py) / HEART_SCALE + 0.12f;
  float a = x * x + y * y - 1.f;
  if (a * a * a - x * x * y * y * y <= 0.f) return COL_RED;
  return COL_BG;
}

static void drawHeart() {
  fillRect(0, 0, LCD_W, LCD_H, COL_BG);
  drawIcon((LCD_W - HEART_W) / 2, (LCD_H - HEART_H) / 2, HEART_W, HEART_H, heartColor);
}

static float segDist(float px, float py, float ax, float ay, float bx, float by) {
  float vx = bx - ax, vy = by - ay;
  float t = ((px - ax) * vx + (py - ay) * vy) / (vx * vx + vy * vy);
  if (t < 0.f) t = 0.f;
  if (t > 1.f) t = 1.f;
  return hypotf(px - ax - t * vx, py - ay - t * vy);
}

static bool brokenShown = false;
static bool wifiOffShown = false;

// The humidity panel is empty from x=64 rightward below the drop, which ends
// at y=275. Both status icons sit there.

// Two chain links on a diagonal, open where they part, with sparks on both
// sides of the gap. Drawn on a 34-unit grid shrunk to fit the strip.
static void drawBrokenConnection(bool show) {
  const int size = 26;
  const int x = 104;
  const int y = 288;
  if (show == brokenShown) return;
  brokenShown = show;
  if (!show) {
    restoreBackground(x, y, size, size);
    return;
  }

  drawIcon(x, y, size, size, [](float px, float py) -> int {
    const float k = 0.70710678f;
    float dx = (px - size / 2.f) * (34.f / size);
    float dy = (py - size / 2.f) * (34.f / size);
    float along = (dx - dy) * k;  // toward the top-right
    float across = (dx + dy) * k;

    float a = fabsf(along);
    if (a > 3.f) {
      float d = segDist(a, across, 4.5f, 0.f, 11.f, 0.f);
      if (fabsf(d - 4.5f) <= 1.6f) return COL_RED;
    }

    static const float SPARK_DEG[3] = {-24.f, 0.f, 24.f};
    for (int side = -1; side <= 1; side += 2) {
      for (float deg : SPARK_DEG) {
        float r = deg * (float)M_PI / 180.f;
        float ux = sinf(r), uy = side * cosf(r);
        float t = along * ux + across * uy;
        if (t < 9.f || t > 12.5f) continue;
        if (fabsf(along * uy - across * ux) <= 0.9f) return COL_RED;
      }
    }
    return SEE_THROUGH;
  });
}

// Red Wi-Fi fan with a red "!" badge on its lower right.
static void drawWifiOffline(bool show) {
  const int w = 30;
  const int h = 24;
  const int x = 136;
  const int y = 290;
  if (show == wifiOffShown) return;
  wifiOffShown = show;
  if (!show) {
    restoreBackground(x, y, w, h);
    return;
  }

  drawIcon(x, y, w, h, [](float px, float py) -> int {
    const float bx = 24.f, by = 18.f;
    float bd = hypotf(px - bx, py - by);
    if (bd <= 6.f) {
      bool bar = fabsf(px - bx) <= 1.f && py >= by - 4.5f && py <= by + 1.f;
      bool dot = fabsf(px - bx) <= 1.f && py >= by + 2.5f && py <= by + 4.f;
      return bar || dot ? COL_BG : COL_RED;
    }
    if (bd <= 7.5f) return COL_BG;

    const float cx = 13.f, cy = 21.f;
    float dx = px - cx, dy = py - cy;
    float d = hypotf(dx, dy);
    if (d <= 3.f) return COL_RED;

    const float k = 0.70710678f;  // arcs span 45 degrees either side of up
    static const float RING[3] = {7.25f, 12.25f, 17.25f};
    for (float r : RING) {
      if (dy < 0.f && fabsf(dx) <= -dy && fabsf(d - r) <= 1.25f) return COL_RED;
      float ex = r * k, ey = -r * k;
      if (hypotf(fabsf(dx) - ex, dy - ey) <= 1.25f) return COL_RED;
    }
    return SEE_THROUGH;
  });
}

// Seven-segment readings drawn into the empty boxes of the background.
// Mask bits 0..6 are top, upper right, lower right, bottom, lower left,
// upper left and middle.
static uint8_t segMask(char ch) {
  static const uint8_t DIGITS[10] = {0x3F, 0x06, 0x5B, 0x4F, 0x66, 0x6D, 0x7D, 0x07, 0x7F, 0x6F};
  if (ch >= '0' && ch <= '9') return DIGITS[ch - '0'];
  if (ch == '-') return 0x40;
  return 0;
}

// Segments are hexagons that taper to a point where they meet.
static bool hSeg(float px, float py, float yc, float x0, float x1, float half) {
  float d = fabsf(py - yc);
  return d <= half && px >= x0 + d && px <= x1 - d;
}

static bool vSeg(float px, float py, float xc, float y0, float y1, float half) {
  float d = fabsf(px - xc);
  return d <= half && py >= y0 + d && py <= y1 - d;
}

// n of 4 samples covered.
static uint16_t blend565(uint16_t under, uint16_t ink, int n) {
  if (n <= 0) return under;
  if (n >= 4) return ink;
  int r = ((under >> 11) * (4 - n) + (ink >> 11) * n) / 4;
  int g = (((under >> 5) & 0x3F) * (4 - n) + ((ink >> 5) & 0x3F) * n) / 4;
  int b = ((under & 0x1F) * (4 - n) + (ink & 0x1F) * n) / 4;
  return (uint16_t)((r << 11) | (g << 5) | b);
}

// Member functions, because the Arduino IDE hoists free-function prototypes
// above this type.
struct SegBox {
  int left, top, right;  // the reading is right-aligned to `right`
  int w, h, t, gap;      // digit cell, stroke, space between cells
  uint16_t ink;

  int cellWidth(char ch) const {
    return ch == '.' ? t + 1 : w;
  }

  int textWidth(const char *text) const {
    int n = 0;
    for (const char *p = text; *p; p++) n += cellWidth(*p) + (p[1] ? gap : 0);
    return n;
  }

  // Inside test in cell coordinates.
  bool inked(char ch, float px, float py) const {
    if (ch == '.') return px <= t + 1 && py >= h - t - 1;
    uint8_t m = segMask(ch);
    const float half = t / 2.f;
    const float g = 1.5f;
    const float l = half, r = w - half, top = half, bot = h - half, mid = h / 2.f;
    if ((m & 0x01) && hSeg(px, py, top, l + g, r - g, half)) return true;
    if ((m & 0x02) && vSeg(px, py, r, top + g, mid - g, half)) return true;
    if ((m & 0x04) && vSeg(px, py, r, mid + g, bot - g, half)) return true;
    if ((m & 0x08) && hSeg(px, py, bot, l + g, r - g, half)) return true;
    if ((m & 0x10) && vSeg(px, py, l, mid + g, bot - g, half)) return true;
    if ((m & 0x20) && vSeg(px, py, l, top + g, mid - g, half)) return true;
    if ((m & 0x40) && hSeg(px, py, mid, l + g, r - g, half)) return true;
    return false;
  }

  // Repaints the whole box from the background, so a shorter reading leaves
  // nothing of a longer one behind.
  void draw(const char *text) const;
};

// Right of the thermometer and drop in background.png, which end at x=59.
// Both boxes share the same left and right edge, 100 px wide, enough for
// "-10" and "100". A humidity of 100 overlaps the right edge of the drop.
static const SegBox TEMP_BOX = {40, 78, 140, 26, 44, 6, 5, COL_TEMP_INK};
static const SegBox HUM_BOX = {40, 228, 140, 30, 46, 7, 5, COL_HUM_INK};

struct SegText {
  const SegBox *box;
  int x;  // left of the first cell
  const char *text;
};

void SegBox::draw(const char *text) const {
  SegText st = {this, right - textWidth(text), text};
  drawOver(left, top, right - left, h, [](int x, int y, uint16_t under, const void *ctx) -> uint16_t {
    const SegText *st = (const SegText *)ctx;
    const SegBox &b = *st->box;
    int cx = st->x;
    for (const char *c = st->text; *c; c++) {
      int cw = b.cellWidth(*c);
      if (x >= cx && x < cx + cw) {
        int hits = 0;
        for (int k = 0; k < 4; k++) {
          float sx = x - cx + 0.25f + 0.5f * (k & 1);
          float sy = y - b.top + 0.25f + 0.5f * (k >> 1);
          if (b.inked(*c, sx, sy)) hits++;
        }
        return blend565(under, b.ink, hits);
      }
      cx += cw + b.gap;
    }
    return under;
  }, &st);
}

static void backlightInit() {
  const int resolution = 10;  // 0..1023
  ledcAttach(PIN_BL, 5000, resolution);
  uint32_t duty = (1023UL * BACKLIGHT_PERCENT) / 100;
  ledcWrite(PIN_BL, duty);
}

static void lcdInitSt7789() {
  digitalWrite(PIN_RST, LOW);
  delay(20);
  digitalWrite(PIN_RST, HIGH);
  delay(120);

  lcdCmd(0x11);  // sleep out
  delay(120);

  lcdCmd(0x36);
  lcdData(0x30);  // MV|ML, portrait, RGB order

  lcdCmd(0x3A);
  lcdData(0x05);  // 16-bit color

  const uint8_t b0[] = {0x00, 0xE0};  // high byte of each pixel first
  lcdCmdData(0xB0, b0, sizeof(b0));
  const uint8_t b2[] = {0x0C, 0x0C, 0x00, 0x33, 0x33};
  lcdCmdData(0xB2, b2, sizeof(b2));
  lcdCmdData(0xB7, (const uint8_t[]){0x35}, 1);
  lcdCmdData(0xBB, (const uint8_t[]){0x35}, 1);
  lcdCmdData(0xC0, (const uint8_t[]){0x2C}, 1);
  lcdCmdData(0xC2, (const uint8_t[]){0x01}, 1);
  lcdCmdData(0xC3, (const uint8_t[]){0x13}, 1);
  lcdCmdData(0xC4, (const uint8_t[]){0x20}, 1);
  lcdCmdData(0xC6, (const uint8_t[]){0x0F}, 1);
  const uint8_t d0[] = {0xA4, 0xA1};
  lcdCmdData(0xD0, d0, sizeof(d0));
  lcdCmdData(0xD6, (const uint8_t[]){0xA1}, 1);

  const uint8_t e0[] = {0xF0, 0x00, 0x04, 0x04, 0x04, 0x05, 0x29,
                        0x33, 0x3E, 0x38, 0x12, 0x12, 0x28, 0x30};
  lcdCmdData(0xE0, e0, sizeof(e0));
  const uint8_t e1[] = {0xF0, 0x07, 0x0A, 0x0D, 0x0B, 0x07, 0x28,
                        0x33, 0x3E, 0x36, 0x14, 0x14, 0x29, 0x32};
  lcdCmdData(0xE1, e1, sizeof(e1));

  lcdCmd(0x21);  // inversion on
  lcdCmd(0x29);  // display on
}

static void lcdInitJd9853() {
  digitalWrite(PIN_RST, HIGH);
  delay(10);
  digitalWrite(PIN_RST, LOW);
  delay(20);
  digitalWrite(PIN_RST, HIGH);
  delay(120);

  // Sleep-out has to come first and settle, or the panel ignores these registers.
  lcdCmd(0x11);
  delay(120);

  lcdCmdData(0xDF, (const uint8_t[]){0x98, 0x53}, 2);
  lcdCmdData(0xB2, (const uint8_t[]){0x23}, 1);
  lcdCmdData(0xB7, (const uint8_t[]){0x00, 0x47, 0x00, 0x6F}, 4);
  lcdCmdData(0xBB, (const uint8_t[]){0x1C, 0x1A, 0x55, 0x73, 0x63, 0xF0}, 6);
  lcdCmdData(0xC0, (const uint8_t[]){0x44, 0xA4}, 2);
  lcdCmdData(0xC1, (const uint8_t[]){0x16}, 1);
  lcdCmdData(0xC3, (const uint8_t[]){0x7D, 0x07, 0x14, 0x06, 0xCF, 0x71, 0x72, 0x77}, 8);
  lcdCmdData(0xC4, (const uint8_t[]){0x00, 0x00, 0xA0, 0x79, 0x0B, 0x0A, 0x16, 0x79, 0x0B, 0x0A, 0x16, 0x82}, 12);
  const uint8_t c8[] = {
      0x3F, 0x32, 0x29, 0x29, 0x27, 0x2B, 0x27, 0x28, 0x28, 0x26, 0x25, 0x17, 0x12, 0x0D, 0x04, 0x00,
      0x3F, 0x32, 0x29, 0x29, 0x27, 0x2B, 0x27, 0x28, 0x28, 0x26, 0x25, 0x17, 0x12, 0x0D, 0x04, 0x00};
  lcdCmdData(0xC8, c8, sizeof(c8));
  lcdCmdData(0xD0, (const uint8_t[]){0x04, 0x06, 0x6B, 0x0F, 0x00}, 5);
  lcdCmdData(0xD7, (const uint8_t[]){0x00, 0x30}, 2);
  lcdCmdData(0xE6, (const uint8_t[]){0x14}, 1);
  lcdCmdData(0xDE, (const uint8_t[]){0x01}, 1);
  lcdCmdData(0xB7, (const uint8_t[]){0x03, 0x13, 0xEF, 0x35, 0x35}, 5);
  lcdCmdData(0xC1, (const uint8_t[]){0x14, 0x15, 0xC0}, 3);
  lcdCmdData(0xC2, (const uint8_t[]){0x06, 0x3A}, 2);
  lcdCmdData(0xC4, (const uint8_t[]){0x72, 0x12}, 2);
  lcdCmdData(0xBE, (const uint8_t[]){0x00}, 1);
  lcdCmdData(0xDE, (const uint8_t[]){0x02}, 1);
  lcdCmdData(0xE5, (const uint8_t[]){0x00, 0x02, 0x00}, 3);
  lcdCmdData(0xE5, (const uint8_t[]){0x01, 0x02, 0x00}, 3);
  lcdCmdData(0xDE, (const uint8_t[]){0x00}, 1);
  lcdCmdData(0x35, (const uint8_t[]){0x00}, 1);
  lcdCmdData(0x3A, (const uint8_t[]){0x05}, 1);  // 16-bit color
  lcdCmdData(0x2A, (const uint8_t[]){0x00, 0x22, 0x00, 0xCD}, 4);
  lcdCmdData(0x2B, (const uint8_t[]){0x00, 0x00, 0x01, 0x3F}, 4);
  lcdCmdData(0xDE, (const uint8_t[]){0x02}, 1);
  lcdCmdData(0xE5, (const uint8_t[]){0x00, 0x02, 0x00}, 3);
  lcdCmdData(0xDE, (const uint8_t[]){0x00}, 1);
  lcdCmd(0x36);
  lcdData(0x30);  // MV|ML, same portrait as the previous panel
  lcdCmd(0x21);  // inversion on
  delay(10);
  lcdCmd(0x29);  // display on
}

static void lcdInit() {
  selectBoard();

  pinMode(PIN_CS, OUTPUT);
  pinMode(PIN_DC, OUTPUT);
  pinMode(PIN_RST, OUTPUT);
  digitalWrite(PIN_CS, HIGH);
  digitalWrite(PIN_DC, HIGH);

  backlightInit();
  SPI.begin(PIN_SCLK, PIN_MISO, PIN_MOSI);

  if (touchPanel) lcdInitJd9853();
  else lcdInitSt7789();
}

// The plain board's color lamp is a WS2812. The touch board has none.
static const float IDEAL_C = 21.f;
static const float FULL_COLOR_SPAN_C = 10.f;
static const uint8_t LED_MAX = 180;

static rmt_channel_handle_t ledChan = nullptr;
static rmt_encoder_handle_t ledEnc = nullptr;
static uint8_t ledPixel[3];

static void ledWrite(uint8_t r, uint8_t g, uint8_t b) {
  if (!ledChan || !ledEnc) return;
  // This LED takes bytes in RGB order.
  ledPixel[0] = r;
  ledPixel[1] = g;
  ledPixel[2] = b;
  rmt_transmit_config_t tx = {};
  rmt_encoder_reset(ledEnc);
  if (rmt_transmit(ledChan, ledEnc, ledPixel, sizeof(ledPixel), &tx) == ESP_OK) {
    rmt_tx_wait_all_done(ledChan, 100);
  }
}

static void ledInit() {
  if (PIN_RGB < 0) return;
  rmt_tx_channel_config_t cfg = {};
  cfg.gpio_num = (gpio_num_t)PIN_RGB;
  cfg.clk_src = RMT_CLK_SRC_DEFAULT;
  cfg.resolution_hz = 10000000;  // 0.1 us per tick
  cfg.mem_block_symbols = 64;
  cfg.trans_queue_depth = 4;
  if (rmt_new_tx_channel(&cfg, &ledChan) != ESP_OK) return;

  rmt_bytes_encoder_config_t enc = {};
  enc.bit0.level0 = 1;
  enc.bit0.duration0 = 3;  // 0.3 us
  enc.bit0.level1 = 0;
  enc.bit0.duration1 = 9;  // 0.9 us
  enc.bit1.level0 = 1;
  enc.bit1.duration0 = 9;  // 0.9 us
  enc.bit1.level1 = 0;
  enc.bit1.duration1 = 3;  // 0.3 us
  enc.flags.msb_first = 1;
  if (rmt_new_bytes_encoder(&enc, &ledEnc) != ESP_OK) return;
  rmt_enable(ledChan);
  ledWrite(0, 0, 0);
}

// Above 21 °C the LED is red, below it is blue. Further from 21 is brighter.
static void ledForTemp(float celsius, bool ok) {
  uint8_t r = 0, b = 0;
  if (ok) {
    float delta = celsius - IDEAL_C;
    float level = fabsf(delta) / FULL_COLOR_SPAN_C;
    if (level > 1.f) level = 1.f;
    uint8_t brightness = (uint8_t)(level * LED_MAX + 0.5f);
    if (delta > 0.f) r = brightness;
    else if (delta < 0.f) b = brightness;
  }
  ledWrite(r, 0, b);
}

// Slow trip around the color wheel while the sensor is waiting to be set up.
static void ledSetupFade() {
  static uint32_t last = 0;
  uint32_t now = millis();
  if (last != 0 && now - last < 40) return;
  last = now;

  float hue = (now % 12000) * (360.f / 12000.f);
  int sector = (int)(hue / 60.f);
  float frac = hue / 60.f - sector;
  const uint8_t peak = 80;
  uint8_t rise = (uint8_t)(frac * peak + 0.5f);
  uint8_t fall = (uint8_t)((1.f - frac) * peak + 0.5f);
  uint8_t r = 0, g = 0, b = 0;
  switch (sector) {
    case 0: r = peak; g = rise; break;
    case 1: r = fall; g = peak; break;
    case 2: g = peak; b = rise; break;
    case 3: g = fall; b = peak; break;
    case 4: r = rise; b = peak; break;
    default: r = peak; b = fall; break;
  }
  ledWrite(r, g, b);
}

static bool tempInit() {
  // Wide enough for a cool room and a warm chip. The driver picks the
  // factory calibration range that covers these limits.
  temperature_sensor_config_t cfg = TEMPERATURE_SENSOR_CONFIG_DEFAULT(-10, 80);
  if (temperature_sensor_install(&cfg, &tempSensor) != ESP_OK) return false;
  if (temperature_sensor_enable(tempSensor) != ESP_OK) return false;
  return true;
}

static const float TEMP_OFFSET_C = 20.f;

static bool readTemp(float *celsius) {
  float raw = 0;
  if (temperature_sensor_get_celsius(tempSensor, &raw) != ESP_OK) return false;
  *celsius = raw - TEMP_OFFSET_C;
  return true;
}

static void paintFrame() {
  brokenShown = false;
  wifiOffShown = false;
  restoreBackground(0, 0, LCD_W, LCD_H);
}

// No saved network: open hotspot, QR on the panel, captive page for the
// SSID and password. Saved network: join it, then show the temperature.
static const char AP_SSID[] = "TEMPSETUP";
static const char AP_PASS[] = "SETUP123";
static const uint32_t RESET_HOLD_MS = 10000;
static const uint32_t JOIN_TIMEOUT_MS = 20000;

enum UiMode { UI_PORTAL, UI_CONNECT, UI_RUN };

static UiMode uiMode = UI_PORTAL;
static WebServer server(80);
static DNSServer dnsServer;
static bool dnsOn = false;
static bool httpOn = false;
static char wifiSsid[33];
static char wifiPass[65];
static char serverUrl[129];
static char sensorName[33];
static char deviceId[13];
static uint32_t connectStarted = 0;
static uint32_t lastWifiBegin = 0;
static bool showedConnectFail = false;

struct FoundNet {
  char ssid[33];
  int8_t rssi;
  bool open;
};
static FoundNet nets[16];
static int netCount = 0;
static uint32_t netsAt = 0;

static void drawCentered(int y, const char *s, uint16_t color, int scale) {
  if (!s || !s[0] || scale < 1) return;
  int gap = 1;
  int tw = textWidth(s, scale, gap);
  if (tw > LCD_W - 4) {
    gap = 0;
    tw = textWidth(s, scale, gap);
  }
  if (tw > LCD_W - 4 && scale > 1) {
    drawCentered(y, s, color, scale - 1);
    return;
  }
  int x = (LCD_W - tw) / 2;
  if (x < 0) x = 0;
  drawText(x, y, s, color, scale, gap);
}

static void screenText(char *dst, size_t n, const char *src) {
  size_t j = 0;
  if (!dst || n == 0) return;
  if (!src) src = "";
  for (size_t i = 0; src[i] && j + 1 < n; i++) {
    char c = src[i];
    if (c >= 'a' && c <= 'z') c = (char)(c - 'a' + 'A');
    dst[j++] = c;
  }
  dst[j] = '\0';
}

static void drawLines(const char *a, const char *b, const char *c) {
  fillRect(0, 0, LCD_W, LCD_H, COL_BG);
  const char *lines[3] = {a, b, c};
  const uint16_t colors[3] = {COL_INK, COL_BLUE, COL_INK};
  int count = 0;
  for (int i = 0; i < 3; i++) {
    if (lines[i] && lines[i][0]) count++;
  }
  if (count == 0) return;
  const int scale = 2;
  const int lh = 7 * scale;
  const int gap = 14;
  int y = (LCD_H - (count * lh + (count - 1) * gap)) / 2;
  int seen = 0;
  for (int i = 0; i < 3; i++) {
    if (!lines[i] || !lines[i][0]) continue;
    drawCentered(y, lines[i], colors[seen], scale);
    y += lh + gap;
    seen++;
  }
}

// Version 3 holds the short WIFI: payload. Returns the drawn height, or 0.
// Dark modules are solid rectangles. This panel writes memory down each
// column, so a horizontal pixel row is sliced into `scale` copies.
static int drawQr(const char *text, int top) {
  QRCode qr;
  static uint8_t modules[128];
  if (qrcode_initText(&qr, modules, 3, ECC_MEDIUM, text) != 0) return 0;
  const int quiet = 4;
  const int span = qr.size + quiet * 2;
  int scale = 4;
  while (scale > 1 && span * scale > LCD_W - 8) scale--;
  const int px = span * scale;
  const int x0 = (LCD_W - px) / 2;
  for (int my = 0; my < qr.size; my++) {
    int run = 0;
    int runX = 0;
    for (int mx = 0; mx <= qr.size; mx++) {
      bool on = mx < qr.size && qrcode_getModule(&qr, mx, my);
      if (on) {
        if (run == 0) runX = mx;
        run++;
      } else if (run > 0) {
        fillRect(x0 + (runX + quiet) * scale, top + (my + quiet) * scale, run * scale, scale, COL_INK);
        run = 0;
      }
    }
    ledSetupFade();
  }
  return px;
}

static void drawPortal() {
  fillRect(0, 0, LCD_W, LCD_H, COL_BG);
  drawCentered(8, "SCAN TO SETUP", COL_INK, 2);
  char payload[80];
  snprintf(payload, sizeof(payload), "WIFI:T:WPA;S:%s;P:%s;;", AP_SSID, AP_PASS);
  const int qrTop = 28;
  int qrPx = drawQr(payload, qrTop);
  char name[33];
  char pass[33];
  screenText(name, sizeof(name), AP_SSID);
  screenText(pass, sizeof(pass), AP_PASS);
  if (qrPx <= 0) {
    drawLines(name, "PASS", pass);
    return;
  }
  // Two pairs under the code: label, then the value to type.
  // Glyphs are 14px tall at scale 2, so 24px puts a clear gap under each label.
  const int block = 88;
  int y = qrTop + qrPx + (LCD_H - (qrTop + qrPx) - block) / 2;
  drawCentered(y, "SSID", COL_SCALE, 2);
  drawCentered(y + 24, name, COL_BLUE, 2);
  drawCentered(y + 50, "PASS", COL_SCALE, 2);
  drawCentered(y + 74, pass, COL_BLUE, 2);
  if (deviceId[0]) {
    char label[16];
    screenText(label, sizeof(label), deviceId);
    drawCentered(302, label, COL_BLUE, 2);
  }
}

// Same rule as the server: 1-32 of a-z, 0-9, '-' or '_'. Callers lowercase first.
static bool validName(const String &name) {
  if (name.length() == 0 || name.length() > 32) return false;
  for (size_t i = 0; i < name.length(); i++) {
    char c = name[i];
    bool ok = (c >= 'a' && c <= 'z') || (c >= '0' && c <= '9') || c == '-' || c == '_';
    if (!ok) return false;
  }
  return true;
}

// STA MAC, lowercase and without colons. This is the id the server validates.
static void captureDeviceId() {
  String mac = WiFi.macAddress();
  mac.replace(":", "");
  mac.toLowerCase();
  mac.toCharArray(deviceId, sizeof(deviceId));
  Serial.print("device ");
  Serial.println(deviceId);
}

// Saved Wi-Fi lives in its own namespace, so the BOOT reset clears it too.
static bool loadWifi() {
  wifiSsid[0] = '\0';
  wifiPass[0] = '\0';
  serverUrl[0] = '\0';
  sensorName[0] = '\0';
  Preferences prefs;
  // Read-write so a missing namespace is created instead of logging an error.
  if (!prefs.begin("wifi", false)) return false;
  bool have = prefs.isKey("ssid");
  String ssid = have ? prefs.getString("ssid", "") : String();
  String pass = have ? prefs.getString("psk", "") : String();
  String url = prefs.isKey("url") ? prefs.getString("url", "") : String();
  String name = prefs.isKey("name") ? prefs.getString("name", "") : String();
  prefs.end();
  if (!have || ssid.length() == 0 || ssid.length() > 32 || pass.length() > 63) return false;
  if (!validName(name)) name = "";
  ssid.toCharArray(wifiSsid, sizeof(wifiSsid));
  pass.toCharArray(wifiPass, sizeof(wifiPass));
  if (url.length() > 0 && url.length() <= 128) url.toCharArray(serverUrl, sizeof(serverUrl));
  name.toCharArray(sensorName, sizeof(sensorName));
  Serial.print("sensor ");
  Serial.println(sensorName);
  return true;
}

static bool saveWifi(const char *ssid, const char *pass, const char *url, const char *name) {
  strncpy(wifiSsid, ssid, sizeof(wifiSsid) - 1);
  wifiSsid[sizeof(wifiSsid) - 1] = '\0';
  strncpy(wifiPass, pass, sizeof(wifiPass) - 1);
  wifiPass[sizeof(wifiPass) - 1] = '\0';
  strncpy(serverUrl, url ? url : "", sizeof(serverUrl) - 1);
  serverUrl[sizeof(serverUrl) - 1] = '\0';
  strncpy(sensorName, name, sizeof(sensorName) - 1);
  sensorName[sizeof(sensorName) - 1] = '\0';
  Preferences prefs;
  if (!prefs.begin("wifi", false)) return false;
  prefs.putString("ssid", wifiSsid);
  prefs.putString("psk", wifiPass);
  prefs.putString("url", serverUrl);
  prefs.putString("name", sensorName);
  prefs.end();
  return true;
}

static void clearWifi() {
  wifiSsid[0] = '\0';
  wifiPass[0] = '\0';
  serverUrl[0] = '\0';
  sensorName[0] = '\0';
  Preferences prefs;
  if (!prefs.begin("wifi", false)) return;
  prefs.clear();
  prefs.end();
}

static void drawLiveReading(bool force);

static void restoreAfterHold() {
  brokenShown = false;
  wifiOffShown = false;
  if (uiMode == UI_PORTAL) {
    drawPortal();
    return;
  }
  if (uiMode == UI_CONNECT) {
    if (showedConnectFail) {
      drawLines("NO WIFI", "HOLD BUTTON", "FOR 10 SECONDS");
    } else {
      char label[33];
      screenText(label, sizeof(label), wifiSsid);
      drawLines("CONNECTING", label, nullptr);
    }
    return;
  }
  paintFrame();
  drawLiveReading(true);
}

static uint32_t heartUntil = 0;
static bool heartOn = false;

static void touchInit() {
  if (!touchPanel) return;
  pinMode(PIN_TP_INT, INPUT_PULLUP);
  pinMode(PIN_TP_RST, OUTPUT);
  digitalWrite(PIN_TP_RST, LOW);
  delay(200);
  digitalWrite(PIN_TP_RST, HIGH);
  delay(300);
  Wire.begin(PIN_TP_SDA, PIN_TP_SCL);
  Wire.setClock(100000);
}

// AXS5106L: STOP after the register address, then 14 bytes. A short read
// leaves the next frame shifted. Point count is the second byte.
static bool touchDown() {
  if (digitalRead(PIN_TP_INT) != LOW) return false;
  Wire.beginTransmission(TP_ADDR);
  Wire.write(0x01);
  if (Wire.endTransmission(true) != 0) return false;
  if (Wire.requestFrom((int)TP_ADDR, 14) != 14) return false;
  uint8_t n = 0;
  for (int i = 0; i < 14; i++) {
    uint8_t b = Wire.read();
    if (i == 1) n = b;
  }
  return n >= 1 && n <= 2;
}

static void showHeart() {
  heartUntil = millis() + 3000;
  if (heartOn) return;
  heartOn = true;
  drawHeart();
}

static void pollHeart() {
  if (!heartOn || (int32_t)(millis() - heartUntil) < 0) return;
  if (digitalRead(PIN_BOOT) == LOW) return;
  heartOn = false;
  restoreAfterHold();
}

static void pollTouch() {
  if (!touchPanel) return;
  static bool wasDown = false;
  bool down = touchDown();
  if (down && !wasDown) showHeart();
  wasDown = down;
  pollHeart();
}

static void pollResetButton() {
  static bool down = false;
  static bool showedHold = false;
  static int shownLeft = -1;
  static uint32_t pressedAt = 0;
  if (digitalRead(PIN_BOOT) == LOW) {
    if (!down) {
      down = true;
      showedHold = false;
      shownLeft = -1;
      pressedAt = millis();
    }
    uint32_t held = millis() - pressedAt;
    if (held >= RESET_HOLD_MS) {
      clearWifi();
      drawLines("SETUP CLEARED", "RELEASE", "BUTTON");
      while (digitalRead(PIN_BOOT) == LOW) delay(20);
      delay(150);
      ESP.restart();
    }
    // A short tap should not cover the screen.
    if (held < 400) return;
    int left = (int)((RESET_HOLD_MS - held + 999) / 1000);
    if (left != shownLeft) {
      shownLeft = left;
      showedHold = true;
      char count[8];
      snprintf(count, sizeof(count), "%d", left);
      drawLines("HOLD TO", "ERASE", count);
    }
  } else {
    if (down && showedHold) restoreAfterHold();
    down = false;
    showedHold = false;
    shownLeft = -1;
  }
}

static void rememberNet(const String &ssid, int rssi, bool open) {
  if (ssid.length() == 0 || ssid.length() > 32) return;
  if (ssid == AP_SSID) return;
  for (int i = 0; i < netCount; i++) {
    if (ssid == nets[i].ssid) {
      if (rssi > nets[i].rssi) {
        nets[i].rssi = (int8_t)rssi;
        nets[i].open = open;
      }
      return;
    }
  }
  int slot = netCount;
  if (netCount >= 16) {
    slot = 0;
    for (int i = 1; i < netCount; i++) {
      if (nets[i].rssi < nets[slot].rssi) slot = i;
    }
    if (rssi <= nets[slot].rssi) return;
  } else {
    netCount++;
  }
  ssid.toCharArray(nets[slot].ssid, sizeof(nets[slot].ssid));
  nets[slot].rssi = (int8_t)rssi;
  nets[slot].open = open;
}

static void scanNets(bool force) {
  if (!force && netCount > 0 && millis() - netsAt < 20000) return;
  int n = WiFi.scanNetworks(false, true);
  if (n < 0) {
    Serial.println("network scan failed");
    netsAt = millis();
    return;
  }
  netCount = 0;
  for (int i = 0; i < n; i++) {
    rememberNet(WiFi.SSID(i), WiFi.RSSI(i), WiFi.encryptionType(i) == WIFI_AUTH_OPEN);
  }
  WiFi.scanDelete();
  for (int i = 0; i < netCount; i++) {
    for (int j = i + 1; j < netCount; j++) {
      if (nets[j].rssi > nets[i].rssi) {
        FoundNet tmp = nets[i];
        nets[i] = nets[j];
        nets[j] = tmp;
      }
    }
  }
  netsAt = millis();
  Serial.printf("networks %d\n", netCount);
}

static String htmlEscape(const char *in) {
  String out;
  if (!in) return out;
  for (const char *p = in; *p; p++) {
    char c = *p;
    if (c == '&') out += F("&amp;");
    else if (c == '<') out += F("&lt;");
    else if (c == '>') out += F("&gt;");
    else if (c == '"') out += F("&quot;");
    else if (c == '\r' || c == '\n') out += ' ';
    else out += c;
  }
  return out;
}

static String pageWrap(const char *title, bool refresh, const String &body) {
  String page;
  page.reserve(body.length() + 900);
  page += F("<!DOCTYPE html><html><head><meta charset=utf-8>");
  page += F("<meta name=viewport content=\"width=device-width,initial-scale=1\">");
  if (refresh) page += F("<meta http-equiv=refresh content=2>");
  page += F("<title>");
  page += title;
  page += F("</title><style>");
  page += F("body{margin:0;background:#f3f6fb;color:#172033;font-family:-apple-system,BlinkMacSystemFont,Segoe UI,sans-serif}");
  page += F("main{max-width:26rem;margin:0 auto;padding:1.5rem 1rem 3rem}");
  page += F("h1{font-size:1.35rem;margin:0 0 .35rem}");
  page += F("p{line-height:1.45;color:#3c4c63}");
  page += F("label{display:block;margin:1rem 0 .35rem;font-size:.85rem}");
  page += F("select,input[type=text],input[type=url],input[type=password]{width:100%;box-sizing:border-box;font-size:1rem;padding:.75rem;border:1px solid #c9d3e3;border-radius:10px;background:#fff}");
  page += F("button{width:100%;margin-top:1.2rem;padding:.9rem;font-size:1rem;border:0;border-radius:10px;background:#4870f0;color:#fff}");
  page += F("button.busy,button:disabled{opacity:.55}");
  page += F(".reading{font-size:4.2rem;line-height:1;font-weight:600;margin:1rem 0 .3rem}");
  page += F(".reading span{font-size:1.5rem;color:#4870f0;margin-left:.2rem}");
  page += F(".err{background:#fdecec;color:#9d1c1c;padding:.75rem .85rem;border-radius:10px}");
  page += F("a{color:#4870f0}.show{font-weight:400;font-size:.9rem}");
  page += F("</style></head><body><main>");
  page += body;
  page += F("</main></body></html>");
  return page;
}

static String tempText() {
  float c = 0;
  if (!readTemp(&c)) return String("--");
  char buf[16];
  snprintf(buf, sizeof(buf), "%.0f", c);
  return String(buf);
}

static String tempPage(bool live) {
  String body;
  body.reserve(320);
  body += F("<h1>Temperature</h1><p class=reading>");
  body += tempText();
  body += F("<span>&deg;C</span></p><p>");
  body += live ? F("Connected to ") : F("Joined ");
  body += htmlEscape(wifiSsid);
  body += F(".");
  if (!live) {
    body += F(" The screen is showing the temperature. On that Wi-Fi, open http://");
    body += WiFi.localIP().toString();
    body += F("/");
  }
  body += F("</p>");
  if (serverUrl[0]) {
    body += F("<p>Server ");
    body += htmlEscape(serverUrl);
    body += F("</p>");
  }
  if (deviceId[0]) {
    body += F("<p>Device ");
    body += htmlEscape(deviceId);
    body += F("</p>");
  }
  if (sensorName[0]) {
    body += F("<p>Sensor ");
    body += htmlEscape(sensorName);
    body += F("</p>");
  }
  return pageWrap("Temperature", live, body);
}

static bool validServer(const String &url) {
  if (url.length() < 8 || url.length() > 128) return false;
  if (url.indexOf(' ') >= 0) return false;
  return url.startsWith("https://") || url.startsWith("http://");
}

static String setupPage(const char *error, bool rescan, const char *keptUrl) {
  bool stale = netsAt != 0 && millis() - netsAt >= 20000;
  if (rescan || netsAt == 0 || (error == nullptr && stale)) scanNets(true);
  String origin = String("http://") + WiFi.softAPIP().toString();
  String body;
  body.reserve(1100 + (size_t)netCount * 80);
  body += F("<h1>Wi-Fi setup</h1>");
  body += F("<p>Choose the network this sensor should join, then enter the server address.</p>");
  if (deviceId[0]) {
    body += F("<p>Device ID</p><p class=reading style=\"font-size:1.8rem;letter-spacing:.04em\">");
    body += htmlEscape(deviceId);
    body += F("</p><p>Register this id with a name on the temperature page. Until then the server rejects readings.</p>");
  }
  if (error && error[0]) {
    body += F("<p class=err>");
    body += error;
    body += F("</p>");
  }
  body += F("<form method=post action=\"");
  body += origin;
  body += F("/save\">");
  if (netCount == 0) {
    body += F("<p>No networks found. Rescan and try again.</p>");
  } else {
    body += F("<label for=ssid>Network</label><select id=ssid name=ssid>");
    for (int i = 0; i < netCount; i++) {
      String name = htmlEscape(nets[i].ssid);
      body += F("<option value=\"");
      body += name;
      body += F("\">");
      body += name;
      if (nets[i].open) body += F(" (open)");
      else {
        body += F(" (");
        body += String((int)nets[i].rssi);
        body += F(" dBm)");
      }
      body += F("</option>");
    }
    body += F("</select>");
    body += F("<label for=pass>Password</label>");
    body += F("<input id=pass name=pass type=password maxlength=63 autocomplete=off>");
    body += F("<p>Leave the password empty for an open network.</p>");
    body += F("<label class=show><input type=checkbox onclick=\"var p=document.getElementById('pass');p.type=this.checked?'text':'password'\"> Show password</label>");
    body += F("<label for=url>Server address</label>");
    body += F("<input id=url name=url type=url maxlength=128 inputmode=url autocapitalize=none autocorrect=off spellcheck=false placeholder=\"https://myresturant.com\" value=\"");
    body += htmlEscape(keptUrl ? keptUrl : "");
    body += F("\">");
    body += F("<button id=connect type=submit>Connect</button>");
    body += F("<script>document.querySelector('form').onsubmit=function(){var b=document.getElementById('connect');if(b.dataset.busy){event.preventDefault();return}b.dataset.busy='1';b.textContent='connecting...';b.className='busy';setTimeout(function(){b.disabled=true},0)}</script>");
  }
  body += F("</form>");
  body += F("<p><a href=\"");
  body += origin;
  body += F("/?scan=1\">Rescan networks</a></p>");
  return pageWrap("Wi-Fi setup", false, body);
}

static void sendHtml(const String &body) {
  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "text/html; charset=utf-8", body);
}

static bool captiveRedirect() {
  if (uiMode != UI_PORTAL) return false;
  String host = server.hostHeader();
  int colon = host.lastIndexOf(':');
  if (colon > 0) host = host.substring(0, colon);
  String ip = WiFi.softAPIP().toString();
  if (host.length() == 0 || host == ip) return false;
  server.sendHeader("Location", String("http://") + ip + "/", true);
  server.sendHeader("Cache-Control", "no-store");
  server.send(302, "text/plain", "");
  server.client().stop();
  return true;
}

static char shownTemp[12] = "";
static char shownHumidity[8] = "";
// No humidity sensor is fitted yet, so this is a placeholder percentage,
// refreshed with each post.
static int humidity = 55;

static void drawLiveReading(bool force) {
  float celsius = 0;
  bool ok = readTemp(&celsius);
  char temp[12];
  if (ok) snprintf(temp, sizeof(temp), "%d", (int)lroundf(celsius));
  else snprintf(temp, sizeof(temp), "--");
  char hum[8];
  snprintf(hum, sizeof(hum), "%d", humidity);

  if (force || strcmp(temp, shownTemp) != 0) {
    TEMP_BOX.draw(temp);
    ledForTemp(celsius, ok);
    strncpy(shownTemp, temp, sizeof(shownTemp) - 1);
    shownTemp[sizeof(shownTemp) - 1] = '\0';
    Serial.println(ok ? temp : "read failed");
  }
  if (force || strcmp(hum, shownHumidity) != 0) {
    HUM_BOX.draw(hum);
    strncpy(shownHumidity, hum, sizeof(shownHumidity) - 1);
    shownHumidity[sizeof(shownHumidity) - 1] = '\0';
  }
}

static void beginTemperatureUi(bool closePortal) {
  uiMode = UI_RUN;
  showedConnectFail = false;
  WiFi.setAutoReconnect(true);
  if (!httpOn) {
    server.begin();
    httpOn = true;
  }
  IPAddress lan = WiFi.localIP();
  paintFrame();
  drawLiveReading(true);
  // Keep the hotspot up long enough for the phone to render the page.
  if (closePortal) {
    delay(1000);
    if (dnsOn) {
      dnsServer.stop();
      dnsOn = false;
    }
    WiFi.softAPdisconnect(true);
    if (WiFi.status() != WL_CONNECTED) {
      lastWifiBegin = millis();
      WiFi.begin(wifiSsid, wifiPass);
    }
  }
  Serial.print("temperature at http://");
  Serial.println(lan);
}

static void keepSta() {
  if (wifiSsid[0] == '\0' || WiFi.status() == WL_CONNECTED) return;
  if (millis() - lastWifiBegin < 15000) return;
  lastWifiBegin = millis();
  WiFi.begin(wifiSsid, wifiPass);
}

static void startSta() {
  uiMode = UI_CONNECT;
  connectStarted = millis();
  lastWifiBegin = connectStarted;
  showedConnectFail = false;
  char label[33];
  screenText(label, sizeof(label), wifiSsid);
  drawLines("CONNECTING", label, nullptr);
  ledWrite(0, 0, 48);
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  WiFi.setHostname("temp-sensor");
  WiFi.setAutoReconnect(true);
  WiFi.begin(wifiSsid, wifiPass);
  Serial.print("joining ");
  Serial.println(wifiSsid);
}

static void startPortal() {
  uiMode = UI_PORTAL;
  const IPAddress ip(192, 168, 4, 1);
  const IPAddress mask(255, 255, 255, 0);
  WiFi.mode(WIFI_AP_STA);
  WiFi.setSleep(false);
  WiFi.setAutoReconnect(false);
  if (!WiFi.softAPConfig(ip, ip, mask, IPAddress(192, 168, 4, 2), ip)) {
    Serial.println("AP address failed");
  }
  if (!WiFi.softAP(AP_SSID, AP_PASS, 6)) Serial.println("AP start failed");
  WiFi.softAPsetHostname("temp-sensor");
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 4, 2)
  if (!WiFi.AP.enableDhcpCaptivePortal()) Serial.println("captive dhcp failed");
#endif
  dnsServer.setTTL(30);
  dnsServer.setErrorReplyCode(DNSReplyCode::NoError);
  dnsOn = dnsServer.start(53, "*", WiFi.softAPIP());
  if (!httpOn) {
    server.begin();
    httpOn = true;
  }
  ledSetupFade();
  drawPortal();
  Serial.print("setup hotspot ");
  Serial.print(AP_SSID);
  Serial.print(" at ");
  Serial.println(WiFi.softAPIP());
}

static void handleRoot() {
  if (uiMode == UI_RUN) {
    sendHtml(tempPage(true));
    return;
  }
  if (captiveRedirect()) return;
  sendHtml(setupPage(nullptr, server.hasArg("scan"), nullptr));
}

static void handleSave() {
  if (uiMode != UI_PORTAL) {
    server.send(404, "text/plain", "Not found");
    return;
  }
  String chosen = server.arg("ssid");
  chosen.trim();
  String pass = server.arg("pass");
  String url = server.arg("url");
  url.trim();
  if (chosen.length() == 0 || chosen.length() > 32 || pass.length() > 63) {
    sendHtml(setupPage("Choose a network.", false, url.c_str()));
    return;
  }
  if (!validServer(url)) {
    sendHtml(setupPage("Enter a server address like https://myresturant.com.", false, url.c_str()));
    return;
  }

  char ssidBuf[33];
  char passBuf[64];
  chosen.toCharArray(ssidBuf, sizeof(ssidBuf));
  pass.toCharArray(passBuf, sizeof(passBuf));

  WiFi.setAutoReconnect(false);
  WiFi.disconnect(false, false);
  WiFi.begin(ssidBuf, passBuf);
  lastWifiBegin = millis();
  char label[33];
  screenText(label, sizeof(label), ssidBuf);
  drawLines("CONNECTING", label, nullptr);

  bool joined = false;
  uint32_t start = millis();
  while (millis() - start < JOIN_TIMEOUT_MS) {
    if (WiFi.status() == WL_CONNECTED && WiFi.localIP() != IPAddress(0, 0, 0, 0)) {
      joined = true;
      break;
    }
    ledSetupFade();
    pollResetButton();
    delay(40);
  }

  if (!joined) {
    WiFi.disconnect(false, false);
    drawPortal();
    sendHtml(setupPage("Could not join that network. Check the name and password.", false, url.c_str()));
    return;
  }

  if (!saveWifi(ssidBuf, passBuf, url.c_str(), "")) Serial.println("could not store wifi");
  // Answer while the phone is still on the hotspot. The UI closes it after.
  sendHtml(tempPage(false));
  server.client().stop();
  beginTemperatureUi(true);
}

static void handleNotFound() {
  if (server.uri() == "/favicon.ico") {
    server.send(204, "text/plain", "");
    return;
  }
  if (uiMode == UI_RUN) {
    server.send(404, "text/plain", "Not found");
    return;
  }
  if (captiveRedirect()) return;
  sendHtml(setupPage(nullptr, false, nullptr));
}

static uint32_t lastTempPost = 0;
static bool sendFailed = false;

static bool wifiOnline() {
  return WiFi.status() == WL_CONNECTED && WiFi.localIP() != IPAddress(0, 0, 0, 0);
}

// The chain means the server is not taking readings. With Wi-Fi down the
// Wi-Fi icon already says why, so the chain stays off.
static bool linkBroken() {
  return serverUrl[0] && sendFailed && wifiOnline();
}

static void postTemperature() {
  if (uiMode != UI_RUN) return;
  if (!serverUrl[0] || !deviceId[0]) return;
  if (WiFi.status() != WL_CONNECTED || WiFi.localIP() == IPAddress(0, 0, 0, 0)) return;
  if (lastTempPost != 0 && millis() - lastTempPost < 60000) return;

  float celsius = 0;
  if (!readTemp(&celsius)) return;
  int whole = (int)lroundf(celsius);
  humidity = (int)random(50, 60);

  String url = serverUrl;
  while (url.endsWith("/")) url.remove(url.length() - 1);
  url += "/api/v1/sensors/tempretures";

  char body[128];
  snprintf(body, sizeof(body), "{\"id\":\"%s\",\"tempreture\":%d,\"humidity\":%d}", deviceId, whole, humidity);

  WiFiClient plain;
  WiFiClientSecure tls;
  HTTPClient http;
  bool begun = false;
  if (url.startsWith("https://")) {
    tls.setInsecure();
    begun = http.begin(tls, url);
  } else {
    begun = http.begin(plain, url);
  }
  if (!begun) {
    Serial.println("post url rejected");
    sendFailed = true;
    lastTempPost = millis();
    return;
  }
  http.setConnectTimeout(5000);
  http.setTimeout(8000);
  http.addHeader("Content-Type", "application/json");
  int code = http.POST((uint8_t *)body, strlen(body));
  http.end();
  lastTempPost = millis();
  sendFailed = code < 200 || code >= 300;
  Serial.print("post ");
  Serial.print(code);
  Serial.print(' ');
  Serial.println(body);
}

void setup() {
  Serial.begin(115200);
  lcdInit();
  touchInit();
  loadBackground();
  ledInit();
  if (!tempInit()) Serial.println("temperature sensor failed to start");
  pinMode(PIN_BOOT, INPUT_PULLUP);
  fillRect(0, 0, LCD_W, LCD_H, COL_BG);
  WiFi.persistent(false);
  WiFi.mode(WIFI_STA);
  captureDeviceId();
  WiFi.setMinSecurity(WIFI_AUTH_OPEN);
  WiFi.setScanMethod(WIFI_ALL_CHANNEL_SCAN);
  server.on("/", HTTP_GET, handleRoot);
  server.on("/save", handleSave);
  server.onNotFound(handleNotFound);
  if (loadWifi()) startSta();
  else startPortal();
}

void loop() {
  pollResetButton();
  pollTouch();
  if (heartOn) {
    if (uiMode == UI_PORTAL) server.handleClient();
    else if (uiMode == UI_RUN) {
      server.handleClient();
      keepSta();
      postTemperature();
    } else {
      keepSta();
    }
    if (uiMode == UI_PORTAL) ledSetupFade();
    delay(10);
    return;
  }

  if (uiMode == UI_PORTAL) {
    // DNS answers from the network task. This loop only serves the page.
    server.handleClient();
    ledSetupFade();
    delay(2);
    return;
  }

  if (uiMode == UI_CONNECT) {
    if (WiFi.status() == WL_CONNECTED && WiFi.localIP() != IPAddress(0, 0, 0, 0)) {
      beginTemperatureUi(false);
    } else {
      if (!showedConnectFail && millis() - connectStarted > 15000) {
        showedConnectFail = true;
        drawLines("NO WIFI", "HOLD BUTTON", "FOR 10 SECONDS");
        ledWrite(80, 0, 0);
      }
      keepSta();
      delay(20);
      return;
    }
  }

  server.handleClient();
  keepSta();
  drawLiveReading(false);
  postTemperature();
  drawBrokenConnection(linkBroken());
  drawWifiOffline(!wifiOnline());

  uint32_t rest = millis();
  while (millis() - rest < 1000) {
    server.handleClient();
    pollResetButton();
    pollTouch();
    if (heartOn) break;
    keepSta();
    delay(10);
  }
}
