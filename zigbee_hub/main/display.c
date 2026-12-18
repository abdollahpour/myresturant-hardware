#include <string.h>
#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "driver/gpio.h"
#include "driver/spi_master.h"
#include "driver/ledc.h"
#include "driver/i2c_master.h"
#include "esp_log.h"
#include "esp_flash.h"
#include "display.h"
#include "portal.h"

/* Same panels as esp32_temp.ino. A 4MB chip is the plain ST7789 LCD-1.47.
   An 8MB chip is the JD9853 Touch-LCD-1.47. Both glasses are 172x320. */
static const char *TAG = "lcd";

#define PIN_TF_CS 4
#define LCD_W 172
#define LCD_H 320
#define COL_OFFSET 34
#define SCALE 2
#define GLYPH_H (7 * SCALE)
#define ADVANCE (5 * SCALE + 1)
#define MAX_ROWS 16
#define CYCLE_MS 10000
#define STRIP_MAX_H 48

/* Card colours, matched to the sensor screen: cream, yellow, mint. */
static const uint16_t COL_BG = 0x0000;
static const uint16_t COL_FG = 0xFFFF;
static const uint16_t COL_DIM = 0x8C71;
static const uint16_t COL_OK = 0x05EA;
static const uint16_t COL_BLACK = 0x0000;
static const uint16_t COL_CREAM = 0xFFB8;
static const uint16_t COL_YELLOW = 0xF70C;
static const uint16_t COL_MINT = 0xAF7A;
static const uint16_t COL_ROSE = 0xC36C;
static const uint16_t COL_TEAL = 0x24B1;
static const uint16_t COL_RED = 0xD165;
static const uint16_t COL_SHINE = 0xFD54;
static const uint16_t COL_GLASS = 0x6B6E;
static const uint16_t COL_BLUE = 0x24FB;
static const uint16_t COL_BLUE_DK = 0x13B6;
static const uint16_t COL_DROP_HI = 0xE7DF;
static const uint16_t COL_WIFI_OFF = 0xB52F;

#define HEADER_H 52
#define TEMP_Y 52
#define TEMP_H 124
#define HUM_Y 176
#define HUM_H 100
#define FOOT_Y 276

enum { MSG_WIFI = 1, MSG_READING = 2, MSG_HUM = 3, MSG_PORTAL = 4, MSG_NOTE = 5, MSG_NEXT = 6, MSG_SEARCH = 7, MSG_EXPECT = 8 };

#define TP_SDA 18
#define TP_SCL 19
#define TP_RST 20
#define TP_INT 21
#define TP_ADDR 0x63

typedef struct {
    uint8_t which;
    float value;
    char text[20];
} disp_msg_t;

/* QR for WIFI:T:nopass;S:ZigbeeHub;; version 3, ECC M, 29x29, row-major, MSB first.
   _Static_assert keeps the on-screen name the same length as the encoded one. */
_Static_assert(sizeof(PORTAL_SSID) == sizeof("ZigbeeHub"), "regenerate the setup QR");
#define QR_N 29
static const uint8_t QR_BITS[] = {
    0xfe, 0x31, 0xa3, 0xfc, 0x16, 0xce, 0x10, 0x6e, 0xa7, 0xa8, 0xbb, 0x74,
    0x58, 0xa5, 0xdb, 0xa4, 0xc7, 0x2e, 0xc1, 0x0b, 0x49, 0x07, 0xfa, 0xaa,
    0xaf, 0xe0, 0x07, 0x79, 0x00, 0x76, 0x59, 0x18, 0x32, 0xe4, 0x45, 0xad,
    0xab, 0xe5, 0x21, 0x1d, 0x4b, 0xe1, 0x46, 0x20, 0xbd, 0xc5, 0xda, 0x5a,
    0xd5, 0xdb, 0x05, 0xf9, 0x29, 0xe2, 0x73, 0x3d, 0xbf, 0x8b, 0x72, 0xaa,
    0xf5, 0xab, 0xe0, 0x94, 0x28, 0xe9, 0xa9, 0x79, 0xf8, 0x3a, 0x04, 0xf4,
    0xf6, 0xec, 0x45, 0xfe, 0x00, 0x71, 0x04, 0x63, 0xf8, 0x0b, 0x6a, 0x50,
    0x55, 0x35, 0x10, 0xba, 0x67, 0x2f, 0x9d, 0xd4, 0x05, 0x25, 0xae, 0xb3,
    0x72, 0x1b, 0x05, 0x25, 0x13, 0xaf, 0xe4, 0x7f, 0xd9, 0x00,
};

/* 5x7, bit 4 is the left pixel. */
typedef struct {
    char ch;
    uint8_t row[7];
} glyph_t;

static const glyph_t FONT[] = {
    {' ', {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00}},
    {'-', {0x00, 0x00, 0x00, 0x1F, 0x00, 0x00, 0x00}},
    {'.', {0x00, 0x00, 0x00, 0x00, 0x00, 0x0C, 0x0C}},
    {':', {0x00, 0x0C, 0x0C, 0x00, 0x0C, 0x0C, 0x00}},
    {'%', {0x19, 0x1A, 0x04, 0x08, 0x04, 0x0B, 0x13}},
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
    {'B', {0x1E, 0x11, 0x11, 0x1E, 0x11, 0x11, 0x1E}},
    {'C', {0x0E, 0x11, 0x10, 0x10, 0x10, 0x11, 0x0E}},
    {'D', {0x1E, 0x11, 0x11, 0x11, 0x11, 0x11, 0x1E}},
    {'E', {0x1F, 0x10, 0x10, 0x1E, 0x10, 0x10, 0x1F}},
    {'F', {0x1F, 0x10, 0x10, 0x1E, 0x10, 0x10, 0x10}},
    {'G', {0x0E, 0x11, 0x10, 0x17, 0x11, 0x11, 0x0E}},
    {'H', {0x11, 0x11, 0x11, 0x1F, 0x11, 0x11, 0x11}},
    {'I', {0x0E, 0x04, 0x04, 0x04, 0x04, 0x04, 0x0E}},
    {'J', {0x07, 0x02, 0x02, 0x02, 0x02, 0x12, 0x0C}},
    {'K', {0x11, 0x12, 0x14, 0x18, 0x14, 0x12, 0x11}},
    {'L', {0x10, 0x10, 0x10, 0x10, 0x10, 0x10, 0x1F}},
    {'M', {0x11, 0x1B, 0x15, 0x15, 0x11, 0x11, 0x11}},
    {'N', {0x11, 0x19, 0x15, 0x13, 0x11, 0x11, 0x11}},
    {'O', {0x0E, 0x11, 0x11, 0x11, 0x11, 0x11, 0x0E}},
    {'P', {0x1E, 0x11, 0x11, 0x1E, 0x10, 0x10, 0x10}},
    {'Q', {0x0E, 0x11, 0x11, 0x11, 0x15, 0x12, 0x0D}},
    {'R', {0x1E, 0x11, 0x11, 0x1E, 0x14, 0x12, 0x11}},
    {'S', {0x0E, 0x11, 0x10, 0x0E, 0x01, 0x11, 0x0E}},
    {'T', {0x1F, 0x04, 0x04, 0x04, 0x04, 0x04, 0x04}},
    {'U', {0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x0E}},
    {'V', {0x11, 0x11, 0x11, 0x11, 0x0A, 0x0A, 0x04}},
    {'W', {0x11, 0x11, 0x11, 0x15, 0x15, 0x1B, 0x11}},
    {'X', {0x11, 0x11, 0x0A, 0x04, 0x0A, 0x11, 0x11}},
    {'Y', {0x11, 0x11, 0x0A, 0x04, 0x04, 0x04, 0x04}},
    {'Z', {0x1F, 0x01, 0x02, 0x04, 0x08, 0x10, 0x1F}},
};

static int s_mosi, s_sclk, s_miso, s_cs, s_dc, s_rst, s_bl, s_boot;
static bool s_touch;
static spi_device_handle_t s_spi;
static QueueHandle_t s_q;

static bool s_wifi;
static bool s_search;
static bool s_portal;
static char s_note[sizeof(((disp_msg_t *)0)->text)];
typedef struct {
    char id[9];
    float temp;
    float hum;
    bool have_temp;
    bool have_hum;
} sensor_row_t;

static sensor_row_t s_rows[MAX_ROWS];
static int s_rows_n;
static int s_show;
static TickType_t s_next_cycle;
static i2c_master_dev_handle_t s_tp;
/* Background, labels, and the Wi-Fi mark stay put. Only the id and the
   two readings are painted again, so a sensor change does not flash. */
static bool s_chrome;
static char s_paint_id[16];
static char s_paint_temp[16];
static char s_paint_hum[16];

int hub_boot_gpio(void)
{
    return s_boot ? s_boot : 9;
}

static const uint8_t *glyph_rows(char ch)
{
    if (ch >= 'a' && ch <= 'z') ch = (char)(ch - 'a' + 'A');
    for (size_t i = 0; i < sizeof(FONT) / sizeof(FONT[0]); i++) {
        if (FONT[i].ch == ch) return FONT[i].row;
    }
    return FONT[0].row;
}

static void lcd_chunk(const uint8_t *data, size_t len)
{
    while (len) {
        size_t n = len > 4000 ? 4000 : len;
        spi_transaction_t t = {0};
        t.length = n * 8;
        t.tx_buffer = data;
        spi_device_transmit(s_spi, &t);
        data += n;
        len -= n;
    }
}

static void lcd_write(int dc, const uint8_t *data, size_t len)
{
    gpio_set_level(s_dc, dc);
    gpio_set_level(s_cs, 0);
    lcd_chunk(data, len);
    gpio_set_level(s_cs, 1);
}

static void lcd_cmd(uint8_t cmd)
{
    lcd_write(0, &cmd, 1);
}

static void lcd_cmd_data(uint8_t cmd, const uint8_t *data, size_t len)
{
    lcd_cmd(cmd);
    if (len) lcd_write(1, data, len);
}

/* Portrait. MV swaps the axes so the 34-pixel offset lands on the short side. */
static void lcd_window(int x, int y, int w, int h)
{
    uint16_t y0 = (uint16_t)y;
    uint16_t y1 = (uint16_t)(y + h - 1);
    uint16_t col0 = (uint16_t)(x + COL_OFFSET);
    uint16_t col1 = (uint16_t)(x + w - 1 + COL_OFFSET);
    uint8_t caset[4] = { (uint8_t)(y0 >> 8), (uint8_t)y0, (uint8_t)(y1 >> 8), (uint8_t)y1 };
    uint8_t raset[4] = { (uint8_t)(col0 >> 8), (uint8_t)col0, (uint8_t)(col1 >> 8), (uint8_t)col1 };
    lcd_cmd_data(0x2A, caset, 4);
    lcd_cmd_data(0x2B, raset, 4);
    lcd_cmd(0x2C);
}

static void fill_rect(int x, int y, int w, int h, uint16_t color)
{
    if (w <= 0 || h <= 0) return;
    if (x < 0) { w += x; x = 0; }
    if (y < 0) { h += y; y = 0; }
    if (x + w > LCD_W) w = LCD_W - x;
    if (y + h > LCD_H) h = LCD_H - y;
    if (w <= 0 || h <= 0) return;

    static uint8_t row[LCD_W * 2];
    uint8_t hi = (uint8_t)(color >> 8);
    uint8_t lo = (uint8_t)color;
    for (int i = 0; i < w; i++) {
        row[i * 2] = hi;
        row[i * 2 + 1] = lo;
    }

    lcd_window(x, y, w, h);
    gpio_set_level(s_dc, 1);
    gpio_set_level(s_cs, 0);
    for (int r = 0; r < h; r++) lcd_chunk(row, (size_t)w * 2);
    gpio_set_level(s_cs, 1);
}

/* The glass walks memory down a column, then across. A row-major bitmap
   lands as broken stripes. pitch is the step from one glyph to the next. */
static void draw_text_pitch(int x, int y, const char *text, uint16_t color, int pitch)
{
    static uint8_t buf[LCD_W * GLYPH_H * 2];
    uint8_t hi = (uint8_t)(color >> 8);
    uint8_t lo = (uint8_t)color;
    uint8_t bg_hi = (uint8_t)(COL_BG >> 8);
    uint8_t bg_lo = (uint8_t)COL_BG;
    for (int i = 0; i < LCD_W * GLYPH_H; i++) {
        buf[i * 2] = bg_hi;
        buf[i * 2 + 1] = bg_lo;
    }

    int cx = x;
    for (const char *p = text; *p && cx < LCD_W; p++) {
        const uint8_t *rows = glyph_rows(*p);
        for (int row = 0; row < 7; row++) {
            for (int col = 0; col < 5; col++) {
                if (!(rows[row] & (0x10 >> col))) continue;
                for (int sy = 0; sy < SCALE; sy++) {
                    for (int sx = 0; sx < SCALE; sx++) {
                        int px = cx + col * SCALE + sx;
                        int py = row * SCALE + sy;
                        if (px < 0 || px >= LCD_W || py < 0 || py >= GLYPH_H) continue;
                        int i = (px * GLYPH_H + py) * 2;
                        buf[i] = hi;
                        buf[i + 1] = lo;
                    }
                }
            }
        }
        cx += pitch;
    }

    lcd_window(0, y, LCD_W, GLYPH_H);
    gpio_set_level(s_dc, 1);
    gpio_set_level(s_cs, 0);
    lcd_chunk(buf, sizeof(buf));
    gpio_set_level(s_cs, 1);
}

static void draw_text(int x, int y, const char *text, uint16_t color)
{
    draw_text_pitch(x, y, text, color, ADVANCE);
}

static bool qr_dark(int x, int y)
{
    int bit = y * QR_N + x;
    return (QR_BITS[bit >> 3] & (uint8_t)(0x80 >> (bit & 7))) != 0;
}

/* White card, black modules. The glass stores each column top to bottom. */
static void draw_qr_card(int ox, int oy)
{
    const int scale = 4;
    const int quiet = 4;
    const int card = (QR_N + quiet * 2) * scale;
    static uint8_t col[160 * 2];

    lcd_window(ox, oy, card, card);
    gpio_set_level(s_dc, 1);
    gpio_set_level(s_cs, 0);
    for (int x = 0; x < card; x++) {
        for (int y = 0; y < card; y++) {
            int mx = x / scale - quiet;
            int my = y / scale - quiet;
            bool dark = mx >= 0 && my >= 0 && mx < QR_N && my < QR_N && qr_dark(mx, my);
            col[y * 2] = dark ? 0x00 : 0xFF;
            col[y * 2 + 1] = dark ? 0x00 : 0xFF;
        }
        lcd_chunk(col, (size_t)card * 2);
    }
    gpio_set_level(s_cs, 1);
}

static void draw_footer(void)
{
    fill_rect(0, 260, LCD_W, LCD_H - 260, COL_BG);
    draw_text(4, 268, s_note[0] ? s_note : "HOLD BOOT", s_note[0] ? COL_FG : COL_DIM);
    draw_text(4, 292, "10S RESET", COL_DIM);
}

static void draw_portal(void)
{
    s_note[0] = 0;
    fill_rect(0, 0, LCD_W, LCD_H, COL_BG);
    draw_text(4, 2, "SSID", COL_DIM);
    draw_text(4, 16, PORTAL_SSID, COL_OK);
    draw_text(4, 32, "PASSWORD", COL_DIM);
    draw_text(4, 46, "NONE", COL_OK);
    draw_qr_card((LCD_W - (QR_N + 8) * 4) / 2, 64);
    draw_text(4, 220, "192.168.4.1", COL_DIM);
    draw_footer();
}

/* Column-major strip. The glass walks each column top to bottom. */
static uint8_t s_strip[LCD_W * STRIP_MAX_H * 2];
static int s_sh;

static void px(int x, int y, uint16_t color)
{
    if ((unsigned)x >= LCD_W || (unsigned)y >= (unsigned)s_sh) return;
    int i = (x * s_sh + y) * 2;
    s_strip[i] = (uint8_t)(color >> 8);
    s_strip[i + 1] = (uint8_t)color;
}

static void strip_begin(int h, uint16_t bg)
{
    if (h > STRIP_MAX_H) h = STRIP_MAX_H;
    if (h < 1) h = 1;
    s_sh = h;
    uint8_t hi = (uint8_t)(bg >> 8);
    uint8_t lo = (uint8_t)bg;
    int n = LCD_W * h;
    for (int i = 0; i < n; i++) {
        s_strip[i * 2] = hi;
        s_strip[i * 2 + 1] = lo;
    }
}

static void strip_end(int y)
{
    if (y < 0) y = 0;
    if (y + s_sh > LCD_H) return;
    lcd_window(0, y, LCD_W, s_sh);
    gpio_set_level(s_dc, 1);
    gpio_set_level(s_cs, 0);
    lcd_chunk(s_strip, (size_t)LCD_W * s_sh * 2);
    gpio_set_level(s_cs, 1);
}

static int glyph_gap(int scale)
{
    if (scale >= 4) return 3;
    if (scale >= 3) return 2;
    return 1;
}

static int text_w(const char *text, int scale)
{
    int n = (int)strlen(text);
    if (n <= 0) return 0;
    return n * 5 * scale + (n - 1) * glyph_gap(scale);
}

static void stamp(int x, int y, char ch, int scale, uint16_t color)
{
    const uint8_t *rows = glyph_rows(ch);
    for (int row = 0; row < 7; row++) {
        for (int col = 0; col < 5; col++) {
            if (!(rows[row] & (0x10 >> col))) continue;
            for (int sy = 0; sy < scale; sy++) {
                for (int sx = 0; sx < scale; sx++) {
                    px(x + col * scale + sx, y + row * scale + sy, color);
                }
            }
        }
    }
}

static void stamp_text(int x, int y, const char *text, int scale, uint16_t color)
{
    int step = 5 * scale + glyph_gap(scale);
    for (const char *p = text; *p; p++) {
        stamp(x, y, *p, scale, color);
        x += step;
    }
}

static void stamp_ring(int x, int y, int r, uint16_t color)
{
    int inner = (r - 2) * (r - 2);
    if (inner < 1) inner = 1;
    for (int dy = -r; dy <= r; dy++) {
        for (int dx = -r; dx <= r; dx++) {
            int d = dx * dx + dy * dy;
            if (d >= inner && d <= r * r) px(x + dx, y + dy, color);
        }
    }
}

/* Two rings and a slash. The built-in % glyph turns into a blob at this size. */
static void stamp_percent(int x, int y, int h, uint16_t color)
{
    int r = h >= 40 ? 4 : 3;
    stamp_ring(x + r, y + r + 1, r, color);
    stamp_ring(x + r + 12, y + h - r - 1, r, color);
    int x0 = x + r + 14;
    int x1 = x + r - 2;
    for (int i = 0; i < h; i++) {
        int sx = x0 + (x1 - x0) * i / h;
        px(sx, y + i, color);
        px(sx + 1, y + i, color);
    }
}

static void icon_thermo(int ox, int oy)
{
    int cx = ox + 9;
    for (int y = oy + 1; y <= oy + 21; y++) {
        px(cx - 5, y, COL_GLASS);
        px(cx - 4, y, COL_GLASS);
        px(cx + 4, y, COL_GLASS);
        px(cx + 5, y, COL_GLASS);
    }
    for (int x = cx - 5; x <= cx + 5; x++) {
        px(x, oy + 1, COL_GLASS);
        px(x, oy + 2, COL_GLASS);
    }
    for (int y = oy + 12; y <= oy + 25; y++) {
        px(cx - 1, y, COL_RED);
        px(cx, y, COL_RED);
        px(cx + 1, y, COL_RED);
    }
    int by = oy + 28;
    for (int dy = -8; dy <= 8; dy++) {
        for (int dx = -8; dx <= 8; dx++) {
            int d = dx * dx + dy * dy;
            if (d > 64) continue;
            uint16_t c = d >= 46 ? COL_GLASS : COL_RED;
            if (dx <= -3 && dy <= -3 && d < 28) c = COL_SHINE;
            px(cx + dx, by + dy, c);
        }
    }
}

static void icon_drop(int ox, int oy)
{
    int cx = ox + 11;
    for (int y = 0; y < 14; y++) {
        int half = (y * 11) / 14;
        for (int x = -half; x <= half; x++) px(cx + x, oy + y, COL_BLUE);
    }
    int by = oy + 22;
    for (int dy = -12; dy <= 12; dy++) {
        for (int dx = -12; dx <= 12; dx++) {
            int d = dx * dx + dy * dy;
            if (d > 144) continue;
            uint16_t c = d > 120 ? COL_BLUE_DK : COL_BLUE;
            if (dx <= -4 && dy <= -3 && d < 40) c = COL_DROP_HI;
            px(cx + dx, by + dy, c);
        }
    }
}

static void icon_wifi(int cx, int cy, bool on)
{
    uint16_t col = on ? COL_BLACK : COL_WIFI_OFF;
    for (int band = 0; band < 3; band++) {
        int r = 8 + band * 6;
        int thick = band == 0 ? 2 : 3;
        int inner = (r - thick) * (r - thick);
        for (int dy = -r; dy <= 0; dy++) {
            for (int dx = -r; dx <= r; dx++) {
                int d = dx * dx + dy * dy;
                if (d >= inner && d <= r * r && dy < -1) px(cx + dx, cy + dy, col);
            }
        }
    }
    for (int dy = -3; dy <= 3; dy++) {
        for (int dx = -3; dx <= 3; dx++) {
            if (dx * dx + dy * dy <= 9) px(cx + dx, cy + dy, col);
        }
    }
}

static void paint_header(const char *text)
{
    int h = 21;
    strip_begin(h, COL_CREAM);
    stamp_text((LCD_W - text_w(text, 3)) / 2, 0, text, 3, COL_BLACK);
    if (s_search) {
        for (int dy = -4; dy <= 4; dy++) {
            for (int dx = -4; dx <= 4; dx++) {
                if (dx * dx + dy * dy <= 16) px(LCD_W - 14 + dx, 10 + dy, COL_OK);
            }
        }
    }
    strip_end((HEADER_H - h) / 2);
}

static void paint_label(int y, const char *text, uint16_t fg, uint16_t bg)
{
    strip_begin(14, bg);
    stamp_text((LCD_W - text_w(text, 2)) / 2, 0, text, 2, fg);
    strip_end(y);
}

/* kind 0 = temperature with a degree and C, kind 1 = humidity with %. */
static void paint_value(int y, uint16_t bg, int kind, const char *num, bool have)
{
    int scale = strlen(num) >= 3 ? 5 : 6;
    int nh = 7 * scale;
    int sh = 48;
    int icon_w = kind == 0 ? 22 : 26;
    int extra = 0;
    if (have && kind == 0) extra = 6 + 10 + 3 + text_w("C", 4);
    else if (have && kind == 1) extra = 8 + 24;
    int group = icon_w + 8 + text_w(num, scale) + extra;
    int x = (LCD_W - group) / 2;
    if (x < 2) x = 2;

    strip_begin(sh, bg);
    if (kind == 0) icon_thermo(x, 4);
    else icon_drop(x, 2);
    int base = (sh - nh) / 2;
    if (base < 0) base = 0;
    int nx = x + icon_w + 8;
    stamp_text(nx, base, num, scale, COL_BLACK);
    if (have && kind == 0) {
        int dx = nx + text_w(num, scale) + 6 + 5;
        stamp_ring(dx, base + 7, 5, COL_BLACK);
        stamp_text(dx + 8, base + nh - 28, "C", 4, COL_BLACK);
    } else if (have && kind == 1) {
        stamp_percent(nx + text_w(num, scale) + 6, base, nh, COL_BLACK);
    }
    strip_end(y);
}

static void paint_wifi(void)
{
    int h = 36;
    strip_begin(h, COL_CREAM);
    icon_wifi(LCD_W / 2, h - 6, s_wifi);
    strip_end(LCD_H - h);
}

static int round_to_int(float v)
{
    return (int)(v >= 0.f ? v + 0.5f : v - 0.5f);
}

static void draw_chrome(void)
{
    fill_rect(0, 0, LCD_W, HEADER_H, COL_CREAM);
    fill_rect(0, TEMP_Y, LCD_W, TEMP_H, COL_YELLOW);
    fill_rect(0, HUM_Y, LCD_W, HUM_H, COL_MINT);
    fill_rect(0, FOOT_Y, LCD_W, LCD_H - FOOT_Y, COL_CREAM);
    paint_label(TEMP_Y + 8, "TEMPRETURE", COL_ROSE, COL_YELLOW);
    paint_label(HUM_Y + 6, "HUMIDITY", COL_TEAL, COL_MINT);
    paint_wifi();
    s_chrome = true;
    s_paint_id[0] = 0;
    s_paint_temp[0] = 0;
    s_paint_hum[0] = 0;
}

/* Repaint the id and whichever reading actually changed. */
static void draw_readings(void)
{
    if (s_rows_n > 0 && s_show >= s_rows_n) s_show = 0;
    const sensor_row_t *s = s_rows_n > 0 ? &s_rows[s_show] : NULL;
    char num[8];
    char key[16];

    snprintf(key, sizeof(key), "%d:%s", s_search ? 1 : 0, s ? s->id : "WAITING");
    if (strcmp(s_paint_id, key) != 0) {
        paint_header(s ? s->id : "WAITING");
        snprintf(s_paint_id, sizeof(s_paint_id), "%s", key);
    }

    if (s && s->have_temp) snprintf(num, sizeof(num), "%d", round_to_int(s->temp));
    else snprintf(num, sizeof(num), "--");
    snprintf(key, sizeof(key), "%d:%s", (s && s->have_temp) ? 1 : 0, num);
    if (strcmp(s_paint_temp, key) != 0) {
        paint_value(TEMP_Y + 32, COL_YELLOW, 0, num, s && s->have_temp);
        snprintf(s_paint_temp, sizeof(s_paint_temp), "%s", key);
    }

    if (s && s->have_hum) snprintf(num, sizeof(num), "%d", round_to_int(s->hum));
    else snprintf(num, sizeof(num), "--");
    snprintf(key, sizeof(key), "%d:%s", (s && s->have_hum) ? 1 : 0, num);
    if (strcmp(s_paint_hum, key) != 0) {
        paint_value(HUM_Y + 28, COL_MINT, 1, num, s && s->have_hum);
        snprintf(s_paint_hum, sizeof(s_paint_hum), "%s", key);
    }
}

static void draw_card(void)
{
    if (!s_chrome) draw_chrome();
    draw_readings();
}

static void arm_cycle(void)
{
    s_next_cycle = xTaskGetTickCount() + pdMS_TO_TICKS(CYCLE_MS);
}

static bool row_live(int i)
{
    return i >= 0 && i < s_rows_n && (s_rows[i].have_temp || s_rows[i].have_hum);
}

/* A sensor that never answers stays in the list, but the card moves on
   to one that has a reading. */
static void show_next(void)
{
    if (s_portal || s_rows_n < 2) return;
    bool any_live = false;
    for (int i = 0; i < s_rows_n; i++) {
        if (row_live(i)) any_live = true;
    }
    for (int n = 1; n <= s_rows_n; n++) {
        int i = (s_show + n) % s_rows_n;
        if (any_live && !row_live(i)) continue;
        s_show = i;
        draw_readings();
        return;
    }
}

static void show_slot(int slot)
{
    if (slot < 0) return;
    if (slot != s_show && row_live(slot) && !row_live(s_show)) s_show = slot;
    if (slot == s_show) draw_readings();
}

static int row_for(const char *id)
{
    for (int i = 0; i < s_rows_n; i++) {
        if (strcmp(s_rows[i].id, id) == 0) return i;
    }
    if (s_rows_n >= MAX_ROWS) return -1;
    int slot = s_rows_n++;
    snprintf(s_rows[slot].id, sizeof(s_rows[slot].id), "%s", id);
    s_rows[slot].have_temp = false;
    s_rows[slot].have_hum = false;
    return slot;
}

static void note_temp(const char *id, float celsius)
{
    int slot = row_for(id);
    if (slot < 0) return;
    s_rows[slot].temp = celsius;
    s_rows[slot].have_temp = true;
    show_slot(slot);
}

static void note_hum(const char *id, float percent)
{
    int slot = row_for(id);
    if (slot < 0) return;
    s_rows[slot].hum = percent;
    s_rows[slot].have_hum = true;
    show_slot(slot);
}

static void display_task(void *arg)
{
    (void)arg;
    draw_card();
    arm_cycle();
    disp_msg_t m;
    TickType_t last_tap = 0;
    while (1) {
        TickType_t now = xTaskGetTickCount();
        TickType_t wait = (s_next_cycle > now) ? (s_next_cycle - now) : 0;
        if (xQueueReceive(s_q, &m, wait) != pdTRUE) {
            if (!s_portal) show_next();
            arm_cycle();
            continue;
        }
        if (m.which == MSG_PORTAL) {
            s_portal = true;
            s_chrome = false;
            draw_portal();
        } else if (m.which == MSG_NOTE) {
            if (!s_portal) continue;
            snprintf(s_note, sizeof(s_note), "%s", m.text);
            draw_footer();
        } else if (m.which == MSG_WIFI) {
            bool leave = s_portal;
            s_portal = false;
            s_wifi = m.value != 0.f;
            if (leave || !s_chrome) draw_card();
            else paint_wifi();
        } else if (m.which == MSG_SEARCH) {
            s_search = m.value != 0.f;
            if (!s_portal) draw_readings();
        } else if (s_portal) {
            continue;
        } else if (m.which == MSG_EXPECT) {
            int slot = row_for(m.text);
            if (slot >= 0 && (slot == s_show || s_rows_n == 1)) draw_readings();
        } else if (m.which == MSG_READING) {
            note_temp(m.text, m.value);
        } else if (m.which == MSG_HUM) {
            note_hum(m.text, m.value);
        } else if (m.which == MSG_NEXT) {
            now = xTaskGetTickCount();
            if ((now - last_tap) < pdMS_TO_TICKS(300)) continue;
            last_tap = now;
            show_next();
            arm_cycle();
        }
    }
}

static void select_board(void)
{
    uint32_t flash_bytes = 0;
    esp_flash_get_physical_size(NULL, &flash_bytes);
    s_touch = flash_bytes > 4 * 1024 * 1024;
    if (s_touch) {
        s_mosi = 2; s_sclk = 1; s_miso = 3;
        s_cs = 14; s_dc = 15; s_rst = 22; s_bl = 23; s_boot = 9;
    } else {
        s_mosi = 6; s_sclk = 7; s_miso = 5;
        s_cs = 14; s_dc = 15; s_rst = 21; s_bl = 22; s_boot = 9;
    }
    ESP_LOGI(TAG, "panel %s, flash %u bytes, boot gpio %d",
             s_touch ? "JD9853" : "ST7789", (unsigned)flash_bytes, s_boot);
}

static void backlight_init(void)
{
    ledc_timer_config_t timer = {
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .duty_resolution = LEDC_TIMER_10_BIT,
        .timer_num = LEDC_TIMER_0,
        .freq_hz = 5000,
        .clk_cfg = LEDC_AUTO_CLK,
    };
    ledc_channel_config_t ch = {
        .gpio_num = s_bl,
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .channel = LEDC_CHANNEL_0,
        .intr_type = LEDC_INTR_DISABLE,
        .timer_sel = LEDC_TIMER_0,
        .duty = (1023 * 40) / 100,
        .hpoint = 0,
    };
    if (ledc_timer_config(&timer) != ESP_OK || ledc_channel_config(&ch) != ESP_OK) {
        gpio_set_direction(s_bl, GPIO_MODE_OUTPUT);
        gpio_set_level(s_bl, 1);
    }
}

static void lcd_init_st7789(void)
{
    gpio_set_level(s_rst, 0);
    vTaskDelay(pdMS_TO_TICKS(20));
    gpio_set_level(s_rst, 1);
    vTaskDelay(pdMS_TO_TICKS(120));

    lcd_cmd(0x11);
    vTaskDelay(pdMS_TO_TICKS(120));

    lcd_cmd_data(0x36, (const uint8_t[]){0x30}, 1);
    lcd_cmd_data(0x3A, (const uint8_t[]){0x05}, 1);
    lcd_cmd_data(0xB0, (const uint8_t[]){0x00, 0xE0}, 2);
    lcd_cmd_data(0xB2, (const uint8_t[]){0x0C, 0x0C, 0x00, 0x33, 0x33}, 5);
    lcd_cmd_data(0xB7, (const uint8_t[]){0x35}, 1);
    lcd_cmd_data(0xBB, (const uint8_t[]){0x35}, 1);
    lcd_cmd_data(0xC0, (const uint8_t[]){0x2C}, 1);
    lcd_cmd_data(0xC2, (const uint8_t[]){0x01}, 1);
    lcd_cmd_data(0xC3, (const uint8_t[]){0x13}, 1);
    lcd_cmd_data(0xC4, (const uint8_t[]){0x20}, 1);
    lcd_cmd_data(0xC6, (const uint8_t[]){0x0F}, 1);
    lcd_cmd_data(0xD0, (const uint8_t[]){0xA4, 0xA1}, 2);
    lcd_cmd_data(0xD6, (const uint8_t[]){0xA1}, 1);
    lcd_cmd_data(0xE0, (const uint8_t[]){0xF0, 0x00, 0x04, 0x04, 0x04, 0x05, 0x29,
                                         0x33, 0x3E, 0x38, 0x12, 0x12, 0x28, 0x30}, 14);
    lcd_cmd_data(0xE1, (const uint8_t[]){0xF0, 0x07, 0x0A, 0x0D, 0x0B, 0x07, 0x28,
                                         0x33, 0x3E, 0x36, 0x14, 0x14, 0x29, 0x32}, 14);
    lcd_cmd(0x21);
    lcd_cmd(0x29);
}

static void lcd_init_jd9853(void)
{
    gpio_set_level(s_rst, 1);
    vTaskDelay(pdMS_TO_TICKS(10));
    gpio_set_level(s_rst, 0);
    vTaskDelay(pdMS_TO_TICKS(20));
    gpio_set_level(s_rst, 1);
    vTaskDelay(pdMS_TO_TICKS(120));

    lcd_cmd(0x11);
    vTaskDelay(pdMS_TO_TICKS(120));

    lcd_cmd_data(0xDF, (const uint8_t[]){0x98, 0x53}, 2);
    lcd_cmd_data(0xB2, (const uint8_t[]){0x23}, 1);
    lcd_cmd_data(0xB7, (const uint8_t[]){0x00, 0x47, 0x00, 0x6F}, 4);
    lcd_cmd_data(0xBB, (const uint8_t[]){0x1C, 0x1A, 0x55, 0x73, 0x63, 0xF0}, 6);
    lcd_cmd_data(0xC0, (const uint8_t[]){0x44, 0xA4}, 2);
    lcd_cmd_data(0xC1, (const uint8_t[]){0x16}, 1);
    lcd_cmd_data(0xC3, (const uint8_t[]){0x7D, 0x07, 0x14, 0x06, 0xCF, 0x71, 0x72, 0x77}, 8);
    lcd_cmd_data(0xC4, (const uint8_t[]){0x00, 0x00, 0xA0, 0x79, 0x0B, 0x0A, 0x16, 0x79, 0x0B, 0x0A, 0x16, 0x82}, 12);
    static const uint8_t c8[] = {
        0x3F, 0x32, 0x29, 0x29, 0x27, 0x2B, 0x27, 0x28, 0x28, 0x26, 0x25, 0x17, 0x12, 0x0D, 0x04, 0x00,
        0x3F, 0x32, 0x29, 0x29, 0x27, 0x2B, 0x27, 0x28, 0x28, 0x26, 0x25, 0x17, 0x12, 0x0D, 0x04, 0x00};
    lcd_cmd_data(0xC8, c8, sizeof(c8));
    lcd_cmd_data(0xD0, (const uint8_t[]){0x04, 0x06, 0x6B, 0x0F, 0x00}, 5);
    lcd_cmd_data(0xD7, (const uint8_t[]){0x00, 0x30}, 2);
    lcd_cmd_data(0xE6, (const uint8_t[]){0x14}, 1);
    lcd_cmd_data(0xDE, (const uint8_t[]){0x01}, 1);
    lcd_cmd_data(0xB7, (const uint8_t[]){0x03, 0x13, 0xEF, 0x35, 0x35}, 5);
    lcd_cmd_data(0xC1, (const uint8_t[]){0x14, 0x15, 0xC0}, 3);
    lcd_cmd_data(0xC2, (const uint8_t[]){0x06, 0x3A}, 2);
    lcd_cmd_data(0xC4, (const uint8_t[]){0x72, 0x12}, 2);
    lcd_cmd_data(0xBE, (const uint8_t[]){0x00}, 1);
    lcd_cmd_data(0xDE, (const uint8_t[]){0x02}, 1);
    lcd_cmd_data(0xE5, (const uint8_t[]){0x00, 0x02, 0x00}, 3);
    lcd_cmd_data(0xE5, (const uint8_t[]){0x01, 0x02, 0x00}, 3);
    lcd_cmd_data(0xDE, (const uint8_t[]){0x00}, 1);
    lcd_cmd_data(0x35, (const uint8_t[]){0x00}, 1);
    lcd_cmd_data(0x3A, (const uint8_t[]){0x05}, 1);
    lcd_cmd_data(0x2A, (const uint8_t[]){0x00, 0x22, 0x00, 0xCD}, 4);
    lcd_cmd_data(0x2B, (const uint8_t[]){0x00, 0x00, 0x01, 0x3F}, 4);
    lcd_cmd_data(0xDE, (const uint8_t[]){0x02}, 1);
    lcd_cmd_data(0xE5, (const uint8_t[]){0x00, 0x02, 0x00}, 3);
    lcd_cmd_data(0xDE, (const uint8_t[]){0x00}, 1);
    lcd_cmd_data(0x36, (const uint8_t[]){0x30}, 1);
    lcd_cmd(0x21);
    vTaskDelay(pdMS_TO_TICKS(10));
    lcd_cmd(0x29);
}

static void send_msg(uint8_t which, float value, const char *text)
{
    if (!s_q) return;
    disp_msg_t m = {0};
    m.which = which;
    m.value = value;
    if (text) snprintf(m.text, sizeof(m.text), "%s", text);
    xQueueSend(s_q, &m, pdMS_TO_TICKS(100));
}

void display_set_wifi(bool up)
{
    send_msg(MSG_WIFI, up ? 1.f : 0.f, NULL);
}

void display_set_search(bool on)
{
    send_msg(MSG_SEARCH, on ? 1.f : 0.f, NULL);
}

static const char *short_id(const char *ieee)
{
    const char *id = ieee ? ieee : "";
    size_t n = strlen(id);
    if (n > 8) id += n - 8;
    return id;
}

void display_note_reading(const char *ieee, float celsius)
{
    send_msg(MSG_READING, celsius, short_id(ieee));
}

void display_note_humidity(const char *ieee, float percent)
{
    send_msg(MSG_HUM, percent, short_id(ieee));
}

void display_expect_sensor(const char *ieee)
{
    send_msg(MSG_EXPECT, 0.f, short_id(ieee));
}

/* AXS5106L. INT is active-low, but a short pulse is easy to miss, so the
   register is polled either way. A new finger-down advances the card. */
static bool touch_read(uint8_t *data, size_t len)
{
    uint8_t reg = 0x01;
    if (i2c_master_transmit(s_tp, &reg, 1, 30) == ESP_OK &&
        i2c_master_receive(s_tp, data, len, 30) == ESP_OK) {
        return true;
    }
    return i2c_master_transmit_receive(s_tp, &reg, 1, data, len, 30) == ESP_OK;
}

static bool touch_is_down(const uint8_t *data)
{
    uint8_t points = data[1];
    if (points < 1 || points > 2) return false;
    uint16_t x = (uint16_t)(((data[2] & 0x0F) << 8) | data[3]);
    uint16_t y = (uint16_t)(((data[4] & 0x0F) << 8) | data[5]);
    if (x == 0x0FFF && y == 0x0FFF) return false;
    return true;
}

static void touch_task(void *arg)
{
    (void)arg;
    bool was = false;
    bool logged_err = false;
    uint8_t data[14];
    while (1) {
        vTaskDelay(pdMS_TO_TICKS(20));
        memset(data, 0, sizeof(data));
        if (!touch_read(data, sizeof(data))) {
            if (!logged_err) {
                ESP_LOGW(TAG, "touch read failed");
                logged_err = true;
            }
            was = false;
            continue;
        }
        logged_err = false;
        bool down = touch_is_down(data);
        if (down && !was) {
            ESP_LOGI(TAG, "screen tap");
            send_msg(MSG_NEXT, 0.f, NULL);
        }
        was = down;
    }
}

static void touch_start(void)
{
    gpio_config_t irq = {
        .pin_bit_mask = 1ULL << TP_INT,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    gpio_config(&irq);
    gpio_set_direction(TP_RST, GPIO_MODE_OUTPUT);
    gpio_set_level(TP_RST, 0);
    vTaskDelay(pdMS_TO_TICKS(200));
    gpio_set_level(TP_RST, 1);
    vTaskDelay(pdMS_TO_TICKS(300));

    i2c_master_bus_config_t bus = {
        .i2c_port = I2C_NUM_0,
        .sda_io_num = TP_SDA,
        .scl_io_num = TP_SCL,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    i2c_master_bus_handle_t bus_h = NULL;
    esp_err_t err = i2c_new_master_bus(&bus, &bus_h);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "touch bus: %s", esp_err_to_name(err));
        return;
    }
    uint16_t addr = TP_ADDR;
    if (i2c_master_probe(bus_h, TP_ADDR, 50) != ESP_OK) {
        ESP_LOGW(TAG, "touch 0x%02x did not ack, scanning", TP_ADDR);
        addr = 0;
        for (uint16_t a = 0x08; a < 0x78; a++) {
            if (i2c_master_probe(bus_h, a, 20) != ESP_OK) continue;
            ESP_LOGI(TAG, "i2c device 0x%02x", a);
            /* 0x6a/0x6b is the IMU on this board. */
            if (a == 0x6a || a == 0x6b) continue;
            if (addr == 0) addr = a;
        }
        if (addr == 0) {
            ESP_LOGW(TAG, "no touch controller on the bus");
            return;
        }
    }
    i2c_device_config_t dev = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = addr,
        .scl_speed_hz = 100000,
        .scl_wait_us = 5000,
    };
    err = i2c_master_bus_add_device(bus_h, &dev, &s_tp);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "touch device: %s", esp_err_to_name(err));
        return;
    }

    uint8_t id_reg = 0x08;
    uint8_t id[3] = {0};
    if (i2c_master_transmit(s_tp, &id_reg, 1, 50) == ESP_OK &&
        i2c_master_receive(s_tp, id, sizeof(id), 50) == ESP_OK) {
        ESP_LOGI(TAG, "touch id %02x %02x %02x", id[0], id[1], id[2]);
    } else {
        ESP_LOGW(TAG, "touch controller did not answer");
    }
    xTaskCreate(touch_task, "touch", 3072, NULL, 2, NULL);
}

void display_show_portal(void)
{
    send_msg(MSG_PORTAL, 0.f, NULL);
}

void display_portal_note(const char *text)
{
    send_msg(MSG_NOTE, 0.f, text ? text : "");
}

void display_start(void)
{
    select_board();

    gpio_set_direction(PIN_TF_CS, GPIO_MODE_OUTPUT);
    gpio_set_level(PIN_TF_CS, 1);

    gpio_set_direction(s_cs, GPIO_MODE_OUTPUT);
    gpio_set_direction(s_dc, GPIO_MODE_OUTPUT);
    gpio_set_direction(s_rst, GPIO_MODE_OUTPUT);
    gpio_set_level(s_cs, 1);
    gpio_set_level(s_dc, 1);

    backlight_init();

    spi_bus_config_t bus = {
        .mosi_io_num = s_mosi,
        .miso_io_num = s_miso,
        .sclk_io_num = s_sclk,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = LCD_W * GLYPH_H * 2,
    };
    esp_err_t err = spi_bus_initialize(SPI2_HOST, &bus, SPI_DMA_CH_AUTO);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "spi bus: %s", esp_err_to_name(err));
        return;
    }
    spi_device_interface_config_t dev = {
        .clock_speed_hz = 40 * 1000 * 1000,
        .mode = 0,
        .spics_io_num = -1,
        .queue_size = 1,
    };
    err = spi_bus_add_device(SPI2_HOST, &dev, &s_spi);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "spi device: %s", esp_err_to_name(err));
        return;
    }

    if (s_touch) lcd_init_jd9853();
    else lcd_init_st7789();
    fill_rect(0, 0, LCD_W, LCD_H, COL_BG);

    s_q = xQueueCreate(32, sizeof(disp_msg_t));
    xTaskCreate(display_task, "lcd", 6144, NULL, 3, NULL);
    if (s_touch) touch_start();
}
