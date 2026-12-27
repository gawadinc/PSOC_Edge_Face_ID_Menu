#include "nomad_menu_lite.h"
#include <stdio.h>
#include <string.h>

/* Макрос для VG_LITE_BGR565: синий в старших битах, красный в младших */
#define RGB565(r, g, b) (uint16_t)((((b) & 0xF8) << 8) | (((g) & 0xFC) << 3) | (((r) & 0xF8) >> 3))

#define COL_BG          RGB565(12,  24,  48)
#define COL_CARD_BG     RGB565(32,  58, 102)
#define COL_CARD_PRESS  RGB565(50,  86, 145)
#define COL_BAR_BG      RGB565(42,  82, 165)
#define COL_BAR_BORDER  RGB565(120, 190, 255)
#define COL_WHITE       RGB565(255, 255, 255)

/* Запас справа, чтобы меню не вылезало за край экрана */
#define MENU_RIGHT_MARGIN  40

static const uint16_t g_accent_colors[MENU_COUNT] = {
    RGB565(255, 110, 190),  /* DOOM       - розовый */
    RGB565( 80, 210, 255),  /* MP3 PLAYER - голубой */
    RGB565(130, 240,  90),  /* WI-FI SCAN - салатовый */
    RGB565(255, 230,  70),  /* RTL-SDR    - жёлтый */
    RGB565(180, 120, 255),  /* AI CAMERA  - фиолетовый */
    RGB565( 80, 190, 255),  /* SYS INFO   - синий/циан */
};

static const char *g_titles[MENU_COUNT] = {
    "DOOM",
    "MP3 PLAYER",
    "WI-FI SCAN",
    "RTL-SDR",
    "AI CAMERA",
    "SYS INFO"
};

static inline void put_px(uint16_t *fb, int w, int h, int x, int y, uint16_t col) {
    if ((unsigned)x < (unsigned)w && (unsigned)y < (unsigned)h) {
        fb[y * w + x] = col;
    }
}

static void fill_rect(uint16_t *fb, int w, int h, int x0, int y0, int rw, int rh, uint16_t col) {
    for (int y = y0; y < y0 + rh; y++) {
        if ((unsigned)y >= (unsigned)h) continue;
        for (int x = x0; x < x0 + rw; x++) {
            if ((unsigned)x < (unsigned)w) {
                fb[y * w + x] = col;
            }
        }
    }
}

static void fill_circle(uint16_t *fb, int w, int h, int cx, int cy, int r, uint16_t col) {
    int r2 = r * r;
    for (int dy = -r; dy <= r; dy++) {
        for (int dx = -r; dx <= r; dx++) {
            if (dx * dx + dy * dy <= r2) {
                put_px(fb, w, h, cx + dx, cy + dy, col);
            }
        }
    }
}

static void fill_round_rect(uint16_t *fb, int w, int h,
                            int x, int y, int rw, int rh, int r, uint16_t col) {
    fill_rect(fb, w, h, x + r, y, rw - 2 * r, rh, col);
    fill_rect(fb, w, h, x, y + r, r, rh - 2 * r, col);
    fill_rect(fb, w, h, x + rw - r, y + r, r, rh - 2 * r, col);
    fill_circle(fb, w, h, x + r,          y + r,          r, col);
    fill_circle(fb, w, h, x + rw - r - 1, y + r,          r, col);
    fill_circle(fb, w, h, x + r,          y + rh - r - 1, r, col);
    fill_circle(fb, w, h, x + rw - r - 1, y + rh - r - 1, r, col);
}

static void draw_neon_card(uint16_t *fb, int w, int h,
                           int x, int y, int rw, int rh, int r, int border_t,
                           uint16_t fill_col, uint16_t border_col) {
    fill_round_rect(fb, w, h, x, y, rw, rh, r, border_col);
    fill_round_rect(fb, w, h,
                    x + border_t, y + border_t,
                    rw - 2 * border_t, rh - 2 * border_t,
                    (r > border_t) ? (r - border_t) : 0,
                    fill_col);
}

typedef struct { char ch; uint8_t col[5]; } glyph5x7_t;

static const glyph5x7_t g_font[] = {
    {' ', {0x00,0x00,0x00,0x00,0x00}},
    {'-', {0x08,0x08,0x08,0x08,0x08}},
    {':', {0x00,0x36,0x36,0x00,0x00}},
    {'%', {0x23,0x13,0x08,0x64,0x62}},
    {'0', {0x3E,0x51,0x49,0x45,0x3E}},
    {'1', {0x00,0x42,0x7F,0x40,0x00}},
    {'2', {0x42,0x61,0x51,0x49,0x46}},
    {'3', {0x21,0x41,0x45,0x4B,0x31}},
    {'4', {0x18,0x14,0x12,0x7F,0x10}},
    {'5', {0x27,0x45,0x45,0x45,0x39}},
    {'6', {0x3C,0x4A,0x49,0x49,0x30}},
    {'7', {0x01,0x71,0x09,0x05,0x03}},
    {'8', {0x36,0x49,0x49,0x49,0x36}},
    {'9', {0x06,0x49,0x49,0x29,0x1E}},
    {'A', {0x7E,0x11,0x11,0x11,0x7E}},
    {'C', {0x3E,0x41,0x41,0x41,0x22}},
    {'D', {0x7F,0x41,0x41,0x22,0x1C}},
    {'E', {0x7F,0x49,0x49,0x49,0x41}},
    {'F', {0x7F,0x09,0x09,0x09,0x01}},
    {'I', {0x00,0x41,0x7F,0x41,0x00}},
    {'L', {0x7F,0x40,0x40,0x40,0x40}},
    {'M', {0x7F,0x02,0x0C,0x02,0x7F}},
    {'N', {0x7F,0x04,0x08,0x10,0x7F}},
    {'O', {0x3E,0x41,0x41,0x41,0x3E}},
    {'P', {0x7F,0x09,0x09,0x09,0x06}},
    {'R', {0x7F,0x09,0x19,0x29,0x46}},
    {'S', {0x46,0x49,0x49,0x49,0x31}},
    {'T', {0x01,0x01,0x7F,0x01,0x01}},
    {'U', {0x3F,0x40,0x40,0x40,0x3F}},
    {'W', {0x3F,0x40,0x38,0x40,0x3F}},
    {'Y', {0x07,0x08,0x70,0x08,0x07}},
};

static const uint8_t *find_glyph(char c) {
    if (c >= 'a' && c <= 'z') c = (char)(c - 'a' + 'A');
    for (size_t i = 0; i < sizeof(g_font) / sizeof(g_font[0]); i++) {
        if (g_font[i].ch == c) return g_font[i].col;
    }
    return g_font[0].col;
}

static void draw_text(uint16_t *fb, int w, int h, int x, int y,
                      const char *str, int scale, uint16_t col) {
    int cx = x;
    while (*str) {
        const uint8_t *g = find_glyph(*str++);
        for (int i = 0; i < 5; i++) {
            uint8_t bits = g[i];
            for (int j = 0; j < 7; j++) {
                if (bits & (1 << j)) {
                    fill_rect(fb, w, h, cx + i * scale, y + j * scale, scale, scale, col);
                }
            }
        }
        cx += 6 * scale;
    }
}

static int text_width(const char *str, int scale) {
    int len = (int)strlen(str);
    return (len > 0) ? (len * 6 * scale - scale) : 0;
}

static void draw_icon(uint16_t *fb, int w, int h, int cx, int cy,
                      nomad_menu_item_t id, uint16_t col) {
    switch (id) {
    case MENU_DOOM:
        for (int i = 0; i < 20; i++) {
            fill_rect(fb, w, h, cx - 10 + i, cy - (10 - i / 2), 2, 20 - i, col);
        }
        break;
    case MENU_MP3_PLAYER:
        fill_rect(fb, w, h, cx - 8, cy - 12, 18, 4, col);
        fill_rect(fb, w, h, cx - 8, cy - 12, 4, 20, col);
        fill_rect(fb, w, h, cx + 6, cy - 12, 4, 18, col);
        fill_circle(fb, w, h, cx - 10, cy + 8, 5, col);
        fill_circle(fb, w, h, cx + 4,  cy + 6, 5, col);
        break;
    case MENU_WIFI_SCAN:
        fill_circle(fb, w, h, cx, cy + 8, 4, col);
        for (int r = 9; r <= 18; r += 5) {
            for (int dy = -r; dy <= 0; dy++) {
                for (int dx = -r; dx <= r; dx++) {
                    int d2 = dx * dx + dy * dy;
                    if (d2 >= (r - 2) * (r - 2) && d2 <= r * r && (dx > dy) && (-dx > dy)) {
                        put_px(fb, w, h, cx + dx, cy + 8 + dy, col);
                    }
                }
            }
        }
        break;
    case MENU_RTL_SDR:
        fill_rect(fb, w, h, cx - 12, cy - 2, 24, 4, col);
        fill_circle(fb, w, h, cx - 12, cy, 4, col);
        fill_rect(fb, w, h, cx + 8, cy - 5, 6, 10, col);
        fill_rect(fb, w, h, cx - 2, cy - 10, 4, 8, col);
        fill_rect(fb, w, h, cx - 2, cy + 2, 4, 8, col);
        break;
    case MENU_AI_CAMERA:
        draw_neon_card(fb, w, h, cx - 15, cy - 11, 30, 22, 4, 3, COL_CARD_BG, col);
        fill_circle(fb, w, h, cx, cy, 5, col);
        break;
    case MENU_SYS_INFO:
        fill_circle(fb, w, h, cx, cy, 10, col);
        fill_circle(fb, w, h, cx, cy, 5, COL_CARD_BG);
        fill_rect(fb, w, h, cx - 3, cy - 14, 6, 28, col);
        fill_rect(fb, w, h, cx - 14, cy - 3, 28, 6, col);
        fill_circle(fb, w, h, cx, cy, 5, COL_CARD_BG);
        break;
    default:
        break;
    }
}

static void get_card_rect(int idx, int w, int h, int *ox, int *oy, int *ow, int *oh) {
    int bar_h = h / 11;
    int pad_left = w / 35;
    int pad_right = MENU_RIGHT_MARGIN;
    int pad_y = h / 25;
    int gap_x = w / 40;
    int gap_y = h / 30;

    int area_y = bar_h + pad_y;
    int area_h = h - area_y - pad_y;
    int area_w = w - pad_left - pad_right;

    int cw = (area_w - 2 * gap_x) / 3;
    int ch = (area_h - gap_y) / 2;

    int col = idx % 3;
    int row = idx / 3;

    *ox = pad_left + col * (cw + gap_x);
    *oy = area_y + row * (ch + gap_y);
    *ow = cw;
    *oh = ch;
}

void nomad_menu_draw(uint16_t *fb, int w, int h,
                     int cpu_percent, int hour, int minute,
                     nomad_menu_item_t pressed_idx) {
    fill_rect(fb, w, h, 0, 0, w, h, COL_BG);

    int bar_h = h / 11;
    int margin = 4;
    int bar_w = w - margin - MENU_RIGHT_MARGIN;

    draw_neon_card(fb, w, h, margin, margin, bar_w, bar_h - margin, 8, 2,
                   COL_BAR_BG, COL_BAR_BORDER);

    int bar_scale = (bar_h >= 40) ? 2 : 1;
    int bar_ty = margin + (bar_h - margin - 7 * bar_scale) / 2;

    draw_text(fb, w, h, margin + 16, bar_ty, "NOMAD-E84AI", bar_scale, COL_WHITE);

    char buf[32];
    snprintf(buf, sizeof(buf), "CPU: %d%%", cpu_percent);
    draw_text(fb, w, h, margin + (bar_w - text_width(buf, bar_scale)) / 2, bar_ty, buf, bar_scale, COL_WHITE);

    snprintf(buf, sizeof(buf), "%02d:%02d", hour, minute);
    draw_text(fb, w, h, margin + bar_w - 16 - text_width(buf, bar_scale), bar_ty, buf, bar_scale, COL_WHITE);

    int title_scale = (w >= 640) ? 2 : 1;
    for (int i = 0; i < MENU_COUNT; i++) {
        int cx, cy, cw, ch;
        get_card_rect(i, w, h, &cx, &cy, &cw, &ch);

        uint16_t bg = (i == (int)pressed_idx) ? COL_CARD_PRESS : COL_CARD_BG;
        draw_neon_card(fb, w, h, cx, cy, cw, ch, 14, 3, bg, g_accent_colors[i]);

        draw_icon(fb, w, h, cx + cw / 2, cy + ch / 2 - 14, (nomad_menu_item_t)i, g_accent_colors[i]);

        int tw = text_width(g_titles[i], title_scale);
        draw_text(fb, w, h, cx + (cw - tw) / 2, cy + ch / 2 + 16, g_titles[i], title_scale, COL_WHITE);
    }
}

nomad_menu_item_t nomad_menu_hit_test(int x, int y, int w, int h) {
    for (int i = 0; i < MENU_COUNT; i++) {
        int cx, cy, cw, ch;
        get_card_rect(i, w, h, &cx, &cy, &cw, &ch);
        if (x >= cx && x <= cx + cw && y >= cy && y <= cy + ch) {
            return (nomad_menu_item_t)i;
        }
    }
    return MENU_NONE;
}