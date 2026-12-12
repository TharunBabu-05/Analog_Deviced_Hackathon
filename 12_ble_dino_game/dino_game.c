/*
 * Chrome-style dino game on the EvKit's 1.45" 128x128 TFT (ST7735R), MSDK port.
 *
 * Ported from the Zephyr version in 11_tft_dino_game. The drawing and game
 * logic are unchanged; what changed is the hardware access:
 *   - Zephyr's display driver used to initialise the panel. The MSDK has no
 *     equivalent here, so panel_init() sends the same ST7735R init sequence
 *     with the values from the Zephyr board devicetree.
 *   - LEDs and button use the MSDK board library (LED_On/Off, PB_Get).
 *   - Time comes from the 32.768 kHz wake-up timer the BLE stack runs.
 *
 * Controls: SW2 (P4.0) or a phone write of "J" (see main.c) jumps / starts.
 */

#include <stdio.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "mxc_device.h"
#include "gpio.h"
#include "mxc_delay.h"
#include "led.h"
#include "pb.h"
#include "pal_rtc.h"

#include "dino_game.h"

/* ---------- Helpers that Zephyr used to provide ---------- */

#ifndef BIT
#define BIT(n) (1UL << (n))
#endif
#ifndef MIN
#define MIN(a, b) (((a) < (b)) ? (a) : (b))
#endif
#ifndef MAX
#define MAX(a, b) (((a) > (b)) ? (a) : (b))
#endif
#ifndef ARRAY_SIZE
#define ARRAY_SIZE(a) (sizeof(a) / sizeof((a)[0]))
#endif
#define BSWAP_16(x) ((uint16_t)((((x) >> 8) & 0xFF) | (((x) & 0xFF) << 8)))

/* Milliseconds from the BLE stack's 32.768 kHz wake-up timer */
static uint32_t uptime_ms(void)
{
    return (uint32_t)(((uint64_t)PalRtcCounterGet() * 1000U) >> 15);
}

/* Board LED indexes (Libraries/Boards/MAX32690/EvKit_V1/Source/board.c) */
#define DINO_LED_RED   0 /* D1 */
#define DINO_LED_GREEN 1 /* D2 */

static void led_set(int idx, int on)
{
    if (on) {
        LED_On(idx);
    } else {
        LED_Off(idx);
    }
}

/* ---------- Display ---------- */

#define FB_W 128
#define FB_H 128

/* Same values as the verified Zephyr version (see 11_tft_dino_game) */
#define SCREEN_ROTATION 1
#define PANEL_X_OFF 1
#define PANEL_Y_OFF 2

/* ST7735R memory size (largest window), cleared once at startup */
#define PANEL_MEM_W 132
#define PANEL_MEM_H 162

#define ST7735_SWRESET 0x01
#define ST7735_SLPOUT  0x11
#define ST7735_NORON   0x13
#define ST7735_INVOFF  0x20
#define ST7735_DISPON  0x29
#define ST7735_CASET   0x2A
#define ST7735_RASET   0x2B
#define ST7735_RAMWR   0x2C
#define ST7735_MADCTL  0x36
#define ST7735_COLMOD  0x3A
#define ST7735_FRMCTR1 0xB1
#define ST7735_FRMCTR2 0xB2
#define ST7735_FRMCTR3 0xB3
#define ST7735_INVCTR  0xB4
#define ST7735_PWCTR1  0xC0
#define ST7735_PWCTR2  0xC1
#define ST7735_PWCTR3  0xC2
#define ST7735_PWCTR4  0xC3
#define ST7735_PWCTR5  0xC4
#define ST7735_VMCTR1  0xC5
#define ST7735_GAMCTRP1 0xE0
#define ST7735_GAMCTRN1 0xE1

/* Display pins: P2.25 CLK, P2.24 MOSI, P2.11 CS (3.3 V VDDIOH) */
#define CLK_MASK  MXC_GPIO_PIN_25
#define MOSI_MASK MXC_GPIO_PIN_24
#define CS_MASK   MXC_GPIO_PIN_11

static volatile uint32_t *const gpio2_out_set = &MXC_GPIO2->out_set;
static volatile uint32_t *const gpio2_out_clr = &MXC_GPIO2->out_clr;


/* RGB565, byte-swapped because the panel expects the high byte first */
#define RGB565(r, g, b) ((((r) & 0xF8) << 8) | (((g) & 0xFC) << 3) | ((b) >> 3))
#define COLOR(r, g, b)  ((uint16_t)BSWAP_16(RGB565(r, g, b)))

#define COLOR_BG COLOR(0xF7, 0xF7, 0xF7)  /* Chrome's off-white */
#define COLOR_FG COLOR(0x53, 0x53, 0x53)  /* Chrome's dino grey */


static uint16_t fb[FB_H][FB_W];

struct rect {
    int x, y, w, h;
};

/* Clip a rectangle to the framebuffer; false if nothing is left */
static bool clip(struct rect *r)
{
    int x0 = MAX(r->x, 0);
    int y0 = MAX(r->y, 0);
    int x1 = MIN(r->x + r->w, FB_W);
    int y1 = MIN(r->y + r->h, FB_H);

    if (x1 <= x0 || y1 <= y0) {
        return false;
    }

    *r = (struct rect){ x0, y0, x1 - x0, y1 - y0 };
    return true;
}

static struct rect rect_union(struct rect a, struct rect b)
{
    int x0 = MIN(a.x, b.x);
    int y0 = MIN(a.y, b.y);
    int x1 = MAX(a.x + a.w, b.x + b.w);
    int y1 = MAX(a.y + a.h, b.y + b.h);

    return (struct rect){ x0, y0, x1 - x0, y1 - y0 };
}

static void fill_rect(struct rect r, uint16_t color)
{
    if (!clip(&r)) {
        return;
    }

    for (int y = r.y; y < r.y + r.h; y++) {
        for (int x = r.x; x < r.x + r.w; x++) {
            fb[y][x] = color;
        }
    }
}

/*
 * One 9-bit SPI word, MSB first, SPI mode 0 (the panel samples on the rising
 * clock edge). Bit 8 is the D/C flag: 0 = command, 1 = data.
 */
static inline void lcd_write9(uint32_t word)
{
    for (int bit = 8; bit >= 0; bit--) {
        if (word & BIT(bit)) {
            *gpio2_out_set = MOSI_MASK;
        } else {
            *gpio2_out_clr = MOSI_MASK;
        }
        *gpio2_out_set = CLK_MASK;
        *gpio2_out_clr = CLK_MASK;
    }
}

static inline void lcd_cmd(uint8_t cmd)
{
    lcd_write9(cmd);
}

static inline void lcd_data(uint8_t data)
{
    lcd_write9(BIT(8) | data);
}

/* Select the panel and open a write window (inclusive coordinates) */
static void lcd_begin_window(int x0, int y0, int x1, int y1)
{
    *gpio2_out_clr = CLK_MASK;
    *gpio2_out_clr = CS_MASK;   /* CS is active-low */

    lcd_cmd(ST7735_CASET);
    lcd_data(0); lcd_data(x0); lcd_data(0); lcd_data(x1);
    lcd_cmd(ST7735_RASET);
    lcd_data(0); lcd_data(y0); lcd_data(0); lcd_data(y1);
    lcd_cmd(ST7735_RAMWR);
}

static void lcd_end(void)
{
    *gpio2_out_set = CS_MASK;
}

/* Framebuffer (x, y) -> panel (x, y), before the offsets */
static void fb_to_panel(int x, int y, int *px, int *py)
{
    switch (SCREEN_ROTATION) {
    case 1:  *px = y;            *py = FB_W - 1 - x; break;
    case 2:  *px = FB_W - 1 - x; *py = FB_H - 1 - y; break;
    case 3:  *px = FB_H - 1 - y; *py = x;            break;
    default: *px = x;            *py = y;            break;
    }
}

/* Panel (x, y), before the offsets -> framebuffer (x, y) */
static void panel_to_fb(int px, int py, int *x, int *y)
{
    switch (SCREEN_ROTATION) {
    case 1:  *x = FB_W - 1 - py; *y = px;            break;
    case 2:  *x = FB_W - 1 - px; *y = FB_H - 1 - py; break;
    case 3:  *x = py;            *y = FB_H - 1 - px; break;
    default: *x = px;            *y = py;            break;
    }
}

/* Send one framebuffer rectangle to the panel */
static void flush(struct rect r)
{
    int ax, ay, bx, by, px0, py0, px1, py1;

    if (!clip(&r)) {
        return;
    }

    /* The rectangle's opposite corners, in panel coordinates */
    fb_to_panel(r.x, r.y, &ax, &ay);
    fb_to_panel(r.x + r.w - 1, r.y + r.h - 1, &bx, &by);
    px0 = MIN(ax, bx); px1 = MAX(ax, bx);
    py0 = MIN(ay, by); py1 = MAX(ay, by);

    lcd_begin_window(px0 + PANEL_X_OFF, py0 + PANEL_Y_OFF,
                     px1 + PANEL_X_OFF, py1 + PANEL_Y_OFF);

    /* The panel fills its window row by row, left to right */
    for (int py = py0; py <= py1; py++) {
        for (int px = px0; px <= px1; px++) {
            int x, y;

            panel_to_fb(px, py, &x, &y);

            /* Colours are stored byte-swapped: memory order = send order */
            const uint8_t *bytes = (const uint8_t *)&fb[y][x];

            lcd_data(bytes[0]);
            lcd_data(bytes[1]);
        }
    }

    lcd_end();
}

/* Paint the whole controller memory, including the hidden border */
static void clear_panel(uint16_t color)
{
    const uint8_t *bytes = (const uint8_t *)&color;

    lcd_begin_window(0, 0, PANEL_MEM_W - 1, PANEL_MEM_H - 1);
    for (int i = 0; i < PANEL_MEM_W * PANEL_MEM_H; i++) {
        lcd_data(bytes[0]);
        lcd_data(bytes[1]);
    }
    lcd_end();
}

static void lcd_pins_init(void)
{
    static const mxc_gpio_cfg_t pins = {
        .port = MXC_GPIO2,
        .mask = CLK_MASK | MOSI_MASK | CS_MASK,
        .func = MXC_GPIO_FUNC_OUT,
        .pad = MXC_GPIO_PAD_NONE,
        .vssel = MXC_GPIO_VSSEL_VDDIOH,
        .drvstr = MXC_GPIO_DRVSTR_0,
    };

    MXC_GPIO_Config(&pins);

    /* Idle state: clock low, CS released (high) */
    *gpio2_out_clr = CLK_MASK | MOSI_MASK;
    *gpio2_out_set = CS_MASK;
}

/* One command with its parameter bytes, in a single CS-low transaction */
static void lcd_command(uint8_t cmd, const uint8_t *params, int n)
{
    *gpio2_out_clr = CLK_MASK;
    *gpio2_out_clr = CS_MASK;
    lcd_cmd(cmd);
    for (int i = 0; i < n; i++) {
        lcd_data(params[i]);
    }
    lcd_end();
}

#define LCD_CMD(cmd, ...)                                                   \
    do {                                                                    \
        static const uint8_t p_[] = { __VA_ARGS__ };                        \
        lcd_command(cmd, p_, sizeof(p_));                                   \
    } while (0)

/*
 * ST7735R init: the same sequence and values Zephyr's st7735r driver sends
 * for this board (max32690evkit_max32690_m4.dts), which is known to work.
 */
static void panel_init(void)
{
    lcd_command(ST7735_SWRESET, NULL, 0);
    MXC_Delay(MXC_DELAY_MSEC(120));
    lcd_command(ST7735_SLPOUT, NULL, 0);
    MXC_Delay(MXC_DELAY_MSEC(120));

    LCD_CMD(ST7735_FRMCTR1, 0x02, 0x35, 0x36);
    LCD_CMD(ST7735_FRMCTR2, 0x02, 0x35, 0x36);
    LCD_CMD(ST7735_FRMCTR3, 0x02, 0x35, 0x36, 0x02, 0x35, 0x36);
    LCD_CMD(ST7735_INVCTR, 0x07);
    LCD_CMD(ST7735_PWCTR1, 0x02, 0x02);
    LCD_CMD(ST7735_PWCTR2, 0xC5);
    LCD_CMD(ST7735_PWCTR3, 0x0D, 0x00);
    LCD_CMD(ST7735_PWCTR4, 0x8D, 0x1A);
    LCD_CMD(ST7735_PWCTR5, 0x8D, 0xEE);
    LCD_CMD(ST7735_VMCTR1, 0x51);
    lcd_command(ST7735_INVOFF, NULL, 0);
    LCD_CMD(ST7735_MADCTL, 0xC0);
    LCD_CMD(ST7735_COLMOD, 0x05);   /* 16-bit RGB565 */
    LCD_CMD(ST7735_CASET, 0x00, 0x00, 0x00, 0x7F);
    LCD_CMD(ST7735_RASET, 0x00, 0x00, 0x00, 0x9F);
    LCD_CMD(ST7735_GAMCTRP1, 0x0A, 0x1C, 0x0C, 0x14, 0x33, 0x2B, 0x24, 0x28,
            0x27, 0x25, 0x2C, 0x39, 0x00, 0x05, 0x03, 0x0D);
    LCD_CMD(ST7735_GAMCTRN1, 0x0A, 0x1C, 0x0C, 0x14, 0x33, 0x2B, 0x24, 0x28,
            0x27, 0x25, 0x2D, 0x3A, 0x00, 0x05, 0x03, 0x0D);
    lcd_command(ST7735_NORON, NULL, 0);
    lcd_command(ST7735_DISPON, NULL, 0);
}

/* ---------- Sprites (1 bit per pixel, bit 15 = leftmost column) ---------- */

struct sprite {
    const uint16_t *rows;
    uint8_t w, h;
};

#define DINO_W 16
#define DINO_H 16

/* Rows 0-12 are shared, rows 13-15 are the legs */
#define DINO_BODY                                                           \
    0x00FC, 0x01BE, 0x01FE, 0x01FE, 0x01E0, 0x01F8, 0x83E0, 0xC7E8,         \
    0xEFE0, 0xFF80, 0x7F80, 0x3F80, 0x1F00

static const uint16_t dino_stand_rows[DINO_H] = { DINO_BODY, 0x0D80, 0x0880, 0x0CC0 };
static const uint16_t dino_run1_rows[DINO_H]  = { DINO_BODY, 0x0D80, 0x0800, 0x0C00 };
static const uint16_t dino_run2_rows[DINO_H]  = { DINO_BODY, 0x0D80, 0x0080, 0x00C0 };

static const struct sprite dino_stand = { dino_stand_rows, DINO_W, DINO_H };
static const struct sprite dino_run[2] = {
    { dino_run1_rows, DINO_W, DINO_H },
    { dino_run2_rows, DINO_W, DINO_H },
};

static const uint16_t cactus_small_rows[] = {
    0x1000, 0x3800, 0x3800, 0xB800, 0xBA00, 0xBA00, 0xFA00, 0x3E00,
    0x3800, 0x3800, 0x3800, 0x3800, 0x3800, 0x3800,
};

static const uint16_t cactus_big_rows[] = {
    0x0C00, 0x1E00, 0x1E00, 0x1E80, 0x9EC0, 0xDEC0, 0xDEC0, 0xDFC0,
    0xFE00, 0x7E00, 0x1E00, 0x1E00, 0x1E00, 0x1E00, 0x1E00, 0x1E00,
    0x1E00, 0x1E00, 0x1E00, 0x1E00,
};

static const struct sprite cactus_types[] = {
    { cactus_small_rows, 7, ARRAY_SIZE(cactus_small_rows) },
    { cactus_big_rows, 10, ARRAY_SIZE(cactus_big_rows) },
};

static void draw_sprite(const struct sprite *s, int x0, int y0, uint16_t color)
{
    for (int r = 0; r < s->h; r++) {
        int y = y0 + r;

        if (y < 0 || y >= FB_H) {
            continue;
        }
        for (int c = 0; c < s->w; c++) {
            int x = x0 + c;

            if (x >= 0 && x < FB_W && (s->rows[r] & BIT(15 - c))) {
                fb[y][x] = color;
            }
        }
    }
}

/* ---------- 5x7 font (digits and capitals), bit 0 = top row ---------- */

static const uint8_t font_digits[10][5] = {
    { 0x3E, 0x51, 0x49, 0x45, 0x3E }, { 0x00, 0x42, 0x7F, 0x40, 0x00 },
    { 0x42, 0x61, 0x51, 0x49, 0x46 }, { 0x21, 0x41, 0x45, 0x4B, 0x31 },
    { 0x18, 0x14, 0x12, 0x7F, 0x10 }, { 0x27, 0x45, 0x45, 0x45, 0x39 },
    { 0x3C, 0x4A, 0x49, 0x49, 0x30 }, { 0x01, 0x71, 0x09, 0x05, 0x03 },
    { 0x36, 0x49, 0x49, 0x49, 0x36 }, { 0x06, 0x49, 0x49, 0x29, 0x1E },
};

static const uint8_t font_upper[26][5] = {
    { 0x7E, 0x11, 0x11, 0x11, 0x7E }, { 0x7F, 0x49, 0x49, 0x49, 0x36 }, /* A B */
    { 0x3E, 0x41, 0x41, 0x41, 0x22 }, { 0x7F, 0x41, 0x41, 0x22, 0x1C }, /* C D */
    { 0x7F, 0x49, 0x49, 0x49, 0x41 }, { 0x7F, 0x09, 0x09, 0x09, 0x01 }, /* E F */
    { 0x3E, 0x41, 0x49, 0x49, 0x7A }, { 0x7F, 0x08, 0x08, 0x08, 0x7F }, /* G H */
    { 0x00, 0x41, 0x7F, 0x41, 0x00 }, { 0x20, 0x40, 0x41, 0x3F, 0x01 }, /* I J */
    { 0x7F, 0x08, 0x14, 0x22, 0x41 }, { 0x7F, 0x40, 0x40, 0x40, 0x40 }, /* K L */
    { 0x7F, 0x02, 0x0C, 0x02, 0x7F }, { 0x7F, 0x04, 0x08, 0x10, 0x7F }, /* M N */
    { 0x3E, 0x41, 0x41, 0x41, 0x3E }, { 0x7F, 0x09, 0x09, 0x09, 0x06 }, /* O P */
    { 0x3E, 0x41, 0x51, 0x21, 0x5E }, { 0x7F, 0x09, 0x19, 0x29, 0x46 }, /* Q R */
    { 0x46, 0x49, 0x49, 0x49, 0x31 }, { 0x01, 0x01, 0x7F, 0x01, 0x01 }, /* S T */
    { 0x3F, 0x40, 0x40, 0x40, 0x3F }, { 0x1F, 0x20, 0x40, 0x20, 0x1F }, /* U V */
    { 0x3F, 0x40, 0x38, 0x40, 0x3F }, { 0x63, 0x14, 0x08, 0x14, 0x63 }, /* W X */
    { 0x07, 0x08, 0x70, 0x08, 0x07 }, { 0x61, 0x51, 0x49, 0x45, 0x43 }, /* Y Z */
};

static const uint8_t *glyph(char ch)
{
    if (ch >= '0' && ch <= '9') {
        return font_digits[ch - '0'];
    }
    if (ch >= 'A' && ch <= 'Z') {
        return font_upper[ch - 'A'];
    }
    return NULL;  /* space and anything else: blank */
}

static int text_width(const char *s, int scale)
{
    return (int)strlen(s) * 6 * scale - scale;
}

/* Draw text into the framebuffer; returns the area it covers */
static struct rect draw_text(int x, int y, const char *s, int scale,
                             uint16_t color)
{
    struct rect area = { x, y, text_width(s, scale), 7 * scale };

    for (; *s; s++, x += 6 * scale) {
        const uint8_t *g = glyph(*s);

        if (!g) {
            continue;
        }
        for (int col = 0; col < 5; col++) {
            for (int row = 0; row < 7; row++) {
                if (g[col] & BIT(row)) {
                    fill_rect((struct rect){ x + col * scale, y + row * scale,
                                             scale, scale }, color);
                }
            }
        }
    }

    return area;
}

static struct rect draw_text_centered(int y, const char *s, int scale)
{
    return draw_text((FB_W - text_width(s, scale)) / 2, y, s, scale, COLOR_FG);
}

/* ---------- Game ---------- */

#define FRAME_MS     33   /* ~30 frames per second */
#define GROUND_Y     110  /* bottom row of the dino and cacti */
#define DINO_X       12
#define DINO_GROUND_Y16 ((GROUND_Y - DINO_H + 1) * 16)

/* Vertical motion in 1/16 pixel units for smooth jumps */
#define JUMP_V16     (-96)  /* 6 px/frame upwards */
#define GRAVITY16    8      /* 0.5 px/frame^2 */

#define MAX_CACTI    3
#define START_SPEED  3      /* px per frame */
#define MAX_SPEED    7
#define HITBOX_INSET 2      /* forgive near-misses */

#define SCORE_RECT ((struct rect){ FB_W - 31, 3, 29, 7 })
#define HI_RECT    ((struct rect){ 2, 3, 47, 7 })

enum game_state { STATE_TITLE, STATE_RUNNING, STATE_GAME_OVER };

struct cactus {
    bool active;
    int x;
    const struct sprite *spr;
};

static enum game_state state;
static struct cactus cacti[MAX_CACTI];
static int dino_y16, dino_vy16;
static const struct sprite *dino_spr = &dino_stand;
static int speed, next_gap;
static uint32_t frame, score, hi_score;
static uint32_t game_start_ms, game_over_ms;
static uint32_t rng_state = 1;

static uint32_t rand_range(uint32_t lo, uint32_t hi)
{
    rng_state = rng_state * 1664525U + 1013904223U;
    return lo + (rng_state >> 16) % (hi - lo + 1);
}

static struct rect dino_rect(void)
{
    return (struct rect){ DINO_X, dino_y16 / 16, DINO_W, DINO_H };
}

static struct rect cactus_rect(const struct cactus *c)
{
    return (struct rect){ c->x, GROUND_Y - c->spr->h + 1, c->spr->w, c->spr->h };
}

static bool hit(struct rect a, struct rect b)
{
    a.x += HITBOX_INSET; a.y += HITBOX_INSET; a.w -= 2 * HITBOX_INSET; a.h -= 2 * HITBOX_INSET;
    b.x += HITBOX_INSET; b.y += HITBOX_INSET; b.w -= 2 * HITBOX_INSET; b.h -= 2 * HITBOX_INSET;

    return a.x < b.x + b.w && b.x < a.x + a.w && a.y < b.y + b.h && b.y < a.y + a.h;
}

static void draw_score(void)
{
    char buf[8];

    fill_rect(SCORE_RECT, COLOR_BG);
    snprintf(buf, sizeof(buf), "%05u", score % 100000);
    draw_text(SCORE_RECT.x, SCORE_RECT.y, buf, 1, COLOR_FG);
    flush(SCORE_RECT);
}

static void draw_hi_score(void)
{
    char buf[12];

    fill_rect(HI_RECT, COLOR_BG);
    snprintf(buf, sizeof(buf), "HI %05u", hi_score % 100000);
    draw_text(HI_RECT.x, HI_RECT.y, buf, 1, COLOR_FG);
    flush(HI_RECT);
}

/* Clear the play area above the ground (everything but the ground line) */
static void clear_sky(void)
{
    fill_rect((struct rect){ 0, 0, FB_W, GROUND_Y + 1 }, COLOR_BG);
}

static void show_title(void)
{
    clear_sky();
    draw_text_centered(30, "DINO RUN", 2);
    draw_text_centered(56, "SW2 OR SEND J", 1);
    dino_y16 = DINO_GROUND_Y16;
    draw_sprite(&dino_stand, DINO_X, dino_y16 / 16, COLOR_FG);
    flush((struct rect){ 0, 0, FB_W, GROUND_Y + 1 });
    state = STATE_TITLE;
}

static void start_game(void)
{
    /* Seed from the cycle counter: the press timing makes every game differ */
    rng_state ^= PalRtcCounterGet();

    memset(cacti, 0, sizeof(cacti));
    dino_y16 = DINO_GROUND_Y16;
    dino_vy16 = 0;
    dino_spr = &dino_run[0];
    speed = START_SPEED;
    next_gap = 0;
    frame = 0;
    score = 0;

    clear_sky();
    draw_sprite(dino_spr, DINO_X, dino_y16 / 16, COLOR_FG);
    flush((struct rect){ 0, 0, FB_W, GROUND_Y + 1 });
    draw_hi_score();
    draw_score();

    led_set(DINO_LED_RED, 0);
    game_start_ms = uptime_ms();
    state = STATE_RUNNING;
    printf("Game started\n");
}

static void game_over(void)
{
    struct rect r1, r2;
    uint32_t elapsed = uptime_ms() - game_start_ms;

    state = STATE_GAME_OVER;
    game_over_ms = uptime_ms();
    led_set(DINO_LED_RED, 1);
    led_set(DINO_LED_GREEN, 0);

    r1 = draw_text_centered(40, "GAME OVER", 2);
    r2 = draw_text_centered(62, "SW2 OR SEND J", 1);
    flush(r1);
    flush(r2);

    printf("Game over! Score %u, %u frames in %u ms (%u fps)\n", score, frame,
           (uint32_t)elapsed,
           elapsed > 0 ? (uint32_t)(frame * 1000 / elapsed) : 0);

    if (score > hi_score) {
        hi_score = score;
        draw_hi_score();
        printf("New high score: %u\n", hi_score);
    }
}

static void spawn_cactus(void)
{
    int rightmost = -1000;

    for (int i = 0; i < MAX_CACTI; i++) {
        if (cacti[i].active) {
            rightmost = MAX(rightmost, cacti[i].x + cacti[i].spr->w);
        }
    }

    if (rightmost > FB_W - next_gap) {
        return;
    }

    for (int i = 0; i < MAX_CACTI; i++) {
        if (!cacti[i].active) {
            cacti[i].active = true;
            cacti[i].x = FB_W;
            cacti[i].spr = &cactus_types[rand_range(0, ARRAY_SIZE(cactus_types) - 1)];
            /* Wider gaps at higher speed so every gap stays jumpable */
            next_gap = rand_range(45, 95) + speed * 12;
            return;
        }
    }
}

static void game_step(bool jump)
{
    struct rect old_dino = dino_rect();
    struct rect old_cactus[MAX_CACTI];
    bool was_active[MAX_CACTI];
    bool on_ground = dino_y16 == DINO_GROUND_Y16;

    /* 1. Erase sprites at their old positions */
    fill_rect(old_dino, COLOR_BG);
    for (int i = 0; i < MAX_CACTI; i++) {
        was_active[i] = cacti[i].active;
        if (cacti[i].active) {
            old_cactus[i] = cactus_rect(&cacti[i]);
            fill_rect(old_cactus[i], COLOR_BG);
        }
    }

    /* 2. Update the dino */
    if (jump && on_ground) {
        dino_vy16 = JUMP_V16;
        on_ground = false;
        led_set(DINO_LED_GREEN, 1);
    }

    if (!on_ground) {
        dino_y16 += dino_vy16;
        dino_vy16 += GRAVITY16;
        if (dino_y16 >= DINO_GROUND_Y16) {
            dino_y16 = DINO_GROUND_Y16;
            dino_vy16 = 0;
            led_set(DINO_LED_GREEN, 0);
        }
        dino_spr = &dino_stand;
    } else {
        dino_spr = &dino_run[(frame / 4) % 2];
    }

    /* 3. Move cacti and add new ones */
    for (int i = 0; i < MAX_CACTI; i++) {
        if (cacti[i].active) {
            cacti[i].x -= speed;
        }
    }
    spawn_cactus();

    /* 4. Draw sprites at their new positions (dino last, on top) */
    for (int i = 0; i < MAX_CACTI; i++) {
        if (cacti[i].active) {
            draw_sprite(cacti[i].spr, cacti[i].x, GROUND_Y - cacti[i].spr->h + 1,
                        COLOR_FG);
        }
    }
    draw_sprite(dino_spr, DINO_X, dino_y16 / 16, COLOR_FG);

    /* 5. Send only the changed areas to the panel */
    flush(rect_union(old_dino, dino_rect()));
    for (int i = 0; i < MAX_CACTI; i++) {
        if (!cacti[i].active) {
            continue;
        }

        struct rect now = cactus_rect(&cacti[i]);
        /* A cactus spawned this frame has no old position */
        struct rect area = was_active[i] ? rect_union(old_cactus[i], now) : now;

        flush(area);

        if (cacti[i].x + cacti[i].spr->w < 0) {
            cacti[i].active = false;  /* fully off the left edge */
        }
    }

    /* 6. Collisions */
    for (int i = 0; i < MAX_CACTI; i++) {
        if (cacti[i].active && hit(dino_rect(), cactus_rect(&cacti[i]))) {
            game_over();
            return;
        }
    }

    /* 7. Score and difficulty */
    frame++;
    if (frame % 3 == 0) {
        score++;
        speed = MIN(START_SPEED + score / 150, MAX_SPEED);
        draw_score();
    }
}

/* ---------- Public API (dino_game.h) ---------- */

/* Frames a phone jump stays "pending", so a slightly early press still counts */
#define JUMP_BUFFER_FRAMES 4

static bool was_pressed;
static int jump_frames;

void DinoInit(void)
{
    LED_Off(DINO_LED_RED);
    LED_Off(DINO_LED_GREEN);

    lcd_pins_init();
    panel_init();
    clear_panel(COLOR_BG);

    /* Ground line, drawn once: sprites never overlap it */
    fill_rect((struct rect){ 0, 0, FB_W, FB_H }, COLOR_BG);
    fill_rect((struct rect){ 0, GROUND_Y + 1, FB_W, 1 }, COLOR_FG);
    flush((struct rect){ 0, GROUND_Y + 1, FB_W, 1 });

    show_title();
    draw_hi_score();
    printf("Dino: press SW2 or send J from the phone to start\n");
}

void DinoRequestJump(void)
{
    jump_frames = JUMP_BUFFER_FRAMES;
}

void DinoTick(void)
{
    bool pressed = PB_Get(0) != 0;
    bool press = pressed && !was_pressed;  /* new SW2 press this frame */
    bool jump = press || jump_frames > 0;
    enum game_state before = state;
    char msg[48];

    was_pressed = pressed;
    if (jump_frames > 0) {
        jump_frames--;
    }

    switch (state) {
    case STATE_TITLE:
        if (jump) {
            jump_frames = 0;
            start_game();
        }
        break;

    case STATE_RUNNING: {
        bool on_ground = dino_y16 == DINO_GROUND_Y16;

        game_step(jump);
        if (jump && on_ground) {
            jump_frames = 0;  /* used up */
        }
        break;
    }

    case STATE_GAME_OVER:
        /* Short lockout so the press that killed you doesn't restart */
        if (jump && uptime_ms() - game_over_ms > 500) {
            jump_frames = 0;
            start_game();
        }
        break;
    }

    /* Tell the phone about state changes */
    if (before != STATE_RUNNING && state == STATE_RUNNING) {
        DinoNotify("GO! send J to jump");
    } else if (before == STATE_RUNNING && state == STATE_GAME_OVER) {
        snprintf(msg, sizeof(msg), "GAME OVER score %u hi %u", (unsigned)score,
                 (unsigned)hi_score);
        DinoNotify(msg);
    }
}

uint32_t DinoGetScore(void)
{
    return score;
}

const char *DinoGetState(void)
{
    switch (state) {
    case STATE_TITLE:   return "title";
    case STATE_RUNNING: return "running";
    default:            return "game over";
    }
}
