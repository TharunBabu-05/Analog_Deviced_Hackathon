#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>

#include <zephyr/device.h>
#include <zephyr/drivers/display.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/dt-bindings/gpio/adi-max32-gpio.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/byteorder.h>

/* Motor 1: GPIO Port 0, JH1. Motors 2 and 3: GPIO Port 2, JH5. */
#define M1_STEP 8
#define M1_DIR  9
#define M2_STEP 28
#define M2_DIR  29
#define M3_STEP 26
#define M3_DIR  27

/* Set this to the actual TMC2209 microsteps per shaft revolution. */
#define PULSES_PER_REV 1600
#define HALF_PULSE_US 500
#define DISPLAY_EVERY_STEPS 40

#define M1 BIT(0)
#define M2 BIT(1)
#define M3 BIT(2)

#define FB_W 128
#define FB_H 128
#define PANEL_X_OFF 1
#define PANEL_Y_OFF 2
#define PANEL_MEM_W 132
#define PANEL_MEM_H 162
#define ST7735_CASET 0x2A
#define ST7735_RASET 0x2B
#define ST7735_RAMWR 0x2C

#define GPIO0_NODE DT_NODELABEL(gpio0)
#define GPIO2_NODE DT_NODELABEL(gpio2)
#define LCD_BUS_NODE DT_NODELABEL(spibb0)

BUILD_ASSERT(DT_SAME_NODE(DT_GPIO_CTLR(LCD_BUS_NODE, clk_gpios), GPIO2_NODE) &&
             DT_SAME_NODE(DT_GPIO_CTLR(LCD_BUS_NODE, mosi_gpios), GPIO2_NODE) &&
             DT_SAME_NODE(DT_GPIO_CTLR(LCD_BUS_NODE, cs_gpios), GPIO2_NODE),
             "LCD fast path requires GPIO Port 2");
BUILD_ASSERT(DT_GPIO_PIN(LCD_BUS_NODE, clk_gpios) != M2_STEP &&
             DT_GPIO_PIN(LCD_BUS_NODE, clk_gpios) != M2_DIR &&
             DT_GPIO_PIN(LCD_BUS_NODE, clk_gpios) != M3_STEP &&
             DT_GPIO_PIN(LCD_BUS_NODE, clk_gpios) != M3_DIR &&
             DT_GPIO_PIN(LCD_BUS_NODE, mosi_gpios) != M2_STEP &&
             DT_GPIO_PIN(LCD_BUS_NODE, mosi_gpios) != M2_DIR &&
             DT_GPIO_PIN(LCD_BUS_NODE, mosi_gpios) != M3_STEP &&
             DT_GPIO_PIN(LCD_BUS_NODE, mosi_gpios) != M3_DIR &&
             DT_GPIO_PIN(LCD_BUS_NODE, cs_gpios) != M2_STEP &&
             DT_GPIO_PIN(LCD_BUS_NODE, cs_gpios) != M2_DIR &&
             DT_GPIO_PIN(LCD_BUS_NODE, cs_gpios) != M3_STEP &&
             DT_GPIO_PIN(LCD_BUS_NODE, cs_gpios) != M3_DIR,
             "LCD and motor GPIO Port 2 pins overlap");

static const struct device *const display = DEVICE_DT_GET(DT_CHOSEN(zephyr_display));
static const struct device *const gpio0 = DEVICE_DT_GET(GPIO0_NODE);
static const struct device *const gpio2 = DEVICE_DT_GET(GPIO2_NODE);
static const struct gpio_dt_spec lcd_clk = GPIO_DT_SPEC_GET(LCD_BUS_NODE, clk_gpios);
static const struct gpio_dt_spec lcd_mosi = GPIO_DT_SPEC_GET(LCD_BUS_NODE, mosi_gpios);
static const struct gpio_dt_spec lcd_cs = GPIO_DT_SPEC_GET(LCD_BUS_NODE, cs_gpios);

/* MAX32690 OUT_SET and OUT_CLR; the TFT project uses these for its LCD. */
#define GPIO_OUT_SET_OFFSET 0x1C
#define GPIO_OUT_CLR_OFFSET 0x20
#define GPIO_OUTEN_SET_OFFSET 0x10
#define GPIO_OUTEN_CLR_OFFSET 0x14
#define GPIO_VSSEL_OFFSET 0xC0
#define GPIO_REG(node, offset) ((volatile uint32_t *)(DT_REG_ADDR(node) + (offset)))
static volatile uint32_t *const p0_set = GPIO_REG(GPIO0_NODE, GPIO_OUT_SET_OFFSET);
static volatile uint32_t *const p0_clr = GPIO_REG(GPIO0_NODE, GPIO_OUT_CLR_OFFSET);
static volatile uint32_t *const p2_set = GPIO_REG(GPIO2_NODE, GPIO_OUT_SET_OFFSET);
static volatile uint32_t *const p2_clr = GPIO_REG(GPIO2_NODE, GPIO_OUT_CLR_OFFSET);

#define CLK_MASK BIT(DT_GPIO_PIN(LCD_BUS_NODE, clk_gpios))
#define MOSI_MASK BIT(DT_GPIO_PIN(LCD_BUS_NODE, mosi_gpios))
#define CS_MASK BIT(DT_GPIO_PIN(LCD_BUS_NODE, cs_gpios))
#define RGB565(r, g, b) ((((r) & 0xF8) << 8) | (((g) & 0xFC) << 3) | ((b) >> 3))
#define COLOR(r, g, b) ((uint16_t)BSWAP_16(RGB565(r, g, b)))
#define BG COLOR(8, 16, 30)
#define FG COLOR(238, 243, 248)
#define ACCENT COLOR(69, 209, 180)

static uint16_t fb[FB_H][FB_W];
static int32_t position[3]; /* Commanded pulses relative to startup. */

static inline void lcd_write9(uint32_t word)
{
    for (int bit = 8; bit >= 0; --bit) {
        if (word & BIT(bit)) {
            *p2_set = MOSI_MASK;
        } else {
            *p2_clr = MOSI_MASK;
        }
        *p2_set = CLK_MASK;
        *p2_clr = CLK_MASK;
    }
}

static inline void lcd_cmd(uint8_t cmd) { lcd_write9(cmd); }
static inline void lcd_data(uint8_t data) { lcd_write9(BIT(8) | data); }

static void lcd_window(int x0, int y0, int x1, int y1)
{
    *p2_clr = CLK_MASK;
    *p2_clr = CS_MASK;
    lcd_cmd(ST7735_CASET);
    lcd_data(0); lcd_data(x0); lcd_data(0); lcd_data(x1);
    lcd_cmd(ST7735_RASET);
    lcd_data(0); lcd_data(y0); lcd_data(0); lcd_data(y1);
    lcd_cmd(ST7735_RAMWR);
}

static void lcd_end(void) { *p2_set = CS_MASK; }

/* The working TFT project uses rotation 1: framebuffer (x,y) -> panel (y,127-x). */
static void flush(int x0, int y0, int w, int h)
{
    int px0 = y0, px1 = y0 + h - 1;
    int py0 = FB_W - x0 - w, py1 = FB_W - x0 - 1;

    lcd_window(px0 + PANEL_X_OFF, py0 + PANEL_Y_OFF,
               px1 + PANEL_X_OFF, py1 + PANEL_Y_OFF);
    for (int py = py0; py <= py1; ++py) {
        for (int px = px0; px <= px1; ++px) {
            const uint8_t *bytes = (const uint8_t *)&fb[px][FB_W - 1 - py];
            lcd_data(bytes[0]);
            lcd_data(bytes[1]);
        }
    }
    lcd_end();
}

static void clear_panel(uint16_t color)
{
    const uint8_t *bytes = (const uint8_t *)&color;

    lcd_window(0, 0, PANEL_MEM_W - 1, PANEL_MEM_H - 1);
    for (int i = 0; i < PANEL_MEM_W * PANEL_MEM_H; ++i) {
        lcd_data(bytes[0]);
        lcd_data(bytes[1]);
    }
    lcd_end();
}

static void fill(int x, int y, int w, int h, uint16_t color)
{
    for (int yy = y; yy < y + h; ++yy) {
        for (int xx = x; xx < x + w; ++xx) {
            fb[yy][xx] = color;
        }
    }
}

/* The original TFT project's 5x7 glyphs, bit 0 at the top. */
static const uint8_t digits[10][5] = {
    { 0x3E, 0x51, 0x49, 0x45, 0x3E }, { 0x00, 0x42, 0x7F, 0x40, 0x00 },
    { 0x42, 0x61, 0x51, 0x49, 0x46 }, { 0x21, 0x41, 0x45, 0x4B, 0x31 },
    { 0x18, 0x14, 0x12, 0x7F, 0x10 }, { 0x27, 0x45, 0x45, 0x45, 0x39 },
    { 0x3C, 0x4A, 0x49, 0x49, 0x30 }, { 0x01, 0x71, 0x09, 0x05, 0x03 },
    { 0x36, 0x49, 0x49, 0x49, 0x36 }, { 0x06, 0x49, 0x49, 0x29, 0x1E },
};
static const uint8_t font_m[5] = { 0x7F, 0x02, 0x0C, 0x02, 0x7F };
static const uint8_t font_a[5] = { 0x7E, 0x11, 0x11, 0x11, 0x7E };
static const uint8_t font_n[5] = { 0x7F, 0x04, 0x08, 0x10, 0x7F };
static const uint8_t font_g[5] = { 0x3E, 0x41, 0x49, 0x49, 0x7A };
static const uint8_t font_l[5] = { 0x7F, 0x40, 0x40, 0x40, 0x40 };
static const uint8_t font_e[5] = { 0x7F, 0x49, 0x49, 0x49, 0x41 };
static const uint8_t font_s[5] = { 0x46, 0x49, 0x49, 0x49, 0x31 };
static const uint8_t font_t[5] = { 0x01, 0x01, 0x7F, 0x01, 0x01 };
static const uint8_t font_d[5] = { 0x7F, 0x41, 0x41, 0x22, 0x1C };
static const uint8_t font_r[5] = { 0x7F, 0x09, 0x19, 0x29, 0x46 };
static const uint8_t font_o[5] = { 0x3E, 0x41, 0x41, 0x41, 0x3E };
static const uint8_t font_i[5] = { 0x00, 0x41, 0x7F, 0x41, 0x00 };
static const uint8_t font_c[5] = { 0x3E, 0x41, 0x41, 0x41, 0x22 };
static const uint8_t font_h[5] = { 0x7F, 0x08, 0x08, 0x08, 0x7F };
static const uint8_t font_u[5] = { 0x3F, 0x40, 0x40, 0x40, 0x3F };
static const uint8_t font_p[5] = { 0x7F, 0x09, 0x09, 0x09, 0x06 };
static const uint8_t font_dot[5] = { 0, 0, 0x40, 0, 0 };
static const uint8_t font_plus[5] = { 0x08, 0x08, 0x3E, 0x08, 0x08 };
static const uint8_t font_minus[5] = { 0, 0, 0x08, 0, 0 };

static const uint8_t *glyph(char ch)
{
    if (ch >= '0' && ch <= '9') return digits[ch - '0'];
    switch (ch) {
    case 'M': return font_m; case 'A': return font_a; case 'N': return font_n;
    case 'G': return font_g; case 'L': return font_l; case 'E': return font_e;
    case 'S': return font_s; case 'T': return font_t; case 'D': return font_d;
    case 'R': return font_r; case 'O': return font_o; case 'I': return font_i;
    case 'C': return font_c; case 'H': return font_h; case 'U': return font_u;
    case 'P': return font_p;
    case '.': return font_dot; case '+': return font_plus;
    case '-': return font_minus;
    default: return NULL;
    }
}

static void draw_text(int x, int y, const char *s, int scale, uint16_t color)
{
    for (; *s; ++s, x += 6 * scale) {
        const uint8_t *g = glyph(*s);
        if (g == NULL) continue;
        for (int col = 0; col < 5; ++col) {
            for (int row = 0; row < 7; ++row) {
                if (g[col] & BIT(row)) {
                    fill(x + col * scale, y + row * scale, scale, scale, color);
                }
            }
        }
    }
}

static void show_angles(void)
{
    char value[12];

    for (int motor = 0; motor < 3; ++motor) {
        int y = 34 + motor * 29;
        int32_t tenths = position[motor] * 3600 / PULSES_PER_REV;
        uint32_t magnitude = tenths < 0 ? (uint32_t)-tenths : (uint32_t)tenths;

        /* Use D for degrees; the font has no degree symbol. */
        snprintf(value, sizeof(value), "%c%lu.%01luD", tenths < 0 ? '-' : '+',
                 (unsigned long)(magnitude / 10), (unsigned long)(magnitude % 10));
        fill(8, y, 112, 22, BG);
        draw_text(10, y + 2, "M", 2, ACCENT);
        char name[2] = { (char)('1' + motor), '\0' };
        draw_text(22, y + 2, name, 2, ACCENT);
        draw_text(38, y + 2, value, 2, FG);
        flush(8, y, 112, 22);
    }
}

static int init_hardware(void)
{
    const gpio_flags_t flags = GPIO_INPUT | MAX32_GPIO_VSEL_VDDIOH |
                               MAX32_GPIO_DRV_STRENGTH_0;
    const int pins0[] = { M1_STEP, M1_DIR };
    const int pins2[] = { M2_STEP, M2_DIR, M3_STEP, M3_DIR };

    if (!device_is_ready(display) || !device_is_ready(gpio0) || !device_is_ready(gpio2) ||
        !gpio_is_ready_dt(&lcd_clk) || !gpio_is_ready_dt(&lcd_mosi) ||
        !gpio_is_ready_dt(&lcd_cs)) return -1;

    for (int i = 0; i < 2; ++i) {
        if (gpio_pin_configure(gpio0, pins0[i], flags) < 0) return -1;
    }
    for (int i = 0; i < 4; ++i) {
        if (gpio_pin_configure(gpio2, pins2[i], flags) < 0) return -1;
    }
    /* Match the working MSDK setup: select VDDIOH while drivers are disabled. */
    uint32_t mask0 = BIT(M1_STEP) | BIT(M1_DIR);
    uint32_t mask2 = BIT(M2_STEP) | BIT(M2_DIR) | BIT(M3_STEP) | BIT(M3_DIR);
    *GPIO_REG(GPIO0_NODE, GPIO_OUTEN_CLR_OFFSET) = mask0;
    *GPIO_REG(GPIO2_NODE, GPIO_OUTEN_CLR_OFFSET) = mask2;
    *GPIO_REG(GPIO0_NODE, GPIO_VSSEL_OFFSET) |= mask0;
    *GPIO_REG(GPIO2_NODE, GPIO_VSSEL_OFFSET) |= mask2;
    if ((*GPIO_REG(GPIO0_NODE, GPIO_VSSEL_OFFSET) & mask0) != mask0 ||
        (*GPIO_REG(GPIO2_NODE, GPIO_VSSEL_OFFSET) & mask2) != mask2) return -1;
    *p0_clr = mask0;
    *p2_clr = mask2;
    *GPIO_REG(GPIO0_NODE, GPIO_OUTEN_SET_OFFSET) = mask0;
    *GPIO_REG(GPIO2_NODE, GPIO_OUTEN_SET_OFFSET) = mask2;

    if (gpio_pin_configure_dt(&lcd_clk, GPIO_OUTPUT_INACTIVE) < 0 ||
        gpio_pin_configure_dt(&lcd_mosi, GPIO_OUTPUT_INACTIVE) < 0 ||
        gpio_pin_configure_dt(&lcd_cs, GPIO_OUTPUT_INACTIVE) < 0) return -1;

    return 0;
}

static void set_direction(uint8_t motors, bool clockwise)
{
    uint32_t p0 = (motors & M1) ? BIT(M1_DIR) : 0;
    uint32_t p2 = ((motors & M2) ? BIT(M2_DIR) : 0) |
                  ((motors & M3) ? BIT(M3_DIR) : 0);

    if (clockwise) {
        *p0_set = p0;
        *p2_set = p2;
    } else {
        *p0_clr = p0;
        *p2_clr = p2;
    }
    k_busy_wait(20);
}

static void send_steps(uint8_t motors, int direction)
{
    uint32_t p0 = (motors & M1) ? BIT(M1_STEP) : 0;
    uint32_t p2 = ((motors & M2) ? BIT(M2_STEP) : 0) |
                  ((motors & M3) ? BIT(M3_STEP) : 0);

    for (int step = 1; step <= PULSES_PER_REV; ++step) {
        *p0_set = p0;
        *p2_set = p2;
        k_busy_wait(HALF_PULSE_US);
        *p0_clr = p0;
        *p2_clr = p2;
        k_busy_wait(HALF_PULSE_US);

        if (motors & M1) position[0] += direction;
        if (motors & M2) position[1] += direction;
        if (motors & M3) position[2] += direction;

        if (step % DISPLAY_EVERY_STEPS == 0) show_angles();
    }
}

static void rotate_cw_ccw(uint8_t motors)
{
    set_direction(motors, true);
    send_steps(motors, 1);
    set_direction(motors, false);
    send_steps(motors, -1);
}

int main(void)
{
    if (init_hardware() < 0) {
        printf("Motor or TFT GPIO setup failed\n");
        return 0;
    }

    display_blanking_off(display);
    clear_panel(BG);
    fill(0, 0, FB_W, FB_H, BG);
    draw_text(14, 8, "MOTOR ANGLES", 1, FG);
    draw_text(10, 120, "PULSES EST", 1, ACCENT);
    flush(0, 0, FB_W, FB_H);
    show_angles();

    while (1) {
        rotate_cw_ccw(M1 | M2 | M3);
        rotate_cw_ccw(M1);
        rotate_cw_ccw(M2);
        rotate_cw_ccw(M3);
    }
}
