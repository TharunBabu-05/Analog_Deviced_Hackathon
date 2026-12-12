#include <stdio.h>
#include <stdlib.h>
#include <stdbool.h>
#include <string.h>

#include <zephyr/kernel.h>
#include <zephyr/drivers/adc.h>
#include <zephyr/drivers/gpio.h>

/*
 * Dual-axis joystick on the 12-bit ADC.
 *
 * Wiring (see joystick.overlay):
 *   VCC -> 3.3 V (NOT 5 V)      GND -> GND
 *   VRX -> 20k -+- 10k -> GND, mid-point -> JH6 "0" (AIN0)
 *   VRY -> 20k -+- 10k -> GND, mid-point -> JH6 "1" (AIN1)
 *   SW  -> P2.0
 *
 * The divider turns 0..3.3 V into 0..1.1 V, inside the ADC's 0..1.25 V range.
 * D1 (red) lights while the joystick button is pressed, D2 (green) while the
 * stick is pushed away from the centre.
 */

#define SAMPLE_PERIOD_MS 200

/* Resistor divider: pin voltage = stick voltage * R_BOTTOM / (R_TOP + R_BOTTOM) */
#define R_TOP_OHMS    20000
#define R_BOTTOM_OHMS 10000
#define JOY_VCC_MV    3300

#define CAL_SAMPLES   16
#define DEADZONE_PCT  20   /* ignore small movements around the centre */

/* Flip these if your module's axes come out reversed */
#define INVERT_X 0
#define INVERT_Y 0

#define USER_NODE DT_PATH(zephyr_user)

static const struct adc_dt_spec adc_x = ADC_DT_SPEC_GET_BY_IDX(USER_NODE, 0);
static const struct adc_dt_spec adc_y = ADC_DT_SPEC_GET_BY_IDX(USER_NODE, 1);
static const struct gpio_dt_spec joy_sw =
    GPIO_DT_SPEC_GET(USER_NODE, joystick_sw_gpios);

static const struct gpio_dt_spec led_red =
    GPIO_DT_SPEC_GET(DT_NODELABEL(red_led), gpios);
static const struct gpio_dt_spec led_green =
    GPIO_DT_SPEC_GET(DT_NODELABEL(green_led), gpios);

struct axis {
    const struct adc_dt_spec *adc;
    const char *name;
    int32_t center_raw;
    bool invert;
};

static struct axis axis_x = { &adc_x, "X", 0, INVERT_X };
static struct axis axis_y = { &adc_y, "Y", 0, INVERT_Y };

/* Raw reading expected when the stick output is at JOY_VCC_MV */
static int32_t full_scale_raw;

static int read_raw(const struct adc_dt_spec *adc, int32_t *raw)
{
    uint16_t sample;
    struct adc_sequence seq = {
        .buffer = &sample,
        .buffer_size = sizeof(sample),
    };
    int ret;

    adc_sequence_init_dt(adc, &seq);
    ret = adc_read_dt(adc, &seq);
    if (ret < 0) {
        return ret;
    }

    *raw = sample;
    return 0;
}

/* Raw ADC value -> millivolts at the joystick (undoing the divider) */
static int32_t raw_to_stick_mv(const struct adc_dt_spec *adc, int32_t raw)
{
    int32_t mv = raw;

    adc_raw_to_millivolts_dt(adc, &mv);
    return mv * (R_TOP_OHMS + R_BOTTOM_OHMS) / R_BOTTOM_OHMS;
}

/* Raw ADC value -> -100..+100 % relative to the calibrated centre */
static int raw_to_percent(const struct axis *ax, int32_t raw)
{
    int32_t span = (raw >= ax->center_raw) ?
                   (full_scale_raw - ax->center_raw) : ax->center_raw;
    int pct;

    if (span <= 0) {
        return 0;
    }

    pct = (int)((raw - ax->center_raw) * 100 / span);
    pct = CLAMP(pct, -100, 100);

    return ax->invert ? -pct : pct;
}

static int calibrate(struct axis *ax)
{
    int32_t sum = 0;
    int32_t raw;

    for (int i = 0; i < CAL_SAMPLES; i++) {
        int ret = read_raw(ax->adc, &raw);

        if (ret < 0) {
            return ret;
        }
        sum += raw;
        k_msleep(5);
    }

    ax->center_raw = sum / CAL_SAMPLES;
    printf("%s centre: raw %d = %d mV at stick\n", ax->name,
           ax->center_raw, raw_to_stick_mv(ax->adc, ax->center_raw));
    return 0;
}

static const char *direction(int x_pct, int y_pct)
{
    static const char *const names[3][3] = {
        /*            x<0          x=0       x>0 */
        /* y>0 */ { "UP-LEFT",   "UP",     "UP-RIGHT"   },
        /* y=0 */ { "LEFT",      "CENTER", "RIGHT"      },
        /* y<0 */ { "DOWN-LEFT", "DOWN",   "DOWN-RIGHT" },
    };
    int col = (x_pct < -DEADZONE_PCT) ? 0 : (x_pct > DEADZONE_PCT) ? 2 : 1;
    int row = (y_pct > DEADZONE_PCT) ? 0 : (y_pct < -DEADZONE_PCT) ? 2 : 1;

    return names[row][col];
}

static int hw_init(void)
{
    const struct adc_dt_spec *adcs[] = { &adc_x, &adc_y };
    const struct gpio_dt_spec *leds[] = { &led_red, &led_green };
    int ret;

    for (int i = 0; i < ARRAY_SIZE(adcs); i++) {
        if (!adc_is_ready_dt(adcs[i])) {
            printf("ADC %s is not ready\n", adcs[i]->dev->name);
            return -ENODEV;
        }
        ret = adc_channel_setup_dt(adcs[i]);
        if (ret < 0) {
            printf("ADC channel %d setup failed: %d\n",
                   adcs[i]->channel_id, ret);
            return ret;
        }
    }

    for (int i = 0; i < ARRAY_SIZE(leds); i++) {
        if (!gpio_is_ready_dt(leds[i]) ||
            gpio_pin_configure_dt(leds[i], GPIO_OUTPUT_INACTIVE) < 0) {
            printf("LED init failed\n");
            return -ENODEV;
        }
    }

    if (!gpio_is_ready_dt(&joy_sw) ||
        gpio_pin_configure_dt(&joy_sw, GPIO_INPUT) < 0) {
        printf("Joystick switch (P2.0) init failed\n");
        return -ENODEV;
    }

    return 0;
}

int main(void)
{
    int32_t pin_full_mv;

    if (hw_init() < 0) {
        return 0;
    }

    /* Full-scale raw value = stick at JOY_VCC_MV seen through the divider */
    pin_full_mv = JOY_VCC_MV * R_BOTTOM_OHMS / (R_TOP_OHMS + R_BOTTOM_OHMS);
    full_scale_raw = pin_full_mv * (BIT(adc_x.resolution) - 1) / adc_x.vref_mv;

    printf("MAX32690 joystick ADC started\n");
    printf("ADC: %d-bit, %d mV reference; stick %d mV -> pin %d mV -> raw %d\n",
           adc_x.resolution, adc_x.vref_mv, JOY_VCC_MV, pin_full_mv,
           full_scale_raw);
    printf("Calibrating - leave the joystick centred...\n");

    if (calibrate(&axis_x) < 0 || calibrate(&axis_y) < 0) {
        printf("ADC read failed during calibration\n");
        return 0;
    }

    while (1) {
        int32_t raw_x, raw_y;
        int x_pct, y_pct;
        bool sw_pressed;
        const char *dir;

        if (read_raw(&adc_x, &raw_x) < 0 || read_raw(&adc_y, &raw_y) < 0) {
            printf("ADC read failed\n");
            k_msleep(SAMPLE_PERIOD_MS);
            continue;
        }

        x_pct = raw_to_percent(&axis_x, raw_x);
        y_pct = raw_to_percent(&axis_y, raw_y);
        sw_pressed = gpio_pin_get_dt(&joy_sw) == 1;
        dir = direction(x_pct, y_pct);

        gpio_pin_set_dt(&led_red, sw_pressed);
        gpio_pin_set_dt(&led_green, strcmp(dir, "CENTER") != 0);

        printf("X=%4d (%4d mV, %+4d%%)  Y=%4d (%4d mV, %+4d%%)  SW=%-8s %s\n",
               raw_x, raw_to_stick_mv(&adc_x, raw_x), x_pct,
               raw_y, raw_to_stick_mv(&adc_y, raw_y), y_pct,
               sw_pressed ? "PRESSED" : "released", dir);

        k_msleep(SAMPLE_PERIOD_MS);
    }

    return 0;
}
