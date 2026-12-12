#include <stdio.h>
#include <stdbool.h>

#include <zephyr/kernel.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/counter.h>

/*
 * Timer-interrupt PWM: hardware Timer 1 interrupts every TICK_US. On each
 * tick the interrupt handler advances a phase counter (0..PWM_LEVELS-1) and
 * drives each LED ON while phase < its duty. One full phase cycle is one PWM
 * period: 100 us x 50 = 5 ms, i.e. 200 Hz, too fast for the eye to see.
 *
 * main() cross-fades the LEDs: D1 (red) fades up while D2 (green) fades down.
 */

#define TICK_US      100  /* timer interrupt period */
#define PWM_LEVELS   50   /* brightness resolution (ticks per PWM period) */
#define FADE_STEP_MS 20   /* 50 steps x 20 ms = 1 s per fade */

#define LED_RED_NODE   DT_NODELABEL(red_led)
#define LED_GREEN_NODE DT_NODELABEL(green_led)

#define LED_COUNT 2

static const struct gpio_dt_spec leds[LED_COUNT] = {
    GPIO_DT_SPEC_GET(LED_RED_NODE, gpios),
    GPIO_DT_SPEC_GET(LED_GREEN_NODE, gpios),
};

static const struct device *const timer_dev =
    DEVICE_DT_GET(DT_NODELABEL(pwm_timer));

/* Written by main(), read by the interrupt: 0 = off, PWM_LEVELS = full */
static volatile uint8_t duty[LED_COUNT];

static uint8_t phase;
static bool led_on[LED_COUNT];
static volatile uint32_t tick_count;

static struct counter_alarm_cfg alarm_cfg;

/* Runs in interrupt context every TICK_US */
static void pwm_tick(const struct device *dev, uint8_t chan, uint32_t ticks,
                     void *user_data)
{
    /* The driver's alarms are one-shot: re-arm first to keep the period steady */
    counter_set_channel_alarm(dev, 0, &alarm_cfg);

    tick_count++;

    if (++phase >= PWM_LEVELS) {
        phase = 0;
    }

    for (int i = 0; i < LED_COUNT; i++) {
        bool on = phase < duty[i];

        /* Only touch the pin when it changes, to keep the interrupt short */
        if (on != led_on[i]) {
            led_on[i] = on;
            gpio_pin_set_dt(&leds[i], on);
        }
    }
}

/*
 * Squared curve: the eye is far more sensitive to changes at low
 * brightness, so a linear duty cycle looks like it jumps then stalls.
 */
static uint8_t level_to_duty(int level)
{
    return (uint8_t)((level * level) / PWM_LEVELS);
}

static int hw_init(void)
{
    int ret;

    for (int i = 0; i < LED_COUNT; i++) {
        if (!gpio_is_ready_dt(&leds[i]) ||
            gpio_pin_configure_dt(&leds[i], GPIO_OUTPUT_INACTIVE) < 0) {
            printf("LED %d init failed\n", i);
            return -ENODEV;
        }
    }

    if (!device_is_ready(timer_dev)) {
        printf("Timer device %s is not ready\n", timer_dev->name);
        return -ENODEV;
    }

    alarm_cfg.flags = 0;  /* relative to now */
    alarm_cfg.ticks = counter_us_to_ticks(timer_dev, TICK_US);
    alarm_cfg.callback = pwm_tick;
    alarm_cfg.user_data = NULL;

    printf("Timer 1: %u Hz clock, %u ticks per %u us interrupt\n",
           counter_get_frequency(timer_dev), alarm_cfg.ticks, TICK_US);

    ret = counter_set_channel_alarm(timer_dev, 0, &alarm_cfg);
    if (ret < 0) {
        printf("Timer alarm setup failed: %d\n", ret);
        return ret;
    }

    return 0;
}

int main(void)
{
    bool red_rising = true;
    int level = 0;
    uint32_t last_ticks = 0;
    int64_t last_ms;

    if (hw_init() < 0) {
        return 0;
    }

    printf("MAX32690 timer-interrupt PWM fade started\n");
    printf("PWM: %d levels at %d Hz\n", PWM_LEVELS,
           1000000 / (TICK_US * PWM_LEVELS));
    last_ms = k_uptime_get();

    while (1) {
        duty[0] = level_to_duty(level);               /* D1 red */
        duty[1] = level_to_duty(PWM_LEVELS - level);  /* D2 green */

        if (red_rising) {
            if (++level >= PWM_LEVELS) {
                red_rising = false;
            }
        } else if (--level <= 0) {
            red_rising = true;

            /* Once per full cycle: show the measured interrupt rate */
            uint32_t ticks = tick_count;
            int64_t now = k_uptime_get();

            printf("Cycle done: %u timer interrupts/s\n",
                   (uint32_t)((uint64_t)(ticks - last_ticks) * 1000 /
                              (now - last_ms)));
            last_ticks = ticks;
            last_ms = now;
        }

        k_msleep(FADE_STEP_MS);
    }

    return 0;
}
