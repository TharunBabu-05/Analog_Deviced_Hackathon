#include <stdio.h>
#include <stdbool.h>

#include <zephyr/kernel.h>
#include <zephyr/drivers/gpio.h>

#define SLEEP_TIME_MS 500

/* D1 = red LED on P0.14, D2 = green LED on P2.12 (both active-low) */
#define LED_RED_NODE   DT_NODELABEL(red_led)
#define LED_GREEN_NODE DT_NODELABEL(green_led)

static const struct gpio_dt_spec led_red =
    GPIO_DT_SPEC_GET(LED_RED_NODE, gpios);
static const struct gpio_dt_spec led_green =
    GPIO_DT_SPEC_GET(LED_GREEN_NODE, gpios);

static int led_init(const struct gpio_dt_spec *led, const char *name)
{
    int ret;

    if (!gpio_is_ready_dt(led)) {
        printf("%s LED GPIO is not ready\n", name);
        return -ENODEV;
    }

    ret = gpio_pin_configure_dt(led, GPIO_OUTPUT_INACTIVE);
    if (ret < 0) {
        printf("%s LED configuration failed: %d\n", name, ret);
    }

    return ret;
}

int main(void)
{
    bool state = false;

    if (led_init(&led_red, "Red (D1)") < 0 ||
        led_init(&led_green, "Green (D2)") < 0) {
        return 0;
    }

    printf("MAX32690 LED test started\n");

    while (1) {
        /* Alternate: red on / green off, then red off / green on */
        gpio_pin_set_dt(&led_red, state);
        gpio_pin_set_dt(&led_green, !state);

        printf("D1 (red): %s  D2 (green): %s\n",
               state ? "ON " : "OFF", state ? "OFF" : "ON ");

        state = !state;
        k_msleep(SLEEP_TIME_MS);
    }

    return 0;
}
