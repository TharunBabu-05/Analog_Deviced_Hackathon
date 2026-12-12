#include <stdio.h>
#include <stdbool.h>

#include <zephyr/kernel.h>
#include <zephyr/drivers/gpio.h>

/* Time for the mechanical switch contacts to stop bouncing */
#define DEBOUNCE_MS 50
/* How often to check whether the button has been released */
#define RELEASE_POLL_MS 10

/* D1 = red LED on P0.14, D2 = green LED on P2.12 (both active-low) */
#define LED_RED_NODE   DT_NODELABEL(red_led)
#define LED_GREEN_NODE DT_NODELABEL(green_led)
/* Push button on P4.0 (active-low, internal pull-up) */
#define BUTTON_NODE    DT_NODELABEL(pb0)

static const struct gpio_dt_spec led_red =
    GPIO_DT_SPEC_GET(LED_RED_NODE, gpios);
static const struct gpio_dt_spec led_green =
    GPIO_DT_SPEC_GET(LED_GREEN_NODE, gpios);
static const struct gpio_dt_spec button =
    GPIO_DT_SPEC_GET(BUTTON_NODE, gpios);

static struct gpio_callback button_cb_data;

/* Signalled from the interrupt, handled in main() */
static K_SEM_DEFINE(button_sem, 0, 1);

/* LED patterns cycled on each button press */
enum led_mode {
    MODE_ALL_OFF,
    MODE_RED_ON,
    MODE_GREEN_ON,
    MODE_BOTH_ON,
    MODE_COUNT
};

static const char *const mode_names[MODE_COUNT] = {
    "both OFF",
    "D1 (red) ON",
    "D2 (green) ON",
    "both ON",
};

/*
 * Runs in interrupt context: keep it short, no printf here.
 * It only wakes main(); main() reads the real pin level to decide
 * what happened, so bounce or release edges can't count as presses.
 */
static void button_pressed(const struct device *dev,
                           struct gpio_callback *cb, uint32_t pins)
{
    k_sem_give(&button_sem);
}

/*
 * Returns true once for a complete click (press then release).
 * Returns false if the wake-up was noise (button not actually held).
 */
static bool wait_for_click(void)
{
    /* gpio_pin_get_dt() handles active-low: 1 means pressed */
    if (gpio_pin_get_dt(&button) != 1) {
        k_sem_reset(&button_sem);
        return false;
    }

    /* Button is held: wait until it is let go */
    while (gpio_pin_get_dt(&button) == 1) {
        k_msleep(RELEASE_POLL_MS);
    }

    /* Let the release bounce settle, then drop any edges it caused */
    k_msleep(DEBOUNCE_MS);
    k_sem_reset(&button_sem);

    return true;
}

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

static int button_init(void)
{
    int ret;

    if (!gpio_is_ready_dt(&button)) {
        printf("Button GPIO is not ready\n");
        return -ENODEV;
    }

    ret = gpio_pin_configure_dt(&button, GPIO_INPUT);
    if (ret < 0) {
        printf("Button configuration failed: %d\n", ret);
        return ret;
    }

    /* Interrupt when the button goes from released to pressed */
    ret = gpio_pin_interrupt_configure_dt(&button, GPIO_INT_EDGE_TO_ACTIVE);
    if (ret < 0) {
        printf("Button interrupt configuration failed: %d\n", ret);
        return ret;
    }

    gpio_init_callback(&button_cb_data, button_pressed, BIT(button.pin));
    gpio_add_callback(button.port, &button_cb_data);

    return 0;
}

static void apply_mode(enum led_mode mode)
{
    gpio_pin_set_dt(&led_red,   mode == MODE_RED_ON   || mode == MODE_BOTH_ON);
    gpio_pin_set_dt(&led_green, mode == MODE_GREEN_ON || mode == MODE_BOTH_ON);
}

int main(void)
{
    enum led_mode mode = MODE_ALL_OFF;
    uint32_t press_count = 0;

    if (led_init(&led_red, "Red (D1)") < 0 ||
        led_init(&led_green, "Green (D2)") < 0 ||
        button_init() < 0) {
        return 0;
    }

    printf("MAX32690 button test started\n");
    printf("Press the button (P4.0) to cycle the LED pattern\n");
    apply_mode(mode);

    while (1) {
        /* Sleep until the interrupt signals a press */
        k_sem_take(&button_sem, K_FOREVER);

        /* Change the LEDs only after the button is released */
        if (!wait_for_click()) {
            continue;
        }

        press_count++;
        mode = (mode + 1) % MODE_COUNT;
        apply_mode(mode);

        printf("Press #%u -> %s\n", press_count, mode_names[mode]);
    }

    return 0;
}
