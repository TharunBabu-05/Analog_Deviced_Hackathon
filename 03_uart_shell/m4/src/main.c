#include <stdbool.h>
#include <stdlib.h>
#include <string.h>

#include <zephyr/kernel.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/shell/shell.h>
#include <zephyr/sys/atomic.h>

/*
 * Control the board from a serial terminal (COM12, 115200 8N1).
 * Type "help" or press Tab at the prompt to see the commands.
 */

#define BLINK_MIN_MS 50
#define BLINK_MAX_MS 10000

/* D1 = red LED on P0.14, D2 = green LED on P2.12 (both active-low) */
#define LED_RED_NODE   DT_NODELABEL(red_led)
#define LED_GREEN_NODE DT_NODELABEL(green_led)
/* Push button on P4.0 (active-low, internal pull-up) */
#define BUTTON_NODE    DT_NODELABEL(pb0)

#define LED_COUNT 2
#define LED_MASK_ALL (BIT(0) | BIT(1))

static const struct gpio_dt_spec leds[LED_COUNT] = {
    GPIO_DT_SPEC_GET(LED_RED_NODE, gpios),
    GPIO_DT_SPEC_GET(LED_GREEN_NODE, gpios),
};
static const char *const led_names[LED_COUNT] = { "D1 (red)", "D2 (green)" };

static const struct gpio_dt_spec button =
    GPIO_DT_SPEC_GET(BUTTON_NODE, gpios);

/* Software copy of each LED's state (true = ON) */
static bool led_state[LED_COUNT];

/* Which LEDs the blink timer is toggling (bit 0 = red, bit 1 = green) */
static atomic_t blink_mask;
static uint32_t blink_period_ms;

static void led_write(int i, bool on)
{
    led_state[i] = on;
    gpio_pin_set_dt(&leds[i], on);
}

/* Timer callback (interrupt context): toggle every blinking LED */
static void blink_timer_handler(struct k_timer *timer)
{
    atomic_val_t mask = atomic_get(&blink_mask);

    for (int i = 0; i < LED_COUNT; i++) {
        if (mask & BIT(i)) {
            led_write(i, !led_state[i]);
        }
    }
}

static K_TIMER_DEFINE(blink_timer, blink_timer_handler, NULL);

static void blink_stop(uint32_t mask)
{
    if ((atomic_and(&blink_mask, ~mask) & ~mask) == 0) {
        k_timer_stop(&blink_timer);
    }
}

/* Parse "red" / "green" / "both" (also d1 / d2 / all) into an LED mask */
static int parse_target(const struct shell *sh, const char *arg)
{
    if (!strcmp(arg, "red") || !strcmp(arg, "d1")) {
        return BIT(0);
    }
    if (!strcmp(arg, "green") || !strcmp(arg, "d2")) {
        return BIT(1);
    }
    if (!strcmp(arg, "both") || !strcmp(arg, "all")) {
        return LED_MASK_ALL;
    }

    shell_error(sh, "Unknown LED '%s' (use red, green or both)", arg);
    return -EINVAL;
}

static int led_set_cmd(const struct shell *sh, char **argv, bool on)
{
    int mask = parse_target(sh, argv[1]);

    if (mask < 0) {
        return mask;
    }

    blink_stop(mask);

    for (int i = 0; i < LED_COUNT; i++) {
        if (mask & BIT(i)) {
            led_write(i, on);
            shell_print(sh, "%s -> %s", led_names[i], on ? "ON" : "OFF");
        }
    }

    return 0;
}

static int cmd_led_on(const struct shell *sh, size_t argc, char **argv)
{
    return led_set_cmd(sh, argv, true);
}

static int cmd_led_off(const struct shell *sh, size_t argc, char **argv)
{
    return led_set_cmd(sh, argv, false);
}

static int cmd_led_toggle(const struct shell *sh, size_t argc, char **argv)
{
    int mask = parse_target(sh, argv[1]);

    if (mask < 0) {
        return mask;
    }

    blink_stop(mask);

    for (int i = 0; i < LED_COUNT; i++) {
        if (mask & BIT(i)) {
            led_write(i, !led_state[i]);
            shell_print(sh, "%s -> %s", led_names[i],
                        led_state[i] ? "ON" : "OFF");
        }
    }

    return 0;
}

static int cmd_led_blink(const struct shell *sh, size_t argc, char **argv)
{
    int mask = parse_target(sh, argv[1]);
    char *end;
    unsigned long period;

    if (mask < 0) {
        return mask;
    }

    period = strtoul(argv[2], &end, 10);
    if (*end != '\0' || period < BLINK_MIN_MS || period > BLINK_MAX_MS) {
        shell_error(sh, "Period must be %d..%d ms", BLINK_MIN_MS, BLINK_MAX_MS);
        return -EINVAL;
    }

    /* All blinking LEDs share one timer, so the new period applies to all */
    blink_period_ms = period;
    atomic_or(&blink_mask, mask);
    k_timer_start(&blink_timer, K_MSEC(period), K_MSEC(period));

    shell_print(sh, "Blinking every %lu ms (type 'led stop' to stop)", period);
    return 0;
}

static int cmd_led_stop(const struct shell *sh, size_t argc, char **argv)
{
    blink_stop(LED_MASK_ALL);
    shell_print(sh, "Blinking stopped");
    return 0;
}

static int cmd_led_status(const struct shell *sh, size_t argc, char **argv)
{
    atomic_val_t mask = atomic_get(&blink_mask);

    for (int i = 0; i < LED_COUNT; i++) {
        if (mask & BIT(i)) {
            shell_print(sh, "%s: BLINKING (%u ms)", led_names[i],
                        blink_period_ms);
        } else {
            shell_print(sh, "%s: %s", led_names[i],
                        led_state[i] ? "ON" : "OFF");
        }
    }

    return 0;
}

static int cmd_button(const struct shell *sh, size_t argc, char **argv)
{
    /* gpio_pin_get_dt() handles active-low: 1 means pressed */
    int pressed = gpio_pin_get_dt(&button);

    if (pressed < 0) {
        shell_error(sh, "Button read failed: %d", pressed);
        return pressed;
    }

    shell_print(sh, "Button (P4.0): %s", pressed ? "PRESSED" : "released");
    return 0;
}

static int cmd_board(const struct shell *sh, size_t argc, char **argv)
{
    int64_t uptime_ms = k_uptime_get();

    shell_print(sh, "SoC     : MAX32690 (Cortex-M4F)");
    shell_print(sh, "Board   : %s", CONFIG_BOARD_TARGET);
    shell_print(sh, "CPU clk : %u Hz", sys_clock_hw_cycles_per_sec());
    shell_print(sh, "Uptime  : %u.%03u s", (uint32_t)(uptime_ms / 1000),
                (uint32_t)(uptime_ms % 1000));
    return 0;
}

SHELL_STATIC_SUBCMD_SET_CREATE(led_cmds,
    SHELL_CMD_ARG(on, NULL, "Turn LED on: led on <red|green|both>",
                  cmd_led_on, 2, 0),
    SHELL_CMD_ARG(off, NULL, "Turn LED off: led off <red|green|both>",
                  cmd_led_off, 2, 0),
    SHELL_CMD_ARG(toggle, NULL, "Toggle LED: led toggle <red|green|both>",
                  cmd_led_toggle, 2, 0),
    SHELL_CMD_ARG(blink, NULL,
                  "Blink LED: led blink <red|green|both> <period_ms>",
                  cmd_led_blink, 3, 0),
    SHELL_CMD(stop, NULL, "Stop all blinking", cmd_led_stop),
    SHELL_CMD(status, NULL, "Show LED states", cmd_led_status),
    SHELL_SUBCMD_SET_END
);

SHELL_CMD_REGISTER(led, &led_cmds, "Control D1 (red) and D2 (green)", NULL);
SHELL_CMD_REGISTER(button, NULL, "Read the push button (P4.0)", cmd_button);
SHELL_CMD_REGISTER(board, NULL, "Show board information", cmd_board);

static int gpio_init(void)
{
    for (int i = 0; i < LED_COUNT; i++) {
        if (!gpio_is_ready_dt(&leds[i]) ||
            gpio_pin_configure_dt(&leds[i], GPIO_OUTPUT_INACTIVE) < 0) {
            printk("%s LED init failed\n", led_names[i]);
            return -ENODEV;
        }
    }

    if (!gpio_is_ready_dt(&button) ||
        gpio_pin_configure_dt(&button, GPIO_INPUT) < 0) {
        printk("Button init failed\n");
        return -ENODEV;
    }

    return 0;
}

int main(void)
{
    if (gpio_init() < 0) {
        return 0;
    }

    printk("MAX32690 UART shell ready. Type 'help' for commands.\n");

    /* The shell runs in its own thread; main() has nothing else to do */
    return 0;
}
