#include <stdio.h>
#include <stdlib.h>
#include <stdbool.h>

#include <zephyr/kernel.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/counter.h>
#include <zephyr/shell/shell.h>

/*
 * SCARA guide sections 6 + 7: one TMC2209 + one stepper, STEP/DIR/EN.
 *
 * Step engine: hardware Timer 1 raises an interrupt for every STEP pulse.
 * The interrupt emits the pulse, counts position and computes the next
 * interval with a trapezoidal (accelerate / cruise / decelerate) profile in
 * integer math only - no floating point, printing or waiting in the ISR.
 *
 * Control: serial shell on COM12 ("motor ..." commands) and SW2, which runs
 * the acceptance test (1 rev forward, 1 rev back).
 */

/* ---------- Mechanical / driver settings ---------- */

#define FULL_STEPS_PER_REV 200   /* 1.8 degree motor (17HS series) */
#define MICROSTEPS         8     /* TMC2209 MS1 = MS2 = GND (no shield jumpers) */
#define STEPS_PER_REV      (FULL_STEPS_PER_REV * MICROSTEPS)  /* 1600 */

/* Conservative defaults for first spin (guide 7.1: start slow) */
#define DEFAULT_START_SPS  200   /* steps/s at start and end of a move */
#define DEFAULT_MAX_SPS    1600  /* 1 rev/s = 60 RPM */
#define DEFAULT_ACCEL      1600  /* steps/s^2 (0 -> max in 1 s) */
#define LIMIT_MAX_SPS      8000  /* hard cap for the shell commands */

#define STEP_PULSE_US      10    /* TMC2209 needs >= 100 ns high time */
#define DIR_SETUP_US       5     /* TMC2209 needs >= 20 ns DIR setup */
#define ENABLE_SETTLE_MS   10

/* ---------- Hardware ---------- */

#define USER_NODE DT_PATH(zephyr_user)

static const struct gpio_dt_spec step_pin = GPIO_DT_SPEC_GET(USER_NODE, step_gpios);
static const struct gpio_dt_spec dir_pin = GPIO_DT_SPEC_GET(USER_NODE, dir_gpios);
/* EN is optional: the shield EN (D8) may be tied straight to GND */
static const struct gpio_dt_spec en_pin = GPIO_DT_SPEC_GET_OR(USER_NODE, en_gpios, {0});
#define HAS_EN_PIN (en_pin.port != NULL)
static const struct gpio_dt_spec button = GPIO_DT_SPEC_GET(DT_NODELABEL(pb0), gpios);
static const struct gpio_dt_spec led_red = GPIO_DT_SPEC_GET(DT_NODELABEL(red_led), gpios);
static const struct gpio_dt_spec led_green =
    GPIO_DT_SPEC_GET(DT_NODELABEL(green_led), gpios);

static const struct device *const timer_dev = DEVICE_DT_GET(DT_NODELABEL(step_timer));

/* ---------- Axis model (guide 7.2) ---------- */

typedef enum { AXIS_DISABLED, AXIS_IDLE, AXIS_ACCEL, AXIS_RUN, AXIS_DECEL,
               AXIS_FAULT } axis_state_t;

static const char *const state_names[] = {
    "DISABLED", "IDLE", "ACCEL", "RUN", "DECEL", "FAULT",
};

struct axis {
    volatile axis_state_t state;
    volatile int32_t current_step;   /* absolute position, 1 per pulse */
    int32_t target_step;
    volatile uint32_t steps_left;    /* in the current move */
    int dir;                         /* +1 / -1 */

    /* Profile, rates in steps/s scaled by 256 (Q8) */
    uint32_t start_q8, max_q8, rate_q8;
    uint32_t accel;                  /* steps/s^2 */

    uint32_t start_sps, max_sps;     /* settings */
};

static struct axis ax = {
    .state = AXIS_DISABLED,
    .start_sps = DEFAULT_START_SPS,
    .max_sps = DEFAULT_MAX_SPS,
    .accel = DEFAULT_ACCEL,
};

static struct counter_alarm_cfg alarm_cfg;
static uint32_t timer_hz;

static K_SEM_DEFINE(move_done_sem, 0, 1);

/* Steps needed to slow from rate_q8 down to start_q8: (v^2 - vs^2) / 2a */
static uint32_t decel_distance(void)
{
    uint64_t v2 = (uint64_t)ax.rate_q8 * ax.rate_q8;
    uint64_t vs2 = (uint64_t)ax.start_q8 * ax.start_q8;

    if (v2 <= vs2) {
        return 0;
    }
    return (uint32_t)((v2 - vs2) / (2ULL * ax.accel * 65536ULL));
}

static uint32_t rate_to_ticks(uint32_t rate_q8)
{
    return (uint32_t)(((uint64_t)timer_hz * 256U) / rate_q8);
}

/* Timer 1 interrupt: one STEP pulse, then schedule the next one */
static void step_isr(const struct device *dev, uint8_t chan, uint32_t ticks,
                     void *user_data)
{
    if (ax.state != AXIS_ACCEL && ax.state != AXIS_RUN && ax.state != AXIS_DECEL) {
        return;
    }

    /* 1. Pulse */
    gpio_pin_set_dt(&step_pin, 1);
    k_busy_wait(STEP_PULSE_US);
    gpio_pin_set_dt(&step_pin, 0);

    ax.current_step += ax.dir;
    ax.steps_left--;

    if (ax.steps_left == 0) {
        ax.state = AXIS_IDLE;
        k_sem_give(&move_done_sem);
        return;
    }

    /* 2. Profile: dv = a * dt = a / v  (Q8: (a << 16) / v_q8) */
    if (ax.steps_left <= decel_distance()) {
        ax.state = AXIS_DECEL;
        uint32_t dv = (uint32_t)(((uint64_t)ax.accel << 16) / ax.rate_q8);

        ax.rate_q8 = (ax.rate_q8 > ax.start_q8 + dv) ? ax.rate_q8 - dv : ax.start_q8;
    } else if (ax.rate_q8 < ax.max_q8) {
        ax.state = AXIS_ACCEL;
        ax.rate_q8 += (uint32_t)(((uint64_t)ax.accel << 16) / ax.rate_q8);
        if (ax.rate_q8 >= ax.max_q8) {
            ax.rate_q8 = ax.max_q8;
            ax.state = AXIS_RUN;
        }
    }

    /* 3. Next pulse (driver alarms are one-shot: re-arm every step) */
    alarm_cfg.ticks = rate_to_ticks(ax.rate_q8);
    if (counter_set_channel_alarm(dev, 0, &alarm_cfg) < 0) {
        ax.state = AXIS_FAULT;
        k_sem_give(&move_done_sem);
    }
}

/* ---------- Axis service (thread context) ---------- */

static void axis_enable(bool on)
{
    if (HAS_EN_PIN) {
        gpio_pin_set_dt(&en_pin, on);
    }
    gpio_pin_set_dt(&led_green, on);
    if (on) {
        k_msleep(ENABLE_SETTLE_MS);
        if (ax.state == AXIS_DISABLED) {
            ax.state = AXIS_IDLE;
        }
    } else {
        ax.state = AXIS_DISABLED;
    }
    printf("Driver %s\n", on ? "ENABLED (EN low)" : "DISABLED (EN high)");
}

static void axis_stop(void)
{
    counter_cancel_channel_alarm(timer_dev, 0);
    if (ax.state == AXIS_ACCEL || ax.state == AXIS_RUN || ax.state == AXIS_DECEL) {
        ax.state = AXIS_IDLE;
        k_sem_give(&move_done_sem);
    }
}

/* Start a relative move; returns immediately (motion runs in the ISR) */
static int axis_move_relative(int32_t steps)
{
    if (ax.state == AXIS_DISABLED) {
        printf("Move refused: driver disabled (use 'motor enable')\n");
        return -EPERM;
    }
    if (ax.state != AXIS_IDLE) {
        printf("Move refused: axis busy (%s)\n", state_names[ax.state]);
        return -EBUSY;
    }
    if (steps == 0) {
        return 0;
    }

    /* DIR only changes while stopped, with setup time before the first STEP */
    ax.dir = steps > 0 ? 1 : -1;
    gpio_pin_set_dt(&dir_pin, steps > 0);
    k_busy_wait(DIR_SETUP_US);

    ax.steps_left = (uint32_t)abs(steps);
    ax.target_step = ax.current_step + steps;
    ax.start_q8 = ax.start_sps * 256U;
    ax.max_q8 = MAX(ax.max_sps, ax.start_sps) * 256U;
    ax.rate_q8 = ax.start_q8;
    ax.state = AXIS_ACCEL;
    k_sem_reset(&move_done_sem);

    printf("Move %+d steps (%+d.%02d rev): start %u, max %u steps/s, accel %u\n",
           steps, steps / STEPS_PER_REV,
           abs(steps % STEPS_PER_REV) * 100 / STEPS_PER_REV,
           ax.start_sps, ax.max_sps, ax.accel);

    alarm_cfg.ticks = rate_to_ticks(ax.rate_q8);
    return counter_set_channel_alarm(timer_dev, 0, &alarm_cfg);
}

static int axis_wait_idle(k_timeout_t timeout)
{
    int64_t t0 = k_uptime_get();
    int ret = k_sem_take(&move_done_sem, timeout);

    if (ret < 0) {
        axis_stop();
        printf("Move TIMEOUT - stopped\n");
        return ret;
    }
    printf("Move done in %u ms: position %d steps, state %s\n",
           (uint32_t)(k_uptime_get() - t0), ax.current_step, state_names[ax.state]);
    return ax.state == AXIS_FAULT ? -EIO : 0;
}

/* Guide 7.3: enable, short move, reverse, disable */
static void acceptance_test(void)
{
    printf("\n=== Acceptance test M1-01 / M1-02: 1 rev forward, 1 rev back ===\n");
    gpio_pin_set_dt(&led_red, 0);
    axis_enable(true);

    if (axis_move_relative(STEPS_PER_REV) < 0 || axis_wait_idle(K_SECONDS(10)) < 0) {
        goto fail;
    }
    k_msleep(500);
    if (axis_move_relative(-STEPS_PER_REV) < 0 || axis_wait_idle(K_SECONDS(10)) < 0) {
        goto fail;
    }

    axis_enable(false);
    printf("=== PASS: back at position %d (expected 0 if started at 0) ===\n\n",
           ax.current_step);
    return;

fail:
    axis_stop();
    axis_enable(false);
    ax.state = AXIS_FAULT;
    gpio_pin_set_dt(&led_red, 1);
    printf("=== FAIL: driver disabled ===\n\n");
}

/* ---------- Shell commands ---------- */

static int cmd_enable(const struct shell *sh, size_t argc, char **argv)
{
    axis_enable(true);
    return 0;
}

static int cmd_disable(const struct shell *sh, size_t argc, char **argv)
{
    axis_stop();
    axis_enable(false);
    return 0;
}

static int cmd_move(const struct shell *sh, size_t argc, char **argv)
{
    return axis_move_relative((int32_t)strtol(argv[1], NULL, 10));
}

static int cmd_rev(const struct shell *sh, size_t argc, char **argv)
{
    /* Revolutions, may be negative; tenths allowed via "rev 0.5" -> 800 steps */
    double revs = strtod(argv[1], NULL);

    return axis_move_relative((int32_t)(revs * STEPS_PER_REV));
}

static int cmd_speed(const struct shell *sh, size_t argc, char **argv)
{
    uint32_t sps = (uint32_t)strtoul(argv[1], NULL, 10);

    if (sps < 50 || sps > LIMIT_MAX_SPS) {
        shell_error(sh, "max speed must be 50..%d steps/s", LIMIT_MAX_SPS);
        return -EINVAL;
    }
    ax.max_sps = sps;
    if (argc > 2) {
        ax.accel = CLAMP((uint32_t)strtoul(argv[2], NULL, 10), 100U, 50000U);
    }
    shell_print(sh, "max %u steps/s (%u RPM), accel %u steps/s^2", ax.max_sps,
                ax.max_sps * 60 / STEPS_PER_REV, ax.accel);
    return 0;
}

static int cmd_stop(const struct shell *sh, size_t argc, char **argv)
{
    axis_stop();
    shell_print(sh, "stopped at %d", ax.current_step);
    return 0;
}

static int cmd_zero(const struct shell *sh, size_t argc, char **argv)
{
    if (ax.state != AXIS_IDLE && ax.state != AXIS_DISABLED) {
        shell_error(sh, "stop the axis first");
        return -EBUSY;
    }
    ax.current_step = 0;
    shell_print(sh, "position set to 0");
    return 0;
}

static int cmd_status(const struct shell *sh, size_t argc, char **argv)
{
    shell_print(sh, "state %s, position %d steps (%d.%02d rev), EN pin %s",
                state_names[ax.state], ax.current_step,
                ax.current_step / STEPS_PER_REV,
                abs(ax.current_step % STEPS_PER_REV) * 100 / STEPS_PER_REV,
                !HAS_EN_PIN ? "tied to GND (always enabled)" :
                gpio_pin_get_dt(&en_pin) ? "LOW (enabled)" : "HIGH (disabled)");
    shell_print(sh, "profile: start %u, max %u steps/s, accel %u; %d steps/rev",
                ax.start_sps, ax.max_sps, ax.accel, STEPS_PER_REV);
    return 0;
}

/*
 * Wiring check: slow STEP pulses (250 ms high, 250 ms low) that a
 * multimeter or LED can follow. Each pulse moves the motor one microstep
 * (1/1600 rev), so expect a small "tick" rather than visible rotation.
 */
static int cmd_slow(const struct shell *sh, size_t argc, char **argv)
{
    int n = argc > 1 ? CLAMP(atoi(argv[1]), 1, 100) : 10;

    if (ax.state != AXIS_IDLE && ax.state != AXIS_DISABLED) {
        shell_error(sh, "stop the axis first");
        return -EBUSY;
    }
    if (ax.state == AXIS_DISABLED) {
        axis_enable(true);
    }

    gpio_pin_set_dt(&dir_pin, 1);
    k_busy_wait(DIR_SETUP_US);
    shell_print(sh, "%d slow STEP pulses on P0.8 / shield D2: measure ~3.3 V / 0 V", n);

    for (int i = 0; i < n; i++) {
        gpio_pin_set_dt(&step_pin, 1);
        shell_print(sh, "  pulse %d: STEP HIGH", i + 1);
        k_msleep(250);
        gpio_pin_set_dt(&step_pin, 0);
        k_msleep(250);
        ax.current_step++;
    }

    shell_print(sh, "done (driver left ENABLED - 'motor disable' when finished)");
    return 0;
}

/*
 * Same timing as the friend's working MSDK test: 400 pulses, 5 ms high /
 * 5 ms low (100 pulses/s, no ramp), forward then reverse - but on our pins.
 */
static int cmd_friend(const struct shell *sh, size_t argc, char **argv)
{
    if (ax.state != AXIS_IDLE && ax.state != AXIS_DISABLED) {
        shell_error(sh, "stop the axis first");
        return -EBUSY;
    }
    axis_enable(true);

    for (int pass = 0; pass < 2; pass++) {
        gpio_pin_set_dt(&dir_pin, pass == 0);
        k_msleep(20);
        shell_print(sh, "%s: 400 pulses, 5 ms high / 5 ms low",
                    pass == 0 ? "Moving forward" : "Moving reverse");

        for (int i = 0; i < 400; i++) {
            gpio_pin_set_dt(&step_pin, 1);
            k_busy_wait(500);
            gpio_pin_set_dt(&step_pin, 0);
            k_busy_wait(500);
        }
        k_msleep(1000);
    }

    axis_enable(false);
    shell_print(sh, "done");
    return 0;
}

/* Hold STEP at a fixed level for DC measurements: motor step 1 / motor step 0 */
static int cmd_steplevel(const struct shell *sh, size_t argc, char **argv)
{
    int level = atoi(argv[1]) ? 1 : 0;

    if (ax.state != AXIS_IDLE && ax.state != AXIS_DISABLED) {
        shell_error(sh, "stop the axis first");
        return -EBUSY;
    }
    gpio_pin_set_dt(&step_pin, level);
    shell_print(sh, "STEP pin held %s: shield D2 should read %s", level ? "HIGH" : "LOW",
                level ? "~3.3 V" : "0 V");
    return 0;
}

static int cmd_test(const struct shell *sh, size_t argc, char **argv)
{
    acceptance_test();
    return 0;
}

SHELL_STATIC_SUBCMD_SET_CREATE(motor_cmds,
    SHELL_CMD(enable, NULL, "Enable driver (EN low)", cmd_enable),
    SHELL_CMD(disable, NULL, "Stop and disable driver (EN high)", cmd_disable),
    SHELL_CMD_ARG(move, NULL, "Relative move: motor move <steps> (+/-)", cmd_move, 2, 0),
    SHELL_CMD_ARG(rev, NULL, "Relative move: motor rev <revolutions> (+/-)", cmd_rev, 2, 0),
    SHELL_CMD_ARG(speed, NULL, "motor speed <max steps/s> [accel steps/s^2]",
                  cmd_speed, 2, 1),
    SHELL_CMD(stop, NULL, "Stop immediately", cmd_stop),
    SHELL_CMD(zero, NULL, "Set current position to 0", cmd_zero),
    SHELL_CMD(status, NULL, "Show axis state", cmd_status),
    SHELL_CMD(test, NULL, "Acceptance test: 1 rev forward + back", cmd_test),
    SHELL_CMD_ARG(slow, NULL, "Wiring check: motor slow [n] = n slow STEP pulses",
                  cmd_slow, 1, 1),
    SHELL_CMD(friend, NULL, "Friend's MSDK test timing: 400 x 5 ms pulses fwd + rev",
              cmd_friend),
    SHELL_CMD_ARG(step, NULL, "Wiring check: motor step 1|0 = hold STEP high/low",
                  cmd_steplevel, 2, 0),
    SHELL_SUBCMD_SET_END
);
SHELL_CMD_REGISTER(motor, &motor_cmds, "Stepper axis 1 (TMC2209)", NULL);

/* ---------- Init ---------- */

static int hw_init(void)
{
    /* Safe states FIRST (guide 7.1): EN inactive = high, STEP low, DIR defined */
    const struct gpio_dt_spec *outs[] = { &step_pin, &dir_pin,
                                          &led_red, &led_green };

    for (int i = 0; i < ARRAY_SIZE(outs); i++) {
        if (!gpio_is_ready_dt(outs[i]) ||
            gpio_pin_configure_dt(outs[i], GPIO_OUTPUT_INACTIVE) < 0) {
            printf("GPIO init failed (%d)\n", i);
            return -ENODEV;
        }
    }

    if (!gpio_is_ready_dt(&button) || gpio_pin_configure_dt(&button, GPIO_INPUT) < 0) {
        printf("Button init failed\n");
        return -ENODEV;
    }

    if (!device_is_ready(timer_dev)) {
        printf("Step timer not ready\n");
        return -ENODEV;
    }
    timer_hz = counter_get_frequency(timer_dev);
    alarm_cfg.flags = 0;  /* relative */
    alarm_cfg.callback = step_isr;
    alarm_cfg.user_data = NULL;

    return 0;
}

int main(void)
{
    bool was_pressed = false;

    if (hw_init() < 0) {
        return 0;
    }

    printf("\nSCARA single-axis stepper (MAX32690 + TMC2209)\n");
    printf("Pins: STEP P2.26, DIR P2.27, EN P2.28 (JH5), 3.3 V logic\n");
    printf("Timer 1: %u Hz; %d steps/rev (1.8 deg x 1/%d)\n", timer_hz,
           STEPS_PER_REV, MICROSTEPS);
    printf("Driver starts DISABLED. Press SW2 for the 1-rev test, or type "
           "'motor' for commands.\n\n");

    /* SW2 -> acceptance test (shell runs in its own thread) */
    while (1) {
        bool pressed = gpio_pin_get_dt(&button) == 1;

        if (pressed && !was_pressed) {
            acceptance_test();
        }
        was_pressed = pressed;
        k_msleep(50);
    }

    return 0;
}
