/* MAX32690 EvKit_V1: three TMC2209 step/dir axes over UART2.
 * DOSA: align the nozzle, run the pump relay for five seconds, spread, and return.
 * SPIRAL: spread and return without dispensing.
 * CENTER: acknowledge that the spreader is at the starting pose.
 * MOVE X|Y|Z|ALL CW|CCW <pulses> <low_us>, STOP, PING, STATUS.
 * Single-word commands work without a line ending.
 */
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <ctype.h>

#include "mxc_device.h"
#include "gpio.h"
#include "mxc_delay.h"
#include "mxc_errors.h"
#include "uart.h"

/* Retained from your verified working firmware. */
#define X_STEP MXC_GPIO_PIN_8   /* P0.8  GPIO Port 0 / JH1, shield X.STEP (D2) */
#define X_DIR  MXC_GPIO_PIN_9   /* P0.9  GPIO Port 0 / JH1, shield X.DIR  (D5) */
#define Y_STEP MXC_GPIO_PIN_28  /* P2.28 GPIO Port 2 / JH5, shield Y.STEP (D3) */
#define Y_DIR  MXC_GPIO_PIN_29  /* P2.29 GPIO Port 2 / JH5, shield Y.DIR  (D6) */
#define Z_STEP MXC_GPIO_PIN_26  /* P2.26 GPIO Port 2 / JH5, shield Z.STEP (D4) */
#define Z_DIR  MXC_GPIO_PIN_27  /* P2.27 GPIO Port 2 / JH5, shield Z.DIR  (D7) */

#define P0_MASK (X_STEP | X_DIR)
#define P2_MASK (Y_STEP | Y_DIR | Z_STEP | Z_DIR)
#define Y_AXIS_MASK (1 << 1)

/* P2.24, JH4 pin 8. This firmware leaves the TFT interface idle.
 * Use a 3.3 V-compatible control input for the separately powered relay module.
 */
#define RELAY_PORT MXC_GPIO2
#define RELAY_PIN  MXC_GPIO_PIN_24
#ifndef RELAY_ACTIVE_LOW
#define RELAY_ACTIVE_LOW 0
#endif
#if RELAY_ACTIVE_LOW != 0 && RELAY_ACTIVE_LOW != 1
#error "RELAY_ACTIVE_LOW must be 0 or 1"
#endif

#define UART_BAUD       115200
#define MIN_PULSES      1UL
#define MAX_PULSES      100000UL
#define MIN_LOW_US      100UL
#define MAX_LOW_US      10000UL
#define HIGH_US         10UL
#define RAMP_STEPS      200UL
#define START_LOW_US    1500UL
#define DIR_SETUP_US    20UL

/* Values from the v33 HTML screenshot and measured output-shaft rotations. */
#define PI                    3.1415927f
#define L1_MM                 228.0f
#define L2_MM                 144.0f
#define NOZZLE_LATERAL_MM    (-50.40f) /* 90 degrees clockwise in the second-link frame. */
#define CENTER_X_MM           161.22f
#define CENTER_Y_MM           161.22f

#define OUTER_RADIUS_MM      48.0f
#define SPIRAL_TURNS          2.0f
#define SPIRAL_PITCH          0.5f
#define BASE_SPEED_RAD_FRAME  0.15f

#define DECEL_EXPONENT        1.0f
#define EDGE_SPEED_RATIO      0.15f
#define SIM_FPS               60.0f
#define PATH_STEP_RAD         0.02f
#define X_PULSES_PER_REV      27480.0f
#define Z_PULSES_PER_REV      31000.0f
#define X_DIR_INVERT          0
#define Z_DIR_INVERT          0
#define MAX_SEGMENT_PULSES    200L

#define DISPENSE_MS           5000U
#define SPREADER_Y_PULSES     7000U
#define Y_CRUISE_LOW_US       600UL
#define PRE_SPREAD_WAIT_MS    1200U
#define START_WAIT_MS         3000U
#define WAIT_SLICE_MS         10U
#define TRANSFER_MS           600U
#define RETURN_MS             2000U
#define TRANSITION_SLICE_MS   10U

typedef struct {
    mxc_gpio_regs_t *port;
    uint32_t step;
    uint32_t dir;
} axis_t;

typedef struct {
    int32_t x;
    int32_t z;
} joint_steps_t;

static const axis_t axes[3] = {
    { MXC_GPIO0, X_STEP, X_DIR },
    { MXC_GPIO2, Y_STEP, Y_DIR },
    { MXC_GPIO2, Z_STEP, Z_DIR }
};

static char rxbuf[96];
static unsigned rxlen;
static int rx_overflow;
static volatile int stop_requested;
static int at_center = 1; /* Start with the manually established spreader pose. */

static void send_text(const char *s)
{
    while (*s) {
        MXC_UART_WriteCharacter(MXC_UART2, (uint8_t)*s++);
    }
}

/* Override the weak startup vector with the SDK asynchronous delay handler. */
void SysTick_Handler(void)
{
    MXC_DelayHandler();
}

static void relay_set(int enabled)
{
    if (enabled != RELAY_ACTIVE_LOW) MXC_GPIO_OutSet(RELAY_PORT, RELAY_PIN);
    else MXC_GPIO_OutClr(RELAY_PORT, RELAY_PIN);
}

static int relay_init(void)
{
    const mxc_gpio_cfg_t relay = {
        .port = RELAY_PORT, .mask = RELAY_PIN,
        .func = MXC_GPIO_FUNC_IN, .pad = MXC_GPIO_PAD_NONE,
        .vssel = MXC_GPIO_VSSEL_VDDIOH, .drvstr = MXC_GPIO_DRVSTR_0
    };

    if (MXC_GPIO_Config(&relay) != E_NO_ERROR) return 0;
    relay_set(0);
    RELAY_PORT->outen_set = RELAY_PIN;
    return 1;
}

/* Configure as inputs first and only enable outputs after both STEP/DIR
 * output latches are LOW. This matches your tested startup sequence. */
static int motor_init(void)
{
    mxc_gpio_cfg_t g0 = {
        .port = MXC_GPIO0, .mask = P0_MASK,
        .func = MXC_GPIO_FUNC_IN, .pad = MXC_GPIO_PAD_NONE,
        .vssel = MXC_GPIO_VSSEL_VDDIOH, .drvstr = MXC_GPIO_DRVSTR_0
    };
    mxc_gpio_cfg_t g2 = {
        .port = MXC_GPIO2, .mask = P2_MASK,
        .func = MXC_GPIO_FUNC_IN, .pad = MXC_GPIO_PAD_NONE,
        .vssel = MXC_GPIO_VSSEL_VDDIOH, .drvstr = MXC_GPIO_DRVSTR_0
    };

    int r0 = MXC_GPIO_Config(&g0);
    int r2 = MXC_GPIO_Config(&g2);
    MXC_GPIO0->outen_clr = P0_MASK;
    MXC_GPIO2->outen_clr = P2_MASK;
    MXC_GPIO0->vssel |= P0_MASK;
    MXC_GPIO2->vssel |= P2_MASK;
    if (r0 != 0 || r2 != 0 ||
        (MXC_GPIO0->vssel & P0_MASK) != P0_MASK ||
        (MXC_GPIO2->vssel & P2_MASK) != P2_MASK) {
        return -1;
    }
    MXC_GPIO_OutClr(MXC_GPIO0, P0_MASK);
    MXC_GPIO_OutClr(MXC_GPIO2, P2_MASK);
    MXC_GPIO0->outen_set = P0_MASK;
    MXC_GPIO2->outen_set = P2_MASK;
    return 0;
}

static int axis_mask(const char *name)
{
    if (!strcmp(name, "X")) return 1;
    if (!strcmp(name, "Y")) return Y_AXIS_MASK;
    if (!strcmp(name, "Z")) return 4;
    if (!strcmp(name, "ALL")) return 7;
    return 0;
}

/* Main receive loop also runs between pulses so STOP need not wait for DONE. */
static void poll_uart(int moving);

static uint32_t low_time(uint32_t i, uint32_t pulses, uint32_t cruise)
{
    uint32_t ramp = pulses / 2;
    if (ramp > RAMP_STEPS) ramp = RAMP_STEPS;
    uint32_t start = cruise > START_LOW_US ? cruise : START_LOW_US;
    if (ramp == 0) return cruise;
    if (i < ramp) return start - (start - cruise) * i / ramp;
    if (i >= pulses - ramp)
        return cruise + (start - cruise) * (i - (pulses - ramp)) / ramp;
    return cruise;
}

static int move_axes(int mask, int cw, uint32_t pulses, uint32_t cruise)
{
    uint32_t step0 = 0, step2 = 0, dir0 = 0, dir2 = 0;
    for (int a = 0; a < 3; a++) {
        if (mask & (1 << a)) {
            if (axes[a].port == MXC_GPIO0) {
                step0 |= axes[a].step; dir0 |= axes[a].dir;
            } else {
                step2 |= axes[a].step; dir2 |= axes[a].dir;
            }
        }
    }

    if (mask & (1 | 4)) at_center = 0;
    MXC_GPIO_OutClr(MXC_GPIO0, step0);
    MXC_GPIO_OutClr(MXC_GPIO2, step2);
    if (cw) {
        MXC_GPIO_OutSet(MXC_GPIO0, dir0);
        MXC_GPIO_OutSet(MXC_GPIO2, dir2);
    } else {
        MXC_GPIO_OutClr(MXC_GPIO0, dir0);
        MXC_GPIO_OutClr(MXC_GPIO2, dir2);
    }
    MXC_Delay(MXC_DELAY_USEC(DIR_SETUP_US));

    for (uint32_t i = 0; i < pulses; i++) {
        poll_uart(1);
        if (stop_requested) break;
        MXC_GPIO_OutSet(MXC_GPIO0, step0);
        MXC_GPIO_OutSet(MXC_GPIO2, step2);
        MXC_Delay(MXC_DELAY_USEC(HIGH_US));
        MXC_GPIO_OutClr(MXC_GPIO0, step0);
        MXC_GPIO_OutClr(MXC_GPIO2, step2);
        MXC_Delay(MXC_DELAY_USEC(low_time(i, pulses, cruise)));
    }
    MXC_GPIO_OutClr(MXC_GPIO0, step0);
    MXC_GPIO_OutClr(MXC_GPIO2, step2);
    return !stop_requested;
}

/* Positive-elbow inverse kinematics for a tool at effective link length l2. */
static int solve_ik(float x, float y, float l2, float *shoulder, float *elbow)
{
    float c = (x*x + y*y - L1_MM*L1_MM - l2*l2) / (2.0f*L1_MM*l2);
    if (!isfinite(c) || c < -1.0f || c > 1.0f) return 0;
    *elbow = acosf(c);
    *shoulder = atan2f(y, x) - atan2f(l2*sinf(*elbow), L1_MM + l2*cosf(*elbow));
    return isfinite(*shoulder) && isfinite(*elbow);
}

static int32_t to_steps(float angle, float pulses_per_rev)
{
    return (int32_t)lroundf(angle*pulses_per_rev/(2.0f*PI));
}

static float unwrap(float angle, float previous)
{
    while (angle - previous > PI) angle -= 2.0f*PI;
    while (angle - previous < -PI) angle += 2.0f*PI;
    return angle;
}

/* Distribute X and Z pulses within the same time slots. */
static int spiral_segment(int32_t dx, int32_t dz, int32_t ticks, uint32_t low_us)
{
    int32_t nx = labs(dx), nz = labs(dz), ex = 0, ez = 0;
    if ((dx > 0) != X_DIR_INVERT) MXC_GPIO_OutSet(MXC_GPIO0, X_DIR);
    else MXC_GPIO_OutClr(MXC_GPIO0, X_DIR);
    if ((dz > 0) != Z_DIR_INVERT) MXC_GPIO_OutSet(MXC_GPIO2, Z_DIR);
    else MXC_GPIO_OutClr(MXC_GPIO2, Z_DIR);
    MXC_Delay(MXC_DELAY_USEC(DIR_SETUP_US));
    for (int32_t i = 0; i < ticks; ++i) {
        poll_uart(1);
        if (stop_requested) return 0;
        uint32_t px = 0, pz = 0;
        ex += nx; ez += nz;
        if (ex >= ticks) { ex -= ticks; px = X_STEP; }
        if (ez >= ticks) { ez -= ticks; pz = Z_STEP; }
        if (px) MXC_GPIO_OutSet(MXC_GPIO0, px);
        if (pz) MXC_GPIO_OutSet(MXC_GPIO2, pz);
        MXC_Delay(MXC_DELAY_USEC(HIGH_US));
        if (px) MXC_GPIO_OutClr(MXC_GPIO0, px);
        if (pz) MXC_GPIO_OutClr(MXC_GPIO2, pz);
        MXC_Delay(MXC_DELAY_USEC(low_us));
    }
    return 1;
}

/* The outward spiral and full closing circle use the original path and timing. */
static int walk_spiral(int execute, joint_steps_t *end_pose)
{
    float previous, elbow;
    if (!solve_ik(CENTER_X_MM, CENTER_Y_MM, L2_MM, &previous, &elbow)) return -1;
    int32_t x_steps = to_steps(previous, X_PULSES_PER_REV);
    int32_t z_steps = to_steps(elbow, Z_PULSES_PER_REV);
    const float spiral_end = SPIRAL_TURNS*2.0f*PI;

    for (int phase = 0; phase < 2; ++phase) {
        float end = phase ? 2.0f*PI : spiral_end;
        int segments = (int)ceilf(end/PATH_STEP_RAD);
        float old_theta = 0.0f;
        for (int i = 1; i <= segments; ++i) {
            float theta = fminf(i*PATH_STEP_RAD, end);
            float progress = phase ? 1.0f : theta/spiral_end;
            float radius = phase ? OUTER_RADIUS_MM :
                           OUTER_RADIUS_MM*powf(progress, SPIRAL_PITCH);
            float angle = phase ? spiral_end + theta : theta;
            float x = CENTER_X_MM + radius*cosf(angle);
            float y = CENTER_Y_MM + radius*sinf(angle);
            float shoulder;
            if (!solve_ik(x, y, L2_MM, &shoulder, &elbow)) return -1;
            shoulder = unwrap(shoulder, previous);

            int32_t next_x = to_steps(shoulder, X_PULSES_PER_REV);
            int32_t next_z = to_steps(elbow, Z_PULSES_PER_REV);
            int32_t dx = next_x - x_steps, dz = next_z - z_steps;
            int32_t nx = labs(dx), nz = labs(dz);
            int32_t ticks = nx > nz ? nx : nz;
            if (ticks > MAX_SEGMENT_PULSES) return -1;

            if (execute) {
                float ratio = EDGE_SPEED_RATIO +
                              (1.0f - EDGE_SPEED_RATIO)*
                              powf(1.0f - progress, DECEL_EXPONENT);
                float desired_us = (theta - old_theta)*1000000.0f /
                                   (BASE_SPEED_RAD_FRAME*SIM_FPS*ratio);
                if (ticks == 0) {
                    poll_uart(1);
                    if (stop_requested) return 0;
                    MXC_Delay(MXC_DELAY_USEC((uint32_t)lroundf(desired_us)));
                } else {
                    float target_low = desired_us/ticks - HIGH_US;
                    uint32_t low_us = target_low > MIN_LOW_US ?
                                      (uint32_t)lroundf(target_low) : MIN_LOW_US;
                    if (!spiral_segment(dx, dz, ticks, low_us)) return 0;
                }
            }
            x_steps = next_x;
            z_steps = next_z;
            previous = shoulder;
            old_theta = theta;
        }
    }
    if (end_pose) *end_pose = (joint_steps_t){ x_steps, z_steps };
    return 1;
}

/* Smoothstep in joint space, as in does_with_maavu.html. Each slice ends
 * at an absolute pulse target so rounding cannot accumulate across moves.
 */
static int move_between(joint_steps_t from, joint_steps_t to, uint32_t duration_ms)
{
    const uint32_t slice_us = MXC_DELAY_MSEC(TRANSITION_SLICE_MS);
    joint_steps_t current = from;
    for (uint32_t elapsed = TRANSITION_SLICE_MS; elapsed <= duration_ms;
         elapsed += TRANSITION_SLICE_MS) {
        float t = (float)elapsed / duration_ms;
        float progress = t*t*(3.0f - 2.0f*t);
        joint_steps_t next = {
            from.x + lroundf((to.x - from.x)*progress),
            from.z + lroundf((to.z - from.z)*progress)
        };
        int32_t dx = next.x - current.x, dz = next.z - current.z;
        int32_t nx = labs(dx), nz = labs(dz);
        int32_t ticks = nx > nz ? nx : nz;
        if (ticks == 0) {
            poll_uart(1);
            if (stop_requested) return 0;
            MXC_Delay(slice_us);
        } else {
            uint32_t period = (slice_us - DIR_SETUP_US) / (uint32_t)ticks;
            uint32_t low_us = period > HIGH_US + MIN_LOW_US ? period - HIGH_US : MIN_LOW_US;
            if (!spiral_segment(dx, dz, ticks, low_us)) return 0;
        }
        current = next;
    }
    return 1;
}

static int wait_or_stop(uint32_t duration_ms)
{
    poll_uart(1);
    for (uint32_t elapsed = 0; elapsed < duration_ms && !stop_requested;
         elapsed += WAIT_SLICE_MS) {
        MXC_Delay(MXC_DELAY_MSEC(WAIT_SLICE_MS));
        poll_uart(1);
    }
    return !stop_requested;
}

static int dispense_batter(void)
{
    send_text("NOZZLE CENTERED; DISPENSING FOR 5 S\r\n");
    poll_uart(1);
    if (stop_requested) return 0;
    if (MXC_DelayAsync(MXC_DELAY_MSEC(DISPENSE_MS), NULL) != E_NO_ERROR) return -1;

    relay_set(1);
    while (!stop_requested && MXC_DelayCheck() == E_BUSY) poll_uart(1);
    relay_set(0);
    if (stop_requested) MXC_DelayAbort();
    return !stop_requested;
}

static int run_motion(int with_batter, joint_steps_t center, joint_steps_t nozzle)
{
    if (with_batter) {
        send_text("MOVING NOZZLE TO CENTER\r\n");
        if (!move_between(center, nozzle, TRANSFER_MS)) return 0;
        int result = dispense_batter();
        if (result != 1) return result;
        send_text("MOVING SPREADER TO CENTER\r\n");
        if (!move_between(nozzle, center, TRANSFER_MS)) return 0;
        send_text("MOVING Y CW\r\n");
        if (!move_axes(Y_AXIS_MASK, 1, SPREADER_Y_PULSES, Y_CRUISE_LOW_US)) return 0;
        if (!wait_or_stop(PRE_SPREAD_WAIT_MS)) return 0;
    }

    send_text("SPIRAL SPREADING\r\n");
    joint_steps_t end_pose;
    int result = walk_spiral(1, &end_pose);
    if (result != 1) return result;
    if (with_batter) {
        send_text("MOVING Y CCW\r\n");
        if (!move_axes(Y_AXIS_MASK, 0, SPREADER_Y_PULSES, Y_CRUISE_LOW_US)) return 0;
    }
    send_text("RETURNING TO START\r\n");
    return move_between(end_pose, center, RETURN_MS);
}

static void run_cycle(int with_batter)
{
    if (!at_center) {
        send_text("ERR POSITION SPREADER AT CENTER AND SEND CENTER\r\n");
        return;
    }

    float shoulder, elbow;
    joint_steps_t nozzle = { 0, 0 };
    if (!solve_ik(CENTER_X_MM, CENTER_Y_MM, L2_MM, &shoulder, &elbow) ||
        walk_spiral(0, NULL) != 1) {
        send_text("ERR SPIRAL PATH; NO MOTION\r\n");
        return;
    }
    joint_steps_t center = { to_steps(shoulder, X_PULSES_PER_REV),
                             to_steps(elbow, Z_PULSES_PER_REV) };
    if (with_batter) {
        float nozzle_l2 = hypotf(L2_MM, NOZZLE_LATERAL_MM);
        float nozzle_angle = atan2f(NOZZLE_LATERAL_MM, L2_MM);
        if (!solve_ik(CENTER_X_MM, CENTER_Y_MM, nozzle_l2, &shoulder, &elbow)) {
            send_text("ERR NOZZLE POSE; NO MOTION\r\n");
            return;
        }
        /* IK gives the angle to the nozzle. Recover the physical elbow angle. */
        elbow -= nozzle_angle;
        nozzle = (joint_steps_t){ to_steps(shoulder, X_PULSES_PER_REV),
                                  to_steps(elbow, Z_PULSES_PER_REV) };
    }

    stop_requested = 0;
    send_text("ASSUME SPREADER AT (161.22,161.22) MM; START IN 3 S\r\n");
    if (!wait_or_stop(START_WAIT_MS)) {
        send_text("STOPPED\r\n");
        return;
    }
    at_center = 0;
    int result = run_motion(with_batter, center, nozzle);
    if (result == 1) {
        at_center = 1;
        send_text(with_batter ? "DOSA DONE; AT START\r\n" : "SPIRAL DONE; AT START\r\n");
    }
    else if (result == 0) send_text("STOPPED\r\n");
    else send_text("ERR CYCLE STOPPED\r\n");
}

static void process_command(char *cmd, int moving)
{
    char name[8], direction[8], extra;
    unsigned long pulses, low_us;
    for (char *p = cmd; *p; p++) *p = (char)toupper((unsigned char)*p);
    while (*cmd == ' ' || *cmd == '\t') cmd++;
    size_t n = strlen(cmd);
    while (n && (cmd[n - 1] == ' ' || cmd[n - 1] == '\t')) cmd[--n] = '\0';

    if (!strcmp(cmd, "STOP")) {
        if (moving) stop_requested = 1;
        else send_text("IDLE\r\n");
        return;
    }
    if (moving) {
        send_text("ERR BUSY\r\n");
        return;
    }
    if (!strcmp(cmd, "PING")) { send_text("PONG\r\n"); return; }
    if (!strcmp(cmd, "STATUS")) { send_text("READY\r\n"); return; }
    if (!strcmp(cmd, "DOSA")) { run_cycle(1); return; }
    if (!strcmp(cmd, "SPIRAL")) { run_cycle(0); return; }
    if (!strcmp(cmd, "CENTER")) {
        at_center = 1;
        send_text("CENTER SET\r\n");
        return;
    }

    /* The trailing %c rejects accidental extra arguments. */
    if (sscanf(cmd, "MOVE %7s %7s %lu %lu %c",
               name, direction, &pulses, &low_us, &extra) == 4) {
        int mask = axis_mask(name);
        if (!mask || (strcmp(direction, "CW") && strcmp(direction, "CCW")) ||
            pulses < MIN_PULSES || pulses > MAX_PULSES ||
            low_us < MIN_LOW_US || low_us > MAX_LOW_US) {
            send_text("ERR RANGE OR AXIS\r\n");
            return;
        }
        stop_requested = 0;
        send_text("START\r\n");
        int done = move_axes(mask, !strcmp(direction, "CW"), (uint32_t)pulses,
                             (uint32_t)low_us);
        send_text(done ? "DONE\r\n" : "STOPPED\r\n");
        return;
    }
    send_text("ERR COMMAND\r\n");
}

static void poll_uart(int moving)
{
    /* Bound work per poll so serial traffic cannot hold up motion. */
    unsigned available = MXC_UART_GetRXFIFOAvailable(MXC_UART2);
    for (; available > 0 && (!moving || !stop_requested); --available) {
        int c = MXC_UART_ReadCharacterRaw(MXC_UART2);
        if (c < 0) break;
        if (c == '\r' || c == '\n') {
            if (rx_overflow) {
                rx_overflow = 0;
                rxlen = 0;
                send_text("ERR TOO LONG\r\n");
            } else if (rxlen) {
                rxbuf[rxlen] = '\0';
                rxlen = 0;
                process_command(rxbuf, moving);
            }
        } else if (c == 3) {
            rxlen = 0;
            rx_overflow = 0;
            if (moving) stop_requested = 1;
        } else if (c == 8 || c == 127) {
            if (rxlen) rxlen--;
        } else if (!rx_overflow) {
            if (rxlen < sizeof(rxbuf) - 1) {
                rxbuf[rxlen++] = (char)toupper((unsigned char)c);
                rxbuf[rxlen] = '\0';
                /* VS Code Serial Monitor may send with Line ending: None.
                 * Recognize complete single-word commands immediately.
                 * MOVE still requires Enter because it has arguments.
                 */
                if (!strcmp(rxbuf, "PING") || !strcmp(rxbuf, "STATUS") ||
                    !strcmp(rxbuf, "SPIRAL") || !strcmp(rxbuf, "STOP") ||
                    !strcmp(rxbuf, "DOSA") || !strcmp(rxbuf, "CENTER")) {
                    rxlen = 0;
                    process_command(rxbuf, moving);
                }
            }
            else { rx_overflow = 1; rxlen = 0; }
        }
    }
}

int main(void)
{
    int relay_ready = relay_init();
    if (motor_init() != 0) while (1) {}
    if (MXC_UART_Init(MXC_UART2, UART_BAUD, MXC_UART_APB_CLK) < 0)
        while (1) {}
    MXC_UART_ClearRXFIFO(MXC_UART2);
    if (!relay_ready) {
        send_text("ERR RELAY GPIO INIT\r\n");
        while (1) {}
    }
    send_text("MAX32690 RELAY READY; SEND DOSA OR SPIRAL\r\n");
    while (1) poll_uart(0);
}
