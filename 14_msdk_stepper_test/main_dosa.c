/* MAX32690 EvKit_V1: three TMC2209 step/dir axes over UART2.
 * Commands: MOVE X|Y|Z|ALL CW|CCW <pulses> <low_us>, SPIRAL,
 * STOP, PING, STATUS. Short commands also work without a line ending.
 * One MOVE at a time; STOP is checked between pulses.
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

#define UART_BAUD       115200
#define MIN_PULSES      1UL
#define MAX_PULSES      100000UL
#define MIN_LOW_US      100UL
#define MAX_LOW_US      10000UL
#define HIGH_US         10UL
#define RAMP_STEPS      200UL
#define START_LOW_US    1500UL

/* Values from the v33 HTML screenshot and measured output-shaft rotations. */
#define PI                    3.1415927f
#define L1_MM                 228.0f
#define L2_MM                 144.0f
#define CENTER_X_MM           161.22f
#define CENTER_Y_MM           161.22f

#define OUTER_RADIUS_MM       90.0f
#define SPIRAL_TURNS          5.0f
#define SPIRAL_PITCH          2.5f
#define BASE_SPEED_RAD_FRAME  0.30f

#define DECEL_EXPONENT        1.6f
#define EDGE_SPEED_RATIO      0.15f
#define SIM_FPS               60.0f
#define PATH_STEP_RAD         0.02f
#define X_PULSES_PER_REV      27480.0f
#define Z_PULSES_PER_REV      31000.0f
#define X_DIR_INVERT          0
#define Z_DIR_INVERT          0
#define MAX_SEGMENT_PULSES    200L

typedef struct {
    mxc_gpio_regs_t *port;
    uint32_t step;
    uint32_t dir;
} axis_t;

static const axis_t axes[3] = {
    { MXC_GPIO0, X_STEP, X_DIR },
    { MXC_GPIO2, Y_STEP, Y_DIR },
    { MXC_GPIO2, Z_STEP, Z_DIR }
};

static char rxbuf[96];
static unsigned rxlen;
static int rx_overflow;
static volatile int stop_requested;

static void send_text(const char *s)
{
    while (*s) {
        MXC_UART_WriteCharacter(MXC_UART2, (uint8_t)*s++);
    }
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
    if (!strcmp(name, "Y")) return 2;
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

static void move_axes(int mask, int cw, uint32_t pulses, uint32_t cruise)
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

    stop_requested = 0;
    MXC_GPIO_OutClr(MXC_GPIO0, step0);
    MXC_GPIO_OutClr(MXC_GPIO2, step2);
    if (cw) {
        MXC_GPIO_OutSet(MXC_GPIO0, dir0);
        MXC_GPIO_OutSet(MXC_GPIO2, dir2);
    } else {
        MXC_GPIO_OutClr(MXC_GPIO0, dir0);
        MXC_GPIO_OutClr(MXC_GPIO2, dir2);
    }
    MXC_Delay(MXC_DELAY_USEC(20));
    send_text("START\r\n");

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
    send_text(stop_requested ? "STOPPED\r\n" : "DONE\r\n");
}

/* Positive-elbow inverse kinematics, as shown in the v33 HTML. */
static int spiral_ik(float x, float y, float *shoulder, float *elbow)
{
    float c = (x*x + y*y - L1_MM*L1_MM - L2_MM*L2_MM) /
              (2.0f*L1_MM*L2_MM);
    if (!isfinite(c) || c < -1.0f || c > 1.0f) return 0;
    *elbow = acosf(c);
    *shoulder = atan2f(y, x) - atan2f(L2_MM*sinf(*elbow),
                                      L1_MM + L2_MM*cosf(*elbow));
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
    MXC_Delay(MXC_DELAY_USEC(20));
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

/* The same path walker is used for preflight and motion. The first phase is
 * the seven-turn outward spiral; the second closes with a full outer circle.
 */
static int walk_spiral(int execute)
{
    float previous, elbow;
    if (!spiral_ik(CENTER_X_MM, CENTER_Y_MM, &previous, &elbow)) return -1;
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
            if (!spiral_ik(x, y, &shoulder, &elbow)) return -1;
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
    return 1;
}

static void run_spiral(void)
{
    stop_requested = 0;
    if (walk_spiral(0) != 1) {
        send_text("ERR SPIRAL PATH; NO MOTION\r\n");
        return;
    }
    /* Without an encoder or homing sensor, this pose must be set manually. */
    send_text("SPIRAL: ASSUME TIP AT (161.22,161.22) MM; START IN 3 S\r\n");
    for (int i = 0; i < 30; ++i) {
        poll_uart(1);
        if (stop_requested) { send_text("STOPPED\r\n"); return; }
        MXC_Delay(MXC_DELAY_MSEC(100));
    }
    int result = walk_spiral(1);
    if (result == 1) send_text("SPIRAL DONE; REPOSITION AT CENTER BEFORE RESTART\r\n");
    else if (result == 0) send_text("STOPPED\r\n");
    else send_text("ERR SPIRAL STOPPED\r\n");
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
    if (!strcmp(cmd, "SPIRAL")) { run_spiral(); return; }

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
        move_axes(mask, !strcmp(direction, "CW"), (uint32_t)pulses,
                  (uint32_t)low_us);
        return;
    }
    send_text("ERR COMMAND\r\n");
}

static void poll_uart(int moving)
{
    while (MXC_UART_GetRXFIFOAvailable(MXC_UART2)) {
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
                    !strcmp(rxbuf, "SPIRAL") || !strcmp(rxbuf, "STOP")) {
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
    if (motor_init() != 0) while (1) {}
    if (MXC_UART_Init(MXC_UART2, UART_BAUD, MXC_UART_APB_CLK) < 0)
        while (1) {}
    MXC_UART_ClearRXFIFO(MXC_UART2);
    send_text("MAX32690 READY; SEND PING OR SPIRAL\r\n");
    while (1) poll_uart(0);
}
