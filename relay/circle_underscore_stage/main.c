#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>

#include "mxc_device.h"
#include "gpio.h"
#include "mxc_delay.h"

/* Motor 1, base X: STEP P0.8, DIR P0.9, GPIO Port 0 / JH1.
 * Motor 3, elbow Z: STEP P2.26, DIR P2.27, GPIO Port 2 / JH5.
 * Motor 2, vertical Y: STEP P2.28, DIR P2.29, GPIO Port 2 / JH5.
 * JH labels come from the existing wiring notes; verify contacts on the board.
 */
#define X_STEP MXC_GPIO_PIN_8
#define X_DIR  MXC_GPIO_PIN_9
#define Z_STEP MXC_GPIO_PIN_26
#define Z_DIR  MXC_GPIO_PIN_27

/* Match these geometry values in scara_robot_top_view.html. */
#define L1_MM 228.0
#define L2_MM 144.0
#define CIRCLE_CENTER_X_MM 215.0
#define CIRCLE_CENTER_Y_MM (-20.0)
#define CIRCLE_RADIUS_MM 130.0 /* selected circle in the screenshot */
#define CIRCLE_SEGMENTS 360
#define PI 3.14159265358979323846

/* Trial output-joint calibrations from earlier tests. Measure these on the arm. */
#define X_PULSES_PER_OUTPUT_REV 8000.0
#define Z_PULSES_PER_OUTPUT_REV 12000.0
#define X_DIR_INVERT 0
#define Z_DIR_INVERT 0
#define HALF_PULSE_US 1500 /* slower coordinated stepping for this trial */
#define MAX_SEGMENT_PULSES 200

static int32_t x_steps;
static int32_t z_steps;
static double last_shoulder;

static int motors_init(void)
{
    const uint32_t xmask = X_STEP | X_DIR;
    const uint32_t zmask = Z_STEP | Z_DIR;
    mxc_gpio_cfg_t x = {
        .port = MXC_GPIO0, .mask = xmask, .func = MXC_GPIO_FUNC_IN,
        .pad = MXC_GPIO_PAD_NONE, .vssel = MXC_GPIO_VSSEL_VDDIOH,
        .drvstr = MXC_GPIO_DRVSTR_0
    };
    mxc_gpio_cfg_t z = {
        .port = MXC_GPIO2, .mask = zmask, .func = MXC_GPIO_FUNC_IN,
        .pad = MXC_GPIO_PAD_NONE, .vssel = MXC_GPIO_VSSEL_VDDIOH,
        .drvstr = MXC_GPIO_DRVSTR_0
    };
    int rc_x = MXC_GPIO_Config(&x);
    int rc_z = MXC_GPIO_Config(&z);
    MXC_GPIO0->outen_clr = xmask;
    MXC_GPIO2->outen_clr = zmask;
    MXC_GPIO0->vssel |= xmask;
    MXC_GPIO2->vssel |= zmask;
    if (rc_x || rc_z || (MXC_GPIO0->vssel & xmask) != xmask ||
        (MXC_GPIO2->vssel & zmask) != zmask) return -1;
    MXC_GPIO_OutClr(MXC_GPIO0, xmask);
    MXC_GPIO_OutClr(MXC_GPIO2, zmask);
    MXC_GPIO0->outen_set = xmask;
    MXC_GPIO2->outen_set = zmask;
    return 0;
}

static bool solve_circle_point(double px, double py, double *shoulder,
                               double *elbow)
{
    double c = (px * px + py * py - L1_MM * L1_MM - L2_MM * L2_MM) /
               (2.0 * L1_MM * L2_MM);
    if (c < -1.0 || c > 1.0) return false;
    *elbow = atan2(sqrt(1.0 - c * c), c); /* elbow-up branch */
    *shoulder = atan2(py, px) -
                atan2(L2_MM * sin(*elbow), L1_MM + L2_MM * cos(*elbow));
    return isfinite(*shoulder) && isfinite(*elbow);
}

static bool move_both(double shoulder, double elbow)
{
    /* Avoid a 360-degree reversal when atan2 crosses its wrap boundary. */
    while (shoulder - last_shoulder > PI) shoulder -= 2.0 * PI;
    while (shoulder - last_shoulder < -PI) shoulder += 2.0 * PI;

    int32_t goal_x = (int32_t)lround(shoulder * X_PULSES_PER_OUTPUT_REV /
                                    (2.0 * PI));
    int32_t goal_z = (int32_t)lround(elbow * Z_PULSES_PER_OUTPUT_REV /
                                    (2.0 * PI));
    int32_t dx = goal_x - x_steps;
    int32_t dz = goal_z - z_steps;
    int32_t nx = dx < 0 ? -dx : dx;
    int32_t nz = dz < 0 ? -dz : dz;
    int32_t ticks = nx > nz ? nx : nz;
    int32_t ex = 0, ez = 0;
    if (ticks > MAX_SEGMENT_PULSES) return false;

    if ((dx > 0) != X_DIR_INVERT) MXC_GPIO_OutSet(MXC_GPIO0, X_DIR);
    else MXC_GPIO_OutClr(MXC_GPIO0, X_DIR);
    if ((dz > 0) != Z_DIR_INVERT) MXC_GPIO_OutSet(MXC_GPIO2, Z_DIR);
    else MXC_GPIO_OutClr(MXC_GPIO2, Z_DIR);
    MXC_Delay(MXC_DELAY_USEC(20));

    for (int32_t i = 0; i < ticks; ++i) {
        uint32_t px = 0, pz = 0;
        ex += nx;
        ez += nz;
        if (ex >= ticks) { ex -= ticks; px = X_STEP; }
        if (ez >= ticks) { ez -= ticks; pz = Z_STEP; }
        if (px) MXC_GPIO_OutSet(MXC_GPIO0, px);
        if (pz) MXC_GPIO_OutSet(MXC_GPIO2, pz);
        MXC_Delay(MXC_DELAY_USEC(HALF_PULSE_US));
        if (px) MXC_GPIO_OutClr(MXC_GPIO0, px);
        if (pz) MXC_GPIO_OutClr(MXC_GPIO2, pz);
        MXC_Delay(MXC_DELAY_USEC(HALF_PULSE_US));
    }
    x_steps = goal_x;
    z_steps = goal_z;
    last_shoulder = shoulder;
    return true;
}

int main(void)
{
    double shoulder, elbow;
    /* Check the whole trial path before enabling any STEP output. */
    for (int i = 0; i <= CIRCLE_SEGMENTS; ++i) {
        double angle = -2.0 * PI * i / CIRCLE_SEGMENTS;
        if (!solve_circle_point(CIRCLE_CENTER_X_MM + CIRCLE_RADIUS_MM * cos(angle),
                                CIRCLE_CENTER_Y_MM + CIRCLE_RADIUS_MM * sin(angle),
                                &shoulder, &elbow)) {
            printf("Circle outside ideal arm reach.\r\n");
            while (1) {}
        }
    }
    if (!solve_circle_point(CIRCLE_CENTER_X_MM + CIRCLE_RADIUS_MM,
                            CIRCLE_CENTER_Y_MM, &shoulder, &elbow) ||
        motors_init() != 0) {
        printf("Circle initialization failed.\r\n");
        while (1) {}
    }

    /* The tip must already be at (345, -20) mm in this elbow-up pose.
     * No encoder or homing switch exists to find that pose automatically.
     */
    last_shoulder = shoulder;
    x_steps = (int32_t)lround(shoulder * X_PULSES_PER_OUTPUT_REV / (2.0 * PI));
    z_steps = (int32_t)lround(elbow * Z_PULSES_PER_OUTPUT_REV / (2.0 * PI));
    printf("X and Z circle starts in 3 seconds; Y stays still.\r\n");
    MXC_Delay(MXC_DELAY_MSEC(3000));

    for (int i = 1; i <= CIRCLE_SEGMENTS; ++i) {
        double angle = -2.0 * PI * i / CIRCLE_SEGMENTS;
        if (!solve_circle_point(CIRCLE_CENTER_X_MM + CIRCLE_RADIUS_MM * cos(angle),
                                CIRCLE_CENTER_Y_MM + CIRCLE_RADIUS_MM * sin(angle),
                                &shoulder, &elbow) || !move_both(shoulder, elbow)) {
            printf("Circle stopped at segment %d.\r\n", i);
            while (1) {}
        }
    }
    printf("One 130 mm radius circle complete.\r\n");
    while (1) {}
}
