#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>

#include "mxc_device.h"
#include "gpio.h"
#include "mxc_delay.h"

/* Motor 1, base X: STEP P0.8, DIR P0.9, GPIO Port 0 / JH1.
 * Motor 3, elbow Z: STEP P2.26, DIR P2.27, GPIO Port 2 / JH5.
 * Motor 2, vertical Y: P2.28/P2.29, GPIO Port 2 / JH5, is not used.
 * JH names follow the existing wiring notes; verify header contacts on the
 * MAX32690 EV kit schematic before connecting hardware.
 */
#define X_STEP MXC_GPIO_PIN_8
#define X_DIR  MXC_GPIO_PIN_9
#define Z_STEP MXC_GPIO_PIN_26
#define Z_DIR  MXC_GPIO_PIN_27

#define PI 3.1415927f
#define L1_MM 228.0f
#define L2_MM 144.0f
#define CENTER_X_MM 161.22f
#define CENTER_Y_MM 161.22f
#define OUTER_RADIUS_MM 144.0f
#define SPIRAL_TURNS 5.0f
#define SPIRAL_PITCH_FACTOR 1.5f
#define SPIRAL_BASE_STEP_MM 3.5f
#define SPIRAL_SLOWDOWN 0.65f

/* Trial output-shaft calibration from the working circle program. Measure
 * physical joint travel and correct these before relying on the path size.
 */
#define X_PULSES_PER_OUTPUT_REV 15000.0f
#define Z_PULSES_PER_OUTPUT_REV 15000.0f
#define X_DIR_INVERT 0
#define Z_DIR_INVERT 0
#define BASE_HALF_PULSE_US 200U
#define DIR_SETUP_US 20U
#define MAX_WAYPOINT_PULSES 200
#define MAX_WAYPOINTS 4096

static int32_t x_steps;
static int32_t z_steps;
static float previous_shoulder;

/* Positive-elbow branch, matching inverse_kinematics_visualization.html. */
static bool inverse_kinematics(float x, float y, float *shoulder, float *elbow)
{
    float c = (x * x + y * y - L1_MM * L1_MM - L2_MM * L2_MM) /
              (2.0f * L1_MM * L2_MM);
    if (!isfinite(c) || c < -1.0f || c > 1.0f) return false;
    *elbow = acosf(c);
    *shoulder = atan2f(y, x) - atan2f(L2_MM * sinf(*elbow),
                                      L1_MM + L2_MM * cosf(*elbow));
    return isfinite(*shoulder) && isfinite(*elbow);
}

static float unwrap_shoulder(float shoulder, float previous)
{
    while (shoulder - previous > PI) shoulder -= 2.0f * PI;
    while (shoulder - previous < -PI) shoulder += 2.0f * PI;
    return shoulder;
}

static int32_t angle_to_steps(float radians, float pulses_per_rev)
{
    return (int32_t)lroundf(radians * pulses_per_rev / (2.0f * PI));
}

/* Same point sequence and radial slowdown as the HTML visualization. */
static bool next_spiral_point(float *angle, float *progress, float *x, float *y)
{
    const float maximum = SPIRAL_TURNS * 2.0f * PI;
    if (*angle >= maximum) return false;

    *progress = *angle / maximum;
    float radius = OUTER_RADIUS_MM * powf(*progress, SPIRAL_PITCH_FACTOR);
    float speed = 1.0f - *progress * SPIRAL_SLOWDOWN;
    float step_angle = (SPIRAL_BASE_STEP_MM / fmaxf(radius, 5.0f)) * speed;
    *angle += step_angle;
    if (*angle >= maximum) {
        *angle = maximum;
        *progress = 1.0f;
        radius = OUTER_RADIUS_MM;
    }
    *x = CENTER_X_MM + radius * cosf(*angle);
    *y = CENTER_Y_MM + radius * sinf(*angle);
    return true;
}

/* Check the entire trajectory before enabling either STEP output. */
static bool preflight(void)
{
    float shoulder, elbow;
    if (!inverse_kinematics(CENTER_X_MM, CENTER_Y_MM, &shoulder, &elbow)) return false;
    int32_t prev_x = angle_to_steps(shoulder, X_PULSES_PER_OUTPUT_REV);
    int32_t prev_z = angle_to_steps(elbow, Z_PULSES_PER_OUTPUT_REV);
    float angle = 0.0f, progress, x, y;
    int waypoints = 0;
    float previous = shoulder;

    while (next_spiral_point(&angle, &progress, &x, &y)) {
        if (++waypoints > MAX_WAYPOINTS ||
            !inverse_kinematics(x, y, &shoulder, &elbow)) return false;
        shoulder = unwrap_shoulder(shoulder, previous);
        int32_t goal_x = angle_to_steps(shoulder, X_PULSES_PER_OUTPUT_REV);
        int32_t goal_z = angle_to_steps(elbow, Z_PULSES_PER_OUTPUT_REV);
        if (labs(goal_x - prev_x) > MAX_WAYPOINT_PULSES ||
            labs(goal_z - prev_z) > MAX_WAYPOINT_PULSES) return false;
        prev_x = goal_x;
        prev_z = goal_z;
        previous = shoulder;
    }
    printf("Spiral ready: %d points, 5 turns, 144 mm outer radius.\r\n", waypoints);
    return angle >= SPIRAL_TURNS * 2.0f * PI;
}

static bool init_motor_pins(void)
{
    const uint32_t xmask = X_STEP | X_DIR;
    const uint32_t zmask = Z_STEP | Z_DIR;
    mxc_gpio_cfg_t x = { .port = MXC_GPIO0, .mask = xmask,
        .func = MXC_GPIO_FUNC_IN, .pad = MXC_GPIO_PAD_NONE,
        .vssel = MXC_GPIO_VSSEL_VDDIOH, .drvstr = MXC_GPIO_DRVSTR_0 };
    mxc_gpio_cfg_t z = { .port = MXC_GPIO2, .mask = zmask,
        .func = MXC_GPIO_FUNC_IN, .pad = MXC_GPIO_PAD_NONE,
        .vssel = MXC_GPIO_VSSEL_VDDIOH, .drvstr = MXC_GPIO_DRVSTR_0 };
    int a = MXC_GPIO_Config(&x);
    int b = MXC_GPIO_Config(&z);
    MXC_GPIO0->outen_clr = xmask;
    MXC_GPIO2->outen_clr = zmask;
    MXC_GPIO0->vssel |= xmask;
    MXC_GPIO2->vssel |= zmask;
    if (a || b || (MXC_GPIO0->vssel & xmask) != xmask ||
        (MXC_GPIO2->vssel & zmask) != zmask) return false;
    MXC_GPIO_OutClr(MXC_GPIO0, xmask);
    MXC_GPIO_OutClr(MXC_GPIO2, zmask);
    MXC_GPIO0->outen_set = xmask;
    MXC_GPIO2->outen_set = zmask;
    return true;
}

/* DDA distributes both joints' steps across each shared time interval. */
static bool move_to(float shoulder, float elbow, float progress)
{
    shoulder = unwrap_shoulder(shoulder, previous_shoulder);
    int32_t goal_x = angle_to_steps(shoulder, X_PULSES_PER_OUTPUT_REV);
    int32_t goal_z = angle_to_steps(elbow, Z_PULSES_PER_OUTPUT_REV);
    int32_t dx = goal_x - x_steps, dz = goal_z - z_steps;
    int32_t nx = labs(dx), nz = labs(dz);
    int32_t ticks = nx > nz ? nx : nz;
    int32_t ex = 0, ez = 0;
    if (ticks > MAX_WAYPOINT_PULSES) return false;
    if (ticks == 0) { previous_shoulder = shoulder; return true; }

    if ((dx > 0) != X_DIR_INVERT) MXC_GPIO_OutSet(MXC_GPIO0, X_DIR);
    else MXC_GPIO_OutClr(MXC_GPIO0, X_DIR);
    if ((dz > 0) != Z_DIR_INVERT) MXC_GPIO_OutSet(MXC_GPIO2, Z_DIR);
    else MXC_GPIO_OutClr(MXC_GPIO2, Z_DIR);
    MXC_Delay(MXC_DELAY_USEC(DIR_SETUP_US));

    /* Ease toward the outside as in the HTML. The slowest point is 35% of
     * the starting pulse rate; each pulse retains a full high and low time.
     */
    float speed = 1.0f - progress * SPIRAL_SLOWDOWN;
    uint32_t half_pulse_us = (uint32_t)lroundf(BASE_HALF_PULSE_US / speed);
    for (int32_t i = 0; i < ticks; ++i) {
        uint32_t px = 0, pz = 0;
        ex += nx;
        ez += nz;
        if (ex >= ticks) { ex -= ticks; px = X_STEP; }
        if (ez >= ticks) { ez -= ticks; pz = Z_STEP; }
        if (px) MXC_GPIO_OutSet(MXC_GPIO0, px);
        if (pz) MXC_GPIO_OutSet(MXC_GPIO2, pz);
        MXC_Delay(MXC_DELAY_USEC(half_pulse_us));
        if (px) MXC_GPIO_OutClr(MXC_GPIO0, px);
        if (pz) MXC_GPIO_OutClr(MXC_GPIO2, pz);
        MXC_Delay(MXC_DELAY_USEC(half_pulse_us));
    }
    x_steps = goal_x;
    z_steps = goal_z;
    previous_shoulder = shoulder;
    return true;
}

int main(void)
{
    if (!preflight()) {
        printf("Spiral preflight failed; no motors moved.\r\n");
        while (1) {}
    }
    if (!init_motor_pins()) {
        printf("Motor GPIO setup failed.\r\n");
        while (1) {}
    }

    /* No homing sensor: manually place the tool at the spiral center before
     * reset, using the positive-elbow pose. Do not reset partway through a run.
     */
    float shoulder, elbow;
    if (!inverse_kinematics(CENTER_X_MM, CENTER_Y_MM, &shoulder, &elbow)) {
        while (1) {}
    }
    previous_shoulder = shoulder;
    x_steps = angle_to_steps(shoulder, X_PULSES_PER_OUTPUT_REV);
    z_steps = angle_to_steps(elbow, Z_PULSES_PER_OUTPUT_REV);
    printf("Start at center (161.22, 161.22) mm, positive elbow; moving in 3 s.\r\n");
    MXC_Delay(MXC_DELAY_MSEC(3000));

    float angle = 0.0f, progress, x, y;
    while (next_spiral_point(&angle, &progress, &x, &y)) {
        if (!inverse_kinematics(x, y, &shoulder, &elbow) ||
            !move_to(shoulder, elbow, progress)) {
            printf("Spiral stopped on invalid waypoint.\r\n");
            while (1) {}
        }
    }
    printf("Five-turn outward spiral complete.\r\n");
    while (1) {}
}
