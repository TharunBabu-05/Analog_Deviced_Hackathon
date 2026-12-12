#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include "mxc_device.h"
#include "gpio.h"
#include "mxc_delay.h"

/*
 * Three-axis SCARA dosa prototype. The six STEP/DIR signals below are copied
 * from the verified motor test. JH labels come from the existing wiring notes;
 * confirm actual header contacts against the EV kit schematic before wiring.
 * Motor 1 STEP P0.8, DIR P0.9: GPIO Port 0 / JH1.
 * Motor 2 STEP P2.28, DIR P2.29: GPIO Port 2 / JH5.
 * Motor 3 STEP P2.26, DIR P2.27: GPIO Port 2 / JH5.
 * Physical labels: motor 1 = bottom/base X rotation, motor 2 = vertical Y,
 * motor 3 = elbow Z rotation. Motor-number mapping confirmed by the user.
 * XY in the path planner are horizontal coordinates, not motor names.
 */
#define M1_STEP MXC_GPIO_PIN_8
#define M1_DIR  MXC_GPIO_PIN_9
#define M2_STEP MXC_GPIO_PIN_28
#define M2_DIR  MXC_GPIO_PIN_29
#define M3_STEP MXC_GPIO_PIN_26
#define M3_DIR  MXC_GPIO_PIN_27
#define P0_PINS (M1_STEP | M1_DIR)
#define P2_PINS (M2_STEP | M2_DIR | M3_STEP | M3_DIR)

/* ---- REQUIRED CALIBRATION. Defaults deliberately prevent motion. ---- */
#define CALIBRATION_COMPLETE 0
#define AXES_HOMED_AND_AT_ZERO 0
#define RUN_ONE_CYCLE 0
#define RUN_XZ_CIRCLE 1           /* base X + elbow Z, vertical Y stationary */
#define RUN_VIDEO_CIRCLE 0          /* selects XY circle instead of dosa sequence */
#define RUN_REFERENCE_TEST 0        /* original repeating three-motor sequence */
#define RUN_ELBOW_80_TEST 0         /* previous elbow-only test */
#define RUN_FULL_THREE_AXIS_TEST 0  /* previous one-shot test */
#define RUN_LOOP_Z_Y_TEST 0         /* X holds, Z rotates, then Y up/down forever */
#define PUMP_INSTALLED 0

#define L1_MM 228.0
#define L2_MM 144.0
#define MOTOR_MICROSTEPS 8.0         /* 1600 pulses/motor revolution; verify driver */
#define SHOULDER_GEAR_RATIO 0.0     /* motor revs per output rev */
#define ELBOW_GEAR_RATIO 0.0
#define LIFT_LEAD_MM_PER_REV 0.0    /* motor 2 vertical Y screw lead */
#define LIFT_GEAR_RATIO 0.0
#define SHOULDER_DIR_SIGN 1        /* set to +1 or -1 after testing */
#define ELBOW_DIR_SIGN 1
#define LIFT_DIR_SIGN 1
#define ELBOW_BRANCH 1             /* +1 elbow up, -1 elbow down */

/* Small circle estimated from the green screenshot, relative to the base.
 * Both L1 base and L2 elbow move on this reachable horizontal path.
 */
#define XZ_CENTER_X_MM 215.0
#define XZ_CENTER_Y_MM (-20.0)
#define XZ_RADIUS_MM 130.0
#define XZ_SEGMENTS 360
#define X_PULSES_PER_OUTPUT_REV 15000.0  /* trial: measure actual joint travel */
#define Z_PULSES_PER_OUTPUT_REV 15000.0 /* trial: measure actual joint travel */
#define XZ_HALF_PULSE_US 200 /* slower coordinated stepping for this trial */
#define X_DIR_INVERT 0
#define Z_DIR_INVERT 0
#define PI 3.14159265358979323846

/* Tool centers are in the rotating second-link frame, relative to flange. */
#define NOZZLE_DX_MM 0.0           /* measure, do not assume zero */
#define NOZZLE_DY_MM 0.0
#define CUP_DX_MM 0.0
#define CUP_DY_MM 0.0
#define TAWA_X_MM 0.0              /* tawa center in shoulder frame */
#define TAWA_Y_MM 0.0
#define SAFE_LIFT_MM 0.0           /* relative to manually homed vertical datum */
#define POUR_LIFT_MM 0.0
#define CONTACT_LIFT_MM 0.0        /* calibrate with compliant cup, no hard press */
#define SPIRAL_START_MM 5.0
#define SPIRAL_END_MM 50.0
#define SPIRAL_PITCH_MM 10.0
#define PATH_STEP_MM 1.0
#define PUMP_TIME_MS 0             /* establish actual dose by measurement */

/* Video-style planar circle. Fill measured coordinates before enabling. */
#define CIRCLE_X_MM 0.0            /* center relative to shoulder axis */
#define CIRCLE_Y_MM 0.0
#define CIRCLE_RADIUS_MM 0.0       /* deliberately unset */
#define CIRCLE_LIFT_MM 0.0         /* vertical Y height for the circular path */
#define CIRCLE_REVOLUTIONS 1

#define MIN_HALF_PULSE_US 500
#define ELBOW_HALF_PULSE_US 229     /* 321/229 = 1.402x previous Z speed */
#define REFERENCE_PULSES_PER_REV 1600
#define ELBOW_80_PULSES (4 * REFERENCE_PULSES_PER_REV) /* 6400: observed 20% -> 80% */
#define ELBOW_360_PULSES (5 * REFERENCE_PULSES_PER_REV) /* 8000: observed 80% at 6400 */
#define BASE_TEST_PULSES REFERENCE_PULSES_PER_REV
#define LIFT_TEST_PULSES REFERENCE_PULSES_PER_REV
/* Trial counts: verify one physical 360-degree turn before relying on them. */
#define ELBOW_FULL_TURN_PULSES 12000 /* Z: 20% longer than the 10000-pulse trial */
#define LIFT_PULSES_PER_DIRECTION 3714
#define LIFT_HALF_PULSE_US 1077     /* 3714 * 2 * 1077 us = 7.999956 s plus overhead */
#define WAYPOINT_PAUSE_US 1000     /* conservative first motion test */
#define DIR_SETUP_US 20
#define MAX_WAYPOINT_PULSES 800    /* reject discontinuous IK or bad calibration */

typedef struct { double dx, dy; } tool_t;
typedef struct { double shoulder, elbow, lift; } joints_t;
static const tool_t nozzle = { NOZZLE_DX_MM, NOZZLE_DY_MM };
static const tool_t cup = { CUP_DX_MM, CUP_DY_MM };
static const tool_t flange = { 0.0, 0.0 };
static int32_t current_steps[3];
static int32_t circle_steps[2];
static double circle_shoulder_rad;

/* Configure only motor 1 (GPIO Port 0 / JH1) and motor 3
 * (GPIO Port 2 / JH5); motor 2 vertical Y is left untouched.
 */
static int circle_gpio_init(void)
{
    const uint32_t xmask = M1_STEP | M1_DIR;
    const uint32_t zmask = M3_STEP | M3_DIR;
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
        (MXC_GPIO2->vssel & zmask) != zmask) return -1;
    MXC_GPIO_OutClr(MXC_GPIO0, xmask);
    MXC_GPIO_OutClr(MXC_GPIO2, zmask);
    MXC_GPIO0->outen_set = xmask;
    MXC_GPIO2->outen_set = zmask;
    return 0;
}

static bool circle_ik(double x, double y, double *shoulder, double *elbow)
{
    double r2 = x*x + y*y;
    double c = (r2 - L1_MM*L1_MM - L2_MM*L2_MM) / (2.0*L1_MM*L2_MM);
    if (c < -1.0 || c > 1.0) return false;
    *elbow = atan2(sqrt(1.0 - c*c), c); /* elbow-up branch */
    *shoulder = atan2(y, x) - atan2(L2_MM*sin(*elbow),
                                     L1_MM + L2_MM*cos(*elbow));
    return isfinite(*shoulder) && isfinite(*elbow);
}

/* Distribute X and Z STEP pulses over the same time slots. */
static bool circle_move(double shoulder, double elbow)
{
    while (shoulder - circle_shoulder_rad > PI) shoulder -= 2.0*PI;
    while (shoulder - circle_shoulder_rad < -PI) shoulder += 2.0*PI;
    int32_t goal_x = (int32_t)lround(shoulder * X_PULSES_PER_OUTPUT_REV / (2.0*PI));
    int32_t goal_z = (int32_t)lround(elbow * Z_PULSES_PER_OUTPUT_REV / (2.0*PI));
    int32_t dx = goal_x - circle_steps[0], dz = goal_z - circle_steps[1];
    int32_t nx = labs(dx), nz = labs(dz);
    int32_t ticks = nx > nz ? nx : nz;
    int32_t ex = 0, ez = 0;
    if (ticks > 200) return false; /* reject a jump or wrong start state */
    if ((dx > 0) != X_DIR_INVERT) MXC_GPIO_OutSet(MXC_GPIO0, M1_DIR);
    else MXC_GPIO_OutClr(MXC_GPIO0, M1_DIR);
    if ((dz > 0) != Z_DIR_INVERT) MXC_GPIO_OutSet(MXC_GPIO2, M3_DIR);
    else MXC_GPIO_OutClr(MXC_GPIO2, M3_DIR);
    MXC_Delay(MXC_DELAY_USEC(20));
    for (int32_t i = 0; i < ticks; ++i) {
        uint32_t px = 0, pz = 0;
        ex += nx;
        ez += nz;
        if (ex >= ticks) { ex -= ticks; px = M1_STEP; }
        if (ez >= ticks) { ez -= ticks; pz = M3_STEP; }
        if (px) MXC_GPIO_OutSet(MXC_GPIO0, px);
        if (pz) MXC_GPIO_OutSet(MXC_GPIO2, pz);
        MXC_Delay(MXC_DELAY_USEC(XZ_HALF_PULSE_US));
        if (px) MXC_GPIO_OutClr(MXC_GPIO0, px);
        if (pz) MXC_GPIO_OutClr(MXC_GPIO2, pz);
        MXC_Delay(MXC_DELAY_USEC(XZ_HALF_PULSE_US));
    }
    circle_steps[0] = goal_x;
    circle_steps[1] = goal_z;
    circle_shoulder_rad = shoulder;
    return true;
}

static void run_xz_circle(void)
{
    double shoulder, elbow;
    /* The arm must be manually set at (345,-20) mm, elbow-up, before reset. */
    for (int i = 0; i <= XZ_SEGMENTS; ++i) {
        double a = -2.0*PI*i / XZ_SEGMENTS;
        if (!circle_ik(XZ_CENTER_X_MM + XZ_RADIUS_MM*cos(a),
                       XZ_CENTER_Y_MM + XZ_RADIUS_MM*sin(a),
                       &shoulder, &elbow)) {
            printf("Circle outside arm reach.\r\n");
            while (1) {}
        }
    }
    if (circle_gpio_init() != 0 ||
        !circle_ik(XZ_CENTER_X_MM + XZ_RADIUS_MM, XZ_CENTER_Y_MM,
                   &shoulder, &elbow)) {
        printf("Circle startup failed.\r\n");
        while (1) {}
    }
    circle_shoulder_rad = shoulder;
    circle_steps[0] = (int32_t)lround(shoulder * X_PULSES_PER_OUTPUT_REV / (2.0*PI));
    circle_steps[1] = (int32_t)lround(elbow * Z_PULSES_PER_OUTPUT_REV / (2.0*PI));
    printf("X and Z 130 mm radius circle starts in 3 seconds.\r\n");
    MXC_Delay(MXC_DELAY_MSEC(3000));
    for (int i = 1; i <= XZ_SEGMENTS; ++i) {
        double a = -2.0*PI*i / XZ_SEGMENTS;
        if (!circle_ik(XZ_CENTER_X_MM + XZ_RADIUS_MM*cos(a),
                       XZ_CENTER_Y_MM + XZ_RADIUS_MM*sin(a),
                       &shoulder, &elbow) || !circle_move(shoulder, elbow)) {
            printf("Circle stopped.\r\n");
            while (1) {}
        }
    }
    printf("One 130 mm radius circle complete.\r\n");
    while (1) {}
}

static int gpio_init(void)
{
    mxc_gpio_cfg_t p0 = { .port = MXC_GPIO0, .mask = P0_PINS,
        .func = MXC_GPIO_FUNC_IN, .pad = MXC_GPIO_PAD_NONE,
        .vssel = MXC_GPIO_VSSEL_VDDIOH, .drvstr = MXC_GPIO_DRVSTR_0 };
    mxc_gpio_cfg_t p2 = { .port = MXC_GPIO2, .mask = P2_PINS,
        .func = MXC_GPIO_FUNC_IN, .pad = MXC_GPIO_PAD_NONE,
        .vssel = MXC_GPIO_VSSEL_VDDIOH, .drvstr = MXC_GPIO_DRVSTR_0 };
    int a = MXC_GPIO_Config(&p0);
    int b = MXC_GPIO_Config(&p2);
    MXC_GPIO0->outen_clr = P0_PINS;
    MXC_GPIO2->outen_clr = P2_PINS;
    MXC_GPIO0->vssel |= P0_PINS;
    MXC_GPIO2->vssel |= P2_PINS;
    if (a || b || (MXC_GPIO0->vssel & P0_PINS) != P0_PINS ||
        (MXC_GPIO2->vssel & P2_PINS) != P2_PINS) return -1;
    MXC_GPIO_OutClr(MXC_GPIO0, P0_PINS);
    MXC_GPIO_OutClr(MXC_GPIO2, P2_PINS);
    MXC_GPIO0->outen_set = P0_PINS;
    MXC_GPIO2->outen_set = P2_PINS;
    return 0;
}

/* This section preserves the timing and GPIO calls of the working reference. */
static void reference_steps(uint32_t port0_steps, uint32_t port2_steps, int pulses)
{
    for (int i = 0; i < pulses; ++i) {
        if (port0_steps) MXC_GPIO_OutSet(MXC_GPIO0, port0_steps);
        if (port2_steps) MXC_GPIO_OutSet(MXC_GPIO2, port2_steps);
        MXC_Delay(MXC_DELAY_USEC(MIN_HALF_PULSE_US));
        if (port0_steps) MXC_GPIO_OutClr(MXC_GPIO0, port0_steps);
        if (port2_steps) MXC_GPIO_OutClr(MXC_GPIO2, port2_steps);
        MXC_Delay(MXC_DELAY_USEC(MIN_HALF_PULSE_US));
    }
}

static void reference_cw_ccw(uint32_t port0_step, uint32_t port0_dir,
                             uint32_t port2_step, uint32_t port2_dir)
{
    if (port0_dir) MXC_GPIO_OutSet(MXC_GPIO0, port0_dir);
    if (port2_dir) MXC_GPIO_OutSet(MXC_GPIO2, port2_dir);
    MXC_Delay(MXC_DELAY_USEC(20));
    reference_steps(port0_step, port2_step, REFERENCE_PULSES_PER_REV);
    if (port0_dir) MXC_GPIO_OutClr(MXC_GPIO0, port0_dir);
    if (port2_dir) MXC_GPIO_OutClr(MXC_GPIO2, port2_dir);
    MXC_Delay(MXC_DELAY_USEC(20));
    reference_steps(port0_step, port2_step, REFERENCE_PULSES_PER_REV);
}

/* Motor 3 elbow: STEP P2.26, DIR P2.27, GPIO Port 2 / JH5. */
static void run_elbow_80_test(void)
{
    printf("Elbow 80%% test: %d pulses forward, then back.\r\n", ELBOW_80_PULSES);
    MXC_GPIO_OutSet(MXC_GPIO2, M3_DIR);
    MXC_Delay(MXC_DELAY_USEC(20));
    reference_steps(0, M3_STEP, ELBOW_80_PULSES);
    MXC_GPIO_OutClr(MXC_GPIO2, M3_DIR);
    MXC_Delay(MXC_DELAY_USEC(20));
    reference_steps(0, M3_STEP, ELBOW_80_PULSES);
    printf("Elbow sweep complete.\r\n");
}

/* All motors share the reference's STEP pulse timing. Base and lift pulses
 * are distributed across the full elbow sweep so all three move together.
 */
static void three_axis_steps(void)
{
    int base_acc = 0;
    int lift_acc = 0;
    for (int tick = 0; tick < ELBOW_360_PULSES; ++tick) {
        uint32_t port0_step = 0;
        uint32_t port2_step = M3_STEP;
        base_acc += BASE_TEST_PULSES;
        lift_acc += LIFT_TEST_PULSES;
        if (base_acc >= ELBOW_360_PULSES) {
            port0_step = M1_STEP;
            base_acc -= ELBOW_360_PULSES;
        }
        if (lift_acc >= ELBOW_360_PULSES) {
            port2_step |= M2_STEP;
            lift_acc -= ELBOW_360_PULSES;
        }
        if (port0_step) MXC_GPIO_OutSet(MXC_GPIO0, port0_step);
        MXC_GPIO_OutSet(MXC_GPIO2, port2_step);
        MXC_Delay(MXC_DELAY_USEC(MIN_HALF_PULSE_US));
        if (port0_step) MXC_GPIO_OutClr(MXC_GPIO0, port0_step);
        MXC_GPIO_OutClr(MXC_GPIO2, port2_step);
        MXC_Delay(MXC_DELAY_USEC(MIN_HALF_PULSE_US));
    }
}

static void run_full_three_axis_test(void)
{
    printf("Base %d, lift %d, elbow %d pulses together.\r\n",
           BASE_TEST_PULSES, LIFT_TEST_PULSES, ELBOW_360_PULSES);
    MXC_GPIO_OutSet(MXC_GPIO0, M1_DIR);
    MXC_GPIO_OutSet(MXC_GPIO2, M2_DIR | M3_DIR);
    MXC_Delay(MXC_DELAY_USEC(20));
    three_axis_steps();

    MXC_GPIO_OutClr(MXC_GPIO0, M1_DIR);
    MXC_GPIO_OutClr(MXC_GPIO2, M2_DIR | M3_DIR);
    MXC_Delay(MXC_DELAY_USEC(20));
    three_axis_steps();
    printf("Three-axis sweep complete.\r\n");
}

/* X base remains fixed: no STEP pulses are sent to GPIO Port 0 / JH1. */
static void rotate_elbow_trial(void)
{
    MXC_GPIO_OutSet(MXC_GPIO2, M3_DIR);
    MXC_Delay(MXC_DELAY_USEC(20));
    for (int tick = 0; tick < ELBOW_FULL_TURN_PULSES; ++tick) {
        MXC_GPIO_OutSet(MXC_GPIO2, M3_STEP);
        MXC_Delay(MXC_DELAY_USEC(ELBOW_HALF_PULSE_US));
        MXC_GPIO_OutClr(MXC_GPIO2, M3_STEP);
        MXC_Delay(MXC_DELAY_USEC(ELBOW_HALF_PULSE_US));
    }
}

/* Y vertical lift: approximately 8 seconds per direction at the faster rate. */
static void move_lift_for_eight_seconds(bool up)
{
    if (up) MXC_GPIO_OutSet(MXC_GPIO2, M2_DIR);
    else MXC_GPIO_OutClr(MXC_GPIO2, M2_DIR);
    MXC_Delay(MXC_DELAY_USEC(20));
    for (int i = 0; i < LIFT_PULSES_PER_DIRECTION; ++i) {
        MXC_GPIO_OutSet(MXC_GPIO2, M2_STEP);
        MXC_Delay(MXC_DELAY_USEC(LIFT_HALF_PULSE_US));
        MXC_GPIO_OutClr(MXC_GPIO2, M2_STEP);
        MXC_Delay(MXC_DELAY_USEC(LIFT_HALF_PULSE_US));
    }
}

static void run_loop_z_y_test(void)
{
    printf("Repeating Z elbow turn, then Y up 8s and down 8s. X stays fixed.\r\n");
    while (1) {
        printf("Z elbow %d pulses.\r\n", ELBOW_FULL_TURN_PULSES);
        rotate_elbow_trial();
        printf("Y up.\r\n");
        move_lift_for_eight_seconds(true);
        printf("Y down.\r\n");
        move_lift_for_eight_seconds(false);
    }
}

static void run_reference_sequence(void)
{
    printf("Working three-motor sequence started.\r\n");
    while (1) {
        printf("All motors CW / CCW\r\n");
        reference_cw_ccw(M1_STEP, M1_DIR, M2_STEP | M3_STEP, M2_DIR | M3_DIR);
        printf("Motor 1 base CW / CCW\r\n");
        reference_cw_ccw(M1_STEP, M1_DIR, 0, 0);
        printf("Motor 2 lift CW / CCW\r\n");
        reference_cw_ccw(0, 0, M2_STEP, M2_DIR);
        printf("Motor 3 elbow CW / CCW\r\n");
        reference_cw_ccw(0, 0, M3_STEP, M3_DIR);
    }
}

/* Fixed tool offset rotates with shoulder+elbow. Select a single IK branch. */
static bool solve_ik(double x, double y, double lift, tool_t tool, joints_t *out)
{
    double a = L2_MM + tool.dx, b = tool.dy;
    double le = hypot(a, b), delta = atan2(b, a);
    double d = (x*x + y*y - L1_MM*L1_MM - le*le) / (2.0*L1_MM*le);
    if (le < 1.0 || d < -1.0 || d > 1.0) return false;
    double q = atan2(ELBOW_BRANCH * sqrt(fmax(0.0, 1.0-d*d)), d);
    out->shoulder = atan2(y, x) - atan2(le*sin(q), L1_MM + le*cos(q));
    out->elbow = q - delta;
    out->lift = lift;
    /* Joint travel limits and collision envelope must be added after measuring them. */
    return isfinite(out->shoulder) && isfinite(out->elbow);
}

static void step_masks(uint32_t p0, uint32_t p2)
{
    if (p0) MXC_GPIO_OutSet(MXC_GPIO0, p0);
    if (p2) MXC_GPIO_OutSet(MXC_GPIO2, p2);
    MXC_Delay(MXC_DELAY_USEC(MIN_HALF_PULSE_US));
    if (p0) MXC_GPIO_OutClr(MXC_GPIO0, p0);
    if (p2) MXC_GPIO_OutClr(MXC_GPIO2, p2);
    MXC_Delay(MXC_DELAY_USEC(MIN_HALF_PULSE_US));
}

static bool move_joints(joints_t target)
{
    const double pulse_per_rad = 200.0 * MOTOR_MICROSTEPS / (2.0*PI);
    int32_t dest[3] = {
        (int32_t)lround(target.shoulder * pulse_per_rad * SHOULDER_GEAR_RATIO * SHOULDER_DIR_SIGN),
        (int32_t)lround(target.lift * 200.0 * MOTOR_MICROSTEPS * LIFT_GEAR_RATIO / LIFT_LEAD_MM_PER_REV * LIFT_DIR_SIGN),
        (int32_t)lround(target.elbow * pulse_per_rad * ELBOW_GEAR_RATIO * ELBOW_DIR_SIGN)
    };
    int32_t delta[3], magnitude[3], error[3] = {0};
    int32_t count = 0;
    uint32_t dir0 = 0, dir2 = 0;
    for (int i = 0; i < 3; ++i) {
        delta[i] = dest[i] - current_steps[i];
        magnitude[i] = labs(delta[i]);
        if (magnitude[i] > count) count = magnitude[i];
    }
    if (count > MAX_WAYPOINT_PULSES) return false;
    if (delta[0] > 0) dir0 |= M1_DIR;
    if (delta[1] > 0) dir2 |= M2_DIR;
    if (delta[2] > 0) dir2 |= M3_DIR;
    MXC_GPIO_OutClr(MXC_GPIO0, M1_DIR);
    MXC_GPIO_OutClr(MXC_GPIO2, M2_DIR | M3_DIR);
    if (dir0) MXC_GPIO_OutSet(MXC_GPIO0, dir0);
    if (dir2) MXC_GPIO_OutSet(MXC_GPIO2, dir2);
    MXC_Delay(MXC_DELAY_USEC(DIR_SETUP_US));
    for (int32_t tick = 0; tick < count; ++tick) {
        uint32_t p0 = 0, p2 = 0;
        for (int i = 0; i < 3; ++i) {
            error[i] += magnitude[i];
            if (error[i] >= count) {
                error[i] -= count;
                if (i == 0) p0 |= M1_STEP;
                else if (i == 1) p2 |= M2_STEP;
                else p2 |= M3_STEP;
            }
        }
        step_masks(p0, p2);
    }
    current_steps[0] = dest[0]; current_steps[1] = dest[1]; current_steps[2] = dest[2];
    MXC_Delay(MXC_DELAY_USEC(WAYPOINT_PAUSE_US));
    return true;
}

static bool move_tcp(double x, double y, double lift, tool_t tool)
{
    joints_t j;
    return solve_ik(x, y, lift, tool, &j) && move_joints(j);
}

static bool dispense_batter(void)
{
    /* Pump/valve GPIO, enable polarity and dose must be validated first. */
#if PUMP_INSTALLED
    /* Set these only after verifying an unused Port/JH pin and an external driver. */
#ifndef PUMP_PORT
#error "Define PUMP_PORT (MXC_GPIO0 or MXC_GPIO2) after checking the EV kit schematic"
#endif
#ifndef PUMP_PIN
#error "Define PUMP_PIN after checking the EV kit schematic"
#endif
    mxc_gpio_cfg_t pump = { .port = PUMP_PORT, .mask = PUMP_PIN,
        .func = MXC_GPIO_FUNC_OUT, .pad = MXC_GPIO_PAD_NONE,
        .vssel = MXC_GPIO_VSSEL_VDDIOH, .drvstr = MXC_GPIO_DRVSTR_0 };
    if (MXC_GPIO_Config(&pump)) return false;
    MXC_GPIO_OutClr(PUMP_PORT, PUMP_PIN);
    MXC_GPIO_OutSet(PUMP_PORT, PUMP_PIN);
    MXC_Delay(MXC_DELAY_MSEC(PUMP_TIME_MS));
    MXC_GPIO_OutClr(PUMP_PORT, PUMP_PIN);
    return true;
#else
    printf("Pump not configured; pour step stopped.\r\n");
    return false;
#endif
}

static bool path_reachable(void)
{
    joints_t j;
    if (!solve_ik(TAWA_X_MM, TAWA_Y_MM, SAFE_LIFT_MM, nozzle, &j)) return false;
    if (!solve_ik(TAWA_X_MM, TAWA_Y_MM, POUR_LIFT_MM, nozzle, &j)) return false;
    for (double u = 0, end = 2.0*PI*(SPIRAL_END_MM-SPIRAL_START_MM)/SPIRAL_PITCH_MM;
         u <= end; u += PATH_STEP_MM/SPIRAL_END_MM) {
        double r = SPIRAL_START_MM + SPIRAL_PITCH_MM*u/(2.0*PI);
        if (!solve_ik(TAWA_X_MM+r*cos(-u), TAWA_Y_MM+r*sin(-u),
                      CONTACT_LIFT_MM, cup, &j)) return false;
    }
    return true;
}

static bool spread_spiral(void)
{
    double revolutions = (SPIRAL_END_MM-SPIRAL_START_MM)/SPIRAL_PITCH_MM;
    double end_u = 2.0*PI*revolutions;
    double du = PATH_STEP_MM / SPIRAL_END_MM;
    for (double u = 0; u <= end_u + du*0.5; u += du) {
        if (u > end_u) u = end_u;
        double r = SPIRAL_START_MM + SPIRAL_PITCH_MM*u/(2.0*PI);
        double x = TAWA_X_MM + r*cos(-u);
        double y = TAWA_Y_MM + r*sin(-u);
        if (!move_tcp(x, y, CONTACT_LIFT_MM, cup)) return false;
        if (u >= end_u) break;
    }
    return true;
}

/* The video shows the flange tracing a circle as shoulder and elbow turn.
 * Horizontal XY is solved by the two rotary motors; vertical Y holds height.
 * The entry move starts at angle zero and the loop returns to that point.
 */
static bool video_circle_reachable(void)
{
    joints_t j;
    int segments = (int)ceil(2.0*PI*CIRCLE_RADIUS_MM / PATH_STEP_MM);
    for (int i = 0; i <= segments; ++i) {
        double angle = 2.0*PI*i / segments;
        if (!solve_ik(CIRCLE_X_MM + CIRCLE_RADIUS_MM*cos(-angle),
                      CIRCLE_Y_MM + CIRCLE_RADIUS_MM*sin(-angle),
                      CIRCLE_LIFT_MM, flange, &j)) return false;
    }
    return true;
}

static bool run_video_circle(void)
{
    int segments = (int)ceil(2.0*PI*CIRCLE_RADIUS_MM / PATH_STEP_MM);
    if (!move_tcp(CIRCLE_X_MM + CIRCLE_RADIUS_MM, CIRCLE_Y_MM,
                  CIRCLE_LIFT_MM, flange)) return false;
    for (int rev = 0; rev < CIRCLE_REVOLUTIONS; ++rev) {
        for (int i = 1; i <= segments; ++i) {
            double angle = 2.0*PI*i / segments;
            if (!move_tcp(CIRCLE_X_MM + CIRCLE_RADIUS_MM*cos(-angle),
                          CIRCLE_Y_MM + CIRCLE_RADIUS_MM*sin(-angle),
                          CIRCLE_LIFT_MM, flange)) return false;
        }
    }
    return true;
}

static bool cycle(void)
{
    /* Both tools share one rigid mount; validate clearance in both modes. */
    if (!move_tcp(TAWA_X_MM, TAWA_Y_MM, SAFE_LIFT_MM, nozzle)) return false;
    if (!move_tcp(TAWA_X_MM, TAWA_Y_MM, POUR_LIFT_MM, nozzle)) return false;
    if (!dispense_batter()) return false;
    if (!move_tcp(TAWA_X_MM, TAWA_Y_MM, SAFE_LIFT_MM, nozzle)) return false;
    if (!move_tcp(TAWA_X_MM+SPIRAL_START_MM, TAWA_Y_MM, SAFE_LIFT_MM, cup)) return false;
    if (!move_tcp(TAWA_X_MM+SPIRAL_START_MM, TAWA_Y_MM, CONTACT_LIFT_MM, cup)) return false;
    if (!spread_spiral()) return false;
    return move_tcp(TAWA_X_MM+SPIRAL_END_MM, TAWA_Y_MM, SAFE_LIFT_MM, cup);
}

int main(void)
{
    printf("Dosa SCARA MSDK prototype.\r\n");
    if (RUN_XZ_CIRCLE) run_xz_circle();
    if (RUN_LOOP_Z_Y_TEST) {
        if (gpio_init() != 0) {
            printf("Motor GPIO initialization failed.\r\n");
            while (1) {}
        }
        run_loop_z_y_test();
    }
    if (RUN_FULL_THREE_AXIS_TEST) {
        if (gpio_init() != 0) {
            printf("Motor GPIO initialization failed.\r\n");
            while (1) {}
        }
        run_full_three_axis_test();
        while (1) {}
    }
    if (RUN_ELBOW_80_TEST) {
        if (gpio_init() != 0) {
            printf("Motor GPIO initialization failed.\r\n");
            while (1) {}
        }
        run_elbow_80_test();
        while (1) {}
    }
    if (RUN_REFERENCE_TEST) {
        if (gpio_init() != 0) {
            printf("Motor GPIO initialization failed.\r\n");
            while (1) {}
        }
        run_reference_sequence();
    }
    if (!CALIBRATION_COMPLETE || !AXES_HOMED_AND_AT_ZERO ||
        (RUN_ONE_CYCLE + RUN_VIDEO_CIRCLE) != 1 ||
        (RUN_ONE_CYCLE && (!PUMP_INSTALLED || PUMP_TIME_MS <= 0)) ||
        SHOULDER_GEAR_RATIO <= 0 || ELBOW_GEAR_RATIO <= 0 ||
        LIFT_GEAR_RATIO <= 0 || LIFT_LEAD_MM_PER_REV <= 0 ||
        SPIRAL_END_MM <= SPIRAL_START_MM || SPIRAL_PITCH_MM <= 0 ||
        PATH_STEP_MM <= 0 || ELBOW_BRANCH * ELBOW_BRANCH != 1 ||
        (RUN_VIDEO_CIRCLE && (CIRCLE_RADIUS_MM <= 0 || CIRCLE_REVOLUTIONS <= 0)) ||
        (RUN_VIDEO_CIRCLE && !video_circle_reachable()) ||
        (RUN_ONE_CYCLE && !path_reachable())) {
        printf("Motion locked: read VIDEO_CIRCLE_README.md and fill calibration values.\r\n");
        while (1) {}
    }
    if (gpio_init() != 0) {
        printf("Motor GPIO initialization failed.\r\n");
        while (1) {}
    }
    printf("One cycle starting.\r\n");
    bool done = RUN_VIDEO_CIRCLE ? run_video_circle() : cycle();
    printf(done ? "Motion complete.\r\n" : "Motion stopped: path, pump or limits failed.\r\n");
    while (1) {}
}
