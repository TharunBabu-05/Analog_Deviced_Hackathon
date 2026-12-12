#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include "mxc_device.h"
#include "gpio.h"
#include "mxc_delay.h"
#include "pb.h"

/*
 * Three-axis SCARA dosa prototype. The six STEP/DIR signals below are copied
 * from the verified motor test. JH labels come from the existing wiring notes;
 * confirm actual header contacts against the EV kit schematic before wiring.
 * Motor 1 STEP P0.8, DIR P0.9: GPIO Port 0 / JH1.
 * Motor 2 STEP P2.28, DIR P2.29: GPIO Port 2 / JH5.
 * Motor 3 STEP P2.26, DIR P2.27: GPIO Port 2 / JH5.
 * The axis assignment below is provisional; measure it on the assembled robot.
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
#define RUN_XZ_CIRCLE 1
#define PUMP_INSTALLED 0

/* Horizontal coordinates are measured from the base shoulder pivot. */
#define CIRCLE_CENTER_X_MM 240.0   /* trial path; measure actual tawa center */
#define CIRCLE_CENTER_Y_MM 0.0
#define CIRCLE_RADIUS_MM 20.0      /* trial radius */
#define CIRCLE_SEGMENTS 180
#define X_PULSES_PER_JOINT_REV 8000.0  /* trial only */
#define Z_PULSES_PER_JOINT_REV 12000.0 /* trial only */
#define CIRCLE_HALF_PULSE_US 229

#define L1_MM 228.0
#define L2_MM 144.0
#define MOTOR_MICROSTEPS 8.0         /* 1600 pulses/motor revolution; verify driver */
#define SHOULDER_GEAR_RATIO 0.0     /* motor revs per output rev */
#define ELBOW_GEAR_RATIO 0.0
#define Z_LEAD_MM_PER_REV 0.0       /* verify axis 3 is lead screw Z */
#define Z_GEAR_RATIO 0.0
#define SHOULDER_DIR_SIGN 1        /* set to +1 or -1 after testing */
#define ELBOW_DIR_SIGN 1
#define Z_DIR_SIGN 1
#define ELBOW_BRANCH 1             /* +1 elbow up, -1 elbow down */

/* Tool centers are in the rotating second-link frame, relative to flange. */
#define NOZZLE_DX_MM 0.0           /* measure, do not assume zero */
#define NOZZLE_DY_MM 0.0
#define CUP_DX_MM 0.0
#define CUP_DY_MM 0.0
#define TAWA_X_MM 0.0              /* tawa center in shoulder frame */
#define TAWA_Y_MM 0.0
#define SAFE_Z_MM 0.0              /* relative to manually homed Z datum */
#define POUR_Z_MM 0.0
#define CONTACT_Z_MM 0.0           /* calibrate with compliant cup, no hard press */
#define SPIRAL_START_MM 5.0
#define SPIRAL_END_MM 50.0
#define SPIRAL_PITCH_MM 10.0
#define PATH_STEP_MM 1.0
#define PUMP_TIME_MS 0             /* establish actual dose by measurement */

#define MIN_HALF_PULSE_US 500
#define WAYPOINT_PAUSE_US 1000     /* conservative first motion test */
#define DIR_SETUP_US 20
#define PI 3.14159265358979323846
#define MAX_WAYPOINT_PULSES 800    /* reject discontinuous IK or bad calibration */

typedef struct { double dx, dy; } tool_t;
typedef struct { double shoulder, elbow, z; } joints_t;
static const tool_t nozzle = { NOZZLE_DX_MM, NOZZLE_DY_MM };
static const tool_t cup = { CUP_DX_MM, CUP_DY_MM };
static int32_t current_steps[3];
static int32_t circle_steps[2]; /* physical X base and Z elbow; Y stays fixed */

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

/* Circle mode touches only X base (GPIO Port 0 / JH1) and Z elbow
 * (GPIO Port 2 / JH5). Vertical Y pins are left untouched.
 */
static int circle_gpio_init(void)
{
    const uint32_t p0_mask = M1_STEP | M1_DIR;
    const uint32_t p2_mask = M3_STEP | M3_DIR;
    mxc_gpio_cfg_t p0 = { .port = MXC_GPIO0, .mask = p0_mask,
        .func = MXC_GPIO_FUNC_IN, .pad = MXC_GPIO_PAD_NONE,
        .vssel = MXC_GPIO_VSSEL_VDDIOH, .drvstr = MXC_GPIO_DRVSTR_0 };
    mxc_gpio_cfg_t p2 = { .port = MXC_GPIO2, .mask = p2_mask,
        .func = MXC_GPIO_FUNC_IN, .pad = MXC_GPIO_PAD_NONE,
        .vssel = MXC_GPIO_VSSEL_VDDIOH, .drvstr = MXC_GPIO_DRVSTR_0 };
    int a = MXC_GPIO_Config(&p0);
    int b = MXC_GPIO_Config(&p2);
    MXC_GPIO0->outen_clr = p0_mask;
    MXC_GPIO2->outen_clr = p2_mask;
    MXC_GPIO0->vssel |= p0_mask;
    MXC_GPIO2->vssel |= p2_mask;
    if (a || b || (MXC_GPIO0->vssel & p0_mask) != p0_mask ||
        (MXC_GPIO2->vssel & p2_mask) != p2_mask) return -1;
    MXC_GPIO_OutClr(MXC_GPIO0, p0_mask);
    MXC_GPIO_OutClr(MXC_GPIO2, p2_mask);
    MXC_GPIO0->outen_set = p0_mask;
    MXC_GPIO2->outen_set = p2_mask;
    return 0;
}

/* Fixed tool offset rotates with shoulder+elbow. Select a single IK branch. */
static bool solve_ik(double x, double y, double z, tool_t tool, joints_t *out)
{
    double a = L2_MM + tool.dx, b = tool.dy;
    double le = hypot(a, b), delta = atan2(b, a);
    double d = (x*x + y*y - L1_MM*L1_MM - le*le) / (2.0*L1_MM*le);
    if (le < 1.0 || d < -1.0 || d > 1.0) return false;
    double q = atan2(ELBOW_BRANCH * sqrt(fmax(0.0, 1.0-d*d)), d);
    out->shoulder = atan2(y, x) - atan2(le*sin(q), L1_MM + le*cos(q));
    out->elbow = q - delta;
    out->z = z;
    /* Joint travel limits and collision envelope must be added after measuring them. */
    return isfinite(out->shoulder) && isfinite(out->elbow);
}

static bool circle_angles(double x, double y, joints_t *out)
{
    return solve_ik(x, y, 0.0, cup, out);
}

static bool circle_move_to(joints_t target)
{
    int32_t goal[2] = {
        (int32_t)lround(target.shoulder * X_PULSES_PER_JOINT_REV / (2.0*PI)),
        (int32_t)lround(target.elbow * Z_PULSES_PER_JOINT_REV / (2.0*PI))
    };
    int32_t dx = goal[0] - circle_steps[0];
    int32_t dz = goal[1] - circle_steps[1];
    int32_t nx = labs(dx), nz = labs(dz);
    int32_t ticks = nx > nz ? nx : nz;
    int32_t ex = 0, ez = 0;
    if (ticks > 10000) return false; /* reject unexpectedly large move */

    if (dx < 0) MXC_GPIO_OutClr(MXC_GPIO0, M1_DIR);
    else MXC_GPIO_OutSet(MXC_GPIO0, M1_DIR);
    if (dz < 0) MXC_GPIO_OutClr(MXC_GPIO2, M3_DIR);
    else MXC_GPIO_OutSet(MXC_GPIO2, M3_DIR);
    MXC_Delay(MXC_DELAY_USEC(20));

    for (int32_t i = 0; i < ticks; ++i) {
        uint32_t p0 = 0, p2 = 0;
        ex += nx;
        ez += nz;
        if (ex >= ticks) { ex -= ticks; p0 = M1_STEP; }
        if (ez >= ticks) { ez -= ticks; p2 = M3_STEP; }
        if (p0) MXC_GPIO_OutSet(MXC_GPIO0, p0);
        if (p2) MXC_GPIO_OutSet(MXC_GPIO2, p2);
        MXC_Delay(MXC_DELAY_USEC(CIRCLE_HALF_PULSE_US));
        if (p0) MXC_GPIO_OutClr(MXC_GPIO0, p0);
        if (p2) MXC_GPIO_OutClr(MXC_GPIO2, p2);
        MXC_Delay(MXC_DELAY_USEC(CIRCLE_HALF_PULSE_US));
    }
    circle_steps[0] = goal[0];
    circle_steps[1] = goal[1];
    return true;
}

static bool circle_preflight(void)
{
    joints_t j;
    for (int i = 0; i <= CIRCLE_SEGMENTS; ++i) {
        double a = -2.0*PI*i / CIRCLE_SEGMENTS;
        if (!circle_angles(CIRCLE_CENTER_X_MM + CIRCLE_RADIUS_MM*cos(a),
                           CIRCLE_CENTER_Y_MM + CIRCLE_RADIUS_MM*sin(a), &j)) return false;
    }
    return true;
}

/* The operator places the cup at the first circle point before pressing PB0.
 * Seed the step counters from that physical pose, so the first move is small.
 */
static bool circle_sync_start(void)
{
    joints_t start;
    if (!circle_angles(CIRCLE_CENTER_X_MM + CIRCLE_RADIUS_MM,
                       CIRCLE_CENTER_Y_MM, &start)) return false;
    circle_steps[0] = (int32_t)lround(start.shoulder *
                                      X_PULSES_PER_JOINT_REV / (2.0*PI));
    circle_steps[1] = (int32_t)lround(start.elbow *
                                      Z_PULSES_PER_JOINT_REV / (2.0*PI));
    return true;
}

static bool draw_circle(void)
{
    joints_t j;
    for (int i = 0; i <= CIRCLE_SEGMENTS; ++i) {
        double a = -2.0*PI*i / CIRCLE_SEGMENTS;
        if (!circle_angles(CIRCLE_CENTER_X_MM + CIRCLE_RADIUS_MM*cos(a),
                           CIRCLE_CENTER_Y_MM + CIRCLE_RADIUS_MM*sin(a), &j) ||
            !circle_move_to(j)) return false;
    }
    return true;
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
        (int32_t)lround(target.elbow * pulse_per_rad * ELBOW_GEAR_RATIO * ELBOW_DIR_SIGN),
        (int32_t)lround(target.z * 200.0 * MOTOR_MICROSTEPS * Z_GEAR_RATIO / Z_LEAD_MM_PER_REV * Z_DIR_SIGN)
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

static bool move_tcp(double x, double y, double z, tool_t tool)
{
    joints_t j;
    return solve_ik(x, y, z, tool, &j) && move_joints(j);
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
    if (!solve_ik(TAWA_X_MM, TAWA_Y_MM, SAFE_Z_MM, nozzle, &j)) return false;
    if (!solve_ik(TAWA_X_MM, TAWA_Y_MM, POUR_Z_MM, nozzle, &j)) return false;
    for (double u = 0, end = 2.0*PI*(SPIRAL_END_MM-SPIRAL_START_MM)/SPIRAL_PITCH_MM;
         u <= end; u += PATH_STEP_MM/SPIRAL_END_MM) {
        double r = SPIRAL_START_MM + SPIRAL_PITCH_MM*u/(2.0*PI);
        if (!solve_ik(TAWA_X_MM+r*cos(-u), TAWA_Y_MM+r*sin(-u),
                      CONTACT_Z_MM, cup, &j)) return false;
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
        if (!move_tcp(x, y, CONTACT_Z_MM, cup)) return false;
        if (u >= end_u) break;
    }
    return true;
}

static bool cycle(void)
{
    /* Both tools share one rigid mount; validate clearance in both modes. */
    if (!move_tcp(TAWA_X_MM, TAWA_Y_MM, SAFE_Z_MM, nozzle)) return false;
    if (!move_tcp(TAWA_X_MM, TAWA_Y_MM, POUR_Z_MM, nozzle)) return false;
    if (!dispense_batter()) return false;
    if (!move_tcp(TAWA_X_MM, TAWA_Y_MM, SAFE_Z_MM, nozzle)) return false;
    if (!move_tcp(TAWA_X_MM+SPIRAL_START_MM, TAWA_Y_MM, SAFE_Z_MM, cup)) return false;
    if (!move_tcp(TAWA_X_MM+SPIRAL_START_MM, TAWA_Y_MM, CONTACT_Z_MM, cup)) return false;
    if (!spread_spiral()) return false;
    return move_tcp(TAWA_X_MM+SPIRAL_END_MM, TAWA_Y_MM, SAFE_Z_MM, cup);
}

int main(void)
{
    printf("Dosa SCARA MSDK prototype.\r\n");
    if (RUN_XZ_CIRCLE) {
        if (CIRCLE_RADIUS_MM <= 0.0 ||
            X_PULSES_PER_JOINT_REV <= 0.0 || Z_PULSES_PER_JOINT_REV <= 0.0 ||
            !circle_preflight()) {
            printf("Circle geometry or pulse settings invalid.\r\n");
            while (1) {}
        }
        if (PB_Init() != 0 || circle_gpio_init() != 0) {
            printf("Button or motor GPIO initialization failed.\r\n");
            while (1) {}
        }
        printf("Place the cup at the start point (260, 0) mm from the base pivot.\r\n");
        printf("Use the selected elbow-up pose. Press and release PB0 to start.\r\n");
        while (!PB_Get(0)) MXC_Delay(MXC_DELAY_MSEC(20));
        while (PB_Get(0)) MXC_Delay(MXC_DELAY_MSEC(20));
        if (!circle_sync_start()) {
            printf("Could not establish circle start pose.\r\n");
            while (1) {}
        }
        printf("Tracing horizontal circle with X base and Z elbow; Y stationary.\r\n");
        while (1) {
            if (!draw_circle()) {
                printf("Circle stopped: target move failed.\r\n");
                while (1) {}
            }
        }
    }
    if (!CALIBRATION_COMPLETE || !AXES_HOMED_AND_AT_ZERO || !RUN_ONE_CYCLE ||
        !PUMP_INSTALLED || SHOULDER_GEAR_RATIO <= 0 || ELBOW_GEAR_RATIO <= 0 ||
        Z_GEAR_RATIO <= 0 || Z_LEAD_MM_PER_REV <= 0 || PUMP_TIME_MS <= 0 ||
        SPIRAL_END_MM <= SPIRAL_START_MM || SPIRAL_PITCH_MM <= 0 ||
        PATH_STEP_MM <= 0 || ELBOW_BRANCH * ELBOW_BRANCH != 1 ||
        !path_reachable()) {
        printf("Motion locked: read README.md and fill calibration values.\r\n");
        while (1) {}
    }
    if (gpio_init() != 0) {
        printf("Motor GPIO initialization failed.\r\n");
        while (1) {}
    }
    printf("One cycle starting.\r\n");
    bool done = cycle();
    printf(done ? "Cycle complete.\r\n" : "Cycle stopped: path, pump or limits failed.\r\n");
    while (1) {}
}
