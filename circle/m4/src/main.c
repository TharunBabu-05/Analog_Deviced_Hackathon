#include <stdio.h>
#include "mxc_device.h"
#include "gpio.h"
#include "mxc_delay.h"

// ===================================
// MOTOR 1 - GPIO PORT 0
// ===================================

#define MOTOR1_STEP_PIN MXC_GPIO_PIN_8
#define MOTOR1_DIR_PIN  MXC_GPIO_PIN_9

// ===================================
// MOTOR 2 - GPIO PORT 2
// ===================================

#define MOTOR2_STEP_PIN MXC_GPIO_PIN_28
#define MOTOR2_DIR_PIN  MXC_GPIO_PIN_29

// ===================================
// MOTOR 3 - GPIO PORT 2
// ===================================

#define MOTOR3_STEP_PIN MXC_GPIO_PIN_26
#define MOTOR3_DIR_PIN  MXC_GPIO_PIN_27

// ===================================
// GPIO MASKS
// ===================================

#define PORT0_STEP_PINS MOTOR1_STEP_PIN
#define PORT0_DIR_PINS  MOTOR1_DIR_PIN

#define PORT0_MOTOR_PINS \
    (PORT0_STEP_PINS | PORT0_DIR_PINS)

#define PORT2_STEP_PINS \
    (MOTOR2_STEP_PIN | MOTOR3_STEP_PIN)

#define PORT2_DIR_PINS \
    (MOTOR2_DIR_PIN | MOTOR3_DIR_PIN)

#define PORT2_MOTOR_PINS \
    (PORT2_STEP_PINS | PORT2_DIR_PINS)

// ===================================
// MOTOR SETTINGS
// ===================================

// Change based on actual microstepping
#define PULSES_PER_REV 1600

// 500 us HIGH + 500 us LOW
#define HALF_PULSE_US 500

// ===================================
// GENERATE STEP PULSES
// ===================================

static void send_steps(uint32_t port0_steps,
                       uint32_t port2_steps)
{
    for (int i = 0; i < PULSES_PER_REV; i++)
    {
        // STEP HIGH
        if (port0_steps)
            MXC_GPIO_OutSet(MXC_GPIO0,
                            port0_steps);

        if (port2_steps)
            MXC_GPIO_OutSet(MXC_GPIO2,
                            port2_steps);

        MXC_Delay(MXC_DELAY_USEC(HALF_PULSE_US));

        // STEP LOW
        if (port0_steps)
            MXC_GPIO_OutClr(MXC_GPIO0,
                            port0_steps);

        if (port2_steps)
            MXC_GPIO_OutClr(MXC_GPIO2,
                            port2_steps);

        MXC_Delay(MXC_DELAY_USEC(HALF_PULSE_US));
    }
}

// ===================================
// CLOCKWISE AND ANTICLOCKWISE
// ===================================

static void rotate_cw_ccw(uint32_t port0_step,
                          uint32_t port0_dir,
                          uint32_t port2_step,
                          uint32_t port2_dir)
{
    // CLOCKWISE
    if (port0_dir)
        MXC_GPIO_OutSet(MXC_GPIO0, port0_dir);

    if (port2_dir)
        MXC_GPIO_OutSet(MXC_GPIO2, port2_dir);

    // Direction setup time
    MXC_Delay(MXC_DELAY_USEC(20));

    send_steps(port0_step, port2_step);

    // ANTICLOCKWISE
    if (port0_dir)
        MXC_GPIO_OutClr(MXC_GPIO0, port0_dir);

    if (port2_dir)
        MXC_GPIO_OutClr(MXC_GPIO2, port2_dir);

    // Direction setup time
    MXC_Delay(MXC_DELAY_USEC(20));

    send_steps(port0_step, port2_step);
}

// ===================================
// MAIN
// ===================================

int main(void)
d{
    // Same GPIO configuration as your
    // previously working code

    mxc_gpio_cfg_t port0_pins = {
        .port = MXC_GPIO0,
        .mask = PORT0_MOTOR_PINS,
        .func = MXC_GPIO_FUNC_IN,
        .pad = MXC_GPIO_PAD_NONE,
        .vssel = MXC_GPIO_VSSEL_VDDIOH,
        .drvstr = MXC_GPIO_DRVSTR_0,
    };

    mxc_gpio_cfg_t port2_pins = {
        .port = MXC_GPIO2,
        .mask = PORT2_MOTOR_PINS,
        .func = MXC_GPIO_FUNC_IN,
        .pad = MXC_GPIO_PAD_NONE,
        .vssel = MXC_GPIO_VSSEL_VDDIOH,
        .drvstr = MXC_GPIO_DRVSTR_0,
    };

    int result0 = MXC_GPIO_Config(&port0_pins);
    int result2 = MXC_GPIO_Config(&port2_pins);

    // Disable output drivers during setup
    MXC_GPIO0->outen_clr = PORT0_MOTOR_PINS;
    MXC_GPIO2->outen_clr = PORT2_MOTOR_PINS;

    // Select voltage domain
    MXC_GPIO0->vssel |= PORT0_MOTOR_PINS;
    MXC_GPIO2->vssel |= PORT2_MOTOR_PINS;

    if (result0 != 0 ||
        result2 != 0 ||
        (MXC_GPIO0->vssel & PORT0_MOTOR_PINS)
            != PORT0_MOTOR_PINS ||
        (MXC_GPIO2->vssel & PORT2_MOTOR_PINS)
            != PORT2_MOTOR_PINS)
    {
        printf("GPIO setup failed.\r\n");
        while (1) {}
    }

    // Initialize all motor signals LOW
    MXC_GPIO_OutClr(MXC_GPIO0, PORT0_MOTOR_PINS);
    MXC_GPIO_OutClr(MXC_GPIO2, PORT2_MOTOR_PINS);

    // Enable GPIO outputs
    MXC_GPIO0->outen_set = PORT0_MOTOR_PINS;
    MXC_GPIO2->outen_set = PORT2_MOTOR_PINS;

    printf("Three motor sequence started.\r\n");

    while (1)
    {
        // ============================
        // STAGE 1: ALL THREE MOTORS
        // ============================

        printf("All motors CW / CCW\r\n");

        rotate_cw_ccw(
            MOTOR1_STEP_PIN,
            MOTOR1_DIR_PIN,
            MOTOR2_STEP_PIN | MOTOR3_STEP_PIN,
            MOTOR2_DIR_PIN | MOTOR3_DIR_PIN
        );

        // ============================
        // STAGE 2: MOTOR 1 ONLY
        // ============================

        printf("Motor 1 CW / CCW\r\n");

        rotate_cw_ccw(
            MOTOR1_STEP_PIN,
            MOTOR1_DIR_PIN,
            0,
            0
        );

        // ============================
        // STAGE 3: MOTOR 2 ONLY
        // ============================

        printf("Motor 2 CW / CCW\r\n");

        rotate_cw_ccw(
            0,
            0,
            MOTOR2_STEP_PIN,
            MOTOR2_DIR_PIN
        );

        // ============================
        // STAGE 4: MOTOR 3 ONLY
        // ============================

        printf("Motor 3 CW / CCW\r\n");

        rotate_cw_ccw(
            0,
            0,
            MOTOR3_STEP_PIN,
            MOTOR3_DIR_PIN
        );

        // Repeat continuously
    }
}