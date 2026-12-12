#include "mxc_device.h"
#include "gpio.h"
#include "mxc_delay.h"
#include "mxc_errors.h"

/* P2.24 (JH4 pin 8) drives the relay module's logic input. */
#define RELAY_PORT MXC_GPIO2
#define RELAY_PIN  MXC_GPIO_PIN_24
#define RELAY_INTERVAL_MS 10000U

#ifndef RELAY_ACTIVE_LOW
#define RELAY_ACTIVE_LOW 0
#endif

#if RELAY_ACTIVE_LOW != 0 && RELAY_ACTIVE_LOW != 1
#error "RELAY_ACTIVE_LOW must be 0 or 1"
#endif

static void relay_set(int on)
{
    if (on != RELAY_ACTIVE_LOW) {
        MXC_GPIO_OutSet(RELAY_PORT, RELAY_PIN);
    } else {
        MXC_GPIO_OutClr(RELAY_PORT, RELAY_PIN);
    }
}

int main(void)
{
    const mxc_gpio_cfg_t relay = {
        .port = RELAY_PORT,
        .mask = RELAY_PIN,
        .func = MXC_GPIO_FUNC_IN,
        .pad = MXC_GPIO_PAD_NONE,
        .vssel = MXC_GPIO_VSSEL_VDDIOH,
        .drvstr = MXC_GPIO_DRVSTR_0
    };

    if (MXC_GPIO_Config(&relay) == E_NO_ERROR) {
        /* Set the inactive level before enabling the output driver. */
        relay_set(0);
        RELAY_PORT->outen_set = RELAY_PIN;

        for (;;) {
            relay_set(1);
            MXC_Delay(MXC_DELAY_MSEC(RELAY_INTERVAL_MS));
            relay_set(0);
            MXC_Delay(MXC_DELAY_MSEC(RELAY_INTERVAL_MS));
        }
    }

    for (;;) {
        __WFI();
    }
}
