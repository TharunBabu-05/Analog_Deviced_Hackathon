/* MAX32690 EvKit_V1: three TMC2209 step/dir axes over UART2.
 * Commands: MOVE X|Y|Z|ALL CW|CCW <pulses> <low_us>, STOP, PING, STATUS.
 * One MOVE at a time; STOP is checked between pulses.
 */
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <ctype.h>

#include "mxc_device.h"
#include "gpio.h"
#include "mxc_delay.h"
#include "uart.h"

/* Retained from your verified working firmware. */
#define X_STEP MXC_GPIO_PIN_8   /* P0.8  -> shield X.STEP (D2) */
#define X_DIR  MXC_GPIO_PIN_9   /* P0.9  -> shield X.DIR  (D5) */
#define Y_STEP MXC_GPIO_PIN_28  /* P2.28 -> shield Y.STEP (D3) */
#define Y_DIR  MXC_GPIO_PIN_29  /* P2.29 -> shield Y.DIR  (D6) */
#define Z_STEP MXC_GPIO_PIN_26  /* P2.26 -> shield Z.STEP (D4) */
#define Z_DIR  MXC_GPIO_PIN_27  /* P2.27 -> shield Z.DIR  (D7) */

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
        } else if (c == 8 || c == 127) {
            if (rxlen) rxlen--;
        } else if (!rx_overflow) {
            if (rxlen < sizeof(rxbuf) - 1) rxbuf[rxlen++] = (char)c;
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
    send_text("MAX32690 3-AXIS READY\r\n");
    while (1) poll_uart(0);
}
