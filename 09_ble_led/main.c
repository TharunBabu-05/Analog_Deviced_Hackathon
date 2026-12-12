/*************************************************************************************************/
/*!
 * @file    main.c
 * @brief   Control D1 (red) and D2 (green) from a phone over Bluetooth LE.
 *
 *          Based on the MSDK BLE_periph example. Advertises as "MAX-LED".
 *          Write text commands to the data characteristic
 *          E0262760-08C2-11E1-9073-0E8AC72E0001 (e.g. "red on", "both off",
 *          "status"); replies come back as notifications on the same
 *          characteristic.
 *
 *  Copyright (c) 2013-2019 Arm Ltd. All Rights Reserved.
 *
 *  Copyright (c) 2019 Packetcraft, Inc.
 *
 *  Portions Copyright (c) 2022-2023 Analog Devices, Inc.
 *
 *  Licensed under the Apache License, Version 2.0 (the "License");
 *  you may not use this file except in compliance with the License.
 *  You may obtain a copy of the License at
 *
 *      http://www.apache.org/licenses/LICENSE-2.0
 *
 *  Unless required by applicable law or agreed to in writing, software
 *  distributed under the License is distributed on an "AS IS" BASIS,
 *  WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 *  See the License for the specific language governing permissions and
 *  limitations under the License.
 */
/*************************************************************************************************/

#include <stdio.h>
#include <string.h>
#include <ctype.h>
#include <stdbool.h>

#include "led.h"
#include "pal_led.h"

#include "wsf_types.h"
#include "wsf_trace.h"
#include "wsf_bufio.h"
#include "wsf_msg.h"
#include "wsf_assert.h"
#include "wsf_buf.h"
#include "wsf_heap.h"
#include "wsf_cs.h"
#include "wsf_timer.h"
#include "wsf_os.h"

#include "sec_api.h"
#include "hci_handler.h"
#include "dm_handler.h"
#include "l2c_handler.h"
#include "att_handler.h"
#include "smp_handler.h"
#include "l2c_api.h"
#include "att_api.h"
#include "smp_api.h"
#include "app_api.h"
#include "hci_core.h"
#include "app_terminal.h"

#if defined(HCI_TR_EXACTLE) && (HCI_TR_EXACTLE == 1)
#include "ll_init_api.h"
#endif

#include "pal_bb.h"
#include "pal_cfg.h"

#include "periph_api.h"
#include "app_ui.h"

/**************************************************************************************************
  Macros
**************************************************************************************************/

/*! \brief UART TX buffer size */
#define PLATFORM_UART_TERMINAL_BUFFER_SIZE 2048U

/**************************************************************************************************
  Global Variables
**************************************************************************************************/

/*! \brief  Pool runtime configuration. */
static wsfBufPoolDesc_t mainPoolDesc[] = { { 16, 8 }, { 32, 4 }, { 192, 8 }, { 256, 8 } };

#if defined(HCI_TR_EXACTLE) && (HCI_TR_EXACTLE == 1)
static LlRtCfg_t mainLlRtCfg;
#endif

/**************************************************************************************************
  Functions
**************************************************************************************************/

/*! \brief  Stack initialization for app. */
extern void StackInitPeriph(void);

/*************************************************************************************************/
/*!
 *  \brief  RX data received callback.
 *
 *  \param  data     Pointer to received data.
 *  \param  len      Number of bytes received.
 */
/*************************************************************************************************/
/* Board LED indexes (Libraries/Boards/MAX32690/EvKit_V1/Source/board.c) */
#define APP_LED_RED   0 /* D1, P0.14 */
#define APP_LED_GREEN 1 /* D2, P2.12 */
#define APP_LED_COUNT 2

#define APP_LED_MASK_ALL ((1 << APP_LED_RED) | (1 << APP_LED_GREEN))

static const char *const ledNames[APP_LED_COUNT] = { "D1 red", "D2 green" };
static bool ledState[APP_LED_COUNT];

static void ledWrite(int idx, bool on)
{
    ledState[idx] = on;
    if (on) {
        LED_On(idx);
    } else {
        LED_Off(idx);
    }
}

/* Send a text reply to the phone (needs notifications enabled) and log it */
static void reply(const char *text)
{
    printf("  -> %s\n", text);

    if (!PeriphTXData((uint8_t *)text, (uint16_t)strlen(text))) {
        printf("  (reply not sent: enable notifications in the phone app)\n");
    }
}

static void replyStatus(void)
{
    char buf[48];

    snprintf(buf, sizeof(buf), "red %s, green %s", ledState[APP_LED_RED] ? "ON" : "OFF",
             ledState[APP_LED_GREEN] ? "ON" : "OFF");
    reply(buf);
}

/* "red" / "green" / "both" (also d1 / d2 / all) -> LED bit mask, 0 if unknown */
static int parseTarget(const char *word)
{
    if (!strcmp(word, "red") || !strcmp(word, "d1")) {
        return 1 << APP_LED_RED;
    }
    if (!strcmp(word, "green") || !strcmp(word, "d2")) {
        return 1 << APP_LED_GREEN;
    }
    if (!strcmp(word, "both") || !strcmp(word, "all")) {
        return APP_LED_MASK_ALL;
    }
    return 0;
}

/*
 * Commands (case-insensitive, words in either order):
 *   red on | red off | green on | green off | both on | both off
 *   toggle red | toggle green | toggle both
 *   status | help
 * Single-character shortcuts, handy as buttons in a phone app:
 *   R / r = red on / off, G / g = green on / off, B / b = both on / off
 */
static void handleCommand(char *cmd)
{
    char *words[3] = { NULL };
    int nWords = 0;
    int mask = 0;
    int action = -1; /* 0 = off, 1 = on, 2 = toggle */

    /* Single-character shortcuts (case matters) */
    if (strlen(cmd) == 1 && strchr("RrGgBb", cmd[0])) {
        mask = (cmd[0] == 'R' || cmd[0] == 'r') ? (1 << APP_LED_RED) :
               (cmd[0] == 'G' || cmd[0] == 'g') ? (1 << APP_LED_GREEN) :
                                                  APP_LED_MASK_ALL;
        action = isupper((unsigned char)cmd[0]) ? 1 : 0;
    } else {
        for (char *p = cmd; *p; p++) {
            *p = (char)tolower((unsigned char)*p);
        }

        for (char *w = strtok(cmd, " ,"); w && nWords < 3; w = strtok(NULL, " ,")) {
            words[nWords++] = w;
        }

        for (int i = 0; i < nWords; i++) {
            if (!strcmp(words[i], "on")) {
                action = 1;
            } else if (!strcmp(words[i], "off")) {
                action = 0;
            } else if (!strcmp(words[i], "toggle")) {
                action = 2;
            } else if (!strcmp(words[i], "status")) {
                replyStatus();
                return;
            } else if (!strcmp(words[i], "help")) {
                reply("red/green/both on|off|toggle, status, R r G g B b");
                return;
            } else {
                mask |= parseTarget(words[i]);
            }
        }
    }

    if (mask == 0 || action < 0) {
        reply("? try: red on, both off, status, help");
        return;
    }

    for (int i = 0; i < APP_LED_COUNT; i++) {
        if (mask & (1 << i)) {
            ledWrite(i, action == 2 ? !ledState[i] : action == 1);
            printf("  %s -> %s\n", ledNames[i], ledState[i] ? "ON" : "OFF");
        }
    }

    replyStatus();
}

/* Called by the BLE stack when the phone writes to the data characteristic */
static void appRxCallback(uint8_t *data, uint16_t len)
{
    char cmd[64];
    uint16_t n = 0;

    /* Copy as text, dropping the CR/LF some apps append */
    for (uint16_t i = 0; i < len && n < sizeof(cmd) - 1; i++) {
        if (data[i] != '\r' && data[i] != '\n' && data[i] != '\0') {
            cmd[n++] = (char)data[i];
        }
    }
    cmd[n] = '\0';

    printf("Phone sent: \"%s\"\n", cmd);
    handleCommand(cmd);
}

/*************************************************************************************************/
/*!
 *  \brief  Initialize WSF.
 *
 *  \return None.
 */
/*************************************************************************************************/
static void mainWsfInit(void)
{
#if defined(HCI_TR_EXACTLE) && (HCI_TR_EXACTLE == 1)
    /* Configurations must be persistent. */
    static BbRtCfg_t mainBbRtCfg;

    PalBbLoadCfg((PalBbCfg_t *)&mainBbRtCfg);
    LlGetDefaultRunTimeCfg(&mainLlRtCfg);
    PalCfgLoadData(PAL_CFG_ID_LL_PARAM, &mainLlRtCfg.maxAdvSets, sizeof(LlRtCfg_t) - 9);
#endif

    uint32_t memUsed;
    WsfCsEnter();
    WsfHeapAlloc(PLATFORM_UART_TERMINAL_BUFFER_SIZE);
    WsfBufIoUartInit(WsfHeapGetFreeStartAddress(), PLATFORM_UART_TERMINAL_BUFFER_SIZE);
    WsfCsExit();

#if defined(HCI_TR_EXACTLE) && (HCI_TR_EXACTLE == 1)
    /* +12 for message headroom, + 2 event header, +255 maximum parameter length. */
    const uint16_t maxRptBufSize = 12 + 2 + 255;

    /* +12 for message headroom, +4 for header. */
    const uint16_t aclBufSize = 12 + mainLlRtCfg.maxAclLen + 4 + BB_DATA_PDU_TAILROOM;

    /* Adjust buffer allocation based on platform configuration. */
    mainPoolDesc[2].len = maxRptBufSize;
    mainPoolDesc[2].num = mainLlRtCfg.maxAdvReports;
    mainPoolDesc[3].len = aclBufSize;
    mainPoolDesc[3].num = mainLlRtCfg.numTxBufs + mainLlRtCfg.numRxBufs;
#endif

    const uint8_t numPools = sizeof(mainPoolDesc) / sizeof(mainPoolDesc[0]);

    /* Initial buffer configuration. */
    WsfCsEnter();
    memUsed = WsfBufCalcSize(numPools, mainPoolDesc);
    WsfHeapAlloc(memUsed);
    WsfBufInit(numPools, mainPoolDesc);
    WsfCsExit();

    WsfOsInit();
    WsfTimerInit();

    AppTerminalInit();

#if defined(HCI_TR_EXACTLE) && (HCI_TR_EXACTLE == 1)
    uint32_t llmemUsed;

    /* Calculate how much memory we will need for the LL initialization */
    WsfCsEnter();

    LlInitRtCfg_t llCfg = {
        .pBbRtCfg = &mainBbRtCfg,
        .wlSizeCfg = 4,
        .rlSizeCfg = 4,
        .plSizeCfg = 4,
        .pLlRtCfg = &mainLlRtCfg,
        /* Not significant yet, only being used for memory size requirement calculation. */
        .pFreeMem = WsfHeapGetFreeStartAddress(),
        /* Not significant yet, only being used for memory size requirement calculation. */
        .freeMemAvail = WsfHeapCountAvailable()
    };

    llmemUsed = LlInitSetRtCfg(&llCfg);

    /* Allocate the memory */
    WsfHeapAlloc(llmemUsed);

    /* Set the free memory pointers */
    llCfg.pFreeMem = WsfHeapGetFreeStartAddress();
    llCfg.freeMemAvail = WsfHeapCountAvailable();

    /* Run the initialization with properly set the free memory pointers */
    if (llmemUsed != LlInitControllerInit(&llCfg)) {
        WSF_ASSERT(0);
    }

    WsfCsExit();

    bdAddr_t bdAddr;
    PalCfgLoadData(PAL_CFG_ID_BD_ADDR, bdAddr, sizeof(bdAddr_t));
    LlSetBdAddr((uint8_t *)&bdAddr);
#endif

#if (WSF_TOKEN_ENABLED == TRUE) || (WSF_TRACE_ENABLED == TRUE)
    WsfTraceRegisterHandler(WsfBufIoWrite);
    WsfTraceEnable(TRUE);
#endif

    StackInitPeriph();
    PeriphStart();

    PeriphRegisterRXCallback(appRxCallback);
}

/*************************************************************************************************/
/*!
*  \fn     main
*
*  \brief  Entry point for demo software.
*
*  \param  None.
*
*  \return None.
*/
/*************************************************************************************************/
int main(void)
{
    /*
     * The BLE platform layer uses D1/D2 as "error" and "CPU active"
     * indicators. Switch that off so the LEDs belong to the phone.
     */
    PalLedDeInit();
    for (int i = 0; i < APP_LED_COUNT; i++) {
        ledWrite(i, false);
    }

    printf("\nMAX32690 BLE LED control\n");
    printf("Advertising as \"MAX-LED\". Connect with nRF Connect and write\n");
    printf("text to characteristic E0262760-08C2-11E1-9073-0E8AC72E0001\n\n");

    mainWsfInit();

    while (1) {
        /* Run the WSF OS */
        wsfOsDispatcher();

        if (!WsfOsActive()) {
            /* No WSF tasks are active, optionally sleep */
        }
    }

    return 0;
}
