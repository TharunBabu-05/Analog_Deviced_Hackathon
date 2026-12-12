/*************************************************************************************************/
/*!
 * @file    main.c
 * @brief   Dino game on the TFT, playable from a phone over Bluetooth LE.
 *
 *          Based on 09_ble_led (MSDK BLE_periph example). Advertises as
 *          "MAX-DINO". Writing "J" to the data characteristic
 *          E0262760-08C2-11E1-9073-0E8AC72E0001 makes the dino jump (SW2
 *          still works too). Game events come back as notifications on
 *          the same characteristic. The game itself is in dino_game.c.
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

#include "pal_led.h"
#include "pal_rtc.h"

#include "dino_game.h"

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
/* Send a text message to the phone (needs notifications enabled) and log it */
static void reply(const char *text)
{
    printf("  -> %s\n", text);

    if (!PeriphTXData((uint8_t *)text, (uint16_t)strlen(text))) {
        printf("  (not sent: enable notifications in the phone app)\n");
    }
}

/* Called by dino_game.c on game events (start, game over) */
void DinoNotify(const char *msg)
{
    reply(msg);
}

/*
 * Commands (case-insensitive):
 *   J, jump, space, 1, start  -> jump (also starts / restarts the game)
 *   status                    -> game state and score
 *   help                      -> list commands
 */
static void handleCommand(char *cmd)
{
    char buf[48];

    for (char *p = cmd; *p; p++) {
        *p = (char)tolower((unsigned char)*p);
    }

    if (!strcmp(cmd, "j") || !strcmp(cmd, "jump") || !strcmp(cmd, " ") ||
        !strcmp(cmd, "1") || !strcmp(cmd, "start")) {
        DinoRequestJump();
        printf("  jump!\n");  /* no reply: keeps the radio free while playing */
    } else if (!strcmp(cmd, "status")) {
        snprintf(buf, sizeof(buf), "%s, score %u", DinoGetState(),
                 (unsigned)DinoGetScore());
        reply(buf);
    } else if (!strcmp(cmd, "help")) {
        reply("J = jump/start, status, help");
    } else {
        reply("? send J to jump, or help");
    }
}

/* Called by the BLE stack when the phone writes to the data characteristic */
static void appRxCallback(uint8_t *data, uint16_t len)
{
    char cmd[32];
    uint16_t n = 0;

    /* Copy as text, dropping the CR/LF some apps append */
    for (uint16_t i = 0; i < len && n < sizeof(cmd) - 1; i++) {
        if (data[i] != '\r' && data[i] != '\n' && data[i] != '\0') {
            cmd[n++] = (char)data[i];
        }
    }
    cmd[n] = '\0';

    /* An empty write (e.g. a lone newline) also counts as a jump */
    if (n == 0) {
        strcpy(cmd, "j");
    }

    printf("Phone sent: \"%s\"\n", cmd);
    handleCommand(cmd);
}

/*
 * Game frame timer. The BLE stack runs everything from one loop
 * (wsfOsDispatcher), so the game runs as one more WSF event handler,
 * woken by a WSF timer every DINO_FRAME_MS.
 */
#define GAME_TICK_EVT 1

static wsfTimer_t gameTimer;

static void gameHandler(wsfEventMask_t event, wsfMsgHdr_t *pMsg)
{
    if (pMsg != NULL && pMsg->event == GAME_TICK_EVT) {
        uint32_t start = PalRtcCounterGet();
        uint32_t spent_ms;

        DinoTick();

        /* Keep a steady frame rate: subtract the time the frame took */
        spent_ms = (uint32_t)(((uint64_t)(PalRtcCounterGet() - start) * 1000U) >> 15);
        WsfTimerStartMs(&gameTimer,
                        spent_ms < DINO_FRAME_MS ? DINO_FRAME_MS - spent_ms : 1);
    }
}

static void gameStart(void)
{
    gameTimer.handlerId = WsfOsSetNextHandler(gameHandler);
    gameTimer.msg.event = GAME_TICK_EVT;
    WsfTimerStartMs(&gameTimer, DINO_FRAME_MS);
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

    printf("\nMAX32690 BLE dino game\n");
    printf("Advertising as \"MAX-DINO\". Connect with nRF Connect, enable\n");
    printf("notifications and write \"J\" to characteristic\n");
    printf("E0262760-08C2-11E1-9073-0E8AC72E0001 to jump\n\n");

    DinoInit();
    mainWsfInit();
    gameStart();

    while (1) {
        /* Run the WSF OS */
        wsfOsDispatcher();

        if (!WsfOsActive()) {
            /* No WSF tasks are active, optionally sleep */
        }
    }

    return 0;
}
