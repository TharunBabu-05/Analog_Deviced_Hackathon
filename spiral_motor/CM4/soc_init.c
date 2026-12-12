/**
 * Configuration for MAX32690-TQFN.
 *
 * This file was generated using Analog Devices CodeFusion Studio.
 * https://github.com/analogdevicesinc/codefusion-studio
 *
 * Generated at: 2026-11-12T04:19:09.383Z *
 * SPDX-License-Identifier: Apache-2.0
 * Copyright (c) 2026 Analog Devices, Inc.
 */


#include <gpio.h>
#include <mxc_device.h>
#include <mxc_sys.h>
#include <stddef.h>
#include "soc_init.h"

int PinInit(void) {
  /* Pin configuration in default state. */

  MXC_GPIO_SetConfigLock(MXC_GPIO_CONFIG_LOCKED);

  return E_NO_ERROR;
}

int PeripheralInit(void) {
  int result = E_NO_ERROR;


  return result;
}
