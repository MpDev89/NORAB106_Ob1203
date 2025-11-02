/******************************************************************************
 * Copyright (c) 2025 Marconatale Parise.
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * You may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 *
 *****************************************************************************/
/**
 * @file gpio_dt.h
 * @brief this file handles the gpio device tree macros and definitions.
 *
 * 
 * @author Marconatale Parise
 * @date 09 June 2025
 *
 */

#ifndef __GPIO_DT_H__
#define __GPIO_DT_H__

#include "common.h"
#include <zephyr/drivers/gpio.h>
#include <zephyr/sys/util.h>
#include <zephyr/sys/printk.h>
#include <zephyr/kernel.h>
#include <zephyr/device.h>


#define INTOB_NODE          DT_ALIAS(intob)

// /* The devicetree node identifier for the "Interrupt OB1203" alias. */
#if DT_NODE_HAS_STATUS(INTOB_NODE, okay)
#define DEV_INTOB       DEVICE_DT_GET(DT_GPIO_CTLR(INTOB_NODE, gpios));
#define PIN_INTOB       DT_GPIO_PIN(INTOB_NODE, gpios)
#define FLAGS_INTOB     DT_GPIO_FLAGS(INTOB_NODE, gpios)
#define LABEL_INTOB     DT_PROP(INTOB_NODE, label)
#else
#error "Unsupported board: interrupt OB1203 devicetree alias is not defined"
#define INTOB	    ""
#define PIN_INTOB	0
#define FLAGS_INTOB	0
#endif



#endif