/******************************************************************************
 *
 * Copyright (c) 2025 Marconatale Parise. All rights reserved.
 *
 * This file is part of proprietary software. Unauthorized copying, distribution,
 * or modification of this file, via any medium, is strictly prohibited without
 * prior written permission from the copyright holder.
 *
 *****************************************************************************/
/**
 * @file peripheral.h
 * @brief this file contain the functions prototype to link the peripher to functionalities
 *
 * The following functions will be implemented:
 * - peripheral_init() to initialize the peripherals
 * - reset_interrupt_ob1203() to reset the OB1203 interrupt status
 * - get_status_interrupt_ob1203() to get the OB1203 interrupt status
 * 
 * 
 * @author Marconatale Parise
 * @date 09 June 2025
 *
 */

#ifndef __PERIPHERAL_H__
#define __PERIPHERAL_H__

#include "common.h"
#include "gpio_abstract.h"
#include "ob1203_drv.h"


// defined the channels for peripherals
#define INTOB_ch        0


/**
 * @brief Initialize peripherals
 *
 * Initialize peripherals to asserve the functionalities of the system. 
 *
 * NO parameters are required for this function.
 *
 * @return void
 */
void peripheral_init();

/**
 * @brief Reset OB1203 interrupt
 *
 * Reset OB1203 interrupt status to false. 
 * 
 * No parameters are required for this function.
 *
 * @return void
 */
void reset_interrupt_ob1203();

/**
 * @brief Get OB1203 interrupt status
 *
 * Get the status of the OB1203 interrupt.
 *
 * @return bool true if interrupt is active, false otherwise
 */
bool get_status_interrupt_ob1203();

#endif /* __PERIPHERAL_H__ */