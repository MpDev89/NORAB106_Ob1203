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
 * @file main.c
 * @brief main function to initialize peripherals and handle OB1203 interrupts
 *
 * This file contains the main function that initializes the peripherals and
 * handles the OB1203 interrupts. It continuously checks for interrupts from
 * the OB1203 sensor and processes the data accordingly.
 * 
 * @author Marconatale Parise
 * @date 09 June 2025
 *
 */
#include "common.h"
#include "peripheral.h"
#include "oximeter.h"


void main(void){

	peripheral_init();
	ob1203_spo2_init();
	
	while (1){
		if(get_status_interrupt_ob1203()){
			handleOB1203Interrupt();
			ob1203_spo2_main();
			reset_interrupt_ob1203();
		}
	}	

}