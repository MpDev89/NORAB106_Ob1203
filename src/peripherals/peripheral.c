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
 * @file peripheral.c
 * @brief peripheral function declaration linked to functionalities
 *
 * This implementation file provides function to set up the peripheral pins based on the 
 * functionalities required by the system.
 * 
 * @author Marconatale Parise
 * @date 09 June 2025
 *
 */
#include "peripheral.h"


extern Gpio_t gpio_a[NUM_GPIO_PERIP]; // array of gpio peripheral


/***********************************************************
 Function Definitions
***********************************************************/
void peripheral_init() {
  gpio_enable(gpio_a, INTOB_ch, true); // Enable the GPIO for the OB1203 interrupt
  gpio_enable_interrupt(gpio_a, INTOB_ch, true); // Enable the GPIO interrupt for the OB1203 sensor
  gpio_init(gpio_a, INTOB_ch, NUM_GPIO_PERIP); // Initialize the GPIO peripheral
  gpio_configure(gpio_a, INTOB_ch, NUM_GPIO_PERIP); // Configure the GPIO pin for the OB1203 interrupt
  gpio_configure_interrupt(gpio_a, INTOB_ch, NUM_GPIO_PERIP); // Configure the GPIO interrupt for the OB1203 sensor
  i2c_init(); // Initialize the I2C peripheral for communication with the OB1203 sensor
  LOG("Peripheral initialized successfully.\n"); // Print a message indicating successful initialization
}

void reset_interrupt_ob1203(){
	reset_gpio_interrupt(gpio_a, INTOB_ch); // Reset the GPIO interrupt status for the OB1203 sensor
}

bool get_status_interrupt_ob1203(){
	get_gpio_interrupt_status(gpio_a, INTOB_ch); // Get the GPIO interrupt status for the OB1203 sensor
}



