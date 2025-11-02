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
 * @file ob1203_drv.h
* @brief this file contain a clean interface based on Zephyr I2C functions and create an abstract interface 
 * to manage ob1203 sensor using i2c protocol.
 *
 * The following functions will be implemented:
 * - ob1203_i2c_read() to read a single byte from a specific register address
 * - ob1203_i2c_read_block() to read a block of data from a specific register address
 * - ob1203_i2c_write() to write a single byte to a specific register address
 * - ob1203_i2c_getReg() to print the content of a register at the specified address
 * - ob1203_get_error() to get the current error status of the OB1203 sensor
 * 
 * @author Marconatale Parise
 * @date 09 June 2025
 *
 */

#ifndef _OB1203_DRV_H__
#define _OB1203_DRV_H__


#include "common.h"
#include "i2c_dt.h"

#define OB_ADDR 0x53
extern uint8_t OB_data_error;


/**
 * @brief Read a single byte from a specific register address
 *
 * Reads a single byte from the specified register address of the OB1203 sensor.
 *
 * @param register_address 16-bit value that indicates the register address to read from
 * @param value Pointer to a variable where the read value will be stored
 * 
 *
 * @return int32_t Returns 0 on success, or a negative error code on failure.
 */
extern int32_t ob1203_i2c_read(int16_t register_address, uint8_t *value);

/**
 * @brief Read a block of data from a specific register address
 *
 * Reads a block of data from the specified register address of the OB1203 sensor.
 *
 * @param register_address 16-bit value that indicates the register address to read from
 * @param block Pointer to a buffer where the read data will be stored
 * @param num_samples Number of bytes to read from the register
 *
 * @return int32_t Returns 0 on success, or a negative error code on failure.
 */
extern int32_t ob1203_i2c_read_block(int16_t register_address, uint8_t *block, uint8_t num_samples);

/**
 * @brief Write a single byte to a specific register address
 *
 * Writes a single byte to the specified register address of the OB1203 sensor.
 *
 * @param register_address 16-bit value that indicates the register address to write to
 * @param value 8-bit value to write to the specified register
 *
 * @return int32_t Returns 0 on success, or a negative error code on failure.
 */
extern int32_t ob1203_i2c_write(int16_t register_address, uint8_t value);

/**
 * @brief Print the content of a register at the specified address
 *
 * This function reads the value of a register at the specified address and prints its name and value.
 *
 * @param address 8-bit value that indicates the register address to read from
 *
 * @return void
 */
void ob1203_i2c_getReg(uint8_t address);

/**
 * @brief Get the current error status of the OB1203 sensor
 *
 * This function returns the current error status of the OB1203 sensor.
 * The error status is a bitmask indicating various error conditions.
 *
 * @return uint8_t Returns the current error status of the OB1203 sensor.
 */
uint8_t ob1203_get_error(void);

#endif