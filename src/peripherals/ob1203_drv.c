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
 * @file ob1203_drv.c
 * @brief OB1203 sensor driver implementation
 *
 * This implementation file provides functions to manage the OB1203 sensor using I2C protocol.
 * 
 * @author Marconatale Parise
 * @date 09 June 2025
 *
 */
#include "ob1203_drv.h"

uint8_t OB_data_error = 0;


extern int32_t ob1203_i2c_read(int16_t register_address, uint8_t *value){
    uint8_t reg_write[1] = {0};
    struct i2c_msg msg[2];

    reg_write[0] = (register_address);

	msg[0].buf = (uint8_t *)reg_write;
	msg[0].len = sizeof(reg_write);
	msg[0].flags = I2C_MSG_WRITE;

	msg[1].buf = (uint8_t *)value;
	msg[1].len = 1;
	msg[1].flags = I2C_MSG_RESTART | I2C_MSG_READ | I2C_MSG_STOP;

    if(i2c_transfer(I2C_DEV, msg, 2, OB_ADDR))
    {
        OB_data_error = OB_data_error | ERROR_OB_READ;
		LOG_OB("Fail to read register 0x%X\n", register_address);
		return -1;
	}
    else
    {
        OB_data_error = OB_data_error & (~ERROR_OB_READ);
        return 0;
    }
}

extern int32_t ob1203_i2c_read_block(int16_t register_address, uint8_t *block, uint8_t num_samples){
    uint8_t reg_write[1] = {0};
    struct i2c_msg msg[2];

    reg_write[0] = (register_address);

    msg[0].buf = (uint8_t *)reg_write;
    msg[0].len = sizeof(reg_write);
    msg[0].flags = I2C_MSG_WRITE;

    msg[1].buf = (uint8_t *)block;
    msg[1].len = num_samples;
    msg[1].flags = I2C_MSG_RESTART | I2C_MSG_READ | I2C_MSG_STOP;


    if(i2c_transfer(I2C_DEV, msg, 2, 0x53))
    {
        OB_data_error = OB_data_error | ERROR_OB_READ;
        LOG_OB("Fail to read register 0x%X\n", register_address);
        return -1;
    }
    else
    {
        OB_data_error = OB_data_error & (~ERROR_OB_READ);
    }

    return 0;
}


extern int32_t ob1203_i2c_write(int16_t register_address, uint8_t value){
    uint8_t reg_write[1];
    struct i2c_msg msg[2];
    uint8_t data[1];
    
    reg_write[0] = (register_address);
    data[0] = value;

    msg[0].buf = &reg_write;
	msg[0].len = sizeof(reg_write);
	msg[0].flags = I2C_MSG_WRITE;

	msg[1].buf = &data;
	msg[1].len = sizeof(data);
	msg[1].flags = I2C_MSG_WRITE | I2C_MSG_STOP;

    if(i2c_transfer(I2C_DEV, msg, 2, OB_ADDR))
    {
        OB_data_error = OB_data_error | ERROR_OB_WRITE;
		LOG_OB("Fail to write register 0x%X \n", register_address);
		return -1;
	}
    else
    {
        OB_data_error = OB_data_error & (~ERROR_OB_WRITE);
        return 0;
    }
}

void ob1203_i2c_getReg(uint8_t address) {

    int32_t ret;
    uint8_t reg_value = 0;
    char reg_name[20];

    if(address == 0x15){
        sprintf(reg_name, "%s", "REG_MAIN_CTRL_0");
    }else if (address == 0x2B){
        sprintf(reg_name, "%s", "REG_INT_CFG_0");
    }else if (address == 0x2D){
        sprintf(reg_name, "%s", "REG_INT_PST");
    }else if (address == 0x2C){
        sprintf(reg_name, "%s", "REG_PS_INT_CFG_1");
    }else if (address == 0x16){
        sprintf(reg_name, "%s", "REG_MAIN_CTRL_1");
    }else if (address == 0x39){
        sprintf(reg_name, "%s", "REG_FIFO_RD_PTR");
    }else if (address == 0x36){
        sprintf(reg_name, "%s", "REG_PPG_PWIDTH_RATE");
    }
    
    ret = ob1203_i2c_read(address, &reg_value);
    if (ret < 0){

        LOG_OB("Reading status register is failed with error code %i \n", ret);
        
    } else {
       
        LOG_OB("%s = 0x%X\n", reg_name, reg_value);
    }
}

uint8_t ob1203_get_error(void){
    return OB_data_error;
}