/***********************************************************************************************************************
 * DISCLAIMER
 * This software is supplied by Renesas Electronics Corporation and is only intended for use with Renesas products. No
 * other uses are authorized. This software is owned by Renesas Electronics Corporation and is protected under all
 * applicable laws, including copyright laws.
 * THIS SOFTWARE IS PROVIDED "AS IS" AND RENESAS MAKES NO WARRANTIES REGARDING
 * THIS SOFTWARE, WHETHER EXPRESS, IMPLIED OR STATUTORY, INCLUDING BUT NOT LIMITED TO WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NON-INFRINGEMENT. ALL SUCH WARRANTIES ARE EXPRESSLY DISCLAIMED. TO THE MAXIMUM
 * EXTENT PERMITTED NOT PROHIBITED BY LAW, NEITHER RENESAS ELECTRONICS CORPORATION NOR ANY OF ITS AFFILIATED COMPANIES
 * SHALL BE LIABLE FOR ANY DIRECT, INDIRECT, SPECIAL, INCIDENTAL OR CONSEQUENTIAL DAMAGES FOR ANY REASON RELATED TO THIS
 * SOFTWARE, EVEN IF RENESAS OR ITS AFFILIATES HAVE BEEN ADVISED OF THE POSSIBILITY OF SUCH DAMAGES.
 * Renesas reserves the right, without notice, to make changes to this software and to discontinue the availability of
 * this software. By using this software, you agree to the additional terms and conditions found by accessing the
 * following link:
 * http://www.renesas.com/disclaimer
 *
 * Copyright (C) 2021 Renesas Electronics Corporation. All rights reserved.
 * @copyright (c) 2025 Marconatale Parise.  All rights reserved.
 *
 ************************************************************************************************************************
 * This code was created by Dan Allen, 2020, Renesas Electronics America. It is intended for demonstration purposes only, not
 * for production. No performance or suitability for any purpose including medical devices is guaranteed or claimed. For
 * questions and inquiries visit Renesas.com
 **********************************************************************************************************************
 ************************************************************************************************************************
 * This code includes modifications by Marconatale Parise, 2025. They include i2c read and write functions based on the
 * hardware abstraction layer of the target platform, as well as additional functions to manage the OB1203 sensor. 
 **********************************************************************************************************************/

#include <stdio.h>
#include <stddef.h>
#include "OB1203.h"
//#include "i2c.h"
#include "oximeter.h"
//#include "uart_utils.h"
//#include "user_periph_setup.h"

#undef PRINT_ob1203_i2c_write
#undef PRINT_ob1203_i2c_read
#undef ob1203_i2c_readBACK

#if 0
uint8_t i2c_addr;
MD_STATUS i2c_error;

uint8_t ready;
volatile uint8_t send_stop;
volatile uint8_t busy;
static void callback(void);
#endif
#ifndef LEAN_OB1203

uint8_t osc_trim;
uint8_t ls_res;
uint8_t ls_rate;
uint8_t ls_gain;
uint32_t ls_thres_hi;
uint32_t ls_thres_lo;
uint8_t ls_sai;
uint8_t ls_mode;
uint8_t ls_en;
uint8_t ls_int_sel;
uint8_t ls_var_mode;
uint8_t ps_sai_en;
uint8_t temp_en;
uint8_t ls_persist;
uint8_t ps_persist;
uint8_t ppg_pow_save;
uint8_t led_flip;
uint8_t ch1_can_ana;
uint8_t ch2_can_ana;
uint8_t ppg_LED_settling;
uint8_t ppg_ALC_track;
uint8_t ps_pulses;
uint8_t ps_pwidth;
uint8_t ps_rate;
uint8_t ps_logic_mode;
uint16_t ps_digital_can;

uint8_t ps_avg_en;
uint8_t ps_hys_level;
uint8_t ls_int_en;
uint8_t fifo_rollover_en;
uint8_t fifo_afull_advance_warning;
uint8_t bio_trim;
uint8_t led_trim;
uint8_t diff;
uint8_t alc;
uint8_t sig_out;
#endif
uint16_t ps_thres_hi;
uint16_t ps_thres_lo;
uint8_t ppg_avg;
uint8_t ppg_pwidth;
uint8_t ppg_freq;
uint8_t ppg_rate;
uint8_t ppg_ps_mode;
uint8_t ppg_ps_en;
uint8_t ps_can_ana;
uint8_t afull_int_en;
uint8_t ppg_int_en;
uint8_t ps_int_en;
uint16_t ps_current;
uint16_t ir_current;
uint16_t r_current;
uint8_t ppg_ps_gain;
uint8_t writePointer;
uint8_t readPointer;
uint8_t fifoOverflow;
uint8_t led1_trim;
uint8_t led2_trim;
uint8_t led1_orig_trim;
uint8_t led2_orig_trim;
uint8_t target_change;
uint8_t ppg_gain_change = 0;
uint32_t target_counts[2];
volatile uint8_t ir_in_range;
volatile uint8_t r_in_range;
volatile uint8_t prev_in_range;
volatile uint8_t update_fifo_mode;
volatile uint8_t update_current;
uint16_t in_range[2] =
{ 0, 0 };



void reset(void) 
{
	static int dont_do = 0;
	uint8_t reg_data;
	if (dont_do == 0){
		LOG("Skipping first reset\n\r");
		dont_do = 1;
		return;
	}
	reg_data = SW_RESET_OB;
	ob1203_i2c_write(REG_MAIN_CTRL_0, reg_data); //send POR code
	LOG("Sent reset\n\r");
	// Wait 50ms for OB1203 to reset
	k_msleep(50);
}

uint16_t get_status(void)
{
	uint8_t reg0_sts;
	uint8_t reg1_sts;

	ob1203_i2c_read(REG_STATUS_0, &reg0_sts);
	ob1203_i2c_read(REG_STATUS_1, &reg1_sts);

	return (reg0_sts << 8 | reg1_sts);
}

#ifndef LEAN_OB1203
uint8_t dataIsNew(void) 
{
	int status_reg_vals;
	status_reg_vals = get_status();
	return ((status_reg_vals & 0x0100) >> 8) || (status_reg_vals & 0x0091);
}

uint8_t lsIsNew(void) 
{
	int status_reg_vals;
	status_reg_vals = get_status();
	return ((status_reg_vals & 0x0100) >> 8);
}
uint8_t psIsNew(void)
{
    int status_reg_vals;
    status_reg_vals = get_status();
    return (status_reg_vals & 0x0001);
}


uint8_t tempIsNew(void)
{
    int status_reg_vals;
    status_reg_vals = get_status();
    return (status_reg_vals & 0x0080);
}


uint8_t bioIsNew(void)
{
    int status_reg_vals;
    status_reg_vals = get_status();
    return (status_reg_vals & 0x0010);
}


void setOscTrim(void)
{
    uint8_t writeData[1];
    writeData[0] = osc_trim;
	ob1203_i2c_write(REG_OSC_TRIM,writeData[0]);
}
#endif


void setMainConfig(void)
{
	uint8_t writeData[2];
#ifdef LEAN_OB1203
	writeData[0] = LS_SAI_ON | ALS_MODE | LS_OFF; //MAIN_CTRL_0
	writeData[1] = TEMP_OFF | PS_SAI_OFF | ppg_ps_mode | ppg_ps_en; //MAIN_CTRL_1
#else
	writeData[0] = ls_sai | ls_mode | ls_en; //MAIN_CTRL_0
	writeData[1] = temp_en | ps_sai_en | ppg_ps_mode | ppg_ps_en; //MAIN_CTRL_1
#endif
	if(DEBUG_OB)ob1203_i2c_getReg(REG_MAIN_CTRL_0);
	if(DEBUG_OB)ob1203_i2c_getReg(REG_MAIN_CTRL_1);
	ob1203_i2c_write(REG_MAIN_CTRL_0, writeData[0]);
	ob1203_i2c_write(REG_MAIN_CTRL_1, writeData[1]);
	if(DEBUG_OB)ob1203_i2c_getReg(REG_MAIN_CTRL_0);
	if(DEBUG_OB)ob1203_i2c_getReg(REG_MAIN_CTRL_1);
}



void setIntConfig(void)
{
	uint8_t writeData[3];
#ifdef LEAN_OB1203
	writeData[0] = LS_INT_SEL_W | LS_THRES_INT_MODE | LS_INT_OFF;
	writeData[1] = afull_int_en | ppg_int_en | PS_INT_READ_CLEARS | ps_int_en;
	writeData[2] = LS_PERSIST(2) | PS_PERSIST(2);
#else
	writeData[0] = ls_int_sel | ls_var_mode | ls_int_en;
	writeData[1] = afull_int_en | ppg_int_en | ps_logic_mode | ps_int_en;
	writeData[2] = ls_persist | ps_persist;
#endif
	if(DEBUG_OB)ob1203_i2c_getReg(REG_INT_CFG_0);
	if(DEBUG_OB)ob1203_i2c_getReg(REG_PS_INT_CFG_1);
	if(DEBUG_OB)ob1203_i2c_getReg(REG_INT_PST);
	ob1203_i2c_write(REG_INT_CFG_0, writeData[0]);
	ob1203_i2c_write(REG_PS_INT_CFG_1, writeData[1]);
	ob1203_i2c_write(REG_INT_PST, writeData[2]);
	if(DEBUG_OB)ob1203_i2c_getReg(REG_INT_CFG_0);
	if(DEBUG_OB)ob1203_i2c_getReg(REG_PS_INT_CFG_1);
	if(DEBUG_OB)ob1203_i2c_getReg(REG_INT_PST);
}

#ifndef LEAN_OB1203
void setLSthresh(void)
{
    uint8_t writeData[6];
    writeData[0] = (uint8_t) (ls_thres_hi & 0x000000FF);
    writeData[1] = (uint8_t) ((ls_thres_hi & 0x0000FF00)>>8);
    writeData[2] = (uint8_t) ((ls_thres_hi & 0x00FF0000)>>16);
    writeData[3] = (uint8_t) (ls_thres_lo & 0x000000FF);
    writeData[4] = (uint8_t) ((ls_thres_lo & 0x0000FF00)>>8);
    writeData[5] = (uint8_t) ((ls_thres_lo & 0x00FF0000)>>16);
	ob1203_i2c_write(REG_LS_THRES_HI, writeData[0]);
	ob1203_i2c_write(REG_LS_THRES_HI + 1, writeData[1]);
	ob1203_i2c_write(REG_LS_THRES_HI + 2, writeData[2]);
	ob1203_i2c_write(REG_LS_THRES_LO, writeData[3]);
	ob1203_i2c_write(REG_LS_THRES_LO + 1, writeData[4]);
	ob1203_i2c_write(REG_LS_THRES_LO + 2, writeData[5]);
}
#endif

void setPSthresh(void)
{
	uint8_t writeData[4];
	writeData[0] = (uint8_t) (ps_thres_hi & 0x000FF);
	writeData[1] = (uint8_t) ((ps_thres_hi & 0xFF00) >> 8);
	writeData[2] = (uint8_t) (ps_thres_lo & 0x000FF);
	writeData[3] = (uint8_t) ((ps_thres_lo & 0xFF00) >> 8);
	ob1203_i2c_write(REG_PS_THRES_HI, writeData[0]);
	ob1203_i2c_write(REG_PS_THRES_HI + 1, writeData[1]);
	ob1203_i2c_write(REG_PS_THRES_LO, writeData[2]);
	ob1203_i2c_write(REG_PS_THRES_LO + 1, writeData[3]);
}

void setPScurrent(void)
{
	uint8_t writeData[2];
	writeData[0] = (uint8_t) (ps_current & 0x00FF);
	writeData[1] = (uint8_t) ((ps_current & 0xFF00) >> 8);
	ob1203_i2c_write(REG_PS_LED_CURR, writeData[0]);
	ob1203_i2c_write(REG_PS_LED_CURR + 1, writeData[1]);
}

void setPPGcurrent(void)
{
	uint8_t writeData[4];
	writeData[0] = (uint8_t) (ir_current & 0x00FF);
	writeData[1] = (uint8_t) ((ir_current & 0xFF00) >> 8);
	writeData[2] = (uint8_t) (r_current & 0x00FF);
	writeData[3] = (uint8_t) ((r_current & 0xFF00) >> 8);
	ob1203_i2c_write(REG_PPG_IRLED_CURR, writeData[0]);
	ob1203_i2c_write(REG_PPG_IRLED_CURR + 1, writeData[1]);
	ob1203_i2c_write(REG_PPG_RLED_CURR, writeData[2]);
	ob1203_i2c_write(REG_PPG_RLED_CURR + 1, writeData[3]);
}

void setPPG_PSgain_cfg(void)
{
	uint8_t writeData[2];
	writeData[0] = ppg_ps_gain | PPG_LED_SETTLING(2) | PPG_ALC_TRACK(2);
#ifdef LEAN_OB1203
	writeData[1] = PPG_POW_SAVE_OFF | LED_FLIP_OFF | SIGNAL_OUT | DIFF_ON
			| ALC_ON;
#else
	writeData[1] = ppg_pow_save | led_flip | sig_out | diff | alc;
#endif
	ob1203_i2c_write(REG_PPG_PS_GAIN, writeData[0]);
	ob1203_i2c_write(REG_PPG_PS_CFG, writeData[1]);
}

#ifndef LEAN_OB1203
void setPPGana_can(void) 
{
	uint8_t writeData;
	writeData = ch1_can_ana | ch2_can_ana;
	ob1203_i2c_write (REG_PPG_CAN_ANA, writeData);
}
#endif

void setPPGavg_and_rate(void)
{
	uint8_t writeData[2];
#ifdef LEAN_OB1203
	writeData[0] = ppg_avg | 0x0A; //use standard LED max settings
	writeData[1] = PPG_PWIDTH(3) | ppg_freq | ppg_rate;
#else
	writeData[0] = ppg_avg | 0x0A; //use standard LED max settings
	writeData[1] = ppg_pwidth | ppg_freq | ppg_rate;
#endif
	if(DEBUG_OB)ob1203_i2c_getReg(REG_PPG_PWIDTH_RATE);
	ob1203_i2c_write(REG_PPG_AVG, writeData[0]);
	ob1203_i2c_write(REG_PPG_PWIDTH_RATE, writeData[1]);
	if(DEBUG_OB)ob1203_i2c_getReg(REG_PPG_PWIDTH_RATE);
}

void setDigTrim(void)
{
	uint8_t writeData[2];
	writeData[0] = led1_trim;
	writeData[1] = led2_trim;
	ob1203_i2c_write(REG_DIG_LED1_TRIM, writeData[0]);
	ob1203_i2c_write(REG_DIG_LED2_TRIM, writeData[1]);
}

#ifndef LEAN_OB1203
void setDigitalCan(void) 
{
	uint8_t writeData[2];
	writeData[0] = (uint8_t) (ps_digital_can & 0x00FF);
	writeData[1] = (uint8_t) ((ps_digital_can & 0xFF00) >> 8);
	ob1203_i2c_write(REG_PS_CAN_DIG, writeData[0]);
	ob1203_i2c_write(REG_PS_CAN_DIG + 1, writeData[1]);
}
#endif

void setFifoConfig(void)
{
	uint8_t writeData[1];
#ifdef LEAN_OB1203
	writeData[0] = FIFO_ROLL_ON | AFULL_ADVANCE_WARNING(0x0C);
#else
	writeData[0] = fifo_rollover_en | fifo_afull_advance_warning;
#endif
	ob1203_i2c_write(REG_FIFO_CFG, writeData[0]);
}

void resetFIFO(void)
{
	uint8_t writeData[3];
#ifdef LEAN_OB1203
	writeData[0] = (TEMP_OFF | PS_SAI_OFF | ppg_ps_mode | 0);
#else
	writeData[0] = (temp_en | ps_sai_en | ppg_ps_mode | 0);
#endif
	ob1203_i2c_write(REG_MAIN_CTRL_1, writeData[0]);
	writeData[0] = 0;
	writeData[1] = 0;
	writeData[2] = 0;
	//set write, read pointer and overflow to zero--next sample is newest
	ob1203_i2c_write(REG_FIFO_WR_PTR, writeData[0]);
	ob1203_i2c_write(REG_FIFO_RD_PTR, writeData[1]);
	ob1203_i2c_write(REG_FIFO_OVF_CNT, writeData[2]);

	get_status(); //clear any interrupt
#ifdef LEAN_OB1203
	writeData[0] = (TEMP_OFF | PS_SAI_OFF | ppg_ps_mode | ppg_ps_en);
#else
	writeData[0] = (temp_en | ps_sai_en | ppg_ps_mode | ppg_ps_en);
#endif
	ob1203_i2c_write(REG_MAIN_CTRL_1, writeData[0]);
}

#ifndef LEAN_OB1203
void init_rgb(void) 
{
	/*Configures ALS/RGB mode. PS and BIO off.
	 Use: set class variables using header declarations. Then call this function.*/
	uint8_t writeData[2]= {0, 0};
	ob1203_i2c_write(REG_LS_RES_RATE, writeData[0]);
	ob1203_i2c_write(REG_LS_GAIN, writeData[1]);
	writeData[0] = ls_res | ls_rate; //LS_RES_RATE
	writeData[1] = ls_gain; //LS_GAIN
	ob1203_i2c_write(REG_LS_RES_RATE, writeData[0]);
	ob1203_i2c_write(REG_LS_GAIN, writeData[1]);
	setLSthresh();
	setIntConfig();
	ppg_ps_en = PPG_PS_OFF;
	ls_en = LS_ON;
	setMainConfig();
}
#endif

void init_ps(void)
{
	reset();
	/*Configures PS mode but not thresholds or interrupts. RGB/ALS and BIO off.
	 Use: set class variables using header declarations. Then call this function.*/
	uint8_t writeData[2];
	//PS settings
	setPScurrent();
#ifdef LEAN_OB1203
	writeData[0] = PS_CAN_ANA_0 | PS_PULSES(3) | 0x02; //default settings, save RAM
	writeData[1] = PS_PWIDTH(1) | PS_RATE(5); //100ms
#else
	writeData[0] = ps_can_ana | ps_pulses | 0x02; //PS_CAN_PULSES -->set hidden max current registers to allow higher LED powers
	writeData[1] = ps_pwidth | ps_rate; //PS_PWIDTH_RATE
#endif
	ob1203_i2c_write(REG_PS_CAN_PULSES, writeData[0]);
	ob1203_i2c_write(REG_PS_PWIDTH_RATE, writeData[1]);

#ifndef LEAN_OB1203
	setDigitalCan(); //PS_CAN_DIG#
#endif
	//set PS moving average and hysteresis

#ifndef LEAN_OB1203 //default settings anyway
	writeData[0] = ps_avg_en | ps_hys_level; //PS_MOV_AVG_HYS
	ob1203_i2c_write(REG_PS_MOV_AVG_HYS, writeData[0]);
	ls_int_en = LS_INT_OFF;
	ls_en = LS_OFF;
#endif
	//set PS interrupt thresholds
	setPSthresh();
	setPPG_PSgain_cfg();
	//config PS
	ppg_ps_en = 1;
	ppg_ps_mode = PS_MODE;
	setIntConfig();
	setMainConfig();
}

#ifndef LEAN_OB1203
void init_ps_rgb(void) 
{
	reset();
	uint8_t writeData[2];
	writeData[0] = ls_res | ls_rate; //LS_RES_RATE
	writeData[1] = ls_gain; //LS_GAIN
	ob1203_i2c_write(REG_LS_RES_RATE, writeData[0]);
	ob1203_i2c_write(REG_LS_GAIN, writeData[1]);
	writeData[0] = ps_can_ana | ps_pulses | 0x02; //PS_CAN_PULSES -->set hidden max current registers to allow higher LED powers
	writeData[1] = ps_pwidth | ps_rate; //PS_PWIDTH_RATE
	ob1203_i2c_write(REG_PS_CAN_PULSES, writeData[0]);
	ob1203_i2c_write(REG_PS_PWIDTH_RATE, writeData[1]);
#ifndef LEAN_OB1203
	setDigitalCan(); //PS_CAN_DIG
#endif
	//set PS moving average and hysteresis
	writeData[0] = ps_avg_en | ps_hys_level; //PS_MOV_AVG_HYS
	ob1203_i2c_write(REG_PS_MOV_AVG_HYS, writeData[0]);
	setIntConfig();
	setPSthresh();
	setPScurrent();
	setLSthresh();
	ls_en = LS_ON;
	ppg_ps_en = PPG_PS_ON;
	ppg_ps_mode = PS_MODE;
	setMainConfig();
}
#endif

void init_hr(void)
{
	reset();
	ps_int_en = PS_INT_OFF;
#ifndef LEAN_OB1203
	ls_en = LS_OFF;
#endif
	setIntConfig();

#if defined(DEBUG)    
    uint8_t readData;
	ob1203_i2c_read(REG_PS_INT_CFG_1, &readData);
#endif
	setPPG_PSgain_cfg();
	setPPGcurrent();
#ifndef LEAN_OB1203
	setPPGana_can();
#endif
	setPPGavg_and_rate();
	setFifoConfig();
	ppg_ps_mode = HR_MODE;
	setMainConfig();
}

void init_spo2(void)
{
	reset();
	ps_int_en = PS_INT_OFF;
#ifndef LEAN_OB1203
	ls_en = LS_OFF;
#endif
	setIntConfig();
	uint8_t readData;
	ob1203_i2c_read(REG_PS_INT_CFG_1, &readData);
	setPPG_PSgain_cfg();
	setPPGcurrent();
#ifndef LEAN_OB1203
	setPPGana_can();
#endif
	setPPGavg_and_rate();
	setFifoConfig();
	ppg_ps_mode = SPO2_MODE;
	setMainConfig();
}

uint32_t bytes2uint32(uint8_t *data, int start_byte)
{
	//coverts a string of 3 bytes with LSB first into unsigned long MSB last
	return ((uint32_t) (data[start_byte + 2] & (0x3U))) << 16
			| ((uint32_t) data[start_byte + 1]) << 8
			| ((uint32_t) data[start_byte]);
}

#ifndef LEAN_OB1203
uint32_t twoandhalfBytes2uint32(uint8_t *data, int start_byte) 
{
	/* coverts a string of 3 bytes with LSB first into unsigned long MSB last */
	uint32_t out = 0;
	out |= (data[start_byte + 2] & 0x0F);
	out <<= 8;
	out |= (data[start_byte + 1] & 0x0F);
	out <<= 8;
	out |= (data[start_byte + 0] & 0x0F);

	return out;
}

uint8_t get_ls_data(uint32_t *data)
{  
    uint8_t byte_data[21];
	ob1203_i2c_read_block(REG_STATUS_0, byte_data, 21);


	//byte_data[0] is ps (not populated)
	data[1] = twoandhalfBytes2uint32(byte_data, 4); //w
	data[2] = twoandhalfBytes2uint32(byte_data, 7); //g
	data[3] = twoandhalfBytes2uint32(byte_data, 10); //b
	data[4] = twoandhalfBytes2uint32(byte_data, 13); //r
	data[5] = twoandhalfBytes2uint32(byte_data, 16); //c
	data[6] = (uint32_t) ((byte_data[20] & 0x0F) << 8)
			| (uint32_t) byte_data[19]; //temp data
	return ((byte_data[0] & LS_NEW_DATA) == 0x01 ? 1 : 0); //return 1 if new data or 0 if old data
}

uint8_t get_ps_data(uint32_t *data)
{  
    uint8_t byte_data[4];
	ob1203_i2c_read_block(REG_STATUS_0, byte_data, 4);

    data[0] = ((uint32_t)byte_data[3])<<8 | ((uint32_t)byte_data[2]); //ps data
    return ( (byte_data[1] & PS_NEW_DATA) == 0x01 ? 1 : 0); //return 1 if new data or 0 if old data
}


uint8_t get_ps_ls_data(uint32_t *data)
{
	uint8_t byte_data[21];
	ob1203_i2c_read_block(REG_STATUS_0, byte_data, 21);

	data[0] = ((uint32_t) byte_data[3]) << 8 | ((uint32_t) byte_data[2]); //ps
	data[1] = twoandhalfBytes2uint32(byte_data, 4); //w
	data[2] = twoandhalfBytes2uint32(byte_data, 7); //g
	data[3] = twoandhalfBytes2uint32(byte_data, 10); //b
	data[4] = twoandhalfBytes2uint32(byte_data, 13); //r
	data[5] = twoandhalfBytes2uint32(byte_data, 16); //c
	data[6] = (uint32_t) ((byte_data[20] & 0x0F) << 8)
			| (uint32_t) byte_data[19]; //temp data
	return ((byte_data[0] & LS_NEW_DATA) == 0x01 ? 1 : 0); //return 1 if new data or 0 if old data
}
#endif

void getFifoInfo(uint8_t *fifo_info)
{
	ob1203_i2c_read(REG_FIFO_WR_PTR, &fifo_info[0]);
	ob1203_i2c_read(REG_FIFO_RD_PTR, &fifo_info[1]);
	ob1203_i2c_read(REG_FIFO_OVF_CNT, &fifo_info[2]);
	writePointer = fifo_info[0];
	readPointer = fifo_info[1];
	fifoOverflow = fifo_info[2];
}

void getNumFifoSamplesAvailable(uint8_t *fifo_info, uint8_t *sample_info)
{
	/*sample_info [3] = {numSamplesHR, numSamplesSpO2, overflow*/

	getFifoInfo(fifo_info);
	uint8_t numSamples = writePointer;
	if (writePointer <= readPointer)
	{
		numSamples += 32;
	}
	numSamples -= readPointer;
	sample_info[0] = numSamples; //num HR samples
	sample_info[1] = (numSamples >> 1); //num SpO2 samples
	sample_info[2] = fifo_info[2];
}

void getFifoSamples(uint8_t numSamples, uint8_t *fifoData)
{
	ob1203_i2c_read_block(REG_FIFO_DATA, fifoData, 3 * numSamples);
}

void parseFifoSamples(uint8_t numSamples, uint8_t *fifoData, uint32_t *assembledData)
{
	for (int n = 0; n < numSamples; n++)
	{
		assembledData[n] = bytes2uint32(fifoData, 3 * n);
	}
}

#ifndef LEAN_OB1203
uint8_t get_part_ID(uint8_t *data) 
{
	ob1203_i2c_read(REG_PART_ID, data);
	return data[0];
}
#endif

void do_agc(uint32_t data, uint8_t ch)
{
	uint32_t tol1 = (uint32_t) TOL1;
	const uint32_t tol2 = (uint32_t) TOL2;
	const uint16_t in_range_persist = IN_RANGE_PERSIST;
	const uint16_t max_current[2] =
	{ IR_MAX_CURRENT, R_MAX_CURRENT };
	const uint16_t step = STEP;
	uint32_t step_change; //how much the counts will change with one step of the current

	/****************INITIALIZE TARGET COUNTS************************************/
	if (target_counts[ch] == 0)
	{ /*range uninitialized*/
		target_counts[ch] = TARGET_COUNTS;
		target_change = 1;
	}

	/*********************Set tolerance*****************************************/
	if (target_counts[ch] == 0xC000UL)
	{
		tol1 = 0x5800UL; //allow the signal to be +/=22k from from target counts in the lowest range
	}
	else
	{ //set the tolerance to be the step size at the current target counts
		step_change = (uint32_t) STEP * target_counts[ch]
				/ (uint32_t) (ch ? r_current : ir_current);
		tol1 = (uint32_t) TOL1 > step_change ? (uint32_t) TOL1 : step_change;
		if (tol1 > 0x5800UL)
			tol1 = 0x5800UL; //constrain
	}

	/***********************TOO LOW CASE*************************************/

	if (data < target_counts[ch] - ((in_range[ch] > in_range_persist) ? (tol2) : (tol1)))
	{
		if ((data < target_counts[ch] - tol2))
		{
			in_range[ch] = 0;
		}

		if ((ch ? r_current : ir_current) + step < max_current[ch])
		{
			if (ch)
			{
				r_current += step;
			}
			else
			{
				ir_current += step;
			}
			update_current = 1;
		}
		else
		{ /*Current is close to max.*/
			if (((uint32_t) 6 * target_counts[ch])
					/ (uint32_t) 7> (uint32_t)MIN_TARGET)
			{ //decrease target, if possible
				target_counts[ch] = ((uint32_t) 6 * target_counts[ch])
						/ (uint32_t) 7;
				target_change = 1;
			#ifdef GAIN_CHANGE_ALLOWED
			}
			else if (ch == 1 && target_counts[ch] == (uint32_t) MIN_TARGET)
			{ //if red channel is already at minimum target-->increase the ADC gain (last resort)
				if (ppg_ps_gain < MAX_PPG_GAIN)
				{
					ppg_ps_gain++;
					ppg_gain_change = 1;
					in_range[0] = 0; //both channels out of range if gain was changed
					in_range[1] = 0;
				}
			#endif
			}
			else
			{
				target_counts[ch] = (uint32_t) MIN_TARGET;
				target_change = 1;
			}
			in_range[ch] = 0;
		}
	}
	/*********************************TOO HIGH CASE********************************************/
	else if (data
			> target_counts[ch]
					+ ((in_range[ch] > in_range_persist) ? tol2 : tol1))
	{

		if (data > (target_counts[ch] + tol2))
		{
			in_range[ch] = 0;
		}
#ifdef GAIN_CHANGE_ALLOWED
		if (ch)
		{ //only red channel can control the ADC gain
		  //check to see if we can decrease the ADC gain. This will keep our LED as high as possible. Some hysteresis is needed as analog gains are not exact.
			if (ppg_ps_gain > 0)
			{
				if ((ppg_ps_gain == 1)
						&& (data
								> (uint32_t) 15 * ((uint32_t) MIN_TARGET)
										/ (uint32_t) 8))
				{//greater than 1.875 times minimum target (nominal gain is 1.5x)
					ppg_ps_gain--;
					ppg_gain_change = 1;
				}
				else if ((ppg_ps_gain == 2)
						&& (data
								> (uint32_t) 3 * ((uint32_t) MIN_TARGET)
										/ (uint32_t) 2))
				{ //greater than 1.5 times minimum target counts (nominal gain is 2x or 1.3x above previous gain)
					ppg_ps_gain--;
					ppg_gain_change = 1;
				}
				else if ((ppg_ps_gain == 3)
						&& (data
								> (uint32_t) 5 * ((uint32_t) MIN_TARGET)
										/ (uint32_t) 2))
				{ //greater than 2x min target counts (nominal gain is 4x or 2x above previous gain)
					ppg_ps_gain--;
					ppg_gain_change = 1;
				}
			}
			if (ppg_gain_change == 1)
			{ //if we changed the gains, we are undoubtedly out of range
				in_range[0] = 0;
				in_range[1] = 0;
			}
			if (ppg_gain_change == 0)
			{ //if we didn't mess with the gain
			  //check to see if we can increase the target counts
				if (((ch ? r_current : ir_current) * (uint16_t) 6 / (uint16_t) 5
						< max_current[ch])
						&& (target_counts[ch] * (uint32_t) 7 / (uint32_t) 6
								< (uint32_t) MAX_TARGET))
				{ //if current isn't saturated (with nonlinearity buffer and if our target counts are lower than normal
					target_counts[ch] = 7 * target_counts[ch] / 6;
					target_change = 1;
				}
				else
				{ //mess with the current
					if ((ch ? r_current : ir_current) > ((uint16_t) 2) * step)
					{
						if (ch)
						{
							r_current -= step;
						}
						else
						{
							ir_current -= step;
						}
						update_current = 1;
					}
				}
			}
		}
		else
		{ //ir channel doesn't affect ADC gain
#endif
			//check to see if we can increase the target counts
			if (((ch ? r_current : ir_current) * (uint16_t) 6 / (uint16_t) 5 < max_current[ch])
					&& (target_counts[ch] * (uint32_t) 7 / (uint32_t) 6
							< (uint32_t) MAX_TARGET))
			{ //if current isn't saturated (with nonlinearity margin) and if our target counts are lower than normal
				target_counts[ch] = (uint32_t) 7 * target_counts[ch]
						/ (uint32_t) 6;
				target_change = 1;
			}
			else
			{ //mess with the current
				if ((ch ? r_current : ir_current) > ((uint16_t) 2) * step)
				{
					if (ch)
					{
						r_current -= step;
					}
					else
					{
						ir_current -= step;
					}
					update_current = 1;
				}
			}
		}
	}
	/**************************************************************************/
	//JUST RIGHT
	else
	{
		if (((data > (target_counts[ch] - (tol1)))
				&& (data < (target_counts[ch] + (tol1)))))
		{
			if (in_range[ch] <= in_range_persist)
			{
				in_range[ch]++;
			}
		}
	}

	/****************************************************************************/
	if (in_range[ch] > in_range_persist)
	{
		if (ch)
		{
			r_in_range = 1;
		}
		else
		{
			ir_in_range = 1;
		}
	}
	else
	{
		if (ch)
		{
			r_in_range = 0;
		}
		else
		{
			ir_in_range = 0;
		}
	}
	if (prev_in_range && !(ir_in_range && r_in_range))
	{
		prev_in_range = 0;
		update_fifo_mode = 1;
		afull_int_en = AFULL_INT_OFF;
		ppg_int_en = PPG_INT_ON;
	}

	else if (!prev_in_range && ir_in_range && r_in_range)
	{
		prev_in_range = 1;
		update_fifo_mode = 1;
		afull_int_en = AFULL_INT_ON;
		ppg_int_en = PPG_INT_OFF;
	}
}
