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
*
************************************************************************************************************************
* This code was created by Dan Allen, 2020, Renesas Electronics America. It is intended for demonstration purposes only, not
* for production. No performance or suitability for any purpose including medical devices is guaranteed or claimed. For
* questions and inquiries visit Renesas.com
**********************************************************************************************************************/

#ifndef __OB1203_H__
#define __OB1203_H__

#ifdef __cplusplus
extern "C"{
#endif // __cplusplus
#ifdef __cplusplus
}
#endif

#include <stdint.h>
#include "ob1203_drv.h" 
#define MD_STATUS uint8_t
/* int8_t I2C_w(uint8_t addr, uint8_t reg, uint8_t *val, char num);
int8_t I2C_r(uint8_t addr, uint8_t reg, uint8_t *val, char num);
void Delay(unsigned int xms);
void NOP (void);
#define printf(...)
#ifndef CFG_PRINTF_UART2
#define printf_byte(...)
#define printf_string(...)
#define printf_byte_dec(...)
#define printf_decimal(...)
#endif */

#define I2C_DELAY 10 //added this after switch to CC-RL to stabilize I2C.
#define GAIN_CHANGE_ALLOWED
//#define DEBUG

#define OB1203_ADDR 0xA6
#define true 1
#define false 0

//Define registers
#define REG_STATUS_0        0x00
#define REG_STATUS_1        0x01
#define REG_PS_DATA         0x02
#define REG_LS_W_DATA       0x04
#define REG_LS_G_DATA       0x07
#define REG_LS_B_DATA       0x0A
#define REG_LS_R_DATA       0x0D
#define REG_LS_C_DATA       0x10
#define REG_TEMP_DATA       0x13
#define REG_MAIN_CTRL_0     0x15
#define REG_MAIN_CTRL_1     0x16
#define REG_PS_LED_CURR     0x17
#define REG_PS_CAN_PULSES   0x19
#define REG_PS_PWIDTH_RATE  0x1A
#define REG_PS_CAN_DIG      0x1B
#define REG_PS_MOV_AVG_HYS  0x1D
#define REG_PS_THRES_HI     0x1E
#define REG_PS_THRES_LO     0x20
#define REG_LS_RES_RATE     0x22
#define REG_LS_GAIN         0x23
#define REG_LS_THRES_HI     0x24
#define REG_LS_THRES_LO     0x27
#define REG_LS_THRES_VAR    0x2A
#define REG_INT_CFG_0       0x2B
#define REG_PS_INT_CFG_1    0x2C
#define REG_INT_PST         0x2D
#define REG_PPG_PS_GAIN     0x2E
#define REG_PPG_PS_CFG      0x2F
#define REG_PPG_IRLED_CURR  0x30
#define REG_PPG_RLED_CURR   0x32
#define REG_PPG_CAN_ANA     0x34
#define REG_PPG_AVG         0x35
#define REG_PPG_PWIDTH_RATE 0x36
#define REG_FIFO_CFG        0x37
#define REG_FIFO_WR_PTR     0x38
#define REG_FIFO_RD_PTR     0x39
#define REG_FIFO_OVF_CNT    0x3A
#define REG_FIFO_DATA       0x3B
#define REG_PART_ID         0x3D
#define REG_DEVICE_CFG      0x4D
#define REG_OSC_TRIM        0x3E
#define REG_LED_TRIM        0x3F
#define REG_BIO_TRIM        0x40
#define REG_DIG_LED1_TRIM	0x42
#define REG_DIG_LED2_TRIM	0x43

//Define settings
//STATUS_0
#define POR_STATUS          0x80
#define LS_INT_STATUS       0x02
#define LS_NEW_DATA         0x01
//STATUS_1
#define LED_DRIVER_STATUS   0x40
#define FIFO_AFULL_STATUS   0x20
#define PPG_DATA_STATUS     0x10
#define PS_LOGIC_STATUS     0x04
#define PS_INT_STATUS       0x02
#define PS_NEW_DATA         0x01
//MAIN_CTRL_0
#define SW_RESET_OB         0x01<<7
#define LS_SAI_ON           0x01<<3
#define LS_SAI_OFF          0x00
#define ALS_MODE            0x00
#define RGB_MODE            0x01<<1
#define LS_OFF              0x00
#define LS_ON               0x01
//MAIN_CTRL_1
#define PS_SAI_ON           0x01<<3
#define PS_SAI_OFF          0x00
#define PS_MODE             0x00
#define HR_MODE             0x01<<1
#define SPO2_MODE           0x02<<1
#define PPG_PS_ON           0x01
#define PPG_PS_OFF          0x00
#define TEMP_ON             0x01<<7
#define TEMP_OFF            0x00
//PS_CAN_PULSES
#define PS_CAN_ANA_0        0x00 //off
#define PS_CAN_ANA_1        0x01<<6 //50% of FS
#define PS_CAN_ANA_2        0x02<<6 //100% of FS
#define PS_CAN_ANA_3        0x03<<6 //150% of FS
#define PS_PULSES(x)    (( (x) & (0x07) )<<3) //where x = 0..5 and num pulses = 2^x        
//PS_PWIDTH_RATE
#define PS_PWIDTH(x)   (x & 0x03)<<4 //where x = 0..3
#define PS_RATE(x)          (x & 0x07) //where x = 0..7      
//PS_MOV_AVG_HYS
#define PS_AVG_ON           1<<7
#define PS_AVG_OFF          0
#define PS_HYS_LEVEL(x)     x>>1 //where x=0..256
//LS_RES_RATE
#define LS_RES(x)           (x & 0x07)<<4 //where x=0..7
#define LS_RATE(x)          (x & 0x07) //where x=0..7        

#define LS_RES_20          0x00
#define LS_RES_19          0x01
#define LS_RES_18          0x02
#define LS_RES_17          0x03
#define LS_RES_16         0x04
#define LS_RES_13          0x05

//LS_GAIN
#define LS_GAIN(x)          (x & 0x03)
#define LS_GAIN_1           0x00
#define LS_GAIN_3           0x01
#define LS_GAIN_6           0x10
#define LS_GAIN_20          0x11

//LS_THRES_VAR
#define LS_THRES_VAR(x)     (x & 0x07)
//INT_CFG_0
#define LS_INT_SEL_W        0
#define LS_INT_SEL_G        1<<4
#define LS_INT_SEL_R        2<<4
#define LS_INT_SEL_B        3<<4
#define LS_THRES_INT_MODE  0
#define LS_VAR_INT_MODE     1<<1
#define LS_INT_ON           1
#define LS_INT_OFF          0
//INT_CFG_1
#define AFULL_INT_ON        1<<5
#define AFULL_INT_OFF       0
#define PPG_INT_ON          1<<4
#define PPG_INT_OFF          0
#define PS_INT_READ_CLEARS  0<<1
#define PS_INT_LOGIC 1
#define PS_INT_ON           1
#define PS_INT_OFF          0

//INT_PST
#define LS_PERSIST(x)       (x & 0x0F)<<4
#define PS_PERSIST(x)       (x & 0x0F)
//PPG_PS_GAIN
#define PPG_PS_GAIN_1       0
#define PPG_PS_GAIN_1P5     1<<4
#define PPG_PS_GAIN_2       2<<4
#define PPG_PS_GAIN_4       3<<4
#define PPG_LED_SETTLING(x) (x & 0x03)<<2 // 0=0us, 1 = 5us, 2 = 10us (Default), 3=20us
#define PPG_ALC_TRACK(x)    (x & 0x03) // 0 = 10us, 1 (20us) DEFAULT ,2 = 30us, 3 = 60us
//PPG_PS_CFG
#define PPG_POW_SAVE_ON     1<<6
#define PPG_POW_SAVE_OFF    0
#define LED_FLIP_ON         1<<3
#define LED_FLIP_OFF        0
#define DIFF_OFF            2
#define ALC_OFF             1
#define DIFF_ON             0
#define ALC_ON              0
#define SIGNAL_OUT          1<<2
#define OFFSET_OUT          0
//PPG_CAN_ANA
#define PPG_CH1_CAN(x)      (x & 0x03)<<2
#define PPG_CH2_CAN(x)      (x & 0x03)
//PPG_AVG
#define PPG_AVG(x)          (x & 0x07)<<4
//PPG_PWIDTH_RATE
#define PPG_PWIDTH(x)       (x & 0x07)<<4
#define PPG_FREQ_PRODUCTION       0
#define PPG_FREQ_PREPRODUCTION       1<<3
#define PPG_RATE(x)         (x & 0x07)
//FIFO_CFG
#define FIFO_ROLL_ON        1<<4
#define FIFO_ROLL_OFF       0
#define AFULL_ADVANCE_WARNING(x)   (x & 0x0F)
#define MAX_PPG_GAIN 3
#define POR_TIME_MS 10 

#define PS_THRESH_HI 0x0600 //x3A98for whaleteq testing 7.5k counts was 004C
#define TARGET_COUNTS 0x30000
//#define BIO_THRESHOLD 100000 //about 1/2 of TARGET_COUNTS and a value below which PS_THRESH_HI is reached in prox mode

#define PS_THRESH_TEST 0x00c8

//#define BIO_THRESHOLD 2000 //about 1/10 of TARGET_COUNTS to keep in BIO mode during whaleteq adjustments.

//#define MAX_LOW_SAMPLES 500//30//50 //one second // was 30
//#define TOL1 6000//6000		// defines where the LED current is adjusted to: TARGET_COUNTS +- TOL1
//#define TOL1 1000
#define TOL1 6000
#define TOL2 0x7530 //30k counts ( < +/-2^15) -- so we can represent values as 18 bit data minus setpoint in int16_t
//#define TOL2 0x1000 //
//#define STEP 8
#define STEP 8
#define IN_RANGE_PERSIST 4
#define IR_MAX_CURRENT 0x03FF//
#define R_MAX_CURRENT 0x01FF  //0x01FF
#define MAX_TARGET (0x38000UL) //220k
#define MIN_TARGET (0xC000UL) //48k
#define IR_START_CURRENT (870) //85% of 1024 full scale current
#define R_START_CURRENT (435) // 85% of 512 full scale current
extern uint8_t i2c_addr;
extern MD_STATUS i2c_error;

extern uint8_t ready;
extern volatile uint8_t send_stop;
extern volatile uint8_t busy;

extern uint32_t targetCounts[2];
extern uint8_t osc_trim;
extern uint8_t ls_res;
extern uint8_t ls_rate;
extern uint8_t ls_gain;
extern uint32_t ls_thres_hi;
extern uint32_t ls_thres_lo;
extern uint8_t ls_sai;
extern uint8_t ls_mode;
extern uint8_t ls_en;
extern uint8_t ls_int_sel;
extern uint8_t ls_var_mode;
extern uint8_t ps_sai_en;
extern uint8_t temp_en;
extern uint8_t ppg_ps_mode;
extern uint8_t ppg_ps_en;
extern uint8_t ps_can_ana;
extern uint8_t afull_int_en;
extern uint8_t ppg_int_en;
extern uint8_t ps_logic_mode;
extern uint16_t ps_digital_can;
extern uint8_t ps_int_en;
extern uint8_t ls_persist;
extern uint8_t ps_persist;
extern uint16_t ps_thres_hi;
extern uint16_t ps_thres_lo;
extern uint16_t ps_current;
extern uint16_t ir_current;
extern uint16_t r_current;
extern uint8_t ppg_ps_gain;
extern uint8_t ppg_pow_save;
extern uint8_t led_flip;
extern uint8_t ch1_can_ana;
extern uint8_t ch2_can_ana;
extern uint8_t ppg_avg;
extern uint8_t ppg_pwidth;
extern uint8_t ppg_freq;
extern uint8_t ppg_rate;
extern uint8_t ppg_LED_settling;
extern uint8_t ppg_ALC_track;
extern uint8_t ps_pulses;
extern uint8_t ps_pwidth;
extern uint8_t ps_rate;
extern uint8_t ps_avg_en;
extern uint8_t ps_hys_level;
extern uint8_t ls_int_en;
extern uint8_t fifo_rollover_en;
extern uint8_t fifo_afull_advance_warning;
extern uint8_t writePointer;
extern uint8_t readPointer;
extern uint8_t fifoOverflow;
extern uint8_t bio_trim;
extern uint8_t led_trim;
extern uint8_t diff;
extern uint8_t alc;
extern uint8_t sig_out;
extern uint8_t led1_trim;
extern uint8_t led2_trim;
extern uint8_t led1_orig_trim;
extern uint8_t led2_orig_trim;
extern uint32_t target_counts[2];
extern uint8_t target_change;
extern volatile uint8_t ir_in_range;
extern volatile uint8_t r_in_range;
extern volatile uint8_t prev_in_range;
extern volatile uint8_t update_fifo_mode;
extern volatile uint8_t update_current;
extern uint16_t in_range[2];
//variables
extern uint16_t rate;
extern uint8_t res;
extern uint8_t gain;
extern uint32_t data_max;
extern uint32_t reg_max;
extern uint8_t ppg_gain_change;

void OB1203_init(uint8_t add);
//OB1203 (uint8_t addr = OB1203_ADDR);

// Low-level operations

/** Perform reset procedure (POR) using MAIN_CTRL_0 (0x15) register
 *
 * @param[in] no_data
 * @param[out] no_data
 * 
 * @retval uint16_t data register
 */
void reset(void);

/** Return the data status of the registers STATUS_0 (0x00) , STATUS_1 (0x01)
 *
 * @param[in] no_data
 * @param[out] no_data
 * 
 * @retval uint16_t data register
 */
uint16_t get_status(void);


void writeRegister(int, uint8_t, uint8_t);
void writeBlock(int, uint8_t, uint8_t *, uint8_t);
void readBlock(int, uint8_t, uint8_t *, int);
void readRegisters(int, uint8_t, uint8_t *, int);
uint32_t bytes2uint32(uint8_t *, int);
uint32_t twoandhalfBytes2uint32(uint8_t *, int);

// High-level operations
#ifndef LEAN_OB1203
void setOscTrim(void);
uint8_t dataIsNew(void);
uint8_t lsIsNew(void);
uint8_t psIsNew(void);
uint8_t tempIsNew(void);
uint8_t bioIsNew(void);

/** Configure the PPG analog cancellation level for LED1 and LED2 the registers PPG_CAN_ANA (0x34) 
 *
 * @param[in] no_data
 * @param[out] no_data
 * 
 * @retval no data
 */
void setPPGana_can(void);

/** Define PS digital cancellation level using registers PS_CAN_DIG_0 (0x1B) , PS_CAN_DIG_1 (0x1C)
 *
 * @param[in] no_data
 * @param[out] no_data
 * 
 * @retval no data
 */
void setDigitalCan(void);

uint8_t get_ps_data(uint32_t *);
uint8_t get_ls_data(uint32_t *);
uint8_t get_ps_ls_data(uint32_t *);
void init_rgb(void);
void init_ps_rgb(void);
uint8_t get_part_ID(uint8_t *);
#endif

/** Permit to config the main registers MAIN_CTRL_0 (0x15) , MAIN_CTRL_1 (0x16)
 *
 * @param[in] no_data
 * @param[out] no_data
 * 
 * @retval no data
 */
void setMainConfig(void);

/** Permit to config the interrupt registers INT_CFG_0 (0x2B) , INT_CFG_1 (0x2C), INT_PST (0x2D)
 *
 * @param[in] no_data
 * @param[out] no_data
 * 
 * @retval no data
 */
void setIntConfig(void);


void setLSthresh(void);

/** Configure PS_THRES_UP to set the upper threshold value for the PS interrupt and PS_THRES_LOW 
 * to set the lower threshold value using the register PS_THRES_UP(0x1E - 0x1F) and PS_THRES_LOW (0x20 - 0x21)
 *
 * @param[in] no_data
 * @param[out] no_data
 * 
 * @retval no data
 */
void setPSthresh(void);


void setPScurrent(void);

/** Configure the PPG register for Rled and IRled current using the register 
 * PPG_IRLED_CURR (0x30 - 0x31) and PPG_RLED_CURR (0x32 - 0x33)
 *
 * @param[in] no_data
 * @param[out] no_data
 * 
 * @retval no data
 */
void setPPGcurrent(void);

/** Configure register for PPG_PS gain and configuration considering the register PPG_PS_GAIN (0x2E) and PPG_PS_CFG (0x2F)
 *
 * @param[in] no_data
 * @param[out] no_data
 * 
 * @retval no data
 */
void setPPG_PSgain_cfg(void);

/** Update PPG measurement in terms of Number of averaged PPG samples (reg PPG_AVG 0x35)
 * PPG_pulse_width and PPG_measurement_period (reg PPG_PWIDTH_PERIOD 0x36)
 *
 * @param[in] no_data
 * @param[out] no_data
 * 
 * @retval no data
 */
void setPPGavg_and_rate(void);

/** Change FIFO configuration using the FIFO_CFG register (0x37)
 *
 * @param[in] no_data
 * @param[out] no_data
 * 
 * @retval no data
 */
void setFifoConfig(void);

//  void setBioTrim(void);
//  void setLEDTrim(void);
void setDigTrim(void);

/** Reset registers that regarding FIFO REG_MAIN_CTRL_1 (0x16), REG_FIFO_WR_PTR (0x38), FIFO_RD_PTR (0x39), 
 * FIFO_OVF_CNT (0x3A)
 *
 * @param[in] no_data
 * @param[out] no_data
 * 
 * @retval no data
 */
void resetFIFO(void);

void init_ps(void);
void init_hr(void);

/** Iniziliate SPO2 algorithm 
 *
 * @param[in] no_data
 * @param[out] no_data
 * 
 * @retval no data
 */
void init_spo2(void);

/** Read data fifo info registers REG_FIFO_WR_PTR (0x38), FIFO_RD_PTR (0x39) and FIFO_OVF_CNT(0x3A)
 *
 * @param[in] no_data
 * @param[out] uint8_t *fifo_info that contain data regarding the fifo information 
 * 
 * @retval no data
 */
void getFifoInfo(uint8_t *fifo_info);

/** Read the samples fifo registers and figure out how many samples are left
 *
 * @param[in] no_data
 * @param[out] uint8_t *fifo_info data redarding the fifo register REG_FIFO_WR_PTR (0x38), FIFO_RD_PTR (0x39) and FIFO_OVF_CNT(0x3A)
 * @param[out] uint8_t *sample_info data redarding the sample data
 * 
 * @retval no data
 */
void getNumFifoSamplesAvailable(uint8_t *fifo_info, uint8_t *sample_info);

/** Read the samples fifo registers and figure out how many samples are left
 *
 * @param[in] uint8_t numSamples num of samples
 * @param[out] uint8_t* fifoData data get from fifo register REG_FIFO_DATA (0x3B)
 * 
 * @retval no data
 */
void getFifoSamples(uint8_t numSamples, uint8_t *fifoData);

/** Get samples parsing 3 samples based on datasheet
 *
 * @param[in] uint8_t numSamples num of samples
 * @param[out] uint8_t* fifoData data get from fifo register REG_FIFO_DATA (0x3B)
 * @param[out] uint8_t* assembledData is samples assembled
 * 
 * @retval no data
 */
void parseFifoSamples(uint8_t numSamples, uint8_t *fifoData, uint32_t *assembledData);

//agc functions
void do_agc(uint32_t,uint8_t);

#endif
