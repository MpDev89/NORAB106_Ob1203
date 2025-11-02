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

#ifndef __MAIN_H__
#define __MAIN_H__

#include "stdint.h"

#ifdef __cplusplus
extern "C"{
#endif // __cplusplus
void ob1203_spo2_main(void);
extern uint8_t tx_buffer[60];
extern uint16_t num2send;
extern volatile unsigned char uart2_busy_flag;
extern int16_t IRdat;
extern int16_t Rdat;
extern uint8_t fifo_mode;


#define LOW_AC_PERSIST (10)
#define DEMO_MODE (0)
#define CALIBRATION_MODE (1)
#define BUSY 1
#define NOT_BUSY 0
#define PROX_MODE 0 //0 for prox, 1 for bio
#define BIO_MODE 1 //1 for bio mode
#define NUM_PPG_WAVE_PTS 	(128)
#define PPG_WAVE_RES		(4)
#define MIN_PI (0.1)
#define PROX_DELAY 100
#define SAMPLES_TO_SKIP_FOR_UART (0)
#define DEFAULT_MAX_LOW_SAMPLES (20)
#ifdef COMPUTE_RR
	#define MAX_USE_PREV_SPO2 (25) //i.e. 10 seconds at interval 0.4
#else
	#define MAX_USE_PREV_SPO2 (10)
#endif

#ifndef _50sps
	#define NUM_PPG_SAMPLES_TO_PLOT (3) //you have to change the program if you change this
#else
	#define NUM_PPG_SAMPLES_TO_PLOT (5) //you have to change the program if you change this
#endif

#ifdef __cplusplus
}
#endif

typedef struct ob_logic_data
{
    uint8_t oxigenSat;
    uint8_t heartRate;
    uint8_t respRate;
}obLog;

void handleOB1203Interrupt (void);
uint8_t getOxigenSaturation(void);
uint8_t getHearthRate(void);
uint8_t getRespirationRate(void);

void setOxigenSaturation(uint16_t SPO2);
void setHearthRate(uint16_t hr);
void setRespirationRate(uint16_t br);

#endif
