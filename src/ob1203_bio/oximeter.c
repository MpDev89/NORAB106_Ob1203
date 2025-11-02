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
 * This code was intended for demonstration purposes only, not for production.
 * No performance or suitability for any purpose including medical devices is guaranteed or claimed. For
 * questions and inquiries visit:
 * https://www.renesas.com/ob1203
 **********************************************************************************************************************/

#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <math.h>
#include "OB1203.h"
#include "SPO2.h"
#include "oximeter.h"
#include "kalman.h"
#include "stddef.h"
#include "peripheral.h"

//#include "uart_utils.h"
//#include "user_periph_setup.h"

#define R_INTC4_Start(...)
#define R_INTC4_Stop(...)
//#define t_start(...)
#define t_reset(...)
//#define Power_On_Ctrl(...)
#define display_type_t uint8_t
#define ORIGINAL 0
#define TYPE1 1
struct P1_bit_s
{
    uint8_t no6;
} P1_bit;

#undef DEBUG_PRINT_MISC
//#undef DEBUG_PRINT_READING
#define DEBUG_PRINT_READING
#define DEBUG_PRINT_RAW

#undef WHILE_LOOP
#ifdef WHILE_LOOP
#define DECISION while
#else
#define DECISION if
#endif



/************STEP 1: Compute SP02 and HR only OR include respiration rate (RR) (~3-5x increase in computation) */
/* For respiration rate, in the file SPO2.h include the line #define COMPUTE_RR.
 * Comment out #define COMPUTE_RR to run algorithm part 1 every INTERVAL 100 (1 sec) instead of INTERVAL 40 for ~30% computation time savings.
*/
/*********************************************************************************/

/*************STEP 2: Define power vs. SNR option*********************************/
//#define BEST_SNR //max power, best SNR
//#define MID_POWER //2x lower power, 1.4x lower SNR
#define LOW_POWER //4x lower power, 2x lower SNR


/*************STEP 3: Enable/disable SPO2 debugging****************************************
*In Spo2.h define SPO2_DEBUG in order to get SPO2 values that aren't clipped to <100% and >min spo2 %.
*This is useful for calibration.
*********************************************************************************/

extern Gpio_t gpio_a[NUM_GPIO_PERIP];

//variables
uint8_t test_display = DEMO_MODE; //set to DEMO_MODE for normal operation with AGC. CALIBRATION_MODE locks the IR and R current levels.
uint16_t br = 0;
uint16_t temp_br = 0;
uint8_t sample_log = 0;
uint16_t status_read;
extern kalman_t kalman_filters[NUM_KALMAN_FILTERS];
uint8_t tx_buffer[60];
uint16_t num2send;
volatile unsigned char uart2_busy_flag;
extern volatile uint16_t sample_count;
volatile uint8_t uart2_receive_complete_flag;
uint32_t latest_ir_data;
uint32_t latest_r_data;
int16_t IRdat;
int16_t Rdat;
uint8_t do_part1;
uint8_t low_ac_amplitude_cnt = 0;
uint8_t samples_processed = 0;
uint8_t update_display = 0;
uint8_t update_ppg_wave = 0;
display_type_t display_type;

uint8_t count = 0;
uint8_t clear = 0;
uint8_t overflow = 0; //missed sample count is global scope for debugging
uint8_t writeMain[2];
uint16_t Change_Block = 0;
uint8_t fifo_mode = 0;
float heart_beat = 0;
uint8_t demo_stop = 0;
uint32_t BIO_THRESHOLD = 8000; //Minimum biosensor ADC count. Below this sensor exits BIO mode and reverts to proximity sensor "wait for finger" mode
uint16_t MAX_LOW_SAMPLES = 50;
uint8_t delay_adjust = 0;
uint8_t UART_data_reduction = 0;
volatile uint8_t samples_ready = 0;
volatile uint8_t just_woke_up = 0;
void (*p_IntB_Event)(void) = NULL;
void ob1203_spo2_main(void);
unsigned char g_adc_completed = 0;
uint8_t mode = PROX_MODE; //start in prox mode, then switch to HR mode when we detect proximity
const uint8_t meas_ps = 1;
const uint8_t ppg2 = 1; //0 for HR, 1 for SpO2
const uint8_t redAGC = 1;
const uint8_t irAGC = 1;
uint16_t idle_counter = 0;
volatile uint8_t num_low_samples = 0;
static volatile uint16_t t_time = 0;
static volatile uint32_t total_time = 0;
uint8_t sample_cnt = 0;
uint16_t prev_disp_spo2 = 0;
uint8_t use_prev_spo2 = 0; //current SpO2 is too low SNR, use previous
uint8_t use_prev_cnt = 0;
uint8_t reset_alg = 0;
uint8_t comment[30];
float bat_level;

// HWI Variables
extern volatile uint8_t buttonFlag;
bool alarm_flag = true;
bool ALARM1 = false; // spo2 alarm
bool ALARM2 = false; // pr alarm
volatile uint32_t t1, t2, delta_t = 0;
uint8_t SPO2_LIM = 70;
uint8_t PR_LIM = 150;

uint8_t UART_Plot = 1;

obLog ob_log_data = {.heartRate = 0U, .oxigenSat = 0U, .respRate = 0U};

//enums
typedef enum
{
	BATTERY_PERCENT_0 = 1,
	BATTERY_PERCENT_25,
	BATTERY_PERCENT_50,
	BATTERY_PERCENT_75,
	BATTERY_PERCENT_100
} battery_status_t;

//function declarations
void buttonEvent(void);
void check_for_alg_reset(void);
void defaultConfig(void);
void switch_mode(uint8_t prox_bio_mode);
void get_sensor_data(void);
void get_prox_data(void);
void dataEvent(void); //interrupt for biosensor data
void proxEvent(void); //interrupt for proximity sensor
void ob1203_spo2_init(void);
void setup_calibration_mode(void);
void itoa(int n, char s[]);
void user_send_plx_ntf(uint8_t *ledData, int numBytes);


void handleOB1203Interrupt (void)
{
    if (mode == PROX_MODE)
        proxEvent ();
    else if (mode == BIO_MODE)
        dataEvent ();
    //startPoweroffTimer (); //Non necessario nel nostro sistema
    return;
}
/* static void printf_decimal(uart_t *uart, int a)
{
    char temp_buf[10];

    itoa(a, temp_buf);
    printf_string(uart, temp_buf);
}*/

void NOP (void)
{
    return;
}

/**************************************************************************************
 * Name:       Delay
 * Function:   delay specified number of microseconds
 * Parameters: xms (uint16_t) number of microseconds to delay
 * Return:     None
 **************************************************************************************/
/* void Delay(unsigned int xms)
{
	unsigned int x;
	unsigned int y;
	for (x = 0; x < xms; x++)
	{
		for (y = 0; y < 6; y++)
		{
			NOP();
		}
	}
} */

/************************************************************************************
 * Name:       defaultCofig
 * Function:  Configure OB1203 registers. This function gives visibility into the
 * 			 OB1203 register settings.
 * Parameters: None
 * Return:     None
 ************************************************************************************/
void defaultConfig(void) //populate the default settings here
{

#ifndef LEAN_OB1203
	temp_en = TEMP_OFF; 	//temperature sensor settings (hidden registers)
	ls_en = LS_OFF;
	//PS and PPG settings
	ps_sai_en = PS_SAI_OFF;
	ps_pulses = PS_PULSES(3);
	ps_pwidth = PS_PWIDTH(1);
	ps_rate = PS_RATE(5); //5 = 100ms
	ps_avg_en = PS_AVG_OFF;
	ps_can_ana = PS_CAN_ANA_0;
	ps_digital_can = 0;
	ps_hys_level = 0;
#endif
	if (meas_ps)
	{
		ps_current = 0x100;
	}
	else
	{
		ps_current = 0x000;
	}
	//    ps_current = 0;
	if (test_display == CALIBRATION_MODE)
		ps_thres_hi = PS_THRESH_TEST; //configured in OB1203.h
	else
		ps_thres_hi = PS_THRESH_HI;
	ps_thres_lo = 0x00;

	//interrupts
#ifndef LEAN_OB1203
	ls_int_sel = LS_INT_SEL_W;
	ls_var_mode = LS_THRES_INT_MODE;
	ls_int_en = LS_INT_OFF;
	ls_persist = LS_PERSIST(2);
	ps_persist = PS_PERSIST(2);
	ps_logic_mode = PS_INT_READ_CLEARS;
	ppg_pwidth = PPG_PWIDTH(3);				//PPG_PWIDTH(3);
#endif
	ppg_ps_en = PPG_PS_ON;
	ps_int_en = PS_INT_OFF; //turn it on later after display boot.
	//BIO SETTINGS
	//int
	afull_int_en = AFULL_INT_OFF;
	ppg_int_en = PPG_INT_ON;
	//PPG
	ir_current = 0x2FF; //max 1023. 3FF was 1AF
	if (ppg2)
	{
		r_current = 0x1AF; //max 511. 1FF was 1AF
	}
	else
	{
		r_current = 0;
	}
	ppg_ps_gain = PPG_PS_GAIN_1;
#ifndef LEAN_OB1203
	ppg_pow_save = PPG_POW_SAVE_OFF;
	led_flip = LED_FLIP_OFF;
	ch1_can_ana = PPG_CH1_CAN(0);
	ch2_can_ana = PPG_CH2_CAN(0);
#endif

#ifdef BEST_SNR
	ppg_rate = PPG_RATE(1); //1600 SPS
	ppg_avg = PPG_AVG(4);	//16 averages to 100 SPS output data rate for IR and R
#endif
#ifdef MID_POWER
	ppg_rate = PPG_RATE(3); //800 SPS
	ppg_avg = PPG_AVG(3);	//8 averages to 100 SPS output data rate for IR and R
#endif

#ifdef LOW_POWER
	ppg_rate = PPG_RATE(4); //400 SPS
	ppg_avg = PPG_AVG(2);	//4 averages to 100 SPS output data rate for IR and R
#endif



#ifndef LEAN_OB1203
	ppg_freq = PPG_FREQ_PRODUCTION;			//sets the data collection rate to multiples of 50Hz.
	bio_trim = 3;							//max 3 --this dims the ADC sensitivity, but reduces noise
	led_trim = 0x00;						//can use to overwrite trim setting and max out the current
	ppg_LED_settling = PPG_LED_SETTLING(2); //hidden register for adjusting LED setting time (not a factor for noise)
	ppg_ALC_track = PPG_ALC_TRACK(2);		//hidden register for adjusting ALC track and hold time (not a factor for noise)
	diff = DIFF_ON;							//hidden register for turning off subtraction of residual ambient light after ALC
	alc = ALC_ON;							//hidden register for turning off ambient light cancellation track and hold circuit
	sig_out = SIGNAL_OUT;					//hidden register for selecting ambient sample or LED sample if DIFF is off
	fifo_rollover_en = FIFO_ROLL_ON;
	fifo_afull_advance_warning = AFULL_ADVANCE_WARNING(0x0C); //balance early warning versus large sample count
#endif
	//run initialization according to user compile settings
	uint8_t reg_data_trim_LED1;
	uint8_t reg_data_trim_LED2;
	ob1203_i2c_read(REG_DIG_LED1_TRIM, &reg_data_trim_LED1);
	ob1203_i2c_read(REG_DIG_LED2_TRIM, &reg_data_trim_LED2);
	//I2C_r(OB1203_ADDR, REG_DIG_LED1_TRIM, reg_data, 2);
	led1_orig_trim = reg_data_trim_LED1;
	led2_orig_trim = reg_data_trim_LED2;

	if (mode == BIO_MODE)
	{
		ppg2 ? init_spo2() : init_hr();
	}
	else
	{
		ppg_int_en = PPG_INT_OFF;
		init_ps();
	}
}

/************************************************************************************
 * Name:       reset_oximeter_params
 * Function:   runs after a low signal has been detected and resets relevant parameters in main
 * Parameters: None
 * Return:     None
 ************************************************************************************/
void reset_oximeter_params(void) {
	samples_processed = 0;
	sample_cnt = 0;
	do_part1 = 0;
	update_display = 0;
	update_ppg_wave = 0;
	br = 0;
	perfusion_index[0] = 0;
	perfusion_index[1] = 0;
	sample_log = 0;
	use_prev_cnt = 0;
	heart_beat = 0;
	display_spo2 = 0;
	display_hr = 0;
}

/************************************************************************************
 * Name:       switch_mode
 * Function:   changes OB1203 from low power proximity sensor mode to PPG sensing bio mode
 * Parameters: prox_bio_mode (uint8_t) 0 is prox mode, 1 is bio mode
 * Return:     None
 ************************************************************************************/
void switch_mode(uint8_t prox_bio_mode) {
	if (prox_bio_mode == BIO_MODE) {//switch to bio sensor mode
		afull_int_en = AFULL_INT_OFF;
		ppg_int_en = PPG_INT_ON;
		fifo_mode = 0;
		SPO2_init(); //completely reset the algorithm
		//memset(comment,0,sizeof(comment)); //zero the send buffer
		//sprintf(comment,"\r\n");
		//reset LED currents to 75% of maximum
		ir_current = IR_START_CURRENT;
		r_current = R_START_CURRENT;
		target_change = 1;
		ppg_gain_change = 0;
		//init_spo2(); //initialize the sensor
		target_counts[0] = 0; //reset AGC
		target_counts[1] = 0;
		led1_trim = 0x00; //overwrite default prox sensor trim--not used for PPG mode
		led2_trim = 0x00; //overwrite default prox sensor trim--not used for PPG mode
		setDigTrim();
		reset_oximeter_params();
		num_low_samples = 0;
	} else { //switch to proximity sensor mode
		afull_int_en = AFULL_INT_OFF;
		ppg_int_en = PPG_INT_OFF;
		ps_int_en = PS_INT_ON;
		ppg_ps_mode = PS_MODE;
		ppg_ps_en = PPG_PS_OFF;
		setMainConfig();
		init_ps();
		led1_trim = led1_orig_trim; //overwrite default prox sensor trim--not used for PPG mode
		led2_trim = led2_orig_trim; //overwrite default prox sensor trim--not used for PPG mode
		setDigTrim();
		br = 0;
		perfusion_index[0] = 0;
		perfusion_index[1] = 0;
		temp_br = 0;
	}
}

/************************************************************************************
 * Name:       get_sensor_data
 * Function:   reads data from the OB1203 prox register or PPG FIFO data
 * Parameters: none
 * Return:     latest IR data (for PPG waveform display)
 ************************************************************************************/
void get_sensor_data(void)
{
	const uint8_t maxSamples2Read = 10; //FIFO samples, e.g. 4 samples * 3 bytes = 12 bytes (or 2 SpO2 samples) 16 samples is the entire SpO2 buffer.
	uint8_t fifoBuffer[16 * 6];
	uint32_t ppgData[16 * 2];
	uint8_t sample_info[3];
	uint8_t samples2Read = 0;
	uint8_t fifo_reg_data[3];
	uint8_t do_reset_fifo = 0;
	if (afull_int_en)
	{															//slow mode--find out how many samples in buffer
		getNumFifoSamplesAvailable(fifo_reg_data, sample_info); //read the samples fifo registers and figure out how many samples are left
		samples2Read =(sample_info[1] > maxSamples2Read) ? maxSamples2Read : sample_info[1]; //limit the number of samples to the maximum
		overflow = sample_info[2];
	}
	else
	{
		samples2Read = 1; //read one sample
		overflow = 0;
	}
	getFifoSamples(samples2Read << 1, fifoBuffer);
	/* #ifndef SG_CHECK
	user_send_plx_ntf (fifoBuffer, (6 * samples2Read));
	#endif */
	parseFifoSamples(samples2Read << 1, fifoBuffer, ppgData);

	latest_ir_data = ppgData[0];
	latest_r_data = ppgData[1];
	if (ir_in_range && r_in_range)
	{
		//uart2_busy_flag = 0;
		for (int n = 0; n < (overflow >> 1); n++)
		{
			add_sample(ppgData[0], ppgData[1]); //duplicate oldest data to deal with missing (overwritten) samples
			if (sample_count < ARRAY_LENGTH)
				sample_count++; //number of samples in buffer
			missed_sample_count++;
		}
		for (int n = 0; n < samples2Read; n++)
		{															//add samples
			add_sample(ppgData[2 * n], ppgData[2 * n + 1]); //add data to sample buffer when data is in range
#ifdef DEBUG_PRINT_RAW
			LOG("%u", (uint16_t) (display_spo2 / 10));
			LOG(",");
			LOG("%u", display_hr);
			LOG(",");
			LOG("%u", br);
			LOG(",");
			LOG("%u", ppgData[2 * n]);
			LOG(",");
			LOG("%u", ppgData[2 * n + 1]);
			LOG("\n\r");
#endif
			
			if (sample_count < ARRAY_LENGTH)
				sample_count++; //number of samples in buffer
			read_sample_count++;
		}
		/* #ifdef SG_CHECK
			user_send_plx_ntf (fifoBuffer, (6 * samples2Read)); //do this after we have added samples to raw_data
		#endif */
	}
	else
	{
			sample_count = 0;
	}

	if ((latest_r_data > 8000) && (delay_adjust < 10))
		delay_adjust++;

	if (delay_adjust == 10) { //red LED can heat up so let it warm up and droop before AGC
		if (ppg2 && redAGC) {
			do_agc(ppgData[2 * (samples2Read - 1) + 1], 1); //use the most recent sample in the FIFO
		} //enr R AGC case

		if (irAGC) {
			do_agc(ppgData[2 * (samples2Read - 1)], 0); //use the most recent sample in the FIFO
		} //end IR AGC case
	}
	if (update_fifo_mode || update_current) {
		do_reset_fifo = 1;
	}
	if (update_current) {
		if (fifo_mode) {
			reset_alg = 1;
		}
	}
	if (target_change) {
		if ( (ir_current != IR_START_CURRENT) || (r_current != R_START_CURRENT) ) {//if this isn't the initial startup
			if (fifo_mode) { //if we are logging data
				reset_alg = 1;
			}
		}
		target_change = 0;
	}
	if (update_fifo_mode) {
		setIntConfig();
		update_fifo_mode = 0;
		if (ppg_int_en == 0) { //not in fastMode -- switching to collecting data
			reset_kalman_hr = 1; //reset the Kalman filter for SpO2
			reset_kalman_spo2 = 1; //reset the Kalman filter for SpO2
			fifo_mode = 1;
		} else {
			fifo_mode = 0;
		}
	}
	if ( update_current) {
		setPPGcurrent();
		update_current = 0;
	}
	if (ppg_gain_change) {
		setPPG_PSgain_cfg();
		ppg_gain_change = 0;
	}
	if (do_reset_fifo) { //reset the FIFO unless we are going to reset
		resetFIFO();
		do_reset_fifo = 0;
	}
	//switch modes if low signal
	if (ppgData[2 * (samples2Read - 1)] < BIO_THRESHOLD) { // counts low samples when num_low_samples exceeds max low samples mode will switch to prox mode
		num_low_samples++;
	}
	else
	{
		num_low_samples = 0;
	}
	// here the prox sensor starts / stops the measurement
	if (num_low_samples >= MAX_LOW_SAMPLES)
	{
		mode = PROX_MODE;
		switch_mode(mode);
		just_woke_up = 0;
	}
	samples_ready = 0;
} //end get_sensor_data


/************************************************************************************
 * Name:       dataEvent
 * Function:   ISR for OB1203 interrupt in bio mode
 * Parameters: none
 * Return:     none
 ************************************************************************************/
void dataEvent(void)
{
	samples_ready = true;
}

/************************************************************************************
 * Name:       proxEvent
 * Function:   ISR for OB1203 interrupt in proximity mode
 * Parameters: none
 * Return:     none
 ************************************************************************************/
void proxEvent(void)
{
	just_woke_up = true;
}


/************************************************************************************
 * Name:       ob1203_spo2_init
 * Function:   tidying up function including all the init functions for OB1203, filters,
 * 			  display, etc.
 * Parameters: none
 * Return:     none
 ************************************************************************************/
void ob1203_spo2_init(void) {

	k_msleep(1500);

	init_kalman(kalman_filters); //must run before SPO2_init()
	SPO2_init();				 //run after init_kalman()
	defaultConfig(); //do the OB1203 configuration now

	idle_counter = 0;

	ps_int_en = PS_INT_OFF;
	setIntConfig();
	ppg_ps_en = PPG_PS_OFF;
	setMainConfig();
	ps_int_en = PS_INT_ON;
	setIntConfig();
	P1_bit.no6 = 0;
	ppg_ps_en = PPG_PS_ON;
	setMainConfig();
	uart2_receive_complete_flag = 0;
	display_spo2 = 1;
	display_hr = 2;
	br = 3;
	LOG("ob1203_init done!\n\r");
}

void check_for_alg_reset(void) {
	if(reset_alg == 1)
	{
		display_spo2 = 0;
		perfusion_index[1] = 0;
		display_hr = 0;
		br = 0;
		SPO2_init();
		reset_oximeter_params();
		low_ac_amplitude_cnt = 0;
		avg_PI = get_avg_PI(0, &pi_rms_val);
		prev_disp_spo2 = display_spo2;
		reset_alg = 0;
	}
}



/************************************************************************************
 * Name:       ob1203_spo2_main
 * Function:   main function
 * Parameters: none
 * Return:     none
 ************************************************************************************/
void ob1203_spo2_main(void)
{
	//arch_ble_ext_wakeup_on();
	DECISION (1) { //main program loop


		if (mode == PROX_MODE) //dot
		{ //prox mode case
			//*******put sleep command here and register wake on interrupt******
			if (just_woke_up) {
				LOG("Woke up! Switch to BIO_MODE.\n\r");
				mode = BIO_MODE;
				reset_interrupt_ob1203(); //reset the interrupt
				LOG("Interrupt reset\n\r");
				switch_mode(mode); //starts in PPG fast mode
				just_woke_up = 0;
				LOG("SPO2 [%], HR [bpm], RR [bpm], IR Count, Red Count\n\r");
				init_spo2(); //initialize the sensor
			}
		} else {  //bio mode case
			idle_counter = 0;
			DECISION (sample_log < INTERVAL) {
				if (mode == BIO_MODE) {
					if (samples_ready) { //only read data if available (samples_ready is asserted by ISR and cleared by get_sensor_data)

						k_usleep(2400); //depends from ppg_rate
						get_sensor_data();
						samples_processed = true;
						if(fifo_mode == 1)
							sample_log += 10;
					}

				} else { //not bio mode
					#ifdef WHILE_LOOP
						break; //exit loop and go to sleep
					#endif
				}
				


/***********First sample collection interval************************/

				if ((do_part1 == 1) && fifo_mode && (samples_processed == true)) {

					NOP();
					P1_bit.no6 = 1;
					do_algorithm_part1();
					#ifdef DEBUG_PRINT_MISC
						printf_string (UART, "P1");
					#endif
					do_part1 = 2;
					do_algorithm_part2();
					#ifdef COMPUTE_RR
						do_algorithm_part3();
						do_algorithm_part4();
						temp_br = (uint16_t) (breathing_rate1f >> FIXED_BITS);
						br = temp_br; //no averaging
					#endif
						update_display = 1;
					samples_processed = 0;
					P1_bit.no6 = 0;
				}

/*************************Second sample collection interval***********************/


				check_for_alg_reset();
				if (sample_log == INTERVAL) {
					#ifdef DEBUG_PRINT_MISC
						LOG ("I");
					#endif
					#ifdef DEBUG_PRINT_READING
					#ifdef COMPUTE_RR
						// Print meaningful readings only
						if ((display_spo2 >= 10) && (display_hr != 0))
						{
							LOG("%u", (uint16_t) (display_spo2 / 10));
							LOG(",");
							LOG("%u", display_hr);
							LOG(",");
							LOG("%u", br);

							setOxigenSaturation(display_spo2 / 10);
							setHearthRate(display_hr);
							setRespirationRate(br);
						}
					#else
					// Print meaningful readings only
						if ((display_spo2 >= 10) && (display_hr != 0))
						{
							LOG("SPO2=");
							LOG("%d", (uint16_t) (display_spo2 / 10));
							LOG( " %, HR=");
							LOG("%d", display_hr);
							LOG(" bpm\n\r");
						}
					#endif
					#endif
					do_part1 = 1;
					#ifndef WHILE_LOOP
						sample_log = 0;
					#endif
					samples_processed = false;
				}
			} //end sample collection loop
			#ifdef WHILE_LOOP
				sample_log = 0;
			#endif
		} //end bio mode case
	} //end while (1)
} //end main


uint8_t getOxigenSaturation(void)
{
	return ob_log_data.oxigenSat;
}

uint8_t getHearthRate(void)
{
	return ob_log_data.heartRate;
}

uint8_t getRespirationRate(void)
{
	return ob_log_data.respRate;
}

void setOxigenSaturation(uint16_t SPO2)
{
	ob_log_data.oxigenSat = (uint8_t)SPO2;
}

void setHearthRate(uint16_t hr)
{
	ob_log_data.heartRate = (uint8_t)hr;
}

void setRespirationRate(uint16_t br)
{
	ob_log_data.respRate = (uint8_t)br;
}