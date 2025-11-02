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

/* Algorithm for heart rate, SpO2 and respiratory rate (RR)
 * See Renesas app note on OB1203 algorithm for details.
 * Compatible with 16 bit processor (minimal float operations) with 32 bit fixed point math capability (e.g. RL78)
 */

#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include "SPO2.h"
#include "OB1203.h"
#include "KALMAN.h"
#include "oximeter.h"
#include <math.h>
#ifdef USE_SG
#include "SAVGOL.h"
#endif

extern int16_t IRdat; //debug
extern int16_t Rdat; //debug
volatile uint16_t data_ptr;
int32_t mean1f[2];
uint16_t indx;
uint16_t indx1;
uint32_t first_data;
#ifdef USE_RP2P
	float R_p2p; //R value used with successful peak detection
#endif

float R; //R value used for backup SpO2 calculation using RMS
float r; //mediated R value
uint32_t ppg_rms[2]; //rms value in fixed precision
float perfusion_index[2];
uint16_t current_spo21f; //most recent SpO2 calculation in percent and fixed precision
uint16_t current_hr1f; //most recent heart rate value in BPM and fixed precision
volatile uint16_t sample_count; //keeps track of whether the sample buffer is full or not. If full then alg runs.
volatile uint32_t read_sample_count; //keeps track of total number of samples collected
volatile uint32_t missed_sample_count;
uint32_t prev_sample_count;
uint32_t prev_missed_samples;
uint16_t read_samples;
uint16_t missed_samples;
uint8_t do_rr_alg;
int32_t alg_start_sample_count; //records the number most recent sample when the algorithm starts
int32_t prev_alg_start_sample_count; //remembers the sample count stfart position of the previous alg run
int16_t b2b1f;
int16_t trial_time;
volatile uint8_t reset_kalman_hr; //flag to reset kalman filter for HR
volatile uint8_t reset_kalman_spo2; //flag to reset kalman filter for SpO2
uint16_t display_spo2; //value output to display
uint16_t display_hr; //value output to display
uint8_t samples2avg; //length of moving average filter for heart rate calculations
uint8_t ppg_fir_filter_length;
int32_t prev_ir_peak_x1f = 0;
int32_t prev_ir_peak_y = 0;
#ifdef USE_R_P2P
int32_t prev_r_peak_y = 0;
int32_t r_peak_norm;
int32_t r_peak_amp; //from simple_peak_find and get_peak_height
#endif
uint8_t systole_found;
int32_t systole2; //for tracking AC sinus rhythm
int32_t hr_data_buffer[MAX_BREATH_ARRAY_LENGTH];
uint8_t hr_data_buffer_ind;
uint32_t breathing_rate1f; //breaths per minute with fixed precision
int16_t iir_avg[NUM_RR_FILTERS];
int16_t iir_rms[NUM_RR_FILTERS];
int16_t iir_rms_smooth[NUM_RR_FILTERS];
uint8_t rr_filter_lens[NUM_RR_FILTERS]; //values are set in the class init function
uint8_t rr_filter_spans[NUM_RR_FILTERS];
int16_t alg_count;
uint8_t max_filter;
uint8_t rr_display_num2avg;
float pi_rms_val = 0;
float avg_PI = 0;
//declaring these large arrays in global scope to limit stack usage
int16_t AC1f[2][ARRAY_LENGTH]; //including 4 bits fixed point after subtracting local mean (max AC amplitude (half of P2P signal must be less than 2^(15-4) = 2^11 = 2048)
int16_t raw_data[2][ARRAY_LENGTH];
#ifdef USE_R_P2P
int32_t r_ac_filtered[INTERVAL+1];
#endif
uint16_t period2use1f;
uint16_t b2b_rms_norm1f;

#ifndef NO_TRIANGLE_FILTER
	int32_t ac_filtered[INTERVAL + 1];
	int16_t ppg_falltime1f;
	int32_t ir_peak_amp;
	int32_t ir_peak_norm;
	int16_t prev_type = 0;
	uint8_t valley_detected = 0;
	int32_t systole; //systole peak amplitude (single sided, not peak height difference from diastole) for tracking DC sinus rhythm
	uint8_t new_fir_length;
	uint16_t prev_ppg_fir_filter;
	int32_t temp_ir_peak_norm;
	int32_t temp_peak_amp;
	int16_t filter[MAX_TRIANGLE_FILTER_LENGTH]; //used both for ppg and breath FIR filters
	int32_t temp_ir_peak_norm;
	int32_t temp_ir_peak_amp;
#endif
int32_t rr_filter[MAX_BREATH_FILTER_SPAN];
int32_t lin_buffer[MAX_BREATH_ARRAY_LENGTH];
int32_t detrended[MAX_BREATH_FILTER_SPAN];
uint8_t baseline_sign_changes[NUM_RR_FILTERS]; //RR sign changes
uint8_t zero_crossings[NUM_RR_FILTERS]; //RR zero crossings
int16_t badness[NUM_RR_FILTERS]; //calc'd as rms/sign_changes in baseline (flatness of baseline)
uint8_t max_fom; //min badness
uint8_t filter_tracker;
uint8_t current_filter;
uint8_t char_array_iir_initialized;

#ifdef USE_PI
int32_t pvi;
int32_t pvi_avg;
#endif

#ifdef USE_SG
uint8_t sg_interval = SG_INT;
int16_t y_arr[6 + INTERVAL + NUM2AVG - 1]; //assuming read samples will not exceed more than 6 of the expected value
uint8_t persist_up = 0;
uint8_t persist_down = 0;
#endif
uint8_t num_samples;
uint8_t bad_crossing_cnt = 0;

#ifdef USE_RR_DISPLAY_AVG
int16_t rr_display_avg_buffer[RR_DISPLAY_NUM2AVG];
int16_t rr_display_avg_cnt = 0;
int16_t rr_display_avg_buffer_ind = 0;
#endif

uint32_t rr_current_monitor1f = 0; //alg runs per breath
int16_t hr_zc;
int16_t est_hr_period_from_zc1f;
uint16_t hpf_array_len;
uint8_t rr_buffer_full;
uint8_t max_rr_filter;
int32_t max_position[2];
int16_t max_value[2];
int32_t min_position[2];
int16_t min_value[2];
int32_t diastole_position[2];
int16_t diastole_value[2];
int32_t systole_position[2];
int32_t prev_systole_position[2];
int16_t systole_value[2];
int16_t beat_amp[2];
int16_t beat_amps[2][MAX_BEATS_PER_INTERVAL]; //most beats to detect (can't do more than 3 because of max heart rate)
int16_t beat_amp_sum[2]; //use to calculate average beat amp in interval for high hr
uint8_t beat_cnt[2];
uint16_t beats_found;
uint8_t num_window_samples = 0;
uint8_t max_cnt[2]; //number of samples in a row for this max
uint8_t min_cnt[2]; //number of samples in a row for this min
uint8_t window_width;
uint16_t beat_periods[MAX_BEATS_PER_INTERVAL]; //keeps track of the recent heart beats
uint8_t beat_ptr[2];
uint16_t beat_sum; //sum of beat periods divide by number of beats to get average beat period
int32_t baseline_sum[2];
uint32_t data_cnt = 0;
int8_t baseline_cnt;
uint16_t alg_start_data_ptr; //raw data pointer at start of algorithm
int32_t mean[2]; //don't calc perfusion if this is zero
uint32_t sum_abs[2][NUM_INTERVALS_FOR_RMS];
uint8_t sum_abs_ptr = 0;
int16_t flat_data[2];
uint8_t sum_abs_cnt = 0;
uint8_t prev_window_width = 0;
uint8_t max_found[2];
uint8_t min_found[2];
int32_t systole_trend;
int32_t diastole_trend;
int8_t trend_iir_divisor_bits = 3; //0-95% in 20 samples or about 8 seconds
int16_t pressure_factor;
uint16_t window_beat_period1f;


/************************************************************************************
 * Name:       SPO2_init
 * Function:   function for initializing and resetting algorithm parameters
 * 			  call after initializing kalman filters
 * Parameters: none
 * Return:     none
 ************************************************************************************/
void SPO2_init(void)
{/*class initializer*/
#ifndef NO_TRIANGLE_FILTER
	uint8_t new_b2b;
	ir_peak_amp = 0;
	prev_ir_peak_x1f = 0;
	prev_ir_peak_y = 0;
	prev_type = 0;
	valley_detected = 0;
	ir_peak_amp = 0;
	ir_peak_norm = 0;
	systole = 0;
	temp_ir_peak_norm = 0;
	temp_peak_amp = 0;
	new_b2b = 0;
	fixed_filter_run_cnt = 0;
	uint8_t fixed_filter_run_cnt;
	uint8_t fir_lengths[3];
#endif
	data_ptr = 0;
	reset_kalman_hr = 1;
	reset_kalman_spo2 = 1;
	period2use1f = 0;
#ifdef USE_R_P2P
	r_peak_amp = 0;
	r_peak_norm = 0;
	prev_r_peak_y = 0;
#endif
	b2b1f = 0;
	systole_found = 0;
	period2use1f = 0;
	systole2 = 0;
	hr_zc = 0;
	est_hr_period_from_zc1f = 0;
#ifdef USE_SG
	sg_interval = SG_INT;
	init_savgol(RED, sg_interval);
	init_savgol(IR, sg_interval);
	persist_up = 0;
	persist_down = 0;
	num_samples = 0;
#endif
	const uint8_t temp_arr1[] =
	{ 12, 16, 20, 24, 28 };
	const uint8_t temp_arr2[] =
	{ 19, 25, 32, 38, 45 }; //e.g. 1.6 x rr_filter_lens
	rr_display_num2avg = RR_DISPLAY_INITIAL_NUM2AVG;
	for (int n = 0; n < NUM_RR_FILTERS; n++)
	{
		rr_filter_lens[n] = temp_arr1[n];
		rr_filter_spans[n] = temp_arr2[n];
	}
	do_rr_alg = 0;
	char_array_iir_initialized = 0;
	breathing_rate1f = 0;
	//these variables are for counting number of samples collected between runs of the algorithm.
	sample_count = 0;
	alg_start_sample_count = 0;
	prev_alg_start_sample_count = 0;
	prev_sample_count = 0;
	prev_missed_samples = 0;
	read_sample_count = 0;
	missed_sample_count = 0;
	hr_data_buffer_ind = 0;
	current_filter = 0;
	filter_tracker = 0;
	reset_kalman(zc_filt);
	reset_kalman(hr_filt);
	reset_kalman(spo2_filt);
	reset_kalman(rr_filt);
	reset_kalman(b2b_filt);
#ifndef NO_TRIANGLE_FILTER
	reset_kalman(irp_filt);
#endif
	kalman_filters[hr_filt].max_kalman_length = 4; //start out with a short average on HR and SpO2
	kalman_filters[spo2_filt].max_kalman_length = 4; //start out with a short average on HR and SpO2
	uart2_busy_flag = 0;
	kalman_filters[b2b_filt].max_outlier_cnt = 1; //temporarily make this smaller in case of a bad initial grab
	breathing_rate1f = 0;
	avg_PI = get_avg_PI(0, &pi_rms_val); //reset PI average
	rr_buffer_full = 0;
	alg_count = 0;
	hpf_window_peak_detect_init(); //initialize the variables for window peak detect method

#ifdef USE_RR_DISPLAY_AVG
	rr_display_avg_cnt = 0;
	rr_display_avg_buffer_ind = 0;
#endif
	resetFIFO();
#ifdef USE_PVI
	pvi = 0;
	pvi_avg = 0;
#endif
}

/************************************************************************************
 * Name:       do_algorithm_part1
 * Function:   first part of SPO2,HR and RR algorithm. Algorithm run time may be longer than the
 *             time between OB1203 data ready interrupts, so algorithm is split into parts to allow getting
 *             data from OB1203 in the middle of the algorithm.
 *             Copies data from circular buffers to linear arrays for filtering.
 *             Performs the FIR filtering for the beat to beat detection algorithm.
 * Parameters: none
 * Return:     none
 ************************************************************************************/
void do_algorithm_part1(void)
{/*This gets the mean levels, copies AC values into arrays and does DC and slope removal
 variance or RMS calculation for SpO2 if there are enough samples.*/
	alg_start_sample_count = read_sample_count;
	read_samples = read_sample_count - prev_sample_count;
	prev_sample_count = read_sample_count;
	missed_samples = missed_sample_count - prev_missed_samples;
	//Debug_OLED_display_update((uint16_t) (read_samples), (uint16_t) (missed_samples), 5.0, 0, 0);
	prev_missed_samples = missed_sample_count;
	indx1 = data_ptr; //capture the current data pointer value
#ifndef NO_TRIANGLE_FILTER
	uint8_t num_slopes = 3;
	int16_t slopes[3] ={ 2, 0, -2 };
	uint8_t subtract_avg = 0;
	uint16_t kalman_hr_period;
	int16_t start_val;
#endif
	if (alg_start_sample_count >= ARRAY_LENGTH + STABILITY_PERIOD)
	{
		get_DC(); //calculate DC level
		copy_data(); //copies data to AC1f[n] array (extended precision) and removes DC
#ifndef USE_WINDOW_HR
		if (period2use1f < (MIN_HR_PERIOD << FIXED_BITS)
				|| (period2use1f > (MAX_HR_PERIOD << FIXED_BITS)))
		{ //changed this to symmetrical triangle--it filters dicrotic notch better than asymmetric matched filter
			fir_lengths[0] = (uint8_t) (DEFAULT_GUESS >> 1); //rising slope portion (50%)
			fir_lengths[1] = 1;
			fir_lengths[2] = fir_lengths[0] - 1; //falling slope portion (50%)
		}
		else if (fixed_filter_run_cnt == 0)
		{
			new_fir_length = ppg_fir_filter_length;
			//More lag, more stable
			kalman_hr_period = (uint16_t) (((uint32_t) SAMPLE_RATE_PER_MIN)
					<< FIXED_BITS) / (uint32_t) _K_F[hr_filt].kalman_avg;
			//Faster acquisition, less stable
//			kalman_hr_period = (uint32_t)period2use1f>>FIXED_BITS;
			new_fir_length += ((int16_t) kalman_hr_period
					- (int16_t) new_fir_length) >> 1; //a proportional gain loop to half the distance from the current FIR filter length to the current heart rate.
			new_fir_length = new_fir_length > MAX_HR_PERIOD ? MAX_HR_PERIOD : new_fir_length;
			fir_lengths[0] = (uint8_t) (new_fir_length >> 1); //rising slope portion (50%)
			fir_lengths[1] = 1;
			fir_lengths[2] = fir_lengths[0] - 1; //falling slope portion (50%)
			fixed_filter_run_cnt++;
		}
		if (fixed_filter_run_cnt == FIXED_FILTER_RUNS)
			fixed_filter_run_cnt = 0;
		ppg_fir_filter_length = fir_lengths[0] + fir_lengths[1]
				+ fir_lengths[2];
		start_val = -(fir_lengths[0] - 1);
		if (period2use1f > 0)
		{ //for beat to beat detection. This takes about 15ms. So if you aren't doing breath detection turn it off. (Longer for slower beats.)
#ifdef USE_R_P2P
		triangle_filter_new_arr(&AC1f[RED][SAMPLE_LENGTH-ppg_fir_filter_length], (uint8_t) (INTERVAL+ppg_fir_filter_length), r_ac_filtered, num_slopes, slopes, fir_lengths, start_val, subtract_avg);
#endif
			triangle_filter_new_arr(
					&AC1f[IR][SAMPLE_LENGTH - ppg_fir_filter_length],
					(uint8_t) (INTERVAL + ppg_fir_filter_length), ac_filtered,
					num_slopes, slopes, fir_lengths, start_val, subtract_avg);
			peak2peak(ac_filtered); //returns b2b sample time differences in spo2.b2b1f and also ppg_falltime. ppg amplitude can be calculated as well (instead of RMS)
		}
#endif
	}
}

/************************************************************************************
 * Name:       do_algorithm_part2
 * Function:   second part of SPO2,HR and RR algorithm. Calculates SPO2 from RMS and HR from threshold crossing.
 * Parameters: none
 * Return:     none
 ************************************************************************************/
void do_algorithm_part2(void)
{
	/*This runs the threshold crossing algorithm and does SpO2 calculation and heart rate calculation. The algorithm
	 was split in half to allow a non-RTOS machine to take a break to collect samples
	 from the OB1203 buffer.*/
	extern uint16_t t_read(void);
	uint8_t hr_zc_p; //positive threshold crossings
	uint8_t hr_zc_n; // negative threshold crossings

#ifdef USE_WINDOW
	hpf_window_peak_detect();
#ifdef USE_WINDOW_RMS
	get_rms_from_sum_abs();
#endif
	get_dc_from_baseline();
	get_pressure();
#endif
	if (alg_start_sample_count >= ARRAY_LENGTH + STABILITY_PERIOD)
	{ //original algorithm part 2 (RMS-based)
		alg_count++; //increment the algorithm run count. Like a 1 second tick. Keeps track of peak and valley positions.
		high_pass_filter((uint16_t) HPF_BITS, &hpf_array_len);
#ifndef USE_WINDOW_RMS
	#ifdef USE_CLASSIC_RMS
		get_rms_classic(hpf_array_len, hpf_array_len);
	#else
		get_rms_simple(hpf_array_len, hpf_array_len); //for R ratio of ratios, PI and SpO2 calculation
	#endif
#endif
		//get rough and reliable estimate of heart rate using zero crossings relative to a threshold at 1/8 of max signal in the center half of the IR data buffer
		hr_zc_p = (int16_t) count_threshold_crossings_int16(&AC1f[IR][0],
				hpf_array_len, 1);
		hr_zc_n = (int16_t) count_threshold_crossings_int16(&AC1f[IR][0],
				hpf_array_len, 0);

		if ( (kalman_filters[hr_filt].kalman_avg >> FIXED_BITS) > USE_HIGHER_CROSSING_COUNT_HR_BPM)
		{
			hr_zc = (hr_zc_p > hr_zc_n) ? hr_zc_p : hr_zc_n; //pick the higher of the two threshold crossing counts (missing beats due to breathing is higher risk)
		}
		else
		{
			hr_zc = (hr_zc_n < hr_zc_p) ? hr_zc_n : hr_zc_p; //pick the lower of the two threshold crossing counts (overcounting due to dicrotic notch is higher risk)
		}
		if (hr_zc > 0)
		{
			est_hr_period_from_zc1f = ((hpf_array_len << FIXED_BITS) / hr_zc)
					* 2;
			if (est_hr_period_from_zc1f > (int16_t) MAX_HR_PERIOD << FIXED_BITS)
			{
				est_hr_period_from_zc1f = (int16_t) MAX_HR_PERIOD << FIXED_BITS;
			}
			else if (est_hr_period_from_zc1f
					< (int16_t) MIN_HR_PERIOD << FIXED_BITS)
			{
				est_hr_period_from_zc1f = (int16_t) MIN_HR_PERIOD << FIXED_BITS;
			}
		}
		if (alg_count == MIN_ALG_RUNS_SWITCH_TO_LONGER_AVG)
		{
			kalman_filters[hr_filt].kalman_ind =
					kalman_filters[hr_filt].kalman_length;
			kalman_filters[spo2_filt].kalman_ind =
					kalman_filters[spo2_filt].kalman_length;
			kalman_filters[hr_filt].max_kalman_length = HR_KALMAN_LENGTH;
			kalman_filters[spo2_filt].max_kalman_length = SPO2_KALMAN_LENGTH;
		}
		run_kalman(zc_filt, est_hr_period_from_zc1f, NO_RATIO);

#ifdef USE_R_P2P
		if( ir_peak_norm > 0 )
		{

			perfusion_index[RED] = (float)((r_peak_norm*500)>>FIXED_BITS) / (float)( (mean1f[RED]>>FIXED_BITS)+(int32_t)(target_counts[1])); //in % peak to peak (5 is normalization for the triangle filter, 100 is percent)
			perfusion_index[IR] = (float)((ir_peak_norm*500)>>FIXED_BITS) / (float)( (mean1f[IR]>>FIXED_BITS)+(int32_t)(target_counts[0]));//in % peak to peak
			calc_R_p2p();
			calc_spo2();
		}
		else if (ppg_rms[IR] > 0)
		{
			perfusion_index[RED] = (float)((ppg_rms[RED]*282)>>FIXED_BITS) / (float)( (mean1f[RED]>>FIXED_BITS)+(int32_t)(target_counts[1])); //in % peak to peak (2.81 is 2*sqrt(2) and 100 is percent)
			perfusion_index[IR] = (float)((ppg_rms[IR]*282)>>FIXED_BITS) / (float)( (mean1f[IR]>>FIXED_BITS)+(int32_t)(target_counts[0]));//in % peak to peak
		}
#else

#ifdef USE_NOISE_CORRECTION //extends useful range of SpO2 at low PI -- MAX_NOISE must be characterized per hardware and supply source.
		//Can cause jumping in ppg_rms values when signal gets close to noise because if noise is bigger then the subtraction won't occur
		do_noise_correction();
#endif
		calc_R(); //calc PI and R ratio of ratios
		calc_spo2();
#endif
		calc_hr();
#ifdef USE_SG
		set_sg_interval();
#endif
#ifdef USE_PVI
		get_pvi(hpf_array_len, period2use1f);
#endif
		run_kalman(hr_filt, current_hr1f, USE_RATIO); //this is an average of the heart rate from multiple algorithm runs that produces a medically relevant value.
		//The effective filter length is slightly longer when we apply the ZC and B2B filter, which does some pre-averaging. To first order add the filter lengths in quadrature sqrt(8^2+3^3) = 8.5 sec
		run_kalman(spo2_filt, current_spo21f, NO_RATIO); //this is a traditional several second flat average of the heart rate that produces a medically relevant value. 9-10 seconds matches the older Nellcor reference meter best. Newer Nellcor and Masimo devices average 5 pulses.
		display_spo2 = (_K_F[spo2_filt].kalman_avg * (uint16_t)10)>>FIXED_BITS;
		display_hr = _K_F[hr_filt].kalman_avg >> FIXED_BITS;
		//rounding
		int16_t spare_change = _K_F[hr_filt].kalman_avg & (int16_t)0x0007; //look at lowest 3 bits
		if (spare_change >= 4)
			display_hr += 1; //round up
	}
	else
	{
		period2use1f = 0;
		display_spo2 = 0;
		display_hr = 0;
	}

}


/************************************************************************************
 * Name:       copy_data
 * Function:   copies data from a fifo buffer into an ordered array
 * Parameters: channel: 0=red, 1=IR IR is run second because we use the IR channel data
 *             for RR calculations
 * Return:     none
 ************************************************************************************/
void copy_data(void)
{
	/*copies all data from the raw_data buffers to temporary buffer
	 * Output is AC1f-->extended precision array
	 * this data is oldest first (like viewing captured data on a screen)
	 * */
	indx = data_ptr;
	for (int n = 0; n < ARRAY_LENGTH; n++)
	{
		AC1f[RED][n] = raw_data[RED][indx]; //load the AC data into an array.
		AC1f[IR][n] = raw_data[IR][indx]; //load the AC data into an array.
		indx++;
		if (indx == ARRAY_LENGTH)
			indx = 0; //loop back
	}
}

/************************************************************************************
 * Name:       get_DC
 * Function:   adds up values in data array to get the mean, in extended precision
 * Parameters: none
 * Return:     none
 ************************************************************************************/
void get_DC(void)
{
	/*calculates the mean DC level being subtracted in mean and residual DC level
	 for each channel and stores is in res_dc. THe mean is used for SpO2 calculations.
	 There is a lag in the mean and rms but this should not be significant as the mean
	 is quite constant and changes in SpO2 are usually due to rms.*/
	for (uint8_t channel = 0; channel < 2; channel++)
	{
		mean1f[channel] = 0; //get the running mean
		for (uint16_t n = 0; n < ARRAY_LENGTH; n++)
		{
			mean1f[channel] += raw_data[channel][n];
		}
		mean1f[channel] = (mean1f[channel] << FIXED_BITS)
				/ (int32_t) ARRAY_LENGTH;
	}
}

/************************************************************************************
 * Name:       uint_sqrt
 * Function:   32 bit fixed point square root method
 * Parameters: val
 * Return:     square root of val
 ************************************************************************************/
uint32_t uint_sqrt(uint32_t val)
{
	//integer sqrt function from http://www.azillionmonkeys.com/qed/sqroot.html
	uint32_t temp, g = 0, b = 0x8000, bshft = 15;
	do
	{
		if (val >= (temp = (((g << 1) + b) << bshft--)))
		{
			g += b;
			val -= temp;
		}
	} while (b >>= 1);
	return g;
}

#ifdef USE_R_P2P
void calc_R_p2p(void)
{
	/*an error of 0.01 in R is an error of about 0.25% in SpO2. So we want to keep
	 at least 8 bits of precision in R
	 for a huge RMS value like 2056 for IR and 1024 for R.
	 IR: (11 bits+4bits fp=15bits) we  shift 17 bits to 32 bits
	 R: (10 bits+4bits fp=14bits) we shift 17 bits to 31 bits
	 then we divide by the mean ~2e5, (18bits) which leaves 14 bits for IR and 13 for red.
	 We can then shift the red that by 12 bits before we divide by the denominator all 13 bits.
	 Now consider a minimum rms of 32 (5 bits) for R and 64 bits for IR
	 IR: 6bit+4bits FP=10bits. We shift by 17 bits to 27 bits
	 R: 5bit+4bits FP=9bits. We shift by 17 bits to 26 bits
	 then we divide by 18 bits which leaves 8 bits. This is bare bones
	 a 3 fixed point (nibble) shifts*/
	R_p2p = ((float)r_peak_amp/(float)((mean1f[RED]>>FIXED_BITS)+(int32_t)(target_counts[1]))) / ( (float)ir_peak_amp/(float)((mean1f[IR]>>FIXED_BITS)+(int32_t)(target_counts[0]))); //target_counts array has red as 1 and IR as 0 -- opposite from algorithm
}
#endif

/************************************************************************************
 * Name:       calc_R
 * Function:   Calculate the ratio of ratios R used in SPO2 (R_AC/R_DC) / (IR_AC/IR_DC)
 * Parameters: uint8_t factor -- scale factor for target counts
 * Return:     none
 ************************************************************************************/
void calc_R(void)
{
	/*an error of 0.01 in R is an error of about 0.25% in SpO2. So we want to keep
	 at least 8 bits of precision in R
	 for a huge RMS value like 2056 for IR and 1024 for R.
	 IR: (11 bits+4bits fp=15bits) we  shift 17 bits to 32 bits
	 R: (10 bits+4bits fp=14bits) we shift 17 bits to 31 bits
	 then we divide by the mean ~2e5, (18bits) which leaves 14 bits for IR and 13 for red.
	 We can then shift the red that by 12 bits before we divide by the denominator all 13 bits.
	 Now consider a minimum rms of 32 (5 bits) for R and 64 bits for IR
	 IR: 6bit+4bits FP=10bits. We shift by 17 bits to 27 bits
	 R: 5bit+4bits FP=9bits. We shift by 17 bits to 26 bits
	 then we divide by 18 bits which leaves 8 bits. This is bare bones
	 a 3 fixed point (nibble) shifts*/
#ifdef USE_RMS_PI
	//PI in % peak to peak (2.81 is 2*sqrt(2) and 100 is percent * 1.25 for typical difference between avg abs value and RMS)
	perfusion_index[RED] = ((( float)(((uint32_t)354 * ppg_rms[RED])>>FIXED_BITS)) / ((float) (mean[RED] + (int32_t)target_counts[1])));
	perfusion_index[IR] = (((float)(((uint32_t)354*ppg_rms[IR])>>FIXED_BITS)) / ((float) (mean[IR] + (int32_t)target_counts[0])));
	R = perfusion_index[RED] / perfusion_index[IR];
#elif defined(USE_WINDOW_P2P)
	if(beat_amp[RED] > 0 && beat_amp[IR]>0)
	perfusion_index[RED] = ((float)(((int32_t)beat_amp[RED])*(int32_t)100)) / ((float) (mean[RED] + (int32_t)target_counts[1]));
	perfusion_index[IR] =  ((float)(((int32_t)beat_amp[IR])*(int32_t)100)) / ((float) (mean[IR] + (int32_t)target_counts[0]));
	R = perfusion_index[RED] / perfusion_index[IR];
#else
	R = ((float) ppg_rms[RED]
				/ (float) ((mean1f[RED] >> FIXED_BITS)
						+ (int32_t) (target_counts[1])))
				/ ((float) ppg_rms[IR]
						/ (float) ((mean1f[IR] >> FIXED_BITS)
								+ (int32_t) (target_counts[0])));
#endif

#ifndef USE_RMS_PI
#ifndef USE_WINDOW_P2P
	perfusion_index[RED] =
			((float) ((int32_t) ppg_rms[RED] * (int32_t) 352))
					/ (float) ((mean1f[RED] >> FIXED_BITS)
							+ (int32_t) (target_counts[1])); //in % peak to peak (2.81 is 2*sqrt(2) and 100 is percent * 1.25 for typical difference between avg abs value and RMS)
	perfusion_index[IR] = ((float) ((int32_t) ppg_rms[IR] * (int32_t) 352))
			/ (float) ((mean1f[IR] >> FIXED_BITS)
					+ (int32_t) (target_counts[0])); //in % peak to peak
#endif
#endif

#ifdef USE_PRESSURE_CORRECTION
	int16_t use_pf;
	static uint8_t ok_to_use_pc = 1;
	if(_K_F[hr_filt].kalman_avg>>FIXED_BITS > HR_FOR_PRESSURE_CORRECTION_UPPER_THRESH)
	{
		ok_to_use_pc = 0;
	}
	else if (_K_F[hr_filt].kalman_avg>>FIXED_BITS < HR_FOR_PRESSURE_CORRECTION_LOWER_THRESH)
	{
		ok_to_use_pc = 1;
	}
	
	if( ok_to_use_pc == 1)
	{
		if (pressure_factor > (int16_t)PRESSURE_FACTOR_MAX)
		{
			use_pf = (int16_t)PRESSURE_FACTOR_MAX;
		}
		else
		{
			use_pf = pressure_factor;
		}
		if (perfusion_index[IR] > (float)MIN_PI_FOR_PRESSURE_CORRECTION)
		{
			if (use_pf >= (int16_t)PRESSURE_FACTOR_THRESHOLD)
			{
				R -= ((float)(( use_pf - (int16_t)PRESSURE_FACTOR_THRESHOLD)/(int16_t)PRESSURE_SLOPE_DENOM))/(float)100;
			}
		}
	}
}
#endif


/************************************************************************************
 * Name:       calc_spo2
 * Function:   Calculates the SPO2 level using the ratio of ratios or "R" value using the
 * 			  "R" curve calibration values defined in SP02.h. R is calculated in calc_R()
 * Parameters: none
 * Return:     none
 ************************************************************************************/
void calc_spo2(void)
{

	float spo2 = 0;
	float c[3] =
	{ Rconstant, Rlinear, Rsquare };

#ifdef USE_R_P2P
	r = R_p2p > 0 ? R_p2p : R;
#else
	r = R;
#endif
	if (r > 0)
	{
		spo2 = c[0] + c[1] * r + c[2] * r * r;
		current_spo21f = (int16_t) (spo2 * (1 << FIXED_BITS));
#ifndef SPO2_DEBUG //constrain SPO2 values
		current_spo21f =
				((current_spo21f >> FIXED_BITS) > 100) ?
						100 << FIXED_BITS : current_spo21f;
		current_spo21f =
				((current_spo21f >> FIXED_BITS) < MIN_SPO2) ?
				MIN_SPO2 << FIXED_BITS :
																current_spo21f;
#endif
	}
}

/************************************************************************************
 * Name:       calc_hr
 * Function:   Calculates heart rate based on arbitration of two hr calculations:
 *			  the zero crossings, which indicates the signal periodicity.
 * 			  and a triangle filter estimate of the beat to beat period using systole detection.
 *             While the peak detection method is more accurate and sufficient for signals with good SNR,
 *             the zero crossing method is more robust to weird signals and low SNR.
 *             The input signals for the ZC estimate and b2b estimated are the respective
 *             kalman filtered values. The arbitration between which to use is done in compar_hr().
 *             The output heart rate is yet another kalman average of current_hr1f.
 *             The average is performed by a zero order Kalman (outlier) filter, since sometimes
 *             this arbitration will get tricked and an outlier will need to be thrown out.
 *             Zero values input to the kalman increase the alg_fail_cnt and do not contribute to the average.
 *             High enough alg fail count will reset the algorithm.
 * Parameters: none
 * Return:     none
 ************************************************************************************/
void calc_hr(void)
{/*Calculates heart rate from a beat periodicity (samples per period aka "offset" in fixed precision*/

#ifdef USE_WINDOW_HR
	b2b1f = window_beat_period1f;
	if (beats_found > 1)
	{
		run_kalman(b2b_filt, b2b1f, NO_RATIO); //this is a short duration filter designed to snag bad n function inputs and replace them with reasonably close values in time.
	}
#else
	if ((new_b2b == 1) && (b2b1f > 0))
	{
		run_kalman(b2b_filt, b2b1f, NO_RATIO); //this is a short duration filter designed to snag bad n function inputs and replace them with reasonably close values in time.
		new_b2b = 0;
	}
#endif
	period2use1f = compare_hr(est_hr_period_from_zc1f, b2b1f);
//	period2use1f = kalman_filters[zc_filt].kalman_avg;
//	period2use1f = kalman_filters[b2b_filt].kalman_avg;
	if (period2use1f > 0)
	{
		current_hr1f =
				((uint32_t) ((uint32_t) SAMPLE_RATE_PER_MIN << FIXED_BITS)
						<< FIXED_BITS) / (uint32_t) period2use1f;
	}
	else
	{
		current_hr1f = 0;
	}
}

/************************************************************************************
 * Name:       add_sample
 * Function:   call to add new IR and R data to the data buffer. This function removes the target count level
 * 			  which reduces the number of required bits to represent the signal, allowing us to use int16.
 * 			  This provides a huge speedup and RAM savings.
 * 			  It also means that we can't let the signal differ by more than 2^15 counts from the target level.
 * 			  This is done in the AGC loop in OB1203 code.
 * Parameters:
 uint32_t ir_data
 uint32_t r_data
 * Return:     none
 ************************************************************************************/
void add_sample(uint32_t ir_data, uint32_t r_data)
{
	/*Called by main to load new samples into the algorithm's buffer.
	 *Removes the large DC offset TARGET_COUNTS to store 18 bit unsigned as int16
	 */
	int32_t temp_ir;
	int32_t temp_r;
	//avoid rollover of 16 bit integer conversion -- constrain values at limits
	temp_ir = ((int32_t) ir_data - (int32_t) (target_counts[0]));
	if (temp_ir < -32768)
	{
		temp_ir = -32768;
	}
	else if (temp_ir > 30000)
	{
		temp_ir = 30000;
	}

	temp_r = ((int32_t) r_data - (int32_t) (target_counts[1]));
	if (temp_r < -32768)
	{
		temp_r = -32768;
	}
	else if (temp_r > 30000)
	{
		temp_r = 30000;
	}
	static int16_t ir_buffer[NUM2AVG];
	static int16_t r_buffer[NUM2AVG];
	static uint8_t buf_ind;
	int16_t prev_val;
	uint8_t reset_sg = 0;
	static int32_t ir_running_sum;
	static int32_t r_running_sum;
	uint8_t mask = (uint8_t) NUM2AVG - 1;
	if (num_samples == 0)
	{ //reset
		ir_running_sum = 0;
		r_running_sum = 0;
		buf_ind = 0;
		reset_sg = 1;
	}
	if (num_samples < NUM2AVG)
		num_samples++;
	if (num_samples == NUM2AVG)
	{
		prev_val = ir_buffer[buf_ind];
		ir_running_sum -= prev_val;
		prev_val = r_buffer[buf_ind];
		r_running_sum -= prev_val;
	}
	ir_buffer[buf_ind] = temp_ir; //load new samples
	ir_running_sum += ir_buffer[buf_ind];
	r_buffer[buf_ind] = temp_r;
	r_running_sum += r_buffer[buf_ind];
	buf_ind++; //increment
	buf_ind &= mask; //loop index back
	if (num_samples <= NUM2AVG)
	{
		temp_ir = ir_running_sum / num_samples;
		temp_r = r_running_sum / num_samples;
	}
	else
	{
		temp_ir = ir_running_sum >> AVG_BITS;
		temp_r = r_running_sum >> AVG_BITS;
	}
#ifdef USE_SG
	iterate_savgol(IR, temp_ir, sg_interval, reset_sg);
	iterate_savgol(RED, temp_r, sg_interval, reset_sg);
	temp_ir = sg[IR].fit;
	temp_r = sg[RED].fit;
#endif
	raw_data[IR][data_ptr] = temp_ir;
	IRdat = temp_ir; //for viewing in data chart
	raw_data[RED][data_ptr] = temp_r;
	Rdat = temp_r;
	data_ptr++;
	data_ptr = (data_ptr >= ARRAY_LENGTH) ? 0 : data_ptr; //index roll over
}

#ifndef NO_TRIANGLE_FILTER
/************************************************************************************
 * Name:       simple_peak_find
 * Function:   This is a fast peak finder for equally spaced data in x. Y is not calculated with
 additional fixed precision so the estimated peak value is accurate for large values of y only.
 For numerical stability let x[1] = 0, namely the middle point (high or low) is zero
 To simplify the math we measure in units of the step size, so xfit1f is fixed precision in units of the step size
 * Parameters:
 * 	y (int32 array of heights at those positions)
 * 	*x_fit1f (output value of fit position with additional precision--pass by reference)
 * 	*y_fit (output fit value--pass by reference)
 * 	x_center (x value of the middle data point)
 * 	step (spacing between x values)
 * Return:    none
 ************************************************************************************/
void simple_peak_find(int32_t *y, int16_t *x_fit1f, int32_t *y_fit,
		uint16_t x_center, int16_t step)
{
	/*
	 Solve this linear equation
	 a*x[0]^2 + b*x[0] + c = y[0]
	 a*x[1]^2 + b*x[1] + c = y[1]
	 a*x[2]^2 + b*x[2] + c = y[2]

	 using x =[-1,0,1}, and x2 = {x[0]^2, x[1]^2, x[2]^2} = {1,0,1]
	 */

	//solve for a, b, and c using x2, x and c as constants
	int32_t A; //a
	int32_t B; //b
	int32_t C; //c
	//using Cramer's rule
	C = y[1]; //middle equation in system is trivial. Problem reduces to 2x2 determinant.
	/*
	 a*x[0]^2 + b*x[0] = y[0]-c
	 a*x[2]^2 + b*x[2] = y[2]-c
	 */
	//let yp[0] = y[0]-C and yp[2] = y[2]-C;
	//D = 2; //determinant of {{1, -1},{1, 1}}
	//Da = yp[0]*1 - (-1)*yp[1] = yp[0] + yp[1] = y[0]-C + y[2]-C = y[0] + y[2] -2*C;
	//Dy = 1*yp[2] - yp[0]*1 = yp[2] - yp[1] = y[2] -C - (y[0] -C) = y[2] - y[0];
	A = (y[0] + y[2] - (C * 2)) / 2; // Dx/D
	B = (y[2] - y[0]) / 2; // Dy/D
	*x_fit1f = (int16_t) (-((B << FIXED_BITS) / A) * (int32_t) step) / 2
			+ (((int32_t) x_center) << FIXED_BITS); // -b/2a * step + x_center
	//  *y_fit = C - (((B>>2)*B)/A); //C - b^2/4a
	*y_fit = C - (((div2n32(B, 2)) * B) / A); //C - b^2/4a
}
#endif

/************************************************************************************
 * Name:       get_direction
 * Function:   returns a value = 1 if slope is positive, -1 if negative or 0 if flat
 * Parameters:
 * 	data1
 *	data2
 * Return:    none
 ************************************************************************************/
int8_t get_direction(int32_t data1, int32_t data2)
{
	int dir;
	if (data2 > data1)
	{
		dir = 1;
	}
	else if (data2 < data1)
	{
		dir = -1;
	}
	else
	{
		dir = 0;
	}
	return dir;
}

/************************************************************************************
 * Name:       findminmax32
 * Function:   chugs through the array to find next extreme (min or max) and returns its updates variables with its position and type. For 32 bit arrays
 * Parameters:
 * 	data (int16 array)
 * 	start_ind (index in array to start looking for a peak)
 * 	stop_ind (last index to check)
 *	c (array of three points that will be the point before, extreme and point after, for use in peak interpolation)
 *	*extreme (the value of the extreme to be updated, pass by reference)
 *	*type (the type of extreme (min or max) to updated, pass by reference)
 * Return:    none
 ************************************************************************************/
void findminmax32(int32_t *data, uint16_t start_ind, uint16_t stop_ind,
		int32_t *c, int16_t *extreme, int8_t *type)
{
	uint16_t ind = start_ind;
	c[1] = data[ind];
	ind = ind + 1;
	c[2] = data[ind];
	int prev_dir = 0; //direction prior to getting a zero direction
	uint8_t change_dir = 0;
	int8_t dir1;
	int8_t dir2;
	dir2 = get_direction(c[1], c[2]); //-1 is falling, 1 is rising
	ind = ind + 1;
	*extreme = -1; //default = fail condition
	*type = 0;
	while (!change_dir && (ind <= stop_ind))
	{
		c[0] = c[1];
		c[1] = c[2];
		c[2] = data[ind];
		dir1 = dir2; //slide over previous value.
		dir2 = get_direction(c[1], c[2]);
		if (dir2 * dir1 < 0)
		{ //changed direction
			change_dir = 1;
			*type = dir1; //1 = peak, -1 = valley
			break;
		}
		else if ((dir1 == 0) && (prev_dir * dir2 < 0))
		{ //changed direction after a flat
			change_dir = 1;
			*type = prev_dir;
			break;
		}
		else if ((dir2 == 0) && (dir1 != 0))
		{ //log the direction we were going before we reached a flat
			prev_dir = dir1;
		}
		ind = ind + 1;
	}
	*extreme = ind - 1; //this is the last point we verified is or is not an extremum. Start next search at this point.
	return;
}

#ifndef NO_TRIANGLE_FILTER
/************************************************************************************
 * Name:       peak2peak
 * Function:
 *	Beat to beat period detection, amplitude detection, and ppg fall time, all of which could be used for HR and RR,
 *	but the zero crossing AM method for RR are slightly more robust.
 *	This function also finds the systole, which is used by the zero crossing RR method.
 *	This function is retained as an example or in case HRV is needed.
 *	Most recent b2b amplitude stored as variable b2b.
 *	Import from xAC one interval of data, to avoid overcounting.
 *	Even so, we could occasionally overcount when the filter length changes and the lag shifts.
 *	So we put in checks for repeated valleys or peaks.
 *	Missed peaks or valleys will hopefully be caught by the Kalman filter.
 *	Note, for decent performance, xAC must be filtered with a triangle filter before calling this function.
 *	Options are symmetrical (half rising and falling) or asymmetric 3/4 of time rising (shallow),
 *	and 1/4 of time falling (steep), to be a matched filter for PPG detection/
 *	the filter length must be chosen by the zero/threshold-based estimated of the heart beat period.
 *	This is computationally expensive, even with the binary-slope filter method.
 *	Downsampling is not a good idea. Matlab sims show it does not have good enough HR accuracy.
 *	Note that we are comparing samples from different runs of the algorithm with different DC offsets,
 *	slope and 2nd order regression. The amplitude is not necessarily as precise as if we had run a continuous bandpass filter through the data.
 *	An adaptive bandpass filter was not implemented in this code so this the best we can do.
 * Parameters:
 * 	ac_data (int32 array of data to peak find)
 *	*type (the type of extreme (min or max) to updated, pass by reference)
 * Return:    none
 ************************************************************************************/
void peak2peak(int32_t *ac_data)
{
	int16_t extreme;
	int8_t type = 0;
	int32_t step = 1;

	int32_t y[3];
	int16_t x1f; //latest peak position
	int32_t yfit; //latest peak height
	uint16_t array_ind = 0;
	int32_t c[3];
	uint16_t array_end = INTERVAL; //extreme on exit (no peak) will be at interval (interval+1 samples) and next search starts here. We search INTERVAL+1 samples and overlap 1 sample.

	while (1)
	{
		//look for extrema
		findminmax32(ac_data, array_ind, array_end, c, &extreme, &type);
		array_ind = extreme; //update start position for next time;
		if (type != 0)
		{ //extreme (peak or valley) found
			y[0] = ac_data[extreme - 1];
			y[1] = ac_data[extreme];
			y[2] = ac_data[extreme + 1];
			if ((type == -1) && (prev_type == 1))
			{ //get ppg fall time and optionally peak amplitude
				simple_peak_find(y, &x1f, &yfit, (uint16_t) extreme, step);
				//find the time difference between peak and valley
				ppg_falltime1f = (int16_t) ((int32_t) x1f
						+ (alg_start_sample_count << FIXED_BITS)
						- prev_ir_peak_x1f);
				if (ppg_falltime1f >= (MIN_PPG_FALLTIME << FIXED_BITS) && (1))
				{ //TODO add pulse amplitude discrimination
					temp_peak_amp = prev_ir_peak_y - yfit;
					temp_ir_peak_norm = prev_ir_peak_y
							/ (int32_t) ((int16_t) prev_ppg_fir_filter
									* (int16_t) prev_ppg_fir_filter)
							- yfit
									/ (int32_t) ((int16_t) ppg_fir_filter_length
											* (int16_t) ppg_fir_filter_length);
					run_kalman(irp_filt, temp_ir_peak_norm, USE_RATIO);
					if (temp_ir_peak_norm > _K_F[irp_filt].big_avg / 4)
					{ //ignore too small peaks by comparing against peak average that excludes low outliers
						systole = yfit;
						systole_found = 1; //starts collecting data for RR algorithm
						//					peak_amp = prev_peak_y - yfit;
						ir_peak_amp = prev_ir_peak_y - yfit;
						ir_peak_norm =
								prev_ir_peak_y
										/ (int32_t) ((int16_t) prev_ppg_fir_filter
												* (int16_t) prev_ppg_fir_filter)
										- yfit
												/ (int32_t) ((int16_t) ppg_fir_filter_length
														* (int16_t) ppg_fir_filter_length);
						systole2 = ir_peak_norm;
#ifdef USE_R_P2P
						y[0] = r_ac_filtered[extreme-1];
						y[1] = r_ac_filtered[extreme];
						y[2] = r_ac_filtered[extreme+1];
						simple_peak_find(y, &x1f, &yfit, (uint16_t) extreme, step);
						r_peak_amp = prev_r_peak_y-yfit;
						r_peak_norm = prev_r_peak_y/(int32_t)((int16_t)prev_ppg_fir_filter*(int16_t)prev_ppg_fir_filter)
						- yfit/(int32_t)((int16_t)ppg_fir_filter_length*(int16_t)ppg_fir_filter_length);
#endif
						valley_detected = 1;
					}
				}
			}
			else if (type == 1)
			{ //found a peak
				simple_peak_find(y, &x1f, &yfit, (uint16_t) extreme, step);
				if ((prev_type == -1) && valley_detected)
				{ //found a beat
					trial_time = (int16_t) ((int32_t) x1f
							+ (alg_start_sample_count << FIXED_BITS)
							- prev_ir_peak_x1f);
					if (trial_time < ((int16_t) MIN_HR_PERIOD) << FIXED_BITS)
					{ //our B2B time can't be less than 1/2 of the current periodicity estimate.
						b2b1f = 0; //alg fail -- will eventually reset alg
					}
					else if (trial_time
							> ((int16_t) MAX_HR_PERIOD) << FIXED_BITS)
					{
						b2b1f = 0; //alg fail -- will eventually reset alg
					}
					else if (trial_time > 0)
					{
						b2b1f = trial_time;
						/*note it is possible to do some correction for varied lag due to changing filter length,
						 * but I will ignore this.
						 * FYI, for this filter and waveform shape,
						 * FYI, for this SYMMETRICAL FILTER:
						 * lag of distole peaks is ~(3/8 filter_length)+1, Lag of systole valleys is ~(5/8 filter_length)+1.*/
					}
					if (prev_ppg_fir_filter == ppg_fir_filter_length)
					{
						new_b2b = 1;
					}
				}
				prev_ir_peak_x1f = (int32_t) x1f
						+ (alg_start_sample_count << FIXED_BITS);
				prev_ir_peak_y = yfit;
#ifdef USE_R_P2P
				y[0] = r_ac_filtered[extreme-1];
				y[1] = r_ac_filtered[extreme];
				y[2] = r_ac_filtered[extreme+1];
				simple_peak_find(y, &x1f, &yfit, (uint16_t) extreme, step);
				prev_r_peak_y = yfit;
#endif
				prev_ppg_fir_filter = ppg_fir_filter_length;
			}
			prev_type = type;
		}
		else
		{ //ran out of points
			break; //exit loop
		}
	}
} //end peak2peak
#endif

/************************************************************************************
 * Name:       do_algorithm_part3
 * Function:   This function does breathing rate detection by detecting periodic variations in heart rate signals.
 * In particular we track the DC heights of the systole which is a kind of AM modulation detection method that senses a part of both
 * DC offset change and PPG amplitude change with respiration.
 * The method used for determining the respiration rate is counting zero crossings.
 * ZC's are calculated for several different baselines. Part 4 determines the most likely accurate baseline.
 * Parameters: none
 * Return:     none
 ************************************************************************************/
void do_algorithm_part3(void)
{

	if (_K_F[b2b_filt].kalman_avg > 0)
	{
		//do b2b detection
#ifdef USE_PVI
		if (pvi_avg >0)
		{
			hr_data_buffer[hr_data_buffer_ind] = pvi_avg;
#else
		if (systole_found != 0)
		{
#ifdef USE_P2P_NORM
			hr_data_buffer[hr_data_buffer_ind] = systole2; // IR peak (valley) normed to length
#else
			hr_data_buffer[hr_data_buffer_ind] = systole; // IR peak (valley)
#endif
#endif
			int ind = 0;
			for (int n = 0; n < (uint8_t) MAX_BREATH_ARRAY_LENGTH; n++)
			{ //newest sample first, oldest sample last
				ind = hr_data_buffer_ind - n;
				if (ind < 0)
					ind += (uint8_t) MAX_BREATH_ARRAY_LENGTH;
				lin_buffer[n] = hr_data_buffer[ind];
			}
			hr_data_buffer_ind++;
#ifdef QUICKSTART_RR
			if (hr_data_buffer_ind >= (uint8_t) START_BREATH_ARRAY_LENGTH)
			{
				do_rr_alg = 1;
			}
#endif
			if (hr_data_buffer_ind >= (uint8_t) MAX_BREATH_ARRAY_LENGTH)
			{
				hr_data_buffer_ind = 0;
				do_rr_alg = 1;
				rr_buffer_full = 1;
			}

			if (do_rr_alg)
			{

#ifdef QUICKSTART_RR
				if (rr_buffer_full == 0)
				{
					max_rr_filter = 3;
					if (hr_data_buffer_ind >= (uint8_t) 62)
						max_rr_filter = 4;
				}
				else
				{
					max_rr_filter = NUM_RR_FILTERS;
				}
				for (int m = 0; m < max_rr_filter; m++)
				{
#else
					for (int m=0;m<NUM_RR_FILTERS;m++)
					{
#endif
					uint8_t filter_len = rr_filter_lens[m];
					int32_t temp = 0;
					rr_filter[0] = 0;
					//get the running baseline
					for (int p = 0; p < (int) MAX_BREATH_FILTER_SPAN; p++)
					{
						temp = 0;
						for (int n = 0; n < filter_len; n++)
						{
							temp += lin_buffer[p + n];
						}
						rr_filter[p] = temp / (int32_t) filter_len;
					}
					baseline_sign_changes[m] = count_sign_changes(rr_filter,
							filter_len);
					for (int n = 0; n < MAX_BREATH_FILTER_SPAN; n++)
					{
						detrended[n] = lin_buffer[n + filter_len / 2]
								- rr_filter[n];
					}
					zero_crossings[m] = count_zero_crossings(detrended,
							(uint8_t) MAX_BREATH_FILTER_SPAN);
				}
			} //end if do_rr_alg
		} //end if systole found
	} //end if kalman_avg>0
} //end function

/************************************************************************************
 * Name:       do_algorithm_part4
 * Function:   Part 4 determines the most likely accurate baseline for RR AM zero crossings, to determine RR.
 * It uses an efficient IIR approximation of RMS and a merit function (badness) to track which baseline is most likely to be accurate.
 * A damping filter is used to prevent rapid changes in baseline.
 * Parameters: none
 * Return:     none
 ************************************************************************************/
void do_algorithm_part4(void)
{
	//USE A VARIETY OF TRIANGLE FILTERS TO FILTER THE DATA AND GET SEVERAL ESTIMATES OF THE RR PERIOD
	int16_t rr_display_avg = 0;
	int32_t numer;
	int32_t denom;
	static int16_t rr_runs = 0;
	if (filter_tracker == 0)
	{
		filter_tracker = 4 * FILTER_DAMPING + 1; //start with filter 4--biasing toward lower values
	}
	if (do_rr_alg)
	{
		//NOW DECIDE WHICH FILTER IS RECENTLY PERFORMING THE BEST
#ifdef QUICKSTART_RR
		for (int m = 0; m < max_rr_filter; m++)
		{
#else
			for (int m=0;m<NUM_RR_FILTERS;m++)
			{
#endif
			//adding fixed precision to RMS
			characterize_array_iir(m,
					(((int16_t) zero_crossings[m]) << FIXED_BITS), iir_avg,
					iir_rms, iir_rms_smooth); //get the RMSE for each filter using a nonlinear IIR estimation (saves RAM and multiplications). This is tuned for an effective RMSE over 10 samples.
			if (baseline_sign_changes[m] > 0)
			{ //protect against div by 0
			  //adding more fixed precision to keep resolution after division
				numer = ((int32_t) iir_rms_smooth[m]) << FIXED_BITS;
				denom = baseline_sign_changes[m];
				badness[m] = numer / denom;
			}
			else
			{
				badness[m] = 0; //this will make this filter not used
			}
		}

//		uint8_t center_filter = NUM_RR_FILTERS/2;
//		badness[center_filter] /= CENTER_BIAS;
		max_fom = 3; //default
#ifdef QUICKSTART_RR
		if (max_rr_filter == NUM_RR_FILTERS)
		{
			max_filter =
					(_K_F[rr_filt].kalman_avg
							> ALLOW_LONGEST_RR_FILTER_THRESHOLD ?
							NUM_RR_FILTERS - 1 : NUM_RR_FILTERS - 2);
		}
		else
		{
			max_filter =
					(max_rr_filter == NUM_RR_FILTERS - 1) ?
					NUM_RR_FILTERS - 1 :
															NUM_RR_FILTERS - 2;
		}
#else
		max_filter = (_K_F[rr_filt].kalman_avg > ALLOW_LONGEST_RR_FILTER_THRESHOLD ? NUM_RR_FILTERS-1 : NUM_RR_FILTERS-2);
#endif
		for (int n = 0; n <= max_filter; n++)
		{
			if ((badness[n] > 0) && (badness[n] < badness[max_fom]))
			{
				max_fom = n;
			}
		}

		//key to stability is damping the switching of filters. Increase FILTER_DAMPING for more stability. Decrease for more response.
		//this is the new slope limiter
		if (current_filter == 0)
			current_filter = filter_tracker / FILTER_DAMPING;
		if (filter_tracker < (max_fom * FILTER_DAMPING + (FILTER_DAMPING >> 1)))
		{
			filter_tracker++; //increment filter
		}
		else if (filter_tracker
				> (max_fom * FILTER_DAMPING + (FILTER_DAMPING >> 1)))
		{
			filter_tracker--; //decrement filter
		}
		current_filter = (filter_tracker / FILTER_DAMPING);

		if (zero_crossings[current_filter] != 0)
		{ //skipping zero values
			rr_current_monitor1f = (((uint32_t) MAX_BREATH_FILTER_SPAN * 2)
					<< FIXED_BITS) / zero_crossings[current_filter]; //RR period measured in algorithm runs per breath with fixed precision. Includes factor of 2 for 2 crossing per breath
			run_kalman(rr_filt, rr_current_monitor1f, NO_RATIO);
		}

#ifdef USE_RR_DISPLAY_AVG
		if ((_K_F[rr_filt].kalman_avg >= RR_MIN_PERIOD_1F)
				&& (_K_F[rr_filt].kalman_avg <= RR_MAX_PERIOD_1F))
		{
			if (rr_display_avg_cnt < rr_display_num2avg)
			{
				rr_display_avg_cnt++; //ramp average at the beginning (better than initializing to first value)
				rr_runs = rr_display_avg_cnt;
			}
			else
			{
				if (rr_display_num2avg != (uint8_t) RR_DISPLAY_NUM2AVG)
				{
					if (rr_runs == (uint8_t) RR_DISPLAY_INITIAL_RUNS)
					{
						rr_display_num2avg = (uint8_t) RR_DISPLAY_NUM2AVG; //change to longer average
						rr_display_avg_buffer_ind = rr_display_avg_cnt; //point to end of array where data is not populated (e.g. last time we had 12 samples, put data in slot 12 (13th position)
						rr_display_avg_cnt++; //increment count of number to average
					}
					else if (rr_runs < RR_DISPLAY_INITIAL_RUNS)
					{
						rr_runs++;
					}
				}
			}
			rr_display_avg_buffer[rr_display_avg_buffer_ind] =
			_K_F[rr_filt].kalman_avg;
			rr_display_avg_buffer_ind++; //increment the buffer index for next time
			if (rr_display_avg_buffer_ind == rr_display_num2avg)
				rr_display_avg_buffer_ind = 0; //loop index
			rr_display_avg = 0; //initialize
			for (int n = 0; n < rr_display_avg_cnt; n++)
			{
				rr_display_avg += rr_display_avg_buffer[n];
			}
			rr_display_avg /= rr_display_avg_cnt;
		}
#else
		rr_display_avg = _K_F[rr_filt].kalman_avg;
#endif

		if (rr_display_avg != 0)
		{
			//below here isn't updated yet
			breathing_rate1f = ((uint32_t) 60) << FIXED_BITS;
			breathing_rate1f *= (uint32_t) SAMPLE_RATE;
			breathing_rate1f /= (uint32_t) INTERVAL;
			breathing_rate1f = breathing_rate1f << FIXED_BITS;
			breathing_rate1f /= (uint32_t) rr_display_avg;
		}
		else
		{ //haven't got a good value yet
			breathing_rate1f = 0;
		}

	} //end if do_rr_alg
}

#ifndef NO_TRIANGLE_FILTER
/************************************************************************************
 * Name:			triangle_filter_new_arry
 * Function:
 *	 This function does an efficient FIR filter using incrementing instead of multiplication to update the filter value
 *	 Provide a number of slope segments (e.g. 2), their slopes, and segment lengths and specify whether you want the filter average to be subtracted after it is constructed..
 *	 The trick to this computationally efficient function is that the slopes will be treated as the nearest base 2 exponential, namely 0, +/-1, +/-2, +/-4, etc.
 *	 so that we can use bit shifted and adding instead of multiplying.
 *	 A length of 1 for the first segment means that start_val is used but the slope is ignored, to ensure sum(lengths) = filt_len.
 *	 For stack size calculations num_slopes and filter length are limited.
 *	 This version saves the filtered data in a separate array with higher precision.
 * Parameters:
 *	int16_t* arr
 *	uint8_t arr_len
 *	int32_t* new_arr
 *	uint8_t num_slopes
 *	int16_t* slopes
 *	uint8_t* lengths
 *	int16_t start_val
 *	uint8_t subtract_avg
 * 	amp (variable to update with peak amplitude, pass by reference
 * Return:     none
 ************************************************************************************/
void triangle_filter_new_arr(int16_t *arr, uint8_t arr_len, int32_t *new_arr,
		uint8_t num_slopes, int16_t *slopes, uint8_t *lengths,
		int16_t start_val, uint8_t subtract_avg)
{
	//NOTE: This is not constraining the inputs. Update constraints so arr_len is not too long, etc. and need arbitration with bad lengths values
	//Works if you be nice, but if you input bad values in it will crash.

#define MAX_FILT_LEN 32
#define MAX_NUM_SLOPES 5
	int16_t slope_arr[MAX_NUM_SLOPES];
	for (uint8_t n = 0; n < num_slopes; n++)
	{
		slope_arr[n] = slopes[n];
	}

	int filter_avg = 0;
	uint16_t filt_len = 0;
	for (int n = 0; n < num_slopes; n++)
	{
		filt_len += lengths[n];
	}
	int peaks[MAX_NUM_SLOPES]; //points of discontinuities
	peaks[0] = lengths[0];
	for (int n = 1; n < num_slopes; n++)
	{
		peaks[n] = peaks[n - 1] + lengths[n];
	}

	//get filter slopes as a base 2 logarithm
	int slope_signs[MAX_NUM_SLOPES];
	for (int n = 0; n < num_slopes; n++)
	{
		if (slope_arr[n] < 0)
		{
			slope_signs[n] = -1;
		}
		else if (slope_arr[n] == 0)
		{
			slope_signs[n] = 0;
		}
		else
		{
			slope_signs[n] = 1;
		}
		int log_slope = -1; //-1 is used temporarily to keep track of zero slope since its log is infinite.
		if (slope_arr[n] != 0)
		{
			slope_arr[n] = abs(slope_arr[n]); //Get rid of signs so we can take the log.
			while (slope_arr[n] > 0)
			{
				slope_arr[n] = slope_arr[n] >> 1;
				log_slope++;
			}
		}
		if (log_slope == -1)
		{ //now replace the user value with the log
			slope_arr[n] = 0;
		}
		else
		{
			slope_arr[n] = log_slope;
		}
	}

	//construct multi-segment triangle filter
	filter[0] = start_val; //starting value, e.g. 1;
	int segment = 0;
	for (int n = 1; n < filt_len; n++)
	{
		while (n >= peaks[segment])
		{ //when n reaches a peak we switch to new segment
			segment++;
		}
		if (slope_signs[segment] == -1)
		{
			filter[n] = filter[n - 1] - ((int16_t) 1 << slope_arr[segment]);
		}
		else if (slope_signs[segment] == 0)
			filter[n] = filter[n - 1];
		else
		{
			filter[n] = filter[n - 1] + ((int16_t) 1 << slope_arr[segment]);
		}
	}

	if (subtract_avg)
	{ //calc and subtract average to center filter to match +/- swinging PPG signal.
		for (int n = 0; n < filt_len; n++)
		{
			filter_avg += filter[n];
		}

		if (filt_len == 4)
		{ //avoid division if possible--it takes a long time
			filter_avg = filter_avg >> 2;
		}
		else if (filt_len == 8)
		{
			filter_avg = filter_avg >> 3;
		}
		else if (filt_len == 16)
		{
			filter_avg = filter_avg >> 4;
		}
		else if (filt_len == 32)
			filter_avg = filter_avg >> 5;
		else
		{
			filter_avg /= (int16_t) filt_len; //this is integer division so some precision may be lost
		}

		for (int n = 0; n < filt_len; n++)
		{
			filter[n] -= filter_avg;
		}
	}

	//calculate the initial FIR filter * array values, then only increment the values for the next filter iteration instead of re-multiplying every term.
	int64_t running_sum = 0;
	for (int n = 0; n < filt_len; n++)
	{
		running_sum += (int32_t) arr[n] * (int32_t) filter[n];
	}

	int32_t temp_val;
	temp_val = arr[0];

	new_arr[0] = running_sum;

	//calculate all remaining values in the array by incrementing to the new values based on known filter slope rather than multiplying from scratch
	for (int n = 1; n < arr_len - filt_len + 1; n++)
	{
		running_sum -= ((int32_t) filter[0]) * temp_val; //dump the previous first term
		segment = 0;
		for (int m = 0; m < filt_len - 1; m++)
		{
			while ((m + 1) >= peaks[segment])
			{
				segment++;
			}
			if (slope_signs[segment] == 1)
			{
				running_sum -= ((int64_t) arr[m + n]) << slope_arr[segment]; //decrement when the slope is positive to get to the new lower value
			}
			else if (slope_signs[segment] == -1)
			{
				running_sum += ((int64_t) arr[n + m]) << slope_arr[segment]; //increment when the slope is negative to get to the new higher value
			}
			//no change needed for slope = 0;
		}
		running_sum += (int64_t) filter[filt_len - 1]
				* (int64_t) arr[n + filt_len - 1]; //get the newest sample
		temp_val = arr[n]; //the not-yet-updated_term

		new_arr[n] = running_sum;
	}
} //end function
#endif

/************************************************************************************
 * Name:			characterize_array_iir
 * Function:
 *	This function characterizes arrays by calculating their (approximate) RMS value.
 *	The nonlinear IIR filter used is efficient but must be tuned for any given length of data.
 * Parameters:
 *	uint8_t arr_num
 *	int16_t new_val
 *	int16_t* iir_avg
 *	int16_t *iir_rms
 *	int16_t* iir_rms_smooth
 * Return:     none
 ************************************************************************************/
void characterize_array_iir(uint8_t arr_num, int16_t new_val, int16_t *_iir_avg,
		int16_t *_iir_rms, int16_t *_iir_rms_smooth)
{
	//max arr_num is 8 the way I am initializing
	//arr_num is the number of the array to update. arr_num is in the range 0:NUM_RR_FILTERS-1
	//NOTE: THIS FUNCTION IGNORES ZEROS IN THE COMPUTATION OF THE AVERAGE--THESE ARE ALGORITHM FAILURES. FOR GENERAL USAGE REMOVE THE "if (new_val !=0)" condition.

	int16_t kinv = 1; //1 == bitshift of 1 or factor of 0.5. In this case where kinv = 0.5, then 1-kinv = 0.5--convenient to bitshift both numbers by one instead of div by 2
	int16_t rms_smooth_len_bits = 1; //this is number of bitshifts, e.g. 1 = divide by a factor of 2
	int16_t avg_len_bits = 1; //ditto

	//initialize rms arrays first value to zero
	if (char_array_iir_initialized == 0)
	{
		for (int n = 0; n < NUM_RR_FILTERS; n++)
		{
			_iir_rms[n] = 0;
			_iir_rms_smooth[n] = 0;
		}
	}
	if ((char_array_iir_initialized & (1 << arr_num)) == 0)
	{
		_iir_avg[arr_num] = new_val; //initialize avg array to first value (using bits of char_array_iir_initialized to track which filter nums are char_array_iir_initialized)
		char_array_iir_initialized |= 1 << arr_num;
	}

	//update IIR filters
	_iir_rms[arr_num] = (int16_t) uint_sqrt(
			((((uint32_t) new_val - _iir_avg[arr_num])
					* ((uint32_t) new_val - _iir_avg[arr_num])) >> kinv)
					+ (((uint32_t) _iir_rms_smooth[arr_num]
							* (uint32_t) _iir_rms_smooth[arr_num]) >> kinv)); // sqrt(k*(new_val-avg)^2 + (1-k)*(smooth)^2)
	_iir_rms_smooth[arr_num] += div2n(
			(_iir_rms[arr_num] - _iir_rms_smooth[arr_num]),
			rms_smooth_len_bits);
	if (new_val != 0)
	{
		_iir_avg[arr_num] += div2n((new_val - _iir_avg[arr_num]), avg_len_bits);
	}
}

/****************************************************************
 * Name:		div2n
 * Function:	16 bit divide by n that is numerically equivalent for negative and positive numbers
 * @param num
 * @param bits
 * @return		num/2
 ****************************************************************/
int16_t div2n(int16_t num, uint8_t bits)
{
	return (num & 0x8000) ? ~((((~num) + 1) >> bits) - 1) : num >> bits;
}

#ifndef NO_TRIANGLE_FILTER
/****************************************************************
 * Name:		div2n32
 * Function:	32 bit divide by n that is numerically equivalent for negative and positive numbers
 * @param num
 * @param bits
 * @return		num/2
 ****************************************************************/
int32_t div2n32(int32_t num, uint8_t bits)
{
	//bit shifting divide by 2^n bits that is numerically equivalent for negative and positive numbers (-1 >>1 ) = 0, or -9>>1 = -4 (instead of rounded toward negative infinity (-5) like usual)
	return (num & 0x80000000) ? ~((((~num) + 1) >> bits) - 1) : num >> bits;
}
#endif

/************************************************************************************
 * Name:			count_sign_changes
 * Function:
 *	This function counts the number of direction changes in a baseline. Hint: more = flatter.
 *	This is part of the RR algorithm secret sauce. It favors higher frequencies which cancels the
 *	tendency of the RMS to favor slow variations. It's a heuristic, but valuable.
 * Parameters:
 *	int32_t* arr
 *	uint8_t len
 * Return:     none
 ************************************************************************************/
uint8_t count_sign_changes(int32_t *arr, uint8_t len)
{
	uint8_t num_sign_changes = 0;
	int dir = 0;
	int new_dir = 0;
	for (int n = 1; n < len; n++)
	{
		if (arr[n] > arr[n - 1])
		{
			new_dir = 1;
		}
		else if (arr[n] < arr[n - 1])
		{
			new_dir = -1;
		}
		if (new_dir != 0)
		{ //going up or down
			if (dir != 0)
			{ //not comparing to flat
				if (new_dir != dir)
				{  //dir change
					num_sign_changes++;
				}
			}
		}
		dir = new_dir;
	}
	return num_sign_changes;
}

/************************************************************************************
 * Name:			count_zero_crossings
 * Function:
 *	This function counts the number of zero crossings for an array. Used in RR calculation.
 * Parameters:
 *	int32_t* arr
 *	uint8_t len
 * Return:     number of zero crossings
 ************************************************************************************/
uint8_t count_zero_crossings(int32_t *arr, uint8_t len)
{
	uint8_t num = 0;
	int prev_sign = 0;
	//use prev_sign to track the previous nonzero sign to avoid double counting if a value is actually zero.
	if (sign(arr[0]) != 0)
	{
		prev_sign = sign(arr[0]);
	}
	for (int n = 1; n < len; n++)
	{
		if ((prev_sign != 0) && (sign(arr[n]) != prev_sign))
		{
			num++;
		}
		if (sign(arr[n]) != 0)
		{
			prev_sign = sign(arr[n]);
		}
	}
	return num;
}

/************************************************************************************
 * Name:			count_threshold_crossings_int16
 * Function:
 *	This function counts the number of zero crossings for an array. Used in HR period course estimate
 * Parameters:
 *	int16_t* arr
 *	uint8_t len
 * Return:     number of zero crossings
 ************************************************************************************/
uint8_t count_threshold_crossings_int16(int16_t *arr, uint16_t arr_len,
		uint8_t polarity)
{
	int16_t prev_crossing_pos = 0; //x position in array of the previous crossing
	int16_t prev_prev_crossing_pos = 0; //x position in array of the crossing prior to the previous
	int16_t elapsed = 0;
	uint8_t do_time_check = 0; //we have a HR estimate, use that to make sure we don't double count peaks
	uint16_t kalman_hr_period;
	bad_crossing_cnt = 0;
	if (_K_F[hr_filt].kalman_avg > 0)
	{
		if (_K_F[hr_filt].kalman_avg < ((uint16_t)MAX_HR_TO_USE_DEBOUNCING)<<(uint8_t)FIXED_BITS)
		{
			do_time_check = 1;
			kalman_hr_period = (uint16_t) (((uint32_t) SAMPLE_RATE_PER_MIN)
					<< FIXED_BITS) / (uint32_t) _K_F[hr_filt].kalman_avg;
		}
	}
	int16_t max_val = arr[0];
	uint8_t num = 0;
	//find the max of the data
	for (uint16_t n = 1; n < arr_len; n++)
	{
		if (polarity > 0)
		{
			if (arr[n] > max_val)
			{
				max_val = arr[n];
			}
		}
		else
		{
			if (arr[n] < max_val)
			{
				max_val = arr[n];
			}
		}
	}
	int16_t threshold = (int32_t) max_val * ((int32_t) HPF_THRESHOLD_NUM)
			/ ((int32_t) HPF_THRESHOLD_DEN); //putting threshold above zero to reduce detection of dicrotic notches
	int16_t test_val = (polarity > 0) ? arr[0] - threshold : arr[0] + threshold;
	int prev_sign = 0;
	//use prev_sign to track the previous nonzero sign to avoid double counting if a value is actually zero.
	//calculate the sign relative to the threshold
	if (sign(test_val) != 0)
	{
		prev_sign = sign(test_val);
	}
	//get the threshold crossings
	for (int16_t n = 1; n < arr_len; n++)
	{
		test_val = arr[n] - threshold;
		if ((prev_sign != 0) && (sign(test_val) != prev_sign))//crossing detection
		{
			num++;
			if (do_time_check)
			{
				if (prev_crossing_pos == 0) //first crossing
				{
					prev_crossing_pos = n;
				}
				else if (prev_prev_crossing_pos == 0) //second crossing
				{
					prev_prev_crossing_pos = prev_crossing_pos;
					prev_crossing_pos = n;
				}
				else //third or later crossing
				{
					elapsed = n - prev_prev_crossing_pos;
					if (elapsed < (kalman_hr_period >> 1)) //invalid peak--too close (less than half the estimated period)
					{
						num--; //erase this potentially invalid crossing
						bad_crossing_cnt++;
					}
					else //potentially valid crossing, increment
					{
						prev_prev_crossing_pos = prev_crossing_pos;
						prev_crossing_pos = n;
					}
				}
			}

		}
		if (sign(test_val) != 0)
		{
			prev_sign = sign(test_val);
		}
	}
	return num;
}

/************************************************************************************
 * Name:			sign
 * Function:
 *	This function returns the sign of a number.
 * Parameters:
 *	int32_t val
 * Return:     sign (1 = positive, 0 = zero, -1 = negative
 ************************************************************************************/
int sign(int32_t val)
{
	if (val < 0)
		return -1;
	if (val > 0)
		return 1;
	return 0;
}

/************************************************************************************
 * Name:			get_avg_PI
 * Function:
 *	This function performs an average of recent PI values to reduce display variation
 * Parameters:
 *	float new_POR
 * Return:     average PI
 ************************************************************************************/
float get_avg_PI(float new_PI, float *pi_rms)
{ //simple mean. Resets when passed a zero.
	static float PI_buffer[PI_AVGS];
	static int8_t PI_buffer_ind = 0;
	static uint8_t num_PIs = 0;
	float new_avg = 0;
	int32_t int_avg = 0;
	const int8_t bits_of_prec = 12; //bits of precision
	static int16_t PI_int_buffer[PI_AVGS];
	uint32_t rms = 0;
	int8_t new_ind;
	if (new_PI > 0)
	{ //>0 valid, do average
		num_PIs++; //increment number to average
		if (num_PIs > PI_AVGS) num_PIs = PI_AVGS; //truncate number of averages at max value
		PI_buffer[PI_buffer_ind] = new_PI; //load new sample into buffer
		PI_int_buffer[PI_buffer_ind] = (int16_t) ldexp((double )new_PI, bits_of_prec);
		new_ind = PI_buffer_ind; //get index of current latest sample

		PI_buffer_ind++; //increment buffer pointer for next time
		if (PI_buffer_ind == PI_AVGS)
			PI_buffer_ind = 0; //loop back

		for (uint8_t n = 0; n < num_PIs; n++)
		{
			new_avg += PI_buffer[new_ind]; //add each previous PI value
			int_avg += PI_int_buffer[new_ind];
			new_ind--; //decrement pointer
			if (new_ind < 0)
				new_ind += PI_AVGS; //loop back
		}
		new_avg /= num_PIs;
		int_avg /= num_PIs;
		new_ind = PI_buffer_ind - 1;
		if (new_ind < 0)
			new_ind += PI_AVGS; //loop back
		for (uint8_t n = 0; n < num_PIs; n++)
		{
			rms = (uint32_t) ((int32_t) PI_int_buffer[new_ind] - int_avg)
					* (uint32_t) ((int32_t) PI_int_buffer[new_ind] - int_avg);
			new_ind--;
			if (new_ind < 0)
				new_ind += PI_AVGS;
		}
		rms /= num_PIs; //divide by number of samples
		rms = uint_sqrt((uint32_t) rms); //square root
		*pi_rms = (float) ldexp((double )rms, -bits_of_prec); //convert back to float
	}
	else
	{ //reset
		new_avg = new_PI;
		num_PIs = 0;
		PI_buffer_ind = 0;
	}
	return new_avg;
}

/************************************************************************************
 * Name:			compare_hr
 * Function:
 *	Decides whether to use beat-to-beat HR period or threshold crossing HR period
 * Parameters:
 *	uint16_t zc_est threshold crossing estimate of HR period with additional fixed precision
 *	uint16_t b2b_est beat-to-beat estimate of HR period with additional fixed precision
 * Return:     average PI
 ************************************************************************************/
uint16_t compare_hr(uint16_t zc_est, uint16_t b2b_est)
{
	uint16_t best_hr;
	int16_t b2b_err1f;
	uint8_t use_zc = 0;
	uint8_t use_b2b = 0;

	//all zero
	if (_K_F[zc_filt].kalman_avg > 0)
		use_zc = 1;
	if (_K_F[b2b_filt].kalman_avg > 0)
		use_b2b = 1;

	if (!(use_b2b | use_zc))
	{ //no choice
		best_hr = 0;
	}
	else if (!use_b2b)
	{ //only one choice
		best_hr = _K_F[zc_filt].kalman_avg;
	}
	else
	{
		b2b_rms_norm1f = ((_K_F[b2b_filt].data_std << FIXED_BITS) << 2)
				/ _K_F[b2b_filt].kalman_avg;
		b2b_err1f = ((int16_t) b2b_est) - (int16_t) _K_F[zc_filt].kalman_avg;
		b2b_err1f = (b2b_err1f << FIXED_BITS) << 2;
		b2b_err1f /= (int16_t) _K_F[zc_filt].kalman_avg;
		b2b_err1f = abs(b2b_err1f);
		if (b2b_err1f > BAD_HR_THRESHOLD)
		{
			use_b2b = 0;
		}
		if (use_b2b)
		{
			if (kalman_filters[b2b_filt].max_outlier_cnt
					< max_outlier_cnt_init[b2b_filt])
			{ //increment the max outlier count gradually
				kalman_filters[b2b_filt].max_outlier_cnt++;
			}

			if (alg_count < (int16_t) B2B_DELAY)
			{
				best_hr = zc_est;
			}
			else
			{
				best_hr = _K_F[b2b_filt].kalman_avg;
			}
		}
		else
		{
			best_hr = _K_F[zc_filt].kalman_avg;
		}
	}
	return best_hr;
}

/************************************************************************************
 * Name:			high_pass_filter
 * Function:
 *	Does a centered baseline removal from AC1f. Last baseline_length-1 points are
 *	not baseline-removed (unmodified)
 * Parameters:
 *	uint16_t baseline_bits - number of bits to use for the baseline
 *	(baseline_length = 1<<baseline_bits)
 *	uint16_t * new_array_len - pointer to variable to update with the useful array
 *	 length of the filtered array
 * Return:     average PI
 ************************************************************************************/
int8_t high_pass_filter(uint16_t baseline_bits, uint16_t *new_array_len)
{
	/*will shorten array by baseline_len-1 points by removing a centered average of baseline_len
	 * for example an array of 16 pts with a baseline of 3 will return 14 pts, each an average of the previous, current and next point
	 * (ignore the last two data points in the array as these are unmodified from the original array)
	 */

	//condition inputs
	if ((baseline_bits > 7) || (baseline_bits < 2))
	{
		*new_array_len = (uint16_t) ARRAY_LENGTH;
		return -1;
	}
	uint16_t baseline_len = 1 << baseline_bits;
	if (baseline_len >= (uint16_t) ARRAY_LENGTH)
	{
		*new_array_len = (uint16_t) ARRAY_LENGTH;
		return -1;
	}
	uint16_t first_pt;
	uint16_t mid_pt;
	uint16_t last_pt;
	int32_t baseline;
	int32_t temp1;
//	int32_t res_sum = 0;

	*new_array_len = (uint16_t) ARRAY_LENGTH + 1 - baseline_len;
	for (uint8_t channel = 0; channel < 2; channel++)
	{
//		//remove DC level
//		for (uint16_t n=0; n<*new_array_len; n++) {
//			res_sum += AC1f[channel][n];
//		}
//		res_sum /= *new_array_len;
//		//remove residual dc
//		for (uint16_t n=0; n<*new_array_len; n++) {
//			AC1f[channel][n] -= res_sum;
//		}

		//get initial baseline sum
		int32_t hpf_baseline_sum = 0;
		for (uint16_t n = 0; n < baseline_len; n++)
		{
			hpf_baseline_sum += AC1f[channel][n];
		}

		first_pt = 0;
		mid_pt = 1 << (baseline_bits - 1);
		last_pt = baseline_len;
		for (uint16_t n = 0; n < *new_array_len - 1; n++)
		{
			//get next baseline before
			baseline = hpf_baseline_sum >> baseline_bits;
			hpf_baseline_sum -= AC1f[channel][first_pt];
			hpf_baseline_sum += AC1f[channel][last_pt];
			temp1 = (((int32_t) AC1f[channel][mid_pt]) - baseline);
			if (temp1 > 0x00007FFFL)
				temp1 = 0x00007FFFL;
			if (temp1 < -0x00008000L)
				temp1 = -0x00008000L;
			AC1f[channel][n] = (int16_t) temp1;
			first_pt++;
			mid_pt++;
			last_pt++;
		}
		//get last point
		baseline = hpf_baseline_sum >> baseline_bits;
		AC1f[channel][*new_array_len - 1] =
				(int16_t) (((int32_t) AC1f[channel][mid_pt]) - baseline);

		/*calculate residual dc after baseline removal*/ //appears to be unnecessary
//		res_sum = 0;
//		for (uint16_t n = 0; n < *new_array_len; n++)
//		{
//			res_sum += AC1f[channel][n];
//		}
//		res_sum /= *new_array_len;
//		//remove residual dc
//		for (uint16_t n = 0; n < *new_array_len; n++)
//		{
//			AC1f[channel][n] -= res_sum;
//		}
	}
	return 0;
}



/************************************************************************
 * Name:		hpf_window_peak_detect_init
 * Function:	initialize variables for hpf_window_peak_detect function
 * Parameters:	none
 * Return:		none
 ***********************************************************************/
void hpf_window_peak_detect_init(void)
{
	for (uint8_t ch = 0; ch<2; ch++)
	{
		flat_data[ch] = 0;
		max_position[ch] = 0;
		max_value[ch] = 0;
		min_position[ch] = 0;
		min_value[ch] = 0;
		diastole_position[ch] = 0;
		diastole_value[ch] = 0;
		systole_position[ch] = 0;
		systole_value[ch] = 0;
		prev_systole_position[ch] = 0;
		for (uint8_t n = 0; n<3; n++)
		{
			beat_amps[ch][n] = 0;
		}
		beat_amp[ch] = 0;
		beat_cnt[ch] = 0;
		max_cnt[ch] = 0;
		min_cnt[ch] = 0;
		baseline_sum[ch] = 0;

#ifdef USE_SG
		baseline_cnt = -(2*(int8_t)MAX_SG_INT)-1; //first 15 samples don't count (starting SG filter)
#else
		baseline_cnt = 0;
#endif
		mean[ch] = 0;
		beat_cnt[ch] = 0;
		max_found[ch] = 0;
		min_found[ch] = 0;
		for (uint8_t n = 0; n<NUM_INTERVALS_FOR_RMS;n++)
		{
			sum_abs[ch][n] = 0;

		}
	}
	data_cnt = 0;
	num_window_samples = 0;
	sum_abs_ptr = 0;
	sum_abs_cnt = 0;
	window_width = INIT_WINDOW_WIDTH; //checking with 80 BPM as default
	prev_window_width = 0;
	beats_found = 0;
	diastole_trend = 0;
	systole_trend = 0;
	pressure_factor = 0;
	window_beat_period1f = 0;
}

/************************************************************************************
 * Name:		hpf_window_peak_detect
 * Function:
 *	This function performs a moving high pass filter on the raw by running the filter on INTERVAL samples
 *	Stores the baseline removed data in windows and does peak detection
 *	also stores sum of absolute errors for ratio of ratios calculation
 * Parameters:	none
 * Return:		none
 ************************************************************************************/
void hpf_window_peak_detect(void)
{
	uint16_t first_pt;
	uint16_t mid_pt;
	uint16_t last_pt;
	uint8_t baseline_length = ((uint8_t)1)<<HPF_BITS;
	int32_t temp1;
	int32_t baseline;
	prev_window_width = window_width;
	int32_t sum_abs_error[] = {0,0};
	beat_cnt[RED] = 0;
	beat_cnt[IR] = 0;
	if (_K_F[zc_filt].kalman_avg > 0) //get new window length
	{
		window_width = (uint8_t)(((_K_F[zc_filt].kalman_avg>>(uint8_t)FIXED_BITS)*(uint16_t)WINDOW_WIDTH_NUM)/(uint16_t)WINDOW_WIDTH_DEN); //60%
		//constrain window length
		if (window_width < (uint8_t)MIN_WINDOW_LENGTH)
			window_width = (uint8_t)MIN_WINDOW_LENGTH;
		if (window_width > (uint8_t)MAX_WINDOW_LENGTH)
			window_width = (uint8_t)MAX_WINDOW_LENGTH;
	}

	//iterate through new samples
	last_pt = data_ptr+(uint16_t)ARRAY_LENGTH - (uint16_t)INTERVAL; //most recent point in raw_data
	if (last_pt >= (uint16_t) ARRAY_LENGTH)
		last_pt -= (uint16_t)ARRAY_LENGTH;
	first_pt = data_ptr + (uint16_t)ARRAY_LENGTH -(uint16_t)INTERVAL - baseline_cnt -1; //oldest point in raw_data
	if (first_pt >= (uint16_t)ARRAY_LENGTH)
		first_pt -= (uint16_t)ARRAY_LENGTH;
	mid_pt = first_pt + (baseline_length>>1)+1;
	if (mid_pt >= (uint16_t)ARRAY_LENGTH)
		mid_pt -= ARRAY_LENGTH;
	for (uint8_t n = 0; n < (uint8_t) INTERVAL; n++)
	{
		if (baseline_cnt < baseline_length)
			baseline_cnt++;
		if (baseline_cnt == baseline_length)
		{
			data_cnt++;
			for (uint8_t ch = 0; ch<2; ch++) //for IR and red channels
			{
				baseline = baseline_sum[ch] >> HPF_BITS;
				temp1 = (((int32_t) raw_data[ch][mid_pt]) - baseline);
				baseline_sum[ch] += raw_data[ch][last_pt];
				baseline_sum[ch] -= raw_data[ch][first_pt];

				//constraint to int16 range
				if (temp1 > 0x00007FFFL)
					temp1 = 0x00007FFFL;
				if (temp1 < -0x00008000L)
					temp1 = -0x00008000L;
				flat_data[ch] = (int16_t) temp1; //assign constrained value
				sum_abs_error[ch] += (uint32_t)abs(temp1);
			}
			//increment pointers
			first_pt++;
			if(first_pt == (uint16_t)ARRAY_LENGTH)
				first_pt -= (uint16_t)ARRAY_LENGTH;
			mid_pt++;
			if (mid_pt >= (uint16_t) ARRAY_LENGTH)
				mid_pt -= (uint16_t)ARRAY_LENGTH;
			last_pt++;
			if (last_pt >= (uint16_t) ARRAY_LENGTH)
				last_pt -= (uint16_t)ARRAY_LENGTH;
		}
		else if (baseline_cnt >= 0)
		{ //build up initial baseline
			for (uint8_t ch = 0; ch < 2; ch++)
			{
				baseline_sum[ch] += raw_data[ch][last_pt+n];
			}
		}
		window_beat_check(); //run window beat detection method
		prev_window_width = window_width; //update window
	}

	//calculate the heart rate period and average pulse amplitudes.
	beat_sum = 0;
	uint8_t skipped = 0;
	for(uint8_t n = 0; n < beat_cnt[IR]; n++)
	{
		if(beat_periods[n] == 0)
			skipped++;
		beat_sum += beat_periods[n];
	}

	if(beat_cnt[IR]-skipped >0 && beats_found > 1 )
	{
		window_beat_period1f = (beat_sum<<(uint8_t)FIXED_BITS)/(uint16_t)(beat_cnt[IR]-skipped);
		systole_found = 1;
		beat_amp[IR] = 0;
		for (uint8_t n = 0; n < beat_cnt[IR]; n++)
		{
			beat_amp[IR] += beat_amps[IR][n];
		}
		beat_amp[IR] /= (int16_t)beat_cnt[IR];
#ifdef USE_WINDOW_RR
		systole2 = beat_amp[IR];
#endif
	}
	if(beat_cnt[RED]>0 && beats_found > 1)
	{
		beat_amp[RED] = 0;
		for (uint8_t n = 0; n < beat_cnt[RED]; n++)
		{
			beat_amp[RED] += beat_amps[RED][n];
		}
		beat_amp[RED] /= (int16_t)beat_cnt[RED];
	}

	if (baseline_cnt == baseline_length)
	{

		//get the pulse amplitude information for SpO2
		for(uint8_t ch = 0; ch < 2; ch++)
		{
			sum_abs[ch][sum_abs_ptr] = sum_abs_error[ch];
		}
		//increment count of available intervals
		if(sum_abs_cnt < NUM_INTERVALS_FOR_RMS)
			sum_abs_cnt++;
		//increment circular buffer pointer
		sum_abs_ptr++;
		if(sum_abs_ptr == (uint8_t)NUM_INTERVALS_FOR_RMS) //rollover
			sum_abs_ptr = 0;
	}
}

/******************************************************
 * Name:		get_rms_from_sub_abs
 * Function:	calculate quasi-RMS (sum of absolute error)
 * from several intervals of basline-removed PPG signal
 * for use with window method
 * Parameters:	none
 * Return:		none
 ******************************************************/
void get_rms_from_sum_abs(void)
{
	if(sum_abs_cnt == (uint8_t) NUM_INTERVALS_FOR_RMS )
	{
		ppg_rms[0] = 0;
		ppg_rms[1] = 0;
		for (uint8_t ch = 0; ch < 2; ch++)
		{
			for (uint8_t n = 0; n < (uint8_t) NUM_INTERVALS_FOR_RMS; n++)
			{
				ppg_rms[ch] += sum_abs[ch][n];
			}
			ppg_rms[ch] = (ppg_rms[ch]<<FIXED_BITS) / (uint32_t)((uint16_t) NUM_INTERVALS_FOR_RMS * (uint16_t) INTERVAL);
		}
	}
}

/******************************************************
 * Name:		get_dc_from_baseline
 * Function:	get DC level from basline_sum of this interval
 * For use with window method
 * Parameters:	none
 * Return:		none
 ******************************************************/
void get_dc_from_baseline(void)
{
	if (baseline_cnt == ((uint16_t)1) << HPF_BITS) //if we have enough points
	{
		for (uint8_t ch = 0; ch<2; ch++) {
			mean[ch] = (baseline_sum[ch]>>HPF_BITS) + (uint32_t)target_counts[ch];
		}
	}
}

/******************************************************************
 * Name:		window_beat_check
 * Function:	recursive method to detect beats
 * checks if a point has been a max or a min for the
 * duration of a window of width 40% of the expected heart rate
 * Since the dicrotic notch is within 40% of the expected pulse width of the peak
 * the dicrotic notch cannot hold the entire window and is not counted as
 * a beat. Relies on an accurate estimate of the expected pulse with, which
 * comes from the kalman filtered value of the threshold crossing method.
 * Parameters:	none
 * Return:		none
 *******************************************************************/
void window_beat_check(void)
{
	static uint8_t check_for_systole[] = {0,0};
	static int16_t prev_data[2];
	int16_t trial_period = 0;
	if(data_cnt>1)
	{
		//for both channels
		for (uint8_t ch = 0; ch < 2; ch++)
		{
			/********/
			//if we have an existing max
			if (max_cnt[ch] > 0)
			{
				//check if previous max is out of the window
				if ((data_cnt - max_position[ch]) > window_width) //e.g. max_position = 10, data_cnt = 15, window_width = 4 (data exists up to 14) useful data is a 11, 12, 13, 14, so can't use 10.
				{
					//in the case the new window is smaller
					if (window_width < prev_window_width)
					{
						//check if the max is less than the previous window width
						if ((data_cnt - max_position[ch] < prev_window_width)) //e.g. max position = 10, data_cnt = 15, prev_width = 6 --> 15-10 = 5 which is less than 6.
						{
							//In this case if the window width hadn't changed this point would have become a max.
							max_cnt[ch]++;
						}
						else
						{

							max_cnt[ch] = 0; //reset and find a new max
						}
					}
					else
					{
						max_cnt[ch] = 0; //reset and find a new max
					}
				}
			}
			//we need to check for a new max use the first point (anything else would not have been max long enough to be considered a peak)
			// point must be rising to be a candidate for max
			if ( flat_data[ch] > prev_data[ch] )
			{
				if ( (max_cnt[ch] == 0) || (flat_data[ch] > max_value[ch]) )
				{
					max_found[ch] = 0;
					max_position[ch] = data_cnt;
					max_value[ch] = flat_data[ch];
					max_cnt[ch] = 1;
				}
				else
				{
					max_cnt[ch]++;
				}
			}
			else
			//previous max is still valid
			//i.e. the max value must bypass this comparison window_width times to qualify as a peak
			{
				max_cnt[ch]++;
			}
			//check if we found a max
			if (max_cnt[ch] >= window_width)
			{
				//if we need a max, log the current max as a peak (e.g. if the window grew and previous max still qualifies as a max we don't need it)
				if (max_found[ch] == 0)
				{
					max_found[ch] = 1;
					diastole_position[ch] = max_position[ch];
					diastole_value[ch] = max_value[ch];
					check_for_systole[ch] = 1;
					if (ch == (uint8_t)IR)
					{
						if (diastole_trend == 0)
						{
							diastole_trend = diastole_value[ch];
						}
						else
						{
							diastole_trend += (diastole_value[ch] - diastole_trend) >> trend_iir_divisor_bits;
						}
					}
				}
			}//end max search

			/******/
			//check for mins
			if (min_cnt[ch] > 0)
			{
				//check if previous min is out of the window
				if ((data_cnt - min_position[ch]) > window_width) //e.g. min_position = 10, data_cnt = 15, window_width = 4 (data exists up to 14) useful data is a 11, 12, 13, 14, so can't use 10.
				{
					//in the case the new window is smaller
					if (window_width < prev_window_width)
					{
						//check if the min is less than the previous window width
						if ((data_cnt - min_position[ch] < prev_window_width)) //e.g. min position = 10, data_cnt = 15, prev_width = 6 --> 15-10 = 5 which is less than 6.
						{
							//In this case if the window width hadn't changed this point would have become a min.
							min_cnt[ch]++;
						}
						else
						{

							min_cnt[ch] = 0; //reset and find a new min
						}
					}
					else
					{
						min_cnt[ch] = 0; //reset and find a new min
					}
				}
			}
			//we need to check for a new min use the first point (anything else would not have been min long enough to be considered a peak_
			// point must be falling to be a candidate for min
			if ( flat_data[ch] < prev_data[ch] )
			{
				if ( (min_cnt[ch] == 0) || (flat_data[ch] < min_value[ch]) )
				{
					min_found[ch] = 0;
					min_position[ch] = data_cnt;
					min_value[ch] = flat_data[ch];
					min_cnt[ch] = 1;
				}
				else
				{
					min_cnt[ch]++;
				}
			}
			else
			//previous min is still valid
			{
				min_cnt[ch]++;
			}
			//check if we found a min
			if (min_cnt[ch] >= window_width)
			{
				//if we need a min, log the current max as a valley (e.g. if the window grew and previous min still qualifies as a min we don't need it)
				if (min_found[ch] == 0)
				{
					min_found[ch] = 1;
					prev_systole_position[ch] = systole_position[ch];
					systole_position[ch] = min_position[ch];
					systole_value[ch] = min_value[ch];
					//register a beat
					if (check_for_systole[ch] == 1)
					{
						if (ch == IR)
						{
							if(beats_found < 2)
							{
								beats_found++;
							}
							if(beats_found > 1)
							{
								trial_period = (int16_t) (systole_position[ch] - prev_systole_position[ch]);
								if (trial_period <= SAMPLE_LENGTH && trial_period >= MIN_HR_PERIOD)
								{
									beat_periods[beat_cnt[ch]] = trial_period;
								}
								else
								{
									beat_periods[beat_cnt[ch]] = 0;
								}
							}
						}
						beat_amps[ch][beat_cnt[ch]] = diastole_value[ch]-systole_value[ch];
						beat_cnt[ch]++;
						if (ch == (uint8_t)IR)
						{
							if (systole_trend == 0)
							{
								systole_trend = systole_value[ch];
							}
							else
							{
								systole_trend += (systole_value[ch] - systole_trend) >> trend_iir_divisor_bits;
							}
						}
						check_for_systole[ch] = 0;
					}
				}
			}//end min search
			prev_data[ch] = flat_data[ch]; //update previous data point
		}//for each channel
	} //if data
	else if (data_cnt == 1)
	{
		prev_data[0] = flat_data[0];
		prev_data[1] = flat_data[1];
	}
}//end function



#ifdef USE_CLASSIC_RMS
/*********************************************************
* Name:       get_rms_classic
* Function:   calculate RMS of PPG signal from
* baseline-removed data in AC1f for IR and Red
* Parameters:
* 	uint16_t array_len - length of array
* 	uint16_t rms_len - length of array to actually add up
*	(baseline-removed portion)
* Return:     none
* ********************************************************/
void get_rms_classic(uint16_t array_len, uint16_t rms_len)
{
	if (rms_len == 0 || rms_len > array_len || array_len == 0 || rms_len == 0)
		{
			return;
		}
		uint16_t start_pt = (array_len - rms_len) >> 1;
		uint16_t end_pt = start_pt + rms_len;

		for (uint8_t channel = 0; channel < 2; channel++)
		{
			//calculate average difference from zero
			uint32_t var1f = 0;
			for (uint16_t n = start_pt; n < end_pt; n++)
			{
				var1f += (uint32_t) (labs( (int32_t) AC1f[channel][n]) * labs((int32_t)AC1f[channel][n])); //functions same as RMS but easier to compute
			}
			ppg_rms[channel] = uint_sqrt((var1f<<FIXED_BITS) /(uint32_t) rms_len);
		} //end channel loop
}
#else

/*********************************************************
* Name:       get_rms_simple
* Function:   calculate effective RMS of PPG signal from
* baseline-removed data in AC1f for IR and Red using the
* absolute difference from zero (simpler than RMS) but
* analogous
* Parameters:
* 	uint16_t array_len - length of array
* 	uint16_t rms_len - length of array to actually add up
*	(baseline-removed portion)
* Return:     none
* ********************************************************/
void get_rms_simple(uint16_t array_len, uint16_t rms_len)
{
	if (rms_len == 0 || rms_len > array_len || array_len == 0 || rms_len == 0)
	{
		return;
	}
	uint16_t start_pt = (array_len - rms_len) >> 1;
	uint16_t end_pt = start_pt + rms_len;

	for (uint8_t channel = 0; channel < 2; channel++)
	{
		//calculate average difference from zero
		uint32_t dif1f = 0;
		for (uint16_t n = start_pt; n < end_pt; n++)
		{
			dif1f += (uint32_t) (labs((int32_t) AC1f[channel][n])); //functions same as RMS but easier to compute
		}
		ppg_rms[channel] = (dif1f<<FIXED_BITS) / (uint32_t) rms_len;
	} //end channel loop
}
#endif

#ifdef USE_PVI
/************************************************************************************
 * Name:			get_pvi
 * Function:
 *	This this function calculates the estimated amplitude of one heart beat.
 * It is similar to get_rms_simple except is uses less of the buffer.
 * So it responds faster. It should be nominally similar to what we get from the triangle filtered data
 * and be a useful input to the RR algorithm
 * PVi stands for pleth variability index.
 * Parameters:
 *	int16_t hpf_len - this is the length of the array that has been high pass filtered
 *	int16_t period_1f - this is the period of the heart beat in samples with fixed precision
 * Return:
 * 	uint32_t pvi - effective pleth variability index for the RR calculation
 ************************************************************************************/
void get_pvi(uint16_t hpf_len, uint16_t period_1f)
{
	int16_t last_pt = hpf_len - 1;
	int16_t period = period_1f >> FIXED_BITS;
	int16_t first_pt = (last_pt - period) + 1;
	//get mean
	int32_t mean = 0;
	for (int16_t n = first_pt; n <= last_pt; n++)
	{
		mean += (int32_t) AC1f[IR][n];
	}
	mean /= (int32_t) period;
	for (uint16_t n = first_pt; n <= last_pt; n++)
	{
		pvi += labs(((int32_t) AC1f[IR][n]) - mean); //functions same as RMS but easier to compute
	}
	pvi /= (int32_t) period;
	//get RMS simple over just one heart beat period (the most recent)
	if (pvi_avg == 0 && pvi > 0)
	{
		pvi_avg = pvi;
	}
	else
	{
		pvi_avg += (pvi - pvi_avg) * (int32_t) PVI_FILTER_NUM
				/ (int32_t) PVI_FILTER_DEN;
	}
}
#endif

#ifdef USE_SG
/*********************************************************
* Name:       set_sg_interval
* Function:   check if the HR is too high and shorten the
* sg filter interval and vice-versa
* Parameters: none
* Return:     none
* ********************************************************/
void set_sg_interval(void)
{
	if (sg_interval == 0)
	{
		if (period2use1f < (int16_t) SHORT_PER1F_THRESH_DOWN)
		{
			sg_interval = SHORT_SG;
		}
		else
		{
			sg_interval = LONG_SG;
		}
	}
	else if ((sg_interval == LONG_SG)
			&& (period2use1f < (int16_t) SHORT_PER1F_THRESH_DOWN))
	{
		persist_down++; //heart rate is going up (interval goes down)
		persist_up = 0;
		if (persist_down >= PERSIST)
		{
			sg_interval = SHORT_SG;
			persist_down = 0;
		}
	}
	else if ((sg_interval == SHORT_SG)
			&& (period2use1f > (int16_t) SHORT_PER1F_THRESH_UP))
	{
		persist_up++;
		persist_down = 0;
		if (persist_up >= PERSIST)
		{
			sg_interval = LONG_SG;
			persist_up = 0;
		}
	}
}
#endif

/************************************************************************************
 * Name:			get_pressure
 * Function:
 *	Estimates the finger pressure by comparing whether the systoles (valleys) or diastoles (peaks)
 *	are more pronounced. At high pressure top of waveform (diastole) squares off leading to more pronounced
 *	diastoles. Intended to be used to correct SpO2 readings for finger pressure (unverified).
 * Parameters:
 *	none
 * Return:
 * 	none
 ************************************************************************************/
void get_pressure(void)
{
	if(diastole_trend > 0 && systole_trend < 0)
	{
		pressure_factor = ((labs(systole_trend) << FIXED_BITS)<<FIXED_BITS) / diastole_trend; //64x ratio of systole to diastole (higher ratio = higher pressure = more + correction to SpO2 needed	}
	}
}

#ifdef USE_NOISE_CORRECTION
/************************************************************************************
 * Name:			do_noise_correction
 * Function:		remove estimated baseline Tx noise from the signal estimates to improve SpO2 at low PI
 * Parameters:		none
 * Return:			none
 **********************************************************************************/
void do_noise_correction(void)
{
	int32_t noise[2];
#ifdef SCALE_TX_NOISE
	noise[RED] = ((((int32_t)MAX_NOISE)<<FIXED_BITS) * (int32_t)r_current / (int32_t)1023);
	noise[IR] =  ((((int32_t)MAX_NOISE)<<FIXED_BITS) * (int32_t)ir_current / (int32_t)1023);
#else
	noise[RED] = ((int32_t)TYP_NOISE)<<FIXED_BITS;
	noise[IR] =  ((int32_t)TYP_NOISE)<<FIXED_BITS;
#endif
	if (ppg_rms[RED] > noise[RED]) //if the noise is almost as big as the signal, we aren't looking at people
		ppg_rms[RED] = uint_sqrt( (uint32_t)( ((int32_t)ppg_rms[RED] * (int32_t)ppg_rms[RED]) - (noise[RED]*noise[RED]) ) );
	if (ppg_rms[IR] > noise[IR])
		ppg_rms[IR] = uint_sqrt( (uint32_t)( ((int32_t)ppg_rms[IR] * (int32_t)ppg_rms[IR]) - (noise[IR]*noise[IR]) ) );

}
#endif


/*************************************
 * Name: 		round_dec_spo2
 * Function:	decimate spo2 (divide by 10) including rounding
 * Parameters:	display_spo2 (10x actual SpO2 percentage)
 * Return: 		decimated, rounded dispay_spO2 value for two digit display
 ************************************/
uint16_t round_dec_spo2(uint16_t spo2_val)
{
	uint16_t new_val;
	uint16_t display_spo2_round;
	if (spo2_val > (uint16_t)0)
	{
		new_val = spo2_val/(uint16_t)10;
		display_spo2_round = spo2_val - (new_val*(uint16_t)10);
		if (display_spo2_round >= 5)
			new_val++;
		#ifndef SPO2_DEBUG
			if (new_val>100)
				new_val = 100;
		#endif
		return new_val;
	}
	else
	{
		return spo2_val;
	}
}
