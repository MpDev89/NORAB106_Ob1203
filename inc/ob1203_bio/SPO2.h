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

#ifndef __SPO2_H__
#define __SPO2_H__

#include "stdint.h"
/**************IMPORTANT***************************/
#define COMPUTE_RR //DEFINE THIS TO RUN ALG 2.5x MORE OFTEN FOR CALCULATING RESPIRATION RATE

#define SPO2_DEBUG

#define USE_WINDOW //Define this to use the window-based peak detection
#define USE_WINDOW_HR //define this to not do the triangle filter method (unverified)
//#define USE_WINDOW_RMS //otherwise using high pass filtered data in threshold crossing calc
//#define USE_WINDOW_P2P //otherwise using high pass filtered data in threshold crossing calc
#define USE_RMS_PI
#define USE_WINDOW_RR
#define NO_TRIANGLE_FILTER
#define USE_NOISE_CORRECTION
//#define SCALE_TX_NOISE // for use in applications where measured noise scales with LED current, otherwise typical (unscaled) noise is used
#define USE_PRESSURE_CORRECTION
//#define USE_R_P2P //CODE RELIC--DO NOT USE this uses the peak to peak amplitude determined Ratio of Ratios rather than the RMS from a detrended buffer
#define USE_SG //use the savitsky-golay filter to smooth noise without distorting the waveform shape (raw data buffer will contain filtered values)
//#define USE_PVI //declare this to use PVI instead of systole amplitude for RR
#define USE_P2P_NORM //when using filter method this selects the normalized peak amplitude
//#define QUICKSTART_RR //attempts to report RR sooner--initially less accurate, tends to be high
//#define USE_CLASSIC_RMS //versus simple average absolute deviation from baseline--more computation for classic RMS (n multiplications)
/*********************Abbreviations and definitions*************************/
typedef unsigned long long      uint64_t;
typedef signed long long        int64_t;
#define _K_F kalman_filters
#define FIXED_BITS 3 //for basic fixed precision enhancement. Don't change this without looking carefully at spo2.corr function >>2 instances and potential overflows.
#define IR 1 //channel definitions. Can't switch these (might seem illogical because IR data comes in first) because when we cycle through channels the last one to be analyzed with DC removal is IR, which is used for HR calculations
#define RED 0

#ifdef COMPUTE_RR //compile option for respiration rate (set in Oximeter.c)
	#define INTERVAL 40
#else
	#define INTERVAL 100
#endif

/******************Moving average filter length (bandwidth)*************************/
//running low pass filter length
	#define NUM2AVG 8
	#define AVG_BITS 3

/****************Sample rate-dependent parameters defining HR data buffer size and startup****************************/

#define SAMPLE_LENGTH (148) //40.5 BPM at 100sps
#define MAX_WINDOW_LENGTH 64 //40% of sample length--rounded to nearest power of 2 for fast masking
#define MIN_WINDOW_LENGTH 12 //40% of sample length at max HR
#define MIN_PPG_FALLTIME (8)
#define ARRAY_LENGTH (320) //set this to at least 2*ARRAY_LENGTH. Threshold crossing count duration will be this minus - 63.
#define MIN_HR_PERIOD (32) //max HR is 6000/MIN_HR_PERIOD, so 32 = 187.5 bpm
#define MAX_HR_PERIOD (SAMPLE_LENGTH) //min HR is 6000/MAX_HR_PERIOD, so 148 = 41 bpm
#define STABILITY_PERIOD (200) //add an extra number of samples to collect before analyzing (finger settling motion, signal drift, etc reduce initial accuracy)
#define SAMPLE_RATE (100) //100 samples per second --also adjust SAMPLE_RATE_PER_MINUTE if you change this
#define SAMPLE_RATE_PER_MIN 6000 //6000 //samples per minute (set to 60 * sample rate)
#define DEFAULT_GUESS 100 //60 BPM at 100sps (for triangle filter method)

#define MIN_ALG_RUNS_SWITCH_TO_LONGER_AVG (16)
#define MIN_ALG_RUNS (7) //minimum number of times the algorithm has to run before the display will update. Increases startup time, but increases accuracy of initial value.
#define B2B_DELAY (10) //number of algorithm runs before we start using the b2b method
/******************Triangle filter method parameters*/
#define PEAK_SENSITIVITY 8 //the fraction of the max-min hr value in the buffer that will detect a peak e.g. 10 means (max-min)/10 is large enough to be considered a peak
#define FIXED_FILTER_RUNS 4 //adds a delay to changing the b2b filter time so we can get more stable b2b values
#define MAX_TRIANGLE_FILTER_LENGTH (MAX_HR_PERIOD) //the longest FIR filter we would use for B2B is the MAX_HR_PERIOD
#define BAD_HR_THRESHOLD 6 //this is 4x the fraction of error relative to zero crossings that is allowable to consider
/******************Perfusion Index parameters**********************************/
#ifdef COMPUTE_RR
	#define PI_AVGS 12 //number of algorithm iteration runs to average on display
#else
	#define PI_AVGS 5 //number of algorithm runs at interval 100 to average on display
#endif
/********************Parameters for RR calculation**************************************/
#define USE_RR_DISPLAY_AVG
#define RR_DISPLAY_NUM2AVG 30 //(max 60 = 24 secs) Avg's samples on top of the previous Kalman average. Duration is DISPLAY_NUM2AVG * INTERVAL/SAMPLE_RATE
#define RR_DISPLAY_INITIAL_NUM2AVG 11 //initial 4.4 sec average
#define RR_DISPLAY_INITIAL_RUNS 24 //running a 4.4 sec average for 8 secs allows us to dump the first 3.6 seconds of data before transitioning to a longer average
#define NUM_RR_FILTERS 5
#define MAX_FILTER_LENGTH (8) //number of samples to average initially
#define MAX_BREATH_FILTER_LENGTH 28 //This sets the minimum detectable breathing rate 60/(interval/sample_rate*MBFL)
#define MAX_BREATH_FILTER_SPAN 45//1.6xMAX_BREATH_FILTER_LENGTH
#define MAX_BREATH_ARRAY_LENGTH  73 //max filter len 28 +max filter span 45 (2.6*max filter len)
#define START_BREATH_ARRAY_LENGTH 62
#define ALLOW_LONGEST_RR_FILTER_THRESHOLD (15<<FIXED_BITS) //allow longest RR filters if current breaths are coming once every N algorithm runs. e.g 17 alg runs = 17*0.4 = ~6.8 secs or ~9 RPM
#define RR_MAX_PERIOD_1F 300//longest allowed RR period in algorithm runs (4 RPM = period of ~37) in extended precision
#define RR_MIN_PERIOD_1F  20//shortest allowed RR period in algorithm runs (40 RPM) in extended precision
#define FILTER_DAMPING 12 //increasing this will increase the time to find the correct signal but it should also increase the stability
/*******Parameters for the high pass filter, threshold crossing method*******************/
#define HPF_BITS (6) //sets the high pass filter length, i.e. baseline_len = 1<<HPF_BITS, so 6 corresponds to a filter length of 64

#define HPF_THRESHOLD_DEN (5) //HPF threshold denominator
#define HPF_THRESHOLD_NUM (2) //HPF threshold numerator
#define MAX_HR_TO_USE_DEBOUNCING 140 //above this HR rate is so high, slope is such that there is little risk in a double crossing. Under-counting is a higher risk.
#define USE_HIGHER_CROSSING_COUNT_HR_BPM 140 //at 140 BPM switch to taking the larger of the two threshold crossing counts as risk of missing a beat due to breathing is higher than risk of double counting from a dicrotic notch
/***************************** Parameters for window peak detection method************/
#ifdef COMPUTE_RR
	#define MAX_BEATS_PER_INTERVAL 2
#else
	#define MAX_BEATS_PER_INTERVAL 4
#endif
#define INIT_WINDOW_WIDTH 40 // 3/5 of typical HR period
#define NUM_INTERVALS_FOR_RMS 6 //For USE_WINDOW_RMS this times interval is the number of samples averaged in the RMS estimate of SpO2
#define WINDOW_WIDTH_NUM 3
#define WINDOW_WIDTH_DEN 5 //ration of num/dem determines window width relative to current HR (e.g. 3/5 = 60%)
/****************************** Parameters for PVI calculation***********************/
#define PVI_FILTER_NUM 2
#define PVI_FILTER_DEN 3 //e.g. 2/3 for num = 2 and den = 3
/************************* Parameters for SG filter **********************************/
#define SHORT_SG 4 //must be a power of 2
#define LONG_SG 8 //must be a power of 2
#define SHORT_PER1F_THRESH_DOWN 400 //120 BPM
#define SHORT_PER1F_THRESH_UP 444 //110 BPM

#define PERSIST 5 //how many intervals the HR must go above or below threshold before switching SG filter length
//***********************Finger pressure correction parameters*******************************
#define MIN_PI_FOR_PRESSURE_CORRECTION 0.1 //no finger correction below this PI
#define PRESSURE_FACTOR_THRESHOLD 70 //pressure factor below this has no effect
#define PRESSURE_SLOPE_DENOM 9 //larger means less correction
#define PRESSURE_FACTOR_MAX 140 //pressure factor above this adds no correction
#define HR_FOR_PRESSURE_CORRECTION_UPPER_THRESH 120 //pressure factor relies on baseline period < HR period, so PF loses accuracy at higher HR
#define HR_FOR_PRESSURE_CORRECTION_LOWER_THRESH 110 //for hysteresis TODO: scale baseline period in window method
//********************** Parameters for SpO2 calibration ***************************************
// R - curve: SpO2 = Rsquare * R * R + Rlinear * R + Rconstant
#define Rsquare (0)
#define Rlinear (-48)
#define Rconstant (116.5)

#define MIN_SPO2 (60) //when DEBUG_SPO2 is not defined SPO2 below this is clipped to this value (not verifiable below this)
/********************** Parameters for CHECK_PI*******************************************/
#define MIN_RMS (152) //8x the minimum allowable RMS (avg dev) for IR channel
#define LOW_PI_LEVEL (0.15) ///below this we use a more stringent check on PI rms
#define NORMAL_PI_MAX_RMS (0.3) //RMS fraction of PI allowable with decent PI
#define LOW_PI_MAX_RMS (0.15) //RMS fraction of PI allowable with crappy PI
/********************** Parameters for noise correction***********************************/
#define MAX_NOISE 40 //Tx noise at max IR current (0x3F), for use in Tx-noise limited applications. Define SCALE_TX_NOISE
#define TYP_NOISE  15//for BEST_SNR mode, EK1 demo (scales a little with LED power, but not enough to implement SCALE_TX_NOISE)
//#define TYP_NOISE 25 //for MID_POWER, EK1 demo -- ranges from 20-35 depending on LED current
//#define TYP_NOISE 25 //for LOW_POWER, EK1 demo --ranges from 20-35 depending on LED current
/**************************End of algorithm parameters section***************************/


//functions
void add_sample(uint32_t ir_data, uint32_t r_data);
void calc_hr(void);
void calc_R_p2p(void);
void calc_R(void);
void calc_spo2(void);
void characterize_array_iir(uint8_t arr_num, int16_t new_val, int16_t* iir_avg, int16_t *iir_rms, int16_t* iir_rms_smooth);
void check_for_alg_reset(void);
uint16_t compare_hr(uint16_t zc_est, uint16_t b2b_est);
void copy_data(void);
int16_t div2n(int16_t num,uint8_t bits); //numerical divide by 2^n for integers. E.g. -1>>1 = -1. But rs(-1,1) = 0, just like 1>>1 = 0;
uint8_t count_sign_changes(int32_t* arr, uint8_t len);
uint8_t count_zero_crossings(int32_t* arr, uint8_t len);
uint8_t count_threshold_crossings_int16(int16_t* arr, uint16_t arr_len,uint8_t polarity);
void do_noise_correction(void);
void do_algorithm_part1(void);
void do_algorithm_part2(void);
void do_algorithm_part3(void);
void do_algorithm_part4(void); //in case we need to split RR algorithm into two parts
float get_avg_PI(float new_PI, float * pi_rms);
int8_t get_direction(int32_t data1, int32_t data2);
void get_DC(void);
void get_dc_from_baseline(void);
void get_pressure(void);
void get_pvi(uint16_t hpf_len, uint16_t period_1f);
void get_rms_from_sum_abs(void);
int8_t high_pass_filter(uint16_t baseline_bits, uint16_t *new_array_len);
void hpf_window_peak_detect(void);
void hpf_window_peak_detect_init(void);
uint16_t round_dec_spo2(uint16_t spo2_val);
int sign(int32_t val);

void SPO2_init(void); //call this first AND after any interruption in PPG data collection
#ifndef NO_TRIANGLE_FILTER
	void findminmax32(int32_t* data, uint16_t start_ind, uint16_t stop_ind, int32_t* c, int16_t* extreme, int8_t* type); //function to find minima and maxima in an array.
	int32_t div2n32(int32_t num, uint8_t bits); //int32 version (overloaded)
	void peak2peak(int32_t* array);
	void simple_peak_find(int32_t *y, int16_t *x_fit1f, int32_t *yfit, uint16_t x_center, int16_t step);
	void triangle_filter_new_arr(int16_t* arr, uint8_t arr_len, int32_t* new_arr, uint8_t num_slopes, int16_t* slopes, uint8_t* lengths, int16_t start_val, uint8_t subtract_avg); //returns filtered values in long array, unnormalized (max resolution).
#endif
uint32_t uint_sqrt(uint32_t val);
void window_beat_check(void);

#ifdef USE_CLASSIC_RMS
	void get_rms_classic(uint16_t array_len, uint16_t rms_len);
#else
	void get_rms_simple(uint16_t array_len, uint16_t rms_len);
#endif

#ifdef USE_SG
	void do_moving_avg(uint8_t ch);
	void sg_filt_raw_data(uint8_t ch);
	void set_sg_interval(void);
#endif

//variables
extern volatile uint16_t data_ptr;
extern int32_t mean1f[2];
extern float R; //back up R value used for SpO2 calculation with RMS calculation
extern float R_p2p; //R value used with successful peak detection
extern uint32_t ppg_rms[2]; //rms value in fixed precision
extern float perfusion_index[2];
extern int16_t raw_data[2][ARRAY_LENGTH];
extern uint16_t current_spo21f; //most recent SpO2 calculation in percent and fixed precision
extern uint16_t current_hr1f; //most recent heart rate value in BPM and fixed precision
extern volatile uint16_t sample_count; //keeps track of whether the sample buffer is full or not. If full then alg runs.
extern volatile uint32_t read_sample_count; //keeps track of total number of samples collected
extern volatile uint32_t missed_sample_count;
extern uint32_t prev_sample_count;
extern uint32_t prev_missed_samples;
extern uint16_t read_samples;
extern uint16_t missed_samples;
extern int32_t alg_start_sample_count; //records the number most recent sample when the algorithm starts
extern int32_t prev_alg_start_sample_count; //remembers the sample count start position of the previous alg run
extern int16_t b2b1f; //beat 2 beat time in # of samples with 3 bits extended precision
extern volatile uint8_t reset_kalman_hr; //flag to reset kalman filter for HR
extern volatile uint8_t reset_kalman_spo2; //flag to reset kalman filter for SpO2
extern uint16_t display_spo2; //value output to display
extern uint16_t display_hr; //value output to display
extern uint8_t samples2avg; //length of moving average filter for heart rate calculations
extern int32_t ir_peak_norm; //from simple_peak_find and get_peak_height

extern int32_t hr_data_buffer[MAX_BREATH_ARRAY_LENGTH];
extern uint8_t hr_data_buffer_ind;
extern uint32_t breathing_rate1f; //breaths per minute with fixed precision
extern float pi_rms_val;
extern float avg_PI;
extern int16_t iir_avg[NUM_RR_FILTERS];
extern int16_t iir_rms[NUM_RR_FILTERS];
extern int16_t iir_rms_smooth[NUM_RR_FILTERS];
extern uint8_t rr_filter_lens[NUM_RR_FILTERS]; //values are set in the class init function
extern int16_t alg_count;
extern uint8_t res_avg;//for resetting the 30sec RR average (after a finger was removed, e.g.)

extern uint16_t b2b_rms_norm1f;
extern uint8_t zero_crossings[NUM_RR_FILTERS];

extern int16_t hr_zc;
extern int16_t est_hr_period_from_zc1f;
extern uint8_t rr_display_num2avg;
extern uint8_t max_filter;
extern int32_t pvi;
extern int32_t pvi_avg;
#endif
