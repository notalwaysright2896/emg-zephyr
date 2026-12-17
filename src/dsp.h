#ifndef __DSP_H__
#define __DSP_H__
#include <stdint.h>

// emg window size
#define WINDOW_SIZE     768
#define STEP            288
#define N_FEATURES_EMG    6
#define N_FEATURES_IMU   54
#define IMU_DECIMATION   19   /* 2000/19 = 105 Hz, como la captura (104 Hz) */

typedef struct {
    float emg1;
    float emg2;
    float emg3;
    float ax;
    float ay;
    float az;
    float gx;
    float gy;
    float gz;
} SampleFrame;

void compute_features(const float *win, uint16_t n, float out_features[N_FEATURES_EMG]);
float emg_filter(uint8_t ch, float sample);
float window_rms(const float *w, uint16_t n);
void compute_imu_features(const float *imu_win, uint16_t n, float out_features[N_FEATURES_IMU]);
uint8_t push_emg_imu_data_into_buffer(const SampleFrame* data_frame);
void get_emg_imu_buffer(SampleFrame *out_buffer);
void dsp_reset_filters(void);
void acq_reset_buffer(void);

#endif