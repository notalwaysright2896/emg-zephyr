#include <math.h>
#include "dsp.h"
#include <stdint.h>
#include <stddef.h>
#include <string.h>

#define NOTCH_B0  0.99738884f
#define NOTCH_B1 -1.97021865f
#define NOTCH_B2  0.99738884f
#define NOTCH_A1 -1.97021865f
#define NOTCH_A2  0.99477767f

#define BP0_B0  0.37932084f
#define BP0_B1  0.75864168f
#define BP0_B2  0.37932084f
#define BP0_A1  1.03038032f
#define BP0_A2  0.28857974f

#define BP1_B0  1.0f
#define BP1_B1  2.0f
#define BP1_B2  1.0f
#define BP1_A1  1.32403253f
#define BP1_A2  0.63959825f

#define BP2_B0  1.0f
#define BP2_B1 -2.0f
#define BP2_B2  1.0f
#define BP2_A1 -1.82821268f
#define BP2_A2  0.83680899f

#define BP3_B0  1.0f
#define BP3_B1 -2.0f
#define BP3_B2  1.0f
#define BP3_A1 -1.92330636f
#define BP3_A2  0.9319539f
#define N_IMU_CHANNELS   6

static float sig_normal[WINDOW_SIZE];

typedef struct Biquad {
    float b0, b1, b2;
    float a1, a2;
    float x1, x2;
    float y1, y2;
} Biquad;

static float biquad_process(Biquad *f, float x) {
    float y = f->b0*x + f->b1*f->x1 + f->b2*f->x2
                      - f->a1*f->y1 - f->a2*f->y2;
    f->x2 = f->x1;  f->x1 = x;
    f->y2 = f->y1;  f->y1 = y;
    return y;
}

static Biquad notch[3] = {
    {NOTCH_B0, NOTCH_B1, NOTCH_B2, NOTCH_A1, NOTCH_A2, 0,0,0,0},
    {NOTCH_B0, NOTCH_B1, NOTCH_B2, NOTCH_A1, NOTCH_A2, 0,0,0,0},
    {NOTCH_B0, NOTCH_B1, NOTCH_B2, NOTCH_A1, NOTCH_A2, 0,0,0,0},
};

static Biquad bp[3][4] = {
    {
        {BP0_B0, BP0_B1, BP0_B2, BP0_A1, BP0_A2, 0,0,0,0},
        {BP1_B0, BP1_B1, BP1_B2, BP1_A1, BP1_A2, 0,0,0,0},
        {BP2_B0, BP2_B1, BP2_B2, BP2_A1, BP2_A2, 0,0,0,0},
        {BP3_B0, BP3_B1, BP3_B2, BP3_A1, BP3_A2, 0,0,0,0},
    },
    {
        {BP0_B0, BP0_B1, BP0_B2, BP0_A1, BP0_A2, 0,0,0,0},
        {BP1_B0, BP1_B1, BP1_B2, BP1_A1, BP1_A2, 0,0,0,0},
        {BP2_B0, BP2_B1, BP2_B2, BP2_A1, BP2_A2, 0,0,0,0},
        {BP3_B0, BP3_B1, BP3_B2, BP3_A1, BP3_A2, 0,0,0,0},
    },
    {
        {BP0_B0, BP0_B1, BP0_B2, BP0_A1, BP0_A2, 0,0,0,0},
        {BP1_B0, BP1_B1, BP1_B2, BP1_A1, BP1_A2, 0,0,0,0},
        {BP2_B0, BP2_B1, BP2_B2, BP2_A1, BP2_A2, 0,0,0,0},
        {BP3_B0, BP3_B1, BP3_B2, BP3_A1, BP3_A2, 0,0,0,0},
    },
};

float emg_filter(uint8_t ch, float sample) {
    sample = biquad_process(&notch[ch], sample);
    sample = biquad_process(&bp[ch][0], sample);
    sample = biquad_process(&bp[ch][1], sample);
    sample = biquad_process(&bp[ch][2], sample);
    sample = biquad_process(&bp[ch][3], sample);
    return sample;
}

void dsp_reset_filters(void)
{
    for (uint8_t ch = 0; ch < 3; ch++) {
        notch[ch].x1 = notch[ch].x2 = 0.0f;
        notch[ch].y1 = notch[ch].y2 = 0.0f;

        for (uint8_t s = 0; s < 4; s++) {
            bp[ch][s].x1 = bp[ch][s].x2 = 0.0f;
            bp[ch][s].y1 = bp[ch][s].y2 = 0.0f;
        }
    }
}

// ======================================================
// RMS DE VENTANA (sobre señal filtrada, sin normalizar)
// ======================================================
// Réplica de np.sqrt(np.mean(w**2)) del pipeline de entrenamiento.
float window_rms(const float *w, uint16_t n) {
    float s = 0.0f;
    for (uint16_t i = 0; i < n; i++) s += w[i] * w[i];
    return sqrtf(s / (float)n);
}

// ======================================================
// FEATURES EMG
// ======================================================
// Orden exacto de extract_emg_features() del pipeline:
//   [0] MAV  [1] STD  [2] RMS  [3] WL  [4] Range  [5] ZC
// Las seis se calculan sobre la ventana NORMALIZADA (media 0, sigma 1),
// igual que en Python.
void compute_features(const float *win, uint16_t n, float out_features[N_FEATURES_EMG]) {
  float sum_normal = 0.0f, sum_std = 0.0f;

  for (uint16_t i = 0; i < n; ++i) sum_normal += win[i];
  float mean = sum_normal / (float)n;

  for (uint16_t i = 0; i < n; i++) {
    float diff = win[i] - mean;
    sum_std += diff * diff;
  }
  float sig_std = sqrtf(sum_std / (float)n);

  // Python: if sig_std > 1e-8 -> normaliza; si no, usa la señal tal cual.
  if (sig_std > 1e-8f) {
    for (uint16_t i = 0; i < n; i++) sig_normal[i] = (win[i] - mean) / sig_std;
  } else {
    for (uint16_t i = 0; i < n; i++) sig_normal[i] = win[i];
  }

  // ARREGLO 1 — out_features[1] debe ser la desviación de la señal
  // NORMALIZADA (como np.std(sig_norm) en Python), no la de la señal cruda.
  float mean_n = 0.0f;
  for (uint16_t i = 0; i < n; i++) mean_n += sig_normal[i];
  mean_n /= (float)n;
  float acc_n = 0.0f;
  for (uint16_t i = 0; i < n; i++) {
    float d = sig_normal[i] - mean_n;
    acc_n += d * d;
  }
  float std_norm = sqrtf(acc_n / (float)n);

  float sum_sq = 0.0f, sum_abs = 0.0f, wl = 0.0f;
  float max_val = -1e9f, min_val = 1e9f;
  for (uint16_t i = 0; i < n; i++) {
    float sample = sig_normal[i];
    sum_sq  += sample * sample;
    sum_abs += fabsf(sample);
    if (i > 0) wl += fabsf(sig_normal[i] - sig_normal[i - 1]);
    if (sample > max_val) max_val = sample;
    if (sample < min_val) min_val = sample;
  }

  float mav   = sum_abs / (float)n;
  float rms   = sqrtf(sum_sq / (float)n);
  float range = max_val - min_val;

  // ZC como np.sum(np.diff(np.sign(sig_norm)) != 0): cuenta todo cambio
  // de signo, incluidas las transiciones que pasan exactamente por cero.
  uint16_t zc = 0;
  for (uint16_t i = 0; i < n - 1; i++) {
    float a = sig_normal[i], b = sig_normal[i + 1];
    int sa = (a > 0.0f) - (a < 0.0f);
    int sb = (b > 0.0f) - (b < 0.0f);
    if (sa != sb) zc++;
  }

  out_features[0] = mav;
  out_features[1] = std_norm;
  out_features[2] = rms;
  out_features[3] = wl;
  out_features[4] = range;
  out_features[5] = (float)zc;
}

// ======================================================
// FEATURES IMU
// ======================================================
void compute_imu_features(const float *imu_win, uint16_t n, float out_features[N_FEATURES_IMU]) {
  uint8_t feat_idx = 0;
  const uint16_t mid = n / 2;

  float sum_t  = 0.0f;
  float sum_t2 = 0.0f;
  for (uint16_t i = 0; i < n; i++) {
    sum_t  += (float)i;
    sum_t2 += (float)i * (float)i;
  }
  float denom_t = (float)n * sum_t2 - sum_t * sum_t;

  for (uint8_t ch = 0; ch < N_IMU_CHANNELS; ch++) {
    float sum_abs = 0.0f, sum_sq = 0.0f, sum_val = 0.0f, wl = 0.0f;
    for (uint16_t i = 0; i < n; i++) {
      float v = imu_win[i * N_IMU_CHANNELS + ch];
      sum_abs += fabsf(v);
      sum_sq  += v * v;
      sum_val += v;
      if (i > 0) wl += fabsf(v - imu_win[(i-1) * N_IMU_CHANNELS + ch]);
    }
    float mean_ch = sum_val / (float)n;
    float var_ch  = sum_sq / (float)n - mean_ch * mean_ch;
    if (var_ch < 0.0f) var_ch = 0.0f;          // protege contra error de redondeo
    out_features[feat_idx++] = sum_abs / (float)n;
    out_features[feat_idx++] = sqrtf(var_ch);
    out_features[feat_idx++] = sqrtf(sum_sq / (float)n);
    out_features[feat_idx++] = wl;
  }

  for (uint8_t ch = 0; ch < N_IMU_CHANNELS; ch++) {
    float sum_val = 0.0f;
    for (uint16_t i = 0; i < n; i++) sum_val += imu_win[i * N_IMU_CHANNELS + ch];
    out_features[feat_idx++] = sum_val / (float)n;
  }

  for (uint8_t ch = 0; ch < N_IMU_CHANNELS; ch++) {
    // ARREGLO 2 — el centinela del máximo debe ser el valor MÁS BAJO posible
    // y el del mínimo el MÁS ALTO, para que la primera muestra los desplace.
    // Antes estaba al revés y range devolvía 2e9 constante.
    float max_val = -1e9f, min_val = 1e9f;
    float sum_tx = 0.0f, sum_x = 0.0f, e1 = 0.0f, e2 = 0.0f;
    for (uint16_t i = 0; i < n; i++) {
      float v = imu_win[i * N_IMU_CHANNELS + ch];
      if (v > max_val) max_val = v;
      if (v < min_val) min_val = v;
      sum_tx += (float)i * v;
      sum_x  += v;
      if (i < mid) e1 += v * v;
      else         e2 += v * v;
    }
    float range = max_val - min_val;
    float slope = (denom_t > 1e-8f) ? ((float)n * sum_tx - sum_t * sum_x) / denom_t : 0.0f;
    // Python: e1_mean / (e2_mean + 1e-8)
    float ratio = (e1 / (float)mid) / ((e2 / (float)(n - mid)) + 1e-8f);
    out_features[feat_idx++] = range;
    out_features[feat_idx++] = slope;
    out_features[feat_idx++] = ratio;
  }

  const uint8_t CORR_I[6] = {0, 0, 1, 3, 3, 4};
  const uint8_t CORR_J[6] = {1, 2, 2, 4, 5, 5};
  for (uint8_t p = 0; p < 6; p++) {
    uint8_t ci = CORR_I[p], cj = CORR_J[p];
    float mean_i = 0.0f, mean_j = 0.0f;
    for (uint16_t i = 0; i < n; i++) {
      mean_i += imu_win[i * N_IMU_CHANNELS + ci];
      mean_j += imu_win[i * N_IMU_CHANNELS + cj];
    }
    mean_i /= (float)n;
    mean_j /= (float)n;
    float cov = 0.0f, std_i = 0.0f, std_j = 0.0f;
    for (uint16_t i = 0; i < n; i++) {
      float xi = imu_win[i * N_IMU_CHANNELS + ci] - mean_i;
      float xj = imu_win[i * N_IMU_CHANNELS + cj] - mean_j;
      cov   += xi * xj;
      std_i += xi * xi;
      std_j += xj * xj;
    }
    // Python: mean(xi*xj) / (std(xi)*std(xj)), con guarda sobre el producto de std
    float sdi = sqrtf(std_i / (float)n);
    float sdj = sqrtf(std_j / (float)n);
    float denom = sdi * sdj;
    out_features[feat_idx++] = (denom > 1e-8f) ? ((cov / (float)n) / denom) : 0.0f;
  }
}


// Ring buffer with sliding window applied on 62.5% of the buffer
static SampleFrame window_buffer[WINDOW_SIZE];
static uint16_t head = 0;           // write position
static uint16_t step_counter = 0;   // samples since last window
static uint16_t window_start = 0;   // frozen read position
static uint8_t first_wrap_around_done = 0;

void acq_reset_buffer(void)
{
    head = 0;
    step_counter = 0;
    window_start = 0;
    first_wrap_around_done = 0;
}

uint8_t push_emg_imu_data_into_buffer(const SampleFrame *data_frame)
{
    uint8_t exec_result = 0;
    
    if (data_frame == NULL) {
        return 2;   // null pointer
    }

    window_buffer[head] = *data_frame;

    head++;
    if (head >= WINDOW_SIZE) {
        head = 0;
        if (!first_wrap_around_done) {
            first_wrap_around_done = 1;
            step_counter = 0;
            window_start = head;
            return 1;               // first full window
        }
    }

    if (first_wrap_around_done) {
        step_counter++;
        if (step_counter >= STEP) {
            step_counter = 0;
            window_start = head;
            exec_result = 1;        // new window ready
        }
    }

    return exec_result;
}

void get_emg_imu_buffer(SampleFrame *out_buffer)
{
    if (out_buffer == NULL) {
        return;
    }

    uint16_t start = window_start;

    memcpy(out_buffer,
           &window_buffer[start],
           sizeof(SampleFrame) * (WINDOW_SIZE - start));

    memcpy(out_buffer + (WINDOW_SIZE - start),
           window_buffer,
           sizeof(SampleFrame) * start);
}