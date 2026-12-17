#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <string.h>
#include "dsp.h"
#include "rf_model.h"
#include "test_vectors.h"
#include <nrfx_timer.h>
#include <zephyr/drivers/clock_control.h>
#include <zephyr/drivers/clock_control/nrf_clock_control.h>
#include <nrfx_saadc.h>
#include "ble.h"
#include <zephyr/drivers/spi.h>

LOG_MODULE_REGISTER(main, LOG_LEVEL_INF);

K_SEM_DEFINE(emg_sem, 0, 1);
K_SEM_DEFINE(win_ready, 0, 1);
K_SEM_DEFINE(win_free, 1, 1);

#define CAP_N 512

#define IMU_SPI_OP  (SPI_WORD_SET(8) | SPI_TRANSFER_MSB | SPI_OP_MODE_MASTER)

static const struct spi_dt_spec imu_spi =
	SPI_DT_SPEC_GET(DT_NODELABEL(imu), IMU_SPI_OP, 0);

static int imu_read_reg(uint8_t reg, uint8_t *val)
{
	uint8_t tx[2] = { reg | 0x80, 0x00 };
	uint8_t rx[2] = { 0 };

	struct spi_buf     tx_buf = { .buf = tx, .len = sizeof(tx) };
	struct spi_buf     rx_buf = { .buf = rx, .len = sizeof(rx) };
	struct spi_buf_set tx_set = { .buffers = &tx_buf, .count = 1 };
	struct spi_buf_set rx_set = { .buffers = &rx_buf, .count = 1 };

	int err = spi_transceive_dt(&imu_spi, &tx_set, &rx_set);
	if (err) {
		return err;
	}

	*val = rx[1];
	return 0;
}

static int imu_write_reg(uint8_t reg, uint8_t val)
{
    uint8_t tx[2] = {reg & 0x7F, val};

    struct spi_buf tx_buf = {.buf = tx, .len = sizeof(tx)};
    struct spi_buf_set tx_set = {.buffers = &tx_buf, .count = 1};

    return spi_write_dt(&imu_spi, &tx_set);
}
static int imu_read_burst(uint8_t reg, uint8_t *buf, size_t len)
{
    uint8_t cmd = reg | 0x80;

    struct spi_buf tx_bufs[] = {
        {.buf = &cmd, .len = 1},
        {.buf = NULL, .len = len}
    };

    struct spi_buf rx_buffs[] = {
        {.buf = NULL, .len = 1},
        {.buf = buf, .len = len}
    };

    struct spi_buf_set tx_set = {.buffers = tx_bufs, .count = 2};
    struct spi_buf_set rx_set = {.buffers = rx_buffs, .count = 2};

    return spi_transceive_dt(&imu_spi, &tx_set, &rx_set);
}

static int16_t le16(const uint8_t *buf)
{
    return (int16_t)(buf[0] | (buf[1] << 8));
}

/* Mismos factores que Arduino_LSM9DS1, que genero los datos de entrenamiento.
 * OJO: para el giro ST documenta 70 mdps/LSB; la libreria usa 2000/32768. */
#define IMU_ACC_G_PER_LSB   (4.0f / 32768.0f)
#define IMU_GYR_DPS_PER_LSB (2000.0f / 32768.0f)

struct imu_sample {
    float ax, ay, az;   /* g   */
    float gx, gy, gz;   /* dps */
};

/* Lee giro y acel. Si falla el SPI no toca *out: se conserva el ultimo valor. */
static int imu_read(struct imu_sample *out)
{
    uint8_t g[6], a[6];
    int err;

    err = imu_read_burst(0x18, g, sizeof(g));   /* OUT_X_G  */
    if (err) {
        return err;
    }
    err = imu_read_burst(0x28, a, sizeof(a));   /* OUT_X_XL */
    if (err) {
        return err;
    }

    out->ax = le16(&a[0]) * IMU_ACC_G_PER_LSB;
    out->ay = le16(&a[2]) * IMU_ACC_G_PER_LSB;
    out->az = le16(&a[4]) * IMU_ACC_G_PER_LSB;
    out->gx = le16(&g[0]) * IMU_GYR_DPS_PER_LSB;
    out->gy = le16(&g[2]) * IMU_GYR_DPS_PER_LSB;
    out->gz = le16(&g[4]) * IMU_GYR_DPS_PER_LSB;
    return 0;
}

static volatile uint8_t last_cls;
static volatile uint16_t last_proc_us;
static volatile uint16_t perdidas;

static int16_t cap_buf[CAP_N][3];
static volatile uint32_t cap_idx = 0;
static volatile bool cap_armed = true;

K_SEM_DEFINE(cap_full, 0, 1);

#define N_ADC_CH 3

static nrfx_saadc_channel_t adc_channels[N_ADC_CH] = {
    NRFX_SAADC_DEFAULT_CHANNEL_SE(NRF_SAADC_INPUT_AIN0, 0),
    NRFX_SAADC_DEFAULT_CHANNEL_SE(NRF_SAADC_INPUT_AIN1, 1),
    NRFX_SAADC_DEFAULT_CHANNEL_SE(NRF_SAADC_INPUT_AIN2, 2),
};

static nrf_saadc_value_t adc_raw[N_ADC_CH];

static uint32_t discarded_windows;

/* Cuenta cada notificacion del timer, aceptada o descartada por el semaforo.
 * volatile porque la escribe el ISR y la lee el thread. */
static volatile uint32_t timer_gives;

static nrfx_timer_t sample_timer = NRFX_TIMER_INSTANCE(NRF_TIMER_INST_GET(2));

static SampleFrame window_out[WINDOW_SIZE];
static float raw_emg[3][WINDOW_SIZE];
static float imu_flat[WINDOW_SIZE * 6];
static float feat_emg[3][N_FEATURES_EMG];
static float feat_imu[N_FEATURES_IMU];
static float final_vector[RF_N_FEATURES];

static int adc_init(void)
{
    int err;

    for (int i = 0; i < N_ADC_CH; i++) {
        adc_channels[i].channel_config.gain = NRF_SAADC_GAIN1_4;
        adc_channels[i].channel_config.reference = NRF_SAADC_REFERENCE_VDD4;
    }

    err = nrfx_saadc_init(DT_IRQ(DT_NODELABEL(adc), priority));

    if (err != 0)
    {
        LOG_ERR("nrfx_saadc_init fallo: %d", err);
        return err;
    }

    err = nrfx_saadc_channels_config(adc_channels, N_ADC_CH);
    if (err != 0)
    {
        LOG_ERR("nrfx_saadc_channels_config fallo: %d", err);
        return err;
    }

    err = nrfx_saadc_simple_mode_set(BIT(0) | BIT(1) | BIT(2), NRF_SAADC_RESOLUTION_12BIT, NRF_SAADC_OVERSAMPLE_DISABLED, NULL);

    if (err != 0)
    {
        LOG_ERR("nrfx_saadc_simple_mode_set fallo: %d", err);
        return err;
    }
    return 0;
}

static int adc_sample(void)
{
    int err = nrfx_saadc_buffer_set(adc_raw, N_ADC_CH);

    if (err != 0)
    {
        LOG_ERR("nrfx_saadc_buffer_set fallo: %d", err);
        return err;
    }

    return nrfx_saadc_mode_trigger();
}


static int hfxo_start(void)
{
    const struct device *clk = DEVICE_DT_GET_ONE(nordic_nrf_clock);
    int err;

    if (!device_is_ready(clk)) {
        LOG_ERR("clock control no listo");
        return -ENODEV;
    }

    err = clock_control_on(clk, CLOCK_CONTROL_NRF_SUBSYS_HF);
    if (err < 0) {
        LOG_ERR("clock_control_on fallo: %d", err);
        return err;
    }

    while (clock_control_get_status(clk, CLOCK_CONTROL_NRF_SUBSYS_HF)
           != CLOCK_CONTROL_STATUS_ON) {
        k_msleep(1);
    }

    return 0;
}

/* Toma la ventana vigente del ring, extrae las 72 features y clasifica.
 * Deja el vector final en final_vector para quien quiera inspeccionarlo. */
static int process_window(const SampleFrame *win)
{

    for (int i = 0; i < WINDOW_SIZE; i++) {
        raw_emg[0][i] = win[i].emg1;
        raw_emg[1][i] = win[i].emg2;
        raw_emg[2][i] = win[i].emg3;
        imu_flat[i*6+0] = win[i].ax;
        imu_flat[i*6+1] = win[i].ay;
        imu_flat[i*6+2] = win[i].az;
        imu_flat[i*6+3] = win[i].gx;
        imu_flat[i*6+4] = win[i].gy;
        imu_flat[i*6+5] = win[i].gz;
    }

    for (int ch = 0; ch < 3; ch++)
        compute_features(raw_emg[ch], WINDOW_SIZE, feat_emg[ch]);
    compute_imu_features(imu_flat, WINDOW_SIZE, feat_imu);

    for (int ch = 0; ch < 3; ch++)
        for (int k = 0; k < N_FEATURES_EMG; k++)
            final_vector[ch * N_FEATURES_EMG + k] = feat_emg[ch][k];
    for (int i = 0; i < N_FEATURES_IMU; i++)
        final_vector[18 + i] = feat_imu[i];

    return rf_predict(final_vector);
}

static void run_vector(int v)
{
    dsp_reset_filters();
    acq_reset_buffer();

    for (int i = 0; i < TV_TOTAL; i++) {
        const float *s = TV_RAW[v][i];
        SampleFrame fr;

        fr.emg1 = emg_filter(0, s[0]);
        fr.emg2 = emg_filter(1, s[1]);
        fr.emg3 = emg_filter(2, s[2]);
        fr.ax = s[3];  fr.ay = s[4];  fr.az = s[5];
        fr.gx = s[6];  fr.gy = s[7];  fr.gz = s[8];

        push_emg_imu_data_into_buffer(&fr);
    }

    /* tras TV_TOTAL muestras el ring contiene las ultimas 768,
       que son exactamente la ventana de Python */
    get_emg_imu_buffer(window_out);
    int cls = process_window(window_out);

    float worst = 0.0f;
    int worst_idx = -1;
    for (int i = 0; i < RF_N_FEATURES; i++) {
        float py = TV_FEATURES[v][i];
        float fw = final_vector[i];
        float den = (py < 0 ? -py : py);
        float rel = (den > 1e-6f) ? ((fw - py) / den) : (fw - py);
        if (rel < 0) rel = -rel;
        if (rel > worst) { worst = rel; worst_idx = i; }
        if (rel > 0.01f)
            LOG_INF("  f[%02d] py=%.6f fw=%.6f rel=%.4f",
                    i, (double)py, (double)fw, (double)rel);
    }

    LOG_INF("vector %d: peor dif rel %.5f en f[%d] | clase=%d",
            v, (double)worst, worst_idx, cls);
}

static void emg_imu_task(void *p1, void *p2, void *p3)
{
    ARG_UNUSED(p1); ARG_UNUSED(p2); ARG_UNUSED(p3);

    uint32_t taken = 0;          /* despertares del thread */
    uint32_t since_dispatch = 0; /* muestras desde el ultimo despacho */
    uint32_t filled = 0;         /* muestras acumuladas en el ring */
    struct imu_sample imu_last = {0}; /* se repite entre lecturas */
    uint32_t imu_div = 0;        /* 0..IMU_DECIMATION-1 */
    uint32_t imu_errs = 0;       /* lecturas SPI fallidas */
    uint32_t imu_max_cyc = 0;    /* peor lectura del ultimo segundo */

    uint32_t n = 0;
    int64_t t0;

    /* main dejo los biquads y el ring con el estado del vector 2 */
    dsp_reset_filters();
    acq_reset_buffer();

    LOG_INF("emg_imu_task_started");
    t0 = k_uptime_get();

    while (1) {
        k_sem_take(&emg_sem, K_FOREVER);
        taken++;

        /* ---- camino rapido: tiene que caber en 500 us ---- */
        SampleFrame fr;

        // Sample the three EMG channels from the ADC and store the raw values in adc_raw
        adc_sample();

        if (cap_armed && cap_idx < CAP_N)
        {
            cap_buf[cap_idx][0] = adc_raw[0];
            cap_buf[cap_idx][1] = adc_raw[1];
            cap_buf[cap_idx][2] = adc_raw[2];
            cap_idx++;

            if (cap_idx == CAP_N)
            {
                k_sem_give(&cap_full);
                cap_armed = false;
            }
        }
        fr.emg1 = emg_filter(0, (float)(adc_raw[0]));
        fr.emg2 = emg_filter(1, (float)(adc_raw[1]));
        fr.emg3 = emg_filter(2, (float)(adc_raw[2]));

        if (imu_div == 0) {
            uint32_t c0 = k_cycle_get_32();

            if (imu_read(&imu_last) != 0) {
                imu_errs++;
            }
            c0 = k_cycle_get_32() - c0;
            imu_max_cyc = MAX(imu_max_cyc, c0);
        }
        if (++imu_div >= IMU_DECIMATION) {
            imu_div = 0;
        }

        fr.ax = imu_last.ax;  fr.ay = imu_last.ay;  fr.az = imu_last.az;
        fr.gx = imu_last.gx;  fr.gy = imu_last.gy;  fr.gz = imu_last.gz;

        push_emg_imu_data_into_buffer(&fr);
        /* -------------------------------------------------- */

        if (filled < WINDOW_SIZE) {
            filled++;
        }

        if (++n == 2000) {
            int64_t now = k_uptime_get();
            perdidas = timer_gives - taken;

             LOG_INF("2000 muestras en %lld ms | perdidas=%u descartadas=%u",
                    now - t0,
                    (unsigned)(perdidas),
                    (unsigned)discarded_windows);
            LOG_INF("imu a=%.3f %.3f %.3f g  w=%.2f %.2f %.2f dps  errs=%u max=%u us",
                    (double)imu_last.ax, (double)imu_last.ay, (double)imu_last.az,
                    (double)imu_last.gx, (double)imu_last.gy, (double)imu_last.gz,
                    (unsigned)imu_errs,
                    (unsigned)k_cyc_to_us_ceil32(imu_max_cyc));
            imu_max_cyc = 0;
            n = 0;
            t0 = now;
        }

        if (++since_dispatch < STEP || filled < WINDOW_SIZE) {
            continue;
        }
        since_dispatch = 0;

        if (k_sem_take(&win_free, K_NO_WAIT) == 0)
        {
            get_emg_imu_buffer(window_out);
            k_sem_give(&win_ready);
        }
        else
        {
            discarded_windows++;
        }
    }
}

K_THREAD_DEFINE(emg_tid, 4096, emg_imu_task, NULL, NULL, NULL, 5, 0, 0);


static void telemetry_task(void *p1, void *p2, void *p3)
{
    ARG_UNUSED(p1); ARG_UNUSED(p2); ARG_UNUSED(p3);

    struct emg_diag d = {0};

    while (1)
    {
        k_sleep(K_SECONDS(1));

        d.seq++;
        d.perdidas = perdidas;
        d.descartadas = discarded_windows;
        d.proc_us = last_proc_us;
        d.cls = last_cls;
        d.flags = 0;

        int err = ble_notify_diag(&d);
        if (err != 0) {
            LOG_ERR("ble_notify_diag fallo: %d", err);
        }

    }
}
K_THREAD_DEFINE(tele_tid, 4096, telemetry_task, NULL, NULL, NULL, 8, 0, 0);

static void sample_timer_handler(nrf_timer_event_t event_type, void *p_context)
{
    ARG_UNUSED(event_type);
    ARG_UNUSED(p_context);

    timer_gives++;
    k_sem_give(&emg_sem);
}



static void classifier_task(void *p1, void *p2, void *p3)
{
    ARG_UNUSED(p1); ARG_UNUSED(p2); ARG_UNUSED(p3);
    k_thread_runtime_stats_t s0,s1;

    while (1) {
        k_sem_take(&win_ready, K_FOREVER);

        k_thread_runtime_stats_get(k_current_get(), &s0);
        uint32_t g0 = timer_gives;
        uint32_t c0 = k_cycle_get_32();

        int cls = process_window(window_out);

        uint32_t dt = k_cycle_get_32() - c0;
        uint32_t preempts = timer_gives - g0;
        k_thread_runtime_stats_get(k_current_get(), &s1);

        uint32_t cpu = (uint32_t)(s1.execution_cycles - s0.execution_cycles);

        last_cls = (uint8_t)cls;
        last_proc_us = (uint16_t)cpu;

        k_sem_give(&win_free);

               uint32_t robado = (dt > cpu) ? (dt - cpu) : 0;

        LOG_INF("cls=%d  pared=%u  cpu=%u  robado=%u us  preempts=%u  -> %u us/preempt",
                cls,
                (unsigned)k_cyc_to_us_floor32(dt),
                (unsigned)k_cyc_to_us_floor32(cpu),
                (unsigned)k_cyc_to_us_floor32(robado),
                (unsigned)preempts,
                preempts ? (unsigned)(k_cyc_to_us_floor32(robado) / preempts) : 0u);
    }
}
K_THREAD_DEFINE(cls_tid, 4096, classifier_task, NULL, NULL, NULL, 7, 0, 0);

static int sample_timer_init(void)
{
    nrfx_timer_config_t cfg = NRFX_TIMER_DEFAULT_CONFIG(1000000UL);
    int err;

    cfg.bit_width = NRF_TIMER_BIT_WIDTH_32;

    err = nrfx_timer_init(&sample_timer, &cfg, sample_timer_handler);
    if (err != 0) {
        LOG_ERR("nrfx_timer_init fallo: %d", err);
        return err;
    }

    IRQ_CONNECT(DT_IRQN(DT_NODELABEL(timer2)),
                DT_IRQ(DT_NODELABEL(timer2), priority),
                nrfx_timer_irq_handler, &sample_timer, 0);

    /* nrfx lo habilita en el init; redundante pero inofensivo */
    irq_enable(DT_IRQN(DT_NODELABEL(timer2)));

    nrfx_timer_extended_compare(&sample_timer,
                                NRF_TIMER_CC_CHANNEL0,
                                500,
                                NRF_TIMER_SHORT_COMPARE0_CLEAR_MASK,
                                true);

    nrfx_timer_enable(&sample_timer);
    return 0;
}

static void cap_task(void * p1, void * p2, void * p3)
{
    ARG_UNUSED(p1); ARG_UNUSED(p2); ARG_UNUSED(p3);
    while (1)
    {
        k_sem_take(&cap_full, K_FOREVER);
        LOG_INF("captura completa, %d muestras", CAP_N);
        for (int i = 0; i < CAP_N; i++)
        {
            LOG_INF("%d,%d,%d", cap_buf[i][0], cap_buf[i][1], cap_buf[i][2]);
            k_sleep(K_MSEC(2));
        }
        LOG_INF("captura impresa, esperando nueva captura");
        cap_idx = 0;
        cap_armed = true;
    }
}
K_THREAD_DEFINE(cap_tid, 4096, cap_task, NULL, NULL, NULL, 9, 0, 0);

int main(void)
{
    size_t unused;

    if (hfxo_start() != 0) {
        LOG_ERR("sin HFXO, el timing no es confiable");
    }

    if (adc_init() != 0) {
        LOG_ERR("adc_init fallo, abortando");
        return -1;
    }

    LOG_INF("=== validacion contra Python ===");
    for (int v = 0; v < N_TEST_VECTORS; v++)
        run_vector(v);

    k_thread_stack_space_get(k_current_get(), &unused);
    LOG_INF("main: stack libre = %u bytes", (unsigned)unused);

    ble_start();
    // if (!spi_is_ready_dt(&imu_spi)) {
	// 	LOG_ERR("bus SPI no listo");
	// } else {
	// 	uint8_t who = 0;
	// 	int err = imu_read_reg(0x0F, &who);

	// 	if (err) {
	// 		LOG_ERR("lectura fallo: %d", err);
	// 	} else {
	// 		LOG_INF("WHO_AM_I = 0x%02X", who);
	// 	}
	// }

    	if (!spi_is_ready_dt(&imu_spi)) {
		LOG_ERR("bus SPI no listo");
	} else {
		uint8_t who = 0, back = 0;

		imu_read_reg(0x0F, &who);
		LOG_INF("WHO_AM_I = 0x%02X", who);

		/* BDU + auto-incremento */
		imu_write_reg(0x22, 0x44);
		imu_read_reg(0x22, &back);
		LOG_INF("CTRL_REG8 = 0x%02X (esperado 0x44)", back);

		/* Igual que Arduino_LSM9DS1: 119 Hz, giro +-2000 dps, acel +-4 g */
		imu_write_reg(0x10, 0x78);   /* CTRL_REG1_G  */
		imu_read_reg(0x10, &back);
		LOG_INF("CTRL_REG1_G = 0x%02X (esperado 0x78)", back);
		imu_write_reg(0x20, 0x70);   /* CTRL_REG6_XL */
		imu_read_reg(0x20, &back);
		LOG_INF("CTRL_REG6_XL = 0x%02X (esperado 0x70)", back);

		k_msleep(50);                /* que salgan unas muestras */

		for (int i = 0; i < 10; i++) {
			struct imu_sample m = {0};
			int err = imu_read(&m);

			LOG_INF("a = %.3f %.3f %.3f g   w = %.2f %.2f %.2f dps  err=%d",
				(double)m.ax, (double)m.ay, (double)m.az,
				(double)m.gx, (double)m.gy, (double)m.gz, err);

			k_msleep(300);
		}
	}



    if (sample_timer_init() != 0) {
        LOG_ERR("timer init fallo, abortando");
        return -1;
    }

    k_sleep(K_FOREVER);
    return 0;
}