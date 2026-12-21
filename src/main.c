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
#include "imu.h"

LOG_MODULE_REGISTER(main, LOG_LEVEL_INF);

K_SEM_DEFINE(emg_sem, 0, 1);
K_SEM_DEFINE(win_ready, 0, 1);
K_SEM_DEFINE(win_free, 1, 1);

#define CAP_N 512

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
    struct imu_sample imu_last;  /* copia de la ultima muestra del thread del IMU */
    uint32_t t1_max_cyc = 0;     /* peor camino rapido del ultimo segundo */
    uint32_t lat_max_us = 0;     /* peor retraso del muestreo respecto al tick */
    uint32_t imu_reads_prev = 0;

    uint32_t n = 0;
    int64_t t0;

    /* Los biquads y el ring los deja limpios main, justo antes de
     * arrancar el timer: aqui todavia no ha corrido la validacion. */
    LOG_INF("emg_imu_task_started");
    t0 = k_uptime_get();

    while (1) {
        k_sem_take(&emg_sem, K_FOREVER);
        taken++;

        /* ---- camino rapido: tiene que caber en 500 us ---- */
        uint32_t c_fast = k_cycle_get_32();
        SampleFrame fr;

        /* TIMER2 se reinicia a 0 en cada tick (SHORT COMPARE0_CLEAR) y cuenta
         * a 1 MHz: su valor ahora = us de retraso del muestreo respecto al tick */
        uint32_t lat_us = nrfx_timer_capture(&sample_timer, NRF_TIMER_CC_CHANNEL1);

        // Sample the three EMG channels from the ADC and store the raw values in adc_raw
        adc_sample();
        lat_max_us = MAX(lat_max_us, lat_us);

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

        /* El IMU se lee en su propio thread; aqui solo se copia la ultima
         * muestra (< 1 us). Entre lecturas se repite el mismo valor, como en
         * la captura de entrenamiento. */
        imu_get_latest(&imu_last);

        fr.ax = imu_last.ax;  fr.ay = imu_last.ay;  fr.az = imu_last.az;
        fr.gx = imu_last.gx;  fr.gy = imu_last.gy;  fr.gz = imu_last.gz;

        push_emg_imu_data_into_buffer(&fr);
        t1_max_cyc = MAX(t1_max_cyc, k_cycle_get_32() - c_fast);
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
            struct imu_stats st;

            imu_get_stats(&st);
            LOG_INF("imu a=%.3f %.3f %.3f g  w=%.2f %.2f %.2f dps  lecturas/s=%u errs=%u "
                    "lectura max=%u us | T1 max=%u us | muestreo tarde max=%u us",
                    (double)imu_last.ax, (double)imu_last.ay, (double)imu_last.az,
                    (double)imu_last.gx, (double)imu_last.gy, (double)imu_last.gz,
                    (unsigned)(st.reads - imu_reads_prev), (unsigned)st.errors,
                    (unsigned)st.max_read_us,
                    (unsigned)k_cyc_to_us_ceil32(t1_max_cyc), (unsigned)lat_max_us);
            imu_reads_prev = st.reads;
            t1_max_cyc = 0;
            lat_max_us = 0;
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

/* Cooperativo y por encima de todo BLE: K_PRIO_COOP(5) = -(16-5) = -11.
 * Los threads de BLE (MPSL Work -10, BT RX WQ -8, sysworkq y
 * bt_tx_processor -1) son cooperativos: con T1 preemptible (5) lo
 * desalojaban hasta ~500 us a mitad del camino rapido. Un thread
 * cooperativo no lo desaloja NINGUN otro thread; solo cede al bloquearse
 * en k_sem_take(&emg_sem) al terminar cada muestra. */
K_THREAD_DEFINE(emg_tid, 4096, emg_imu_task, NULL, NULL, NULL, K_PRIO_COOP(5), 0, 0);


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
        /* -ENOTCONN: nadie suscrito todavia, es el caso normal */
        if (err != 0 && err != -ENOTCONN) {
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
        /* execution_cycles cuenta ciclos del reloj del kernel, no us */
        last_proc_us = (uint16_t)MIN(k_cyc_to_us_floor32(cpu), UINT16_MAX);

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

    if (imu_init() == 0) {
        imu_start();
    } else {
        LOG_ERR("IMU no inicializado; T1 usara ceros en los canales del IMU");
    }

    /* La validacion dejo los biquads y el ring con el estado del ultimo
     * vector. Se limpian aqui: T1 no corre hasta que arranque el timer. */
    dsp_reset_filters();
    acq_reset_buffer();

    if (sample_timer_init() != 0) {
        LOG_ERR("timer init fallo, abortando");
        return -1;
    }

    k_sleep(K_FOREVER);
    return 0;
}