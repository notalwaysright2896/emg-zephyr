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
#include <helpers/nrfx_gppi.h>
#include "ble.h"
#include "imu.h"

LOG_MODULE_REGISTER(main, LOG_LEVEL_INF);

/* Ring de slots del SAADC: el hardware llena uno por tick. El SAADC tiene
 * siempre 2 slots en su poder (el que escribe y el siguiente), asi que T1
 * puede ir hasta ADC_SAFE_BACKLOG muestras (7 ms) atrasado sin perder datos. */
#define ADC_SLOTS 16
#define ADC_SAFE_BACKLOG (ADC_SLOTS - 2)

/* Binario: "hay muestras pendientes". El conteo real son adc_done/adc_consumed;
 * un semaforo contador se saturaria y dejaria a T1 atrasado para siempre. */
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

/* EasyDMA escribe aqui: [slot][canal]. Debe vivir en RAM (static global) */
static nrf_saadc_value_t adc_slots[ADC_SLOTS][N_ADC_CH];

/* Contadores del ring (solo crecen; las restas sin signo manejan el desborde).
 * volatile: los escribe la ISR del SAADC y los lee T1. */
static volatile uint32_t adc_set;       /* slots entregados al SAADC */
static volatile uint32_t adc_done;      /* slots llenos (EVT_DONE) */
static volatile uint32_t adc_consumed;  /* slots ya procesados por T1 */
static volatile uint32_t adc_missed;    /* ticks sin muestra (hueco > 1.5 periodos) */
static volatile uint32_t adc_skipped;   /* muestras pisadas que T1 tuvo que saltar */
static volatile uint32_t adc_disorder;  /* DONE de un buffer que no era el esperado */
static uint32_t adc_last_cyc;           /* instante del DONE anterior */

static uint32_t discarded_windows;


static nrfx_timer_t sample_timer = NRFX_TIMER_INSTANCE(NRF_TIMER_INST_GET(2));

static SampleFrame window_out[WINDOW_SIZE];
static float raw_emg[3][WINDOW_SIZE];
static float imu_flat[WINDOW_SIZE * 6];
static float feat_emg[3][N_FEATURES_EMG];
static float feat_imu[N_FEATURES_IMU];
static float final_vector[RF_N_FEATURES];

/* ISR del SAADC (via nrfx). Corre una vez por muestra:
 *   END -> el driver dispara START (start_on_end) -> EVT_DONE del slot lleno
 *   STARTED -> el driver pide el siguiente buffer -> EVT_BUF_REQ */
static void adc_handler(nrfx_saadc_evt_t const *e)
{
    switch (e->type) {
    case NRFX_SAADC_EVT_BUF_REQ:
        /* Si T1 va muy atrasado este slot pisa datos no leidos; T1 lo
         * detecta y los salta (adc_skipped). */
        (void)nrfx_saadc_buffer_set(adc_slots[adc_set % ADC_SLOTS], N_ADC_CH);
        adc_set++;
        break;

    case NRFX_SAADC_EVT_DONE: {
        uint32_t now = k_cycle_get_32();

        /* Los buffers se llenan en el orden en que se entregaron */
        if (e->data.done.p_buffer != adc_slots[adc_done % ADC_SLOTS]) {
            adc_disorder++;
        }
        /* Si el SAMPLE llega antes de que el driver re-arme START, esa
         * muestra no existe: aparece como un hueco entre DONEs. */
        if (adc_done > 0) {
            uint32_t us = k_cyc_to_us_floor32(now - adc_last_cyc);
            if (us > 750) {
                adc_missed += (us + 250) / 500 - 1;
            }
        }
        adc_last_cyc = now;
        adc_done++;
        k_sem_give(&emg_sem);
        break;
    }

    default:
        break;
    }
}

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

    /* Modo avanzado, no bloqueante: SAMPLE lo dispara TIMER2 por PPI
     * (internal_timer_cc = 0) y el driver re-arma START en cada END. */
    nrfx_saadc_adv_config_t adv = NRFX_SAADC_DEFAULT_ADV_CONFIG;
    adv.start_on_end = true;

    err = nrfx_saadc_advanced_mode_set(BIT(0) | BIT(1) | BIT(2), NRF_SAADC_RESOLUTION_12BIT,
                                       &adv, adc_handler);
    if (err != 0)
    {
        LOG_ERR("nrfx_saadc_advanced_mode_set fallo: %d", err);
        return err;
    }

    /* Antes el modo bloqueante no usaba la IRQ; ahora si */
    IRQ_CONNECT(DT_IRQN(DT_NODELABEL(adc)), DT_IRQ(DT_NODELABEL(adc), priority),
                nrfx_isr, nrfx_saadc_irq_handler, 0);
    return 0;
}

/* Entrega los dos primeros slots (doble buffer) y ejecuta START.
 * No muestrea nada: espera el primer SAMPLE de TIMER2. */
static int adc_start(void)
{
    int err = nrfx_saadc_buffer_set(adc_slots[0], N_ADC_CH);

    if (err == 0) {
        err = nrfx_saadc_buffer_set(adc_slots[1], N_ADC_CH);
    }
    if (err != 0) {
        LOG_ERR("nrfx_saadc_buffer_set fallo: %d", err);
        return err;
    }
    adc_set = 2;

    err = nrfx_saadc_mode_trigger();
    if (err != 0) {
        LOG_ERR("nrfx_saadc_mode_trigger fallo: %d", err);
    }
    return err;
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

    uint32_t since_dispatch = 0; /* muestras desde el ultimo despacho */
    uint32_t filled = 0;         /* muestras acumuladas en el ring */
    struct imu_sample imu_last;  /* copia de la ultima muestra del thread del IMU */
    uint32_t t1_max_cyc = 0;     /* peor camino rapido del ultimo segundo */
    uint32_t backlog_max = 0;    /* peor atraso de T1, en muestras */
    uint32_t imu_reads_prev = 0;

    uint32_t n = 0;
    int64_t t0;

    /* Los biquads y el ring los deja limpios main, justo antes de
     * arrancar el timer: aqui todavia no ha corrido la validacion. */
    LOG_INF("emg_imu_task_started");
    t0 = k_uptime_get();

    while (1) {
        /* Duerme solo si no hay nada pendiente. Si la ISR da el semaforo
         * entre la comparacion y el take, el take regresa enseguida. */
        if (adc_consumed == adc_done) {
            k_sem_take(&emg_sem, K_FOREVER);
            continue;
        }

        /* ---- camino rapido: tiene que caber en 500 us ---- */
        uint32_t c_fast = k_cycle_get_32();
        SampleFrame fr;

        /* Cuantas muestras convertidas esperan (incluida esta) */
        uint32_t backlog = adc_done - adc_consumed;

        backlog_max = MAX(backlog_max, backlog);
        if (backlog > ADC_SAFE_BACKLOG) {
            /* Las mas viejas ya fueron (o estan por ser) pisadas: se saltan */
            uint32_t skip = backlog - ADC_SAFE_BACKLOG;

            adc_consumed += skip;
            adc_skipped += skip;
        }
        /* La muestra ya la tomo el hardware en el instante exacto del tick;
         * aqui solo se lee el slot mas antiguo sin procesar. */
        const nrf_saadc_value_t *adc_raw = adc_slots[adc_consumed % ADC_SLOTS];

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
        adc_consumed++;   /* el slot queda libre para el SAADC */
        t1_max_cyc = MAX(t1_max_cyc, k_cycle_get_32() - c_fast);
        /* -------------------------------------------------- */

        if (filled < WINDOW_SIZE) {
            filled++;
        }

        if (++n == 2000) {
            int64_t now = k_uptime_get();
            perdidas = adc_missed + adc_skipped;

            LOG_INF("2000 muestras en %lld ms | perdidas=%u (adc %u, t1 %u) desorden=%u "
                    "descartadas=%u",
                    now - t0,
                    (unsigned)(perdidas), (unsigned)adc_missed, (unsigned)adc_skipped,
                    (unsigned)adc_disorder,
                    (unsigned)discarded_windows);
            struct imu_stats st;

            imu_get_stats(&st);
            LOG_INF("imu a=%.3f %.3f %.3f g  w=%.2f %.2f %.2f dps  lecturas/s=%u errs=%u "
                    "lectura max=%u us | T1 max=%u us | atraso T1 max=%u muestras",
                    (double)imu_last.ax, (double)imu_last.ay, (double)imu_last.az,
                    (double)imu_last.gx, (double)imu_last.gy, (double)imu_last.gz,
                    (unsigned)(st.reads - imu_reads_prev), (unsigned)st.errors,
                    (unsigned)st.max_read_us,
                    (unsigned)k_cyc_to_us_ceil32(t1_max_cyc), (unsigned)backlog_max);
            imu_reads_prev = st.reads;
            t1_max_cyc = 0;
            backlog_max = 0;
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

/* Preemptible (5). Con el SAADC disparado por PPI el instante de muestreo
 * lo fija el hardware; si BLE (threads cooperativos) retrasa a T1, las
 * muestras esperan en el ring (hasta ADC_SLOTS = 8 ms). Ya no hace falta
 * que T1 sea cooperativo (ver BITACORA: opcion A -> Etapa B). */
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
        /* -ENOTCONN: nadie suscrito todavia, es el caso normal */
        if (err != 0 && err != -ENOTCONN) {
            LOG_ERR("ble_notify_diag fallo: %d", err);
        }

    }
}
K_THREAD_DEFINE(tele_tid, 4096, telemetry_task, NULL, NULL, NULL, 8, 0, 0);




static void classifier_task(void *p1, void *p2, void *p3)
{
    ARG_UNUSED(p1); ARG_UNUSED(p2); ARG_UNUSED(p3);
    k_thread_runtime_stats_t s0,s1;

    while (1) {
        k_sem_take(&win_ready, K_FOREVER);

        k_thread_runtime_stats_get(k_current_get(), &s0);
        uint32_t g0 = adc_done;
        uint32_t c0 = k_cycle_get_32();

        int cls = process_window(window_out);

        uint32_t dt = k_cycle_get_32() - c0;
        uint32_t preempts = adc_done - g0;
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

    /* Sin handler ni interrupcion: TIMER2 ya no despierta a la CPU */
    err = nrfx_timer_init(&sample_timer, &cfg, NULL);
    if (err != 0) {
        LOG_ERR("nrfx_timer_init fallo: %d", err);
        return err;
    }

    nrfx_timer_extended_compare(&sample_timer,
                                NRF_TIMER_CC_CHANNEL0,
                                500,
                                NRF_TIMER_SHORT_COMPARE0_CLEAR_MASK,
                                false);

    /* PPI: evento COMPARE0 de TIMER2 -> tarea SAMPLE del SAADC, en hardware */
    nrfx_gppi_handle_t ppi;
    uint32_t eep = nrfx_timer_compare_event_address_get(&sample_timer, NRF_TIMER_CC_CHANNEL0);
    uint32_t tep = nrf_saadc_task_address_get(NRF_SAADC, NRF_SAADC_TASK_SAMPLE);

    err = nrfx_gppi_conn_alloc(eep, tep, &ppi);
    if (err < 0) {
        LOG_ERR("nrfx_gppi_conn_alloc fallo: %d", err);
        return err;
    }
    nrfx_gppi_conn_enable(ppi);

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

    if (adc_start() != 0) {
        LOG_ERR("adc_start fallo, abortando");
        return -1;
    }

    if (sample_timer_init() != 0) {
        LOG_ERR("timer init fallo, abortando");
        return -1;
    }

    k_sleep(K_FOREVER);
    return 0;
}