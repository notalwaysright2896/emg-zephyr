#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/drivers/spi.h>
#include <string.h>

#include "imu.h"

LOG_MODULE_REGISTER(imu, LOG_LEVEL_INF);

/* ---- Registros del die acel+giro (datasheet LSM9DS1) ---- */
#define REG_CTRL_REG1_G   0x10
#define REG_OUT_X_L_G     0x18   /* 6 bytes: gx, gy, gz */
#define REG_CTRL_REG6_XL  0x20
#define REG_CTRL_REG8     0x22
/* 0x28..0x2D (ax, ay, az) no se direcciona: llega en la misma rafaga, ver read_out_block */
#define REG_WHO_AM_I      0x0F

#define WHO_AM_I_VALUE    0x68

/* Valores que escribe Arduino_LSM9DS1 en begin(); son los del entrenamiento */
#define CTRL_REG1_G_VAL   0x78   /* 119 Hz, +-2000 dps */
#define CTRL_REG6_XL_VAL  0x70   /* 119 Hz, +-4 g      */
#define CTRL_REG8_VAL     0x44   /* BDU + auto-incremento de direccion */

/* En SPI el bit 7 de la direccion indica lectura (1) o escritura (0) */
#define SPI_READ_BIT      0x80

/* Mismos factores que Arduino_LSM9DS1, que genero los datos de entrenamiento.
 * OJO: para el giro ST documenta 70 mdps/LSB; la libreria usa 2000/32768. */
#define ACC_G_PER_LSB     (4.0f / 32768.0f)
#define GYR_DPS_PER_LSB   (2000.0f / 32768.0f)

#define IMU_SPI_OP  (SPI_WORD_SET(8) | SPI_TRANSFER_MSB | SPI_OP_MODE_MASTER)

static const struct spi_dt_spec imu_spi =
    SPI_DT_SPEC_GET(DT_NODELABEL(imu), IMU_SPI_OP, 0);

/* ---- Acceso a registros ---- */

static int read_reg(uint8_t reg, uint8_t *val)
{
    uint8_t tx[2] = { reg | SPI_READ_BIT, 0x00 };
    uint8_t rx[2] = { 0 };

    struct spi_buf     tx_buf = { .buf = tx, .len = sizeof(tx) };
    struct spi_buf     rx_buf = { .buf = rx, .len = sizeof(rx) };
    struct spi_buf_set tx_set = { .buffers = &tx_buf, .count = 1 };
    struct spi_buf_set rx_set = { .buffers = &rx_buf, .count = 1 };

    int err = spi_transceive_dt(&imu_spi, &tx_set, &rx_set);
    if (err) {
        return err;
    }

    *val = rx[1];   /* rx[0] llega mientras se envia la direccion: se descarta */
    return 0;
}

static int write_reg(uint8_t reg, uint8_t val)
{
    uint8_t tx[2] = { reg & ~SPI_READ_BIT, val };

    struct spi_buf     tx_buf = { .buf = tx, .len = sizeof(tx) };
    struct spi_buf_set tx_set = { .buffers = &tx_buf, .count = 1 };

    return spi_write_dt(&imu_spi, &tx_set);
}

/* Escribe y lee de vuelta: confirma que el valor quedo en el registro */
static int write_verify(uint8_t reg, uint8_t val, const char *name)
{
    uint8_t back = 0;
    int err = write_reg(reg, val);

    if (err == 0) {
        err = read_reg(reg, &back);
    }
    if (err) {
        LOG_ERR("%s: SPI fallo (%d)", name, err);
        return err;
    }
    if (back != val) {
        LOG_ERR("%s = 0x%02X, esperado 0x%02X", name, back, val);
        return -EIO;
    }
    LOG_INF("%s = 0x%02X", name, back);
    return 0;
}

/* Bloque de salida: 12 bytes = giro (6) + acelerometro (6) en UNA transaccion.
 * Datasheet LSM9DS1 sec. 3.3: con giro y acel activos al MISMO ODR y
 * IF_ADD_INC=1, el puntero interno recorre 0x18..0x1D -> 0x28..0x2D -> 0x18.
 * Depende de imu_init (CTRL_REG8, CTRL_REG1_G y CTRL_REG6_XL ambos a 119 Hz):
 * si se apaga el giro o los ODR difieren, esta lectura deja de ser valida. */
#define OUT_BLOCK_LEN 12

static int read_out_block(uint8_t out[OUT_BLOCK_LEN])
{
    uint8_t tx[1 + OUT_BLOCK_LEN] = { REG_OUT_X_L_G | SPI_READ_BIT };  /* resto 0: relleno */
    uint8_t rx[1 + OUT_BLOCK_LEN];

    /* Un solo spi_buf por sentido: un solo chunk DMA (cada buffer extra cuesta ~18 us) */
    struct spi_buf     tx_buf = { .buf = tx, .len = sizeof(tx) };
    struct spi_buf     rx_buf = { .buf = rx, .len = sizeof(rx) };
    struct spi_buf_set tx_set = { .buffers = &tx_buf, .count = 1 };
    struct spi_buf_set rx_set = { .buffers = &rx_buf, .count = 1 };

    int err = spi_transceive_dt(&imu_spi, &tx_set, &rx_set);
    if (err) {
        return err;
    }

    memcpy(out, &rx[1], OUT_BLOCK_LEN);   /* rx[0] llega durante el comando: se descarta */
    return 0;
}

/* Dos bytes little-endian -> int16 con signo */
static int16_t le16(const uint8_t *p)
{
    return (int16_t)(p[0] | (p[1] << 8));
}

/* ---- API publica ---- */

int imu_init(void)
{
    uint8_t who = 0;
    int err;

    if (!spi_is_ready_dt(&imu_spi)) {
        LOG_ERR("bus SPI no listo");
        return -ENODEV;
    }

    err = read_reg(REG_WHO_AM_I, &who);
    if (err || who != WHO_AM_I_VALUE) {
        LOG_ERR("WHO_AM_I = 0x%02X (err %d), esperado 0x%02X",
                who, err, WHO_AM_I_VALUE);
        return -ENODEV;
    }
    LOG_INF("WHO_AM_I = 0x%02X", who);

    /* CTRL_REG8 primero: BDU evita leer bytes altos y bajos de muestras distintas */
    err = write_verify(REG_CTRL_REG8, CTRL_REG8_VAL, "CTRL_REG8");
    if (err) {
        return err;
    }
    err = write_verify(REG_CTRL_REG1_G, CTRL_REG1_G_VAL, "CTRL_REG1_G");
    if (err) {
        return err;
    }
    return write_verify(REG_CTRL_REG6_XL, CTRL_REG6_XL_VAL, "CTRL_REG6_XL");
}

int imu_read(struct imu_sample *out)
{
    uint8_t blk[OUT_BLOCK_LEN];
    int err = read_out_block(blk);

    if (err) {
        return err;
    }
    const uint8_t *g = &blk[0];   /* 0x18..0x1D */
    const uint8_t *a = &blk[6];   /* 0x28..0x2D */

    out->ax = le16(&a[0]) * ACC_G_PER_LSB;
    out->ay = le16(&a[2]) * ACC_G_PER_LSB;
    out->az = le16(&a[4]) * ACC_G_PER_LSB;
    out->gx = le16(&g[0]) * GYR_DPS_PER_LSB;
    out->gy = le16(&g[2]) * GYR_DPS_PER_LSB;
    out->gz = le16(&g[4]) * GYR_DPS_PER_LSB;
    return 0;
}

/* ---- Muestreo en segundo plano ----
 *
 * El timer solo despierta al thread: spi_transceive_dt() se bloquea
 * esperando el fin de la transferencia y eso no se puede hacer en una ISR.
 *
 * Prioridad 6: por debajo de T1 (5), para que una lectura lenta del SPI
 * nunca retrase al ADC, y por encima de T2 (7), para que la muestra no
 * envejezca mientras T2 clasifica durante ~12 ms.
 *
 * T1 puede interrumpir a este thread a mitad de copiar los 6 floats; el
 * spinlock evita que lea un ax nuevo junto con un ay viejo. La seccion
 * protegida es una copia de 24 bytes: bloquea interrupciones < 1 us. */

static struct imu_sample latest;
static struct k_spinlock lock;

static uint32_t reads;
static uint32_t errors;
static uint32_t max_read_cyc;

K_SEM_DEFINE(imu_tick, 0, 1);

static void imu_timer_cb(struct k_timer *t)
{
    ARG_UNUSED(t);
    k_sem_give(&imu_tick);
}
K_TIMER_DEFINE(imu_timer, imu_timer_cb, NULL);

static void imu_thread(void *p1, void *p2, void *p3)
{
    ARG_UNUSED(p1); ARG_UNUSED(p2); ARG_UNUSED(p3);
    struct imu_sample s;

    while (1) {
        k_sem_take(&imu_tick, K_FOREVER);

        uint32_t c0 = k_cycle_get_32();
        int err = imu_read(&s);
        uint32_t dc = k_cycle_get_32() - c0;

        k_spinlock_key_t key = k_spin_lock(&lock);
        if (err == 0) {
            latest = s;
            reads++;
        } else {
            errors++;           /* latest se queda con el ultimo valor bueno */
        }
        max_read_cyc = MAX(max_read_cyc, dc);
        k_spin_unlock(&lock, key);
    }
}
K_THREAD_DEFINE(imu_tid, 2048, imu_thread, NULL, NULL, NULL, 6, 0, 0);

void imu_start(void)
{
    k_timer_start(&imu_timer, K_USEC(IMU_PERIOD_US), K_USEC(IMU_PERIOD_US));
}

void imu_get_latest(struct imu_sample *out)
{
    k_spinlock_key_t key = k_spin_lock(&lock);
    *out = latest;
    k_spin_unlock(&lock, key);
}

void imu_get_stats(struct imu_stats *out)
{
    k_spinlock_key_t key = k_spin_lock(&lock);
    out->reads = reads;
    out->errors = errors;
    out->max_read_us = k_cyc_to_us_ceil32(max_read_cyc);
    max_read_cyc = 0;
    k_spin_unlock(&lock, key);
}
