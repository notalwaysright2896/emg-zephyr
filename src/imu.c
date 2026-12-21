#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/drivers/spi.h>

#include "imu.h"

LOG_MODULE_REGISTER(imu, LOG_LEVEL_INF);

/* ---- Registros del die acel+giro (datasheet LSM9DS1) ---- */
#define REG_CTRL_REG1_G   0x10
#define REG_OUT_X_L_G     0x18   /* 6 bytes: gx, gy, gz */
#define REG_CTRL_REG6_XL  0x20
#define REG_CTRL_REG8     0x22
#define REG_OUT_X_L_XL    0x28   /* 6 bytes: ax, ay, az */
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

/* Lectura en rafaga: un byte de direccion y len bytes de datos.
 * Con IF_ADD_INC (CTRL_REG8) el sensor avanza la direccion solo. */
static int read_burst(uint8_t reg, uint8_t *buf, size_t len)
{
    uint8_t cmd = reg | SPI_READ_BIT;

    struct spi_buf tx_bufs[] = {
        { .buf = &cmd, .len = 1 },
        { .buf = NULL, .len = len },    /* NULL: el driver manda relleno */
    };
    struct spi_buf rx_bufs[] = {
        { .buf = NULL, .len = 1 },      /* byte de la direccion: se ignora */
        { .buf = buf,  .len = len },
    };
    struct spi_buf_set tx_set = { .buffers = tx_bufs, .count = 2 };
    struct spi_buf_set rx_set = { .buffers = rx_bufs, .count = 2 };

    return spi_transceive_dt(&imu_spi, &tx_set, &rx_set);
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
    uint8_t g[6], a[6];
    int err;

    /* Giro y acel no son contiguos (0x18..0x1D y 0x28..0x2D): dos rafagas */
    err = read_burst(REG_OUT_X_L_G, g, sizeof(g));
    if (err) {
        return err;
    }
    err = read_burst(REG_OUT_X_L_XL, a, sizeof(a));
    if (err) {
        return err;
    }

    out->ax = le16(&a[0]) * ACC_G_PER_LSB;
    out->ay = le16(&a[2]) * ACC_G_PER_LSB;
    out->az = le16(&a[4]) * ACC_G_PER_LSB;
    out->gx = le16(&g[0]) * GYR_DPS_PER_LSB;
    out->gy = le16(&g[2]) * GYR_DPS_PER_LSB;
    out->gz = le16(&g[4]) * GYR_DPS_PER_LSB;
    return 0;
}
