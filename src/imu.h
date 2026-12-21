#ifndef IMU_H
#define IMU_H

#include <stdint.h>

/*
 * LSM9DS1 (die de acelerometro + giroscopio) por SPI.
 *
 * Quien usa este modulo habla en unidades fisicas; el bus, los registros
 * y los factores de conversion viven en imu.c.
 */

struct imu_sample {
    float ax, ay, az;   /* g   */
    float gx, gy, gz;   /* dps */
};

/* Verifica el bus y el WHO_AM_I, y configura el sensor igual que la
 * libreria Arduino_LSM9DS1: 119 Hz, acel +-4 g, giro +-2000 dps.
 * 0 si todo coincide; -ENODEV si el bus no esta listo o el chip no responde;
 * -EIO si un registro no quedo con el valor escrito. */
int imu_init(void);

/* Lee una muestra de acel + giro. Si falla el SPI devuelve el error
 * y no toca *out, asi que el llamador conserva el ultimo valor bueno. */
int imu_read(struct imu_sample *out);

/* Muestreo en segundo plano: un thread propio lee el sensor cada
 * IMU_PERIOD_US y guarda la ultima muestra buena. Quien la necesita la
 * copia con imu_get_latest(), que nunca toca el bus. */
#define IMU_PERIOD_US 9500   /* ~105 Hz, como la captura de entrenamiento (104 Hz) */

void imu_start(void);
void imu_get_latest(struct imu_sample *out);

/* Diagnostico desde la ultima llamada (reinicia max_read_us) */
struct imu_stats {
    uint32_t reads;        /* lecturas buenas acumuladas */
    uint32_t errors;       /* lecturas SPI fallidas acumuladas */
    uint32_t max_read_us;  /* lectura mas lenta desde la ultima consulta */
};
void imu_get_stats(struct imu_stats *out);

#endif
