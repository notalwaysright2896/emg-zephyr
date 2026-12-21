#ifndef IMU_H
#define IMU_H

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

#endif
