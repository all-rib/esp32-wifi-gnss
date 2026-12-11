#pragma once

/*
 * BNO055 (Bosch 9-axis with on-chip fusion) on I2C. No FIFO: the caller polls one sample at a
 * time (100 Hz, the rate of the fusion output). Register numbers and scales are from the Bosch
 * "BNO055 Intelligent 9-axis absolute orientation sensor" datasheet (BST-BNO055-DS000).
 *
 * Runs in a fusion mode (NDOF by default) so the chip's own work is available next to the
 * sensor data: offset-compensated accel/gyro/mag (it keeps learning the gyro bias while still),
 * its orientation quaternion and the calibration status. The calibration offsets it learned can
 * be read back and written at the next boot (bno055_get_profile / bno055_set_profile), so the
 * data is compensated from the start instead of after minutes of re-learning.
 *
 * In the fusion modes the ranges are fixed by the chip: accel ±4 g (1 m/s² = 100 LSB), gyro
 * ±2000 °/s (1 °/s = 16 LSB), mag 1 µT = 16 LSB, quaternion 1 = 2^14 LSB.
 *
 * Built only with CONFIG_KT_IMU_BNO055 (menuconfig → kalmann-tracker).
 */

#include <stdbool.h>
#include <stdint.h>

#include "driver/i2c_master.h"
#include "esp_err.h"

#define BNO055_CHIP_ID 0xA0
#define BNO055_PROFILE_BYTES 22 /* ACC_OFFSET_X_LSB (0x55) .. MAG_RADIUS_MSB (0x6A) */

/* OPR_MODE values (datasheet table 3-5). */
enum {
	BNO055_MODE_CONFIG = 0x00,
	BNO055_MODE_AMG = 0x07,    /* raw accel + mag + gyro, no fusion */
	BNO055_MODE_IMU = 0x08,    /* fusion accel + gyro: relative heading, no magnetometer */
	BNO055_MODE_NDOF = 0x0C,   /* fusion accel + gyro + mag: absolute heading */
};

typedef struct {
	int16_t acc[3];   /* m/s² x 100, board axes */
	int16_t gyr[3];   /* °/s x 16 */
	int16_t mag[3];   /* µT x 16 */
	int16_t quat[4];  /* w x y z, x 2^14 */
	uint8_t calib;    /* CALIB_STAT: sys<<6 | gyr<<4 | acc<<2 | mag, each 0-3 */
	uint8_t sys_status;
	uint8_t sys_err;
} bno055_sample_t;

typedef struct {
	int sda;
	int scl;
	uint8_t addr;     /* 0x28 with COM3 low (most breakouts), 0x29 high */
	uint8_t mode;     /* BNO055_MODE_* */
	uint8_t chip_id;  /* last value read at init, for the log */
	uint8_t st_result;/* power-on self-test: 0x0F = accel, mag, gyro, MCU passed */
	uint8_t sys_err0; /* SYS_ERR as found at init, before any write */
	uint8_t sensor_ids[3]; /* ACC_ID, MAG_ID, GYR_ID read at init */
	uint8_t st_after_reset; /* 0 = no RST_SYS; else 0x80 | ST_RESULT after one RST_SYS */
	i2c_master_bus_handle_t bus;
	i2c_master_dev_handle_t dev;
	int consecutive_errors;
	uint32_t i2c_errors;
	uint32_t overruns;  /* polls that came late (the previous sample was missed); see main.c */
	uint32_t bus_resets;
	uint32_t samples;
} bno055_t;

/*
 * Creates the I2C bus (first call only), checks the chip ID, puts the chip in CONFIG mode,
 * writes the calibration profile when `profile` is not NULL, and starts the fusion mode.
 * Safe to call again after a failure.
 */
esp_err_t bno055_init(bno055_t *b, const uint8_t *profile);

/* One sample. ESP_OK or an I2C error (counted; after repeated errors the bus is reset and the
 * mode set again). */
esp_err_t bno055_read(bno055_t *b, bno055_sample_t *s);

/* The chip's temperature (TEMP, default source), in 0.1 °C (1 °C steps). ESP_OK or an I2C error. */
esp_err_t bno055_read_temp(bno055_t *b, int16_t *c10);

/* The calibration offsets the chip has now. Needs CONFIG mode, so the fusion restarts (~30 ms). */
esp_err_t bno055_get_profile(bno055_t *b, uint8_t profile[BNO055_PROFILE_BYTES]);
