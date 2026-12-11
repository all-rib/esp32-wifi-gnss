#pragma once

/*
 * MPU-6050 / MPU-6500 on I2C: accelerometer + gyroscope into the FIFO.
 * Register numbers and bit meanings are from the InvenSense "MPU-6000/MPU-6050
 * Register Map and Descriptions" (RM-MPU-6000A-00, Rev. 4.2).
 * WHO_AM_I 0x70 selects MPU-6500 differences (RM-MPU-6500A-00, Rev. 2.1).
 *
 * Built only with CONFIG_KT_IMU_MPU6050 (menuconfig → kalmann-tracker).
 */

#include <stdbool.h>
#include <stdint.h>

#include "driver/i2c_master.h"
#include "esp_err.h"

#define MPU6050_WHO_AM_I 0x68     /* WHO_AM_I value of a genuine MPU-6050 (any AD0) */
#define MPU6500_WHO_AM_I 0x70     /* device identity, not the I2C address */
#define MPU6050_SAMPLE_BYTES 12   /* accel xyz + gyro xyz, 16-bit big-endian each */
#define MPU6050_MAX_BATCH 32      /* samples per read; 13 + 32 x 12 fits a binlog frame */

/* ACCEL_CONFIG AFS_SEL: range ±(2 << fs) g, sensitivity (16384 >> fs) LSB/g. */
enum { MPU6050_ACCEL_2G, MPU6050_ACCEL_4G, MPU6050_ACCEL_8G, MPU6050_ACCEL_16G };
/* GYRO_CONFIG FS_SEL: range ±(250 << fs) °/s, sensitivity 131 / 2^fs LSB/(°/s). */
enum { MPU6050_GYRO_250DPS, MPU6050_GYRO_500DPS, MPU6050_GYRO_1000DPS, MPU6050_GYRO_2000DPS };

typedef struct {
	int sda;
	int scl;
	uint8_t addr;       /* preferred/last validated 0x68 or 0x69; other values start at 0x68 */
	uint8_t dlpf_cfg;   /* CONFIG DLPF_CFG 1-6 (gyro output rate 1 kHz); 3 = 44 Hz accel / 42 Hz gyro */
	uint8_t smplrt_div; /* sample rate = 1 kHz / (1 + div) when DLPF_CFG is 1-6 */
	uint8_t accel_fs;   /* MPU6050_ACCEL_* */
	uint8_t gyro_fs;    /* MPU6050_GYRO_* */
	uint8_t who_am_i;   /* last value read at init, for the log */
	i2c_master_bus_handle_t bus;
	i2c_master_dev_handle_t dev;
	int consecutive_errors;
	uint32_t i2c_errors;
	uint32_t overruns;
	uint32_t bus_resets;
	uint32_t samples;
	bool fifo_ready;          /* full active configuration completed successfully */
	uint8_t empty_polls;      /* consecutive successful polls with no whole sample */
	uint8_t retry_polls;      /* failed configuration is retried at a bounded rate */
	uint32_t fifo_stalls;
	esp_err_t last_recovery_error;
} mpu6050_t;

/*
 * Creates the I2C bus (first call only), reads WHO_AM_I only at 0x68 and 0x69,
 * trying the preferred/last validated address first. Accepts only identities
 * 0x68 and 0x70 before any configuration writes. Then resets the device and
 * starts sampling accel + gyro into the FIFO. Safe to call again after a failure.
 * Recovery repeats the same bounded address discovery; it never scans other addresses.
 */
esp_err_t mpu6050_init(mpu6050_t *m);

/*
 * Drains whole samples from the FIFO into s (raw counts, order ax ay az gx gy gz).
 * Returns the number of samples read, or -1 on an I2C error (counted; after repeated
 * errors the bus is reset and the device reconfigured). *entries = whole samples in
 * the FIFO before reading. *overrun = the FIFO overflowed since the previous call: it
 * was reset (neither variant's FIFO size is a multiple of 12, so alignment is lost) and this call
 * returns 0 samples.
 * Failed reconfiguration is retained and retried every 20 polls (1 s at the
 * antenna's 50 ms poll rate). Twenty empty active FIFO polls also trigger
 * reconfiguration; temperature/register reads alone do not prove sampling.
 */
int mpu6050_read_fifo(mpu6050_t *m, int16_t (*s)[6], int max, uint8_t *entries, bool *overrun);

/* The chip's own temperature (die, so a little above the board), in 0.1 °C. ESP_OK or an I2C
 * error (counted in i2c_errors). */
esp_err_t mpu6050_read_temp(mpu6050_t *m, int16_t *c10);

/*
 * Rest: accelerometer only, 20 Hz, on the internal oscillator; gyros in standby. The FIFO is off;
 * read_accel reads the three accelerometer registers. init brings back the full rate.
 */
esp_err_t mpu6050_rest(mpu6050_t *m);

/*
 * Deep-sleep wake: accelerometer running, gyros in standby, 5 Hz high-pass, motion interrupt
 * latched high on the INT pin above thr (raw MOT_THR; bench: one count ~6-12 mg at 4 g, 4 fires on
 * gentle rocking). Cycle mode is not used: at 5 Hz it missed most of the rocking (bench 2026-11-30).
 * MOT_DUR, MOT_DETECT_CTRL and ACCEL_CONFIG's high-pass bits come from older register map
 * revisions. mpu6050_init() (device reset) undoes all of it.
 * MPU-6500: uses its own WOM logic in 125 Hz low-power cycle mode; thr is raw
 * WOM_THR (4 mg/count), so the caller's 4 means 16 mg. Physical wake validation
 * and threshold calibration remain necessary for this variant.
 */
esp_err_t mpu6050_arm_motion_wake(mpu6050_t *m, uint8_t thr);

/* Direct accelerometer read for REST (no FIFO or gyro traffic). */
esp_err_t mpu6050_read_accel(mpu6050_t *m, int16_t a[3]);
