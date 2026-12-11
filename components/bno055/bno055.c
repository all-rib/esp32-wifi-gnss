#include "bno055.h"

#include <string.h>

#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

/* Page 0 registers (datasheet section 4.2) */
#define REG_CHIP_ID 0x00
#define REG_PAGE_ID 0x07
#define REG_ACC_DATA 0x08   /* then MAG 0x0E, GYR 0x14, EUL 0x1A, QUA 0x20, LIA 0x28, GRV 0x2E */
#define REG_TEMP 0x34 /* signed, 1 °C per LSB with UNIT_SEL °C */
#define REG_CALIB_STAT 0x35
#define REG_ST_RESULT 0x36
#define REG_SYS_ERR 0x3A
#define REG_UNIT_SEL 0x3B
#define REG_SYS_TRIGGER 0x3F
#define SYS_TRIGGER_RST_SYS 0x20
#define REG_OPR_MODE 0x3D
#define REG_PWR_MODE 0x3E
#define REG_ACC_OFFSET 0x55 /* calibration profile, 22 bytes */

#define UNIT_SEL_SI 0x00   /* m/s², °/s, degrees, °C, Windows orientation */
#define PWR_MODE_NORMAL 0x00

/* Two bursts: ACC_DATA..QUA_DATA (accel, mag, gyro, Euler, quaternion) and
 * CALIB_STAT..SYS_ERR (calibration, self-test, interrupts, clock, status, error). */
#define REG_QUA_END 0x28
#define BURST1 (REG_QUA_END - REG_ACC_DATA)
#define BURST2 (REG_SYS_ERR - REG_CALIB_STAT + 1)
#define OFF(reg) ((reg) - REG_ACC_DATA)

/* 100 kHz: the chip stretches the clock while its fusion runs, and at 400 kHz the ESP32 then
 * read 90 % of the bursts as all 0xFF without an I2C error (2026-11-24). */
#define I2C_HZ 100000
#define I2C_TIMEOUT_MS 50
#define SCL_WAIT_US 13000 /* the chip stretches the clock; 13107 µs is the IDF maximum */

static esp_err_t make_bus(bno055_t *b);

/*
 * Every failed transfer gets a fresh bus and device. On the ESP32 (IDF 6.0.1) a failed transfer
 * left the driver holding the failed call's operation list, and the next transfer, even from
 * another task, panicked on it (LoadProhibited in s_i2c_write_command, EXCVADDR from a stack
 * that no longer existed; 2026-11-24); i2c_master_bus_reset() did not clear it.
 */
static esp_err_t checked(bno055_t *b, esp_err_t err)
{
	if (err != ESP_OK && b->bus) {
		b->i2c_errors++;
		b->bus_resets++;
		i2c_master_bus_rm_device(b->dev);
		i2c_del_master_bus(b->bus);
		b->dev = NULL;
		b->bus = NULL;
		make_bus(b);
	}
	return err;
}

static esp_err_t rd(bno055_t *b, uint8_t reg, uint8_t *buf, size_t n)
{
	if (!b->dev) {
		return ESP_ERR_INVALID_STATE;
	}
	return checked(b, i2c_master_transmit_receive(b->dev, &reg, 1, buf, n, I2C_TIMEOUT_MS));
}

static esp_err_t wr(bno055_t *b, uint8_t reg, uint8_t value)
{
	if (!b->dev) {
		return ESP_ERR_INVALID_STATE;
	}
	const uint8_t buf[2] = { reg, value };
	return checked(b, i2c_master_transmit(b->dev, buf, sizeof buf, I2C_TIMEOUT_MS));
}

/* Mode switches: CONFIG → any takes 7 ms, any → CONFIG 19 ms (datasheet table 3-6). */
static esp_err_t set_mode(bno055_t *b, uint8_t mode)
{
	const esp_err_t err = wr(b, REG_OPR_MODE, mode);
	vTaskDelay(pdMS_TO_TICKS(mode == BNO055_MODE_CONFIG ? 25 : 10));
	return err;
}

static esp_err_t configure(bno055_t *b, const uint8_t *profile)
{
	/* After power-on the chip boots and runs its self-test for ~650 ms (datasheet table 1-2):
	 * nothing is sent before that. No RST_SYS: CONFIG mode + the registers below bring a chip
	 * that kept running across an ESP reset to a known state. The self-test result and SYS_ERR
	 * as found go into the boot event: ACC/MAG/GYR IDs of 0 with self-test 0x08 and SYS_ERR 2
	 * mean the chip's MCU does not reach its own sensors (the first module, 2026-11-24). */
	const int64_t boot_us = 800000;
	const int64_t now = esp_timer_get_time();
	if (now < boot_us) {
		vTaskDelay(pdMS_TO_TICKS((boot_us - now) / 1000 + 1));
	}
	esp_err_t err = rd(b, REG_CHIP_ID, &b->chip_id, 1);
	if (err != ESP_OK) {
		return err;
	}
	if (b->chip_id != BNO055_CHIP_ID) {
		return ESP_ERR_NOT_FOUND;
	}
	/* State as found, before any write: for the boot event. */
	rd(b, REG_ST_RESULT, &b->st_result, 1);
	rd(b, REG_SYS_ERR, &b->sys_err0, 1);
	b->st_after_reset = 0;
	if ((b->st_result & 0x07) != 0x07) {
		/* Accel, mag or gyro failed the power-on self-test (0x08 = only the MCU: the chip does
		 * not reach its own sensors). One RST_SYS: the chip reboots and runs the self-test again
		 * (~650 ms, no ACK meanwhile). The new result goes into the boot event as "rst 0x..". */
		wr(b, REG_SYS_TRIGGER, SYS_TRIGGER_RST_SYS);
		vTaskDelay(pdMS_TO_TICKS(800));
		uint8_t id = 0;
		for (int i = 0; i < 20 && (rd(b, REG_CHIP_ID, &id, 1) != ESP_OK || id != BNO055_CHIP_ID); i++) {
			vTaskDelay(pdMS_TO_TICKS(50));
		}
		rd(b, REG_ST_RESULT, &b->st_after_reset, 1);
		b->st_after_reset |= 0x80; /* marks "a reset was done" (ST_RESULT uses bits 0-3) */
	}
	rd(b, 0x01, b->sensor_ids, 3); /* ACC_ID 0xFB, MAG_ID 0x32, GYR_ID 0x0F when the chip reaches them */

	const uint8_t seq[][2] = {
		{ REG_OPR_MODE, BNO055_MODE_CONFIG },
		{ REG_PAGE_ID, 0x00 },
		{ REG_PWR_MODE, PWR_MODE_NORMAL },
		{ REG_UNIT_SEL, UNIT_SEL_SI },
	};
	for (size_t i = 0; i < sizeof seq / sizeof seq[0]; i++) {
		err = wr(b, seq[i][0], seq[i][1]);
		if (err != ESP_OK) {
			return err;
		}
		vTaskDelay(pdMS_TO_TICKS(i == 0 ? 25 : 2));
	}
	if (profile) {
		uint8_t buf[1 + BNO055_PROFILE_BYTES];
		buf[0] = REG_ACC_OFFSET;
		memcpy(buf + 1, profile, BNO055_PROFILE_BYTES);
		err = checked(b, i2c_master_transmit(b->dev, buf, sizeof buf, I2C_TIMEOUT_MS));
		if (err != ESP_OK) {
			return err;
		}
	}
	err = set_mode(b, b->mode);
	if (err != ESP_OK) {
		return err;
	}
	uint8_t mode = 0;
	err = rd(b, REG_OPR_MODE, &mode, 1);
	if (err == ESP_OK && (mode & 0x0F) != b->mode) {
		err = ESP_ERR_INVALID_RESPONSE;
	}
	return err;
}

static esp_err_t make_bus(bno055_t *b)
{
	esp_err_t err;
	if (b->bus == NULL) {
		const i2c_master_bus_config_t bus_cfg = {
			.i2c_port = I2C_NUM_0,
			.sda_io_num = b->sda,
			.scl_io_num = b->scl,
			.clk_source = I2C_CLK_SRC_DEFAULT,
			.glitch_ignore_cnt = 7,
			.flags.enable_internal_pullup = true, /* breakouts also have their own pull-ups */
		};
		err = i2c_new_master_bus(&bus_cfg, &b->bus);
		if (err != ESP_OK) {
			return err;
		}
	}
	if (b->dev == NULL) {
		const i2c_device_config_t dev_cfg = {
			.dev_addr_length = I2C_ADDR_BIT_LEN_7,
			.device_address = b->addr,
			.scl_speed_hz = I2C_HZ,
			.scl_wait_us = SCL_WAIT_US,
		};
		err = i2c_master_bus_add_device(b->bus, &dev_cfg, &b->dev);
		if (err != ESP_OK) {
			return err;
		}
	}
	return ESP_OK;
}

esp_err_t bno055_init(bno055_t *b, const uint8_t *profile)
{
	const esp_err_t err = make_bus(b);
	return err != ESP_OK ? err : configure(b, profile);
}

static int16_t le16(const uint8_t *p)
{
	return (int16_t)(p[0] | p[1] << 8);
}

esp_err_t bno055_read(bno055_t *b, bno055_sample_t *s)
{
	uint8_t r[BURST1], st[BURST2];
	esp_err_t err = rd(b, REG_ACC_DATA, r, sizeof r);
	if (err == ESP_OK) {
		err = rd(b, REG_CALIB_STAT, st, sizeof st);
	}
	/* SYS_STATUS is 0-6: anything else is a burst the chip did not drive (all 0xFF) */
	if (err == ESP_OK && st[0x39 - REG_CALIB_STAT] > 6) {
		err = ESP_ERR_INVALID_RESPONSE;
	}
	if (err != ESP_OK) {
		if (err == ESP_ERR_INVALID_RESPONSE) {
			b->i2c_errors++; /* transfer fine, data not driven: counted, the bus is kept */
		}
		if (++b->consecutive_errors >= 3) { /* (the bus is already fresh: see checked()) */
			b->consecutive_errors = 0;
			set_mode(b, b->mode); /* no chip reset: it keeps its calibration */
		}
		return err;
	}
	b->consecutive_errors = 0;
	for (int i = 0; i < 3; i++) {
		s->acc[i] = le16(r + OFF(0x08) + 2 * i);
		s->mag[i] = le16(r + OFF(0x0E) + 2 * i);
		s->gyr[i] = le16(r + OFF(0x14) + 2 * i);
	}
	for (int i = 0; i < 4; i++) {
		s->quat[i] = le16(r + OFF(0x20) + 2 * i);
	}
	s->calib = st[0];
	s->sys_status = st[0x39 - REG_CALIB_STAT];
	s->sys_err = st[REG_SYS_ERR - REG_CALIB_STAT];
	b->samples++;
	return ESP_OK;
}

esp_err_t bno055_read_temp(bno055_t *b, int16_t *c10)
{
	uint8_t t;
	const esp_err_t err = rd(b, REG_TEMP, &t, 1);
	if (err == ESP_OK) {
		*c10 = (int16_t)((int8_t)t * 10);
	}
	return err;
}

esp_err_t bno055_get_profile(bno055_t *b, uint8_t profile[BNO055_PROFILE_BYTES])
{
	esp_err_t err = set_mode(b, BNO055_MODE_CONFIG);
	if (err == ESP_OK) {
		err = rd(b, REG_ACC_OFFSET, profile, BNO055_PROFILE_BYTES);
	}
	const esp_err_t back = set_mode(b, b->mode);
	return err != ESP_OK ? err : back;
}
