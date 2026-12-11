#include "mpu6050.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define REG_SMPLRT_DIV 0x19
#define REG_CONFIG 0x1A
#define REG_GYRO_CONFIG 0x1B
#define REG_ACCEL_CONFIG 0x1C
#define REG_ACCEL_CONFIG2 0x1D /* MPU-6500 only */
#define REG_LP_ACCEL_ODR 0x1E /* MPU-6500 only */
#define REG_FIFO_EN 0x23
#define REG_INT_ENABLE 0x38
#define REG_INT_STATUS 0x3A
#define REG_TEMP_OUT_H 0x41
#define REG_USER_CTRL 0x6A
#define REG_PWR_MGMT_1 0x6B
#define REG_FIFO_COUNTH 0x72
#define REG_FIFO_R_W 0x74
#define REG_WHO_AM_I 0x75

#define PWR_MGMT_1_DEVICE_RESET 0x80
#define PWR_MGMT_1_CLK_PLL_XGYRO 0x01 /* sleep off; clock from the X gyro PLL (better than the 8 MHz RC) */
#define FIFO_EN_GYRO_XYZ_ACCEL 0x78    /* XG | YG | ZG | ACCEL: 12 bytes per sample, accel first */
#define USER_CTRL_FIFO_EN 0x40
#define USER_CTRL_FIFO_RESET 0x04
#define INT_FIFO_OFLOW 0x10

#define I2C_HZ 400000
#define I2C_TIMEOUT_MS 20
#define FIFO_TIMEOUT_MS 50
#define FIFO_CHUNK 8 /* samples per I2C read (96 B) */
#define ERRORS_BEFORE_RESET 3
#define RECOVERY_POLL_INTERVAL 20 /* 1 s at the antenna's 50 ms active poll */

static esp_err_t rd(mpu6050_t *m, uint8_t reg, uint8_t *buf, size_t n, int timeout_ms)
{
	if (m->dev == NULL) {
		return ESP_ERR_INVALID_STATE;
	}
	return i2c_master_transmit_receive(m->dev, &reg, 1, buf, n, timeout_ms);
}

static esp_err_t wr(mpu6050_t *m, uint8_t reg, uint8_t value)
{
	if (m->dev == NULL) {
		return ESP_ERR_INVALID_STATE;
	}
	const uint8_t buf[2] = { reg, value };
	return i2c_master_transmit(m->dev, buf, sizeof buf, I2C_TIMEOUT_MS);
}

/* FIFO_RESET only takes effect while USER_CTRL.FIFO_EN is 0 (register map, USER_CTRL). */
static esp_err_t fifo_restart(mpu6050_t *m)
{
	esp_err_t err = wr(m, REG_USER_CTRL, 0x00);
	if (err == ESP_OK) {
		err = wr(m, REG_USER_CTRL, USER_CTRL_FIFO_RESET);
	}
	if (err == ESP_OK) {
		err = wr(m, REG_USER_CTRL, USER_CTRL_FIFO_EN);
	}
	return err;
}

/* Only the two documented AD0 addresses. Probe for ACK, then read WHO_AM_I;
 * no device register is written until a supported identity has answered. */
static esp_err_t discover(mpu6050_t *m)
{
	m->fifo_ready = false;
	if (m->dev != NULL) {
		esp_err_t err = i2c_master_bus_rm_device(m->dev);
		if (err != ESP_OK) {
			return err;
		}
		m->dev = NULL;
	}
	const uint8_t first = m->addr == 0x69 ? 0x69 : 0x68;
	const uint8_t addresses[] = { first, (uint8_t)(first ^ 1) };
	esp_err_t last_error = ESP_ERR_NOT_FOUND;
	bool unknown_id = false;
	for (size_t i = 0; i < sizeof addresses; i++) {
		esp_err_t err = i2c_master_probe(m->bus, addresses[i], I2C_TIMEOUT_MS);
		if (err != ESP_OK) {
			if (err != ESP_ERR_NOT_FOUND) {
				last_error = err;
			}
			continue;
		}
		const i2c_device_config_t dev_cfg = {
			.dev_addr_length = I2C_ADDR_BIT_LEN_7,
			.device_address = addresses[i],
			.scl_speed_hz = I2C_HZ,
		};
		err = i2c_master_bus_add_device(m->bus, &dev_cfg, &m->dev);
		if (err != ESP_OK) {
			return err;
		}
		m->who_am_i = 0;
		err = rd(m, REG_WHO_AM_I, &m->who_am_i, 1, I2C_TIMEOUT_MS);
		if (err == ESP_OK &&
		    (m->who_am_i == MPU6050_WHO_AM_I || m->who_am_i == MPU6500_WHO_AM_I)) {
			m->addr = addresses[i]; /* retain the last validated address for the next scan */
			return ESP_OK;
		}
		unknown_id |= err == ESP_OK;
		if (err != ESP_OK) {
			last_error = err;
		}
		err = i2c_master_bus_rm_device(m->dev);
		if (err != ESP_OK) {
			return err;
		}
		m->dev = NULL;
	}
	return unknown_id ? ESP_ERR_NOT_FOUND : last_error;
}

static esp_err_t configure(mpu6050_t *m)
{
	esp_err_t err = discover(m);
	if (err != ESP_OK) {
		return err;
	}

	/* The chip keeps running across an ESP reset: start from power-on defaults. */
	err = wr(m, REG_PWR_MGMT_1, PWR_MGMT_1_DEVICE_RESET);
	if (err != ESP_OK) {
		return err;
	}
	vTaskDelay(pdMS_TO_TICKS(100));
	err = wr(m, REG_PWR_MGMT_1, PWR_MGMT_1_CLK_PLL_XGYRO);
	if (err != ESP_OK) {
		return err;
	}
	vTaskDelay(pdMS_TO_TICKS(50)); /* gyro start-up ~30 ms (datasheet) */

	const uint8_t seq[][2] = {
		{ REG_CONFIG, m->dlpf_cfg & 0x07 },
		{ REG_SMPLRT_DIV, m->smplrt_div },
		{ REG_GYRO_CONFIG, (uint8_t)((m->gyro_fs & 0x03) << 3) },
		{ REG_ACCEL_CONFIG, (uint8_t)((m->accel_fs & 0x03) << 3) },
		{ REG_FIFO_EN, 0x00 },
		{ REG_INT_ENABLE, INT_FIFO_OFLOW }, /* INT pin unused; makes the status bit reliable */
	};
	for (size_t i = 0; i < sizeof seq / sizeof seq[0]; i++) {
		err = wr(m, seq[i][0], seq[i][1]);
		if (err != ESP_OK) {
			return err;
		}
	}
	/* Read back: a register that did not stick means a flaky bus or a non-6050 clone. */
	for (size_t i = 0; i < sizeof seq / sizeof seq[0]; i++) {
		uint8_t v = 0;
		err = rd(m, seq[i][0], &v, 1, I2C_TIMEOUT_MS);
		if (err != ESP_OK) {
			return err;
		}
		if (v != seq[i][1]) {
			return ESP_ERR_INVALID_RESPONSE;
		}
	}
	/* MPU-6500 has a separate accel DLPF; its accel scale and FIFO layout match.
	 * Keep the 1 kHz filtered path, then SMPLRT_DIV gives the requested sample rate. */
	if (m->who_am_i == MPU6500_WHO_AM_I) {
		uint8_t actual;
		const uint8_t dlpf = m->dlpf_cfg & 0x07;
		err = wr(m, REG_ACCEL_CONFIG2, dlpf);
		if (err == ESP_OK) {
			err = rd(m, REG_ACCEL_CONFIG2, &actual, 1, I2C_TIMEOUT_MS);
		}
		if (err != ESP_OK) {
			return err;
		}
		if (actual != dlpf) {
			return ESP_ERR_INVALID_RESPONSE;
		}
	}
	uint8_t scratch;
	err = rd(m, REG_INT_STATUS, &scratch, 1, I2C_TIMEOUT_MS); /* clears a stale overflow flag */
	if (err == ESP_OK) {
		err = wr(m, REG_FIFO_EN, FIFO_EN_GYRO_XYZ_ACCEL);
	}
	if (err == ESP_OK) {
		err = fifo_restart(m);
	}
	if (err == ESP_OK) {
		m->fifo_ready = true;
		m->empty_polls = m->retry_polls = 0;
		m->consecutive_errors = 0;
	}
	return err;
}

esp_err_t mpu6050_init(mpu6050_t *m)
{
	esp_err_t err;
	if (m->bus == NULL) {
		const i2c_master_bus_config_t bus_cfg = {
			.i2c_port = I2C_NUM_0,
			.sda_io_num = m->sda,
			.scl_io_num = m->scl,
			.clk_source = I2C_CLK_SRC_DEFAULT,
			.glitch_ignore_cnt = 7,
			.flags.enable_internal_pullup = true, /* the GY-521 also has 4.7 kΩ on board */
		};
		err = i2c_new_master_bus(&bus_cfg, &m->bus);
		if (err != ESP_OK) {
			return err;
		}
	}
	return configure(m);
}

static esp_err_t recover(mpu6050_t *m)
{
	m->bus_resets++;
	m->fifo_ready = false;
	m->empty_polls = m->retry_polls = 0;
	esp_err_t err = i2c_master_bus_reset(m->bus);
	if (err == ESP_OK) {
		err = configure(m);
	}
	m->last_recovery_error = err;
	return err;
}

int mpu6050_read_fifo(mpu6050_t *m, int16_t (*s)[6], int max, uint8_t *entries, bool *overrun)
{
	uint8_t status = 0;
	uint8_t cnt[2];
	*entries = 0;
	*overrun = false;
	/* A failed reset/configuration may leave register reads working but the FIFO
	 * disabled. Keep reporting a fault until configuration actually completes. */
	if (!m->fifo_ready) {
		if (++m->retry_polls >= RECOVERY_POLL_INTERVAL) {
			recover(m);
		}
		return -1;
	}

	/* INT_STATUS is cleared by this read; FIFO_COUNT is big-endian. */
	if (rd(m, REG_INT_STATUS, &status, 1, I2C_TIMEOUT_MS) != ESP_OK ||
	    rd(m, REG_FIFO_COUNTH, cnt, sizeof cnt, I2C_TIMEOUT_MS) != ESP_OK) {
		goto fail;
	}
	const int count = cnt[0] << 8 | cnt[1];
	*overrun = (status & INT_FIFO_OFLOW) != 0;
	if (*overrun) {
		m->overruns++;
		*entries = 0;
		if (fifo_restart(m) != ESP_OK) {
			goto fail;
		}
		m->consecutive_errors = 0;
		m->empty_polls = 0;
		return 0;
	}
	const int whole = count / MPU6050_SAMPLE_BYTES; /* a partial sample stays for the next call */
	if (whole > 0) {
		m->empty_polls = 0;
	} else if (max > 0 && ++m->empty_polls >= RECOVERY_POLL_INTERVAL) {
		m->fifo_stalls++;
		recover(m);
		return -1;
	}
	*entries = (uint8_t)(whole > 255 ? 255 : whole);
	const int n = whole < max ? whole : max;

	for (int i = 0; i < n; i += FIFO_CHUNK) {
		const int k = n - i < FIFO_CHUNK ? n - i : FIFO_CHUNK;
		uint8_t b[FIFO_CHUNK * MPU6050_SAMPLE_BYTES];
		/* FIFO_R_W does not auto-increment: a burst pops consecutive FIFO bytes. */
		if (rd(m, REG_FIFO_R_W, b, (size_t)k * MPU6050_SAMPLE_BYTES, FIFO_TIMEOUT_MS) != ESP_OK) {
			goto fail;
		}
		for (int j = 0; j < k; j++) {
			const uint8_t *p = b + j * MPU6050_SAMPLE_BYTES;
			for (int axis = 0; axis < 6; axis++) {
				s[i + j][axis] = (int16_t)(p[2 * axis] << 8 | p[2 * axis + 1]);
			}
		}
	}
	m->samples += (uint32_t)n;
	m->consecutive_errors = 0;
	return n;

fail:
	m->i2c_errors++;
	if (++m->consecutive_errors >= ERRORS_BEFORE_RESET) {
		m->consecutive_errors = 0;
		recover(m);
	}
	return -1;
}

#define REG_MOT_THR 0x1F         /* product spec rev 3.1; bench 2026-11-30: ~6-12 mg per count at 4 g */
#define REG_MOT_DUR 0x20         /* older register map revisions */
#define REG_INT_PIN_CFG 0x37
#define REG_MOT_DETECT_CTRL 0x69
#define REG_PWR_MGMT_2 0x6C
#define INT_MOT_EN 0x40
#define INT_PIN_CFG_LATCH 0x20   /* LATCH_INT_EN; INT_LEVEL 0 = active high, INT_OPEN 0 = push-pull */
#define ACCEL_HPF_5HZ 0x01
#define PWR_MGMT_1_INTERNAL_OSC 0x00
#define PWR_MGMT_2_STBY_GYRO 0x07
#define REST_SMPLRT_DIV 49       /* 1 kHz / 50 = 20 Hz */

esp_err_t mpu6050_rest(mpu6050_t *m)
{
    const uint8_t seq[][2] = {
        { REG_FIFO_EN, 0x00 },
        { REG_USER_CTRL, 0x00 },
        { REG_INT_ENABLE, 0x00 },
        { REG_PWR_MGMT_1, PWR_MGMT_1_INTERNAL_OSC }, /* stop using the gyro PLL first */
		{ REG_PWR_MGMT_2, PWR_MGMT_2_STBY_GYRO },
		{ REG_SMPLRT_DIV, REST_SMPLRT_DIV },
	};
	esp_err_t err = ESP_OK;
	for (size_t i = 0; i < sizeof seq / sizeof seq[0] && err == ESP_OK; i++) {
		err = wr(m, seq[i][0], seq[i][1]);
	}
	return err;
}

/* From the power probe (branch power-probe, 08e79fe), "awake" variant: bench 2026-11-30, no false
 * wake in 59 s, woke when moved after 10 min of deep sleep. */
esp_err_t mpu6050_arm_motion_wake(mpu6050_t *m, uint8_t thr)
{
	if (m->who_am_i == MPU6500_WHO_AM_I) {
		/* PS-MPU-6500A-01 section 5.1 / RM-MPU-6500A-00 registers 29-31, 105.
		 * Do not use the 6050's reserved ACCEL_CONFIG HPF or MOT_DUR fields here. */
		const uint8_t seq[][2] = {
			{ REG_FIFO_EN, 0x00 },
			{ REG_USER_CTRL, 0x00 },
			{ REG_INT_ENABLE, 0x00 },
			{ REG_PWR_MGMT_1, PWR_MGMT_1_INTERNAL_OSC },
			{ REG_PWR_MGMT_2, PWR_MGMT_2_STBY_GYRO },
			{ REG_ACCEL_CONFIG, (uint8_t)((m->accel_fs & 0x03) << 3) },
			{ REG_ACCEL_CONFIG2, 0x01 }, /* accel LPF 184 Hz */
			{ REG_INT_PIN_CFG, INT_PIN_CFG_LATCH },
			{ REG_INT_ENABLE, INT_MOT_EN },
			{ REG_MOT_DETECT_CTRL, 0xC0 }, /* ACCEL_INTEL_EN | ACCEL_INTEL_MODE */
			{ REG_MOT_THR, thr }, /* WOM_THR: 4 mg/count, independent of full scale */
			{ REG_LP_ACCEL_ODR, 9 }, /* 125 Hz */
			{ REG_PWR_MGMT_1, 0x20 }, /* CYCLE=1, SLEEP=0 */
		};
		for (size_t i = 0; i < sizeof seq / sizeof seq[0]; i++) {
			uint8_t actual;
			esp_err_t err = wr(m, seq[i][0], seq[i][1]);
			if (err == ESP_OK) {
				err = rd(m, seq[i][0], &actual, 1, I2C_TIMEOUT_MS);
			}
			if (err != ESP_OK) {
				return err;
			}
			if (actual != seq[i][1]) {
				return ESP_ERR_INVALID_RESPONSE;
			}
		}
		vTaskDelay(pdMS_TO_TICKS(50));
		uint8_t scratch;
		return rd(m, REG_INT_STATUS, &scratch, 1, I2C_TIMEOUT_MS);
	}
	const uint8_t accel = (uint8_t)((m->accel_fs & 0x03) << 3);
	const uint8_t seq[][2] = {
		{ REG_FIFO_EN, 0x00 },
		{ REG_USER_CTRL, 0x00 },                   /* FIFO off */
		{ REG_PWR_MGMT_1, PWR_MGMT_1_INTERNAL_OSC },
		{ REG_PWR_MGMT_2, PWR_MGMT_2_STBY_GYRO },
		{ REG_ACCEL_CONFIG, (uint8_t)(accel | ACCEL_HPF_5HZ) },
        { REG_SMPLRT_DIV, 4 }, /* restore the probe's 200 Hz setup before motion wake */
        { REG_MOT_THR, thr },
		{ REG_MOT_DUR, 1 },
		{ REG_MOT_DETECT_CTRL, 0x15 },             /* ACCEL_ON_DELAY 1 ms, counter decrement 1 */
		{ REG_INT_PIN_CFG, INT_PIN_CFG_LATCH },
		{ REG_INT_ENABLE, INT_MOT_EN },
	};
	esp_err_t err = ESP_OK;
	for (size_t i = 0; i < sizeof seq / sizeof seq[0] && err == ESP_OK; i++) {
		err = wr(m, seq[i][0], seq[i][1]);
	}
	if (err != ESP_OK) {
		return err;
	}
	vTaskDelay(pdMS_TO_TICKS(50)); /* the high-pass filter settles on the resting board */
	uint8_t scratch;
	return rd(m, REG_INT_STATUS, &scratch, 1, I2C_TIMEOUT_MS); /* clears the latch */
}

esp_err_t mpu6050_read_temp(mpu6050_t *m, int16_t *c10)
{
	uint8_t b[2];
	const esp_err_t err = rd(m, REG_TEMP_OUT_H, b, sizeof b, I2C_TIMEOUT_MS);
	if (err != ESP_OK) {
		m->i2c_errors++; /* the FIFO reads handle the recovery */
		return err;
	}
	/* register map rev 4.2, TEMP_OUT: °C = raw / 340 + 36.53 */
	const int32_t raw = (int16_t)(b[0] << 8 | b[1]);
	if (m->who_am_i == MPU6500_WHO_AM_I) {
		/* MPU-6500: raw / 333.87 + 21 C (product specification section 3.4). */
		*c10 = (int16_t)(raw * 1000 / 33387 + 210);
	} else {
		*c10 = (int16_t)((raw * 100 / 340 + 3653) / 10);
	}
	return ESP_OK;
}

esp_err_t mpu6050_read_accel(mpu6050_t *m, int16_t a[3])
{
    uint8_t b[6];
    const esp_err_t err = rd(m, 0x3B, b, sizeof b, I2C_TIMEOUT_MS);
    if (err != ESP_OK) { m->i2c_errors++; return err; }
    for (int i = 0; i < 3; i++) a[i] = (int16_t)(b[i*2] << 8 | b[i*2+1]);
    return ESP_OK;
}
