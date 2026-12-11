/* Exercise the real driver against a register/FIFO bus double, without ESP-IDF. */
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "mpu6050.h"

static uint8_t regs[128], fifo[24];
static unsigned writes[128], write_count;
static int bad_read, fail_read;
static bool present[2];
static uint8_t identities[2], probes[512];
static unsigned probe_count, config_writes[2];
static i2c_master_dev_handle_t active_device;

static unsigned device_index(i2c_master_dev_handle_t dev)
{
    assert(dev == active_device);
    uintptr_t addr = (uintptr_t)dev;
    assert(addr == 0x68 || addr == 0x69);
    return (unsigned)(addr - 0x68);
}

void vTaskDelay(unsigned ticks) { (void)ticks; }
esp_err_t i2c_new_master_bus(const i2c_master_bus_config_t *cfg, i2c_master_bus_handle_t *bus)
{
    assert(cfg->sda_io_num == 22 && cfg->scl_io_num == 21);
    *bus = (void *)1;
    return ESP_OK;
}
esp_err_t i2c_master_bus_add_device(i2c_master_bus_handle_t bus, const i2c_device_config_t *cfg,
                                  i2c_master_dev_handle_t *dev)
{
    assert(bus && !active_device && cfg->scl_speed_hz == 400000);
    assert(cfg->device_address == 0x68 || cfg->device_address == 0x69);
    *dev = active_device = (void *)(uintptr_t)cfg->device_address;
    return ESP_OK;
}
esp_err_t i2c_master_bus_rm_device(i2c_master_dev_handle_t dev)
{
    device_index(dev);
    active_device = NULL;
    return ESP_OK;
}
esp_err_t i2c_master_probe(i2c_master_bus_handle_t bus, uint16_t addr, int timeout)
{
    assert(bus && (addr == 0x68 || addr == 0x69) && timeout == 20);
    assert(!active_device && probe_count < sizeof probes);
    probes[probe_count++] = (uint8_t)addr;
    return present[addr - 0x68] ? ESP_OK : ESP_ERR_NOT_FOUND;
}
esp_err_t i2c_master_bus_reset(i2c_master_bus_handle_t bus) { assert(bus); return ESP_OK; }
esp_err_t i2c_master_transmit(i2c_master_dev_handle_t dev, const void *data, size_t len, int timeout)
{
    (void)timeout;
    const uint8_t *b = data;
    assert(dev && len == 2 && b[0] < sizeof regs);
    unsigned index = device_index(dev);
    if (!present[index]) return ESP_FAIL;
    /* No configuration write may go to an unrecognized device. */
    assert(identities[index] == 0x68 || identities[index] == 0x70);
    config_writes[index]++;
    writes[b[0]]++;
    write_count++;
    if (b[0] == 0x6b && b[1] == 0x80) {
        uint8_t id = regs[0x75];
        memset(regs, 0, sizeof regs);
        regs[0x75] = id;
    } else {
        regs[b[0]] = b[1];
    }
    return ESP_OK;
}
esp_err_t i2c_master_transmit_receive(i2c_master_dev_handle_t dev, const void *tx, size_t txlen,
                                    void *rx, size_t rxlen, int timeout)
{
    (void)timeout;
    uint8_t r = *(const uint8_t *)tx;
    assert(dev && txlen == 1);
    unsigned index = device_index(dev);
    if (!present[index]) return ESP_FAIL;
    if (r == fail_read) return ESP_FAIL;
    if (r == 0x75) {
        assert(rxlen == 1);
        *(uint8_t *)rx = identities[index];
    } else if (r == 0x74) {
        assert(rxlen <= sizeof fifo);
        memcpy(rx, fifo, rxlen);
    } else {
        assert(r + rxlen <= sizeof regs);
        memcpy(rx, regs + r, rxlen);
        if (r == bad_read) *(uint8_t *)rx ^= 1;
    }
    return ESP_OK;
}

static mpu6050_t sensor(uint8_t id)
{
    memset(regs, 0, sizeof regs);
    memset(writes, 0, sizeof writes);
    write_count = 0;
    bad_read = fail_read = -1;
    present[0] = true; present[1] = false;
    identities[0] = id; identities[1] = 0;
    config_writes[0] = config_writes[1] = probe_count = 0;
    active_device = NULL;
    regs[0x75] = id;
    return (mpu6050_t){ .sda = 22, .scl = 21, .addr = 0x68,
        .dlpf_cfg = 3, .smplrt_div = 4, .accel_fs = MPU6050_ACCEL_4G,
        .gyro_fs = MPU6050_GYRO_500DPS };
}
static void set_temp(int16_t raw)
{
    regs[0x41] = (uint16_t)raw >> 8;
    regs[0x42] = (uint8_t)raw;
}
static void check_variant(uint8_t id)
{
    mpu6050_t m = sensor(id);
    assert(mpu6050_init(&m) == ESP_OK && m.who_am_i == id);
    assert(m.addr == 0x68); /* accepting identity 0x70 must not change the bus address */
    assert(regs[0x19] == 4 && regs[0x1c] == 8 && regs[0x1b] == 8);
    assert(regs[0x23] == 0x78 && regs[0x6a] == 0x40);
    assert((writes[0x1d] > 0) == (id == 0x70));
    if (id == 0x70) assert(regs[0x1d] == 3);

    /* Two six-axis samples, including negative values, retain the same FIFO layout. */
    int16_t samples[2][6];
    for (int i = 0; i < 12; i++) {
        int16_t value = (int16_t)(i - 6);
        fifo[i * 2] = (uint16_t)value >> 8;
        fifo[i * 2 + 1] = (uint8_t)value;
    }
    regs[0x72] = 0; regs[0x73] = sizeof fifo;
    uint8_t entries; bool overrun;
    assert(mpu6050_read_fifo(&m, samples, 2, &entries, &overrun) == 2);
    assert(entries == 2 && !overrun);
    for (int i = 0; i < 12; i++) assert(samples[i / 6][i % 6] == i - 6);

    int16_t c10;
    set_temp(0);
    assert(mpu6050_read_temp(&m, &c10) == ESP_OK && c10 == (id == 0x70 ? 210 : 365));
    set_temp(id == 0x70 ? 3339 : 3400);
    assert(mpu6050_read_temp(&m, &c10) == ESP_OK && c10 == (id == 0x70 ? 310 : 465));
    set_temp(id == 0x70 ? -3339 : -3400);
    assert(mpu6050_read_temp(&m, &c10) == ESP_OK && c10 == (id == 0x70 ? 110 : 265));

    assert(mpu6050_rest(&m) == ESP_OK);
    assert(regs[0x6c] == 7 && regs[0x19] == 49 && regs[0x23] == 0);
    assert(mpu6050_arm_motion_wake(&m, 4) == ESP_OK);
    assert(regs[0x37] == 0x20 && regs[0x38] == 0x40 && regs[0x1f] == 4);
    if (id == 0x70) {
        assert(regs[0x69] == 0xc0 && regs[0x1e] == 9 && regs[0x6b] == 0x20);
        assert(regs[0x1c] == 8 && regs[0x1d] == 1 && writes[0x20] == 0);
    } else {
        assert(regs[0x69] == 0x15 && regs[0x20] == 1 && regs[0x1c] == 9);
        assert(writes[0x1d] == 0 && writes[0x1e] == 0);
    }
    /* Waking restores full-rate FIFO sampling, not the low-power cycle configuration. */
    assert(mpu6050_init(&m) == ESP_OK);
    assert(regs[0x6b] == 1 && regs[0x6c] == 0 && regs[0x38] == 0x10);
    assert(regs[0x19] == 4 && regs[0x23] == 0x78 && regs[0x69] == 0);
}
int main(void)
{
    check_variant(0x68);
    check_variant(0x70);
    const uint8_t unknown[] = {0, 0xff, 0x71, 0x73};
    for (size_t i = 0; i < sizeof unknown; i++) {
        mpu6050_t m = sensor(unknown[i]);
        assert(mpu6050_init(&m) == ESP_ERR_NOT_FOUND && write_count == 0);
    }
    mpu6050_t m = sensor(0x70);
    fail_read = 0x75;
    assert(mpu6050_init(&m) == ESP_FAIL && write_count == 0);
    m = sensor(0x70);
    bad_read = 0x1d;
    assert(mpu6050_init(&m) == ESP_ERR_INVALID_RESPONSE);
    m = sensor(0x70);
    assert(mpu6050_init(&m) == ESP_OK);
    bad_read = 0x69;
    assert(mpu6050_arm_motion_wake(&m, 4) == ESP_ERR_INVALID_RESPONSE);
    assert(regs[0x6b] != 0x20); /* failed programming must not report ready for sleep */
    /* A timeout during recovery can leave the FIFO disabled. Once the bus works
     * again, an empty FIFO must not silently remain the permanent steady state. */
    m = sensor(0x70);
    assert(mpu6050_init(&m) == ESP_OK);
    fail_read = 0x3a;
    int16_t sample[1][6], c10; uint8_t entries; bool overrun;
    for (int i = 0; i < 3; i++)
        assert(mpu6050_read_fifo(&m, sample, 1, &entries, &overrun) == -1);
    assert(regs[0x23] == 0); /* reset/configure stopped before re-enabling the FIFO */
    assert(!m.fifo_ready && m.last_recovery_error == ESP_FAIL);
    unsigned before = write_count;
    for (int i = 0; i < 19; i++) {
        entries = 99; overrun = true;
        assert(mpu6050_read_fifo(&m, sample, 1, &entries, &overrun) == -1);
        assert(entries == 0 && !overrun && write_count == before);
    }
    /* A persistent bus error is retried, without pretending it has recovered. */
    assert(mpu6050_read_fifo(&m, sample, 1, &entries, &overrun) == -1);
    assert(write_count > before && !m.fifo_ready);
    fail_read = -1;
    for (int i = 0; i < 25 && regs[0x23] != 0x78; i++)
        mpu6050_read_fifo(&m, sample, 1, &entries, &overrun);
    assert(regs[0x23] == 0x78 && m.fifo_ready && m.last_recovery_error == ESP_OK);
    /* Successful register reads with a silent FIFO also require recovery. */
    before = m.bus_resets;
    for (int i = 0; i < 19; i++)
        assert(mpu6050_read_fifo(&m, sample, 1, &entries, &overrun) == 0);
    assert(m.bus_resets == before);
    assert(mpu6050_read_fifo(&m, sample, 1, &entries, &overrun) == -1);
    assert(m.bus_resets == before + 1 && m.fifo_stalls == 1 && m.fifo_ready);
    /* A real sample after recovery is consumed and resets the empty-poll count. */
    regs[0x73] = 12;
    assert(mpu6050_read_fifo(&m, sample, 1, &entries, &overrun) == 1);
    assert(m.empty_polls == 0);
    /* Only 0x69 populated: find it, then prefer it on the next initialization. */
    m = sensor(0x70);
    present[0] = false; present[1] = true; identities[1] = 0x70;
    assert(mpu6050_init(&m) == ESP_OK && m.addr == 0x69);
    assert(probe_count == 2 && probes[0] == 0x68 && probes[1] == 0x69);
    probe_count = 0;
    assert(mpu6050_init(&m) == ESP_OK && probe_count == 1 && probes[0] == 0x69);

    /* A recognized device can move back to 0x68; active recovery rediscovers it. */
    present[0] = true; present[1] = false; identities[0] = 0x70;
    probe_count = 0;
    for (int i = 0; i < 3; i++)
        assert(mpu6050_read_fifo(&m, sample, 1, &entries, &overrun) == -1);
    assert(m.fifo_ready && m.addr == 0x68);
    assert(probe_count == 2 && probes[0] == 0x69 && probes[1] == 0x68);

    /* An invalid caller preference must never expand the address list. */
    m = sensor(0x68); m.addr = 0x28;
    assert(mpu6050_init(&m) == ESP_OK && m.addr == 0x68);
    assert(probe_count == 1 && probes[0] == 0x68);

    /* Unknown identity at 0x68 is untouched; recognized 0x69 can still be used. */
    m = sensor(0x71);
    present[1] = true; identities[1] = 0x68;
    assert(mpu6050_init(&m) == ESP_OK && m.addr == 0x69 && m.who_am_i == 0x68);
    assert(config_writes[0] == 0 && config_writes[1] > 0);

    /* Missing sensors: exactly two probes, no device handle leak or writes. */
    m = sensor(0x68); present[0] = false;
    assert(mpu6050_init(&m) == ESP_ERR_NOT_FOUND);
    assert(probe_count == 2 && write_count == 0 && !active_device && !m.dev);
    assert(mpu6050_read_temp(&m, &c10) == ESP_ERR_INVALID_STATE);
    puts("MPU tests passed: restricted address scan, rediscovery, identities, FIFO, temperature, rest/wake and failures");
}
