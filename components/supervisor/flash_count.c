/* Flash write counter: see flash_count.h. */
#include "flash_count.h"

#include <stdio.h>
#include <string.h>

#include "esp_attr.h"
#include "esp_flash.h"
#include "esp_log.h"
#include "esp_partition.h"

#include "flash_count_core.h"

#define LOG_EVERY_S 60

static const char *TAG = "flash";

/*
 * Plain static data lives in internal DRAM on the ESP32, readable with the flash cache off. Set
 * once by flash_count_init before any other task runs, read-only afterwards.
 */
static fc_range_t s_ota[FC_RANGES];
static volatile uint32_t s_writes, s_writes_ota, s_last_addr, s_last_len;
static volatile char s_last_op;

/* Called by the wrappers: no lock, no logging, nothing in flash (fc_inside is inlined). */
static IRAM_ATTR void count(char op, uint32_t addr, uint32_t len)
{
	if (fc_inside(s_ota, FC_RANGES, addr, len)) {
		__atomic_fetch_add(&s_writes_ota, 1, __ATOMIC_RELAXED);
		return;
	}
	s_last_addr = addr;
	s_last_len = len;
	s_last_op = op;
	__atomic_fetch_add(&s_writes, 1, __ATOMIC_RELAXED);
}

/* Linked in place of the ESP-IDF functions (-Wl,--wrap, CMakeLists.txt): count, then hand over. */
esp_err_t __real_esp_flash_write(esp_flash_t *chip, const void *buffer, uint32_t address, uint32_t length);
esp_err_t __real_esp_flash_write_encrypted(esp_flash_t *chip, uint32_t address, const void *buffer,
					   uint32_t length);
esp_err_t __real_esp_flash_erase_region(esp_flash_t *chip, uint32_t start, uint32_t len);

esp_err_t IRAM_ATTR __wrap_esp_flash_write(esp_flash_t *chip, const void *buffer, uint32_t address, uint32_t length)
{
	count('w', address, length);
	return __real_esp_flash_write(chip, buffer, address, length);
}

esp_err_t IRAM_ATTR __wrap_esp_flash_write_encrypted(esp_flash_t *chip, uint32_t address, const void *buffer,
						     uint32_t length)
{
	count('w', address, length);
	return __real_esp_flash_write_encrypted(chip, address, buffer, length);
}

esp_err_t IRAM_ATTR __wrap_esp_flash_erase_region(esp_flash_t *chip, uint32_t start, uint32_t len)
{
	count('e', start, len);
	return __real_esp_flash_erase_region(chip, start, len);
}

static void add(fc_range_t *r, size_t *n, const esp_partition_t *p, char *list, size_t cap)
{
	if (*n >= FC_RANGES) {
		ESP_LOGW(TAG, "%s not in the OTA ranges (more than %d): its writes count as outside", p->label,
			 FC_RANGES);
		return;
	}
	r[(*n)++] = (fc_range_t){ p->address, p->size };
	const size_t len = strlen(list);
	snprintf(list + len, cap - len, "%s%s 0x%lx-0x%lx", len ? ", " : "", p->label, (unsigned long)p->address,
		 (unsigned long)(p->address + p->size - 1));
}

void flash_count_init(void)
{
	fc_range_t r[FC_RANGES];
	size_t n = 0;
	char list[160] = "";
	memset(r, 0, sizeof r);

	const esp_partition_t *otadata =
		esp_partition_find_first(ESP_PARTITION_TYPE_DATA, ESP_PARTITION_SUBTYPE_DATA_OTA, NULL);
	if (otadata) {
		add(r, &n, otadata, list, sizeof list);
	}
	for (esp_partition_iterator_t it = esp_partition_find(ESP_PARTITION_TYPE_APP, ESP_PARTITION_SUBTYPE_ANY, NULL);
	     it; it = esp_partition_next(it)) {
		const esp_partition_t *p = esp_partition_get(it);
		/* the factory slot is written by a USB flash only, never by the firmware */
		if (p->subtype >= ESP_PARTITION_SUBTYPE_APP_OTA_MIN && p->subtype < ESP_PARTITION_SUBTYPE_APP_OTA_MAX) {
			add(r, &n, p, list, sizeof list);
		}
	}
	memcpy(s_ota, r, sizeof s_ota);
	ESP_LOGI(TAG, "write counter on; OTA ranges: %s; any other write or erase counts in flash_writes",
		 n ? list : "none");
}

void flash_count_get(flash_count_t *out)
{
	out->writes = s_writes;
	out->writes_ota = s_writes_ota;
	out->last_addr = s_last_addr;
	out->last_len = s_last_len;
	out->last_op = s_last_op;
}

void flash_count_tick(uint32_t uptime_s)
{
	static uint32_t seen, next_log;
	flash_count_t c;
	flash_count_get(&c);
	if (c.writes != seen) {
		seen = c.writes;
		ESP_LOGW(TAG, "flash_writes=%lu: %s 0x%06lx, %lu bytes, outside the app slots and otadata",
			 (unsigned long)c.writes, c.last_op == 'e' ? "erase" : "write", (unsigned long)c.last_addr,
			 (unsigned long)c.last_len);
	}
	if (uptime_s >= next_log) {
		next_log = uptime_s + LOG_EVERY_S;
		ESP_LOGI(TAG, "flash_writes=%lu flash_writes_ota=%lu", (unsigned long)c.writes,
			 (unsigned long)c.writes_ota);
	}
}
