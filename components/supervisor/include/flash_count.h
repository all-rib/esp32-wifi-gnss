#pragma once
/*
 * Flash write counter: proves the rule "flash holds only firmware and OTA state" on every antenna.
 *
 * Every call to esp_flash_write, esp_flash_write_encrypted and esp_flash_erase_region in the image
 * (NVS, partitions, OTA, the SDK) goes through a wrapper first (-Wl,--wrap, CMakeLists.txt) that
 * counts it: inside the OTA app slots or otadata (an OTA update, its confirmation or a rollback)
 * or anywhere else (must stay 0). Counts are in RAM, since boot. The wrappers run from IRAM and
 * take no lock, so they are safe with the flash cache off.
 */
#include <stdint.h>

typedef struct {
	uint32_t writes;     /* write and erase calls outside the app slots and otadata, since boot */
	uint32_t writes_ota; /* write and erase calls inside them */
	uint32_t last_addr;  /* the last call outside: flash address, length, 'w' or 'e' */
	uint32_t last_len;
	char last_op;        /* 0 = none yet */
} flash_count_t;

/*
 * First thing in app_main: reads the OTA ranges from the partition table. A call before it counts
 * as outside (there are none in this firmware).
 */
void flash_count_init(void);

/* The counts now. Any task. */
void flash_count_get(flash_count_t *out);

/* Once a second, from the supervisor task: a warning when a call outside OTA was counted, and a
 * "flash_writes=" line once a minute. */
void flash_count_tick(uint32_t uptime_s);
