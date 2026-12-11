#pragma once
/*
 * Flash write counter, the part without ESP-IDF (host-tested, tools/test/flash_count_host_test.c):
 * whether one write or erase falls inside the flash an OTA update may write (the app slots and
 * otadata). Inline on purpose: the IRAM wrappers in flash_count.c must not call into flash.
 */
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define FC_RANGES 4 /* otadata and up to three OTA app slots */

typedef struct {
	uint32_t start; /* first byte */
	uint32_t size;  /* bytes; 0 = unused entry */
} fc_range_t;

/*
 * True when [addr, addr + len) lies entirely inside one of the n ranges. A call that only starts
 * inside, or crosses from one range into the next, is not inside (it touched other flash too).
 * A zero-length call counts by its address.
 */
static inline __attribute__((always_inline)) bool fc_inside(const fc_range_t *r, size_t n, uint32_t addr,
							     uint32_t len)
{
	const uint32_t want = len ? len : 1;
	for (size_t i = 0; i < n; i++) {
		if (!r[i].size || addr < r[i].start) {
			continue;
		}
		const uint32_t off = addr - r[i].start;
		if (off < r[i].size && want <= r[i].size - off) {
			return true;
		}
	}
	return false;
}
