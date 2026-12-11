/* Validated RTC structs: see rtc_seal.h. Plain C, no ESP-IDF. */
#include "rtc_seal.h"

#include <string.h>

uint32_t rtc_crc32(const void *data, size_t len)
{
	/* 4 bits at a time: a 64-byte table, about 1 us per 20 bytes at 160 MHz */
	static const uint32_t T[16] = {
		0x00000000u, 0x1db71064u, 0x3b6e20c8u, 0x26d930acu, 0x76dc4190u, 0x6b6b51f4u, 0x4db26158u, 0x5005713cu,
		0xedb88320u, 0xf00f9344u, 0xd6d6a3e8u, 0xcb61b38cu, 0x9b64c2b0u, 0x86d3d2d4u, 0xa00ae278u, 0xbdbdf21cu,
	};
	const uint8_t *p = data;
	uint32_t c = 0xffffffffu;
	while (len--) {
		c ^= *p++;
		c = (c >> 4) ^ T[c & 15];
		c = (c >> 4) ^ T[c & 15];
	}
	return ~c;
}

void rtc_seal(void *obj, size_t size, uint32_t magic)
{
	memcpy(obj, &magic, sizeof magic);
	const uint32_t crc = rtc_crc32(obj, size - sizeof crc);
	memcpy((uint8_t *)obj + size - sizeof crc, &crc, sizeof crc);
}

bool rtc_sealed(const void *obj, size_t size, uint32_t magic)
{
	uint32_t m, crc;
	memcpy(&m, obj, sizeof m);
	memcpy(&crc, (const uint8_t *)obj + size - sizeof crc, sizeof crc);
	return m == magic && crc == rtc_crc32(obj, size - sizeof crc);
}

void rtc_unseal(void *obj)
{
	memset(obj, 0, sizeof(uint32_t));
}
