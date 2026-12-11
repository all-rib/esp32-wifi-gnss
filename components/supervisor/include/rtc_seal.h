#pragma once
/*
 * Structs kept in RTC memory (RTC_NOINIT_ATTR) across resets, and checked before use. RTC slow
 * memory keeps its contents through a panic, a watchdog reset, a software restart and deep sleep;
 * after a power-on it holds garbage. Plain C, no ESP-IDF (host-tested).
 *
 * Convention: the struct starts with `uint32_t magic` and ends with `uint32_t crc`, with no padding
 * anywhere (explicit reserved bytes instead), so the CRC covers only bytes the code wrote. Change
 * the magic whenever the layout changes. RTC_SEAL_LAYOUT(type) checks the two ends at compile time.
 */
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* CRC-32 as zlib's crc32() (IEEE 802.3, reflected, init and final xor 0xFFFFFFFF). */
uint32_t rtc_crc32(const void *data, size_t len);

/* Sets the magic and the CRC of a struct of `size` bytes. Call after every change. */
void rtc_seal(void *obj, size_t size, uint32_t magic);

/* True when the magic matches and the CRC is right: the struct is what the code last sealed. */
bool rtc_sealed(const void *obj, size_t size, uint32_t magic);

/* Makes a sealed struct invalid (it then reads as "nothing kept"). */
void rtc_unseal(void *obj);

#define RTC_SEAL_LAYOUT(type)                                                                  \
	_Static_assert(offsetof(type, magic) == 0 && offsetof(type, crc) + sizeof(uint32_t) == sizeof(type), \
		       #type ": magic first, crc last, nothing after it")
