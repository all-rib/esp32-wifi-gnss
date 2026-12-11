/* Host test for components/supervisor/include/flash_count_core.h: which flash writes are OTA. */
#include <stdio.h>
#include <stdlib.h>

#include "flash_count_core.h"

static int s_fail;
#define CHECK(c)                                                                  \
	do {                                                                      \
		if (!(c)) {                                                       \
			fprintf(stderr, "%s:%d: CHECK failed: %s\n", __FILE__, __LINE__, #c); \
			s_fail++;                                                 \
		}                                                                 \
	} while (0)

/* The two-OTA table (partitions_two_ota.csv): nvs 0x9000 16K, otadata 0xd000 8K, phy_init 0xf000 4K,
 * factory 0x10000, ota_0 0x110000, ota_1 0x210000, 1M each. */
static const fc_range_t TABLE[FC_RANGES] = {
	{ 0xd000, 0x2000 },
	{ 0x110000, 0x100000 },
	{ 0x210000, 0x100000 },
	{ 0, 0 },
};

static int ota(uint32_t addr, uint32_t len)
{
	return fc_inside(TABLE, FC_RANGES, addr, len);
}

static void test_partitions(void)
{
	/* NVS, PHY data, partition table, bootloader, factory: outside */
	CHECK(!ota(0x9000, 0x1000));
	CHECK(!ota(0x9000 + 0x3000, 32));
	CHECK(!ota(0xf000, 0x1000));
	CHECK(!ota(0x8000, 0xc00));
	CHECK(!ota(0x1000, 0x1000));
	CHECK(!ota(0x10000, 0x1000));
	CHECK(!ota(0x10ffff, 1));
	/* otadata: both sectors, first and last byte */
	CHECK(ota(0xd000, 0x1000));
	CHECK(ota(0xe000, 0x1000));
	CHECK(ota(0xd000, 0x2000));
	CHECK(ota(0xefff, 1));
	/* the app slots, first and last byte, whole slot */
	CHECK(ota(0x110000, 0x1000));
	CHECK(ota(0x20ffff, 1));
	CHECK(ota(0x110000, 0x100000));
	CHECK(ota(0x210000, 0x100000));
	CHECK(ota(0x30ffff, 1));
	/* past the last slot: free flash */
	CHECK(!ota(0x310000, 0x1000));
	CHECK(!ota(0x3ff000, 0x1000));
}

static void test_edges(void)
{
	/* starts inside, ends outside: it touched other flash too */
	CHECK(!ota(0xe000, 0x2000));     /* otadata into phy_init */
	CHECK(!ota(0xc000, 0x2000));     /* nvs into otadata */
	CHECK(!ota(0x30f000, 0x2000));   /* ota_1 past its end */
	CHECK(!ota(0x10f000, 0x2000));   /* factory into ota_0 */
	/* one call across two adjacent OTA slots is not inside one */
	CHECK(!ota(0x20f000, 0x2000));
	/* zero length counts by its address */
	CHECK(ota(0x110000, 0));
	CHECK(!ota(0x9000, 0));
	/* no overflow at the top of the address space */
	CHECK(!ota(0xffffffffu, 1));
	CHECK(!ota(0x110000, 0xffffffffu));
	const fc_range_t top[1] = { { 0xfffff000u, 0x1000 } };
	CHECK(fc_inside(top, 1, 0xfffff000u, 0x1000));
	CHECK(fc_inside(top, 1, 0xffffffffu, 1));
	CHECK(!fc_inside(top, 1, 0xffffffffu, 2));
	/* an empty table (before flash_count_init): everything is outside */
	const fc_range_t none[FC_RANGES] = { { 0, 0 } };
	CHECK(!fc_inside(none, FC_RANGES, 0x110000, 0x1000));
	CHECK(!fc_inside(none, FC_RANGES, 0, 1));
}

int main(void)
{
	test_partitions();
	test_edges();
	if (s_fail) {
		fprintf(stderr, "flash_count_host_test: %d failure(s)\n", s_fail);
		return EXIT_FAILURE;
	}
	printf("flash count host tests passed: OTA ranges, edges, empty table\n");
	return EXIT_SUCCESS;
}
