#pragma once
/*
 * GGA + RMC rewrite for the fusion (plain C, host-tested in tools/test/nmea_fused_host_test.c).
 * Sentences are byte strings "$...*hh\r\n" (no NUL), as the GNSS parser keeps them.
 */
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* Fields of the last GGA with a fix, used to fill a no-fix pair while the filter bridges a gap. */
typedef struct {
	char hdop[12];
	char alt[16];
	char geoid[16];
	int decimals; /* of its coordinates (minutes) */
	bool valid;
} nmea_fill_t;

/* Remembers HDOP, altitude and geoid separation of a GGA that has a fix (others are ignored). */
void nmea_fill_update(nmea_fill_t *fill, const uint8_t *gga, uint16_t len);

/* UTC time of day of a GGA in ms (10 ms steps), -1 if it has none. */
int32_t nmea_gga_tod_ms(const uint8_t *gga, uint16_t len);

/*
 * Rewrites the pair in place (each buffer holds cap bytes): position in both, RMC status A,
 * speed (m/s, written in knots) and course (compass deg). Coordinates keep the receiver's
 * number of decimals. estimated (or a no-fix GGA): GGA quality 6, RMC mode E, and a no-fix
 * GGA gets HDOP, altitude and geoid from fill. UTC time, date, satellites stay the receiver's.
 * Returns false and leaves both untouched when the pair cannot be rewritten (not GGA/RMC, no
 * time or date yet, no fix seen yet for a no-fix pair, does not fit).
 */
bool nmea_fused_pair(uint8_t *gga, uint16_t *gga_len, uint8_t *rmc, uint16_t *rmc_len, size_t cap, double lat,
		     double lon, float speed_mps, float course_deg, bool estimated, const nmea_fill_t *fill);
