/*
 * Host test of components/gnss_fusion/nmea_fused.c: the GGA/RMC pairs /stream sends when the
 * fusion is on must stay valid NMEA in the receiver's own format (the tablet parses them).
 *   make -C tools/test
 */
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "nmea_fused.h"

#define CAP 128

/* Builds "$body*hh\r\n" with a correct checksum. */
static uint16_t sentence(uint8_t *out, const char *body)
{
	uint8_t cs = 0;
	for (const char *p = body; *p; p++) {
		cs ^= (uint8_t)*p;
	}
	return (uint16_t)snprintf((char *)out, CAP, "$%s*%02X\r\n", body, cs);
}

/* Checks "$...*hh\r\n" and returns the body as a C string. */
static const char *body_of(const uint8_t *s, uint16_t len)
{
	static char b[CAP];
	assert(len > 6 && len < CAP && s[0] == '$' && s[len - 2] == '\r' && s[len - 1] == '\n');
	assert(s[len - 5] == '*');
	uint8_t cs = 0;
	for (int i = 1; i < len - 5; i++) {
		cs ^= s[i];
	}
	char hex[3];
	snprintf(hex, sizeof hex, "%02X", cs);
	assert(!memcmp(s + len - 4, hex, 2));
	memcpy(b, s + 1, (size_t)(len - 6));
	b[len - 6] = '\0';
	return b;
}

static void expect(const char *got, const char *want)
{
	if (strcmp(got, want)) {
		fprintf(stderr, "got  %s\nwant %s\n", got, want);
		exit(1);
	}
}

int main(void)
{
	uint8_t gga[CAP], rmc[CAP];
	uint16_t gl, rl;
	nmea_fill_t fill = { 0 };
	/* 26°08.12345' S, 52°40.54321' W */
	const double lat = -(26 + 8.12345 / 60), lon = -(52 + 40.54321 / 60);

	/* a fix pair: position, speed (knots), course replaced; quality, time, HDOP, date kept */
	gl = sentence(gga, "GNGGA,142301.30,2608.12000,S,05240.54000,W,1,12,0.78,812.3,M,1.2,M,,");
	rl = sentence(rmc, "GNRMC,142301.30,A,2608.12000,S,05240.54000,W,0.012,,251126,,,A,V");
	assert(nmea_gga_tod_ms(gga, gl) == ((14 * 60 + 23) * 60 + 1) * 1000 + 300);
	nmea_fill_update(&fill, gga, gl);
	assert(fill.valid && fill.decimals == 5);
	assert(nmea_fused_pair(gga, &gl, rmc, &rl, CAP, lat + 1e-9, lon, 2.0f, 271.5f, false, &fill));
	expect(body_of(gga, gl), "GNGGA,142301.30,2608.12345,S,05240.54321,W,1,12,0.78,812.3,M,1.2,M,,");
	expect(body_of(rmc, rl), "GNRMC,142301.30,A,2608.12345,S,05240.54321,W,3.888,271.50,251126,,,A,V");

	/* estimated while GNSS still has a fix: quality 6, mode E */
	gl = sentence(gga, "GNGGA,142301.40,2608.12000,S,05240.54000,W,1,12,0.78,812.3,M,1.2,M,,");
	rl = sentence(rmc, "GNRMC,142301.40,A,2608.12000,S,05240.54000,W,0.012,,251126,,,A,V");
	assert(nmea_fused_pair(gga, &gl, rmc, &rl, CAP, lat, lon, 0.0f, 0.0f, true, &fill));
	expect(body_of(gga, gl), "GNGGA,142301.40,2608.12345,S,05240.54321,W,6,12,0.78,812.3,M,1.2,M,,");
	expect(body_of(rmc, rl), "GNRMC,142301.40,A,2608.12345,S,05240.54321,W,0.000,0.00,251126,,,E,V");

	/* a no-fix pair (antenna covered) filled from the last fix: HDOP, altitude, geoid */
	gl = sentence(gga, "GNGGA,142302.40,,,,,0,03,99.99,,,,,,");
	rl = sentence(rmc, "GNRMC,142302.40,V,,,,,,,251126,,,N,V");
	nmea_fill_update(&fill, gga, gl); /* no fix: must not overwrite the fill */
	assert(!strcmp(fill.hdop, "0.78"));
	assert(nmea_fused_pair(gga, &gl, rmc, &rl, CAP, lat, lon, 1.0f, 90.0f, true, &fill));
	expect(body_of(gga, gl), "GNGGA,142302.40,2608.12345,S,05240.54321,W,6,03,0.78,812.3,M,1.2,M,,");
	expect(body_of(rmc, rl), "GNRMC,142302.40,A,2608.12345,S,05240.54321,W,1.944,90.00,251126,,,E,V");

	/* northern / eastern hemisphere, 7 decimals, minutes rounding up to 60 */
	gl = sentence(gga, "GPGGA,000000.00,0100.0000000,N,00200.0000000,E,2,08,1.00,1.0,M,0.0,M,,");
	rl = sentence(rmc, "GPRMC,000000.00,A,0100.0000000,N,00200.0000000,E,0.000,,010126,,,D,V");
	nmea_fill_update(&fill, gga, gl);
	assert(nmea_fused_pair(gga, &gl, rmc, &rl, CAP, 1.99999999999, 2.5, 0.0f, 359.999f, false, &fill));
	expect(body_of(gga, gl), "GPGGA,000000.00,0200.0000000,N,00230.0000000,E,2,08,1.00,1.0,M,0.0,M,,");
	expect(body_of(rmc, rl), "GPRMC,000000.00,A,0200.0000000,N,00230.0000000,E,0.000,0.00,010126,,,D,V");

	/* cannot rewrite: no date yet, no fix seen yet, not a GGA/RMC pair -> untouched */
	nmea_fill_t empty = { 0 };
	uint8_t before[CAP];
	gl = sentence(gga, "GNGGA,142302.40,,,,,0,00,99.99,,,,,,");
	rl = sentence(rmc, "GNRMC,142302.40,V,,,,,,,,,,N,V");
	memcpy(before, rmc, rl);
	assert(!nmea_fused_pair(gga, &gl, rmc, &rl, CAP, lat, lon, 1, 1, true, &fill));
	assert(!memcmp(before, rmc, rl));
	rl = sentence(rmc, "GNRMC,142302.40,V,,,,,,,251126,,,N,V");
	assert(!nmea_fused_pair(gga, &gl, rmc, &rl, CAP, lat, lon, 1, 1, true, &empty));
	gl = sentence(gga, "GNGSA,A,3,,,,,,,,,,,,,1.0,0.8,0.6,1");
	assert(!nmea_fused_pair(gga, &gl, rmc, &rl, CAP, lat, lon, 1, 1, false, &fill));
	(void)nmea_gga_tod_ms(gga, gl); /* a GSA: any value, must not crash */
	gl = sentence(gga, "GNGGA,,,,,,0,00,99.99,,,,,,");
	assert(nmea_gga_tod_ms(gga, gl) == -1);

	/* too long for the buffer: refused, not truncated */
	gl = sentence(gga, "GNGGA,142301.30,2608.12000,S,05240.54000,W,1,12,0.78,812.3,M,1.2,M,,");
	rl = sentence(rmc, "GNRMC,142301.30,A,2608.12000,S,05240.54000,W,0.012,,251126,,,A,V");
	assert(!nmea_fused_pair(gga, &gl, rmc, &rl, 40, lat, lon, 1, 1, false, &fill));

	puts("nmea_fused_host_test: ok");
	return 0;
}
