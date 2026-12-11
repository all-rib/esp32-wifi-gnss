#include "nmea_fused.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define NMEA_FIELDS 24
#define NMEA_BODY_MAX 160

/* Splits "$...*hh\r\n" into fields (pointers into buf); returns the count, 0 if malformed. */
static int nmea_split(const uint8_t *s, uint16_t len, char *buf, size_t cap, char **f)
{
	if (len < 8 || s[0] != '$') {
		return 0;
	}
	const uint8_t *star = memchr(s, '*', len);
	if (!star || (size_t)(star - s) >= cap) {
		return 0;
	}
	const size_t body = (size_t)(star - s - 1);
	memcpy(buf, s + 1, body);
	buf[body] = '\0';
	int n = 0;
	char *p = buf;
	f[n++] = p;
	while ((p = strchr(p, ',')) && n < NMEA_FIELDS) {
		*p++ = '\0';
		f[n++] = p;
	}
	return n;
}

/* Joins fields into "$body*hh\r\n"; returns false if it does not fit cap. */
static bool nmea_join(char **f, int n, uint8_t *out, uint16_t *out_len, size_t cap)
{
	char body[NMEA_BODY_MAX];
	size_t len = 0;
	for (int i = 0; i < n; i++) {
		const int w = snprintf(body + len, sizeof body - len, i ? ",%s" : "%s", f[i]);
		if (w < 0 || (size_t)w >= sizeof body - len) {
			return false;
		}
		len += (size_t)w;
	}
	uint8_t cs = 0;
	for (size_t i = 0; i < len; i++) {
		cs ^= (uint8_t)body[i];
	}
	char tmp[NMEA_BODY_MAX + 8];
	const int w = snprintf(tmp, sizeof tmp, "$%s*%02X\r\n", body, cs);
	if (w < 0 || (size_t)w >= sizeof tmp || (size_t)w > cap) {
		return false;
	}
	memcpy(out, tmp, (size_t)w);
	*out_len = (uint16_t)w;
	return true;
}

/* deg -> "ddmm.mmmmm" (lat, 2 degree digits) or "dddmm.mmmmm" (lon), and the hemisphere letter. */
static void nmea_coord(double deg, int deg_digits, int decimals, char *out, size_t cap, char *hemi, char pos,
		       char neg)
{
	static const double scales[] = { 1, 10, 100, 1e3, 1e4, 1e5, 1e6, 1e7 };
	*hemi = deg < 0 ? neg : pos;
	deg = fabs(deg);
	int d = (int)deg;
	double m = (deg - d) * 60;
	const double scale = scales[decimals];
	m = round(m * scale) / scale;
	if (m >= 60) {
		m -= 60;
		d++;
	}
	snprintf(out, cap, "%0*d%0*.*f", deg_digits, d, decimals + 3, decimals, m);
}

/* Decimals of a coordinate field (2-7), def if it has none. */
static int decimals_of(const char *field, int def)
{
	const char *dot = strchr(field, '.');
	if (!dot) {
		return def;
	}
	const int n = (int)strlen(dot + 1);
	return n < 2 ? 2 : n > 7 ? 7 : n;
}

static bool is_type(char **f, int n, const char *type)
{
	return n > 0 && strlen(f[0]) == 5 && !strcmp(f[0] + 2, type);
}

static bool gga_has_fix(char **f, int n)
{
	return n > 6 && f[6][0] >= '1' && f[6][0] <= '8' && f[6][1] == '\0';
}

void nmea_fill_update(nmea_fill_t *fill, const uint8_t *gga, uint16_t len)
{
	char b[NMEA_BODY_MAX], *f[NMEA_FIELDS];
	const int n = nmea_split(gga, len, b, sizeof b, f);
	if (n < 13 || !is_type(f, n, "GGA") || !gga_has_fix(f, n) || !f[8][0]) {
		return;
	}
	snprintf(fill->hdop, sizeof fill->hdop, "%s", f[8]);
	snprintf(fill->alt, sizeof fill->alt, "%s", f[9]);
	snprintf(fill->geoid, sizeof fill->geoid, "%s", f[11]);
	fill->decimals = decimals_of(f[2], 5);
	fill->valid = true;
}

int32_t nmea_gga_tod_ms(const uint8_t *gga, uint16_t len)
{
	char b[NMEA_BODY_MAX], *f[NMEA_FIELDS];
	const int n = nmea_split(gga, len, b, sizeof b, f);
	if (n < 2 || strlen(f[1]) < 6) {
		return -1;
	}
	const char *t = f[1];
	for (int i = 0; i < 6; i++) {
		if (t[i] < '0' || t[i] > '9') {
			return -1;
		}
	}
	const int h = (t[0] - '0') * 10 + (t[1] - '0'), m = (t[2] - '0') * 10 + (t[3] - '0'),
		  s = (t[4] - '0') * 10 + (t[5] - '0');
	const double frac = t[6] == '.' ? atof(t + 6) : 0;
	return (int32_t)lround(((h * 60 + m) * 60 + s + frac) * 100) * 10;
}

bool nmea_fused_pair(uint8_t *gga, uint16_t *gga_len, uint8_t *rmc, uint16_t *rmc_len, size_t cap, double lat,
		     double lon, float speed_mps, float course_deg, bool estimated, const nmea_fill_t *fill)
{
	char gb[NMEA_BODY_MAX], rb[NMEA_BODY_MAX];
	char *g[NMEA_FIELDS], *r[NMEA_FIELDS];
	const int ng = nmea_split(gga, *gga_len, gb, sizeof gb, g);
	const int nr = nmea_split(rmc, *rmc_len, rb, sizeof rb, r);
	if (ng < 13 || nr < 10 || !is_type(g, ng, "GGA") || !is_type(r, nr, "RMC")) {
		return false;
	}
	const bool fix = gga_has_fix(g, ng);
	if (!g[1][0] || !r[9][0] || (!fix && !fill->valid)) {
		return false; /* no time/date yet, or no fix seen yet to fill a no-fix pair from */
	}
	estimated = estimated || !fix;

	char lat_s[16], lon_s[16], lat_h[2] = "N", lon_h[2] = "E";
	const int dec = fix ? decimals_of(g[2], 5) : fill->decimals;
	nmea_coord(lat, 2, dec, lat_s, sizeof lat_s, &lat_h[0], 'N', 'S');
	nmea_coord(lon, 3, dec, lon_s, sizeof lon_s, &lon_h[0], 'E', 'W');
	char quality[2] = { estimated ? '6' : g[6][0], '\0' };
	char hdop[12], alt[16], geoid[16];
	g[2] = lat_s, g[3] = lat_h, g[4] = lon_s, g[5] = lon_h, g[6] = quality;
	if (!fix) {
		snprintf(hdop, sizeof hdop, "%s", fill->hdop);
		snprintf(alt, sizeof alt, "%s", fill->alt);
		snprintf(geoid, sizeof geoid, "%s", fill->geoid);
		g[8] = hdop, g[9] = alt, g[10] = "M", g[11] = geoid, g[12] = "M";
	}
	char speed[16], course[16];
	snprintf(speed, sizeof speed, "%.3f", speed_mps * 1.943844f);
	float c = fmodf(course_deg, 360.0f);
	c = c < 0 ? c + 360.0f : c;
	snprintf(course, sizeof course, "%.2f", c >= 359.995f ? 0.0f : c); /* never "360.00" */
	r[2] = "A", r[3] = lat_s, r[4] = lat_h, r[5] = lon_s, r[6] = lon_h, r[7] = speed, r[8] = course;
	if (nr > 12) {
		r[12] = estimated ? "E" : (r[12][0] && r[12][0] != 'N' ? r[12] : "A");
	}
	uint8_t g_out[NMEA_BODY_MAX + 8], r_out[NMEA_BODY_MAX + 8];
	uint16_t g_len, r_len;
	if (!nmea_join(g, ng, g_out, &g_len, cap) || !nmea_join(r, nr, r_out, &r_len, cap)) {
		return false;
	}
	memcpy(gga, g_out, g_len);
	*gga_len = g_len;
	memcpy(rmc, r_out, r_len);
	*rmc_len = r_len;
	return true;
}
