/* imu.mount payload: see mount_payload.h. */
#include "mount_payload.h"

#include <math.h>
#include <string.h>

#define TOL 1e-3f

static void put_f32(uint8_t *p, float v)
{
	uint32_t u;
	memcpy(&u, &v, 4);
	for (int i = 0; i < 4; i++) {
		p[i] = (uint8_t)(u >> (8 * i));
	}
}

static float get_f32(const uint8_t *p)
{
	const uint32_t u = (uint32_t)p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24;
	float v;
	memcpy(&v, &u, 4);
	return v;
}

void mount_payload_encode(const float rows[9], uint8_t out[MOUNT_PAYLOAD_LEN])
{
	out[0] = MOUNT_PAYLOAD_VERSION;
	for (int i = 0; i < 9; i++) {
		put_f32(out + 1 + 4 * i, rows[i]);
	}
}

static float dot(const float *a, const float *b)
{
	return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}

bool mount_payload_decode(const uint8_t *p, size_t len, float rows[9])
{
	if (!p || len != MOUNT_PAYLOAD_LEN || p[0] != MOUNT_PAYLOAD_VERSION) {
		return false;
	}
	float r[9];
	for (int i = 0; i < 9; i++) {
		r[i] = get_f32(p + 1 + 4 * i);
		if (!isfinite(r[i])) {
			return false;
		}
	}
	for (int i = 0; i < 3; i++) {
		if (fabsf(dot(r + 3 * i, r + 3 * i) - 1) > TOL) {
			return false;
		}
		for (int j = i + 1; j < 3; j++) {
			if (fabsf(dot(r + 3 * i, r + 3 * j)) > TOL) {
				return false;
			}
		}
	}
	/* right-handed: (forward x left) . up = +1 */
	const float c[3] = { r[1] * r[5] - r[2] * r[4], r[2] * r[3] - r[0] * r[5], r[0] * r[4] - r[1] * r[3] };
	if (dot(c, r + 6) < 1 - TOL) {
		return false;
	}
	memcpy(rows, r, sizeof r);
	return true;
}
