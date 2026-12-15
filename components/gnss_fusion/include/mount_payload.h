#pragma once
/*
 * The `imu.mount` payload of /keep (docs/antenna-state-contract.md): 1 byte version (1) + 9 float32
 * little-endian, the mount rows forward/left/up in board axes. Plain C (host-tested).
 */
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define MOUNT_PAYLOAD_LEN 37
#define MOUNT_PAYLOAD_VERSION 1

void mount_payload_encode(const float rows[9], uint8_t out[MOUNT_PAYLOAD_LEN]);

/*
 * True when p is a mount this firmware can use: the size and version above, and rows that form a
 * rotation (finite, unit rows at right angles, right-handed, within 1e-3). Fills rows only then.
 */
bool mount_payload_decode(const uint8_t *p, size_t len, float rows[9]);
