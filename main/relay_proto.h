#pragma once

/*
 * Section relay link, the plain C part (tools/test runs it on the host).
 *
 * The tablet says which sections it wants on in a UDP datagram; the antenna
 * passes that mask to the relay board as one RS485 byte and tells the tablet
 * what the board answered. Plan: AgroLine plans/section-relays (UDP link).
 *
 * Tablet -> antenna, RELAY_COMMAND_LEN bytes:
 *   'S', version, seq, mask (bits 0-6 = sections 1-7, bit 7 = 0), XOR of bytes 0-3
 * Antenna -> tablet, RELAY_STATUS_LEN bytes:
 *   'R', version, last accepted seq, byte sent to the board now, board mask
 *   (bits 0-6 of its last reply), flags, board reply age in 10 ms (255 = never
 *   or older than 2.54 s), XOR of bytes 0-6
 *
 * RS485 byte, both ways (Allan, 2026-11-13): 0xxxxxxx = antenna command, which
 * valves we want on; 1xxxxxxx = board reply, which valves it managed to
 * actuate. A received byte with bit 7 = 0 is never taken as a reply, so an echo
 * of our own command cannot look like a valve that switched.
 *
 * Fail-safe: without an accepted command for RELAY_WATCHDOG_MS, or during an
 * OTA, the byte sent is 0x00. Times are milliseconds from any monotonic counter;
 * the unsigned subtraction survives a wrap.
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define RELAY_PROTO_VERSION 1
#define RELAY_COMMAND_MAGIC 0x53 /* 'S' */
#define RELAY_STATUS_MAGIC 0x52	 /* 'R' */
#define RELAY_COMMAND_LEN 5
#define RELAY_STATUS_LEN 8

#define RELAY_SECTION_BITS 0x7F
#define RELAY_REPLY_BIT 0x80

#define RELAY_WATCHDOG_MS 1000u
#define RELAY_BOARD_FRESH_MS 600u

#define RELAY_FLAG_BOARD_FRESH 0x01
#define RELAY_FLAG_OTA_HOLD 0x02
#define RELAY_FLAG_WATCHDOG 0x04

typedef enum {
	RELAY_ACCEPTED,
	RELAY_MALFORMED,
	RELAY_STALE,
} relay_accept_t;

typedef struct {
	bool has_command;
	uint8_t command; /* sections the tablet wants on, bits 0-6 */
	uint8_t seq;	 /* seq of the last accepted command */
	uint32_t command_at;

	bool ota_hold;

	bool has_board;
	uint8_t board; /* bits 0-6 of the board's last reply */
	uint32_t board_at;

	uint32_t accepted;
	uint32_t malformed;
	uint32_t stale;
	uint32_t board_replies;
	uint32_t ignored_bytes;
	uint8_t last_ignored;
} relay_state_t;

static inline uint8_t relay_xor(const uint8_t *data, size_t len)
{
	uint8_t check = 0;

	for (size_t i = 0; i < len; i++) {
		check ^= data[i];
	}
	return check;
}

static inline bool relay_command_expired(const relay_state_t *state, uint32_t now)
{
	return !state->has_command || (uint32_t)(now - state->command_at) >= RELAY_WATCHDOG_MS;
}

/* Milliseconds until the watchdog drops the command; 0 when it already has. */
static inline uint32_t relay_ms_until_expiry(const relay_state_t *state, uint32_t now)
{
	if (relay_command_expired(state, now)) {
		return 0;
	}
	return RELAY_WATCHDOG_MS - (uint32_t)(now - state->command_at);
}

/* The byte for the board now: always a command (bit 7 = 0). */
static inline uint8_t relay_output(const relay_state_t *state, uint32_t now)
{
	if (state->ota_hold || relay_command_expired(state, now)) {
		return 0;
	}
	return state->command & RELAY_SECTION_BITS;
}

static inline void relay_build_command(uint8_t seq, uint8_t mask, uint8_t out[RELAY_COMMAND_LEN])
{
	out[0] = RELAY_COMMAND_MAGIC;
	out[1] = RELAY_PROTO_VERSION;
	out[2] = seq;
	out[3] = mask & RELAY_SECTION_BITS;
	out[4] = relay_xor(out, 4);
}

/*
 * A datagram from the tablet. A seq that is not newer than the last accepted
 * one is a late or repeated datagram - unless the watchdog already dropped the
 * command, so a restarted app (seq from 0 again) is heard after one second.
 */
static inline relay_accept_t relay_accept_command(relay_state_t *state, const uint8_t *data,
						  size_t len, uint32_t now)
{
	if (len != RELAY_COMMAND_LEN || data[0] != RELAY_COMMAND_MAGIC ||
	    data[1] != RELAY_PROTO_VERSION || (data[3] & RELAY_REPLY_BIT) != 0 ||
	    relay_xor(data, 4) != data[4]) {
		state->malformed++;
		return RELAY_MALFORMED;
	}
	if (!relay_command_expired(state, now) && (int8_t)(uint8_t)(data[2] - state->seq) <= 0) {
		state->stale++;
		return RELAY_STALE;
	}
	state->has_command = true;
	state->command = data[3];
	state->seq = data[2];
	state->command_at = now;
	state->accepted++;
	return RELAY_ACCEPTED;
}

/* One byte from the board. Returns true when it was a reply (bit 7 = 1). */
static inline bool relay_board_byte(relay_state_t *state, uint8_t byte, uint32_t now)
{
	if ((byte & RELAY_REPLY_BIT) == 0) {
		state->ignored_bytes++;
		state->last_ignored = byte;
		return false;
	}
	state->has_board = true;
	state->board = byte & RELAY_SECTION_BITS;
	state->board_at = now;
	state->board_replies++;
	return true;
}

static inline bool relay_board_fresh(const relay_state_t *state, uint32_t now)
{
	return state->has_board && (uint32_t)(now - state->board_at) < RELAY_BOARD_FRESH_MS;
}

static inline uint8_t relay_board_age_10ms(const relay_state_t *state, uint32_t now)
{
	if (!state->has_board) {
		return 255;
	}
	const uint32_t age = (uint32_t)(now - state->board_at) / 10u;
	return age >= 255u ? 255 : (uint8_t)age;
}

static inline void relay_build_status(const relay_state_t *state, uint32_t now,
				      uint8_t out[RELAY_STATUS_LEN])
{
	uint8_t flags = 0;

	if (relay_board_fresh(state, now)) {
		flags |= RELAY_FLAG_BOARD_FRESH;
	}
	if (state->ota_hold) {
		flags |= RELAY_FLAG_OTA_HOLD;
	}
	if (relay_command_expired(state, now)) {
		flags |= RELAY_FLAG_WATCHDOG;
	}
	out[0] = RELAY_STATUS_MAGIC;
	out[1] = RELAY_PROTO_VERSION;
	out[2] = state->seq;
	out[3] = relay_output(state, now);
	out[4] = state->has_board ? state->board : 0;
	out[5] = flags;
	out[6] = relay_board_age_10ms(state, now);
	out[7] = relay_xor(out, 7);
}
