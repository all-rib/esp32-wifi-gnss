/* Host test for main/relay_proto.h: datagram checks, seq, watchdog, OTA hold, board replies. */
#include <assert.h>
#include <stdio.h>
#include <string.h>

#include "relay_proto.h"

static relay_accept_t send_command(relay_state_t *state, uint8_t seq, uint8_t mask, uint32_t now)
{
	uint8_t datagram[RELAY_COMMAND_LEN];

	relay_build_command(seq, mask, datagram);
	return relay_accept_command(state, datagram, sizeof(datagram), now);
}

int main(void)
{
	relay_state_t state = { 0 };
	uint8_t datagram[RELAY_COMMAND_LEN];
	uint8_t status[RELAY_STATUS_LEN];

	/* Nothing heard yet: the board gets 0x00. */
	assert(relay_output(&state, 0) == 0x00);
	assert(relay_command_expired(&state, 0));

	/* Section 1, then sections 1 and 2: the byte carries the whole mask. */
	assert(send_command(&state, 1, 0x01, 100) == RELAY_ACCEPTED);
	assert(relay_output(&state, 100) == 0x01);
	assert(send_command(&state, 2, 0x03, 150) == RELAY_ACCEPTED);
	assert(relay_output(&state, 150) == 0x03);

	/* A late datagram (older seq) or a repeat does not undo a newer one. */
	assert(send_command(&state, 1, 0x01, 160) == RELAY_STALE);
	assert(send_command(&state, 2, 0x01, 170) == RELAY_STALE);
	assert(relay_output(&state, 170) == 0x03);
	assert(state.stale == 2);

	/* Seq wraps from 255 to 0 as newer. */
	state.seq = 255;
	assert(send_command(&state, 0, 0x07, 200) == RELAY_ACCEPTED);
	assert(relay_output(&state, 200) == 0x07);

	/* Malformed: length, magic, version, bit 7 set, bad check. */
	relay_build_command(1, 0x01, datagram);
	assert(relay_accept_command(&state, datagram, 4, 210) == RELAY_MALFORMED);
	datagram[0] = 'X';
	datagram[4] = relay_xor(datagram, 4);
	assert(relay_accept_command(&state, datagram, sizeof(datagram), 210) == RELAY_MALFORMED);
	relay_build_command(1, 0x01, datagram);
	datagram[1] = 2;
	datagram[4] = relay_xor(datagram, 4);
	assert(relay_accept_command(&state, datagram, sizeof(datagram), 210) == RELAY_MALFORMED);
	relay_build_command(1, 0x01, datagram);
	datagram[3] = 0x81;
	datagram[4] = relay_xor(datagram, 4);
	assert(relay_accept_command(&state, datagram, sizeof(datagram), 210) == RELAY_MALFORMED);
	relay_build_command(1, 0x01, datagram);
	datagram[4] ^= 0x10;
	assert(relay_accept_command(&state, datagram, sizeof(datagram), 210) == RELAY_MALFORMED);
	assert(state.malformed == 5);
	assert(relay_output(&state, 210) == 0x07);

	/* The builder never sets bit 7, whatever it is given. */
	relay_build_command(9, 0xFF, datagram);
	assert(datagram[3] == 0x7F);

	/* Watchdog: one second without a command drops the relays. */
	assert(relay_ms_until_expiry(&state, 700) == 500);
	assert(relay_output(&state, 1199) == 0x07);
	assert(relay_output(&state, 1200) == 0x00);
	assert(relay_ms_until_expiry(&state, 1200) == 0);

	/* After it expired, an app that restarted (seq from 0) is heard again. */
	assert(send_command(&state, 0, 0x02, 1300) == RELAY_ACCEPTED);
	assert(relay_output(&state, 1300) == 0x02);

	/* OTA hold: 0x00 while it lasts, the command comes back after. */
	state.ota_hold = true;
	assert(relay_output(&state, 1310) == 0x00);
	state.ota_hold = false;
	assert(relay_output(&state, 1320) == 0x02);

	/* Board bytes: only 1xxxxxxx is a reply; our own echo (0xxxxxxx) is ignored. */
	assert(!relay_board_byte(&state, 0x02, 1330));
	assert(!state.has_board);
	assert(state.ignored_bytes == 1 && state.last_ignored == 0x02);
	assert(relay_board_byte(&state, 0x82, 1340));
	assert(state.board == 0x02 && relay_board_fresh(&state, 1340));
	assert(relay_board_fresh(&state, 1939));
	assert(!relay_board_fresh(&state, 1940));
	assert(relay_board_age_10ms(&state, 1840) == 50);
	assert(relay_board_age_10ms(&state, 1340 + 2600) == 255);

	/* Status: seq, byte sent now, board mask, flags, age, check. */
	relay_build_status(&state, 1400, status);
	assert(status[0] == RELAY_STATUS_MAGIC && status[1] == RELAY_PROTO_VERSION);
	assert(status[2] == 0 && status[3] == 0x02 && status[4] == 0x02);
	assert(status[5] == RELAY_FLAG_BOARD_FRESH);
	assert(status[6] == 6);
	assert(status[7] == relay_xor(status, 7));

	/* Status of an expired command under an OTA, board gone quiet. */
	state.ota_hold = true;
	relay_build_status(&state, 5000, status);
	assert(status[3] == 0x00);
	assert(status[5] == (RELAY_FLAG_OTA_HOLD | RELAY_FLAG_WATCHDOG));
	assert(status[6] == 255);

	/* A never-seen board reports mask 0, age 255. */
	relay_state_t fresh = { 0 };
	relay_build_status(&fresh, 10, status);
	assert(status[4] == 0 && status[6] == 255 && status[5] == RELAY_FLAG_WATCHDOG);

	/* Times that wrap the 32-bit counter. */
	relay_state_t wrap = { 0 };
	assert(send_command(&wrap, 1, 0x05, 0xFFFFFF00u) == RELAY_ACCEPTED);
	assert(relay_output(&wrap, 0x00000100u) == 0x05);
	assert(relay_output(&wrap, 0xFFFFFF00u + RELAY_WATCHDOG_MS) == 0x00);

	puts("relay proto host tests passed");
	return 0;
}
