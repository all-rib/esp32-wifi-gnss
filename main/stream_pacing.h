#pragma once

/*
 * Send pacing for one /stream client. Plain C, so tools/test runs it on the host.
 *
 * A publication goes out only once the tablet has acknowledged everything sent
 * before it. While the link stalls, newer publications replace the waiting one
 * instead of piling up in the TCP send buffer (5.7 KB, about half a minute of
 * positions), so a stall delivers at most the one position already in flight
 * and then the newest. A backlog that does not drain within `close_after` means
 * the link is no longer useful: the caller closes the connection and the tablet
 * reconnects on a clean socket.
 *
 * Times are in any monotonic unit (the firmware passes FreeRTOS ticks); the
 * unsigned subtraction survives a counter wrap.
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

typedef enum {
	STREAM_PACING_SEND,
	STREAM_PACING_WAIT,
	STREAM_PACING_CLOSE,
} stream_pacing_action_t;

typedef struct {
	bool waiting;
	uint32_t waiting_since;
} stream_pacing_t;

static inline stream_pacing_action_t stream_pacing_decide(stream_pacing_t *pacing,
							     size_t unacked_bytes,
							     uint32_t now,
							     uint32_t close_after)
{
	if (unacked_bytes == 0) {
		pacing->waiting = false;
		return STREAM_PACING_SEND;
	}

	if (!pacing->waiting) {
		pacing->waiting = true;
		pacing->waiting_since = now;
	}

	return (uint32_t)(now - pacing->waiting_since) >= close_after ? STREAM_PACING_CLOSE
									: STREAM_PACING_WAIT;
}
