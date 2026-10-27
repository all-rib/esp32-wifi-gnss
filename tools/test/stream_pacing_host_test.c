/* Host test for main/stream_pacing.h: send, wait, close and counter wrap. */
#include <assert.h>
#include <stdio.h>

#include "stream_pacing.h"

int main(void)
{
	stream_pacing_t pacing = { 0 };

	/* Everything acknowledged: send, and stay out of the waiting state. */
	assert(stream_pacing_decide(&pacing, 0, 100, 400) == STREAM_PACING_SEND);
	assert(!pacing.waiting);

	/* Previous chunk still unacknowledged: wait, timed from the first sighting. */
	assert(stream_pacing_decide(&pacing, 170, 200, 400) == STREAM_PACING_WAIT);
	assert(stream_pacing_decide(&pacing, 170, 599, 400) == STREAM_PACING_WAIT);
	assert(pacing.waiting_since == 200);

	/* The backlog drains: send, and the next wait starts its own clock. */
	assert(stream_pacing_decide(&pacing, 0, 650, 400) == STREAM_PACING_SEND);
	assert(stream_pacing_decide(&pacing, 340, 700, 400) == STREAM_PACING_WAIT);
	assert(stream_pacing_decide(&pacing, 340, 1099, 400) == STREAM_PACING_WAIT);
	assert(stream_pacing_decide(&pacing, 340, 1100, 400) == STREAM_PACING_CLOSE);

	/* A wait that spans the tick counter wrapping. */
	pacing = (stream_pacing_t){ 0 };
	assert(stream_pacing_decide(&pacing, 1, 0xFFFFFF00u, 400) == STREAM_PACING_WAIT);
	assert(stream_pacing_decide(&pacing, 1, 0x00000080u, 400) == STREAM_PACING_WAIT);
	assert(stream_pacing_decide(&pacing, 1, 0x00000090u, 400) == STREAM_PACING_CLOSE);

	puts("stream pacing host tests passed");
	return 0;
}
