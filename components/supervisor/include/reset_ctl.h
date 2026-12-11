#pragma once
/*
 * Reset controller: the crash-loop guard, and the only path to an ESP restart for a health reason.
 *
 * It keeps the reset policy's record (reset_policy.h) in RTC memory, per firmware image: a new
 * image starts from zero, and so does a power-on (RTC memory is lost; nothing is in flash). A panic
 * or watchdog reset keeps RTC memory, so the guard sees every crash boot of a crash loop. At boot it
 * reads why the last boot ended and decides which parts stay off.
 * The AP, HTTP, OTA and /log never depend on those parts, so even a crash loop leaves the antenna
 * reachable for an OTA. Parts that are off get another try after RP_STABLE_S of uptime.
 */
#include <stdbool.h>
#include <stdint.h>

#include "reset_policy.h"

/*
 * At boot, before any part starts. parts: RP_PART_* this build has.
 * Logs one "reset:" line, plus a "safe mode:" line when a part stays off.
 */
void reset_ctl_boot(uint8_t parts);

/* Whether the part may run now: false while it is off after a crash loop, until its retry. */
bool reset_ctl_part_on(uint8_t part);

/*
 * The part's task is running (true) or stopped (false). Kept in RTC memory, which survives a
 * panic, so the next boot knows which parts were running when a crash hit.
 */
void reset_ctl_running(uint8_t part, bool running);

/* Starts parts that were off, for their retry (called from the supervisor task). Set once at boot. */
void reset_ctl_set_starter(void (*start)(uint8_t parts));

/* Once a second, from the supervisor task: marks the boot stable and runs the retries. */
void reset_ctl_tick(uint32_t uptime_s);

/*
 * A silent part asks for an ESP restart (it already restarted itself and gave up). With
 * RP_RESTART_NOW the ESP restarts inside this call and it does not return. Never call it during an
 * OTA.
 */
rp_restart_t reset_ctl_restart(uint8_t part, const char *why);

/* The part worked for RP_STABLE_S: back to normal (see rp_part_ok). */
void reset_ctl_part_ok(uint8_t part);
