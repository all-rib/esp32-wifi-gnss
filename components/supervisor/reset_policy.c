/* Reset policy: see reset_policy.h. Plain C, no ESP-IDF. */
#include "reset_policy.h"

#include <string.h>

#include "rtc_seal.h"

RTC_SEAL_LAYOUT(rp_rtc_t);
_Static_assert(sizeof(rp_rtc_t) == 32, "rp_rtc_t has no padding");

static int part_index(uint8_t part)
{
	for (int i = 0; i < (int)RP_PARTS; i++) {
		if (part == (uint8_t)(1u << i)) {
			return i;
		}
	}
	return -1;
}

bool rp_boot(rp_record_t *r, rp_boot_t boot, bool last_stable, uint8_t running, uint8_t parts)
{
	if (boot != RP_BOOT_CRASH || last_stable) {
		/* Only a crash before RP_STABLE_S counts. Power-on, restarts, deep sleep and supply dips
		 * leave the record as it is; a later crash was preceded by a full window for an OTA. */
		return false;
	}
	if (r->crash_boots < 255) {
		r->crash_boots++;
	}
	if (r->crash_boots >= RP_CRASH_LIMIT) {
		/* The fusion first, when it was running: the GNSS stream then works as without it. */
		const uint8_t imu_first = RP_PART_IMU & parts & running & (uint8_t)~r->off;
		r->off |= imu_first ? imu_first : parts;
		r->crash_boots = 0;
	}
	return true;
}

uint8_t rp_stable(rp_record_t *r, bool *changed)
{
	*changed = r->crash_boots != 0;
	r->crash_boots = 0;
	return r->off;
}

rp_restart_t rp_restart(rp_record_t *r, uint8_t part, uint32_t uptime_s)
{
	const int i = part_index(part);
	if (i < 0 || (r->given_up & part)) {
		return RP_RESTART_GIVE_UP;
	}
	if (r->restarts[i] >= RP_RESTART_LIMIT) {
		r->given_up |= part;
		return RP_RESTART_GIVE_UP;
	}
	if (uptime_s < RP_STABLE_S) {
		return RP_RESTART_LATER;
	}
	r->restarts[i]++;
	return RP_RESTART_NOW;
}

bool rp_part_ok(rp_record_t *r, uint8_t part)
{
	const int i = part_index(part);
	if (i < 0) {
		return false;
	}
	const bool changed = (r->off & part) || (r->given_up & part) || r->restarts[i] != 0;
	r->off &= (uint8_t)~part;
	r->given_up &= (uint8_t)~part;
	r->restarts[i] = 0;
	return changed;
}

const char *rp_parts_name(uint8_t parts)
{
	switch (parts & (RP_PART_IMU | RP_PART_GNSS)) {
	case RP_PART_IMU:
		return "imu";
	case RP_PART_GNSS:
		return "gnss";
	case RP_PART_IMU | RP_PART_GNSS:
		return "imu+gnss";
	default:
		return "none";
	}
}

const char *rp_boot_name(rp_boot_t boot)
{
	switch (boot) {
	case RP_BOOT_POWER_ON:
		return "power-on";
	case RP_BOOT_RESTART:
		return "restart";
	case RP_BOOT_CRASH:
		return "crash";
	case RP_BOOT_DEEP_SLEEP:
		return "deep-sleep";
	case RP_BOOT_BROWNOUT:
		return "brownout";
	}
	return "?";
}

bool rp_rtc_boot(rp_rtc_t *rtc, const char *elf, rp_boot_t boot, uint8_t parts, rp_record_t *rec,
		 bool *last_stable, uint8_t *running)
{
	const bool kept = rtc_sealed(rtc, sizeof *rtc, RP_RTC_MAGIC) && !strncmp(rtc->elf, elf, RP_ELF_LEN);
	memset(rec, 0, sizeof *rec);
	*last_stable = false;
	*running = 0;
	if (kept) {
		*rec = rtc->rec;
		*last_stable = rtc->stable != 0;
		*running = rtc->running;
	}
	rp_boot(rec, boot, *last_stable, *running, parts);

	memset(rtc, 0, sizeof *rtc);
	for (size_t i = 0; i + 1 < RP_ELF_LEN && elf[i]; i++) {
		rtc->elf[i] = elf[i];
	}
	rtc->rec = *rec;
	rtc_seal(rtc, sizeof *rtc, RP_RTC_MAGIC);
	return kept;
}

void rp_rtc_put(rp_rtc_t *rtc, const rp_record_t *rec)
{
	rtc->rec = *rec;
	rtc_seal(rtc, sizeof *rtc, RP_RTC_MAGIC);
}

void rp_rtc_running(rp_rtc_t *rtc, uint8_t part, bool running)
{
	if (running) {
		rtc->running |= part;
	} else {
		rtc->running &= (uint8_t)~part;
	}
	rtc_seal(rtc, sizeof *rtc, RP_RTC_MAGIC);
}

void rp_rtc_stable(rp_rtc_t *rtc)
{
	rtc->stable = 1;
	rtc_seal(rtc, sizeof *rtc, RP_RTC_MAGIC);
}
