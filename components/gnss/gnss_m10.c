/*
 * u-blox M10 configuration table and procedure. See gnss_m10.h.
 *
 * Key IDs, types and scales come from the configuration key reference of the
 * u-blox M10 SPG 5.10 Interface description UBX-21035062 ("IFD"); each key's
 * u-blox name is in the table so it can be looked up there directly.
 * Every write targets the RAM layer only: the module returns to its own saved
 * configuration on power loss and this firmware reapplies the table on boot.
 */

#include <string.h>

#include "gnss_m10.h"

#ifdef ESP_PLATFORM
#include "sdkconfig.h"
#endif

/* Host builds (unit tests) have no sdkconfig.h; mirror the Kconfig defaults. */
#ifndef CONFIG_GNSS_M10_NAV_RATE_HZ
#define CONFIG_GNSS_M10_NAV_RATE_HZ 10
#endif
#ifndef CONFIG_GNSS_M10_DYNMODEL
#define CONFIG_GNSS_M10_DYNMODEL 4
#endif
#ifndef CONFIG_GNSS_M10_MIN_ELEV_DEG
#define CONFIG_GNSS_M10_MIN_ELEV_DEG 10
#endif
#ifndef CONFIG_GNSS_M10_PDOP_MASK_TENTHS
#define CONFIG_GNSS_M10_PDOP_MASK_TENTHS 50
#endif
#ifndef CONFIG_GNSS_M10_PACC_MASK_M
#define CONFIG_GNSS_M10_PACC_MASK_M 10
#endif

#define F GNSS_M10_VALUE_FIXED

/*
 * THE table. Order inside a group does not matter; groups are written in the
 * order output -> baud -> nav -> signal (see gnss_m10_configure()).
 */
static const gnss_m10_setting_t GNSS_M10_SETTINGS[] = {
	/* --- UART1 protocols (CFG-UART1INPROT/OUTPROT) and messages (CFG-MSGOUT) --- */
	{ 0x10730001, 1, GNSS_M10_GROUP_OUTPUT, F, 1, "CFG-UART1INPROT-UBX",
	  "Accept UBX input on UART1; every configuration message needs it." },
	{ 0x10740001, 1, GNSS_M10_GROUP_OUTPUT, F, 1, "CFG-UART1OUTPROT-UBX",
	  "Send UBX output on UART1; acknowledgements and read-backs need it." },
	{ 0x10740002, 1, GNSS_M10_GROUP_OUTPUT, F, 1, "CFG-UART1OUTPROT-NMEA",
	  "Send NMEA on UART1; /stream is built from it." },
	{ 0x209100bb, 1, GNSS_M10_GROUP_OUTPUT, F, 1, "CFG-MSGOUT-NMEA_ID_GGA_UART1",
	  "GGA every epoch: position, fix quality and HDOP for the filter." },
	{ 0x209100ac, 1, GNSS_M10_GROUP_OUTPUT, F, 1, "CFG-MSGOUT-NMEA_ID_RMC_UART1",
	  "RMC every epoch: status, speed and course; paired with GGA." },
	{ 0x209100ca, 1, GNSS_M10_GROUP_OUTPUT, F, 0, "CFG-MSGOUT-NMEA_ID_GLL_UART1",
	  "GLL off: duplicates GGA/RMC and is never published." },
	{ 0x209100c0, 1, GNSS_M10_GROUP_OUTPUT, F, 0, "CFG-MSGOUT-NMEA_ID_GSA_UART1",
	  "GSA off: not published; saves UART bandwidth at 10 Hz." },
	{ 0x209100c5, 1, GNSS_M10_GROUP_OUTPUT, F, 0, "CFG-MSGOUT-NMEA_ID_GSV_UART1",
	  "GSV off: one sentence per 4 satellites per constellation; the largest "
	  "bandwidth consumer and never published." },
	{ 0x209100b1, 1, GNSS_M10_GROUP_OUTPUT, F, 0, "CFG-MSGOUT-NMEA_ID_VTG_UART1",
	  "VTG off: speed/course already come with RMC." },
	{ 0x209100b6, 1, GNSS_M10_GROUP_OUTPUT, F, 0, "CFG-MSGOUT-NMEA_ID_GNS_UART1",
	  "GNS off (written explicitly to override older u-center settings)." },
	{ 0x209100d9, 1, GNSS_M10_GROUP_OUTPUT, F, 0, "CFG-MSGOUT-NMEA_ID_ZDA_UART1",
	  "ZDA off (written explicitly to override older u-center settings)." },
	{ 0x209100d4, 1, GNSS_M10_GROUP_OUTPUT, F, 0, "CFG-MSGOUT-NMEA_ID_GST_UART1",
	  "GST off (written explicitly to override older u-center settings)." },
	{ 0x209100de, 1, GNSS_M10_GROUP_OUTPUT, F, 0, "CFG-MSGOUT-NMEA_ID_GBS_UART1",
	  "GBS off (written explicitly to override older u-center settings)." },
	{ 0x209100cf, 1, GNSS_M10_GROUP_OUTPUT, F, 0, "CFG-MSGOUT-NMEA_ID_GRS_UART1",
	  "GRS off (written explicitly to override older u-center settings)." },
	{ 0x209100a7, 1, GNSS_M10_GROUP_OUTPUT, F, 0, "CFG-MSGOUT-NMEA_ID_DTM_UART1",
	  "DTM off (written explicitly to override older u-center settings)." },
	{ 0x209100e8, 1, GNSS_M10_GROUP_OUTPUT, F, 0, "CFG-MSGOUT-NMEA_ID_VLW_UART1",
	  "VLW off (written explicitly to override older u-center settings)." },
	{ 0x20910007, 1, GNSS_M10_GROUP_OUTPUT, F, 0, "CFG-MSGOUT-UBX_NAV_PVT_UART1",
	  "UBX-NAV-PVT off: drone modules ship with it at 10 Hz (92-byte payload); "
	  "nothing here consumes it." },

	/* --- UART1 baud (CFG-UART1), applied with switch-and-confirm --- */
	{ 0x40520001, 4, GNSS_M10_GROUP_BAUD, F, GNSS_M10_UART_BAUD, "CFG-UART1-BAUDRATE",
	  "115200 baud: GGA+RMC at 10 Hz needs about 1.7 KB/s; 9600 carries 0.96 KB/s." },

	/* --- Navigation rate (CFG-RATE) and navigation filters (CFG-NAVSPG) --- */
	{ 0x30210001, 2, GNSS_M10_GROUP_NAV, F, 1000 / CONFIG_GNSS_M10_NAV_RATE_HZ,
	  "CFG-RATE-MEAS", "Measurement period in ms (100 ms = 10 Hz)." },
	{ 0x30210002, 2, GNSS_M10_GROUP_NAV, F, 1, "CFG-RATE-NAV",
	  "One navigation solution per measurement." },
	{ 0x20110021, 1, GNSS_M10_GROUP_NAV, F, CONFIG_GNSS_M10_DYNMODEL, "CFG-NAVSPG-DYNMODEL",
	  "Dynamic platform model; 4 = automotive (tractor dynamics)." },
	{ 0x20110011, 1, GNSS_M10_GROUP_NAV, F, 3, "CFG-NAVSPG-FIXMODE",
	  "3 = auto 2D/3D (u-blox default), written to override saved settings." },
	{ 0x10110013, 1, GNSS_M10_GROUP_NAV, F, 1, "CFG-NAVSPG-INIFIX3D",
	  "The first fix after start must be 3D, avoiding a poor 2D first fix." },
	{ 0x201100a4, 1, GNSS_M10_GROUP_NAV, F, (uint8_t)CONFIG_GNSS_M10_MIN_ELEV_DEG,
	  "CFG-NAVSPG-INFIL_MINELEV",
	  "Ignore satellites below this elevation (degrees): low, noisy signals." },
	{ 0x301100b1, 2, GNSS_M10_GROUP_NAV, F, CONFIG_GNSS_M10_PDOP_MASK_TENTHS,
	  "CFG-NAVSPG-OUTFIL_PDOP",
	  "PDOP mask x0.1; worse fixes are output as invalid (GGA quality 0)." },
	{ 0x301100b3, 2, GNSS_M10_GROUP_NAV, F, CONFIG_GNSS_M10_PACC_MASK_M,
	  "CFG-NAVSPG-OUTFIL_PACC",
	  "Position accuracy mask in metres; worse fixes are output as invalid." },

	/*
	 * --- Signals (CFG-SIGNAL). Written in ONE message: a signal change
	 * restarts the GNSS engine, and BeiDou B1I cannot run together with B1C
	 * (MAX-M10S integration manual R05 2.1.3.1). ---
	 */
	{ 0x1031001f, 1, GNSS_M10_GROUP_SIGNAL, F, 1, "CFG-SIGNAL-GPS_ENA", "GPS on." },
	{ 0x10310001, 1, GNSS_M10_GROUP_SIGNAL, F, 1, "CFG-SIGNAL-GPS_L1CA_ENA", "GPS L1C/A on." },
	{ 0x10310021, 1, GNSS_M10_GROUP_SIGNAL, F, 1, "CFG-SIGNAL-GAL_ENA", "Galileo on." },
	{ 0x10310007, 1, GNSS_M10_GROUP_SIGNAL, F, 1, "CFG-SIGNAL-GAL_E1_ENA", "Galileo E1 on." },
	{ 0x10310022, 1, GNSS_M10_GROUP_SIGNAL, GNSS_M10_VALUE_BEIDOU, 0, "CFG-SIGNAL-BDS_ENA",
	  "BeiDou on/off: runtime choice (/gnss/config, kept in RAM) or Kconfig default." },
	{ 0x1031000d, 1, GNSS_M10_GROUP_SIGNAL, F, 0, "CFG-SIGNAL-BDS_B1_ENA",
	  "BeiDou B1I off: B1C is used instead (8 Hz class instead of 3 Hz)." },
	{ 0x1031000f, 1, GNSS_M10_GROUP_SIGNAL, F, 1, "CFG-SIGNAL-BDS_B1C_ENA",
	  "BeiDou B1C on (only takes effect while BeiDou is enabled)." },
	{ 0x10310025, 1, GNSS_M10_GROUP_SIGNAL, F, 0, "CFG-SIGNAL-GLO_ENA",
	  "GLONASS off: every extra constellation lowers the maximum rate." },
	{ 0x10310020, 1, GNSS_M10_GROUP_SIGNAL, F, 0, "CFG-SIGNAL-SBAS_ENA",
	  "SBAS off: no SBAS service covers Brazil; foreign SBAS satellites coming "
	  "and going make the position jump." },
	{ 0x10310024, 1, GNSS_M10_GROUP_SIGNAL, F, 1, "CFG-SIGNAL-QZSS_ENA",
	  "QZSS on: u-blox recommends it with GPS against cross-correlation; never "
	  "visible from Brazil, so it costs nothing." },
	{ 0x10310012, 1, GNSS_M10_GROUP_SIGNAL, F, 1, "CFG-SIGNAL-QZSS_L1CA_ENA", "QZSS L1C/A on." },
};

#undef F

#define GNSS_M10_SETTING_COUNT (sizeof(GNSS_M10_SETTINGS) / sizeof(GNSS_M10_SETTINGS[0]))

_Static_assert(GNSS_M10_SETTING_COUNT <= UBX_CFG_MAX_KEYS,
	       "one VALGET must be able to read the whole table");
_Static_assert(GNSS_M10_SETTING_COUNT <= GNSS_M10_MAX_SETTINGS,
	       "raise GNSS_M10_MAX_SETTINGS");

/* IFD: acknowledgements are sent within one second; allow some margin. */
#define ACK_TIMEOUT_MS 1500
/* After a signal change the GNSS engine restarts: wait for the ACK, then 0.5 s+. */
#define SIGNAL_SETTLE_MS 600
/* Wait for NMEA at a new or restored baud rate (one 1 Hz period + margin). */
#define LINK_CONFIRM_MS 1500
#define LINK_CONFIRM_SENTENCES 2
/* Let the module finish its pending ACK at the old baud before switching. */
#define BAUD_SWITCH_DELAY_MS 120

/* Keys the attached module NAKed when read alone: skipped until forgotten. */
static bool s_unsupported[GNSS_M10_SETTING_COUNT];

const gnss_m10_setting_t *gnss_m10_settings(size_t *count)
{
	*count = GNSS_M10_SETTING_COUNT;
	return GNSS_M10_SETTINGS;
}

uint32_t gnss_m10_setting_target(const gnss_m10_setting_t *setting, bool beidou)
{
	return setting->source == GNSS_M10_VALUE_BEIDOU ? (beidou ? 1u : 0u) : setting->value;
}

int gnss_m10_find(const char *name, size_t len)
{
	for (size_t i = 0; i < GNSS_M10_SETTING_COUNT; i++) {
		const char *candidate = GNSS_M10_SETTINGS[i].name;
		if (strlen(candidate) == len && memcmp(candidate, name, len) == 0) {
			return (int)i;
		}
	}
	return -1;
}

bool gnss_m10_value_is_signed(const gnss_m10_setting_t *setting)
{
	return setting->key == 0x201100a4; /* CFG-NAVSPG-INFIL_MINELEV, I1 */
}

/*
 * Allowed ranges (contract v2, "Allowed values"). Kept deliberately narrow:
 * the tablet may only send values that make sense for this antenna.
 */
bool gnss_m10_value_accept(const gnss_m10_setting_t *setting, long value, uint32_t *stored)
{
	static const long BAUDS[] = { 9600, 19200, 38400, 57600, 115200, 230400 };
	bool ok;

	switch (setting->key) {
	case 0x40520001: /* CFG-UART1-BAUDRATE */
		ok = false;
		for (size_t i = 0; i < sizeof(BAUDS) / sizeof(BAUDS[0]); i++) {
			ok = ok || value == BAUDS[i];
		}
		break;
	case 0x30210001: /* CFG-RATE-MEAS, ms; u-blox minimum is 25 */
		ok = value >= 25 && value <= 10000;
		break;
	case 0x30210002: /* CFG-RATE-NAV */
		ok = value >= 1 && value <= 127;
		break;
	case 0x20110021: /* CFG-NAVSPG-DYNMODEL: 0 or 2..12 */
		ok = value == 0 || (value >= 2 && value <= 12);
		break;
	case 0x20110011: /* CFG-NAVSPG-FIXMODE: 1 2D, 2 3D, 3 auto */
		ok = value >= 1 && value <= 3;
		break;
	case 0x201100a4: /* CFG-NAVSPG-INFIL_MINELEV, degrees */
		ok = value >= -90 && value <= 90;
		break;
	case 0x301100b1: /* CFG-NAVSPG-OUTFIL_PDOP, x0.1 */
		ok = value >= 1 && value <= 1000;
		break;
	case 0x301100b3: /* CFG-NAVSPG-OUTFIL_PACC, metres */
		ok = value >= 1 && value <= 10000;
		break;
	default:
		/* L flags (key size code 1): 0/1. CFG-MSGOUT-* rates (U1): 0..255. */
		ok = ((setting->key >> 28) & 0x07) == 0x01 ? (value == 0 || value == 1)
							    : (value >= 0 && value <= 255);
		break;
	}

	if (!ok) {
		return false;
	}

	const size_t size = ubx_cfg_key_value_size(setting->key);
	*stored = size >= 4 ? (uint32_t)value : (uint32_t)value & ((1u << (8 * size)) - 1u);
	return true;
}

long gnss_m10_value_display(const gnss_m10_setting_t *setting, uint32_t stored)
{
	return gnss_m10_value_is_signed(setting) ? (long)(int8_t)(uint8_t)stored : (long)stored;
}

void gnss_m10_forget_module(void)
{
	memset(s_unsupported, 0, sizeof(s_unsupported));
}

const char *gnss_m10_result_name(gnss_m10_result_t result)
{
	switch (result) {
	case GNSS_M10_OK:
		return "ok";
	case GNSS_M10_NO_RESPONSE:
		return "no UBX response";
	case GNSS_M10_FAILED:
		return "write rejected or read-back differs";
	case GNSS_M10_LINK_LOST:
	default:
		return "link lost after baud change";
	}
}

/* Drains frames for ms milliseconds; the io layer keeps NMEA flowing. */
static void m10_sleep(const gnss_m10_io_t *io, uint32_t ms)
{
	ubx_frame_t frame;
	const uint32_t start = io->now_ms(io->ctx);

	while ((uint32_t)(io->now_ms(io->ctx) - start) < ms) {
		const uint32_t elapsed = io->now_ms(io->ctx) - start;
		(void)io->read_frame(io->ctx, &frame, ms - elapsed);
	}
}

/* Returns 1 for ACK, 0 for NAK, -1 for timeout. Unrelated frames are dropped. */
static int m10_wait_ack(const gnss_m10_io_t *io, uint8_t cls, uint8_t id, uint32_t timeout_ms)
{
	ubx_frame_t frame;
	const uint32_t start = io->now_ms(io->ctx);

	while ((uint32_t)(io->now_ms(io->ctx) - start) < timeout_ms) {
		const uint32_t elapsed = io->now_ms(io->ctx) - start;
		bool acked;
		uint8_t acked_cls;
		uint8_t acked_id;

		if (io->read_frame(io->ctx, &frame, timeout_ms - elapsed) &&
		    ubx_parse_ack(&frame, &acked, &acked_cls, &acked_id) &&
		    acked_cls == cls && acked_id == id) {
			return acked ? 1 : 0;
		}
	}

	return -1;
}

/*
 * Reads the RAM value of each listed table index. Returns 1 when the module
 * answered (values[i]/found[i] filled), 0 on NAK (some key unknown), -1 when
 * nothing answered.
 */
static int m10_valget(const gnss_m10_io_t *io, const size_t *indexes, size_t count,
		      uint32_t *values, bool *found)
{
	uint32_t keys[UBX_CFG_MAX_KEYS];
	uint8_t request[UBX_VALGET_MAX_FRAME];
	ubx_frame_t frame;
	bool got_response = false;

	for (size_t i = 0; i < count; i++) {
		keys[i] = GNSS_M10_SETTINGS[indexes[i]].key;
		found[i] = false;
	}

	const size_t len = ubx_build_valget(request, sizeof(request), UBX_LAYER_RAM, 0, keys, count);
	if (len == 0 || !io->write(io->ctx, request, len)) {
		return -1;
	}

	const uint32_t start = io->now_ms(io->ctx);
	while ((uint32_t)(io->now_ms(io->ctx) - start) < ACK_TIMEOUT_MS) {
		const uint32_t elapsed = io->now_ms(io->ctx) - start;
		uint8_t layer;
		ubx_cfgdata_iter_t iter;
		bool acked;
		uint8_t acked_cls;
		uint8_t acked_id;

		if (!io->read_frame(io->ctx, &frame, ACK_TIMEOUT_MS - elapsed)) {
			continue;
		}

		if (ubx_valget_response_begin(&frame, &layer, &iter) && layer == UBX_LAYER_RAM) {
			uint32_t key;
			uint64_t value;

			while (ubx_cfgdata_next(&iter, &key, &value) == 1) {
				for (size_t i = 0; i < count; i++) {
					if (keys[i] == key) {
						values[i] = (uint32_t)value;
						found[i] = true;
					}
				}
			}
			got_response = true;
			continue;
		}

		/* A VALGET response is followed by ACK-ACK; an unknown key yields only NAK. */
		if (ubx_parse_ack(&frame, &acked, &acked_cls, &acked_id) &&
		    acked_cls == UBX_CLASS_CFG && acked_id == UBX_ID_CFG_VALGET) {
			if (!acked) {
				return 0;
			}
			if (got_response) {
				return 1;
			}
		}
	}

	/* A response whose ACK was lost is still a valid read. */
	return got_response ? 1 : -1;
}

/* Returns 1 for ACK, 0 for NAK, -1 for timeout. */
static int m10_valset(const gnss_m10_io_t *io, const ubx_cfg_item_t *items, size_t count)
{
	uint8_t frame[UBX_VALSET_MAX_FRAME];
	const size_t len = ubx_build_valset_ram(frame, sizeof(frame), items, count);

	if (len == 0 || !io->write(io->ctx, frame, len)) {
		return -1;
	}

	return m10_wait_ack(io, UBX_CLASS_CFG, UBX_ID_CFG_VALSET, ACK_TIMEOUT_MS);
}

/* Collects the supported table indexes, optionally limited to one group. */
static size_t m10_supported_indexes(size_t *indexes, int group)
{
	size_t count = 0;

	for (size_t i = 0; i < GNSS_M10_SETTING_COUNT; i++) {
		if (!s_unsupported[i] && (group < 0 || GNSS_M10_SETTINGS[i].group == group)) {
			indexes[count++] = i;
		}
	}

	return count;
}

/*
 * Reads every supported key. On a NAK, finds the keys this firmware version
 * does not know by reading them one at a time, marks them unsupported, and
 * retries. Returns 1, 0 (still NAK) or -1 (no answer).
 */
static int m10_read_all(const gnss_m10_io_t *io, size_t *indexes, size_t *count,
			uint32_t *values, bool *found, gnss_m10_report_t *report)
{
	*count = m10_supported_indexes(indexes, -1);
	int result = m10_valget(io, indexes, *count, values, found);
	if (result != 0) {
		return result;
	}

	for (size_t i = 0; i < *count; i++) {
		uint32_t value;
		bool one_found;
		const int single = m10_valget(io, &indexes[i], 1, &value, &one_found);
		if (single == 0) {
			s_unsupported[indexes[i]] = true;
			report->keys_unsupported++;
		} else if (single < 0) {
			return -1;
		}
	}

	*count = m10_supported_indexes(indexes, -1);
	return m10_valget(io, indexes, *count, values, found);
}

/* Waits until at least LINK_CONFIRM_SENTENCES new NMEA sentences arrived. */
static bool m10_link_alive(const gnss_m10_io_t *io)
{
	const uint32_t before = io->nmea_sentences(io->ctx);
	const uint32_t start = io->now_ms(io->ctx);

	while ((uint32_t)(io->now_ms(io->ctx) - start) < LINK_CONFIRM_MS) {
		m10_sleep(io, 50);
		if ((uint32_t)(io->nmea_sentences(io->ctx) - before) >= LINK_CONFIRM_SENTENCES) {
			return true;
		}
	}

	return false;
}

/*
 * Moves the module and the ESP to GNSS_M10_UART_BAUD. The ACK of a baud change
 * can be lost (it may be sent at either rate), so success is decided by NMEA
 * plus a VALGET read-back at the new rate, never by the ACK.
 */
static gnss_m10_result_t m10_change_baud(const gnss_m10_io_t *io, size_t baud_index,
					 gnss_m10_report_t *report)
{
	const uint32_t old_baud = io->get_baud(io->ctx);
	const ubx_cfg_item_t item = { .key = GNSS_M10_SETTINGS[baud_index].key,
				      .value = GNSS_M10_UART_BAUD };
	uint8_t frame[UBX_VALSET_MAX_FRAME];
	const size_t len = ubx_build_valset_ram(frame, sizeof(frame), &item, 1);

	if (len == 0 || !io->write(io->ctx, frame, len)) {
		report->baud_change_failed = true;
		return GNSS_M10_FAILED;
	}

	(void)m10_wait_ack(io, UBX_CLASS_CFG, UBX_ID_CFG_VALSET, BAUD_SWITCH_DELAY_MS);
	io->set_baud(io->ctx, GNSS_M10_UART_BAUD);

	if (m10_link_alive(io)) {
		uint32_t value = 0;
		bool found = false;
		if (m10_valget(io, &baud_index, 1, &value, &found) == 1 && found &&
		    value == GNSS_M10_UART_BAUD) {
			report->baud_changed = true;
			return GNSS_M10_OK;
		}
	}

	/* The module ignored the change (or it was lost): go back and check. */
	io->set_baud(io->ctx, old_baud);
	report->baud_change_failed = true;
	return m10_link_alive(io) ? GNSS_M10_FAILED : GNSS_M10_LINK_LOST;
}

/* Writes the listed differing items of one group. Returns 1, 0 (NAK), -1. */
static int m10_write_items(const gnss_m10_io_t *io, const ubx_cfg_item_t *items, size_t count,
			   gnss_m10_report_t *report)
{
	if (count == 0) {
		return 1;
	}

	const int result = m10_valset(io, items, count);
	if (result == 1) {
		report->keys_written += (uint16_t)count;
	}
	return result;
}

/* Copies one read into report->state/value; unread keys stay UNKNOWN. */
static void m10_record(gnss_m10_report_t *report, const size_t *indexes, size_t count,
		       const uint32_t *values, const bool *found)
{
	for (size_t i = 0; i < GNSS_M10_SETTING_COUNT; i++) {
		report->state[i] = s_unsupported[i] ? GNSS_M10_KEY_UNSUPPORTED : GNSS_M10_KEY_UNKNOWN;
	}
	for (size_t i = 0; i < count; i++) {
		if (found[i]) {
			report->state[indexes[i]] = GNSS_M10_KEY_VALUE;
			report->value[indexes[i]] = values[i];
		}
	}
}

void gnss_m10_read(const gnss_m10_io_t *io, gnss_m10_report_t *report)
{
	size_t indexes[GNSS_M10_SETTING_COUNT];
	uint32_t values[GNSS_M10_SETTING_COUNT];
	bool found[GNSS_M10_SETTING_COUNT];
	size_t count = 0;

	memset(report, 0, sizeof(*report));
	report->keys_total = (uint16_t)GNSS_M10_SETTING_COUNT;

	const int read = m10_read_all(io, indexes, &count, values, found, report);
	if (read < 0) {
		report->result = GNSS_M10_NO_RESPONSE;
		return;
	}
	if (read == 0) {
		report->result = GNSS_M10_FAILED;
		return;
	}

	m10_record(report, indexes, count, values, found);
	for (size_t i = 0; i < count; i++) {
		if (GNSS_M10_SETTINGS[indexes[i]].key == 0x30210001 && found[i]) {
			report->rate_meas_ms = (uint16_t)values[i];
		} else if (GNSS_M10_SETTINGS[indexes[i]].key == 0x30210002 && found[i]) {
			report->rate_nav = (uint16_t)values[i];
		}
	}
	report->result = GNSS_M10_OK;
}

void gnss_m10_configure(const gnss_m10_io_t *io, const gnss_m10_request_t *request,
			gnss_m10_report_t *report)
{
	size_t indexes[GNSS_M10_SETTING_COUNT];
	uint32_t values[GNSS_M10_SETTING_COUNT];
	bool found[GNSS_M10_SETTING_COUNT];
	size_t count = 0;

	memset(report, 0, sizeof(*report));
	report->keys_total = (uint16_t)GNSS_M10_SETTING_COUNT;

	int read = m10_read_all(io, indexes, &count, values, found, report);
	if (read < 0) {
		/*
		 * Silence can mean UBX output was disabled by an earlier u-center
		 * session. Re-enable UBX in/out on UART1 blindly (RAM only, both are
		 * u-blox defaults) and ask once more before giving up.
		 */
		const ubx_cfg_item_t enable_ubx[] = {
			{ .key = 0x10730001, .value = 1 },
			{ .key = 0x10740001, .value = 1 },
		};
		uint8_t frame[UBX_VALSET_MAX_FRAME];
		const size_t len = ubx_build_valset_ram(frame, sizeof(frame), enable_ubx, 2);
		if (len > 0 && io->write(io->ctx, frame, len)) {
			m10_sleep(io, 200);
		}
		read = m10_read_all(io, indexes, &count, values, found, report);
	}

	if (read < 0) {
		report->result = GNSS_M10_NO_RESPONSE;
		return;
	}
	if (read == 0) {
		report->result = GNSS_M10_FAILED;
		return;
	}
	m10_record(report, indexes, count, values, found);

	/* Collect what differs, per group, in write order. */
	ubx_cfg_item_t output_items[GNSS_M10_SETTING_COUNT];
	ubx_cfg_item_t nav_items[GNSS_M10_SETTING_COUNT];
	ubx_cfg_item_t signal_items[GNSS_M10_SETTING_COUNT];
	size_t output_count = 0;
	size_t nav_count = 0;
	size_t signal_count = 0;
	bool signals_differ = false;
	bool baud_differs = false;
	size_t baud_index = 0;

	for (size_t i = 0; i < count; i++) {
		const gnss_m10_setting_t *setting = &GNSS_M10_SETTINGS[indexes[i]];
		const uint32_t target = request->desired[indexes[i]];
		const bool differs = !found[i] || values[i] != target;
		const ubx_cfg_item_t item = { .key = setting->key, .value = target };

		if (differs) {
			report->keys_differing++;
		}

		switch (setting->group) {
		case GNSS_M10_GROUP_OUTPUT:
			if (differs) {
				output_items[output_count++] = item;
			}
			break;
		case GNSS_M10_GROUP_BAUD:
			baud_differs = differs;
			baud_index = indexes[i];
			break;
		case GNSS_M10_GROUP_NAV:
			if (differs) {
				nav_items[nav_count++] = item;
			}
			break;
		case GNSS_M10_GROUP_SIGNAL:
		default:
			/* All signal keys go out together in one message. */
			signal_items[signal_count++] = item;
			signals_differ = signals_differ || differs;
			break;
		}
	}

	/* 1. Output first: fewer messages leave room for the ACKs that follow. */
	int written = m10_write_items(io, output_items, output_count, report);
	if (written < 1) {
		report->result = GNSS_M10_FAILED;
		return;
	}

	/* 2. Baud, verified by NMEA and read-back rather than by its ACK. */
	if (baud_differs && request->allow_baud_change) {
		const gnss_m10_result_t baud = m10_change_baud(io, baud_index, report);
		if (baud == GNSS_M10_LINK_LOST) {
			report->result = GNSS_M10_LINK_LOST;
			return;
		}
	}

	/* 3. Navigation rate and filters. */
	written = m10_write_items(io, nav_items, nav_count, report);
	if (written < 1) {
		report->result = GNSS_M10_FAILED;
		return;
	}

	/* 4. Signals last: this restarts the GNSS engine. */
	if (signals_differ) {
		written = m10_write_items(io, signal_items, signal_count, report);
		if (written < 1) {
			report->result = GNSS_M10_FAILED;
			return;
		}
		report->signals_written = true;
		m10_sleep(io, SIGNAL_SETTLE_MS);
	}

	/* 5. Verify everything from RAM. */
	if (m10_valget(io, indexes, count, values, found) != 1) {
		report->result = GNSS_M10_FAILED;
		return;
	}
	m10_record(report, indexes, count, values, found);

	report->result = GNSS_M10_OK;
	for (size_t i = 0; i < count; i++) {
		const gnss_m10_setting_t *setting = &GNSS_M10_SETTINGS[indexes[i]];
		const uint32_t target = request->desired[indexes[i]];

		if (setting->key == 0x30210001 && found[i]) {
			report->rate_meas_ms = (uint16_t)values[i];
		} else if (setting->key == 0x30210002 && found[i]) {
			report->rate_nav = (uint16_t)values[i];
		}

		/* A baud that was not (or could not be) changed is reported, not a mismatch. */
		if (setting->group == GNSS_M10_GROUP_BAUD &&
		    (report->baud_change_failed || !request->allow_baud_change)) {
			continue;
		}
		if (!found[i] || values[i] != target) {
			report->result = GNSS_M10_FAILED;
		}
	}
}
