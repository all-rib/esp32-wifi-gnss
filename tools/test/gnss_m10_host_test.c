/*
 * Host test for components/gnss/ubx.c, gnss_config_text.c and gnss_m10.c.
 *
 *   make -C tools/test
 *
 * A simulated u-blox receiver answers CFG-VALGET / CFG-VALSET in RAM, so the
 * whole configuration procedure (read, write only what differs, verify) runs
 * without hardware. Checksum vectors come from the MAX-M10S integration
 * manual R05, section 2.1.7.
 */

#include <assert.h>
#include <stdio.h>
#include <string.h>

#include "gnss_config_text.h"
#include "gnss_m10.h"
#include "ubx.h"

static int s_failures;

#define CHECK(cond)                                                                   \
	do {                                                                          \
		if (!(cond)) {                                                        \
			printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);        \
			s_failures++;                                                 \
		}                                                                     \
	} while (0)

/* --- Simulated receiver ---------------------------------------------------- */

#define SIM_MAX_KEYS 64
#define SIM_QUEUE 16

typedef struct {
	uint32_t keys[SIM_MAX_KEYS];
	uint32_t values[SIM_MAX_KEYS];
	size_t count;
	uint32_t unknown_key;     /* NAK any request touching this key. */
	bool silent;              /* Never answer. */
	uint32_t valsets;         /* VALSET messages accepted. */
	uint32_t signal_restarts; /* VALSETs that touched CFG-SIGNAL-*. */
	ubx_frame_t out[SIM_QUEUE];
	size_t out_head;
	size_t out_tail;
	uint32_t now;
	uint32_t baud;
	uint32_t nmea;
} sim_t;

static uint32_t *sim_value(sim_t *sim, uint32_t key)
{
	for (size_t i = 0; i < sim->count; i++) {
		if (sim->keys[i] == key) {
			return &sim->values[i];
		}
	}
	return NULL;
}

static void sim_set(sim_t *sim, uint32_t key, uint32_t value)
{
	uint32_t *slot = sim_value(sim, key);
	if (slot != NULL) {
		*slot = value;
		return;
	}
	sim->keys[sim->count] = key;
	sim->values[sim->count] = value;
	sim->count++;
}

static void sim_emit(sim_t *sim, uint8_t cls, uint8_t id, const uint8_t *payload, uint16_t len)
{
	ubx_frame_t *frame = &sim->out[sim->out_tail++ % SIM_QUEUE];
	frame->cls = cls;
	frame->id = id;
	frame->len = len;
	memcpy(frame->payload, payload, len);
}

static void sim_ack(sim_t *sim, uint8_t id, bool ack)
{
	const uint8_t payload[2] = { UBX_CLASS_CFG, id };
	sim_emit(sim, UBX_CLASS_ACK, ack ? UBX_ID_ACK_ACK : UBX_ID_ACK_NAK, payload, 2);
}

static uint32_t get_le(const uint8_t *p, size_t n)
{
	uint32_t v = 0;
	for (size_t i = 0; i < n; i++) {
		v |= (uint32_t)p[i] << (8 * i);
	}
	return v;
}

static bool sim_write(void *ctx, const uint8_t *data, size_t len)
{
	sim_t *sim = ctx;
	ubx_rx_t rx;
	ubx_rx_init(&rx);

	if (sim->silent) {
		return true;
	}

	for (size_t i = 0; i < len; i++) {
		if (ubx_rx_push(&rx, data[i]) != UBX_RX_FRAME) {
			continue;
		}
		const ubx_frame_t *f = &rx.frame;
		assert(!(f->cls == UBX_CLASS_CFG && f->id == UBX_ID_CFG_OTP_FORBIDDEN));

		if (f->cls == UBX_CLASS_CFG && f->id == UBX_ID_CFG_VALGET) {
			uint8_t resp[4 + SIM_MAX_KEYS * 8];
			size_t off = 4;
			resp[0] = UBX_VALGET_RESPONSE_VERSION;
			resp[1] = f->payload[1];
			resp[2] = 0;
			resp[3] = 0;
			for (size_t k = 4; k + 4 <= f->len; k += 4) {
				const uint32_t key = get_le(f->payload + k, 4);
				const uint32_t *value = sim_value(sim, key);
				if (key == sim->unknown_key || value == NULL) {
					sim_ack(sim, UBX_ID_CFG_VALGET, false);
					goto next;
				}
				const size_t size = ubx_cfg_key_value_size(key);
				for (size_t b = 0; b < 4; b++) {
					resp[off + b] = (uint8_t)(key >> (8 * b));
				}
				for (size_t b = 0; b < size; b++) {
					resp[off + 4 + b] = (uint8_t)(*value >> (8 * b));
				}
				off += 4 + size;
			}
			sim_emit(sim, UBX_CLASS_CFG, UBX_ID_CFG_VALGET, resp, (uint16_t)off);
			sim_ack(sim, UBX_ID_CFG_VALGET, true);
		} else if (f->cls == UBX_CLASS_CFG && f->id == UBX_ID_CFG_VALSET) {
			CHECK(f->payload[1] == UBX_VALSET_LAYER_RAM_BIT); /* RAM only */
			bool signal = false;
			for (size_t off = 4; off + 4 <= f->len;) {
				const uint32_t key = get_le(f->payload + off, 4);
				const size_t size = ubx_cfg_key_value_size(key);
				if (key == sim->unknown_key) {
					sim_ack(sim, UBX_ID_CFG_VALSET, false);
					goto next;
				}
				sim_set(sim, key, get_le(f->payload + off + 4, size));
				signal = signal || (key & 0x0fff0000) == 0x00310000;
				off += 4 + size;
			}
			sim->valsets++;
			sim->signal_restarts += signal ? 1 : 0;
			sim_ack(sim, UBX_ID_CFG_VALSET, true);
		}
next:;
	}
	return true;
}

static bool sim_read_frame(void *ctx, ubx_frame_t *frame, uint32_t timeout_ms)
{
	sim_t *sim = ctx;
	if (sim->out_head == sim->out_tail) {
		sim->now += timeout_ms; /* Nothing pending: the timeout elapses. */
		return false;
	}
	*frame = sim->out[sim->out_head++ % SIM_QUEUE];
	sim->now += 1;
	return true;
}

/* The receiver emits 10 sentences/s; the ESP only decodes them at the same baud. */
static uint32_t sim_nmea(void *ctx)
{
	sim_t *sim = ctx;
	const uint32_t *module_baud = sim_value(sim, 0x40520001);
	if (module_baud != NULL && *module_baud == sim->baud) {
		sim->nmea = sim->now / 100;
	}
	return sim->nmea;
}
static void sim_set_baud(void *ctx, uint32_t baud) { ((sim_t *)ctx)->baud = baud; }
static uint32_t sim_get_baud(void *ctx) { return ((sim_t *)ctx)->baud; }
static uint32_t sim_now(void *ctx) { return ((sim_t *)ctx)->now; }

/* A module as it arrived on the bench: 115200, 10 Hz, all four GNSS, GSV etc. */
static void sim_init_bench_module(sim_t *sim)
{
	size_t count;
	const gnss_m10_setting_t *settings = gnss_m10_settings(&count);

	memset(sim, 0, sizeof(*sim));
	sim->baud = 115200;
	for (size_t i = 0; i < count; i++) {
		sim_set(sim, settings[i].key, 1);
	}
	sim_set(sim, 0x40520001, 115200);  /* baud */
	sim_set(sim, 0x30210001, 100);     /* rate */
	sim_set(sim, 0x20110021, 0);       /* portable */
	sim_set(sim, 0x201100a4, 5);
	sim_set(sim, 0x301100b1, 250);
	sim_set(sim, 0x301100b3, 100);
	sim_set(sim, 0x1031000d, 0);       /* B1I off */
	sim_set(sim, 0x10310025, 1);       /* GLONASS on */
}

static gnss_m10_io_t sim_io(sim_t *sim)
{
	const gnss_m10_io_t io = {
		.ctx = sim, .write = sim_write, .read_frame = sim_read_frame,
		.nmea_sentences = sim_nmea, .set_baud = sim_set_baud,
		.get_baud = sim_get_baud, .now_ms = sim_now,
	};
	return io;
}

/* Firmware defaults, with BeiDou on or off. */
static void defaults(uint32_t *desired, bool beidou)
{
	size_t count;
	const gnss_m10_setting_t *settings = gnss_m10_settings(&count);
	for (size_t i = 0; i < count; i++) {
		desired[i] = gnss_m10_setting_target(&settings[i], beidou);
	}
}

static int index_of(const char *name)
{
	return gnss_m10_find(name, strlen(name));
}

/* --- Tests ------------------------------------------------------------------ */

static void test_checksum_vectors(void)
{
	static const uint8_t ack_otp[] = { 0xB5, 0x62, 0x05, 0x01, 0x02, 0x00, 0x06, 0x41, 0x4F, 0x78 };
	static const uint8_t ack_valget[] = { 0xB5, 0x62, 0x05, 0x01, 0x02, 0x00, 0x06, 0x8B, 0x99, 0xC2 };
	static const uint8_t valget_otp[] = { 0xB5, 0x62, 0x06, 0x8B, 0x14, 0x00, 0x00, 0x04, 0x00, 0x00,
					      0x01, 0x00, 0xA4, 0x40, 0x03, 0x00, 0xA4, 0x40, 0x05, 0x00,
					      0xA4, 0x40, 0x0A, 0x00, 0xA4, 0x40, 0x4C, 0x15 };
	uint8_t out[64];
	const uint8_t ack_payload_otp[] = { 0x06, 0x41 };
	const uint8_t ack_payload_valget[] = { 0x06, 0x8B };
	const uint32_t keys[] = { 0x40A40001, 0x40A40003, 0x40A40005, 0x40A4000A };

	CHECK(ubx_frame_encode(out, sizeof(out), 0x05, 0x01, ack_payload_otp, 2) == sizeof(ack_otp));
	CHECK(memcmp(out, ack_otp, sizeof(ack_otp)) == 0);
	CHECK(ubx_frame_encode(out, sizeof(out), 0x05, 0x01, ack_payload_valget, 2) == sizeof(ack_valget));
	CHECK(memcmp(out, ack_valget, sizeof(ack_valget)) == 0);
	/* Byte-level vector only: the firmware itself only ever reads layer 0. */
	CHECK(ubx_build_valget(out, sizeof(out), 4, 0, keys, 4) == sizeof(valget_otp));
	CHECK(memcmp(out, valget_otp, sizeof(valget_otp)) == 0);
	/* The OTP burn message can never be encoded. */
	CHECK(ubx_frame_encode(out, sizeof(out), 0x06, 0x41, NULL, 0) == 0);
}

static void test_demux_skips_binary(void)
{
	/* NMEA, then a UBX frame whose payload contains '$' and '\n', then NMEA. */
	const uint8_t payload[] = { '$', 'G', '\n', 0x00 };
	uint8_t frame[32];
	const size_t flen = ubx_frame_encode(frame, sizeof(frame), 0x01, 0x07, payload, sizeof(payload));
	uint8_t stream[96];
	size_t n = 0;
	memcpy(stream + n, "$AB\n", 4); n += 4;
	memcpy(stream + n, frame, flen); n += flen;
	memcpy(stream + n, "$CD\n", 4); n += 4;

	ubx_rx_t rx;
	ubx_rx_init(&rx);
	char passed[96];
	size_t p = 0;
	int frames = 0;
	for (size_t i = 0; i < n; i++) {
		const ubx_rx_result_t r = ubx_rx_push(&rx, stream[i]);
		if (r == UBX_RX_PASS) {
			passed[p++] = (char)stream[i];
		} else if (r == UBX_RX_FRAME) {
			frames++;
		}
	}
	passed[p] = '\0';
	CHECK(frames == 1);
	CHECK(strcmp(passed, "$AB\n$CD\n") == 0);
}

static void test_config_text(void)
{
	gnss_beidou_choice_t choice;
	const char *reason;
	char out[GNSS_CONFIG_STATUS_TEXT_MAX];

	CHECK(gnss_config_body_parse("beidou=0", 8, &choice, &reason) && choice == GNSS_BEIDOU_CHOICE_OFF);
	CHECK(gnss_config_body_parse("beidou=1\n", 9, &choice, &reason) && choice == GNSS_BEIDOU_CHOICE_ON);
	CHECK(gnss_config_body_parse("beidou=default\r\n", 16, &choice, &reason) &&
	      choice == GNSS_BEIDOU_CHOICE_DEFAULT);
	CHECK(!gnss_config_body_parse("beidou=2", 8, &choice, &reason));
	CHECK(!gnss_config_body_parse("glonass=1", 9, &choice, &reason));
	CHECK(!gnss_config_body_parse("", 0, &choice, &reason));

	const gnss_config_status_t status = { .beidou = true, .beidou_saved = false, .rate_hz = 10,
					      .fix_hz_tenths = 98, .module = GNSS_MODULE_OK };
	CHECK(gnss_config_status_format(out, sizeof(out), &status) > 0);
	CHECK(strcmp(out, "beidou=1\nbeidou_saved=0\nrate_hz=10\nfix_hz=9.8\nmodule=ok\n") == 0);
}

static void test_configure_bench_module(void)
{
	sim_t sim;
	gnss_m10_report_t report;
	sim_init_bench_module(&sim);
	const gnss_m10_io_t io = sim_io(&sim);
	uint32_t desired[GNSS_M10_MAX_SETTINGS];
	defaults(desired, true);
	const gnss_m10_request_t request = { .desired = desired, .allow_baud_change = true };

	gnss_m10_forget_module();
	gnss_m10_configure(&io, &request, &report);
	CHECK(report.result == GNSS_M10_OK);
	CHECK(report.signals_written);           /* GLONASS was on */
	/* The report carries the read-back of every key. */
	CHECK(report.state[index_of("CFG-RATE-MEAS")] == GNSS_M10_KEY_VALUE);
	CHECK(report.value[index_of("CFG-RATE-MEAS")] == 100);
	CHECK(sim.signal_restarts == 1);
	CHECK(*sim_value(&sim, 0x10310025) == 0); /* GLONASS off */
	CHECK(*sim_value(&sim, 0x10310022) == 1); /* BeiDou on */
	CHECK(*sim_value(&sim, 0x209100c5) == 0); /* GSV off */
	CHECK(*sim_value(&sim, 0x20910007) == 0); /* NAV-PVT off */
	CHECK(report.rate_meas_ms == 100 && report.rate_nav == 1);
	CHECK(!report.baud_changed);

	/* A second pass (ESP reboot) writes nothing and restarts nothing. */
	const uint32_t valsets = sim.valsets;
	gnss_m10_configure(&io, &request, &report);
	CHECK(report.result == GNSS_M10_OK);
	CHECK(report.keys_differing == 0 && sim.valsets == valsets);

	/* Toggling BeiDou rewrites the signal group only. */
	uint32_t desired_off[GNSS_M10_MAX_SETTINGS];
	defaults(desired_off, false);
	const gnss_m10_request_t off = { .desired = desired_off, .allow_baud_change = true };
	gnss_m10_configure(&io, &off, &report);
	CHECK(report.result == GNSS_M10_OK);
	CHECK(report.keys_differing == 1 && sim.signal_restarts == 2);
	CHECK(*sim_value(&sim, 0x10310022) == 0);
}

static void test_configure_unknown_key_and_silence(void)
{
	sim_t sim;
	gnss_m10_report_t report;
	uint32_t desired[GNSS_M10_MAX_SETTINGS];
	defaults(desired, true);
	const gnss_m10_request_t request = { .desired = desired, .allow_baud_change = true };

	/* Older firmware that does not know one key: it is skipped, not fatal. */
	sim_init_bench_module(&sim);
	sim.unknown_key = 0x209100e8; /* VLW */
	gnss_m10_io_t io = sim_io(&sim);
	gnss_m10_forget_module();
	gnss_m10_configure(&io, &request, &report);
	CHECK(report.result == GNSS_M10_OK);
	CHECK(report.keys_unsupported == 1);
	CHECK(report.state[index_of("CFG-MSGOUT-NMEA_ID_VLW_UART1")] == GNSS_M10_KEY_UNSUPPORTED);

	/* No UBX answer at all. */
	sim_init_bench_module(&sim);
	sim.silent = true;
	io = sim_io(&sim);
	gnss_m10_forget_module();
	gnss_m10_configure(&io, &request, &report);
	CHECK(report.result == GNSS_M10_NO_RESPONSE);
}

static void test_configure_baud_change(void)
{
	sim_t sim;
	gnss_m10_report_t report;
	uint32_t desired[GNSS_M10_MAX_SETTINGS];
	defaults(desired, true);
	const gnss_m10_request_t request = { .desired = desired, .allow_baud_change = true };

	/* A module at 38400: the ESP follows it to 115200 and verifies. */
	sim_init_bench_module(&sim);
	sim_set(&sim, 0x40520001, 38400);
	sim.baud = 38400;
	const gnss_m10_io_t io = sim_io(&sim);
	gnss_m10_forget_module();
	gnss_m10_configure(&io, &request, &report);
	CHECK(report.result == GNSS_M10_OK);
	CHECK(report.baud_changed && sim.baud == 115200);
}

static void test_tablet_values_and_read(void)
{
	sim_t sim;
	gnss_m10_report_t report;
	uint32_t desired[GNSS_M10_MAX_SETTINGS];
	sim_init_bench_module(&sim);
	const gnss_m10_io_t io = sim_io(&sim);

	/* A value sent by the tablet (5 Hz, 230400 baud) is what gets written. */
	defaults(desired, true);
	desired[index_of("CFG-RATE-MEAS")] = 200;
	const gnss_m10_request_t request = { .desired = desired, .allow_baud_change = true };
	gnss_m10_forget_module();
	gnss_m10_configure(&io, &request, &report);
	CHECK(report.result == GNSS_M10_OK);
	CHECK(*sim_value(&sim, 0x30210001) == 200);
	CHECK(report.rate_meas_ms == 200);

	/* The read-only pass writes nothing and reports every key. */
	const uint32_t valsets = sim.valsets;
	gnss_m10_read(&io, &report);
	CHECK(report.result == GNSS_M10_OK && sim.valsets == valsets);
	CHECK(report.state[index_of("CFG-SIGNAL-GLO_ENA")] == GNSS_M10_KEY_VALUE);
	CHECK(report.value[index_of("CFG-SIGNAL-GLO_ENA")] == 0);

	sim.silent = true;
	gnss_m10_read(&io, &report);
	CHECK(report.result == GNSS_M10_NO_RESPONSE);
}

static void test_settings_text(void)
{
	uint32_t values[GNSS_M10_MAX_SETTINGS];
	bool present[GNSS_M10_MAX_SETTINGS];
	bool reset;
	uint32_t filter_index = 0;
	bool filter_present;
	char reason[GNSS_SETTINGS_REASON_MAX];
	uint32_t stored;
	size_t count;
	const gnss_m10_setting_t *settings = gnss_m10_settings(&count);

	CHECK(count == 37);
	const char ok[] = "CFG-RATE-MEAS=200\r\nCFG-SIGNAL-BDS_ENA=0\nCFG-NAVSPG-INFIL_MINELEV=-5\n\n";
	CHECK(gnss_settings_parse(ok, strlen(ok), values, present, &reset, &filter_index, &filter_present, reason, sizeof(reason)));
	CHECK(!reset && present[index_of("CFG-RATE-MEAS")] && values[index_of("CFG-RATE-MEAS")] == 200);
	CHECK(present[index_of("CFG-SIGNAL-BDS_ENA")] && values[index_of("CFG-SIGNAL-BDS_ENA")] == 0);
	/* I1 values are stored masked to one byte, as VALGET reads them back. */
	CHECK(values[index_of("CFG-NAVSPG-INFIL_MINELEV")] == 0xFB);
	CHECK(!present[index_of("CFG-UART1-BAUDRATE")]);

	CHECK(gnss_settings_parse("reset\n", 6, values, present, &reset, &filter_index, &filter_present, reason, sizeof(reason)) && reset);
	CHECK(!gnss_settings_parse("reset\nCFG-RATE-MEAS=100", 24, values, present, &reset, &filter_index, &filter_present, reason, sizeof(reason)));
	CHECK(!gnss_settings_parse("CFG-FOO=1", 9, values, present, &reset, &filter_index, &filter_present, reason, sizeof(reason)));
	CHECK(strstr(reason, "unknown key CFG-FOO") != NULL);
	CHECK(!gnss_settings_parse("CFG-RATE-MEAS=10", 16, values, present, &reset, &filter_index, &filter_present, reason, sizeof(reason)));
	CHECK(!gnss_settings_parse("CFG-UART1-BAUDRATE=12345", 24, values, present, &reset, &filter_index, &filter_present, reason, sizeof(reason)));
	CHECK(!gnss_settings_parse("CFG-SIGNAL-GPS_ENA=2", 20, values, present, &reset, &filter_index, &filter_present, reason, sizeof(reason)));
	CHECK(!gnss_settings_parse("CFG-RATE-MEAS=1x0", 17, values, present, &reset, &filter_index, &filter_present, reason, sizeof(reason)));
	CHECK(!gnss_settings_parse("", 0, values, present, &reset, &filter_index, &filter_present, reason, sizeof(reason)));

	/* The ESP-side filtering index travels with the u-blox keys. */
	const char fi[] = "ESP-FILTERING_INDEX=5\nCFG-RATE-MEAS=100\n";
	CHECK(gnss_settings_parse(fi, strlen(fi), values, present, &reset, &filter_index, &filter_present, reason, sizeof(reason)));
	CHECK(filter_present && filter_index == 5 && present[index_of("CFG-RATE-MEAS")]);
	CHECK(gnss_settings_parse("CFG-RATE-MEAS=100", 17, values, present, &reset, &filter_index, &filter_present, reason, sizeof(reason)) && !filter_present);
	CHECK(!gnss_settings_parse("ESP-FILTERING_INDEX=0", 21, values, present, &reset, &filter_index, &filter_present, reason, sizeof(reason)));
	CHECK(!gnss_settings_parse("ESP-FILTERING_INDEX=21", 22, values, present, &reset, &filter_index, &filter_present, reason, sizeof(reason)));

	CHECK(gnss_m10_value_accept(&settings[index_of("CFG-UART1-BAUDRATE")], 230400, &stored) && stored == 230400);
	CHECK(!gnss_m10_value_accept(&settings[index_of("CFG-NAVSPG-DYNMODEL")], 1, &stored));
	CHECK(gnss_m10_value_accept(&settings[index_of("CFG-MSGOUT-NMEA_ID_GSV_UART1")], 5, &stored));
	CHECK(!gnss_m10_value_accept(&settings[index_of("CFG-MSGOUT-NMEA_ID_GSV_UART1")], 256, &stored));

	/* Every firmware default passes its own validation. */
	for (size_t i = 0; i < count; i++) {
		CHECK(gnss_m10_value_accept(&settings[i],
					    gnss_m10_value_display(&settings[i],
								   gnss_m10_setting_target(&settings[i], true)),
					    &stored));
	}

	gnss_settings_snapshot_t snapshot = { .module = GNSS_MODULE_OK, .rate_hz = 10, .fix_hz_tenths = 98 };
	snapshot.state[index_of("CFG-RATE-MEAS")] = GNSS_M10_KEY_VALUE;
	snapshot.value[index_of("CFG-RATE-MEAS")] = 100;
	snapshot.state[index_of("CFG-NAVSPG-INFIL_MINELEV")] = GNSS_M10_KEY_VALUE;
	snapshot.value[index_of("CFG-NAVSPG-INFIL_MINELEV")] = 0xFB;
	snapshot.state[index_of("CFG-MSGOUT-NMEA_ID_VLW_UART1")] = GNSS_M10_KEY_UNSUPPORTED;
	char out[GNSS_SETTINGS_TEXT_MAX];
	CHECK(gnss_settings_format(out, sizeof(out), &snapshot) > 0);
	CHECK(strncmp(out, "module=ok\nrate_hz=10\nfix_hz=9.8\n", strlen("module=ok\nrate_hz=10\nfix_hz=9.8\n")) == 0);
	CHECK(strstr(out, "\nCFG-RATE-MEAS=100\n") != NULL);
	CHECK(strstr(out, "\nCFG-NAVSPG-INFIL_MINELEV=-5\n") != NULL);
	CHECK(strstr(out, "\nCFG-MSGOUT-NMEA_ID_VLW_UART1=unsupported\n") != NULL);
	CHECK(strstr(out, "CFG-UART1-BAUDRATE") == NULL); /* unknown keys omitted */
	CHECK(strstr(out, "ESP-FILTERING_INDEX") == NULL); /* 0 = not reported */
	snapshot.filter_index = 3;
	CHECK(gnss_settings_format(out, sizeof(out), &snapshot) > 0);
	CHECK(strstr(out, "\nESP-FILTERING_INDEX=3\n") != NULL);

	/* A full response with all 37 keys fits the buffer. */
	for (size_t i = 0; i < count; i++) {
		snapshot.state[i] = GNSS_M10_KEY_VALUE;
		snapshot.value[i] = 230400;
	}
	CHECK(gnss_settings_format(out, sizeof(out), &snapshot) > 0);
}

int main(void)
{
	test_checksum_vectors();
	test_demux_skips_binary();
	test_config_text();
	test_configure_bench_module();
	test_configure_unknown_key_and_silence();
	test_configure_baud_change();
	test_tablet_values_and_read();
	test_settings_text();

	if (s_failures == 0) {
		printf("all GNSS host tests passed\n");
		return 0;
	}
	printf("%d failure(s)\n", s_failures);
	return 1;
}
