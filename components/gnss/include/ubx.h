#pragma once

/*
 * Minimal u-blox UBX protocol codec: framing, Fletcher checksum, CFG-VALSET /
 * CFG-VALGET building, and ACK / VALGET response parsing.
 *
 * Reference: u-blox M10 SPG 5.10 Interface description, UBX-21035062 R02
 * ("IFD" below). Section numbers in comments refer to that document.
 *
 * This file is deliberately plain C with no ESP-IDF dependency so it can be
 * unit-tested on the host (tools/test/ubx_host_test.c).
 *
 * Safety rules enforced here, not just by convention:
 *   - ubx_frame_encode() refuses UBX class 0x06 id 0x41. That message writes
 *     the receiver's one-time-programmable memory (MAX-M10S integration manual
 *     UBX-20053088 R05, sections 2.1.2 and 2.1.7: "OTP configuration is
 *     permanent and cannot be reverted"). This firmware must never send it.
 *   - The only CFG-VALSET builder writes the RAM layer (layers bit 0) and
 *     nothing else. BBR and flash layers cannot be selected through this API.
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* IFD 3.2: every frame starts with the two sync characters 0xb5 0x62. */
#define UBX_SYNC_CHAR_1 0xB5
#define UBX_SYNC_CHAR_2 0x62
/* IFD 3.2: sync(2) + class(1) + id(1) + length(2) + payload + CK_A + CK_B. */
#define UBX_HEADER_LEN 6
#define UBX_CHECKSUM_LEN 2
#define UBX_FRAME_OVERHEAD (UBX_HEADER_LEN + UBX_CHECKSUM_LEN)

/* IFD 3.9: UBX-ACK-ACK (0x05 0x01) and UBX-ACK-NAK (0x05 0x00). */
#define UBX_CLASS_ACK 0x05
#define UBX_ID_ACK_NAK 0x00
#define UBX_ID_ACK_ACK 0x01

/* IFD 3.10: UBX-CFG class. */
#define UBX_CLASS_CFG 0x06
#define UBX_ID_CFG_VALSET 0x8A /* IFD 3.10.5 */
#define UBX_ID_CFG_VALGET 0x8B /* IFD 3.10.4 */
/*
 * Class 0x06 id 0x41 is the OTP write used by the integration manual's
 * "high performance" and LNA strings (IM 2.1.2, 2.1.7). Permanently
 * forbidden: ubx_frame_encode() returns 0 for it.
 */
#define UBX_ID_CFG_OTP_FORBIDDEN 0x41

/* IFD 3.10.4.1: VALGET "layer" field values. */
#define UBX_LAYER_RAM 0
#define UBX_LAYER_BBR 1
#define UBX_LAYER_FLASH 2
#define UBX_LAYER_DEFAULT 7

/* IFD 3.10.5.1: VALSET "layers" bitfield, bit 0 = RAM. The only one used. */
#define UBX_VALSET_LAYER_RAM_BIT 0x01

/* IFD 3.10.4.1 / 3.10.5.1: at most 64 keys or key-value pairs per message. */
#define UBX_CFG_MAX_KEYS 64

/* IFD 3.10.4.2: VALGET response message version. Requests use 0x00. */
#define UBX_VALGET_REQUEST_VERSION 0x00
#define UBX_VALGET_RESPONSE_VERSION 0x01

/*
 * Receive-side limits. Payloads up to UBX_RX_MAX_PAYLOAD are stored. Larger
 * frames (for example UBX-NAV-SAT enabled by an earlier u-center session) up
 * to UBX_RX_MAX_SKIP are consumed without being stored, so their binary
 * payload never reaches the NMEA parser. A header announcing more than that is
 * treated as a false sync and abandoned immediately.
 */
#define UBX_RX_MAX_PAYLOAD 512
#define UBX_RX_MAX_SKIP 1024

/* Largest frame ubx_build_valset_ram() can produce (64 eight-byte values). */
#define UBX_VALSET_MAX_FRAME (UBX_FRAME_OVERHEAD + 4 + UBX_CFG_MAX_KEYS * (4 + 8))
#define UBX_VALGET_MAX_FRAME (UBX_FRAME_OVERHEAD + 4 + UBX_CFG_MAX_KEYS * 4)

typedef struct {
	uint32_t key;
	uint64_t value; /* Little-endian encoded with the size taken from key. */
} ubx_cfg_item_t;

typedef struct {
	uint8_t cls;
	uint8_t id;
	uint16_t len;
	uint8_t payload[UBX_RX_MAX_PAYLOAD];
} ubx_frame_t;

typedef enum {
	UBX_RX_PASS,    /* Byte is not part of a UBX frame; give it to NMEA. */
	UBX_RX_HELD,    /* Byte consumed by UBX framing; frame not complete. */
	UBX_RX_FRAME,   /* Byte completed a checksum-valid frame in rx->frame. */
	UBX_RX_DROPPED, /* Byte ended a frame that was corrupt or too large. */
} ubx_rx_result_t;

typedef struct {
	uint8_t state;
	uint8_t ck_a;
	uint8_t ck_b;
	bool storing;
	uint16_t index;
	ubx_frame_t frame;
	uint32_t frames_ok;
	uint32_t frames_dropped;
} ubx_rx_t;

/* IFD 3.4: 8-bit Fletcher checksum over class, id, length, and payload. */
void ubx_checksum(const uint8_t *data, size_t len, uint8_t *ck_a, uint8_t *ck_b);

/*
 * Builds one complete frame. Returns its length, or 0 if it does not fit in
 * cap, if payload is NULL with len > 0, or if cls/id is the forbidden OTP
 * message (0x06 0x41).
 */
size_t ubx_frame_encode(uint8_t *out, size_t cap, uint8_t cls, uint8_t id,
			const uint8_t *payload, uint16_t len);

/*
 * IFD 4.2: value storage size in bytes encoded by key bits 30..28
 * (0x01 one bit stored in one byte, 0x02 one byte, 0x03 two, 0x04 four,
 * 0x05 eight). Returns 0 for an invalid size code.
 */
size_t ubx_cfg_key_value_size(uint32_t key);

/*
 * UBX-CFG-VALSET version 0 (transactionless) applied to the RAM layer only
 * (IFD 3.10.5.1). Returns the frame length or 0 on error (bad key size, more
 * than 64 items, or insufficient buffer).
 */
size_t ubx_build_valset_ram(uint8_t *out, size_t cap,
			    const ubx_cfg_item_t *items, size_t count);

/*
 * UBX-CFG-VALGET poll request version 0 (IFD 3.10.4.1). The firmware only
 * ever passes UBX_LAYER_RAM; the layer parameter exists so the host test can
 * reproduce the integration manual's byte-level checksum vector.
 */
size_t ubx_build_valget(uint8_t *out, size_t cap, uint8_t layer, uint16_t position,
			const uint32_t *keys, size_t count);

void ubx_rx_init(ubx_rx_t *rx);
ubx_rx_result_t ubx_rx_push(ubx_rx_t *rx, uint8_t byte);

/*
 * True if frame is a UBX-ACK-ACK or UBX-ACK-NAK with the documented 2-byte
 * payload (IFD 3.9.1.1 / 3.9.2.1). *acked distinguishes ACK from NAK.
 */
bool ubx_parse_ack(const ubx_frame_t *frame, bool *acked, uint8_t *acked_cls,
		   uint8_t *acked_id);

/* Iterator over the cfgData key/value list of a VALGET response. */
typedef struct {
	const uint8_t *data;
	size_t len;
	size_t offset;
} ubx_cfgdata_iter_t;

/*
 * True if frame is a UBX-CFG-VALGET response (version 0x01, IFD 3.10.4.2).
 * Initialises the iterator over its key/value pairs and reports the layer.
 */
bool ubx_valget_response_begin(const ubx_frame_t *frame, uint8_t *layer,
			       ubx_cfgdata_iter_t *iter);

/*
 * Returns 1 and the next pair, 0 at the clean end of the list, or -1 if the
 * list is malformed (unknown size code or truncated value).
 */
int ubx_cfgdata_next(ubx_cfgdata_iter_t *iter, uint32_t *key, uint64_t *value);
