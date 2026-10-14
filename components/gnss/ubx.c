/*
 * UBX codec. See ubx.h for the scope and the safety rules.
 * Section numbers refer to u-blox M10 SPG 5.10 Interface description
 * UBX-21035062 R02.
 */

#include <string.h>

#include "ubx.h"

enum {
	UBX_RX_IDLE = 0,
	UBX_RX_SYNC2,
	UBX_RX_CLASS,
	UBX_RX_ID,
	UBX_RX_LEN1,
	UBX_RX_LEN2,
	UBX_RX_PAYLOAD,
	UBX_RX_CK_A,
	UBX_RX_CK_B,
};

void ubx_checksum(const uint8_t *data, size_t len, uint8_t *ck_a, uint8_t *ck_b)
{
	uint8_t a = 0;
	uint8_t b = 0;

	/* IFD 3.4: CK_A += byte; CK_B += CK_A, both truncated to 8 bits. */
	for (size_t index = 0; index < len; index++) {
		a = (uint8_t)(a + data[index]);
		b = (uint8_t)(b + a);
	}

	*ck_a = a;
	*ck_b = b;
}

static bool ubx_message_forbidden(uint8_t cls, uint8_t id)
{
	return cls == UBX_CLASS_CFG && id == UBX_ID_CFG_OTP_FORBIDDEN;
}

/*
 * Writes sync, class, id, and length in front of a payload that is already in
 * place at out + UBX_HEADER_LEN, then appends the checksum.
 */
static size_t ubx_frame_finish(uint8_t *out, uint8_t cls, uint8_t id, uint16_t len)
{
	if (ubx_message_forbidden(cls, id)) {
		return 0;
	}

	out[0] = UBX_SYNC_CHAR_1;
	out[1] = UBX_SYNC_CHAR_2;
	out[2] = cls;
	out[3] = id;
	out[4] = (uint8_t)(len & 0xFF);
	out[5] = (uint8_t)(len >> 8);

	/* The checksum covers class through the end of the payload (IFD 3.4). */
	ubx_checksum(out + 2, (size_t)len + 4, &out[UBX_HEADER_LEN + len],
		     &out[UBX_HEADER_LEN + len + 1]);
	return (size_t)len + UBX_FRAME_OVERHEAD;
}

size_t ubx_frame_encode(uint8_t *out, size_t cap, uint8_t cls, uint8_t id,
			const uint8_t *payload, uint16_t len)
{
	if (out == NULL || (payload == NULL && len > 0) ||
	    cap < (size_t)len + UBX_FRAME_OVERHEAD || ubx_message_forbidden(cls, id)) {
		return 0;
	}

	if (len > 0) {
		memmove(out + UBX_HEADER_LEN, payload, len);
	}

	return ubx_frame_finish(out, cls, id, len);
}

size_t ubx_cfg_key_value_size(uint32_t key)
{
	switch ((key >> 28) & 0x07) {
	case 0x01: /* one bit, stored in one byte */
	case 0x02:
		return 1;
	case 0x03:
		return 2;
	case 0x04:
		return 4;
	case 0x05:
		return 8;
	default:
		return 0;
	}
}

static void ubx_put_le(uint8_t *out, uint64_t value, size_t size)
{
	for (size_t index = 0; index < size; index++) {
		out[index] = (uint8_t)(value >> (8 * index));
	}
}

static uint64_t ubx_get_le(const uint8_t *in, size_t size)
{
	uint64_t value = 0;

	for (size_t index = 0; index < size; index++) {
		value |= (uint64_t)in[index] << (8 * index);
	}

	return value;
}

size_t ubx_build_valset_ram(uint8_t *out, size_t cap,
			    const ubx_cfg_item_t *items, size_t count)
{
	if (out == NULL || (items == NULL && count > 0) || count > UBX_CFG_MAX_KEYS) {
		return 0;
	}

	/* IFD 3.10.5.1: version 0, layers, reserved0[2], then cfgData. */
	size_t len = 4;
	for (size_t index = 0; index < count; index++) {
		const size_t size = ubx_cfg_key_value_size(items[index].key);
		if (size == 0) {
			return 0;
		}
		len += 4 + size;
	}

	if (len > UINT16_MAX || cap < len + UBX_FRAME_OVERHEAD) {
		return 0;
	}

	uint8_t *payload = out + UBX_HEADER_LEN;
	payload[0] = 0x00;
	payload[1] = UBX_VALSET_LAYER_RAM_BIT;
	payload[2] = 0x00;
	payload[3] = 0x00;

	/* IFD 4.5: keys (U4) and values concatenated without padding. */
	size_t offset = 4;
	for (size_t index = 0; index < count; index++) {
		const size_t size = ubx_cfg_key_value_size(items[index].key);
		ubx_put_le(payload + offset, items[index].key, 4);
		ubx_put_le(payload + offset + 4, items[index].value, size);
		offset += 4 + size;
	}

	return ubx_frame_finish(out, UBX_CLASS_CFG, UBX_ID_CFG_VALSET, (uint16_t)len);
}

size_t ubx_build_valget(uint8_t *out, size_t cap, uint8_t layer, uint16_t position,
			const uint32_t *keys, size_t count)
{
	if (out == NULL || (keys == NULL && count > 0) || count > UBX_CFG_MAX_KEYS) {
		return 0;
	}

	const size_t len = 4 + count * 4;
	if (cap < len + UBX_FRAME_OVERHEAD) {
		return 0;
	}

	/* IFD 3.10.4.1: version 0, layer, position (U2), keys (U4 each). */
	uint8_t *payload = out + UBX_HEADER_LEN;
	payload[0] = UBX_VALGET_REQUEST_VERSION;
	payload[1] = layer;
	ubx_put_le(payload + 2, position, 2);
	for (size_t index = 0; index < count; index++) {
		ubx_put_le(payload + 4 + index * 4, keys[index], 4);
	}

	return ubx_frame_finish(out, UBX_CLASS_CFG, UBX_ID_CFG_VALGET, (uint16_t)len);
}

void ubx_rx_init(ubx_rx_t *rx)
{
	memset(rx, 0, sizeof(*rx));
	rx->state = UBX_RX_IDLE;
}

static void ubx_rx_checksum_add(ubx_rx_t *rx, uint8_t byte)
{
	rx->ck_a = (uint8_t)(rx->ck_a + byte);
	rx->ck_b = (uint8_t)(rx->ck_b + rx->ck_a);
}

ubx_rx_result_t ubx_rx_push(ubx_rx_t *rx, uint8_t byte)
{
	switch (rx->state) {
	case UBX_RX_IDLE:
		/*
		 * 0xB5 is not printable ASCII, so it never occurs inside NMEA. Every
		 * other byte outside a frame belongs to the NMEA side.
		 */
		if (byte == UBX_SYNC_CHAR_1) {
			rx->state = UBX_RX_SYNC2;
			return UBX_RX_HELD;
		}
		return UBX_RX_PASS;

	case UBX_RX_SYNC2:
		if (byte == UBX_SYNC_CHAR_2) {
			rx->state = UBX_RX_CLASS;
			rx->ck_a = 0;
			rx->ck_b = 0;
			return UBX_RX_HELD;
		}
		/* A lone 0xB5 is noise; re-evaluate this byte from idle. */
		rx->state = UBX_RX_IDLE;
		return ubx_rx_push(rx, byte);

	case UBX_RX_CLASS:
		rx->frame.cls = byte;
		ubx_rx_checksum_add(rx, byte);
		rx->state = UBX_RX_ID;
		return UBX_RX_HELD;

	case UBX_RX_ID:
		rx->frame.id = byte;
		ubx_rx_checksum_add(rx, byte);
		rx->state = UBX_RX_LEN1;
		return UBX_RX_HELD;

	case UBX_RX_LEN1:
		rx->frame.len = byte;
		ubx_rx_checksum_add(rx, byte);
		rx->state = UBX_RX_LEN2;
		return UBX_RX_HELD;

	case UBX_RX_LEN2:
		rx->frame.len |= (uint16_t)byte << 8;
		ubx_rx_checksum_add(rx, byte);
		if (rx->frame.len > UBX_RX_MAX_SKIP) {
			/* Implausible length: treat the sync as false and resync. */
			rx->state = UBX_RX_IDLE;
			rx->frames_dropped++;
			return UBX_RX_DROPPED;
		}
		rx->storing = rx->frame.len <= UBX_RX_MAX_PAYLOAD;
		rx->index = 0;
		rx->state = rx->frame.len > 0 ? UBX_RX_PAYLOAD : UBX_RX_CK_A;
		return UBX_RX_HELD;

	case UBX_RX_PAYLOAD:
		if (rx->storing) {
			rx->frame.payload[rx->index] = byte;
		}
		rx->index++;
		ubx_rx_checksum_add(rx, byte);
		if (rx->index >= rx->frame.len) {
			rx->state = UBX_RX_CK_A;
		}
		return UBX_RX_HELD;

	case UBX_RX_CK_A:
		/* Remember a mismatch but still consume CK_B to stay aligned. */
		if (byte != rx->ck_a) {
			rx->storing = false;
		}
		rx->state = UBX_RX_CK_B;
		return UBX_RX_HELD;

	case UBX_RX_CK_B:
	default:
		rx->state = UBX_RX_IDLE;
		if (rx->storing && byte == rx->ck_b) {
			rx->frames_ok++;
			return UBX_RX_FRAME;
		}
		rx->frames_dropped++;
		return UBX_RX_DROPPED;
	}
}

bool ubx_parse_ack(const ubx_frame_t *frame, bool *acked, uint8_t *acked_cls,
		   uint8_t *acked_id)
{
	if (frame->cls != UBX_CLASS_ACK || frame->len != 2 ||
	    (frame->id != UBX_ID_ACK_ACK && frame->id != UBX_ID_ACK_NAK)) {
		return false;
	}

	*acked = frame->id == UBX_ID_ACK_ACK;
	*acked_cls = frame->payload[0];
	*acked_id = frame->payload[1];
	return true;
}

bool ubx_valget_response_begin(const ubx_frame_t *frame, uint8_t *layer,
			       ubx_cfgdata_iter_t *iter)
{
	/*
	 * A poll request uses version 0 and the response version 1 (IFD
	 * 3.10.4.1 / 3.10.4.2). Checking the version also ignores our own
	 * request if a TX->RX loopback wire echoes it back.
	 */
	if (frame->cls != UBX_CLASS_CFG || frame->id != UBX_ID_CFG_VALGET ||
	    frame->len < 4 || frame->payload[0] != UBX_VALGET_RESPONSE_VERSION) {
		return false;
	}

	*layer = frame->payload[1];
	iter->data = frame->payload + 4;
	iter->len = (size_t)frame->len - 4;
	iter->offset = 0;
	return true;
}

int ubx_cfgdata_next(ubx_cfgdata_iter_t *iter, uint32_t *key, uint64_t *value)
{
	if (iter->offset == iter->len) {
		return 0;
	}

	if (iter->len - iter->offset < 4) {
		return -1;
	}

	const uint32_t next_key = (uint32_t)ubx_get_le(iter->data + iter->offset, 4);
	const size_t size = ubx_cfg_key_value_size(next_key);
	if (size == 0 || iter->len - iter->offset - 4 < size) {
		return -1;
	}

	*key = next_key;
	*value = ubx_get_le(iter->data + iter->offset + 4, size);
	iter->offset += 4 + size;
	return 1;
}
