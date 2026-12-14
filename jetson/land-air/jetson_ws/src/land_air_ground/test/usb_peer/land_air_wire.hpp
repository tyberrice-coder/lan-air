#pragma once
#include <stdint.h>
#include <string.h>

namespace landwire
{
constexpr uint16_t command = 0xca71;
constexpr uint16_t report = 0xca72;
constexpr uint8_t source = 42;
constexpr uint8_t companion = 191;

// CH11 STM32H7 and host fixtures are little endian. Never assume uORB packing.
static_assert(__BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__, "little endian CPU required");

template<class Packet, class Request>
bool decode(const Packet &m, Request &r)
{
	const uint8_t *p = m.payload;
	if (m.payload_type != command || m.payload_length != 37 || memcmp(p, "LAG1", 4) || p[36] > 1) {
		return false;
	}
	memcpy(&r.session, p + 4, 8);
	memcpy(&r.epoch, p + 12, 8);
	memcpy(&r.challenge, p + 20, 8);
	memcpy(&r.seq, p + 28, 4);
	memcpy(&r.left, p + 32, 2);
	memcpy(&r.right, p + 34, 2);
	r.enable = p[36] != 0;
	return true;
}

template<class Packet, class Status>
void encode(Packet &m, const Status &s)
{
	m.target_system = source;
	m.target_component = companion;
	m.payload_type = report;
	m.payload_length = 33;
	uint8_t *p = m.payload;
	memcpy(p, "LAG1", 4);
	memcpy(p + 4, &s.timestamp, 8);
	memcpy(p + 12, &s.epoch, 8);
	memcpy(p + 20, &s.session, 8);
	memcpy(p + 28, &s.seq, 4);
	p[32] = s.flags;
}
} // namespace landwire
