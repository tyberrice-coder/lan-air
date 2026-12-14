// Test fixture: exchange little-endian request/status payloads with Python.
// Each input corresponds to one completed USB packet on a simulated PX4.
#include "land_air_wire.hpp"
#include "land_air_gate.hpp"
#include <cstdio>

struct Packet {
	uint16_t payload_type;
	uint8_t target_system;
	uint8_t target_component;
	uint8_t payload_length;
	uint8_t payload[128];
};

struct Status {
	uint64_t timestamp, epoch, session;
	uint32_t seq;
	uint8_t flags;
};

int main()
{
	landair::Gate gate;
	uint64_t now = 1000000;
	Packet packet{};
	while (fread(&now, 8, 1, stdin) == 1) {
		if (fread(packet.payload, 37, 1, stdin) != 1) { return 2; }
		packet.payload_length = 37;
		packet.payload_type = landwire::command;
		landair::Request request{};
		if (!landwire::decode(packet, request)) { return 3; }
		// As on the board, return the previous control state, not a speculative ACK.
		const auto state = gate.update(now, 23, nullptr);
		Packet reply{};
		landwire::encode(reply, Status{state.stamp, state.epoch, state.session, state.seq, state.flags});
		gate.update(now + 5000, 23, &request);
		const int16_t values[2] = {gate.left(), gate.right()};
		if (fwrite(reply.payload, reply.payload_length, 1, stdout) != 1 ||
		    fwrite(values, sizeof(values), 1, stdout) != 1) { return 4; }
		fflush(stdout);
	}
	return 0;
}
