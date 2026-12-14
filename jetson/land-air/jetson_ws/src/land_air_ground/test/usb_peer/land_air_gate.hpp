#pragma once

#include <stdint.h>

namespace landair
{
// In-memory values. The wire codec must encode each field individually.
struct Request {
	uint64_t session;
	uint64_t epoch;
	uint64_t challenge;
	uint32_t seq;
	int16_t left;
	int16_t right;
	bool enable;
};

struct State {
	uint64_t stamp;
	uint64_t epoch;
	uint64_t session;
	uint32_t seq;
	uint8_t flags;
};

// One owner, called on *every* ground loop, also during RC and USB silence.
// The client echoes a recent PX4 time. Queuing delay consumes the command's
// lease, so a late command cannot buy another full interval on receipt.
class Gate
{
public:
	State update(uint64_t now_us, uint8_t flags, const Request *request)
	{
		if (now_us <= _last_tick || (flags & kActive) != 0) {
			flags = static_cast<uint8_t>((flags & ~kActive) | kFault);
		}

		_last_tick = now_us;

		if (_epoch == 0 || flags != _flags ||
		    (_session != 0 && (now_us < _echo || now_us - _echo >= kLeaseUs))) {
			revoke(now_us);
		}

		_flags = flags;

		if (flags == kAllowed && request != nullptr) {
			accept(now_us, *request);
		}

		_issued[_cursor] = now_us;
		_cursor = (_cursor + 1U) % kHistory;
		return {now_us, _epoch, _session, _seq, static_cast<uint8_t>(flags | (_active ? kActive : 0))};
	}

	int16_t left() const { return _left; }
	int16_t right() const { return _right; }

private:
	static constexpr uint8_t kAllowed = 0x17; // ground + RC + permission + disarmed
	static constexpr uint8_t kFault = 0x20;
	static constexpr uint8_t kActive = 0x40;
	static constexpr uint64_t kLeaseUs = 150000;
	static constexpr unsigned kHistory = 20; // covers the lease at 10 ms per loop

	void revoke(uint64_t now_us)
	{
		_epoch = now_us == 0 ? 1 : now_us;
		_session = 0;
		_seq = 0;
		_echo = 0;
		_left = 0;
		_right = 0;
		_active = false;

		for (auto &stamp : _issued) {
			stamp = 0;
		}
	}

	bool fresh(uint64_t now_us, uint64_t challenge) const
	{
		if (challenge <= _echo || challenge >= now_us || now_us - challenge >= kLeaseUs) {
			return false;
		}

		for (const auto stamp : _issued) {
			if (challenge == stamp) {
				return true;
			}
		}

		return false;
	}

	void accept(uint64_t now_us, const Request &r)
	{
		if (r.epoch != _epoch || r.session == 0 || r.seq <= _seq ||
		    (_session != 0 && r.session != _session) || (_session == 0 && r.enable)) {
			return;
		}

		if (r.left < -300 || r.left > 300 || r.right < -300 || r.right > 300 ||
		    (!r.enable && (r.left != 0 || r.right != 0))) {
			if (_session != 0) {
				revoke(now_us);
			}

			return;
		}

		if (!fresh(now_us, r.challenge)) {
			// A late stop from the owner can stop us but must not renew the lease.
			if (_active && !r.enable) {
				revoke(now_us);
			}

			return;
		}

		_session = r.session;
		_seq = r.seq;
		_echo = r.challenge;
		_active = r.enable;
		_left = r.left;
		_right = r.right;
	}

	uint64_t _issued[kHistory]{};
	uint64_t _last_tick{0};
	uint64_t _epoch{0};
	uint64_t _session{0};
	uint64_t _echo{0};
	unsigned _cursor{0};
	uint32_t _seq{0};
	int16_t _left{0};
	int16_t _right{0};
	uint8_t _flags{0};
	bool _active{false};
};
} // namespace landair
