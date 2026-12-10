// SPDX-License-Identifier: BSD-3-Clause
#pragma once
#include "ArmState.hpp"
#include <cstddef>
#ifdef __PX4_NUTTX
#include <nuttx/fs/fs.h>
#endif

namespace medium
{
class Sp15Bus
{
public:
	struct Diagnostics {
		unsigned queries{}, tx_errors{}, rx_bytes{}, rx_errors{};
		unsigned frames{}, echoes{}, late{}, positions{}, modes{};
		char last_frame[13]{};
	};
	const Diagnostics &diagnostics() const { return _diag; }
	Sp15Bus() = default;
	Sp15Bus(const Sp15Bus &) = delete;
	Sp15Bus &operator=(const Sp15Bus &) = delete;
	~Sp15Bus();
	bool openPort(const char *port, int left, int right, bool single_wire);
	bool poll(uint64_t now);
	bool move(const int (&target)[2], int travel_ms);
	bool moveOne(unsigned side, int target, int travel_ms);
	void prioritizePosition(bool enable) { if (_position_priority != enable) { _slot = 0; } _position_priority = enable; }
	void stop();
	bool stopPending(uint64_t now) const;
	Feedback feedback{};
private:
	bool send(const char *data, size_t size);
	void receive(char ch, uint64_t now);
#ifdef __PX4_NUTTX
	// Startup and the serial work queue have different file descriptor tables.
	struct file _uart{};
	bool _single_wire{};
#else
	int _fd{-1};
#endif
	int _id[2] {};
	unsigned _slot{};
	bool _query_mode{};
	bool _reply_received{};
	int _pending{-1};
	uint64_t _last_query{};
	char _frame[12] {};
	Diagnostics _diag{};
	size_t _length{};
	int _move_target[2] {}, _move_ms[2] {};
	unsigned _move_mask{};
	bool _position_priority{};
	int _stop_side{2};
};
}
