/****************************************************************************
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 ****************************************************************************/
#pragma once

namespace remote_maintenance
{
// Shared, allocation-free latch. Only a reboot clears a requested maintenance
// session. A failed network worker must never restore actuator authority.
class Guard
{
public:

	enum : unsigned { Commander = 1, Hybrid = 2 };

	void request() { __atomic_store_n(&_requested, true, __ATOMIC_SEQ_CST); }
	bool blocked() const { return __atomic_load_n(&_requested, __ATOMIC_SEQ_CST); }
	void acknowledge(unsigned owner) { __atomic_fetch_or(&_ack, owner, __ATOMIC_SEQ_CST); }
	bool acknowledged() const { return __atomic_load_n(&_ack, __ATOMIC_SEQ_CST) == (Commander | Hybrid); }
	void note_test(unsigned now_ms) { __atomic_store_n(&_last_test_ms, now_ms ? now_ms : 1, __ATOMIC_SEQ_CST); }
	bool test_recent(unsigned now_ms) const
	{
		const unsigned last = __atomic_load_n(&_last_test_ms, __ATOMIC_SEQ_CST);
		return last && unsigned(now_ms - last) <= 1000;
	}

private:

	// Constant initialization is essential: PX4 uses -fno-threadsafe-statics.
	// No first-use constructor may reset a latch concurrently with another task.
	bool _requested{false};
	unsigned _ack{0};
	unsigned _last_test_ms{0};
};

inline Guard &guard()
{
	static Guard instance;
	return instance;
}
}
