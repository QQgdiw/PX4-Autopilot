// SPDX-License-Identifier: BSD-3-Clause
#pragma once
#include <stdint.h>

// DM-FC01 TIM3/TIM2 each drive only Lite lanes. TIM1 is the rotor bank.
enum { LITE_FIRST_OUTPUT = 4, LITE_OUTPUT_COUNT = 4 };

#ifdef __cplusplus
namespace lite_wheel
{
constexpr bool motorIndex(unsigned index)
{
	return index >= LITE_FIRST_OUTPUT && index < LITE_FIRST_OUTPUT + LITE_OUTPUT_COUNT;
}

// The mixer limits map -1..+1 onto 1..2001. Zero is reserved for disarmed/NaN.
constexpr int MixMin = 1;
constexpr int MixCenter = 1001;
constexpr int MixMax = 2001;

constexpr uint16_t encode(int permille)
{
	if (permille < 0) {
		return permille < -1000 ? 1047 : 47 - permille;
	}

	if (permille > 0) {
		return permille > 1000 ? 2047 : 1047 + permille;
	}

	return 0;
}

class Lane
{
public:
	uint16_t next(uint16_t output, uint64_t now, bool fault)
	{
		_anchor_zero = false;

		if (fault || _faulted || _last_frame == Unset || now - _last_frame > 50000) {
			_qualified = false;
			_zero_since = now;
			_anchor_zero = true;
			_direction = 0;
		}

		_faulted = fault;

		if (!_qualified) {
			if (now - _zero_since < 1100000) {
				return 0;
			}

			_qualified = true;
		}

		const int demand = output >= MixMin && output <= MixMax ? int(output) - MixCenter : 0;
		const int direction = (demand > 0) - (demand < 0);

		if (!direction || (_direction && _direction != direction)) {
			if (_zero_since == Unset) {
				_zero_since = now;
				_anchor_zero = true;
			}

			if (!direction || now - _zero_since < 10000) {
				return 0;
			}
		}

		_zero_since = Unset;
		_direction = direction;
		return encode(demand);
	}
	// Anchor the hold to the actual DMA trigger, including work-queue preemption.
	void sent(uint64_t now)
	{
		_last_frame = now;

		if (_anchor_zero) {
			_zero_since = now;
		}
	}

private:
	static constexpr uint64_t Unset = UINT64_MAX;
	uint64_t _last_frame{Unset};
	uint64_t _zero_since{Unset};
	int _direction{};
	bool _qualified{};
	bool _faulted{};
	bool _anchor_zero{};
};
}
#endif
