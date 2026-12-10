// SPDX-License-Identifier: BSD-3-Clause
#pragma once

#include <cmath>
#include <cstdint>

namespace morph
{

class Switch
{
public:
	enum class Edge { None, Rising, Falling };
	static constexpr uint64_t StableTimeUs = 150000;
	static constexpr float OnThreshold = 0.6f;
	static constexpr float OffThreshold = 0.4f;

	void reset() { *this = Switch{}; }
	bool on() const { return _on; }

	Edge update(float value, bool valid, uint64_t now, bool block_rising)
	{
		if (!valid || !std::isfinite(value)) {
			// Cancel pending timing but retain the accepted position. A brief gap at
			// RCUpdate's 300 ms publication boundary must not swallow the next edge.
			_candidate_since = 0;
			return Edge::None;
		}

		if (!_initialized) {
			// Establish a baseline on startup or AUX remapping, never synthesize an edge.
			_initialized = true;
			_on = value > 0.5f;
			_candidate_since = 0;
			return Edge::None;
		}

		// RCUpdate may publish unchanged input only every 300 ms. Measure stability
		// in caller time while the input is valid, not by counting published samples.
		const bool requested = _on ? value > OffThreshold : value >= OnThreshold;

		if (requested == _on) {
			_candidate_since = 0;
			_rising_blocked = false;
			return Edge::None;
		}

		if (!_candidate_since) {
			_candidate_since = now;
		}

		_rising_blocked |= requested && block_rising;

		if (now - _candidate_since < StableTimeUs) {
			return Edge::None;
		}

		_on = requested;
		_candidate_since = 0;
		// Consume an inhibited rising edge, including one that started during takeoff.
		// Completion of takeoff while the switch stays ON must not replay it.
		const Edge edge = _on ? (_rising_blocked ? Edge::None : Edge::Rising) : Edge::Falling;
		_rising_blocked = false;
		return edge;
	}

private:
	uint64_t _candidate_since{0};
	bool _initialized{false};
	bool _on{false};
	bool _rising_blocked{false};
};

} // namespace morph
