// SPDX-License-Identifier: BSD-3-Clause
#pragma once
#include "ArmState.hpp"
#include <cmath>

namespace medium
{
// Used only by the disarmed manual transition path. Goals remain calibrated endpoints.
class ArmAssist
{
public:
	struct Command {
		unsigned mask{};
		int position[2] {};
	};

	void start(Shape target, const Calibration &c, uint64_t now)
	{
		*this = ArmAssist{};
		_enabled = c.boost_enabled == 1;
		_started = now;

		for (int i = 0; i < 2; ++i) {
			_goal[i] = target == Shape::Ground ? c.ground[i] : c.air[i];
			const int other = target == Shape::Ground ? c.air[i] : c.ground[i];
			_direction[i] = _goal[i] > other ? 1 : -1;
			const int half_stroke = abs(_goal[i] - other) / 2;
			const int near = 2 * c.tolerance + c.boost_offset;
			_near[i] = near < half_stroke ? near : half_stroke;
		}
	}

	Command update(const Calibration &c, const Feedback &f, uint64_t now)
	{
		Command command{};

		if (!_enabled || !c.valid() || !f.fresh(now) || !f.positionMode(now)) { return command; }
		const float left = float(f.position[0] - c.air[0]) / float(c.ground[0] - c.air[0]);
		const float right = float(f.position[1] - c.air[1]) / float(c.ground[1] - c.air[1]);
		// Allow at most ten percent of the calibrated stroke while applying bias.
		const bool aligned = std::fabs(left - right) <= 0.1f;
		if (activeMask() && !aligned) {
			_failed = true;
			return command;
		}

		for (int i = 0; i < 2; ++i) {
			const int error = _direction[i] * (_goal[i] - f.position[i]);
			const bool arrived = abs(error) <= c.tolerance;
			const bool new_sample = f.time[i] > _sample[i];
			_sample[i] = f.time[i];

			if (_phase[i] == Boosting) {
				// Deadline does not depend on receipt of another position reply.
				if (arrived || error <= 0 || now - _boost_start[i] >= uint64_t(c.boost_ms) * 1000) {
					command.mask |= 1u << i;
					command.position[i] = _goal[i];
					_phase[i] = Settling;
					_restored[i] = now;
				}

			} else if (_phase[i] == Settling) {
				// Allow the bus slot and a new feedback sample before checking rebound.
				if (new_sample && f.time[i] > _restored[i] + 40000) {
					if (!arrived) {
						_stable_since[i] = 0;

					} else if (!_stable_since[i]) {
						_stable_since[i] = f.time[i];

					} else if (f.time[i] - _stable_since[i] >= 200000) {
						_phase[i] = Done;
					}
				}

			} else if (_phase[i] == Watching && new_sample && now - _started >= uint64_t(c.travel_ms) * 1000) {
				if (arrived) {
					_phase[i] = Done;

				} else if (error <= c.tolerance || error > _near[i]) {
					_progress_since[i] = 0; // Never push an obstruction in the middle of travel.

				} else if (!_progress_since[i] || error <= _best_error[i] - c.stall_step) {
					_best_error[i] = error;
					_progress_since[i] = now;

				} else if (aligned && now - _progress_since[i] >= uint64_t(c.stall_ms) * 1000
					   && now - _started + uint64_t(c.boost_ms + 400) * 1000 < uint64_t(c.timeout_ms) * 1000) {
					command.mask |= 1u << i;
					command.position[i] = _goal[i] + _direction[i] * c.boost_offset;
					_phase[i] = Boosting;
					_boost_start[i] = now;
					_used |= 1u << i;
				}
			}
		}

		return command;
	}

	bool confirmed() const { return !_enabled || (_phase[0] == Done && _phase[1] == Done); }
	unsigned usedMask() const { return _used; }
	unsigned activeMask() const { return (_phase[0] == Boosting ? 1u : 0u) | (_phase[1] == Boosting ? 2u : 0u); }
	bool failed() const { return _failed; }
	void cancel() { _enabled = false; _phase[0] = _phase[1] = Done; }

private:
	enum Phase { Watching, Boosting, Settling, Done };
	bool _enabled{};
	bool _failed{};
	uint64_t _started{};
	unsigned _used{};
	int _goal[2] {}, _direction[2] {}, _near[2] {}, _best_error[2] {};
	Phase _phase[2] {};
	uint64_t _sample[2] {}, _progress_since[2] {}, _boost_start[2] {}, _restored[2] {}, _stable_since[2] {};
};
}
