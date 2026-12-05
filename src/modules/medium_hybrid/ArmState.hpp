// SPDX-License-Identifier: BSD-3-Clause
#pragma once

#include <cstdlib>
#include <cstdint>

namespace medium
{
enum class Shape { Unknown, Air, Ground, Moving, Fault };
enum class Fault { None, Feedback, Timeout, Write };

struct Calibration {
	int air[2];
	int ground[2];
	int tolerance;
	int travel_ms;

	bool valid() const
	{
		if (tolerance < 1 || tolerance > 100 || travel_ms < 100 || travel_ms > 9000) {
			return false;
		}

		for (int i = 0; i < 2; ++i) {
			if (air[i] < 500 || air[i] > 2500 || ground[i] < 500 || ground[i] > 2500
			    || abs(air[i] - ground[i]) <= 2 * tolerance) {
				return false;
			}
		}

		return true;
	}
};

struct Feedback {
	int position[2] {};
	uint64_t time[2] {};
	int mode[2] {};
	uint64_t mode_time[2] {};

	bool fresh(uint64_t now) const
	{
		for (auto stamp : time) {
			if (!stamp || stamp > now || now - stamp > 250000) {
				return false;
			}
		}

		return true;
	}

	bool positionMode(uint64_t now) const
	{
		for (int i = 0; i < 2; ++i) {
			if (mode[i] < 1 || mode[i] > 4 || !mode_time[i] || mode_time[i] > now || now - mode_time[i] > 500000) {
				return false;
			}
		}

		return true;
	}

	bool matches(const int (&target)[2], int tolerance) const
	{
		return abs(position[0] - target[0]) <= tolerance && abs(position[1] - target[1]) <= tolerance;
	}
};

class ArmState
{
public:
	Shape shape{Shape::Unknown};
	Shape target{Shape::Unknown};
	Fault fault{Fault::None};
	uint64_t changed{};
	uint64_t started{};

	void fail(Fault why, uint64_t now)
	{
		fault = why;
		set(Shape::Fault, now);
	}

	void observe(const Calibration &c, const Feedback &f, uint64_t now, bool disarmed)
	{
		if (shape == Shape::Fault) {
			return;
		}

		const bool valid = c.valid() && f.fresh(now) && f.positionMode(now);

		if (shape == Shape::Moving) {
			if (!valid || !disarmed) {
				fail(Fault::Feedback, now);
				return;
			}

			if (now - started > uint64_t(c.travel_ms + 1500) * 1000) {
				fail(Fault::Timeout, now);
				return;
			}

			if (f.time[0] <= started || f.time[1] <= started) {
				return;
			}

			const bool at_target = f.matches(target == Shape::Air ? c.air : c.ground, c.tolerance);

			if (settled(at_target ? target : Shape::Unknown, f) && now - started >= uint64_t(c.travel_ms) * 1000) {
				set(target, now);
			}

			return;
		}

		// Never switch an armed vehicle to another shape based on arm telemetry.
		// Loss of a servo response alone must not cut propulsion in flight.
		if (!disarmed) {
			if (shape == Shape::Ground && (!valid || !f.matches(c.ground, c.tolerance))) {
				set(Shape::Unknown, now);
			}

			return;
		}

		Shape measured = Shape::Unknown;

		if (valid) {
			if (f.matches(c.air, c.tolerance)) {
				measured = Shape::Air;

			} else if (f.matches(c.ground, c.tolerance)) {
				measured = Shape::Ground;
			}
		}

		if (measured != shape) {
			if (settled(measured, f)) {
				set(measured, now);

			} else {
				set(Shape::Unknown, now);
			}

		} else if (measured == Shape::Unknown) {
			settled(Shape::Unknown, f);
		}
	}

	bool request(Shape requested, const Calibration &c, const Feedback &f, uint64_t now, bool can_move)
	{
		if (!can_move || (requested != Shape::Air && requested != Shape::Ground)
		    || shape == requested || shape == Shape::Moving || shape == Shape::Fault
		    || !c.valid() || !f.fresh(now) || !f.positionMode(now)) {
			return false;
		}

		target = requested;
		started = now;
		_candidate = Shape::Unknown;
		set(Shape::Moving, now);
		return true;
	}
private:
	Shape _candidate{Shape::Unknown};
	uint64_t _first_pair{};

	bool settled(Shape candidate, const Feedback &f)
	{
		if (candidate == Shape::Unknown || candidate != _candidate) {
			_candidate = candidate;
			_first_pair = f.time[0] > f.time[1] ? f.time[0] : f.time[1];
			return false;
		}

		const uint64_t oldest = f.time[0] < f.time[1] ? f.time[0] : f.time[1];
		return oldest >= _first_pair + 60000;
	}

	void set(Shape next, uint64_t now)
	{
		if (shape != next) {
			shape = next;
			changed = now;
		}
	}
};
}
