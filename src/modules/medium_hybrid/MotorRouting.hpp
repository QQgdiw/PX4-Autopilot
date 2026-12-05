// SPDX-License-Identifier: BSD-3-Clause
#pragma once
#include "ArmState.hpp"
#include <cmath>
#include <uORB/topics/actuator_motors.h>

namespace medium
{
inline actuator_motors_s routeMotors(Shape shape, bool enabled, uint64_t now, uint64_t epoch,
				     const actuator_motors_s &flight, const actuator_motors_s &ground)
{
	actuator_motors_s out{};
	out.timestamp = now;

	for (float &value : out.control) {
		value = NAN;
	}

	// Physical outputs get their reversible mask from these logical functions while disarmed.
	out.reversible_flags = 0xf0;

	if (!enabled || (shape != Shape::Air && shape != Shape::Ground)) {
		return out;
	}

	const actuator_motors_s &source = shape == Shape::Air ? flight : ground;

	if (source.timestamp <= epoch || source.timestamp > now || now - source.timestamp > 100000) {
		return out;
	}

	out.timestamp_sample = source.timestamp_sample;

	if (shape == Shape::Air) {
		for (unsigned i = 0; i < 4; ++i) {
			out.control[i] = source.control[i];
		}

	} else {
		out.control[4] = out.control[6] = source.control[1]; // right front/rear
		out.control[5] = out.control[7] = source.control[0]; // left front/rear
	}

	return out;
}
}
