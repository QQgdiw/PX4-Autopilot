// SPDX-License-Identifier: BSD-3-Clause
#include <px4_platform_common/defines.h>
#include <visibility.h>
#include <modules/medium_hybrid/MotorRouting.hpp>
#include <lib/mixer_module/functions/FunctionMotors.hpp>
#include <cassert>
#include <cstdio>

int main()
{
	using medium::Shape;
	actuator_motors_s flight{}, ground{};
	flight.timestamp = ground.timestamp = 145000;

	// A live high-thrust multicopter source must never leak through car routing.
	for (int i = 0; i < 4; ++i) { flight.control[i] = 1.f; }

	const float driving[][2] = {{0.f, 0.f}, {1.f, 1.f}, {-1.f, -1.f}, {-1.f, 1.f}, {.2f, .8f}};

	for (const auto &demand : driving) {
		ground.control[0] = demand[0];
		ground.control[1] = demand[1];
		auto out = medium::routeMotors(Shape::Ground, true, 150000, 140000, flight, ground);
		// Exercise the real mixer conversion too: NaN stays stopped, signed wheel
		// duty stays intact instead of following the propeller thrust curve.
		FunctionMotors::updateValues(out.reversible_flags, .4f, out.control, actuator_motors_s::NUM_CONTROLS);

		for (int i = 0; i < 4; ++i) { assert(std::isnan(out.control[i])); }

		assert(out.control[4] == demand[1] && out.control[6] == demand[1]);
		assert(out.control[5] == demand[0] && out.control[7] == demand[0]);
	}

	// Accepted takeoff changes propulsion ownership: rotor zero thrust maps to
	// armed idle, and none of the still-active car demand reaches the wheels.
	for (int i = 0; i < 4; ++i) { flight.control[i] = 0.f; }

	auto idle = medium::routeMotors(Shape::Air, true, 150000, 140000, flight, ground);
	FunctionMotors::updateValues(idle.reversible_flags, .4f, idle.control, actuator_motors_s::NUM_CONTROLS);

	for (int i = 0; i < 4; ++i) { assert(idle.control[i] == -1.f); }

	for (int i = 4; i < 8; ++i) { assert(std::isnan(idle.control[i])); }

	// The allocator's explicit stop survives rotary-wing routing and conversion.
	for (int i = 0; i < 4; ++i) { flight.control[i] = NAN; }

	auto stopped = medium::routeMotors(Shape::Air, true, 150000, 140000, flight, ground);
	FunctionMotors::updateValues(stopped.reversible_flags, .4f, stopped.control, actuator_motors_s::NUM_CONTROLS);

	for (int i = 0; i < 8; ++i) { assert(std::isnan(stopped.control[i])); }

	std::puts("PASS: car forward/reverse/turn preserves wheel duty with rotors stopped; takeoff idle stops wheels");
}
