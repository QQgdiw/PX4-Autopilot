// SPDX-License-Identifier: BSD-3-Clause
#include <lib/morph/MorphMotorGate.hpp>
#include <cassert>
#include <cstdio>

int main()
{
	morph::MotorGate gate;
	// Folded ground: arming and waiting alone must never grant rotor power.
	assert(!gate.update(true, false, true, false, false));

	for (int i = 0; i < 1000; ++i) {
		assert(!gate.update(true, true, true, false, false));
	}

	// Both manual and automatic takeoff use the accepted operation, not raw AUX.
	assert(gate.update(true, true, true, true, false));
	assert(!gate.update(true, true, true, false, false));
	assert(gate.update(true, true, true, true, false));
	// Takeoff -> cancellation -> landing: never cut airborne propulsion, even
	// with folded arms, missing feedback or a transient landed indication.
	assert(gate.update(true, true, false, true, false));
	assert(gate.update(true, true, false, false, false));
	assert(gate.update(true, true, true, false, false));
	assert(gate.update(true, true, false, false, false));
	// Disarm is the flight-latch reset. The next ground OFF must be stopped again.
	assert(!gate.update(true, false, true, false, false));
	assert(!gate.update(true, true, true, false, false));
	// Ordinary unfolded flight and disabled morph retain the native motor path.
	assert(gate.update(true, true, true, false, true));
	assert(gate.update(false, true, true, false, false));
	std::puts("PASS: ground OFF, accepted takeoff idle, cancellation, airborne latch, touchdown, disarm and bypass");
}
