// SPDX-License-Identifier: BSD-3-Clause
#include <lib/morph/MorphSwitch.hpp>
#include <cassert>
#include <cstdio>

using Edge = morph::Switch::Edge;

int main()
{
	morph::Switch sw;
	uint64_t t = 1000000;
	auto sample = [&](float value, uint64_t delta, bool blocked = false, bool valid = true) {
		t += delta;
		return sw.update(value, valid, t, blocked);
	};
	assert(sample(0.f, 0) == Edge::None);
	// An 11 ms glitch in either direction must never produce an operation change.
	assert(sample(1.f, 20000) == Edge::None);
	assert(sample(0.f, 11000) == Edge::None);
	assert(!sw.on());
	assert(sample(1.f, 20000) == Edge::None);
	assert(sample(1.f, 149000) == Edge::None);
	assert(sample(1.f, 1000) == Edge::Rising);
	assert(sw.on());
	assert(sample(0.f, 20000) == Edge::None);
	assert(sample(1.f, 11000) == Edge::None);
	assert(sw.on());
	// Hysteresis holds the accepted state throughout the middle band.
	assert(sample(.45f, 150000) == Edge::None && sw.on());
	assert(sample(.55f, 150000) == Edge::None && sw.on());
	assert(sample(0.f, 20000) == Edge::None);
	assert(sample(0.f, 150000) == Edge::Falling);
	assert(sample(.55f, 150000) == Edge::None && !sw.on());
	// A short interruption restarts the entire stability interval.
	assert(sample(1.f, 20000) == Edge::None);
	assert(sample(.5f, 140000) == Edge::None);
	assert(sample(1.f, 20000) == Edge::None);
	assert(sample(1.f, 140000) == Edge::None);
	assert(sample(1.f, 10000) == Edge::Rising);
	assert(sample(0.f, 20000) == Edge::None);
	assert(sample(0.f, 150000) == Edge::Falling);

	// Consume a LAND request while TAKEOFF still owns arm deployment.
	assert(sample(1.f, 20000, true) == Edge::None);
	assert(sample(1.f, 150000, true) == Edge::None && sw.on());
	assert(sample(1.f, 20000, false) == Edge::None); // full extension reached
	assert(sample(1.f, 150000, false) == Edge::None); // no deferred LAND
	assert(sample(0.f, 20000) == Edge::None);
	assert(sample(0.f, 150000) == Edge::Falling); // cancellation remains available
	assert(sample(1.f, 20000) == Edge::None);
	assert(sample(1.f, 150000) == Edge::Rising); // a new deliberate LAND is accepted
	assert(sample(0.f, 20000) == Edge::None);
	assert(sample(0.f, 150000) == Edge::Falling);
	// TAKEOFF ending inside the debounce interval must not queue a LAND either.
	assert(sample(1.f, 20000, true) == Edge::None);
	assert(sample(1.f, 150000, false) == Edge::None && sw.on());
	assert(sample(1.f, 150000, false) == Edge::None);

	// Startup ON and mapping reset do not synthesize an edge. Invalid input cancels timing.
	sw.reset();
	assert(sample(1.f, 20000) == Edge::None && sw.on());
	assert(sample(0.f, 20000, false, false) == Edge::None);
	assert(sample(1.f, 20000) == Edge::None);
	assert(sample(0.f, 400000, false, false) == Edge::None);
	assert(sample(0.f, 20000) == Edge::None && sw.on());
	assert(sample(0.f, 150000) == Edge::Falling && !sw.on());
	assert(sample(1.f, 20000) == Edge::None);
	assert(sw.update(1.f, true, t, false) == Edge::None && !sw.on());
	assert(sample(NAN, 150000) == Edge::None);
	assert(sample(1.f, 20000) == Edge::None);
	assert(sample(1.f, 149000) == Edge::None);
	assert(sample(1.f, 1000) == Edge::Rising);
	// A refresh gap just before a real edge must not turn that edge into a new baseline.
	assert(sample(1.f, 20000, false, false) == Edge::None);
	assert(sample(0.f, 20000) == Edge::None);
	assert(sample(0.f, 150000) == Edge::Falling);
	// A blocked rising request is still consumed if takeoff ends during an input gap.
	assert(sample(1.f, 20000, true) == Edge::None);
	assert(sample(1.f, 10000, true, false) == Edge::None);
	assert(sample(1.f, 20000, false) == Edge::None);
	assert(sample(1.f, 150000, false) == Edge::None && sw.on());
	std::puts("PASS: switch 150 ms debounce, hysteresis, glitch rejection, inhibited LAND consumption and reconnection");
}
