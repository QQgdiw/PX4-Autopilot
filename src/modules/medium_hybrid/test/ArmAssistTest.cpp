// SPDX-License-Identifier: BSD-3-Clause
#include "../ArmAssist.hpp"
#include <cassert>
#include <cstdio>

using namespace medium;

static Feedback sample(uint64_t time, int left, int right)
{
	Feedback f{};
	f.position[0] = left;
	f.position[1] = right;
	for (int i = 0; i < 2; ++i) {
		f.time[i] = f.mode_time[i] = time;
		f.mode[i] = 1;
	}
	return f;
}

static Calibration config()
{
	return Calibration{{800, 2200}, {2200, 800}, 20, 1000, 4500, 1, 5, 200, 300};
}

static void independentArms()
{
	auto c = config();
	ArmAssist assist;
	ArmState state;
	assert(state.request(Shape::Ground, c, sample(100000, 800, 2200), 100000, true));
	assist.start(Shape::Ground, c, 100000);
	assert(!assist.update(c, sample(900000, 2170, 800), 900000).mask); // Travel time not complete.
	assert(!assist.update(c, sample(1100000, 2170, 800), 1100000).mask);
	auto cmd = assist.update(c, sample(1400000, 2170, 800), 1400000);
	assert(cmd.mask == 1 && cmd.position[0] == 2205 && assist.usedMask() == 1);
	assert(!assist.confirmed());

	// Left arrives: restore its true target without restarting the right servo.
	auto f = sample(1460000, 2198, 802);
	cmd = assist.update(c, f, 1460000);
	assert(cmd.mask == 1 && cmd.position[0] == 2200 && !assist.activeMask());
	state.observe(c, f, 1460000, true, assist.confirmed());
	assert(state.shape == Shape::Moving);
	f = sample(1520000, 2198, 802);
	assert(!assist.update(c, f, 1520000).mask && !assist.confirmed());
	state.observe(c, f, 1520000, true, assist.confirmed());
	assert(state.shape == Shape::Moving); // Stable confirmation cannot precede restoration.
	f = sample(1730000, 2198, 802);
	assert(!assist.update(c, f, 1730000).mask && assist.confirmed());
	state.observe(c, f, 1730000, true, assist.confirmed());
	f = sample(1800000, 2198, 802);
	state.observe(c, f, 1800000, true, assist.confirmed());
	assert(state.shape == Shape::Ground);
}

static void durationReboundAndOnce()
{
	auto c = config();
	ArmAssist a;
	a.start(Shape::Ground, c, 100000);
	a.update(c, sample(1100000, 2170, 830), 1100000);
	auto f = sample(1400000, 2170, 830);
	auto cmd = a.update(c, f, 1400000);
	assert(cmd.mask == 3 && cmd.position[0] == 2205 && cmd.position[1] == 795);
	assert(!a.update(c, f, 1599999).mask);
	cmd = a.update(c, f, 1600000); // No new reply needed to expire a bias.
	assert(cmd.mask == 3 && cmd.position[0] == 2200 && cmd.position[1] == 800);
	a.update(c, sample(1660000, 2198, 802), 1660000);
	a.update(c, sample(1800000, 2170, 830), 1800000); // Rebound restarts stable timer.
	assert(!a.update(c, sample(2000000, 2198, 802), 2000000).mask && !a.confirmed());
	assert(!a.update(c, sample(2100000, 2198, 802), 2100000).mask && !a.confirmed());
	assert(!a.update(c, sample(2210000, 2198, 802), 2210000).mask && a.confirmed());
	assert(!a.update(c, sample(2600000, 2170, 830), 2600000).mask && a.usedMask() == 3);
}

static void guardsAndReverse()
{
	auto c = config();
	ArmAssist a;
	c.boost_enabled = 0;
	a.start(Shape::Ground, c, 100000);
	assert(!a.update(c, sample(1600000, 2170, 830), 1600000).mask && a.confirmed());
	c.boost_enabled = 1;
	a.start(Shape::Ground, c, 100000);
	a.update(c, sample(1100000, 1500, 1500), 1100000);
	assert(!a.update(c, sample(1600000, 1500, 1500), 1600000).mask); // Mid-travel obstruction.
	a.start(Shape::Ground, c, 100000);
	a.update(c, sample(1100000, 2160, 840), 1100000);
	a.update(c, sample(1350000, 2163, 837), 1350000);
	assert(!a.update(c, sample(1500000, 2165, 835), 1500000).mask); // Still making progress.
	assert(!a.update(c, sample(1500000, 2165, 835), 1790000).mask); // Stale feedback.
	auto bad_mode = sample(1850000, 2165, 835);
	bad_mode.mode[1] = 5;
	assert(!a.update(c, bad_mode, 1850000).mask);

	a.start(Shape::Air, c, 100000);
	a.update(c, sample(1100000, 830, 2170), 1100000);
	auto cmd = a.update(c, sample(1400000, 830, 2170), 1400000);
	assert(cmd.mask == 3 && cmd.position[0] == 795 && cmd.position[1] == 2205);
	a.cancel();
	assert(!a.activeMask() && !a.update(c, sample(1450000, 830, 2170), 1450000).mask);

	c.timeout_ms = 1700; // Not enough time for a complete assist and settle sequence.
	a.start(Shape::Ground, c, 100000);
	a.update(c, sample(1100000, 2170, 830), 1100000);
	assert(!a.update(c, sample(1400000, 2170, 830), 1400000).mask);
	c = config();
	a.start(Shape::Ground, c, 100000);
	a.update(c, sample(1100000, 2170, 1500), 1100000);
	assert(!a.update(c, sample(1400000, 2170, 1500), 1400000).mask); // Do not amplify arm mismatch.
	a.start(Shape::Ground, c, 100000);
	a.update(c, sample(1100000, 2170, 830), 1100000);
	assert(a.update(c, sample(1400000, 2170, 830), 1400000).mask == 3);
	assert(!a.update(c, sample(1460000, 2170, 1500), 1460000).mask && a.failed());
	c = config();
	c.ground[0] = 2500;
	assert(!c.valid()); // A biased endpoint outside the protocol range is rejected.
}

static void faultStopsAndTotalDeadline()
{
	auto c = config();
	for (int scenario = 0; scenario < 3; ++scenario) {
		ArmAssist a;
		ArmState s;
		assert(s.request(Shape::Ground, c, sample(100000, 800, 2200), 100000, true));
		a.start(Shape::Ground, c, 100000);
		a.update(c, sample(1100000, 2170, 830), 1100000);
		a.update(c, sample(1400000, 2170, 830), 1400000);
		auto f = sample(1400000, 2170, 830);
		const uint64_t now = scenario == 2 ? 4600001 : 1660000;
		if (scenario != 0) { f = sample(now, 2170, 830); }
		s.observe(c, f, now, scenario != 1, a.confirmed());
		assert(s.shape == Shape::Fault);
		assert(s.fault == (scenario == 2 ? Fault::Timeout : Fault::Feedback));
	}
}

static void configurableProgress()
{
	// Identical one-unit progress: step=1 restarts the timer, step=2 or 5 does not.
	for (int step = 1; step <= 5; ++step) {
		auto c = config();
		c.stall_step = step;
		ArmAssist a;
		a.start(Shape::Ground, c, 100000);
		assert(!a.update(c, sample(1100000, 2165, 800), 1100000).mask);
		const auto cmd = a.update(c, sample(1400000, 2166, 800), 1400000);
		assert(cmd.mask == (step == 1 ? 0u : 1u));
	}
	// Several individually small steps count cumulatively; backward jitter does not.
	auto c = config();
	c.stall_step = 3;
	ArmAssist a;
	a.start(Shape::Ground, c, 100000);
	a.update(c, sample(1100000, 2165, 800), 1100000);
	assert(!a.update(c, sample(1200000, 2166, 800), 1200000).mask);
	assert(!a.update(c, sample(1300000, 2167, 800), 1300000).mask);
	assert(!a.update(c, sample(1390000, 2168, 800), 1390000).mask);
	assert(!a.update(c, sample(1600000, 2167, 800), 1600000).mask);
	assert(a.update(c, sample(1700000, 2168, 800), 1700000).mask == 1);
	const int invalid_steps[] {0, 51};
	for (int step : invalid_steps) {
		c.stall_step = step;
		assert(!c.valid());
	}
}

int main()
{
	independentArms();
	durationReboundAndOnce();
	guardsAndReverse();
	faultStopsAndTotalDeadline();
	configurableProgress();
	puts("PASS: manual endpoint assist, independent arms, restore/settle, guards and total deadline");
}
