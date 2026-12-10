// SPDX-License-Identifier: BSD-3-Clause
#include <px4_platform_common/defines.h>
#include <visibility.h>
#include <modules/mc_pos_control/MorphSequence.hpp>
#include <cassert>
#include <cstdio>

int main()
{
	static_assert(morph::Folded > 0.7853f && morph::Folded < 0.7855f, "Build using the medium board configuration");
	MorphSequence sequence;
	MorphSequence::Output output{};
	const MorphSequence::Config cfg{2, 0.f, morph::Folded, 0.f, -1.f, .50f, .74f, .30f};
	MorphSequence::Input in{1000000, 0, 0, 0.f, 0.f, 1.5f, .25f, .02f, true, true, false, false, true, true, true, -1.5f, 0};
	float first_fold = NAN;
	while (in.range > cfg.end_range + .00001f) {
		in.now += 20000;
		in.sample = in.range_sample = in.now;
		in.range -= in.vz * in.dt;
		in.z = -in.range;
		assert(sequence.step(in, cfg, output));
		if (sequence.finalFold() && !std::isfinite(first_fold)) { first_fold = in.range; }
		in.left = output.angle[0];
		in.right = output.angle[1];
	}
	assert(first_fold > cfg.end_range && first_fold < 1.f);
	assert(std::fabs(in.left - morph::Folded) < .01f && std::fabs(in.right - morph::Folded) < .01f);
	std::printf("PASS: ideal tracking at 0.25 m/s, first fold %.3f m, %.2f deg at %.3f m\n",
		    double(first_fold), double(in.left * 57.29578f), double(in.range));
	in.landing = false;
	in.landed = in.taking_off = true;
	in.range = NAN;
	in.range_sample = 0;
	assert(sequence.step(in, cfg, output) && sequence.permit_takeoff);
	assert(output.phase == MorphSequence::Output::PHASE_OPENING);
	assert(std::fabs(output.angle[0] - morph::Folded) < .01f);
	in.now += 20000;
	in.sample = in.range_sample = in.now;
	in.range = .25f;
	assert(sequence.step(in, cfg, output) && sequence.permit_takeoff);
}
