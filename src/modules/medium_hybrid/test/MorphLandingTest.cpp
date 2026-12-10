// SPDX-License-Identifier: BSD-3-Clause
#include <px4_platform_common/defines.h>
#include <visibility.h>
#include <lib/morph/MorphArmState.hpp>
#include <modules/mc_pos_control/MorphSequence.hpp>
#include <cassert>
#include <cstdio>

static void timedEndpoints()
{
	using O = MorphSequence::Output;
	MorphSequence sequence;
	MorphSequence::Config cfg{2, 0.f, morph::Folded, 0.f, -1.f, .5f, .74f, .30f};
	cfg.open_ms = 1400;
	cfg.fold_ms = 1600;
	MorphSequence::Input in{1000000, 0, 0, 0.f, 0.f, .35f, 0.f, .01f, true, true, false, false, true, true, true, -.35f, 0};
	in.manual_landing = true;
	O out{};
	auto tick = [&]() {
		in.now += 10000;
		in.sample = in.range_sample = in.now;
		in.z = -in.range;
		return sequence.step(in, cfg, out);
	};

	in.pilot_descending = true;
	in.vz = .1f;
	for (int i = 0; i < 49; ++i) {
		in.range -= .001f;
		assert(tick() && out.phase == O::PHASE_PRELAND);
	}

	// Enter the low range and stabilize before committing the descent.
	in.range = .29f;
	in.vz = 0.f;
	in.pilot_descending = false;
	for (int i = 0; i < 75; ++i) { assert(tick() && out.phase == O::PHASE_PRELAND); }
	in.vz = .07f;
	for (int i = 0; i < 35; ++i) {
		in.range -= .0007f;
		assert(tick() && out.phase == O::PHASE_PRELAND);
	}
	in.pilot_descending = true;
	for (int i = 0; i < 30; ++i) { in.range -= .0007f; assert(tick()); }
	assert(out.phase == O::PHASE_FINAL && out.move_time_ms == cfg.fold_ms);
	assert(std::fabs(out.angle[0] - morph::Folded) < .0001f);
	in.vz = 0.f;
	in.left = in.right = .20f;
	in.range = NAN;
	assert(tick() && out.phase == O::PHASE_FINAL && out.move_time_ms == cfg.fold_ms);
	assert(std::fabs(out.angle[0] - morph::Folded) < .0001f);
	in.feedback_valid = false;
	assert(!tick());
	in.feedback_valid = true;
	assert(tick() && out.phase == O::PHASE_FINAL && out.move_time_ms == cfg.fold_ms);
	sequence.capture();
	in.landing = false;
	cfg.mode = MorphSequence::Manual;
	cfg.manual_angle = 0.f;
	assert(tick() && out.phase == O::PHASE_HOLD && out.move_time_ms == cfg.open_ms);
	assert(std::fabs(out.angle[0]) < .0001f && std::fabs(out.angle[1]) < .0001f);
}

int main()
{
	timedEndpoints();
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
	in.takeoff_requested = false;
	assert(sequence.step(in, cfg, output) && sequence.permit_takeoff);

	// Manual takeoff must not time out while landed before the pilot pushes throttle.
	for (int i = 0; i < 500; ++i) {
		in.now += 20000;
		in.sample = in.range_sample = in.now;
		assert(sequence.step(in, cfg, output));
		assert(output.phase == morph_arm_setpoint_s::PHASE_OPENING);
	}

	// Once throttle requests takeoff, stalled clearance still aborts after takeoff_timeout.
	in.takeoff_requested = true;
	bool aborted = false;

	for (int i = 0; i < 450; ++i) {
		in.now += 20000;
		in.sample = in.range_sample = in.now;
		assert(sequence.step(in, cfg, output));

		if (output.phase == morph_arm_setpoint_s::PHASE_ABORT) {
			aborted = true;
			break;
		}
	}

	assert(aborted);

	// Verify manual mode helpers for Position/Altitude alongside Auto Takeoff/Land.
	morph_operation_s op{};
	op.action = morph_operation_s::TAKEOFF;
	assert(morph::takeoffActive(op, vehicle_status_s::NAVIGATION_STATE_AUTO_TAKEOFF, false));
	assert(morph::takeoffActive(op, vehicle_status_s::NAVIGATION_STATE_POSCTL, false));
	assert(morph::takeoffActive(op, vehicle_status_s::NAVIGATION_STATE_ALTCTL, false));
	assert(!morph::takeoffActive(op, vehicle_status_s::NAVIGATION_STATE_STAB, false));
	op.action = morph_operation_s::LAND;
	assert(morph::landingActive(op, vehicle_status_s::NAVIGATION_STATE_AUTO_LAND, false));
	assert(morph::landingActive(op, vehicle_status_s::NAVIGATION_STATE_POSCTL, false));
	assert(morph::landingActive(op, vehicle_status_s::NAVIGATION_STATE_ALTCTL, false));
	assert(!morph::landingActive(op, vehicle_status_s::NAVIGATION_STATE_STAB, false));
	std::printf("PASS: manual morph takeoff/landing state and timeout checks\n");
}
