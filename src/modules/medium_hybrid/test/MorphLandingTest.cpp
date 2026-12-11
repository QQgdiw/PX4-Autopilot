// SPDX-License-Identifier: BSD-3-Clause
#include <px4_platform_common/defines.h>
#include <visibility.h>
#include <lib/morph/MorphArmState.hpp>
#include <modules/mc_pos_control/MorphSequence.hpp>
#include <cassert>
#include <cstdio>
#include <initializer_list>

static void manualLandingFoldCompletion()
{
	const uint64_t now = 1000000;
	morph_arm_feedback_s feedback{};
	feedback.timestamp_sample = now;
	feedback.valid_mask = 3;
	feedback.angle[0] = feedback.angle[1] = morph::Folded;

	for (const uint8_t mode : {
		     vehicle_status_s::NAVIGATION_STATE_POSCTL,
		     vehicle_status_s::NAVIGATION_STATE_ALTCTL, vehicle_status_s::NAVIGATION_STATE_POSITION_SLOW
	     }) {
		assert(!morph::manualLandingFoldComplete(feedback, now, mode, false));
		assert(morph::manualLandingFoldComplete(feedback, now, mode, true));

		// The target or one finished arm is insufficient: both measured arms must arrive.
		feedback.angle[0] = morph::Folded - .04f;
		assert(!morph::manualLandingFoldComplete(feedback, now, mode, true));
		feedback.angle[0] = morph::Folded;
		feedback.angle[1] = morph::Folded - .04f;
		assert(!morph::manualLandingFoldComplete(feedback, now, mode, true));
		feedback.angle[1] = morph::Folded - .02f;
		assert(morph::manualLandingFoldComplete(feedback, now, mode, true));
		feedback.angle[1] = morph::Folded;
	}

	// Auto landing retains its speed limit even after folding has finished.
	assert(!morph::manualLandingFoldComplete(feedback, now, vehicle_status_s::NAVIGATION_STATE_AUTO_LAND, true));
	assert(!morph::manualLandingFoldComplete(feedback, now, vehicle_status_s::NAVIGATION_STATE_STAB, true));
	feedback.valid_mask = 1;
	assert(!morph::manualLandingFoldComplete(feedback, now, vehicle_status_s::NAVIGATION_STATE_POSCTL, true));
	feedback.valid_mask = 3;
	feedback.timestamp_sample = now - 150000;
	assert(!morph::manualLandingFoldComplete(feedback, now, vehicle_status_s::NAVIGATION_STATE_POSCTL, true));
	feedback.timestamp_sample = now + 1;
	assert(!morph::manualLandingFoldComplete(feedback, now, vehicle_status_s::NAVIGATION_STATE_POSCTL, true));
	feedback.timestamp_sample = now;
	feedback.angle[1] = NAN;
	assert(!morph::manualLandingFoldComplete(feedback, now, vehicle_status_s::NAVIGATION_STATE_POSCTL, true));
	std::printf("PASS: manual descent release requires final fold and fresh bilateral feedback; auto unchanged\n");
}

static void timedEndpoints()
{
	using O = MorphSequence::Output;
	MorphSequence sequence;
	MorphSequence::Config cfg{2, 0.f, morph::Folded, 0.f, -1.f, .5f, .74f, .40f};
	cfg.open_ms = 1400;
	cfg.fold_ms = 1600;
	MorphSequence::Input in{1000000, 0, 0, 0.f, 0.f, .45f, 0.f, .01f, true, true, false, false, true, true, true, -.45f, 0};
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
	in.range = .39f;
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

// A confirmed approach must cross the height limit before commanding the timed stroke.
static void timedDescent(bool manual)
{
	MorphSequence seq;
	MorphSequence::Config cfg{2, 0.f, morph::Folded, 0.f, -1.f, .5f, .74f, .40f};
	cfg.open_ms = cfg.fold_ms = 1500;
	MorphSequence::Input in{1000000, 0, 0, 0.f, 0.f, .60f, .20f, .01f, true, true, false, false, true, true, true, -.60f, 0};
	in.manual_landing = in.pilot_descending = manual;
	MorphSequence::Output out{};

	for (int i = 0; i < 140; ++i) {
		in.now += 10000;
		in.sample = in.range_sample = in.now;
		const float height = .60f - i * in.vz * in.dt;
		in.range = (i == 50) ? .35f : height; // one spurious short return above the trigger
		in.z = -height;
		assert(seq.step(in, cfg, out));

		if (out.phase == MorphSequence::Output::PHASE_FINAL) {
			assert(height <= cfg.end_range && height > cfg.end_range - .005f);
			assert(out.move_time_ms == 1500);
			const float end_height = height - in.vz * out.move_time_ms * .001f;
			assert(std::fabs(end_height - .10f) < .005f);
			std::printf("PASS: %s timed fold commanded at %.3f m, nominal finish %.3f m\n",
				    manual ? "manual" : "auto", double(height), double(end_height));
			return;
		}
	}

	assert(false && "did not trigger timed fold");
}

int main()
{
	manualLandingFoldCompletion();
	timedEndpoints();
	timedDescent(false);
	timedDescent(true);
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
