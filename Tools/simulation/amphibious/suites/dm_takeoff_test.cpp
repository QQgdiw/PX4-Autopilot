// SPDX-License-Identifier: BSD-3-Clause
#include <visibility.h>
#include <control_allocation/control_allocation/ControlAllocationPseudoInverse.hpp>
#include <modules/mc_pos_control/MorphSequence.hpp>
#include <cassert>
#include <cmath>
#include <cstdio>
#include <initializer_list>

using Matrix = matrix::Matrix<float, 6, 16>;
using Vector = ControlAllocation::ActuatorVector;
using Control = matrix::Vector<float, 6>;

// Geometry and reaction-torque coefficients recorded in the 10_02_28 ULog.
static Matrix geometry(float degrees, float km)
{
	Matrix e{};

	for (int i = 0; i < 4; ++i) {
		const float side = (i == 0 || i == 3) ? 1.f : -1.f;
		const float a = degrees * 0.01745329252f * side;
		const float s = std::sin(a), c = std::cos(a);
		matrix::Vector3f p{(i == 0 || i == 2) ? .1131835f : -.1068165f, side > 0 ? .09534f : -.097564f, .003153f};
		p(1) += (c - 1) * side * .015f + s * .00485f;
		p(2) += s * side * .015f - (c - 1) * .00485f;
		const matrix::Vector3f axis{0.f, s, -c};
		const matrix::Vector3f moment = 6.5f * p.cross(axis) - 6.5f * (i < 2 ? km : -km) * axis;

		for (int k = 0; k < 3; ++k) { e(k, i) = moment(k); }

		e(5, i) = -6.5f * c;
	}

	return e;
}

static void allocationTest()
{
	for (float km : {.015f, .05f}) {
		ControlAllocationPseudoInverse original, morph;
		original.setNormalizeRPY(true);
		morph.setNormalizeRPY(true);
		morph.setNormalizeRollPitchOnGeometryUpdate(true);
		Vector zero{};
		Control torque{};
		torque(1) = .1f;

		for (auto *ca : {&original, &morph}) {
			ca->setControlSetpoint(torque);
			ca->setEffectivenessMatrix(geometry(0, km), zero, zero, 4, true);
			ca->allocate();
		}
		const Vector open = original.getActuatorSetpoint();
		assert(Vector(open - morph.getActuatorSetpoint()).norm() < 1e-6f);

		for (int angle = 0; angle <= 45; ++angle) {
			for (auto *ca : {&original, &morph}) {
				ca->setEffectivenessMatrix(geometry(angle, km), zero, zero, 4, false);
				ca->setControlSetpoint(torque);
				ca->allocate();
			}
			const Vector pitch = morph.getActuatorSetpoint();
			assert(pitch.norm() <= .142f); // normalized differential for a 0.1 command
			assert(pitch(0) > 0 && pitch(2) > 0 && pitch(1) < 0 && pitch(3) < 0);
			assert(Control(morph.getAllocatedControl() - torque).norm() < 1e-4f);

			if (angle == 45) {
				std::printf("KM=%.3f pitch motor-1 differential: open %.6f, old folded %.6f, fixed folded %.6f\n",
					    double(km), double(open(0)), double(original.getActuatorSetpoint()(0)), double(pitch(0)));
			}

			Control collective{};
			collective(5) = -.2f;

			for (auto *ca : {&original, &morph}) { ca->setControlSetpoint(collective); ca->allocate(); }
			assert(Vector(original.getActuatorSetpoint() - morph.getActuatorSetpoint()).norm() < 1e-5f);
		}

		// Returning to full extension restores the original mixer exactly.
		morph.setEffectivenessMatrix(geometry(0, km), zero, zero, 4, false);
		morph.setControlSetpoint(torque);
		morph.allocate();
		assert(Vector(open - morph.getActuatorSetpoint()).norm() < 1e-6f);
		// Geometry updates must not cancel a queued configuration normalization.
		ControlAllocationPseudoInverse pending;
		pending.setNormalizeRPY(true);
		pending.setEffectivenessMatrix(geometry(0, km), zero, zero, 4, true);
		pending.setEffectivenessMatrix(geometry(0, km), zero, zero, 4, false);
		pending.setControlSetpoint(torque);
		pending.allocate();
		assert(Vector(open - pending.getActuatorSetpoint()).norm() < 1e-6f);

		// An actuator fault must freeze normalization, rather than amplify remaining motors.
		for (auto *ca : {&original, &morph}) {
			ca->setEffectivenessMatrix(geometry(0, km), zero, zero, 4, true);
			ca->setControlSetpoint(torque);
			ca->allocate();
			ca->setHadActuatorFailure(true);
			ca->setEffectivenessMatrix(geometry(45, km), zero, zero, 4, false);
			ca->allocate();
		}
		assert(Vector(original.getActuatorSetpoint() - morph.getActuatorSetpoint()).norm() < 1e-6f);
	}
	std::puts("PASS: allocation sweep, unchanged collective, open-pose equivalence, pending configuration");
}

static void normalizationReferenceTest()
{
	Vector zero{};
	Control request{};
	request(0) = .03f;
	request(1) = -.04f;
	request(2) = .02f;
	request(5) = -.2f;

	for (float km : {.015f, .05f}) {
		ControlAllocationPseudoInverse open_boot, folded_boot;

		for (auto *ca : {&open_boot, &folded_boot}) {
			ca->setNormalizeRPY(true);
			ca->setNormalizeRollPitchOnGeometryUpdate(true);
			ca->setControlSetpoint(request);
		}

		// Same vehicle, different boot poses: configuration updates must not change units.
		open_boot.setEffectivenessMatrix(geometry(0, km), zero, zero, 4, true);
		open_boot.setNormalizationReference(geometry(0, km));
		open_boot.allocate();
		folded_boot.setEffectivenessMatrix(geometry(44, km), zero, zero, 4, true);
		folded_boot.setNormalizationReference(geometry(0, km));
		folded_boot.allocate();

		for (int angle : {44, 45, 22, 0, 44, 0}) {
			open_boot.setEffectivenessMatrix(geometry(angle, km), zero, zero, 4, false);
			open_boot.allocate();
			folded_boot.setEffectivenessMatrix(geometry(angle, km), zero, zero, 4, true);
			folded_boot.setNormalizationReference(geometry(0, km));
			// A feedback update before allocation must retain the reference normalization.
			folded_boot.setEffectivenessMatrix(geometry(angle, km), zero, zero, 4, false);
			folded_boot.allocate();
			assert(Vector(open_boot.getActuatorSetpoint() - folded_boot.getActuatorSetpoint()).norm() < 1e-5f);
			assert((folded_boot.getEffectivenessMatrix() - geometry(angle, km)).abs().max() < 1e-6f);
			assert(Control(folded_boot.getAllocatedControl() - request).norm() < 1e-4f);
		}

		Control thrust{};
		thrust(5) = -.2f;
		folded_boot.setEffectivenessMatrix(geometry(45, km), zero, zero, 4, true);
		folded_boot.setNormalizationReference(geometry(0, km));
		folded_boot.setControlSetpoint(thrust);
		folded_boot.allocate();
		float sum = 0.f;

		for (int i = 0; i < 4; ++i) { sum += folded_boot.getActuatorSetpoint()(i); }

		assert(std::fabs(sum / 4.f - .2f * std::sqrt(2.f)) < 1e-4f);

		// Genuine geometry/CT/KM changes refresh the full-extension reference too.
		Matrix reference = geometry(0, .03f) * 1.2f;
		Matrix current = geometry(44, .03f) * 1.2f;
		reference.row(0) *= 1.1f;
		current.row(0) *= 1.1f;
		ControlAllocationPseudoInverse fresh;
		fresh.setNormalizeRPY(true);
		fresh.setNormalizeRollPitchOnGeometryUpdate(true);

		for (auto *ca : {&fresh, &folded_boot}) {
			ca->setEffectivenessMatrix(current, zero, zero, 4, true);
			ca->setNormalizationReference(reference);
			ca->setControlSetpoint(request);
			ca->allocate();
		}

		assert(Vector(fresh.getActuatorSetpoint() - folded_boot.getActuatorSetpoint()).norm() < 1e-5f);
		// A reference refresh must never defeat the motor-failure normalization freeze.
		// This includes a failure detected between queuing the reference and allocation.
		fresh.setNormalizationReference(geometry(0, .1f));

		for (auto *ca : {&fresh, &folded_boot}) { ca->setHadActuatorFailure(true); }

		folded_boot.setNormalizationReference(geometry(0, .1f));
		fresh.allocate();
		folded_boot.allocate();
		assert(Vector(fresh.getActuatorSetpoint() - folded_boot.getActuatorSetpoint()).norm() < 1e-5f);
	}

	std::puts("PASS: reference normalization: folded boot, parameter refresh, unfolding, geometry change, failure freeze");
}

static void sequenceTest()
{
	static_assert(morph::Folded > .7853f && morph::Folded < .7855f, "Test the medium geometry");
	MorphSequence::Config cfg{2, 0.f, morph::Folded, 0.f, -1.f, .50f, .74f, .30f};
	cfg.open_ms = cfg.fold_ms = 1500;
	cfg.takeoff_timeout = 5.f;

	for (int scenario = 0; scenario < 5; ++scenario) {
		MorphSequence seq;
		MorphSequence::Output out{};
		MorphSequence::Input in{1000000, 1000000, 1000000, morph::Folded, morph::Folded, .06f, 0.f, .02f,
					true, true, true, true, false, true, true, 0.f, 0};
		assert(seq.step(in, cfg, out) && seq.permit_takeoff);

		for (int i = 1; i <= 260; ++i) {
			in.now = 1000000 + i * 20000;
			in.sample = in.range_sample = in.now;
			in.landed = scenario == 0; // false landed indication in the other cases

			if (scenario == 2 && i > 10) { in.feedback_valid = false; }

			if (scenario == 3 && i > 10) { in.range_sample = 0; }

			if (scenario == 4 && i > 10) { in.vz = -.3f; in.z = -.3f; in.range = .36f; }

			const bool published = seq.step(in, cfg, out);

			if (scenario == 4) {
				assert(published && out.phase != MorphSequence::Output::PHASE_ABORT);

			} else if (i >= 250) {
				assert(published && out.phase == MorphSequence::Output::PHASE_ABORT && !seq.permit_takeoff);
				assert(std::fabs(out.angle[0] - morph::Folded) < 1e-6f);

			} else if (published) {
				assert(out.phase != MorphSequence::Output::PHASE_ABORT);
			}
		}

		in.armed = false;
		in.taking_off = false;
		in.landed = true;
		in.feedback_valid = true;
		in.now += 20000;
		in.sample = in.range_sample = in.now;
		assert(seq.step(in, cfg, out) && out.phase == MorphSequence::Output::PHASE_GROUND);
		std::printf("PASS: takeoff watchdog scenario %d and disarm reset\n", scenario);
	}

	MorphSequence seq;
	MorphSequence::Output out{};
	MorphSequence::Input in{1000000, 1000000, 1000000, morph::Folded, morph::Folded, .06f, 0.f, .02f,
				true, true, true, true, false, true, true, 0.f, 0};
	assert(seq.step(in, cfg, out) && seq.permit_takeoff);
	in.now += 4900000;
	in.sample = in.range_sample = in.now;
	in.taking_off = false;
	assert(seq.step(in, cfg, out) && out.phase != MorphSequence::Output::PHASE_ABORT);
	in.now += 20000;
	in.sample = in.range_sample = in.now;
	in.taking_off = true;
	assert(seq.step(in, cfg, out) && seq.permit_takeoff);
	in.now += 200000;
	in.sample = in.range_sample = in.now;
	assert(seq.step(in, cfg, out) && out.phase != MorphSequence::Output::PHASE_ABORT);
	// Estimator resets must not renew the deadline for a stuck takeoff.
	in.z_reset_counter++;
	in.now += 4900000;
	in.sample = in.range_sample = in.now;
	assert(seq.step(in, cfg, out) && out.phase == MorphSequence::Output::PHASE_ABORT);
	std::puts("PASS: pilot cancellation, new takeoff deadline and estimator reset");
	seq.capture();
	in.now += 20000;
	in.sample = in.range_sample = in.now;
	in.z = -1.f;
	in.range = 1.06f;
	in.vz = -.3f;

	for (int i = 0; i < 20; ++i) {
		in.now += 20000;
		in.sample = in.range_sample = in.now;
		in.landed = i == 0;
		assert(seq.step(in, cfg, out) && out.phase == MorphSequence::Output::PHASE_OPENING);
	}

	std::puts("PASS: retry captures fresh clearance anchors instead of reusing the failed attempt");
}

static void groundRangeBlindZoneTest()
{
	MorphSequence::Config cfg{2, 0.f, morph::Folded, 0.f, -1.f, .50f, .74f, .30f};
	cfg.open_ms = cfg.fold_ms = 1500;
	cfg.takeoff_timeout = 5.f;
	MorphSequence seq;
	MorphSequence::Output out{};
	MorphSequence::Input in{1000000, 1000000, 0, morph::Folded, morph::Folded, NAN, 0.f, .02f,
				true, true, true, true, false, true, true, 0.f, 0};
	assert(seq.step(in, cfg, out) && seq.permit_takeoff);
	// Local climb alone cannot open arms; no valid range existed on the ground.
	in.landed = false;
	in.z = -.3f;
	in.vz = -.3f;

	for (int i = 0; i < 20; ++i) {
		in.now += 20000;
		in.sample = in.now;
		assert(seq.step(in, cfg, out) && out.phase == MorphSequence::Output::PHASE_OPENING);
	}

	// A first large return establishes an airborne baseline, not proof of clearance.
	in.range = .4f;

	for (int i = 0; i < 20; ++i) {
		in.now += 20000;
		in.sample = in.range_sample = in.now;
		assert(seq.step(in, cfg, out) && out.phase == MorphSequence::Output::PHASE_OPENING);
	}

	in.z = -.6f;
	in.range = .53f;

	for (int i = 0; i < 10; ++i) {
		in.now += 20000;
		in.sample = in.range_sample = in.now;
		assert(seq.step(in, cfg, out));

		if (i < 8) { assert(out.phase == MorphSequence::Output::PHASE_OPENING); }
	}

	assert(out.phase == MorphSequence::Output::PHASE_FLIGHT && std::fabs(out.angle[0]) < 1e-6f && out.move_time_ms == cfg.open_ms);

	// Missing, frozen, or stale ranging must abort within the original takeoff deadline.
	for (int scenario = 0; scenario < 3; ++scenario) {
		seq = MorphSequence{};
		in = {1000000, 1000000, 0, morph::Folded, morph::Folded, NAN, 0.f, .02f,
		      true, true, true, true, false, true, true, 0.f, 0
		     };
		assert(seq.step(in, cfg, out) && seq.permit_takeoff);

		for (int i = 1; i <= 250; ++i) {
			in.now += 20000;
			in.sample = in.now;
			in.landed = false;
			in.z = -.3f;
			in.vz = -.3f;

			if (scenario != 0) { in.range = .2f; in.range_sample = scenario == 1 ? in.now : 1000000; }

			assert(seq.step(in, cfg, out));

			if (i < 250) { assert(out.phase == MorphSequence::Output::PHASE_OPENING); }
		}

		assert(out.phase == MorphSequence::Output::PHASE_ABORT && !seq.permit_takeoff);
	}

	// Ground blind-zone handling never relaxes position, attitude or arm validity.
	for (int scenario = 0; scenario < 3; ++scenario) {
		seq = MorphSequence{};
		in = {1000000, 1000000, 0, morph::Folded, morph::Folded, NAN, 0.f, .02f,
		      true, true, true, true, false, true, true, 0.f, 0
		     };

		if (scenario == 0) { in.local_valid = false; }

		if (scenario == 1) { in.attitude_ok = false; }

		if (scenario == 2) { in.feedback_valid = false; }

		seq.step(in, cfg, out);
		assert(!seq.permit_takeoff);
	}

	std::puts("PASS: blind-zone liftoff, delayed range anchor, clearance gates and sensor-failure abort");
}

int main()
{
	allocationTest();
	normalizationReferenceTest();
	sequenceTest();
	groundRangeBlindZoneTest();
}
