#pragma once
#include <lib/morph/MorphGeometry.hpp>

#include "ActuatorEffectivenessMultirotor.hpp"
#include <uORB/topics/morph_arm_feedback.h>

#ifdef CONFIG_MC_POS_CONTROL_MORPH
#include <lib/morph/MorphArmState.hpp>
#include <lib/morph/MorphMotorGate.hpp>
#include <uORB/topics/vehicle_land_detected.h>
#endif

// Reference positions use the fully extended frame. CAD hinge-to-hub offsets
// are in FRD. Update the configured reference arms by the measured motion.
class ActuatorEffectivenessMorph final : public ActuatorEffectivenessMultirotor
{
public:
	using ActuatorEffectivenessMultirotor::ActuatorEffectivenessMultirotor;
	const char *name() const override { return "Articulated quadrotor"; }

#ifdef CONFIG_MC_POS_CONTROL_MORPH
	void updateSetpoint(const matrix::Vector<float, NUM_AXES> &control_sp, int matrix_index,
			    ActuatorVector &actuator_sp, const ActuatorVector &actuator_min, const ActuatorVector &actuator_max) override
	{
		morph_arm_feedback_s feedback{};
		morph_operation_s operation{};
		vehicle_status_s status{};
		vehicle_land_detected_s land{};
		_feedback.copy(&feedback);
		_operation.copy(&operation);
		_status.copy(&status);
		_land.copy(&land);
		const bool enabled = _motor_gate.update(_param_morph_mode.get() == 2,
							status.arming_state == vehicle_status_s::ARMING_STATE_ARMED,
							!land.timestamp || land.landed,
							morph::takeoffActive(operation, status.nav_state, status.failsafe),
							morph::at(feedback, hrt_absolute_time(), 0.f));
		// Use the allocator's motor-stop path (NaN -> disarmed output), not zero
		// thrust, which output drivers map to armed idle. This also covers SITL.
		_stopped_motors_mask_due_to_flight_phase = enabled ? 0 : 0xf;
	}
#endif

	bool getEffectivenessMatrix(Configuration &config, EffectivenessUpdateReason reason) override
	{
		morph_arm_feedback_s sample{};

		if (_feedback.update(&sample) && sample.valid_mask == 3 && sample.timestamp_sample > _last_sample
		    && hrt_elapsed_time(&sample.timestamp_sample) < 150_ms
		    && validAngle(sample.angle[0]) && validAngle(sample.angle[1])) {
			_last_sample = sample.timestamp_sample;
			_angle[0] = math::constrain(sample.angle[0], 0.f, morph::Folded);
			_angle[1] = math::constrain(sample.angle[1], 0.f, morph::Folded);

		} else if (reason == EffectivenessUpdateReason::NO_EXTERNAL_UPDATE) {
			return false;
		}

		const int count = computeMatrix(config.effectiveness_matrices[config.selected_matrix], _angle[0], _angle[1]);

		if (count != 4) {
			return false;
		}

		config.actuatorsAdded(ActuatorType::MOTORS, count);
		return true;
	}

	bool getNormalizationReference(EffectivenessMatrix &reference, int matrix_index) override
	{
		return matrix_index == 0 && computeMatrix(reference, 0.f, 0.f) == 4;
	}

private:
	int computeMatrix(EffectivenessMatrix &matrix, float left_angle, float right_angle) const
	{
		auto geometry = _mc_rotors.geometry();

		if (geometry.num_rotors != 4) {
			return 0;
		}

		for (int i = 0; i < 4; ++i) {
			const bool right = i == 0 || i == 3;
			const float side = right ? 1.f : -1.f;
			const float angle = side * (right ? right_angle : left_angle);
			const float s = sinf(angle);
			const float c = cosf(angle);
			const float y = side * 0.015f;
			const float z = -0.00485f;
			geometry.rotors[i].position(1) += (c - 1.f) * y - s * z;
			geometry.rotors[i].position(2) += s * y + (c - 1.f) * z;
			geometry.rotors[i].axis = matrix::Vector3f(0.f, s, -c);
		}

		matrix.setZero();
		const int count = ActuatorEffectivenessRotors::computeEffectivenessMatrix(geometry, matrix);

		// The position controller requests vertical body thrust; four motors
		// cannot independently track lateral force as a fifth control axis.
		for (int i = 0; i < count; ++i) {
			matrix(4, i) = 0.f;
		}

		return count;
	}

	static bool validAngle(float angle) { return PX4_ISFINITE(angle) && angle >= -0.03f && angle <= (morph::Folded + 0.03f); }
	uORB::Subscription _feedback{ORB_ID(morph_arm_feedback)};
	uint64_t _last_sample{};
	float _angle[2] {};

#ifdef CONFIG_MC_POS_CONTROL_MORPH
	morph::MotorGate _motor_gate;
	uORB::Subscription _operation{ORB_ID(morph_operation)};
	uORB::Subscription _status{ORB_ID(vehicle_status)};
	uORB::Subscription _land{ORB_ID(vehicle_land_detected)};
	DEFINE_PARAMETERS(
		(ParamInt<px4::params::MORPH_MODE>) _param_morph_mode
	)
#endif
};
