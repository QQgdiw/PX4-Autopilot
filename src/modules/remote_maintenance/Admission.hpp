#pragma once
#include <math.h>
#include <uORB/topics/actuator_armed.h>
#include <uORB/topics/actuator_motors.h>
#include <uORB/topics/hybrid_vehicle_status.h>
#include <uORB/topics/m2006_motor_status.h>
#include <uORB/topics/vehicle_land_detected.h>
#include <uORB/topics/vehicle_status.h>
#include <uORB/topics/hx8_servo_status.h>
#include <uORB/topics/hx65_servo_status.h>

namespace remote_maintenance
{
inline bool fresh(uint64_t timestamp, uint64_t now)
{
	// Commander unchanged-state publication is 2 Hz.
	return timestamp && timestamp <= now && now - timestamp <= 1000000;
}

inline bool admit_hx(uint64_t now, uint8_t backend, const hx8_servo_status_s &gear,
		     const hx65_servo_status_s &pair)
{
	if (backend == hybrid_vehicle_status_s::ACTUATOR_PWM) { return true; }

	if (!fresh(gear.timestamp, now) || !fresh(gear.timestamp_sample, now) || !fresh(gear.last_valid_response, now)
	    || !gear.online || !gear.healthy || !gear.config_verified || gear.persistent_write_active
	    || !__builtin_isfinite(gear.angle_deg) || gear.protection_flags
	    || (gear.status_flags & hx8_servo_status_s::STATUS_COMMAND_EXECUTING)) { return false; }

	if (backend == hybrid_vehicle_status_s::ACTUATOR_HX65) {
		return fresh(pair.timestamp, now) && fresh(pair.left_last_valid_response, now)
		       && fresh(pair.right_last_valid_response, now) && pair.left_online && pair.right_online
		       && pair.left_healthy && pair.right_healthy && pair.left_config_verified && pair.right_config_verified
		       && pair.motion_config_valid && pair.left_position_valid && pair.right_position_valid
		       && !pair.left_moving && !pair.right_moving && !pair.left_error_flags && !pair.right_error_flags;
	}

	return backend == hybrid_vehicle_status_s::ACTUATOR_HX8;
}

inline bool admit(uint64_t now, const actuator_armed_s &armed, const hybrid_vehicle_status_s &hybrid,
		  const vehicle_land_detected_s &land, const m2006_motor_status_s &wheels,
		  const vehicle_status_s &vehicle, const actuator_motors_s &motors)
{
	if (!fresh(armed.timestamp, now) || !fresh(hybrid.timestamp, now) || !fresh(land.timestamp, now)
	    || !fresh(wheels.timestamp, now) || !fresh(vehicle.timestamp, now) || !fresh(motors.timestamp, now)) { return false; }

	if (armed.armed || armed.prearmed || armed.in_esc_calibration_mode || !land.landed || !land.at_rest
	    || !vehicle.is_quad_rover || vehicle.calibration_enabled || vehicle.rc_calibration_in_progress) { return false; }

	if ((hybrid.current_state != hybrid_vehicle_status_s::HYBRID_STATE_FLYING
	     && hybrid.current_state != hybrid_vehicle_status_s::HYBRID_STATE_DRIVING)
	    || hybrid.fault_reason || hybrid.sequence_fault || !hybrid.position_confirmed || !hybrid.position_valid
	    || !__builtin_isfinite(hybrid.position_normalized) || hybrid.actuator_backend > hybrid_vehicle_status_s::ACTUATOR_HX65
	    || !hybrid.actuator_online || !hybrid.actuator_healthy || !hybrid.actuator_config_verified
	    || hybrid.actuator_protection_flags || !hybrid.propulsion_ready || wheels.fault_flags) { return false; }

	if (hybrid.actuator_backend == hybrid_vehicle_status_s::ACTUATOR_HX65) {
		const bool quad = hybrid.current_state == hybrid_vehicle_status_s::HYBRID_STATE_FLYING;

		if (!hybrid.gear_online || !hybrid.gear_healthy
		    || hybrid.sequence_state != (quad ? hybrid_vehicle_status_s::SEQUENCE_STABLE_QUAD :
						 hybrid_vehicle_status_s::SEQUENCE_STABLE_ROVER)
		    || hybrid.propulsion_owner != (quad ? hybrid_vehicle_status_s::PROPULSION_QUAD :
						   hybrid_vehicle_status_s::PROPULSION_ROVER)) { return false; }
	}

	for (unsigned i = 0; i < 2; ++i) {
		if (!wheels.online[i] || !fresh(wheels.feedback_timestamp[i], now) || !__builtin_isfinite(wheels.measured_rpm[i])
		    || fabsf(wheels.measured_rpm[i]) > 30.f || wheels.current_command[i] != 0) { return false; }
	}

	for (float output : motors.control) {
		// NaN is the explicit disabled output; infinities are malformed, not idle.
		if (__builtin_isinf(output) || (__builtin_isfinite(output) && fabsf(output) > 0.001f)) { return false; }
	}

	return true;
}
}
