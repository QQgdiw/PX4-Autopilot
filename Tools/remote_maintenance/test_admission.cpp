#include "Admission.hpp"
#include <cassert>
#include <cstdio>
#include <initializer_list>

int main()
{
	using namespace remote_maintenance;
	constexpr uint64_t now = 3000000;
	actuator_armed_s armed{};
	hybrid_vehicle_status_s hybrid{};
	vehicle_land_detected_s land{};
	m2006_motor_status_s wheels{};
	vehicle_status_s vehicle{};
	actuator_motors_s motors{};
	auto valid = [&]() { return admit(now, armed, hybrid, land, wheels, vehicle, motors); };
	assert(!valid()); // absent feedback is NEVER safe
	armed.timestamp = hybrid.timestamp = land.timestamp = wheels.timestamp = vehicle.timestamp = motors.timestamp = now;
	vehicle.is_quad_rover = true;
	land.landed = land.at_rest = true;
	hybrid.current_state = hybrid_vehicle_status_s::HYBRID_STATE_DRIVING;
	hybrid.actuator_backend = hybrid_vehicle_status_s::ACTUATOR_HX65;
	hybrid.sequence_state = hybrid_vehicle_status_s::SEQUENCE_STABLE_ROVER;
	hybrid.propulsion_owner = hybrid_vehicle_status_s::PROPULSION_ROVER;
	hybrid.position_confirmed = hybrid.position_valid = hybrid.actuator_online = hybrid.actuator_healthy = true;
	hybrid.actuator_config_verified = hybrid.propulsion_ready = hybrid.gear_online = hybrid.gear_healthy = true;

	for (unsigned i = 0; i < 2; ++i) { wheels.online[i] = true; wheels.feedback_timestamp[i] = now; }

	for (float &output : motors.control) { output = NAN; }

	assert(valid());

	for (uint64_t *stamp : {
		     &armed.timestamp, &hybrid.timestamp, &land.timestamp, &wheels.timestamp,
		     &vehicle.timestamp, &motors.timestamp, &wheels.feedback_timestamp[0], &wheels.feedback_timestamp[1]
	     }) {
		*stamp = 0; assert(!valid());
		*stamp = now + 1; assert(!valid());
		*stamp = now - 1000001; assert(!valid());
		*stamp = now;
	}

	for (bool *required : {
		     &vehicle.is_quad_rover, &land.landed, &land.at_rest, &hybrid.position_confirmed,
		     &hybrid.position_valid, &hybrid.actuator_online, &hybrid.actuator_healthy,
		     &hybrid.actuator_config_verified, &hybrid.propulsion_ready, &hybrid.gear_online,
		     &hybrid.gear_healthy, &wheels.online[0], &wheels.online[1]
	     }) {
		*required = false; assert(!valid()); *required = true;
	}

	for (bool *forbidden : {
		     &armed.armed, &armed.prearmed, &armed.in_esc_calibration_mode,
		     &vehicle.calibration_enabled, &vehicle.rc_calibration_in_progress
	     }) {
		*forbidden = true; assert(!valid()); *forbidden = false;
	}
	hybrid.fault_reason = 8; assert(!valid()); hybrid.fault_reason = 0;
	hybrid.sequence_fault = 3; assert(!valid()); hybrid.sequence_fault = 0;
	hybrid.actuator_protection_flags = 64; assert(!valid()); hybrid.actuator_protection_flags = 0;
	wheels.fault_flags = 2; assert(!valid()); wheels.fault_flags = 0;
	hybrid.position_normalized = NAN; assert(!valid()); hybrid.position_normalized = 1.f;
	hybrid.current_state = hybrid_vehicle_status_s::HYBRID_STATE_FLYING;
	assert(!valid()); // wrong sequence/owner
	hybrid.sequence_state = hybrid_vehicle_status_s::SEQUENCE_STABLE_QUAD;
	hybrid.propulsion_owner = hybrid_vehicle_status_s::PROPULSION_QUAD;
	assert(valid());
	hybrid.sequence_state = hybrid_vehicle_status_s::SEQUENCE_QUAD_WAIT_AIRBORNE;
	assert(!valid()); // pending auto-gear sequence is not a completed maintenance state
	hybrid.sequence_state = hybrid_vehicle_status_s::SEQUENCE_STABLE_QUAD;

	for (unsigned i = 0; i < 2; ++i) {
		wheels.measured_rpm[i] = 31.f; assert(!valid());
		wheels.measured_rpm[i] = -31.f; assert(!valid());
		wheels.measured_rpm[i] = NAN; assert(!valid());
		wheels.measured_rpm[i] = 0.f;
		wheels.current_command[i] = 1; assert(!valid()); wheels.current_command[i] = 0;
	}

	for (float &output : motors.control) {
		output = 0.1f; assert(!valid()); output = -0.1f; assert(!valid());
		output = INFINITY; assert(!valid()); output = NAN;
	}

	assert(valid());
	puts("Admission: missing/stale/future/armed/moving/fault/protection/gear/owner/outputs PASS");
	hx8_servo_status_s gear{};
	hx65_servo_status_s pair{};
	assert(!admit_hx(now, hybrid_vehicle_status_s::ACTUATOR_HX65, gear, pair));
	assert(admit_hx(now, hybrid_vehicle_status_s::ACTUATOR_PWM, gear, pair));
	gear.timestamp = gear.timestamp_sample = gear.last_valid_response = now;
	gear.online = gear.healthy = gear.config_verified = true;
	assert(admit_hx(now, hybrid_vehicle_status_s::ACTUATOR_HX8, gear, pair));
	gear.persistent_write_active = true;
	assert(!admit_hx(now, hybrid_vehicle_status_s::ACTUATOR_HX8, gear, pair));
	gear.persistent_write_active = false;
	gear.status_flags = hx8_servo_status_s::STATUS_COMMAND_EXECUTING;
	assert(!admit_hx(now, hybrid_vehicle_status_s::ACTUATOR_HX8, gear, pair));
	gear.status_flags = 0;
	gear.timestamp_sample = now - 1000001;
	assert(!admit_hx(now, hybrid_vehicle_status_s::ACTUATOR_HX8, gear, pair));
	gear.timestamp_sample = now;
	pair.timestamp = pair.left_last_valid_response = pair.right_last_valid_response = now;
	pair.left_online = pair.right_online = pair.left_healthy = pair.right_healthy = true;
	pair.left_config_verified = pair.right_config_verified = pair.motion_config_valid = true;
	pair.left_position_valid = pair.right_position_valid = true;
	assert(admit_hx(now, hybrid_vehicle_status_s::ACTUATOR_HX65, gear, pair));
	pair.left_moving = true;
	assert(!admit_hx(now, hybrid_vehicle_status_s::ACTUATOR_HX65, gear, pair));
	pair.left_moving = false;
	pair.right_last_valid_response = 0;
	assert(!admit_hx(now, hybrid_vehicle_status_s::ACTUATOR_HX65, gear, pair));
	puts("Raw HX admission: absent/stale/executing/persistent-write/pair-moving PASS");
}
