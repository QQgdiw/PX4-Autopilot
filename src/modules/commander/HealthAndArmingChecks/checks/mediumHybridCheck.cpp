// SPDX-License-Identifier: BSD-3-Clause
#include "mediumHybridCheck.hpp"
#include <parameters/param.h>
#include <px4_platform_common/events.h>
#include <cstdio>

namespace
{
int setting(const char *name)
{
	int32_t value{};
	const param_t id = param_find(name);
	return id != PARAM_INVALID && param_get(id, &value) == PX4_OK ? value : INT32_MIN;
}

bool outputSetupValid()
{
	unsigned rotor_mask = 0;
	unsigned wheel_mask = 0;
	unsigned right_wheels = 0;

	for (unsigned i = 0; i < 8; ++i) {
		char name[16];
		snprintf(name, sizeof(name), "PWM_MAIN_FUNC%u", i + 1);
		const int function = setting(name);

		if (i < 4) {
			if (function < 101 || function > 104) {
				return false;
			}

			rotor_mask |= 1u << (function - 101);

		} else {
			if (function < 105 || function > 108) {
				return false;
			}

			wheel_mask |= 1u << (function - 105);

			if (function == 105 || function == 107) {
				++right_wheels;
			}
		}
	}

	const int common_rate = setting("PWM_MAIN_TIM0");

	for (unsigned i = 0; i < 3; ++i) {
		char name[16];
		snprintf(name, sizeof(name), "PWM_MAIN_TIM%u", i);
		const int timer = setting(name);

		if (timer != common_rate || (timer != -3 && timer != -4)) {
			return false;
		}
	}

	// Earlier medium airframes mirrored Motor5/6 on the rear wheels.
	const bool wheels_valid = wheel_mask == 15 || (wheel_mask == 3 && right_wheels == 2);
	const int allocator = setting("CA_AIRFRAME");
	const int morph_mode = setting("MORPH_MODE");
	const bool geometry_valid = morph_mode == 2 ? allocator == 16 : (allocator == 0 || allocator == 16);
	return rotor_mask == 15 && wheels_valid
	       && geometry_valid && setting("CA_ROTOR_COUNT") == 4 && setting("CA_R_REV") == 0
	       && setting("DSHOT_3D_ENABLE") == 0
	       && setting("SP15_PORT") > 0 && setting("RC_MAP_TRANS_SW") > 0;
}
}

void MediumHybridCheck::checkAndReport(const Context &context, Report &reporter)
{
	using S = hybrid_vehicle_status_s;
	S status{};
	const bool have_status = _hybrid_status.copy(&status) && status.timestamp
				 && hrt_elapsed_time(&status.timestamp) < 300000;
	const bool flying = status.current_state == S::HYBRID_STATE_FLYING || status.morph_rotor_owner;
	const bool driving = status.current_state == S::HYBRID_STATE_DRIVING;
	const bool valid = have_status && status.actuator_backend == S::ACTUATOR_SP15D
			   && (driving || flying) && status.propulsion_ready && status.fault_reason == S::TRANSFORM_FAULT_NONE;
	const bool confirmed = status.actuator_config_verified && status.actuator_online && status.position_confirmed;

	if (!valid || (!confirmed && !(context.isArmed() && flying))) {
		reporter.armingCheckFailure(NavModes::All, health_component_t::system,
					    events::ID("check_medium_arms"), events::Log::Error, "Medium hybrid arms unconfirmed");
		reporter.clearCanRunBits(NavModes::All);
	}

	if (valid && driving && !status.morph_rotor_owner) {
		using V = vehicle_status_s;
		const uint32_t ground_modes = (1u << V::NAVIGATION_STATE_MANUAL) | (1u << V::NAVIGATION_STATE_POSCTL)
					      | (1u << V::NAVIGATION_STATE_AUTO_MISSION) | (1u << V::NAVIGATION_STATE_AUTO_LOITER)
					      | (1u << V::NAVIGATION_STATE_AUTO_RTL) | (1u << V::NAVIGATION_STATE_ACRO)
					      | (1u << V::NAVIGATION_STATE_OFFBOARD) | (1u << V::NAVIGATION_STATE_STAB);
		const uint32_t takeoff = setting("MORPH_MODE") == 2
					 ? ((1u << V::NAVIGATION_STATE_AUTO_TAKEOFF)
					    | (1u << V::NAVIGATION_STATE_ALTCTL)
					    | (1u << V::NAVIGATION_STATE_POSITION_SLOW))
					 : 0;
		const auto blocked = static_cast<NavModes>(~(ground_modes | takeoff));
		reporter.clearArmingBits(blocked);
		reporter.clearCanRunBits(blocked);
	}

	if (!context.isArmed() && (context.status().system_type != S::MAV_TYPE_QUAD_ROVER || !outputSetupValid())) {
		reporter.armingCheckFailure(NavModes::All, health_component_t::system,
					    events::ID("check_medium_config"), events::Log::Error, "Medium hybrid output or RC configuration invalid");
		reporter.clearCanRunBits(NavModes::All);
	}
}
