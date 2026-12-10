// SPDX-License-Identifier: BSD-3-Clause
#include "Sp15Bus.hpp"
#include "ArmAssist.hpp"
#include "MotorRouting.hpp"
#include <lib/morph/MorphArmState.hpp>
#include <uORB/topics/vehicle_status.h>
#include <cstdio>
#include <cstring>
#include <pthread.h>
#include <cmath>
#include <drivers/drv_hrt.h>
#include <parameters/param.h>
#include <px4_platform_common/module.h>
#include <px4_platform_common/atomic.h>
#include <px4_platform_common/px4_work_queue/ScheduledWorkItem.hpp>
#include <uORB/Publication.hpp>
#include <uORB/Subscription.hpp>
#include <uORB/SubscriptionCallback.hpp>
#include <uORB/topics/actuator_armed.h>
#include <uORB/topics/actuator_motors.h>
#include <uORB/topics/hybrid_vehicle_status.h>
#include <uORB/topics/manual_control_switches.h>
#include <uORB/topics/offboard_control_mode.h>
#include <uORB/topics/vehicle_control_mode.h>
#include <uORB/topics/input_rc.h>
#include <uORB/topics/vehicle_land_detected.h>

using namespace time_literals;
using medium::Shape;

namespace
{
bool fresh(uint64_t now, uint64_t stamp, uint64_t limit)
{
	return stamp && stamp <= now && now - stamp <= limit;
}

int setting(const char *name)
{
	int32_t value{-1};
	const param_t id = param_find(name);
	return id != PARAM_INVALID && param_get(id, &value) == PX4_OK ? value : -1;
}

uint8_t stateCode(Shape shape)
{
	using S = hybrid_vehicle_status_s;

	switch (shape) {
	case Shape::Air:
		return S::HYBRID_STATE_FLYING;

	case Shape::Ground:
		return S::HYBRID_STATE_DRIVING;

	case Shape::Moving:
		return S::HYBRID_STATE_TRANSITIONING;

	case Shape::Fault:
		return S::HYBRID_STATE_TRANSITION_FAULT;

	default:
		return S::HYBRID_STATE_UNKNOWN;
	}
}
}

class MediumHybrid final : public ModuleBase, public px4::ScheduledWorkItem
{
public:
	static Descriptor desc;
	explicit MediumHybrid(const char *port) : ScheduledWorkItem(MODULE_NAME, px4::serial_port_to_wq(port)) {}
	~MediumHybrid() override
	{
		_mc.unregisterCallback();
		_rover.unregisterCallback();
		pthread_mutex_destroy(&_diag_lock);
	}

	static int task_spawn(int argc, char *argv[]);
	static int custom_command(int, char *[])
	{
		return print_usage();
	}
	static int print_usage(const char *reason = nullptr)
	{
		if (reason) {
			PX4_WARN("%s", reason);
		}

		PRINT_MODULE_USAGE_NAME("medium_hybrid", "controller");
		PRINT_MODULE_USAGE_COMMAND("start");
		PRINT_MODULE_USAGE_PARAM_STRING('d', nullptr, "<device>", "SP-15D bus", false);
		PRINT_MODULE_USAGE_DEFAULT_COMMANDS();
		return 0;
	}
	int print_status() override;
private:
	void Run() override;
	void publishStatus(uint64_t now, bool landed_fresh);
	void updateMorph(uint64_t now, bool inhibited, bool armed_fresh);
	void captureFeedbackFault(uint64_t now);
	bool start(const char *port);

	medium::Calibration _cal{{setting("SP15_L_AIR"), setting("SP15_R_AIR")},
		{setting("SP15_L_GND"), setting("SP15_R_GND")}, setting("SP15_TOL"), setting("SP15_MOVE_MS"),
		setting("SP15_TIMEOUT_MS"), setting("SP15_BST_EN"), setting("SP15_BST_OFF"),
		setting("SP15_BST_MS"), setting("SP15_STALL_MS"), setting("SP15_STALL_STEP")};
	medium::ArmAssist _assist;
	unsigned _assist_active_snapshot{}, _assist_used_snapshot{};
	medium::Sp15Bus _bus;
	pthread_mutex_t _diag_lock = PTHREAD_MUTEX_INITIALIZER;
	medium::Sp15Bus::Diagnostics _diag_snapshot{};
	struct FeedbackFault {
		uint64_t timestamp{}, elapsed_us{}, rc_last_signal{};
		bool rc_lost{}, rc_failsafe{};
		actuator_armed_s armed{};
		vehicle_land_detected_s land{};
		medium::Feedback servo{};
	};
	FeedbackFault _feedback_fault{}, _fault_snapshot{};
	char _port_name[32] {};
	medium::ArmState _state;
	uORB::SubscriptionCallbackWorkItem _mc{this, ORB_ID(actuator_motors_mc)};
	uORB::SubscriptionCallbackWorkItem _rover{this, ORB_ID(actuator_motors_rover)};
	uORB::Subscription _input_rc{ORB_ID(input_rc)};
	uORB::Subscription _switches{ORB_ID(manual_control_switches)};
	uORB::Subscription _landing{ORB_ID(vehicle_land_detected)};
	uORB::Subscription _arming{ORB_ID(actuator_armed)};
	uORB::Publication<actuator_motors_s> _motors{ORB_ID(actuator_motors)};
	uORB::Publication<hybrid_vehicle_status_s> _status{ORB_ID(hybrid_vehicle_status)};
	uORB::Subscription _external_sub{ORB_ID(actuator_motors_external)};
	uORB::Subscription _offboard_sub{ORB_ID(offboard_control_mode)};
	uORB::Subscription _control_mode_sub{ORB_ID(vehicle_control_mode)};
	actuator_motors_s _external{};
	offboard_control_mode_s _offboard{};
	vehicle_control_mode_s _control_mode{};
	actuator_motors_s _flight{};
	actuator_motors_s _ground{};
	vehicle_land_detected_s _land{};
	input_rc_s _rc{};
	actuator_armed_s _armed{};
	uint64_t _switch_time{};
	uint8_t _last_switch{};
	uint64_t _last_status{};
	uint64_t _last_io{};
	uint32_t _sequence{};
	px4::atomic<int> _left_readout{-1};
	px4::atomic<int> _right_readout{-1};
	uORB::Publication<morph_arm_feedback_s> _morph_feedback{ORB_ID(morph_arm_feedback)};
	uORB::Subscription _morph_operation_sub{ORB_ID(morph_operation)};
	uORB::Subscription _morph_target_sub{ORB_ID(morph_arm_setpoint)};
	uORB::Subscription _vehicle_sub{ORB_ID(vehicle_status)};
	morph_operation_s _operation{};
	morph_arm_setpoint_s _target{};
	vehicle_status_s _vehicle{};
	bool _morph_rotor_owner{};
	bool _armed_flight_latched{};
	uint64_t _last_arm_update{};
	uint64_t _feedback_stamp{};
	uint64_t _feedback_publication{};
	bool _timed_move{};
	int _last_reference[2] {-1, -1};
	uint64_t _drive_epoch{};
	bool _enabled{};
	bool _stopping{};
};

bool MediumHybrid::start(const char *port)
{
	snprintf(_port_name, sizeof(_port_name), "%s", port);

	if (!_bus.openPort(port, setting("SP15_L_ID"), setting("SP15_R_ID"), setting("SP15_1WIRE") == 1)) {
		PX4_ERR("SP-15D UART or IDs invalid");
		return false;
	}

	if (!_mc.registerCallback() || !_rover.registerCallback()) {
		return false;
	}

	ScheduleOnInterval(5_ms);
	return true;
}

ModuleBase::Descriptor MediumHybrid::desc{task_spawn, custom_command, print_usage};

int MediumHybrid::task_spawn(int argc, char *argv[])
{
	if (argc != 3 || strcmp(argv[1], "-d") || !argv[2][0]) {
		print_usage("expected start -d <device>");
		return PX4_ERROR;
	}

	auto *instance = new MediumHybrid(argv[2]);

	if (instance) {
		desc.object.store(instance);
		desc.task_id = task_id_is_work_queue;

		if (instance->start(argv[2])) {
			return PX4_OK;
		}
	}

	delete instance;
	desc.object.store(nullptr);
	desc.task_id = -1;
	return PX4_ERROR;
}

void MediumHybrid::Run()
{
	if (should_exit()) {
		if (_state.shape == Shape::Moving || _state.shape == Shape::Fault) {
			if (!_stopping) {
				_bus.stop();
				_stopping = true;
			}

			const auto now = hrt_absolute_time();

			if (_bus.stopPending(now)) {
				_bus.poll(now);
				return;
			}
		}

		ScheduleClear();
		_mc.unregisterCallback();
		_rover.unregisterCallback();
		exit_and_cleanup(desc);
		return;
	}

	_mc.update(&_flight);
	_rover.update(&_ground);
	_arming.update(&_armed);
	_landing.update(&_land);
	_input_rc.update(&_rc);
	manual_control_switches_s switches{};
	const bool switches_updated = _switches.update(&switches);
	_morph_operation_sub.update(&_operation);
	_morph_target_sub.update(&_target);
	_vehicle_sub.update(&_vehicle);
	_external_sub.update(&_external);
	_offboard_sub.update(&_offboard);
	_control_mode_sub.update(&_control_mode);

	// Subscribers can receive a newly timestamped sample while this work item runs.
	// Sample the comparison clock after copying all inputs used in this cycle.
	const uint64_t now = hrt_absolute_time();
	const bool armed_fresh = fresh(now, _armed.timestamp, 2_s);
	const bool disarmed = armed_fresh && !_armed.armed;
	const bool inhibited = _armed.lockdown || _armed.kill || _armed.termination;
	const bool landed_fresh = fresh(now, _land.timestamp, 2_s);
	const Shape previous = _state.shape;
	const bool link = !_rc.rc_lost && !_rc.rc_failsafe && fresh(now, _rc.timestamp_last_signal, 500_ms);

	if (!link) {
		_last_switch = 0;
	}

	if (_state.shape == Shape::Moving && (!disarmed || inhibited || !landed_fresh || !_land.landed || !link
					      || !_bus.feedback.fresh(now) || !_bus.feedback.positionMode(now))) {
		captureFeedbackFault(now);
		_bus.stop();
		_state.fail(medium::Fault::Feedback, now);
	}

	if (now - _last_io >= 5_ms) {
		_bus.prioritizePosition(_morph_rotor_owner || (_state.shape == Shape::Moving && _cal.boost_enabled == 1));
		if (!_bus.poll(now)) {
			if (_state.shape == Shape::Moving) {
				_state.fail(medium::Fault::Write, now);
			} else if (_timed_move) {
				_bus.stop();
				_timed_move = false;
				_last_reference[0] = _last_reference[1] = -1;
			}
		}

		_last_io = now;
	}

	const bool previous_owner = _morph_rotor_owner;
	updateMorph(now, inhibited, armed_fresh);
	if (_state.shape == Shape::Moving && !_morph_rotor_owner && disarmed && !inhibited && link
	    && landed_fresh && _land.landed && now - _state.started <= uint64_t(_cal.timeout_ms) * 1000) {
		const auto command = _assist.update(_cal, _bus.feedback, now);
		if (_assist.failed()) {
			captureFeedbackFault(now);
			_state.fail(medium::Fault::Feedback, now);
			PX4_ERR("Manual arm assist stopped: excessive arm mismatch");
		}
		for (unsigned i = 0; i < 2; ++i) {
			if ((command.mask & (1u << i)) && !_bus.moveOne(i, command.position[i], 100)) {
				_state.fail(medium::Fault::Write, now);
			}
		}
	}
	_state.observe(_cal, _bus.feedback, now, disarmed || _morph_rotor_owner, _assist.confirmed());

	if (previous == Shape::Moving && _state.fault == medium::Fault::Feedback && !_feedback_fault.timestamp) {
		// observe() can also detect an invalid mode in the reply just processed by poll().
		captureFeedbackFault(now);
	}

	if (switches_updated) {
		using RC = manual_control_switches_s;
		const uint8_t next = switches.transition_switch;
		const bool mapped = next == RC::SWITCH_POS_ON || next == RC::SWITCH_POS_OFF;
		const bool current = link && fresh(now, switches.timestamp_sample, 500_ms);

		if (!_morph_rotor_owner && mapped && current && _last_switch && _last_switch != next && fresh(now, _switch_time, 1500_ms)) {
			const Shape target = next == RC::SWITCH_POS_ON ? Shape::Ground : Shape::Air;

			if (_state.request(target, _cal, _bus.feedback, now, disarmed && landed_fresh && _land.landed && !inhibited)) {
				++_sequence;
				_assist.start(target, _cal, now);

				if (!_bus.move(target == Shape::Ground ? _cal.ground : _cal.air, _cal.travel_ms)) {
					_state.fail(medium::Fault::Write, now);
				}
			}
		}

		_last_switch = mapped && current ? next : 0;
		_switch_time = switches.timestamp_sample;
	}

	if (previous != Shape::Fault && _state.shape == Shape::Fault) {
		_bus.stop();
		_assist.cancel();
		PX4_ERR("Arm transition fault %d", int(_state.fault));
	}

	if (previous != _state.shape || previous_owner != _morph_rotor_owner || now - _last_status >= 50_ms) {
		publishStatus(now, landed_fresh);
		_last_status = now;
	}

	const Shape propulsion = _morph_rotor_owner ? Shape::Air : _state.shape;
	const bool enabled = _armed.armed && !inhibited && (armed_fresh || propulsion == Shape::Air)
			     && (!_morph_rotor_owner || _armed_flight_latched);

	if (enabled && (!_enabled || previous_owner != _morph_rotor_owner)) {
		_drive_epoch = now;
	}

	_enabled = enabled;
	const uint64_t epoch = _morph_rotor_owner ? _drive_epoch : math::max(_drive_epoch, _state.changed);
	const bool direct = _control_mode.flag_control_offboard_enabled && _offboard.direct_actuator;
	const bool allow_direct = _offboard.timestamp > epoch && fresh(now, _offboard.timestamp, 1_s)
				  && fresh(now, _control_mode.timestamp, 1_s) && _state.shape == Shape::Air;
	_motors.publish(medium::routeMotors(propulsion, enabled && (!direct || allow_direct), now, epoch,
					    direct ? _external : _flight, _ground));
}

void MediumHybrid::updateMorph(uint64_t now, bool inhibited, bool armed_fresh)
{
	const auto &bus = _bus.feedback;
	morph_arm_feedback_s feedback{};
	feedback.timestamp = now;
	feedback.timestamp_sample = math::min(bus.time[0], bus.time[1]);

	const bool valid = _cal.valid() && bus.fresh(now) && bus.positionMode(now) && _state.shape != Shape::Fault;

	for (int i = 0; i < 2; ++i) {
		feedback.angle[i] = valid ? morph::Folded * float(bus.position[i] - _cal.air[i])
				    / float(_cal.ground[i] - _cal.air[i]) : NAN;
	}

	feedback.valid_mask = valid ? 3 : 0;

	if (feedback.timestamp_sample != _feedback_stamp || now - _feedback_publication >= 50_ms) {
		_morph_feedback.publish(feedback);
		_feedback_stamp = feedback.timestamp_sample;
		_feedback_publication = now;
	}

	const bool healthy = morph::healthy(feedback, now);
	if (_timed_move && healthy && bus.matches(_last_reference, 1)) {
		_timed_move = false;
	}
	const bool takeoff = _operation.action == morph_operation_s::TAKEOFF;
	const bool landing = _operation.action == morph_operation_s::LAND;
	const bool recent_request = fresh(now, _operation.timestamp, 3_s);
	const bool stable = _state.shape == Shape::Ground || _state.shape == Shape::Air;
	const bool prepare = takeoff && recent_request && stable && healthy && !inhibited;
	const bool nav_fresh = fresh(now, _vehicle.timestamp, 1_s) && !_vehicle.failsafe;

	if (armed_fresh && !_armed.armed) {
		_armed_flight_latched = false;

	} else if (armed_fresh && _armed.armed && !inhibited && healthy && recent_request && nav_fresh
		   && ((prepare && morph::takeoffActive(_operation, _vehicle.nav_state, false))
		       || (landing && _state.shape == Shape::Air && morph::landingActive(_operation, _vehicle.nav_state, false)))) {
		_armed_flight_latched = true;
	}

	// Keep rotary-wing ownership through the maneuver, cancellation and landing.
	// Only disarm can return propulsion to the wheels.
	_morph_rotor_owner = _armed_flight_latched || prepare;
	const bool unfold_recover = _operation.action == morph_operation_s::MANUAL
				    && PX4_ISFINITE(_operation.angle) && _operation.angle <= 0.01f
				    && morph::manualFlightMode(_vehicle.nav_state) && !_land.landed;
	const bool active_mode = nav_fresh
				 && (morph::takeoffActive(_operation, _vehicle.nav_state, false)
				     || morph::landingActive(_operation, _vehicle.nav_state, false)
				     || unfold_recover);

	// Restrict SP-15D moves to the phases of the explicitly accepted operation.
	using T = morph_arm_setpoint_s;
	const bool allowed = takeoff ? (_target.phase == T::PHASE_OPENING || _target.phase == T::PHASE_FLIGHT)
			     : (landing ? (_target.phase == T::PHASE_PRELAND || _target.phase == T::PHASE_FINAL || _target.phase == T::PHASE_GROUND)
				: (unfold_recover && _target.phase == T::PHASE_HOLD));

	if (!allowed || !_morph_rotor_owner || !active_mode || !healthy || inhibited || !armed_fresh
	    || !fresh(now, _target.timestamp, 150_ms) || _target.timestamp < _operation.timestamp) {
		if (_timed_move) {
			_bus.stop();
			_timed_move = false;
		}
		_last_reference[0] = _last_reference[1] = -1;
		return;
	}

	if (!_target.move_time_ms && now - _last_arm_update < 100_ms) { return; }

	int pulse[2];

	for (int i = 0; i < 2; ++i) {
		const float angle = _target.angle[i];

		if (!PX4_ISFINITE(angle) || angle < 0.f || angle > morph::Folded) { return; }

		pulse[i] = _cal.air[i] + lroundf(angle / morph::Folded * (_cal.ground[i] - _cal.air[i]));
	}

	if ((pulse[0] != _last_reference[0] || pulse[1] != _last_reference[1]) && _bus.move(pulse, _target.move_time_ms ? _target.move_time_ms : 100)) {
		_timed_move = _target.move_time_ms != 0;
		_last_reference[0] = pulse[0];
		_last_reference[1] = pulse[1];
		_last_arm_update = now;
	}
}

void MediumHybrid::captureFeedbackFault(uint64_t now)
{
	_feedback_fault = {now, now - _state.started, _rc.timestamp_last_signal, _rc.rc_lost, _rc.rc_failsafe,
			   _armed, _land, _bus.feedback
			  };
}

void MediumHybrid::publishStatus(uint64_t now, bool landed_fresh)
{
	using S = hybrid_vehicle_status_s;
	S s{};
	s.timestamp = now;
	s.current_state = stateCode(_state.shape);
	s.target_state = _state.shape != Shape::Moving ? S::TARGET_NONE :
			 (_state.target == Shape::Air ? S::TARGET_FLYING : S::TARGET_DRIVING);
	s.actuator_backend = S::ACTUATOR_SP15D;
	s.sensor_source = S::SENSOR_SP15D;
	s.sensors_enabled = true;
	s.actuator_config_verified = _cal.valid() && _bus.feedback.positionMode(now);
	s.actuator_online = _bus.feedback.fresh(now);
	s.actuator_healthy = s.actuator_online && s.actuator_config_verified && _state.shape != Shape::Fault;
	s.position_valid = s.actuator_config_verified && s.actuator_online;
	s.position_normalized = NAN;
	s.gear_angle_deg = NAN;

	if (s.position_valid) {
		float sum = 0.f;

		for (int i = 0; i < 2; ++i) {
			sum += float(_bus.feedback.position[i] - _cal.air[i]) / float(_cal.ground[i] - _cal.air[i]);
		}

		s.position_normalized = 0.5f * sum;
		s.position_confirmed = (_state.shape == Shape::Air && _bus.feedback.matches(_cal.air, _cal.tolerance))
				       || (_state.shape == Shape::Ground && _bus.feedback.matches(_cal.ground, _cal.tolerance));
	}

	if (!_cal.valid()) {
		s.fault_reason = S::TRANSFORM_FAULT_INVALID_SERVO_CONFIG;
	}

	switch (_state.fault) {
	case medium::Fault::Feedback:
		s.fault_reason = S::TRANSFORM_FAULT_ACTUATOR_COMMUNICATION;
		break;

	case medium::Fault::Timeout:
		s.fault_reason = S::TRANSFORM_FAULT_TRANSITION_TIMEOUT;
		break;

	case medium::Fault::Write:
		s.fault_reason = S::TRANSFORM_FAULT_ACTUATOR_COMMAND_REJECTED;
		break;

	default:
		break;
	}

	s.sequence_state = _state.shape == Shape::Ground ? S::SEQUENCE_STABLE_ROVER : S::SEQUENCE_STABLE_QUAD;

	if (_state.shape == Shape::Moving) {
		s.sequence_state = _state.target == Shape::Air ? S::SEQUENCE_R2Q_TRANSFORM : S::SEQUENCE_Q2R_TRANSFORM;
		s.transition_elapsed = now - _state.started;

	} else if (_state.shape == Shape::Fault || _state.shape == Shape::Unknown) {
		s.sequence_state = S::SEQUENCE_FAULT;
	}

	s.propulsion_owner = _state.shape == Shape::Air ? S::PROPULSION_QUAD :
			     (_state.shape == Shape::Ground ? S::PROPULSION_ROVER : S::PROPULSION_NONE);
	s.morph_rotor_owner = _morph_rotor_owner;

	if (_morph_rotor_owner) { s.propulsion_owner = S::PROPULSION_QUAD; }

	s.propulsion_ready = s.propulsion_owner != S::PROPULSION_NONE;
	s.transition_completed_timestamp = s.propulsion_ready ? _state.changed : 0;
	s.transition_sequence = _sequence;
	s.command_result = S::COMMAND_RESULT_NONE;
	s.land_detection_fresh = landed_fresh;
	s.landed = landed_fresh && _land.landed;
	_left_readout.store(_bus.feedback.time[0] ? _bus.feedback.position[0] : -1);
	_right_readout.store(_bus.feedback.time[1] ? _bus.feedback.position[1] : -1);

	// The control work queue never waits for a console reader.
	if (pthread_mutex_trylock(&_diag_lock) == 0) {
		_diag_snapshot = _bus.diagnostics();
		_assist_active_snapshot = _assist.activeMask();
		_assist_used_snapshot = _assist.usedMask();

		if (_feedback_fault.timestamp && !_fault_snapshot.timestamp) {
			_fault_snapshot = _feedback_fault;
		}

		pthread_mutex_unlock(&_diag_lock);
	}

	_status.publish(s);
}

int MediumHybrid::print_status()
{
	uORB::Subscription sub{ORB_ID(hybrid_vehicle_status)};
	hybrid_vehicle_status_s status{};
	sub.copy(&status);
	PX4_INFO("state %u, calibration %s, left %d right %d, feedback %s",
		 unsigned(status.current_state), _cal.valid() ? "valid" : "missing",
		 _left_readout.load(), _right_readout.load(), status.actuator_online ? "fresh" : "stale");
	PX4_INFO("SP15 move_ms=%d timeout_ms=%d", _cal.travel_ms, _cal.timeout_ms);
	pthread_mutex_lock(&_diag_lock);
	const auto diag = _diag_snapshot;
	const auto fault = _fault_snapshot;
	const unsigned assist_active = _assist_active_snapshot;
	const unsigned assist_used = _assist_used_snapshot;
	pthread_mutex_unlock(&_diag_lock);
	PX4_INFO("SP15 assist=%d offset=%d duration_ms=%d stall_ms=%d active_mask=%u used_mask=%u",
		 _cal.boost_enabled, _cal.boost_offset, _cal.boost_ms, _cal.stall_ms, assist_active, assist_used);
	PX4_INFO("SP15 stall_step=%d position units", _cal.stall_step);
	PX4_INFO("SP15 %s queries=%u tx_errors=%u rx_bytes=%u rx_errors=%u", _port_name, diag.queries,
		 diag.tx_errors, diag.rx_bytes, diag.rx_errors);
	PX4_INFO("frames=%u echoes=%u late=%u positions=%u modes=%u last=%s", diag.frames, diag.echoes,
		 diag.late, diag.positions, diag.modes, diag.last_frame[0] ? diag.last_frame : "-");

	if (fault.timestamp) {
		// Keep signed sample ages: a newer sample than the cycle timestamp also fails fresh().
		const auto age = [&fault](uint64_t stamp) -> long long {
			return static_cast<long long>(fault.timestamp) - static_cast<long long>(stamp);
		};
		PX4_INFO("fault t_us=%llu move_us=%llu (sample ages in us)", (unsigned long long)fault.timestamp,
			 (unsigned long long)fault.elapsed_us);
		PX4_INFO("fault RC age=%lld lost=%d failsafe=%d land age=%lld landed=%d", age(fault.rc_last_signal),
			 fault.rc_lost, fault.rc_failsafe, age(fault.land.timestamp), fault.land.landed);
		PX4_INFO("fault arming age=%lld armed=%d lockdown=%d kill=%d termination=%d", age(fault.armed.timestamp),
			 fault.armed.armed, fault.armed.lockdown, fault.armed.kill, fault.armed.termination);

		for (int i = 0; i < 2; ++i) {
			PX4_INFO("fault %s pos=%d age=%lld mode=%d age=%lld", i == 0 ? "left" : "right",
				 fault.servo.position[i], age(fault.servo.time[i]), fault.servo.mode[i], age(fault.servo.mode_time[i]));
		}
	}

	return 0;
}

extern "C" __EXPORT int medium_hybrid_main(int argc, char *argv[])
{
	return ModuleBase::main(MediumHybrid::desc, argc, argv);
}
