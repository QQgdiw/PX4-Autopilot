#pragma once
#include <lib/morph/MorphGeometry.hpp>

#include <mathlib/math/Limits.hpp>
#include <cmath>
#include <float.h>
#include <cstdint>
#include <uORB/topics/morph_arm_setpoint.h>

// Angles are mechanical radians: 0 fully open, morph::Folded at the ground endpoint.
class MorphSequence
{
public:
	static constexpr int Manual = 3;
	void capture()
	{
		_have_command = false;
		_phase = Output::PHASE_GROUND;
		_near_since = 0;
		resetRange();
		resetTakeoff();
		_climb_since = 0;
		_opening_z = _opening_range = NAN;
	}
	using Output = morph_arm_setpoint_s;
	struct Input {
		uint64_t now, sample, range_sample;
		float left, right, range, vz, dt;
		bool feedback_valid, armed, landed, taking_off, landing, local_valid, attitude_ok;
		float z;
		uint8_t z_reset_counter;
		bool takeoff_requested{true};
		bool manual_landing{}, pilot_descending{};
	};

	struct Config {
		int mode;
		float bench, lift, preland, height, rate, final_rate;
		float end_range{-1.f};
		float manual_angle{NAN};
		float takeoff_timeout{8.f}; // spool-up, thrust ramp and clearance confirmation budget (s)
		uint16_t open_ms{}, fold_ms{}; // Zero selects incremental actuation.
	};

	bool permit_takeoff{false};
	bool finalFold() const { return _phase == Output::PHASE_FINAL; }
	static constexpr uint64_t RangeFallbackUs = 750000;
	void resetRange()
	{
		_hover_since = 0;
		_low_hover = false;
		_range_count = 0;
		_window_start = 0;
		_anchor_stamp = 0;
		_vertical_integral = 0.f;
		_integral_stamp = 0;
	}

	bool step(const Input &in, const Config &cfg, Output &out)
	{
		out.move_time_ms = 0;
		permit_takeoff = false;

		if (!in.armed || !in.taking_off || cfg.mode != 2) {
			resetTakeoff();
		}

		// Evaluate before feedback validation: lost feedback must not reset a running deadline.
		if (_takeoff_started && in.now >= _takeoff_started
		    && (in.now - _takeoff_started) * 1e-6f >= cfg.takeoff_timeout) {
			_takeoff_aborted = true;
		}

		if (_takeoff_aborted) {
			out.timestamp = in.now;
			out.angle[0] = _reference[0];
			out.angle[1] = _reference[1];
			out.rate_limit = cfg.rate;
			out.phase = Output::PHASE_ABORT;
			return true;
		}

		if (!in.landing || !in.armed || in.landed || cfg.mode != 2 || !(cfg.end_range > 0.f)) {
			resetRange();
		}

		if (cfg.mode == 0 || (cfg.mode == 1 && (in.armed || !in.landed))) {
			reset();
			return false;
		}

		const bool fresh = in.feedback_valid && in.sample > 0 && in.sample <= in.now && in.now - in.sample < 150000
				   && validAngle(in.left) && validAngle(in.right);

		if (!fresh || std::fabs(in.left - in.right) > 0.09f) {
			_climb_since = 0;
			_near_since = 0;
			_have_command = false;
			resetRange();
			return false; // backend holds its most recent incremental command
		}

		if (cfg.mode != _last_mode) {
			reset();
			_last_mode = cfg.mode;
		}

		if (!_have_command) {
			_reference[0] = clamp(in.left);
			_reference[1] = clamp(in.right);
			_hold[0] = _reference[0];
			_hold[1] = _reference[1];
			_have_command = true;
		}

		float goal = 0.f;
		bool hold_landing_pose = false;
		float rate = cfg.rate;

		// The land detector can clear during spool-up while the wheels still carry the load.
		// Keep part of the opening stroke until local velocity confirms sustained climb.
		const bool opening = in.taking_off && _phase == Output::PHASE_OPENING;
		const bool range_fresh = in.range_sample && in.range_sample <= in.now
					 && in.now - in.range_sample < 100000 && in.attitude_ok
					 && std::isfinite(in.range) && in.range > 0.f;

		if (!opening) {
			_opening_z = NAN;
			_opening_range = NAN;
		}

		if (in.taking_off && in.armed && in.local_valid && std::isfinite(in.z)
		    && (!std::isfinite(_opening_z) || _z_reset_counter != in.z_reset_counter)) {
			_opening_z = in.z;
			_opening_range = range_fresh ? in.range : NAN;
			_z_reset_counter = in.z_reset_counter;
		}

#if defined(CONFIG_MODULES_MEDIUM_HYBRID)

		if (in.taking_off && in.armed && range_fresh && !std::isfinite(_opening_range)) {
			// Ground range may be below the sensor minimum. Use the first valid
			// return as a baseline, including after liftoff; never treat it as
			// clearance by itself. Subsequent measured growth is still required.
			_opening_range = in.range;
		}

#endif
		// A transient vertical-estimator climb on the ground must not unfold the arms.
		// If takeoff began with a usable downward range, require independent clearance
		// confirmation too. An unavailable initial range retains the local-state gate.
		const bool clearance_confirmed =
#if !defined(CONFIG_MODULES_MEDIUM_HYBRID)
			!std::isfinite(_opening_range) ||
#endif
			(range_fresh && in.range - _opening_range > 0.12f);
		const bool climbing = opening && !in.landed && in.local_valid && in.vz < -0.15f
				      && _opening_z - in.z > 0.12f && clearance_confirmed;

		if (!climbing) {
			_climb_since = 0;

		} else if (!_climb_since) {
			_climb_since = in.now;
		}

		const bool climb_confirmed = _climb_since && in.now - _climb_since >= 160000;

		if (climb_confirmed) {
			_takeoff_confirmed = true;
			_takeoff_started = 0;
		}

		if (cfg.mode == Manual) {
			_phase = Output::PHASE_HOLD;
			goal = cfg.manual_angle;

		} else if (cfg.mode == 1) {
			_phase = Output::PHASE_BENCH;
			goal = cfg.bench;

		} else if (!in.armed || (in.landed && !in.taking_off)) {
			_phase = Output::PHASE_GROUND;
			goal = morph::Folded;

		} else if (in.taking_off && (in.landed || (opening && !climb_confirmed))) {
			_phase = Output::PHASE_OPENING;
			// A negative parameter explicitly denotes an uncalibrated flight envelope.
			const bool folded_takeoff = cfg.lift >= morph::Folded;
			const bool calibrated = cfg.lift > 0.f && cfg.lift <= morph::Folded;

			// Reserve part of the calibrated in-flight stroke even during a slow thrust ramp.
			if (folded_takeoff) {
				goal = morph::Folded;

			} else {
				goal = calibrated && in.local_valid ? 0.5f * cfg.lift : math::max(in.left, in.right);
			}

			const bool angle_ready = folded_takeoff
						 ? std::fabs(in.left - goal) <= 0.035f && std::fabs(in.right - goal) <= 0.035f
						 : math::max(in.left, in.right) <= cfg.lift;
			permit_takeoff = calibrated && in.local_valid && in.attitude_ok && angle_ready;

			if (!in.takeoff_requested && in.landed) {
				_takeoff_started = 0;

			} else if (permit_takeoff && in.takeoff_requested && !_takeoff_started && !_takeoff_confirmed) {
				_takeoff_started = in.now;
			}

		} else if (in.landing && !in.landed) {
			const bool hold_until_near = fabsf(cfg.preland) <= 0.f;

			const bool adaptive = cfg.end_range > 0.f;
			updateIntegral(in);
			float range = adaptive ? filteredRange(in) : in.range;
			const float stroke = math::max(0.f, morph::Folded - math::min(in.left, in.right));
			float speed = adaptive ? closingSpeed(in, range) : in.vz;

			if (adaptive) {
				if (std::isfinite(range) && in.local_valid && in.attitude_ok && std::isfinite(in.vz)) {
					// Anchor to the median sample's time, not the newest frame's time.
					_anchor_range = range;
					_anchor_integral = _filtered_integral;
					_anchor_stamp = _filtered_stamp;
					range -= _vertical_integral - _filtered_integral;

				} else if (_phase == Output::PHASE_FINAL && _anchor_stamp && _anchor_stamp <= in.now
					   && in.now - _anchor_stamp < RangeFallbackUs && in.local_valid && in.attitude_ok
					   && std::isfinite(in.vz) && in.vz > 0.03f && in.vz <= 1.f) {
					// Only bridge short near-ground outages after the fold was already authorized.
					range = math::max(0.f, _anchor_range - (_vertical_integral - _anchor_integral));
					speed = in.vz;

				} else {
					_anchor_stamp = 0;
				}
			}

			const bool descending = std::isfinite(speed) && speed > 0.03f;
			const float distance_left = range - cfg.end_range;

			if (_phase != Output::PHASE_FINAL) {
				if (hold_until_near && _phase != Output::PHASE_PRELAND) {
					_landing_pose[0] = clamp(in.left);
					_landing_pose[1] = clamp(in.right);
					_reference[0] = _landing_pose[0];
					_reference[1] = _landing_pose[1];
				}

				_phase = Output::PHASE_PRELAND;
				const bool ready = hold_until_near || (cfg.preland > 0.f && cfg.preland < morph::Folded &&
								       std::fabs(in.left - cfg.preland) < 0.03f && std::fabs(in.right - cfg.preland) < 0.03f);
				bool near;
				bool at_trigger_height = true;
				if (adaptive && cfg.fold_ms) {
					const bool usable = in.local_valid && in.attitude_ok && range_fresh && std::isfinite(range);
					at_trigger_height = usable && in.range <= cfg.end_range && range <= cfg.end_range;
					// Qualify ongoing descent on approach. At 0.20 m/s, waiting another
					// 120 ms after crossing would consume 2.4 cm of the landing clearance.
					near = timedFoldReady(in, at_trigger_height, range, usable && descending);

				} else if (adaptive) {
					const float lead_time = stroke / (0.7f * cfg.final_rate) + 0.12f;
					near = descending && std::isfinite(range) && distance_left <= speed * lead_time;

				} else {
					near = in.local_valid && range_fresh && in.vz >= 0.f && in.vz <= 0.5f && in.range <= cfg.height;
				}

				if (!ready || !near) {
					_near_since = 0;

				} else if (!_near_since) {
					_near_since = in.range_sample;

				} else if (at_trigger_height && in.range_sample >= _near_since + 120000) {
					_phase = Output::PHASE_FINAL;
				}
			}

			hold_landing_pose = hold_until_near && _phase == Output::PHASE_PRELAND;
			goal = _phase == Output::PHASE_FINAL ? morph::Folded : clamp(cfg.preland);

			if (_phase == Output::PHASE_FINAL) {
				rate = cfg.final_rate;

				if (adaptive && !cfg.fold_ms) {
					// Match remaining angular travel to remaining descent time.
					rate = descending && std::isfinite(range)
					       ? math::min(rate, stroke * speed / math::max(0.005f, distance_left)) : 0.f;
				}
			}

		} else {
			_phase = Output::PHASE_FLIGHT;
		}

		if (_phase != Output::PHASE_PRELAND) {
			_near_since = 0;
		}

		// Timed serial servos interpolate locally. Keep the endpoint constant as feedback advances.
		if (cfg.open_ms && cfg.fold_ms && std::isfinite(goal)
		    && (_phase == Output::PHASE_OPENING || _phase == Output::PHASE_FLIGHT
			|| _phase == Output::PHASE_PRELAND || _phase == Output::PHASE_FINAL || (_phase == Output::PHASE_GROUND && in.landing)
			|| (_phase == Output::PHASE_HOLD && std::fabs(goal) <= FLT_EPSILON))) {
			const bool opening_target = goal <= 0.f || _phase == Output::PHASE_OPENING;
			out.move_time_ms = hold_landing_pose ? 100 : (opening_target ? cfg.open_ms : cfg.fold_ms);
			for (unsigned side = 0; side < 2; ++side) {
				_reference[side] = hold_landing_pose ? _landing_pose[side] : clamp(goal);
				out.angle[side] = _reference[side];
			}
			out.timestamp = in.now;
			out.rate_limit = hold_landing_pose ? 0.f : morph::Folded * 1000.f / out.move_time_ms;
			out.phase = _phase;
			return true;
		}

		// Allow 150 ms of rate-dependent tracking lag, capped at 0.12 rad even for a stalled servo.
		const float follow_window = math::max(0.08f, math::min(0.12f, rate * 0.15f));
		const float measured[2] = {in.left, in.right};
		const float step_size = rate * math::max(0.f, math::min(in.dt, 0.04f));

		for (int i = 0; i < 2; ++i) {
			const float delta = math::max(-step_size, math::min(step_size,
						      (hold_landing_pose ? _landing_pose[i] : (std::isfinite(goal) ? goal : _hold[i])) - _reference[i]));
			const float bounded = clamp(math::max(measured[i] - follow_window, math::min(measured[i] + follow_window, _reference[i] + delta)));
			_reference[i] += math::max(-step_size, math::min(step_size, bounded - _reference[i]));
			out.angle[i] = _reference[i];
		}

		out.timestamp = in.now;
		out.rate_limit = rate;
		out.phase = _phase;
		return true;
	}

private:
	bool timedFoldReady(const Input &in, bool low, float range, bool descending)
	{
		if (!low) {
			_hover_since = 0;
			_low_hover = false;
		}

		// Use distinct range sample times so repeated callbacks cannot confirm hover.
		if (low && in.manual_landing && !_low_hover) {
			if (std::fabs(in.vz) > .05f || !std::isfinite(in.vz)) {
				_hover_since = 0;

			} else if (!_hover_since || std::fabs(range - _hover_range) > .02f) {
				_hover_range = range;
				_hover_since = in.range_sample;

			} else if (in.range_sample >= _hover_since + 400000) {
				_low_hover = true;
			}
		}

		return descending && in.vz > .03f && (!_low_hover || (in.pilot_descending && range < _hover_range - .01f));
	}

	void updateIntegral(const Input &in)
	{
		if (!in.local_valid || !in.attitude_ok || !std::isfinite(in.vz)) {
			resetRange();
			return;
		}

		if (_integral_stamp && in.now > _integral_stamp && in.now - _integral_stamp < 100000
		    && _range_reset_counter == in.z_reset_counter) {
			_vertical_integral += 0.5f * (_integral_vz + in.vz) * (in.now - _integral_stamp) * 1e-6f;

		} else {
			resetRange();
		}

		_range_reset_counter = in.z_reset_counter;
		_integral_stamp = in.now;
		_integral_vz = in.vz;
	}

	// Use distinct samples so one short return cannot command full speed.
	float filteredRange(const Input &in)
	{
		if (!in.range_sample || in.range_sample > in.now || in.now - in.range_sample >= 100000
		    || !std::isfinite(in.range) || in.range <= 0.f) {
			_range_count = 0;
			return NAN;
		}

		if (_range_count && (in.range_sample < _range_stamp || in.range_sample - _range_stamp >= 100000)) {
			_range_count = 0;
		}

		if (!_range_count || in.range_sample != _range_stamp) {
			_ranges[0] = _ranges[1];
			_ranges[1] = _ranges[2];
			_ranges[2] = {in.range, _vertical_integral - in.vz *(in.now - in.range_sample) * 1e-6f, in.range_sample};
			_range_count = math::min(3, _range_count + 1);
			_range_stamp = in.range_sample;
		}

		if (_range_count != 3) { return NAN; }

		RangeSample samples[3] {_ranges[0], _ranges[1], _ranges[2]};

		for (unsigned i = 1; i < 3; ++i) {
			for (unsigned j = i; j > 0 && samples[j].range < samples[j - 1].range; --j) {
				const RangeSample temp = samples[j];
				samples[j] = samples[j - 1];
				samples[j - 1] = temp;
			}
		}

		_filtered_stamp = samples[1].stamp;
		_filtered_integral = samples[1].integral;
		return samples[1].range;
	}

	// Correct slow local-velocity errors from the observed closure over the same
	// interval. Keep the immediate response to acceleration from local velocity.
	float closingSpeed(const Input &in, float range)
	{
		if (!in.local_valid || !in.attitude_ok || !std::isfinite(in.vz) || !std::isfinite(range)) {
			_window_start = 0;
			return NAN;
		}

		if (!_window_start || _filtered_stamp < _speed_stamp || _filtered_stamp - _speed_stamp >= 100000) {
			_window_start = _speed_stamp = _filtered_stamp;
			_window_range = range;
			_window_integral = _filtered_integral;
			_speed_correction = 0.f;

		} else if (_filtered_stamp > _speed_stamp) {
			_speed_stamp = _filtered_stamp;

			if (_speed_stamp - _window_start >= 160000) {
				const float duration = (_speed_stamp - _window_start) * 1e-6f;
				const float error = (_window_range - range - (_filtered_integral - _window_integral)) / duration;
				_speed_correction += 0.5f * (math::max(-0.2f, math::min(error, 0.2f)) - _speed_correction);
				_window_start = _speed_stamp;
				_window_range = range;
				_window_integral = _filtered_integral;
			}
		}

		return in.vz + _speed_correction;
	}

	uint64_t _hover_since{};
	float _hover_range{};
	bool _low_hover{};
	uint64_t _window_start{0};
	uint64_t _speed_stamp{0};
	float _window_range{0.f};
	float _window_integral{0.f};
	float _speed_correction{0.f};
	float _vertical_integral{0.f};
	float _integral_vz{0.f};
	uint64_t _integral_stamp{0};
	uint8_t _range_reset_counter{0};
	float _filtered_integral{0.f};
	uint64_t _filtered_stamp{0};
	float _anchor_range{0.f};
	float _anchor_integral{0.f};
	uint64_t _anchor_stamp{0};

	struct RangeSample {
		float range;
		float integral;
		uint64_t stamp;
	};
	RangeSample _ranges[3] {};
	int _range_count{0};
	uint64_t _range_stamp{0};
	static float clamp(float value) { return math::max(0.f, math::min(value, morph::Folded)); }
	static bool validAngle(float value) { return std::isfinite(value) && value >= -0.03f && value <= (morph::Folded + 0.03f); }
	void resetTakeoff() { _takeoff_started = 0; _takeoff_confirmed = false; _takeoff_aborted = false; }
	void reset() { resetRange(); resetTakeoff(); _climb_since = 0; _have_command = false; _near_since = 0; _phase = Output::PHASE_GROUND; }
	uint64_t _takeoff_started{0};
	bool _takeoff_confirmed{false};
	bool _takeoff_aborted{false};
	int _last_mode{-1};
	float _hold[2] {};
	bool _have_command{false};
	uint8_t _phase{Output::PHASE_GROUND};
	uint64_t _near_since{0};
	uint64_t _climb_since{0};
	float _opening_z{NAN};
	float _opening_range{NAN};
	uint8_t _z_reset_counter{0};
	float _reference[2] {};
	float _landing_pose[2] {};
};
