/****************************************************************************
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 ****************************************************************************/
#pragma once
#include "MovingBaseAlignment.hpp"
#include "MovingBaseAlignmentFilter.hpp"
#include "../EKF/ekf.h"
#include <drivers/drv_hrt.h>
#include <px4_platform_common/log.h>
#include <parameters/param.h>
#if defined(__PX4_POSIX)
# include <time.h>
#endif
#include <uORB/Publication.hpp>
#include <uORB/Subscription.hpp>
#include <uORB/topics/moving_base_state.h>
#include <uORB/topics/moving_base_status.h>
#include <uORB/topics/sensor_gps.h>
#include <uORB/topics/vehicle_status.h>
#include <uORB/topics/vehicle_land_detected.h>
#include <uORB/topics/estimator_selector_status.h>
#include <uORB/topics/sensor_selection.h>

namespace moving_base
{

// One shared initializer, leased only by the currently selected primary EKF.
// Allocated only after explicit runtime enable. Fixed histories, no new task.
class Initializer
{
public:
	void configure(bool enabled, bool role2, uint32_t budget, uint8_t system, uint8_t component)
	{
		_enabled = enabled && role2;
		_budget = math::constrain<uint32_t>(budget, 1, 2000);
		_system = system;
		_component = component;
		_guard.configure(enabled, role2);
	}

	bool bind(uint8_t instance, uint32_t gyro, uint32_t generation, bool multi)
	{
		const auto change = _owner.select(instance, gyro, generation, multi, _guard.injected(),
						 _guard.stage() == AlignmentGuard::Stage::Locked);
		_owner_current = change != AlignmentOwner::Change::Rejected;

		if (!_owner_current) {
			_guard.invalidate(AlignmentGuard::Reason::PrimaryChanged);
			_prepared = false;
			return false;
		}

		if (change == AlignmentOwner::Change::Rebind) {
			// Clear coverage and candidate windows, not large storage on the stack.
			_references.clear(); _headings.clear(); _quality.clear();
			_guard = AlignmentGuard{};
			_guard.configure(_enabled, _enabled);
			_filter_started = _filter_fault = _quality_started = false;
			_reference_current = _heading_current = _prepared = false;
			_last_sample = _last_publish = _last_correction = _verify_anchor = 0;
			_latest_reference = _latest_heading = 0;
			_status = {};
			_status.estimator_instance = instance;
			_status.gyro_device_id = gyro;
			_status.selector_generation = generation;
			_status.multi_mode = multi;
		}

		return true;
	}

	bool prepared() const { return _prepared; }
	bool diagnostics_only() const
	{
		return _guard.stage() == AlignmentGuard::Stage::Locked || _guard.stage() == AlignmentGuard::Stage::Failed;
	}

	void prepare(Ekf &ekf, const estimator::imuSample &raw, uint32_t gyro_id, bool clipped, float yaw_offset_deg)
	{
		// Receipt/publication freshness uses the local clock, not the earlier
		// IMU sample timestamp. A valid publication may be newer than that sample.
		const uint64_t now = hrt_absolute_time();
		_prepared = false;

		// Once armed, retain only rate-limited diagnostics. No subscriptions,
		// reference interpolation or additional filtering in the flying hot path.
		if (!_enabled || diagnostics_only()) { publish(now); return; }

		_status_sub.update(&_vehicle_status);
		_land_sub.update(&_land);
		const bool armed = _vehicle_status.arming_state == vehicle_status_s::ARMING_STATE_ARMED;
		_guard.set_armed(armed);

		if (armed) { ekf.lockMovingBaseInitialization(); }

		if (!_enabled || armed || _guard.stage() == AlignmentGuard::Stage::Locked) { publish(now); return; }

		if (!_owner_current) { publish(now); return; }

		collect(raw, clipped, now, yaw_offset_deg);

		if (!ekf.movingBaseImuReady()) { return; }

		const auto &imu = ekf.get_imu_sample_delayed();

		if (!imu.time_us || imu.time_us <= _last_sample) { return; }

		_last_sample = imu.time_us;
		_status.timestamp_sample = imu.time_us;
		_guard.tick(imu.time_us);

		// Delayed processing does not authorize using a stream already known to
		// be dead/invalid at receipt time. Catch reconnects before replaying history.
		if (!_latest_reference || now < _latest_reference || now - _latest_reference > 100000 || !_reference_current) {
			_guard.invalidate(AlignmentGuard::Reason::Time);
			_filter_started = false;
			publish(now);
			return;
		}

		if (!_latest_heading || now < _latest_heading || now - _latest_heading > 500000 || !_heading_current) {
			_guard.invalidate(AlignmentGuard::Reason::Heading);
			_filter_started = false;
			publish(now);
			return;
		}

		AlignmentGuard::Observation a{}, b{};

		if (!_references.bracket(imu.time_us, 100000, a, b)
		    || !interpolateObservation(a, b, imu.time_us, _observation)) {
			_guard.invalidate(AlignmentGuard::Reason::Time);
			_filter_started = false;
			publish(now);
			return;
		}

		if (_observation.epoch != _current_epoch || _observation.generation != _current_generation) {
			_guard.invalidate(AlignmentGuard::Reason::Source);
			_filter_started = false;
			publish(now);
			return;
		}

		Heading ha{}, hb{};
		const bool bracketed = _headings.bracket(imu.time_us, 250000, ha, hb);
		const float f = bracketed && hb.sample > ha.sample ? float(imu.time_us - ha.sample) / float(hb.sample - ha.sample) : 0.f;
		const float heading = ha.yaw + f * matrix::wrap_pi(hb.yaw - ha.yaw);
		_observation.heading_valid = bracketed && ha.valid && hb.valid;
		_observation.heading_accuracy = ha.accuracy > hb.accuracy ? ha.accuracy : hb.accuracy;
		_observation.clipped = false;
		_observation.vibration_ok = quality(imu.time_us, imu.delta_ang_dt, _observation.clipped);

		// Transforming a plate normal to NED requires valid car heading as well
		// as tilt. GNSS aircraft heading remains the only aircraft yaw input.
		if (!(_observation.flags & 2u)
		    || (_observation.heading_valid && !composePlateAttitude(_observation.q, heading, _observation.q))) {
			_observation.flags &= ~1u;
		}

		if (_observation.gyro_device_id != gyro_id || _observation.source_system != _system
		    || _observation.source_component != _component) { _observation.flags = 0; }

		if (!_guard.observe(_observation, imu.time_us)) {
			_filter_started = false;
			publish(now);
			return;
		}

		_filter_imu = {};
		_filter_imu.sample = imu.time_us;
		_filter_imu.angle_dt = imu.delta_ang_dt;
		_filter_imu.velocity_dt = imu.delta_vel_dt;
		_filter_imu.delta_angle = imu.delta_ang - (_guard.injected() ? _verify_gyro_bias : ekf.getGyroBias()) * imu.delta_ang_dt;
		_filter_imu.delta_velocity = imu.delta_vel - (_guard.injected() ? _verify_accel_bias : ekf.getAccelBias()) * imu.delta_vel_dt;
		_reference.sample = imu.time_us;
		_reference.q = matrix::Quatf(_observation.q);
		_reference.velocity = matrix::Vector3f(_observation.velocity);
		_status.filter_elapsed_us = 0;

		if (_guard.injected()) {
			const uint64_t previous = _independent.sample;

			if (!AlignmentFilter::propagate(_independent, _filter_imu)) {
				_guard.invalidate(AlignmentGuard::Reason::ImuData);
				PX4_WARN("MB IMU interval=%llu us dt=%.6f/%.6f", (unsigned long long)(imu.time_us - previous),
					 double(imu.delta_ang_dt), double(imu.delta_vel_dt));
			}

		} else {
			const uint64_t start = execution_time();
			bool healthy = !_filter_fault;

			if (healthy && !_filter_started) {
				healthy = _filter.reset(_reference, _observation.heading_accuracy);
				_filter_started = healthy;
				_last_correction = imu.time_us;

			} else if (healthy) {
				healthy = _filter.predict(_filter_imu);

				// Do not treat 50Hz references as independent observations at the
				// faster navigation prediction rate.
				if (healthy && imu.time_us - _last_correction >= 20000) {
					healthy = _filter.correct(_reference, _observation.heading_accuracy);
					_last_correction = imu.time_us;
				}
			}

			const uint64_t end = execution_time();
			const uint64_t elapsed = start && end >= start ? end - start : UINT64_MAX;
			_status.filter_elapsed_us = elapsed > UINT32_MAX ? UINT32_MAX : uint32_t(elapsed);
			_status.filter_max_us = math::max(_status.filter_max_us, _status.filter_elapsed_us);
			_filter_fault |= !healthy || _status.filter_elapsed_us > _budget;
			const bool direct = _guard.choose_direct(!_filter_fault, _filter_fault ? UINT32_MAX : 0);
			_candidate = direct || _filter_fault ? _reference : _filter.state();
			_candidate.q.copyTo(_status.candidate_q);
			_candidate.velocity.copyTo(_status.candidate_velocity);

			if (_guard.can_inject() && ground(now)) {
				// Parameters normally refresh outside the hot path. At this single
				// state-write boundary, confirm a live disable has not overtaken us.
				int32_t enabled = 0, role = 0;
				param_get(_enable_handle, &enabled);
				param_get(_role_handle, &role);

				if (enabled != 1 || role != 2) {
					_enabled = false;
					_guard.configure(false, false);
					publish(now);
					return;
				}

				// Recheck selection at the state-write boundary. A selector switch
				// after this check still invalidates Commander readiness by generation.
				if (!current_owner(now)) {
					_guard.invalidate(AlignmentGuard::Reason::PrimaryChanged);
					_owner_current = false;
					publish(now);
					return;
				}

				ekf.requestMovingBaseInitialization(imu.time_us, _candidate.q, _candidate.velocity,
								 _observation.heading_accuracy);
				_verify_gyro_bias = ekf.getGyroBias();
				_verify_accel_bias = ekf.getAccelBias();
			}
		}

		_prepared = true;
	}

	void finish(Ekf &ekf, uint64_t now, bool updated)
	{
		if (_prepared && updated) {
			if (!_guard.injected() && ekf.movingBaseInitializedSample() == _reference.sample) {
				if (_guard.acknowledge_injection(_reference.sample, _reference.sample)) {
					_independent = _candidate;
					_verify_anchor = _reference.sample;
				}

			} else if (_guard.injected()) {
				AlignmentGuard::Verification v{};
				v.sample = _reference.sample;
				v.independent = true;
				const bool ground_ok = ground(now);
				const bool bias_ok = _verify_gyro_bias.isAllFinite() && _verify_accel_bias.isAllFinite()
						     && _verify_gyro_bias.norm() < .1f && _verify_accel_bias.norm() < .5f;
				v.healthy = ground_ok && bias_ok;
				const auto &tracking = ekf.getOutputTrackingError();
				v.healthy &= tracking.isAllFinite() && ekf.state().vel.isAllFinite()
					     && ekf.state().quat_nominal.isAllFinite()
					     && fabsf(ekf.state().quat_nominal.norm_squared() - 1.f) < .01f;

				if (!ground_ok) { _guard.invalidate(AlignmentGuard::Reason::Ground); }

				if (!bias_ok) { _guard.invalidate(AlignmentGuard::Reason::Bias); }
				v.imu_angle_error = angle(_reference.q, _independent.q);
				v.imu_velocity_error = (_reference.velocity - _independent.velocity).norm();
				v.navigation_angle_error = math::max(angle(_reference.q, ekf.state().quat_nominal), tracking(0));
				v.navigation_velocity_error = math::max((_reference.velocity - ekf.state().vel).norm(), tracking(1));
				_status.imu_angle_error = v.imu_angle_error;
				_status.imu_velocity_error = v.imu_velocity_error;
				_status.navigation_angle_error = v.navigation_angle_error;
				_status.navigation_velocity_error = v.navigation_velocity_error;
				if (_guard.verify(v, v.sample) && v.sample - _verify_anchor >= 1000000) {
					// Refresh only after a complete independently verified window,
					// never on every external observation. This bounds free-inertial
					// bias drift while the vehicle waits on the ground.
					_independent = _reference;
					_verify_anchor = v.sample;
				}
			}
		}

		publish(now);
	}

private:
	bool current_owner(uint64_t now)
	{
		if (_owner.multi()) {
			estimator_selector_status_s selector{};
			return _selector_sub.copy(&selector) && selector.timestamp && now >= selector.timestamp
			       && now - selector.timestamp < 2000000 && selector.primary_instance == _owner.instance()
			       && selector.instance_changed_count == _owner.generation() && selector.gyro_device_id == _owner.gyro();
		}

		sensor_selection_s sensor{};
		return _sensor_sub.copy(&sensor) && sensor.gyro_device_id == _owner.gyro();
	}

	static uint64_t execution_time()
	{
#if defined(__PX4_POSIX)
		// Lockstep simulation time can stay frozen during an entire computation.
		// Execution budgets must use the host's actual monotonic clock instead.
		struct timespec ts {};

		if (clock_gettime(CLOCK_MONOTONIC, &ts) != 0) { return 0; }

		return uint64_t(ts.tv_sec) * 1000000ULL + uint64_t(ts.tv_nsec) / 1000ULL;
#else
		return hrt_absolute_time();
#endif
	}

	struct Heading { uint64_t sample{}; float yaw{}, accuracy{}; bool valid{}; };
	struct Quality { uint64_t sample{}; bool clipped{}, healthy{}; };

	static float angle(const matrix::Quatf &a, const matrix::Quatf &b)
	{
		matrix::Quatf error = a.inversed() * b;

		if (error(0) < 0.f) { error = -error; }

		return matrix::AxisAnglef(error).norm();
	}

	bool ground(uint64_t now) const
	{
		return _vehicle_status.timestamp && now >= _vehicle_status.timestamp && now - _vehicle_status.timestamp < 3000000
		       && _vehicle_status.arming_state != vehicle_status_s::ARMING_STATE_ARMED
		       && _land.timestamp && now >= _land.timestamp && now - _land.timestamp < 3000000 && _land.landed;
	}

	void collect(const estimator::imuSample &raw, bool clipped, uint64_t now, float yaw_offset_deg)
	{
		moving_base_state_s received{};

		if (_reference_sub.update(&received)) {
			AlignmentGuard::Observation o{};
			o.sample = received.timestamp_sample;
			o.epoch = received.reference_epoch;
			o.generation = received.mapping_generation;
			o.gyro_device_id = received.gyro_device_id;
			o.source_system = received.source_system;
			o.source_component = received.source_component;
			o.flags = received.validity_flags;
			matrix::Quatf(received.q).copyTo(o.q);
			matrix::Vector3f(received.velocity).copyTo(o.velocity);
			o.mapping_budget_us = received.mapping_budget_us;

			if (received.timestamp > now || now - received.timestamp > 100000 || o.sample > now
			    || now - o.sample > 100000) { o.flags = 0; }

			_latest_reference = received.timestamp;
			_reference_current = (o.flags & 15u) == 15u;
			_current_epoch = o.epoch;
			_current_generation = o.generation;

			_references.push(o);
		}

		sensor_gps_s gps{};

		if (_gps_sub.update(&gps)) {
			Heading h{};
			h.sample = gps.timestamp_sample ? gps.timestamp_sample : gps.timestamp;
			h.yaw = gps.heading;
			h.accuracy = gps.heading_accuracy;

			if (!std::isfinite(gps.heading_offset)) { h.yaw = matrix::wrap_pi(h.yaw - math::radians(yaw_offset_deg)); }

			h.valid = gps.fix_type >= 3 && !gps.system_error && std::isfinite(h.yaw) && std::isfinite(h.accuracy)
				  && h.accuracy > 0.f && h.accuracy <= math::radians(5.f) && h.sample <= now && now - h.sample < 500000
				  && gps.timestamp <= now && now - gps.timestamp < 500000
				  && gps.spoofing_state != sensor_gps_s::SPOOFING_STATE_DETECTED
				  && gps.jamming_state != sensor_gps_s::JAMMING_STATE_DETECTED;
			_latest_heading = gps.timestamp;
			_heading_current = h.valid;
			_headings.push(h);
		}

		Quality q{}; q.sample = raw.time_us; q.clipped = clipped;

		if (raw.delta_ang_dt > .0001f && raw.delta_vel_dt > .0001f) {
			const matrix::Vector3f accel = raw.delta_vel / raw.delta_vel_dt;
			const matrix::Vector3f gyro = raw.delta_ang / raw.delta_ang_dt;

			if (!_quality_started) { _accel_lpf = accel; _gyro_lpf = gyro; _quality_started = true; }

			const float alpha = math::constrain(raw.delta_ang_dt / (.02f + raw.delta_ang_dt), 0.f, 1.f);
			_accel_lpf += alpha * (accel - _accel_lpf);
			_gyro_lpf += alpha * (gyro - _gyro_lpf);
			q.healthy = accel.isAllFinite() && gyro.isAllFinite() && (accel - _accel_lpf).norm() < 5.f
				    && (gyro - _gyro_lpf).norm() < .5f;
		}

		_quality.push(q);
	}

	bool quality(uint64_t sample, float dt, bool &clipped) const
	{
		const uint64_t span = uint64_t(dt * 1.e6f);
		bool healthy = true;
		uint64_t first = 0, last = 0;

		const uint64_t begin = sample > span + 1000 ? sample - span - 1000 : 0;

		for (unsigned i = _quality.lower_bound(begin); i < _quality.count(); ++i) {
			const auto &q = _quality.at(i);

			if (q.sample > sample) { break; }

			if (!first) { first = q.sample; }

			last = q.sample;
			clipped |= q.clipped;
			healthy &= q.healthy;
		}

		return first && last && sample - first + 4000 >= span && sample - last <= 4000 && healthy;
	}

	void publish(uint64_t now)
	{
		if (now >= _last_publish && now - _last_publish < 100000) { return; }

		_last_publish = now;
		_status.timestamp = now;
		_status.injected_sample = _guard.injected_sample();
		_status.stage = static_cast<uint8_t>(_guard.stage());
		_status.reason = static_cast<uint8_t>(_guard.reason());
		_status.injected = _guard.injected();
		_status.direct_warning = _guard.direct_warning();
		_status.ready = _enabled && _owner_current && ground(now) && now >= _last_sample
				&& now - _last_sample < 500000 && _guard.ready(_last_sample);
		_pub.publish(_status);
	}

	uORB::Subscription _selector_sub{ORB_ID(estimator_selector_status)};
	uORB::Subscription _sensor_sub{ORB_ID(sensor_selection)};
	AlignmentOwner _owner;
	uORB::Subscription _reference_sub{ORB_ID(moving_base_aligned)};
	uORB::Subscription _gps_sub{ORB_ID(vehicle_gps_position)};
	uORB::Subscription _status_sub{ORB_ID(vehicle_status)};
	uORB::Subscription _land_sub{ORB_ID(vehicle_land_detected)};
	uORB::Publication<moving_base_status_s> _pub{ORB_ID(moving_base_init_status)};
	const param_t _enable_handle{param_find("MB_AL_EN")};
	const param_t _role_handle{param_find("MB_ROLE")};
	AlignmentHistory<AlignmentGuard::Observation, 64> _references;
	AlignmentHistory<Heading, 16> _headings;
	AlignmentHistory<Quality, 256> _quality;
	AlignmentGuard _guard;
	AlignmentFilter _filter;
	AlignmentGuard::Observation _observation{};
	AlignmentFilter::State _reference{}, _candidate{}, _independent{};
	AlignmentFilter::Imu _filter_imu{};
	matrix::Vector3f _verify_gyro_bias{}, _verify_accel_bias{}, _accel_lpf{}, _gyro_lpf{};
	vehicle_status_s _vehicle_status{};
	vehicle_land_detected_s _land{};
	moving_base_status_s _status{};
	uint64_t _last_sample{}, _last_publish{}, _last_correction{}, _verify_anchor{}, _latest_reference{}, _latest_heading{};
	uint32_t _current_epoch{}, _current_generation{};
	uint32_t _budget{300};
	uint8_t _system{1}, _component{1};
	bool _enabled{}, _owner_current{}, _prepared{}, _filter_started{}, _filter_fault{}, _quality_started{};
	bool _reference_current{}, _heading_current{};
};
} // namespace moving_base
