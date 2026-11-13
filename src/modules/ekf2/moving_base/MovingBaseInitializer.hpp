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
#include <px4_platform_common/atomic.h>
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
#include <uORB/topics/estimator_status.h>

namespace moving_base
{

// 每个EKF实例各持一个初始化器；独立历史、IMU质量、注入与原生复核。
// 构造期分配，固定容量，不增加任务。只有当前主实例发布公共就绪诊断。
class Initializer
{
public:
	void configure(bool enabled, bool role2, uint32_t budget, uint8_t system, uint8_t component, int32_t heading_mode = 0)
	{
		_enabled = enabled && role2;
		_budget = math::constrain<uint32_t>(budget, 1, 2000);
		_system = system;
		_component = component;
		_guard.configure(enabled, role2);

		if (_heading_mode >= 0 && _heading_mode != heading_mode) {
			_guard.invalidate(AlignmentGuard::Reason::Configuration);
			_filter_started = _native_anchor = false;
			_heading_source = 255;
			_static_since = _static_last = 0;
		}

		_heading_mode = heading_mode;
	}

	bool bind(uint8_t instance, uint32_t gyro, bool multi)
	{
		// 本实例的身份固定，不把全局选择器切换代次当作本实例IMU变化。
		const auto change = _owner.select(instance, gyro, 0, multi, _guard.injected(),
						 _guard.stage() == AlignmentGuard::Stage::Locked);
		_owner_current = change != AlignmentOwner::Change::Rejected;
		if (!_owner_current) {
			_guard.invalidate(AlignmentGuard::Reason::PrimaryChanged);
			_prepared = false;
			return false;
		}
		if (change == AlignmentOwner::Change::Rebind) {
			_references.clear(); _headings.clear(); _quality.clear();
			_guard = AlignmentGuard{};
			_guard.configure(_enabled, _enabled);
			_filter_started = _filter_fault = false;
			_reference_current = _heading_current = _prepared = false;
			_last_sample = _last_publish = _last_correction = 0;
			_latest_reference = _latest_heading = _static_since = _static_last = 0;
			_heading_source = 255;
			_native_anchor = _heading_fallback_used = _native_reset_known = false;
			_status = {};
			_status.estimator_instance = instance;
			_status.gyro_device_id = gyro;
			_status.multi_mode = multi;
		}
		return true;
	}
	bool injected() const { return _guard.injected(); }
	const moving_base_status_s &status() const { return _status; }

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

		if (_heading_mode < 0 || _heading_mode > 2) {
			_guard.invalidate(AlignmentGuard::Reason::Configuration);
			publish(now);
			return;
		}

		_status_sub.update(&_vehicle_status);
		_land_sub.update(&_land);
		const bool armed = _vehicle_status.arming_state == vehicle_status_s::ARMING_STATE_ARMED;
		_guard.set_armed(armed);

		if (armed) { ekf.lockMovingBaseInitialization(); }

		if (!_enabled || armed || _guard.stage() == AlignmentGuard::Stage::Locked) { publish(now); return; }

		if (!_owner_current) { publish(now); return; }

		if (_guard.injected()) {
			if (!ekf.movingBaseImuReady()) { return; }
			const auto &imu = ekf.get_imu_sample_delayed();
			if (!imu.time_us || imu.time_us <= _last_sample) { return; }
			_last_sample = _status.timestamp_sample = imu.time_us;
			_prepared = true;
			return;
		}

		const auto &imu_fault = ekf.fault_status_flags();
		const bool native_imu_healthy = !imu_fault.bad_acc_vertical && !imu_fault.bad_acc_clipping;
		const bool native_heading_ready = ekf.movingBaseGnssHeadingReady();
		collect(raw, clipped, now, yaw_offset_deg, native_imu_healthy, ekf);

		if (!ekf.movingBaseImuReady()) { return; }

		const auto &imu = ekf.get_imu_sample_delayed();

		if (!imu.time_us || imu.time_us <= _last_sample) { return; }

		_last_sample = imu.time_us;
		_status.timestamp_sample = imu.time_us;
		_guard.tick(imu.time_us);

		// Delayed processing does not authorize using a stream already known to
		// be dead/invalid at receipt time. Catch reconnects before replaying history.
		if (!_latest_reference || now < _latest_reference || now - _latest_reference > 100000 || !_reference_current) {
			AlignmentGuard::Reason reason = !_latest_reference || now < _latest_reference || now - _latest_reference > 100000 ?
						      AlignmentGuard::Reason::ReferenceStale : _reference_reason;
			moving_base_status_s receiver{};

			// 仅在参考条件失败时读诊断，区分缺参考与接收端明确报告的未同步。
			if (_receiver_status_sub.copy(&receiver) && receiver.timestamp && now >= receiver.timestamp
			    && now - receiver.timestamp < 2000000 && receiver.reason == 6 && !receiver.mapping_ready) {
				reason = AlignmentGuard::Reason::SyncUnavailable;
			}

			_guard.invalidate(reason);
			_filter_started = false;
			publish(now);
			return;
		}


		AlignmentGuard::Observation a{}, b{};

		if (!_references.bracket(imu.time_us, 100000, a, b)
		    || !interpolateObservation(a, b, imu.time_us, _observation)) {
			_guard.invalidate(AlignmentGuard::Reason::ReferenceTime);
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

		float heading = 0.f;
		AlignmentGuard::Reason heading_reason = !_latest_heading ? AlignmentGuard::Reason::HeadingMissing :
						       !_heading_current ? _heading_reason : AlignmentGuard::Reason::HeadingTime;
		const bool heading_fresh = _latest_heading && now >= _latest_heading && now - _latest_heading <= 500000 && _heading_current;
		if (!native_heading_ready) { heading_reason = AlignmentGuard::Reason::HeadingMissing; }
		_observation.heading_valid = native_heading_ready && heading_fresh && matchHeading(_headings, imu.time_us, heading,
						_observation.heading_accuracy, &heading_reason);
		uint8_t source = 0; // 0双天线，1静止原生磁航向；不得将航迹角当作机体航向。

		if (_heading_mode == 1) {
			const auto &control = ekf.control_status_flags();
			const float variance = ekf.getYawVar();
			const float heading_ratio = ekf.getHeadingInnovationTestRatio();
			const bool native_valid = control.tilt_align && control.yaw_align && (control.mag_hdg || control.mag_3D)
						  && !control.mag_fault && !control.mag_field_disturbed
						  && ekf.state().quat_nominal.isAllFinite()
						  && fabsf(ekf.state().quat_nominal.norm_squared() - 1.f) < .01f
						  && std::isfinite(variance) && variance > 0.f
						  && std::isfinite(heading_ratio) && heading_ratio >= 0.f && heading_ratio <= 1.f;
			const bool stationary = ground(now) && control.vehicle_at_rest
						&& matrix::Vector3f(_observation.velocity).isAllFinite()
						&& matrix::Vector3f(_observation.velocity).norm() < .15f;

			if (!stationary || !native_valid || !_static_last || imu.time_us <= _static_last
			    || imu.time_us - _static_last > 100000) {
				_static_since = 0;
				if (!_guard.injected()) { _native_anchor = false; }
			}

			_static_last = imu.time_us;
			if (stationary && native_valid && !_static_since) { _static_since = imu.time_us; }

			if (!_observation.heading_valid) {
				source = 1;
				_observation.heading_valid = stationary && native_valid && _static_since
							    && imu.time_us - _static_since >= 1000000;
				heading_reason = !native_valid ? AlignmentGuard::Reason::NativeHeadingInvalid : AlignmentGuard::Reason::StaticHeadingWaiting;

				if (_observation.heading_valid) {
					// 仅首次取值，之后不回读注入后的自身航向作为复核参考，避免循环自证。
					if (!_native_anchor) {
						_native_yaw = matrix::Eulerf(ekf.state().quat_nominal).psi();
						_native_accuracy = sqrtf(variance);
						_native_anchor = true;
					}

					heading = _native_yaw;
					_observation.heading_accuracy = _native_accuracy;
				}
			}
		}

		if (!_observation.heading_valid) {
			_guard.invalidate(heading_reason);
			_filter_started = false;
			publish(now);
			return;
		}

		if (_heading_source != 255 && _heading_source != source) {
			_guard.invalidate(AlignmentGuard::Reason::Source);
			_filter_started = _native_anchor = false;
			_heading_source = source;
			publish(now);
			return;
		}

		_heading_source = source;
		_observation.native_heading = source == 1;
		_observation.clipped = false;
		const auto quality_reason = qualityCoverage(_quality, imu.time_us, imu.delta_ang_dt, imu.delta_vel_dt, _observation.clipped);
		_observation.imu_healthy = quality_reason == AlignmentGuard::Reason::None;

		if (quality_reason == AlignmentGuard::Reason::ImuCoverage || quality_reason == AlignmentGuard::Reason::ImuData) {
			_guard.invalidate(quality_reason);
			_filter_started = false;
			publish(now);
			return;
		}

		// mode2仅适用于已确认同向、平行安装；其他模式仍用车载绝对航向转换平面法向。
		const bool attitude_valid = _heading_mode == 2 ?
			composeParallelAttitude(_observation.q, heading, _observation.q) :
			(_observation.flags & 2u) && composePlateAttitude(_observation.q, heading, _observation.q);

		if (!attitude_valid) { _observation.flags &= ~1u; }

		if (_observation.gyro_device_id != gyro_id || _observation.source_system != _system
		    || _observation.source_component != _component) { _observation.flags = 0; }

		if (!_guard.observe(_observation, imu.time_us)) {
			_filter_started = false;
			publish(now);
			return;
		}

		_heading_fallback_used |= source == 1;

		_filter_imu = {};
		_filter_imu.sample = imu.time_us;
		_filter_imu.angle_dt = imu.delta_ang_dt;
		_filter_imu.velocity_dt = imu.delta_vel_dt;
		_filter_imu.delta_angle = imu.delta_ang - ekf.getGyroBias() * imu.delta_ang_dt;
		_filter_imu.delta_velocity = imu.delta_vel - ekf.getAccelBias() * imu.delta_vel_dt;
		_reference.sample = imu.time_us;
		_reference.q = matrix::Quatf(_observation.q);
		_reference.velocity = matrix::Vector3f(_observation.velocity);
		_status.filter_elapsed_us = 0;

		{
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
			const auto &control = ekf.control_status_flags();
			if (ekf.attitude_valid() && ekf.state().quat_nominal.isAllFinite()
			    && fabsf(ekf.state().quat_nominal.norm_squared() - 1.f) < .01f) {
				const matrix::Eulerf own(ekf.state().quat_nominal);
				float yaw = matrix::Eulerf(_candidate.q).psi();
				const float variance = ekf.getYawVar();
				if (control.yaw_align && (control.gnss_yaw || _observation.native_heading)
				    && std::isfinite(variance) && variance > 0.f
				    && std::isfinite(ekf.getHeadingInnovationTestRatio()) && ekf.getHeadingInnovationTestRatio() <= 1.f) {
					yaw = own.psi();
					_observation.heading_accuracy = math::max(_observation.heading_accuracy, sqrtf(variance));
				}
				_candidate.q = matrix::Quatf(matrix::Eulerf(own.phi(), own.theta(), yaw));
			}
			if (control.gnss_vel && !control.inertial_dead_reckoning && !control.wind_dead_reckoning
			    && ekf.isLocalHorizontalPositionValid() && ekf.isLocalVerticalVelocityValid()
			    && ekf.state().vel.isAllFinite()) { _candidate.velocity = ekf.state().vel; }
			_candidate.q.copyTo(_status.candidate_q);
			_candidate.velocity.copyTo(_status.candidate_velocity);

			if (_guard.can_inject() && ground(now)) {
				// Parameters normally refresh outside the hot path. At this single
				// state-write boundary, confirm a live disable has not overtaken us.
				int32_t enabled = 0, role = 0, heading_mode = -1;
				param_get(_enable_handle, &enabled);
				param_get(_role_handle, &role);
				param_get(_heading_mode_handle, &heading_mode);

				if (enabled != 1 || role != 2 || heading_mode != _heading_mode) {
					_enabled = false;
					_guard.configure(false, false);
					publish(now);
					return;
				}

				// 仅匹配本EKF的IMU身份；备用实例也独立接纳初值，不要求是当前主实例。
				if (!_owner_current || gyro_id != _owner.gyro()) {
					_guard.invalidate(AlignmentGuard::Reason::PrimaryChanged);
					_owner_current = false;
					publish(now);
					return;
				}

				ekf.requestMovingBaseInitialization(imu.time_us, _candidate.q, _candidate.velocity,
								 _observation.heading_accuracy, _observation.native_heading);
			}
		}

		_prepared = true;
	}

	void finish(Ekf &ekf, uint64_t now, bool updated)
	{
		if (_prepared && updated) {
			if (!_guard.injected() && ekf.movingBaseInitializedSample() == _reference.sample) {
				if (_guard.acknowledge_injection(_reference.sample, _reference.sample)) { any_injected().store(true); }

			} else if (_guard.injected()) {
				estimator_status_s status{};
				const auto &control = ekf.control_status_flags();
				const bool fresh_status = _native_status_sub.ChangeInstance(_owner.instance())
					&& _native_status_sub.copy(&status) && status.timestamp_sample > _guard.injected_sample()
					&& now >= status.timestamp && now - status.timestamp < 2000000;
				bool native_gnss_healthy = true;
#if defined(CONFIG_EKF2_GNSS)
				native_gnss_healthy = !(control.gnss_pos || control.gnss_vel) || ekf.gps_checks_passed();
#endif
				const bool healthy = fresh_status && ground(now) && ekf.attitude_valid() && control.yaw_align
					&& ekf.fault_status().value == 0
					&& !status.pre_flt_fail_innov_heading && !status.pre_flt_fail_innov_height
					&& !status.pre_flt_fail_innov_pos_horiz && !status.pre_flt_fail_innov_vel_horiz
					&& !status.pre_flt_fail_innov_vel_vert && !status.pre_flt_fail_mag_field_disturbed
					&& native_gnss_healthy
					&& ekf.isLocalHorizontalPositionValid() && ekf.isLocalVerticalPositionValid()
					&& ekf.isLocalVerticalVelocityValid() && !control.fake_pos && !control.valid_fake_pos
					&& !control.inertial_dead_reckoning && !control.wind_dead_reckoning
					&& ekf.state().quat_nominal.isAllFinite() && ekf.state().vel.isAllFinite();
				const bool reset = !_native_reset_known || status.reset_count_quat != _native_quat_reset
					|| status.reset_count_vel_ne != _native_vel_reset || status.reset_count_vel_d != _native_vz_reset;
				if (fresh_status) {
					_native_reset_known = true; _native_quat_reset = status.reset_count_quat;
					_native_vel_reset = status.reset_count_vel_ne; _native_vz_reset = status.reset_count_vel_d;
				}
				_guard.verify_native(_last_sample, healthy, reset, _last_sample);
			}

		}

		publish(now);
	}

private:
	// 任一备用实例已注入，也不能通过关闭MB开关绕过地面复核；仅板重启清除。
	static px4::atomic_bool &any_injected()
	{
		static px4::atomic_bool injected{false};
		return injected;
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

	using Heading = HeadingSample;
	AlignmentGuard::Reason _reference_reason{AlignmentGuard::Reason::ReferenceStale};
	AlignmentGuard::Reason _heading_reason{AlignmentGuard::Reason::HeadingMissing};
	using Quality = ImuQuality;


	bool ground(uint64_t now) const
	{
		return _vehicle_status.timestamp && now >= _vehicle_status.timestamp && now - _vehicle_status.timestamp < 3000000
		       && _vehicle_status.arming_state != vehicle_status_s::ARMING_STATE_ARMED
		       && _land.timestamp && now >= _land.timestamp && now - _land.timestamp < 3000000 && _land.landed;
	}

	void collect(const estimator::imuSample &raw, bool clipped, uint64_t now, float yaw_offset_deg, bool native_imu_healthy, Ekf &ekf)
	{
		moving_base_state_s received{};

		if (_reference_sub.update(&received)) {
			AlignmentGuard::Observation o{};
			o.sample = received.timestamp_sample;
			o.epoch = received.reference_epoch;
			o.generation = received.mapping_generation;
			// 公共参考的时间栅格来自接收层选中IMU，不是该IMU的测量。
			// 各实例随后插值到自己的真实延迟IMU时刻，并用自己的原始积分质量验证。
			o.gyro_device_id = _owner.gyro();
			o.source_system = received.source_system;
			o.source_component = received.source_component;
			o.flags = received.validity_flags;
			matrix::Quatf(received.q).copyTo(o.q);
			matrix::Vector3f(received.velocity).copyTo(o.velocity);
			o.mapping_budget_us = received.mapping_budget_us;

			const bool stale = received.timestamp > now || now - received.timestamp > 100000 || o.sample > now
					   || now - o.sample > 100000;

			if (stale) { o.flags = 0; }

			_reference_reason = stale ? AlignmentGuard::Reason::ReferenceStale :
					    !(o.flags & 1u) ? AlignmentGuard::Reason::CarTilt :
					    _heading_mode != 2 && !(o.flags & 2u) ? AlignmentGuard::Reason::CarHeading :
					    !(o.flags & 4u) ? AlignmentGuard::Reason::CarHorizontalVelocity :
					    !(o.flags & 8u) ? AlignmentGuard::Reason::CarVerticalVelocity : AlignmentGuard::Reason::ReferenceInvalid;

			_latest_reference = received.timestamp;
			const uint8_t required = _heading_mode == 2 ? 13u : 15u;
			_reference_current = (o.flags & required) == required;
			_current_epoch = o.epoch;
			_current_generation = o.generation;

			if (_heading_mode == 2 && (o.flags & 1u)) {
				// 进入初始化历史前去除车载航向，避免其漂移影响倾角插值。
				const matrix::Eulerf tilt{matrix::Quatf(o.q)};
				matrix::Quatf(matrix::Eulerf(tilt.phi(), tilt.theta(), 0.f)).copyTo(o.q);
			}

			_references.push(o);
		}

		sensor_gps_s gps{};

		if (_gps_sub.update(&gps)) {
			Heading h{};
			h.sample = gps.timestamp_sample ? gps.timestamp_sample : gps.timestamp;
			h.yaw = gps.heading;
			h.accuracy = ekf.movingBaseGnssHeadingUncertainty(gps.heading_accuracy);

			if (!std::isfinite(gps.heading_offset)) { h.yaw = matrix::wrap_pi(h.yaw - math::radians(yaw_offset_deg)); }

			// 接收层只保留数值与时间完整性；定位质量、欺骗/干扰及融合准入由本实例原生判据负责。
			h.valid = std::isfinite(h.yaw) && validHeadingUncertainty(h.accuracy)
				&& h.sample <= now && now - h.sample < 500000 && gps.timestamp <= now && now - gps.timestamp < 500000;
			_latest_heading = gps.timestamp;
			_heading_current = h.valid;
			_heading_reason = h.sample > now || now - h.sample >= 500000 || gps.timestamp > now || now - gps.timestamp >= 500000 ?
				AlignmentGuard::Reason::HeadingTime : AlignmentGuard::Reason::HeadingMissing;
			_headings.push(h);
		}

		Quality q{}; q.sample = raw.time_us; q.clipped = clipped;
		q.healthy = native_imu_healthy;
		q.data_valid = false;

		if (std::isfinite(raw.delta_ang_dt) && std::isfinite(raw.delta_vel_dt)
		    && raw.delta_ang_dt > .0001f && raw.delta_vel_dt > .0001f && raw.delta_ang_dt <= .1f && raw.delta_vel_dt <= .1f) {
			const float span = raw.delta_ang_dt < raw.delta_vel_dt ? raw.delta_ang_dt : raw.delta_vel_dt;
			const uint64_t duration = uint64_t(span * 1.e6f + .5f);
			q.begin = raw.time_us > duration ? raw.time_us - duration : 0;
			const matrix::Vector3f accel = raw.delta_vel / raw.delta_vel_dt;
			const matrix::Vector3f gyro = raw.delta_ang / raw.delta_ang_dt;

			// IMU健康复用原生故障/削顶判据，仅对积分输入做数值检查，不另设振动阈值。
			q.data_valid = accel.isAllFinite() && gyro.isAllFinite();
		}

		_quality.push(q);
	}

	void publish(uint64_t now)
	{
		if (now >= _last_publish && now - _last_publish < 100000) { return; }

		_last_publish = now;
		_status.timestamp = now;
		_status.last_reference = _latest_reference;
		_status.injected_sample = _guard.injected_sample();
		_status.stage = static_cast<uint8_t>(_guard.stage());
		_status.reason = initializationOutputReason(static_cast<uint8_t>(_guard.reason()));
		_status.injected = _guard.injected();
		_status.any_injected = any_injected().load();
		_status.direct_warning = _guard.direct_warning();
		_status.heading_fallback = _heading_fallback_used;
		_status.ready = _enabled && _owner_current && ground(now) && now >= _last_sample
				&& now - _last_sample < 500000 && _guard.ready(_last_sample);
		// 备用实例保留内部状态；只有当前主实例发布公共诊断，选择器代次用于解锁端防竞态。
		if (_owner.multi()) {
			estimator_selector_status_s selector{};
			if (!_selector_sub.copy(&selector) || !selector.timestamp || now < selector.timestamp
			    || now - selector.timestamp >= 2000000 || selector.primary_instance != _owner.instance()
			    || selector.gyro_device_id != _owner.gyro()) { return; }
			_status.selector_generation = selector.instance_changed_count;
		}
		_pub.publish(_status);
	}

	uORB::Subscription _native_status_sub{ORB_ID(estimator_status)};
	bool _native_reset_known{};
	uint8_t _native_quat_reset{}, _native_vel_reset{}, _native_vz_reset{};
	uORB::Subscription _selector_sub{ORB_ID(estimator_selector_status)};
	AlignmentOwner _owner;
	uORB::Subscription _reference_sub{ORB_ID(moving_base_aligned)};
	uORB::Subscription _receiver_status_sub{ORB_ID(moving_base_status)};
	uORB::Subscription _gps_sub{ORB_ID(vehicle_gps_position)};
	uORB::Subscription _status_sub{ORB_ID(vehicle_status)};
	uORB::Subscription _land_sub{ORB_ID(vehicle_land_detected)};
	uORB::Publication<moving_base_status_s> _pub{ORB_ID(moving_base_init_status)};
	const param_t _enable_handle{param_find("MB_AL_EN")};
	const param_t _role_handle{param_find("MB_ROLE")};
	const param_t _heading_mode_handle{param_find("MB_HDG_MODE")};
	AlignmentHistory<AlignmentGuard::Observation, 64> _references;
	AlignmentHistory<Heading, 16> _headings;
	AlignmentHistory<Quality, 256> _quality;
	AlignmentGuard _guard;
	AlignmentFilter _filter;
	AlignmentGuard::Observation _observation{};
	AlignmentFilter::State _reference{}, _candidate{};
	AlignmentFilter::Imu _filter_imu{};
	vehicle_status_s _vehicle_status{};
	vehicle_land_detected_s _land{};
	moving_base_status_s _status{};
	uint64_t _last_sample{}, _last_publish{}, _last_correction{}, _latest_reference{}, _latest_heading{};
	uint32_t _current_epoch{}, _current_generation{};
	uint32_t _budget{300};
	int32_t _heading_mode{-1};
	uint64_t _static_since{}, _static_last{};
	float _native_yaw{}, _native_accuracy{};
	uint8_t _heading_source{255};
	bool _native_anchor{}, _heading_fallback_used{};
	uint8_t _system{1}, _component{1};
	bool _enabled{}, _owner_current{}, _prepared{}, _filter_started{}, _filter_fault{};
	bool _reference_current{}, _heading_current{};
};
} // namespace moving_base
