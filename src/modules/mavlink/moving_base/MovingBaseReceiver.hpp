/****************************************************************************
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 ****************************************************************************/
#pragma once
#include "MovingBaseReceiverCore.hpp"
#include "MovingBaseLeverArm.hpp"
#include <parameters/param.h>
#include <uORB/Publication.hpp>
#include <uORB/Subscription.hpp>
#include <uORB/SubscriptionMultiArray.hpp>
#include <uORB/topics/sensor_selection.h>
#include <uORB/topics/vehicle_imu.h>
#include <uORB/topics/moving_base_state.h>
#include <uORB/topics/moving_base_status.h>

class MovingBaseReceiver
{
public:
	MovingBaseReceiver(uint8_t sys, uint8_t comp, uint64_t timeout) : _core(sys, comp, timeout)
	{
		// 对象仅在角色2创建；杆臂参数重启生效，采样和发布热路径不查参数。
		float lever[3]{};
		const char *names[3] = {"MB_LEV_X", "MB_LEV_Y", "MB_LEV_Z"};
		for (unsigned i = 0; i < 3; ++i) { if (param_get(param_find(names[i]), &lever[i]) != 0) { lever[i] = NAN; } }
		_lever.set(lever);
	}
	void reject_sync(uint64_t now) { _core.reject_sync(now, moving_base::Receiver::SOURCE); }
	void request(uint64_t token) { _core.request(token); }
	bool source(uint8_t sys, uint8_t comp) const { return _core.source(sys, comp); }
	bool sync(uint8_t sys, uint8_t comp, int64_t remote, int64_t token, uint64_t now) { return _core.sync(sys, comp, remote, token, now); }
	void receive(uint8_t sys, uint8_t comp, const moving_base::Reference &r, uint64_t now)
	{
		if (!_core.receive(sys, comp, r, now)) { return; }
		moving_base_state_s raw{};
		raw.timestamp = now;
		_core.clock.to_local(r.publication, now, raw.timestamp_reference_mapped);
		raw.remote_publication = r.publication; raw.remote_attitude_sample = r.attitude;
		raw.remote_velocity_sample = r.velocity; raw.remote_angular_velocity_sample = r.angular;
		raw.mapping_generation = _core.clock.generation; raw.reference_epoch = _core.epoch;
		std::memcpy(raw.q, r.q, sizeof(raw.q)); std::memcpy(raw.velocity, r.v, sizeof(raw.velocity));
		std::memcpy(raw.angular_velocity, r.w, sizeof(raw.angular_velocity));
		raw.validity_flags = r.flags; raw.estimator_instance = r.estimator;
		raw.quat_reset_counter = r.quat_reset; raw.vxy_reset_counter = r.vxy_reset; raw.vz_reset_counter = r.vz_reset;
		raw.source_system = sys; raw.source_component = comp; _received.publish(raw);
	}
	void poll(uint64_t now, bool enabled)
	{
		if (!enabled) {
			if (_active) { _core.clear(); _imu_count = 0; _last_target = 0; _lever_unavailable = false; publish_invalid(now); publish_status(now); _active = false; }
			return;
		}
		_active = true;
		if (_had_aligned && (_published_epoch != _core.epoch || !_core.clock.ready(now))) { publish_invalid(now); }
		sensor_selection_s selected{}; _selection.copy(&selected);
		vehicle_imu_s imu{};
		bool updated = false;
		for (auto &sub : _imu) {
			if (sub.update(&imu) && selected.gyro_device_id && imu.gyro_device_id == selected.gyro_device_id) { updated = true; break; }
		}
		if (updated && imu.timestamp_sample && imu.timestamp_sample <= now) {
			if (_gyro_device != imu.gyro_device_id) { _imu_count = 0; _last_target = 0; _gyro_device = imu.gyro_device_id; publish_invalid(now); }
			if (!_imu_count || imu.timestamp_sample > _imu_times[(_imu_next + 63) % 64]) {
				_imu_times[_imu_next] = imu.timestamp_sample; _imu_next = (_imu_next + 1) % 64;
				if (_imu_count < 64) { ++_imu_count; }
			}
		}
		const uint64_t latest = _core.latest_target(now);
		moving_base::Aligned aligned{};
		bool published = false;
		for (unsigned i = 0; latest && i < _imu_count; ++i) {
			const auto target = _imu_times[(_imu_next + 63 - i) % 64];
			if (target <= _last_target) { break; }
			if (target > latest || now - target > 100000) { continue; }
			if (_core.align(target, now, aligned)) {
				moving_base_state_s out{};
				out.timestamp = now; out.timestamp_sample = target; out.gyro_device_id = _gyro_device;
				out.mapping_generation = _core.clock.generation; out.reference_epoch = _core.epoch;
				std::memcpy(out.q, aligned.q, sizeof(out.q)); std::memcpy(out.velocity, aligned.v, sizeof(out.velocity));
				std::memcpy(out.angular_velocity, aligned.w, sizeof(out.angular_velocity));
				out.validity_flags = aligned.flags;
				out.lever_arm_compensated = _lever.apply(out.q, out.angular_velocity, out.velocity, out.validity_flags);
				_lever_unavailable = (aligned.flags & 12) != (out.validity_flags & 12);
				out.mapping_budget_us = _core.clock.budget();
				out.source_system = _core.source_system(); out.source_component = _core.source_component();
				// 最终无效帧仍发布撤销并消费目标时刻，但不计入有效对齐数。
				_aligned.publish(out); _had_aligned = out.validity_flags != 0;
				_published_epoch = _core.epoch; _last_target = target;
				if (out.validity_flags) { ++_aligned_count; _last_valid_target = target; }
				published = true; break;
			}
		}
		if (!published && (!latest || !_imu_count || !output_fresh(now))) { _core.align(now, now, aligned); }
		// 参考仍在到达但目标IMU停止时，也必须按已有100ms样本时效撤销旧快照。
		if ((!latest || !output_fresh(now)) && _had_aligned) { publish_invalid(now); }
		if (now - _last_status >= 1000000 || _last_reason != status_reason(now) || _last_ready != _core.clock.ready(now)) { publish_status(now); }
	}
private:
	moving_base::Receiver _core;
	moving_base::LeverArm _lever;
	uORB::SubscriptionMultiArray<vehicle_imu_s, 4> _imu{ORB_ID::vehicle_imu};
	uORB::Subscription _selection{ORB_ID(sensor_selection)};
	uORB::Publication<moving_base_state_s> _received{ORB_ID(moving_base_received)};
	uORB::Publication<moving_base_state_s> _aligned{ORB_ID(moving_base_aligned)};
	uORB::Publication<moving_base_status_s> _status{ORB_ID(moving_base_status)};
	uint64_t _imu_times[64]{}, _last_target{}, _last_valid_target{}, _last_status{};
	unsigned _imu_count{}, _imu_next{};
	uint32_t _aligned_count{}, _gyro_device{}, _published_epoch{};
	moving_base::Receiver::Reason _last_reason{moving_base::Receiver::DISABLED};
	bool _active{true}, _last_ready{}, _had_aligned{}, _lever_unavailable{};
	static bool target_fresh(uint64_t target, uint64_t now)
	{
		return target && now >= target && now - target <= 100000;
	}
	bool output_fresh(uint64_t now) const { return _had_aligned && target_fresh(_last_valid_target, now); }
	moving_base::Receiver::Reason status_reason(uint64_t now) const
	{
		if (_core.reason != moving_base::Receiver::NONE && _core.reason != moving_base::Receiver::NO_BRACKET) { return _core.reason; }
		if (_lever_unavailable && target_fresh(_last_target, now)) { return moving_base::Receiver::LEVER_UNAVAILABLE; }
		if (_core.reason != moving_base::Receiver::NONE) { return _core.reason; }
		return output_fresh(now) ? moving_base::Receiver::NONE : moving_base::Receiver::NO_BRACKET;
	}

	void publish_invalid(uint64_t now)
	{
		if (!_had_aligned) { return; }
		moving_base_state_s out{}; out.timestamp = now;
		out.mapping_generation = _core.clock.generation; out.reference_epoch = _core.epoch;
		out.source_system = _core.source_system(); out.source_component = _core.source_component();
		_aligned.publish(out); _had_aligned = false;
	}
	void publish_status(uint64_t now)
	{
		moving_base_status_s s{};
		s.timestamp = now; s.last_reference = _core.last_reference(); s.last_sync = _core.clock.last();
		s.timestamp_sample = _last_valid_target;
		s.last_reject = _core.last_reject; s.last_reject_reason = _core.last_reject_reason;
		s.ready = _active && status_reason(now) == moving_base::Receiver::NONE && output_fresh(now);
		s.accepted = _core.accepted; s.rejected = _core.rejected; s.sync_accepted = _core.sync_accepted;
		s.sync_rejected = _core.sync_rejected; s.aligned = _aligned_count;
		s.mapping_generation = _core.clock.generation; s.reference_epoch = _core.epoch;
		s.mapping_ready = _core.clock.ready(now); s.mapping_budget_us = _core.clock.budget();
		s.reason = status_reason(now); s.source_system = _core.source_system(); s.source_component = _core.source_component();
		_status.publish(s); _last_status = now; _last_reason = status_reason(now); _last_ready = s.mapping_ready;
	}
};
