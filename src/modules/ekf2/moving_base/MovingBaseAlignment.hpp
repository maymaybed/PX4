/****************************************************************************
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 ****************************************************************************/
#pragma once

#include <cmath>
#include <cstdint>
#include <matrix/matrix/math.hpp>

namespace moving_base
{

// 仅排除非物理数值范围；原生磁航向准入由适配器的原生健康状态判定。
// 仅检查不确定度能否用于数值运算，不另设GNSS/磁航向质量上限。
inline bool validHeadingUncertainty(float sigma)
{
	return std::isfinite(sigma) && sigma > 0.f && std::isfinite(sigma * sigma);
}

// 保留机载倾角前，与同一延迟时间轴、已转换到机载坐标的车载倾角比较。
// 首版5度：历史运动启动不一致样本约7~9度；尚须更多实测复核。
// 比较机体系重力方向，排除航向差；不是重复原生IMU健康检查。
inline bool nativeTiltConsistent(const matrix::Quatf &reference, const matrix::Quatf &native, float &difference)
{
	difference = NAN;

	if (!reference.isAllFinite() || !native.isAllFinite()
	    || fabsf(reference.norm_squared() - 1.f) > .01f || fabsf(native.norm_squared() - 1.f) > .01f) {
		return false;
	}

	const matrix::Vector3f reference_down = matrix::Dcmf(reference.normalized()).row(2);
	const matrix::Vector3f native_down = matrix::Dcmf(native.normalized()).row(2);
	difference = atan2f(reference_down.cross(native_down).norm(), reference_down.dot(native_down));
	constexpr float max_tilt_difference = 5.f * .01745329252f; // rad
	return difference <= max_tilt_difference;
}

// Initialization policy only. No parameter access, allocation, sensor publication,
// navigation-state writes or flight-mode actions. An adapter must provide time-
// matched observations and independent IMU verification before using this policy.
class AlignmentGuard
{
public:

	enum class Stage : uint8_t { Disabled, Collecting, Candidate, Verifying, Ready, Failed, Locked };
	enum class Reason : uint8_t {
		None, Disabled, Time, Source, Validity, Heading, NativeImuHealth, Jump,
		Settling, FilterUnavailable, AwaitingInjection, Verification, Armed, Configuration,
		ImuData, Ground, Bias, PrimaryChanged,
		HeadingMissing, HeadingAccuracy, HeadingStale, HeadingTime, HeadingInvalid, // 19/20/22仅兼容旧记录
		ReferenceStale, ReferenceInvalid, ReferenceTime, HeadingRate,
		CarTilt, CarHeading, CarHorizontalVelocity, CarVerticalVelocity,
		VerifyTime, VerifyImu, VerifyImuAngle, VerifyImuVelocity, VerifyNavigationAngle, VerifyNavigationVelocity,
		SyncUnavailable, // 37：接收端明确报告等待私有时间同步
		StaticHeadingWaiting, NativeHeadingInvalid, // 38旧版静止窗口不足（兼容保留），39备用航向无效
		ImuCoverage, // 40：IMU真实积分区间未连续覆盖目标窗口
		NativeConvergence, // 41：兼容旧记录，新流程统一输出11
		PrimaryPending // 42：等待当前选中实例自己的对准/复核状态
	};

	struct Observation {
		uint64_t sample{}; // Local IMU time, not receipt time.
		uint32_t epoch{}, generation{}, gyro_device_id{};
		uint8_t source_system{}, source_component{}, flags{};
		float q[4]{}; // Installation-corrected car roll/pitch + aircraft GNSS body heading.
		float velocity[3]{}; // Lever-corrected NED velocity at sample.
		float heading_accuracy{};
		float mapping_budget_us{};
		bool heading_valid{}; // Valid GNSS heading or explicitly authorized native magnetic heading.
		bool native_heading{}; // 仅mode1原生磁航向备用，不能来自外部参考帧。
		bool clipped{}, imu_healthy{};
	};

	struct Limits {
		uint64_t max_age_us{100000}, settle_us{1000000}, verify_us{1000000};
		uint32_t min_samples{20}, filter_budget_us{300};
		float max_rotation_rate{3.f}, max_acceleration{15.f};
		float rotation_slack{0.05f}, velocity_slack{0.25f};
	};


	void configure(bool enabled, bool aircraft_role)
	{
		const bool requested = enabled && aircraft_role;

		if (_armed_once) { return; }

		if (!requested) {
			// Once a state has been injected, disabling the feature is not evidence
			// that the navigation state is healthy. Only a ground estimator restart
			// may clear this latch; construct a new guard at that restart.
			if (_injected) { fail(Reason::Configuration); }
			else { _stage = Stage::Disabled; _reason = Reason::Disabled; clear_window(); }

		} else if (_stage == Stage::Disabled) {
			_stage = Stage::Collecting;
			_reason = Reason::Settling;
			clear_window();
		}
	}

	void set_armed(bool armed)
	{
		if (armed && _stage != Stage::Disabled) {
			_armed_once = true;
			_stage = Stage::Locked;
			_reason = Reason::Armed;
		}
	}

	bool observe(const Observation &obs, uint64_t now)
	{
		if (_stage == Stage::Disabled || _stage == Stage::Failed || _armed_once) { return false; }

		const Reason invalid = validate(obs, now);

		if (invalid != Reason::None) { reject(invalid); return false; }

		if (_have_previous) {
			if (!same_source(obs, _previous)) { reject(Reason::Source); return false; }

			if (obs.sample <= _previous.sample || obs.sample - _previous.sample > _limits.max_age_us) {
				reject(Reason::Time);
				return false;
			}

			const float dt = float(obs.sample - _previous.sample) * 1.e-6f;

			if (angle(obs.q, _previous.q) > _limits.rotation_slack + _limits.max_rotation_rate * dt
			    || distance(obs.velocity, _previous.velocity) > _limits.velocity_slack + _limits.max_acceleration * dt) {
				// Do not update the baseline with a spike. After a rejected startup
				// frame a fresh complete settling window is required.
				reject(Reason::Jump);
				return false;
			}
		}

		_previous = obs;
		_have_previous = true;
		_last_good = obs.sample;

		if (!_window_start) { _window_start = obs.sample; }

		if (_samples < UINT32_MAX) { ++_samples; }

		if (_stage == Stage::Collecting && obs.sample - _window_start >= _limits.settle_us
		    && _samples >= _limits.min_samples) {
			_stage = Stage::Candidate;
			_reason = Reason::AwaitingInjection;
		}

		return true;
	}

	// Final source selection shares the existing settling window; source changes
	// and output jumps cannot inherit a stable raw-reference window.
	void observe_candidate(const Observation &candidate, uint16_t sources)
	{
		if (_injected || _armed_once || (_stage != Stage::Collecting && _stage != Stage::Candidate)) { return; }

		if (_have_candidate) {
			const float dt = candidate.sample > _previous_candidate.sample ?
				float(candidate.sample - _previous_candidate.sample) * 1.e-6f : 0.f;
			if (sources != _candidate_sources) {
				reject(Reason::Settling);
			} else if (dt <= 0.f || dt > float(_limits.max_age_us) * 1.e-6f
				   || angle(candidate.q, _previous_candidate.q) > _limits.rotation_slack + _limits.max_rotation_rate * dt
				   || distance(candidate.velocity, _previous_candidate.velocity) > _limits.velocity_slack + _limits.max_acceleration * dt) {
				reject(Reason::Jump);
			}
		}

		_previous_candidate = candidate;
		_candidate_sources = sources;
		_have_candidate = true;
	}

	// Called AFTER the additional filter has returned, before a navigation write.
	// Slow/faulty filter output must not be used; validated direct observation is
	// permitted instead. This is a latched warning, not a flight-readiness bypass.
	bool choose_direct(bool filter_healthy, uint32_t elapsed_us)
	{
		if (_stage != Stage::Candidate || _armed_once) { return false; }

		if (!filter_healthy || elapsed_us > _limits.filter_budget_us) {
			_direct = true;
			_reason = Reason::FilterUnavailable;
		}

		return _direct;
	}

	// A candidate is not an accepted state reset. The adapter calls this only
	// after the primary navigation EKF has acknowledged the exact delayed sample.
	bool acknowledge_injection(uint64_t sample, uint64_t now)
	{
		if (_stage != Stage::Candidate || _armed_once || !_have_previous
		    || sample != _last_good || !fresh(sample, now)) { return false; }

		_injected = true;
		_injected_sample = sample;
		_stage = Stage::Verifying;
		_reason = Reason::Verification;
		_verify_start = 0;
		_verify_last = sample;
		_verify_samples = 0;
		return true;
	}

	// 注入后由原生EKF接管；普通未收敛只撤销就绪，不能重注入或循环自证。
	bool verify_native(uint64_t sample, bool healthy, bool reset, uint64_t now)
	{
		if (!_injected || _armed_once || _stage == Stage::Failed) { return false; }
		if (!fresh(sample, now) || sample <= _verify_last) { return false; }
		const bool gap = _verify_last && sample - _verify_last > _limits.max_age_us;
		_verify_last = _last_good = sample;
		if (!healthy || reset || gap) {
			_stage = Stage::Verifying; _reason = Reason::Verification;
			_verify_start = 0; _verify_samples = 0;
			return false;
		}
		if (!_verify_start) { _verify_start = sample; }
		if (_verify_samples < UINT32_MAX) { ++_verify_samples; }
		if (sample - _verify_start >= _limits.verify_us && _verify_samples >= _limits.min_samples) {
			_stage = Stage::Ready; _reason = _direct ? Reason::FilterUnavailable : Reason::None;
		}
		return _stage == Stage::Ready;
	}

	void tick(uint64_t now)
	{
		if (_armed_once || _stage == Stage::Disabled || _stage == Stage::Failed) { return; }

		if (_last_good && !fresh(_last_good, now)) {
			if (_injected) {
				_stage = Stage::Verifying; _reason = Reason::Verification;
				_verify_start = 0; _verify_samples = 0;
			} else { reject(Reason::Time); }
		}
	}

	void invalidate(Reason reason)
	{
		if (_stage != Stage::Disabled && _stage != Stage::Failed && !_armed_once) { reject(reason); }
	}

	bool can_inject() const { return _stage == Stage::Candidate && !_armed_once && !_injected; }
	bool ready(uint64_t now) const
	{
		return _stage == Stage::Ready && _verify_last == _last_good && fresh(_last_good, now);
	}
	bool blocks_arming(uint64_t now) const { return _stage != Stage::Disabled && !ready(now); }
	Stage stage() const { return _stage; }
	Reason reason() const { return _reason; }
	bool direct_warning() const { return _direct; }
	bool injected() const { return _injected; }
	uint64_t injected_sample() const { return _injected_sample; }

private:
	bool fresh(uint64_t sample, uint64_t now) const
	{
		return sample && now >= sample && now - sample <= _limits.max_age_us;
	}

	static bool bounded(float value, float limit)
	{
		return std::isfinite(value) && value >= 0.f && value <= limit;
	}

	static float distance(const float a[3], const float b[3])
	{
		float sum = 0.f;

		for (unsigned i = 0; i < 3; ++i) { const float d = a[i] - b[i]; sum += d * d; }

		return std::sqrt(sum);
	}

	static float angle(const float a[4], const float b[4])
	{
		float dot = 0.f, na = 0.f, nb = 0.f;

		for (unsigned i = 0; i < 4; ++i) { dot += a[i] * b[i]; na += a[i] * a[i]; nb += b[i] * b[i]; }

		const float normalized_dot = std::fabs(dot) / std::sqrt(na * nb);
		const float cosine = normalized_dot < 1.f ? normalized_dot : 1.f;
		return 2.f * std::acos(cosine);
	}

	static bool same_source(const Observation &a, const Observation &b)
	{
		return a.epoch == b.epoch && a.generation == b.generation && a.gyro_device_id == b.gyro_device_id
		       && a.source_system == b.source_system && a.source_component == b.source_component;
	}

	Reason validate(const Observation &o, uint64_t now) const
	{
		if (!fresh(o.sample, now) || !bounded(o.mapping_budget_us, 5000.f)) { return Reason::Time; }

		if (!o.source_system || !o.source_component || !o.gyro_device_id) { return Reason::Source; }

		// Car heading is not required: aircraft dual-antenna heading replaces it.
		if ((o.flags & 13u) != 13u) { return Reason::Validity; }

		if (!o.heading_valid || !validHeadingUncertainty(o.heading_accuracy)) { return Reason::Heading; }

		if (o.clipped || !o.imu_healthy) { return Reason::NativeImuHealth; }

		float norm = 0.f;

		for (unsigned i = 0; i < 4; ++i) {
			if (!std::isfinite(o.q[i])) { return Reason::Validity; }

			norm += o.q[i] * o.q[i];
		}

		if (std::fabs(norm - 1.f) > 0.01f) { return Reason::Validity; }

		for (float v : o.velocity) { if (!std::isfinite(v)) { return Reason::Validity; } }

		return Reason::None;
	}

	void clear_window()
	{
		_window_start = 0;
		_samples = 0;
		_have_previous = false;
		_have_candidate = false;
		_last_good = 0;
	}

	void reject(Reason reason)
	{
		if (_injected) { fail(reason); }
		else { _stage = Stage::Collecting; _reason = reason; clear_window(); }
	}

	void fail(Reason reason) { _stage = Stage::Failed; _reason = reason; }

	Limits _limits{};
	Observation _previous{};
	Observation _previous_candidate{};
	uint16_t _candidate_sources{};
	bool _have_candidate{};
	Stage _stage{Stage::Disabled};
	Reason _reason{Reason::Disabled};
	uint64_t _window_start{}, _last_good{}, _injected_sample{}, _verify_start{}, _verify_last{};
	uint32_t _samples{}, _verify_samples{};
	bool _have_previous{}, _injected{}, _direct{}, _armed_once{};
};

} // namespace moving_base

// Selected-estimator ownership.
namespace moving_base
{

// 每个初始化器固定绑定本实例与IMU；绑定身份变化不得继承已注入资格。
// 选择器代次仅用于主实例诊断发布，不改变各实例自己的对准会话。
class AlignmentOwner
{
public:

	enum class Change { Same, Rebind, Rejected };

	Change select(uint8_t instance, uint32_t gyro, uint32_t generation, bool multi, bool injected, bool locked)
	{
		if (_rejected) { return Change::Rejected; }

		if (_bound && _instance == instance && _gyro == gyro && _generation == generation && _multi == multi) {
			return Change::Same;
		}

		if (injected || locked) { _rejected = true; return Change::Rejected; }

		_instance = instance;
		_gyro = gyro;
		_generation = generation;
		_multi = multi;
		_bound = true;
		return Change::Rebind;
	}

	uint8_t instance() const { return _instance; }
	uint32_t gyro() const { return _gyro; }
	uint32_t generation() const { return _generation; }
	bool multi() const { return _multi; }

private:
	uint8_t _instance{255};
	uint32_t _gyro{}, _generation{};
	bool _bound{}, _multi{}, _rejected{};
};
} // namespace moving_base

// Time-matched installation inputs; no platform subscriptions.
namespace moving_base
{

template<typename T, unsigned N>
class AlignmentHistory
{
public:
	void clear() { _next = 0; _count = 0; }

	void push(const T &value)
	{
		if (!value.sample) { return; }

		if (_count && value.sample == at(_count - 1).sample) {
			// Republished samples are not clock rollback. Keep coverage while
			// replacing quality/validity with the latest report for this sample.
			_values[(_next + N - 1) % N] = value;
			return;
		}

		if (_count && value.sample < at(_count - 1).sample) { _count = 0; _next = 0; }

		_values[_next] = value;
		_next = (_next + 1) % N;

		if (_count < N) { ++_count; }
	}

	// Logical ring indices remain sorted; no cursor state can survive a rollback.
	unsigned lower_bound(uint64_t sample) const
	{
		unsigned lo = 0, hi = _count;

		while (lo < hi) {
			const unsigned mid = lo + (hi - lo) / 2;

			if (at(mid).sample < sample) { lo = mid + 1; }
			else { hi = mid; }
		}

		return lo;
	}

	bool bracket(uint64_t sample, uint64_t max_gap, T &a, T &b) const
	{
		const unsigned i = lower_bound(sample);

		if (i == _count) { return false; }

		const T &value = at(i);

		if (value.sample == sample) { a = b = value; return true; }

		if (!i || value.sample - at(i - 1).sample > max_gap) { return false; }

		a = at(i - 1); b = value;
		return true;
	}

	unsigned count() const { return _count; }
	const T &at(unsigned i) const { return _values[(_next + N - _count + i) % N]; }

private:
	T _values[N]{};
	unsigned _next{}, _count{};
};

// 新流程的原因出口；保留43个旧编号供历史日志解析，10个旧细分项不再输出。
inline uint8_t initializationOutputReason(uint8_t code)
{
	using R = AlignmentGuard::Reason;
	switch (static_cast<R>(code)) {
	case R::HeadingAccuracy: case R::HeadingInvalid: return static_cast<uint8_t>(R::HeadingMissing);
	case R::HeadingStale: return static_cast<uint8_t>(R::HeadingTime);
	case R::VerifyTime: case R::VerifyImu: case R::VerifyImuAngle: case R::VerifyImuVelocity:
	case R::VerifyNavigationAngle: case R::VerifyNavigationVelocity: case R::NativeConvergence:
		return static_cast<uint8_t>(R::Verification);
	default: return code;
	}
}

// 选择器代次用于公共诊断防竞态，不用于重置各EKF实例的内部初始化状态。
template<typename Status, typename Selector>
inline bool initializationMatchesPrimary(const Status &status, const Selector &selector)
{
	return status.multi_mode && status.estimator_instance == selector.primary_instance
	       && status.selector_generation == selector.instance_changed_count
	       && status.gyro_device_id && status.gyro_device_id == selector.gyro_device_id;
}

// 初始化原因文本供 Commander 和解锁检查共用；旧原因码 0~17 保持不变。
inline const char *initializationReasonText(uint8_t code)
{
	using R = AlignmentGuard::Reason;
	switch (static_cast<R>(code)) {
	case R::None: return "awaiting readiness";
	case R::Disabled: return "initialization disabled";
	case R::Time: return "reference timing lost";
	case R::Source: return "reference source/epoch changed";
	case R::Validity: return "reference fields invalid";
	case R::Heading: return "aircraft heading invalid";
	case R::NativeImuHealth: return "native IMU health check failed";
	case R::Jump: return "attitude/velocity jump";
	case R::Settling: return "collecting stable samples";
	case R::FilterUnavailable: return "direct fallback; verify pending";
	case R::AwaitingInjection: return "waiting for EKF injection";
	case R::Verification: return "native EKF verification pending";
	case R::Armed: return "session locked after arming";
	case R::Configuration: return "initialization configuration changed";
	case R::ImuData: return "alignment IMU integration data invalid";
	case R::Ground: return "ground condition not met";
	case R::Bias: return "IMU bias invalid";
	case R::PrimaryChanged: return "EKF instance IMU identity changed";
	case R::HeadingMissing: return "native dual-antenna heading not ready";
	case R::HeadingAccuracy: return "GNSS heading accuracy exceeds limit";
	case R::HeadingStale: return "aircraft GNSS heading stale";
	case R::HeadingTime: return "alignment heading time match unavailable";
	case R::HeadingInvalid: return "GNSS heading quality invalid";
	case R::ReferenceStale: return "car reference missing/stale";
	case R::ReferenceInvalid: return "car reference fields invalid";
	case R::ReferenceTime: return "reference time coverage unavailable";
	case R::HeadingRate: return "heading extrapolation rate too high";
	case R::CarTilt: return "car tilt invalid";
	case R::CarHeading: return "car heading invalid";
	case R::NativeConvergence: return "waiting for native EKF convergence";
	case R::PrimaryPending: return "waiting for selected EKF initialization status";
	case R::CarHorizontalVelocity: return "car horizontal velocity invalid";
	case R::CarVerticalVelocity: return "car vertical velocity invalid";
	case R::VerifyTime: return "verification timing invalid";
	case R::VerifyImu: return "independent IMU verification invalid";
	case R::VerifyImuAngle: return "IMU attitude residual exceeds limit";
	case R::VerifyImuVelocity: return "IMU velocity residual exceeds limit";
	case R::VerifyNavigationAngle: return "EKF attitude residual exceeds limit";
	case R::VerifyNavigationVelocity: return "EKF velocity residual exceeds limit";
	case R::SyncUnavailable: return "time synchronization unavailable";
	case R::StaticHeadingWaiting: return "stationary heading window unavailable";
	case R::NativeHeadingInvalid: return "native magnetic heading not ready";
	case R::ImuCoverage: return "alignment IMU history coverage incomplete";
	}

	return "unknown initialization reason";
}

// 等待只是条件尚未满足，不等于传感器损坏；已锁存故障的严重性由调用者优先处理。
inline bool initializationIsWaiting(uint8_t code, bool had_reference)
{
	using R = AlignmentGuard::Reason;
	switch (static_cast<R>(code)) {
	case R::Settling: case R::AwaitingInjection: case R::Verification:
	case R::HeadingMissing: case R::HeadingTime: case R::StaticHeadingWaiting: case R::NativeHeadingInvalid: case R::PrimaryPending:
		return true;
	case R::ReferenceStale: case R::SyncUnavailable:
		return !had_reference;
	default: return false;
	}
}

// 显示按六类归组，具体原因仍保留；正常积累/等待不归为故障。
inline const char *initializationCategoryText(uint8_t code)
{
	using R = AlignmentGuard::Reason;
	switch (static_cast<R>(code)) {
	case R::Time: case R::ReferenceTime: case R::HeadingTime: case R::SyncUnavailable:
		return "TIME";
	case R::Source: case R::Validity: case R::ReferenceInvalid: case R::ReferenceStale:
	case R::CarTilt: case R::CarHeading: case R::CarHorizontalVelocity: case R::CarVerticalVelocity:
		return "CAR REF";
	case R::Heading: case R::HeadingMissing: case R::HeadingAccuracy: case R::HeadingStale:
	case R::HeadingInvalid: case R::HeadingRate: case R::NativeHeadingInvalid:
		return "AIR HDG";
	case R::NativeImuHealth: case R::Jump: case R::ImuData: case R::Bias: case R::ImuCoverage:
		return "IMU/MOTION";
	case R::FilterUnavailable: case R::Verification: case R::VerifyTime: case R::VerifyImu:
	case R::VerifyImuAngle: case R::VerifyImuVelocity: case R::VerifyNavigationAngle: case R::VerifyNavigationVelocity:
		return "INIT/VERIFY";
	case R::Disabled: case R::Armed: case R::Configuration: case R::Ground: case R::PrimaryChanged: case R::StaticHeadingWaiting:
		return "CONFIG/STATE";
	case R::None: case R::Settling: case R::AwaitingInjection: case R::NativeConvergence: case R::PrimaryPending:
		return "PROGRESS";
	}

	return "CONFIG/STATE";
}

// 用真实IMU积分区间检查连续覆盖，不假定传感器固定为250Hz。
struct ImuQuality { uint64_t sample{}, begin{}; bool clipped{}, healthy{}, data_valid{true}; };

inline AlignmentGuard::Reason qualityCoverage(const AlignmentHistory<ImuQuality, 256> &history,
		uint64_t sample, float angle_dt, float velocity_dt, bool &clipped)
{
	using R = AlignmentGuard::Reason;
	const float dt = angle_dt > velocity_dt ? angle_dt : velocity_dt;

	if (!std::isfinite(angle_dt) || !std::isfinite(velocity_dt) || angle_dt <= 0.f || velocity_dt <= 0.f
	    || dt > .1f) { return R::ImuCoverage; }

	const uint64_t span = uint64_t(dt * 1.e6f + .5f);
	if (!span || sample < span) { return R::ImuCoverage; }

	const uint64_t begin = sample - span;
	uint64_t covered = begin, missing = 0;
	bool healthy = true, found = false;

	for (unsigned i = history.lower_bound(begin); i < history.count(); ++i) {
		const auto &q = history.at(i);
		if (q.sample <= begin) { continue; }
		if (q.begin >= sample) { break; }
		if (!q.data_valid) { return R::ImuData; }
		if (!q.begin || q.begin >= q.sample) { return R::ImuCoverage; }

		if (q.begin > covered) { missing += q.begin - covered; }
		// 整个目标窗口仅容许合计100us的时间量化/积分长度舍入差；整帧缺样仍拒绝。
		if (missing > 100) { return R::ImuCoverage; }

		found = true;
		healthy &= q.healthy;
		clipped |= q.clipped;
		if (q.sample > covered) { covered = q.sample < sample ? q.sample : sample; }
		if (covered >= sample) { break; }
	}

	if (!found || missing + sample - covered > 100) { return R::ImuCoverage; }
	return healthy && !clipped ? R::None : R::NativeImuHealth;
}

// 双天线航向按采样时刻匹配；仅覆盖接收周期末端的小空档，不延迟整个 EKF。
struct HeadingSample { uint64_t sample{}; float yaw{}, accuracy{}; bool valid{}; };

inline bool matchHeading(const AlignmentHistory<HeadingSample, 16> &history, uint64_t sample,
			 float &yaw, float &accuracy, AlignmentGuard::Reason *reason = nullptr)
{
	if (reason) { *reason = AlignmentGuard::Reason::HeadingTime; }
	HeadingSample a{}, b{};
	const bool bracketed = history.bracket(sample, 250000, a, b);

	if (!bracketed) {
		if (history.count() < 2) { return false; }

		a = history.at(history.count() - 2);
		b = history.at(history.count() - 1);

		// 最多外推 50ms；断流、回退或缺少两帧时仍拒绝。
		if (sample <= b.sample || sample - b.sample > 50000 || b.sample <= a.sample
		    || b.sample - a.sample > 250000) { return false; }
	}

	if (!a.valid || !b.valid || !std::isfinite(a.yaw) || !std::isfinite(b.yaw)
	    || !std::isfinite(a.accuracy) || !std::isfinite(b.accuracy)
	    || a.accuracy <= 0.f || b.accuracy <= 0.f) {
		if (reason) { *reason = AlignmentGuard::Reason::HeadingMissing; }
		return false;
	}

	const float delta = matrix::wrap_pi(b.yaw - a.yaw);
	const float dt = float(b.sample - a.sample) * 1.e-6f;
	const float f = dt > 0.f ? float(sample - a.sample) * 1.e-6f / dt : 0.f;
	yaw = matrix::wrap_pi(a.yaw + f * delta);
	accuracy = a.accuracy > b.accuracy ? a.accuracy : b.accuracy;

	if (!bracketed) {
		if (dt < .02f) { return false; }

		if (fabsf(delta / dt) > 3.f) {
			if (reason) { *reason = AlignmentGuard::Reason::HeadingRate; }
			return false;
		}

		const float ahead = float(sample - b.sample) * 1.e-6f;
		// 保守放大两帧测量误差，并计入 15rad/s² 的未建模角加速度预算。
		accuracy = (f - 1.f) * a.accuracy + f * b.accuracy + .5f * 15.f * ahead * ahead;
	}

	const bool valid = std::isfinite(yaw) && validHeadingUncertainty(accuracy);
	if (reason) { *reason = valid ? AlignmentGuard::Reason::None : AlignmentGuard::Reason::HeadingMissing; }
	return valid;
}

inline bool interpolateObservation(const AlignmentGuard::Observation &a, const AlignmentGuard::Observation &b,
				   uint64_t sample, AlignmentGuard::Observation &out)
{
	if (!a.sample || b.sample < a.sample || b.sample - a.sample > 100000 || sample < a.sample || sample > b.sample
	    || a.epoch != b.epoch || a.generation != b.generation || a.gyro_device_id != b.gyro_device_id
	    || a.source_system != b.source_system || a.source_component != b.source_component) { return false; }

	matrix::Quatf qa(a.q), qb(b.q);

	if (!qa.isAllFinite() || !qb.isAllFinite() || fabsf(qa.norm_squared() - 1.f) > .01f
	    || fabsf(qb.norm_squared() - 1.f) > .01f) { return false; }

	qa.normalize(); qb.normalize();
	matrix::Quatf delta = qa.inversed() * qb;

	if (delta(0) < 0.f) { delta = -delta; }

	const float f = b.sample > a.sample ? float(sample - a.sample) / float(b.sample - a.sample) : 0.f;
	const matrix::Quatf q = qa * matrix::Quatf(matrix::AxisAnglef(matrix::AxisAnglef(delta) * f));
	out = a;
	out.sample = sample;
	q.copyTo(out.q);
	out.flags = a.flags & b.flags;
	out.mapping_budget_us = a.mapping_budget_us > b.mapping_budget_us ? a.mapping_budget_us : b.mapping_budget_us;

	for (unsigned i = 0; i < 3; ++i) { out.velocity[i] = a.velocity[i] + f * (b.velocity[i] - a.velocity[i]); }

	return true;
}

// The two body Z axes must be parallel (installation plane constraint).
// The car's absolute attitude determines the plate normal in NED; aircraft
// GNSS provides body yaw. This also handles different in-plane installations.
inline bool composePlateAttitude(const float car_q[4], float aircraft_heading, float out[4])
{
	const matrix::Quatf car(car_q);

	if (!car.isAllFinite() || fabsf(car.norm_squared() - 1.f) > .01f || !std::isfinite(aircraft_heading)) { return false; }

	const matrix::Vector3f normal = matrix::Dcmf(car).col(2);
	const float c = cosf(aircraft_heading), s = sinf(aircraft_heading);
	const float x = c * normal(0) + s * normal(1);
	const float y = -s * normal(0) + c * normal(1);

	// Near-vertical installation is outside this platform's operating envelope.
	if (normal(2) < .5f || fabsf(y) >= 1.f) { return false; }

	matrix::Quatf(matrix::Eulerf(-asinf(y), atan2f(x, normal(2)), aircraft_heading)).copyTo(out);
	return true;
}

// mode2：操作者确认两板前向同向、安装平面平行。仅复制车载倾角，绝不使用车载航向。
inline bool composeParallelAttitude(const float car_q[4], float aircraft_heading, float out[4])
{
	const matrix::Quatf car(car_q);

	if (!car.isAllFinite() || fabsf(car.norm_squared() - 1.f) > .01f || !std::isfinite(aircraft_heading)) { return false; }

	const matrix::Eulerf tilt(car);
	const matrix::Quatf aircraft(matrix::Eulerf(tilt.phi(), tilt.theta(), aircraft_heading));

	const matrix::Vector3f normal = matrix::Dcmf(aircraft).col(2);

	if (!aircraft.isAllFinite() || normal(2) < .5f) { return false; }

	aircraft.copyTo(out);
	return true;
}

} // namespace moving_base

// Ground-to-flight notification policy, without control commands.
// Notifications only: never arms, selects a mode or changes a health check.
class MovingBaseTakeoffReminder
{
public:

	enum class State : uint8_t { Waiting, AlignedBlocked, ManualReady, TakeoffReady, Armed, Flying, Realign };

	bool arming_transition(bool armed)
	{
		const bool rising = armed && !_was_armed;
		_was_armed = armed;
		return rising;
	}

	bool update(uint64_t now, State state)
	{
		if (state != _candidate) { _candidate = state; _since = now; }

		if (state == _shown) { return false; }

		// Positive readiness must persist; revocations and flight transitions
		// are immediate. A fluctuating native check must not flood the operator.
		const bool was_ready = _shown == State::ManualReady || _shown == State::TakeoffReady;
		const bool downgrade = was_ready && (state == State::AlignedBlocked
						     || (_shown == State::TakeoffReady && state == State::ManualReady));

		if (!downgrade && (state == State::ManualReady || state == State::TakeoffReady || state == State::AlignedBlocked)
		    && (now < _since || now - _since < 1000000)) { return false; }

		const bool notify = state != State::Waiting || _shown == State::ManualReady || _shown == State::TakeoffReady
				    || _shown == State::AlignedBlocked;
		_shown = state;
		return notify;
	}

private:
	State _candidate{State::Waiting}, _shown{State::Waiting};
	uint64_t _since{};
	bool _was_armed{false};
};
