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

// Initialization policy only. No parameter access, allocation, sensor publication,
// navigation-state writes or flight-mode actions. An adapter must provide time-
// matched observations and independent IMU verification before using this policy.
class AlignmentGuard
{
public:

	enum class Stage : uint8_t { Disabled, Collecting, Candidate, Verifying, Ready, Failed, Locked };
	enum class Reason : uint8_t {
		None, Disabled, Time, Source, Validity, Heading, Vibration, Jump,
		Settling, FilterUnavailable, AwaitingInjection, Verification, Armed, Configuration,
		ImuData, Ground, Bias, PrimaryChanged
	};

	struct Observation {
		uint64_t sample{}; // Local IMU time, not receipt time.
		uint32_t epoch{}, generation{}, gyro_device_id{};
		uint8_t source_system{}, source_component{}, flags{};
		float q[4]{}; // Installation-corrected car roll/pitch + aircraft GNSS body heading.
		float velocity[3]{}; // Lever-corrected NED velocity at sample.
		float heading_accuracy{};
		float mapping_budget_us{};
		bool heading_valid{}; // Real dual-antenna solution, never course over ground.
		bool clipped{}, vibration_ok{};
	};

	struct Limits {
		uint64_t max_age_us{100000}, settle_us{1000000}, verify_us{1000000};
		uint32_t min_samples{20}, filter_budget_us{300};
		float max_heading_accuracy{0.08726646f}; // 5 degrees, prototype limit.
		float max_rotation_rate{3.f}, max_acceleration{15.f};
		float rotation_slack{0.05f}, velocity_slack{0.25f};
		float verification_angle{0.08726646f}, verification_velocity{0.3f};
	};

	struct Verification {
		uint64_t sample{};
		// The adapter must integrate genuine aircraft IMU from the injection
		// timestamp. Re-seeding from each reference would hide a constant tilt error.
		float imu_angle_error{}, imu_velocity_error{};
		float navigation_angle_error{}, navigation_velocity_error{};
		bool independent{}, healthy{};
	};

	AlignmentGuard() = default;
	explicit AlignmentGuard(const Limits &limits) : _limits(limits) {}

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

	bool verify(const Verification &v, uint64_t now)
	{
		if (_stage != Stage::Verifying && _stage != Stage::Ready) { return false; }

		if (!fresh(_last_good, now) || !fresh(v.sample, now) || v.sample <= _verify_last
		    || v.sample - _verify_last > _limits.max_age_us || v.sample != _last_good
		    || !v.independent || !v.healthy || !bounded(v.imu_angle_error, _limits.verification_angle)
		    || !bounded(v.imu_velocity_error, _limits.verification_velocity)
		    || !bounded(v.navigation_angle_error, _limits.verification_angle)
		    || !bounded(v.navigation_velocity_error, _limits.verification_velocity)) {
			fail(Reason::Verification);
			return false;
		}

		_verify_last = v.sample;

		if (!_verify_start) { _verify_start = v.sample; }

		if (_verify_samples < UINT32_MAX) { ++_verify_samples; }

		if (v.sample - _verify_start >= _limits.verify_us && _verify_samples >= _limits.min_samples) {
			_stage = Stage::Ready;
			_reason = _direct ? Reason::FilterUnavailable : Reason::None;
		}

		return _stage == Stage::Ready;
	}

	void tick(uint64_t now)
	{
		if (_armed_once || _stage == Stage::Disabled || _stage == Stage::Failed) { return; }

		if (_last_good && !fresh(_last_good, now)) { reject(Reason::Time); }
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

		if (!o.heading_valid || !bounded(o.heading_accuracy, _limits.max_heading_accuracy)
		    || o.heading_accuracy <= 0.f) { return Reason::Heading; }

		if (o.clipped || !o.vibration_ok) { return Reason::Vibration; }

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

// A selection generation prevents A -> B -> A from resurrecting A's old Ready.
// The shared initializer serializes access; this policy needs no synchronization.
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
