/****************************************************************************
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 ****************************************************************************/
#pragma once

#include <matrix/matrix/math.hpp>
#include <cmath>
#include <cstdint>

namespace moving_base
{

// Additional initialization filter, not the navigation EKF. Error state is
// [earth-frame attitude error, NED velocity error]. No position/bias states.
// Input observations must already pass the shared AlignmentGuard checks.
// IMU increments must be calibrated, bias-corrected aircraft measurements.
class AlignmentFilter
{
public:

	struct State {
		uint64_t sample{};
		matrix::Quatf q{};
		matrix::Vector3f velocity{};
	};

	struct Imu {
		uint64_t sample{};
		float angle_dt{}, velocity_dt{};
		matrix::Vector3f delta_angle{}, delta_velocity{};
	};

	bool reset(const State &observation, float heading_accuracy)
	{
		_healthy = false;

		if (!valid(observation) || !std::isfinite(heading_accuracy)
		    || heading_accuracy <= 0.f || heading_accuracy > .08726646f) { return false; }

		_state = observation;
		_state.q.normalize();
		_P.setZero();
		_P(0, 0) = _P(1, 1) = .03f * .03f;
		_P(2, 2) = heading_accuracy * heading_accuracy;

		for (unsigned i = 3; i < 6; ++i) { _P(i, i) = .2f * .2f; }

		_healthy = true;
		return true;
	}

	bool predict(const Imu &imu)
	{
		if (!_healthy) { return false; }

		matrix::Vector3f earth_delta_velocity;

		if (!propagate_impl(_state, imu, &earth_delta_velocity)) { _healthy = false; return false; }

		// Left multiplicative attitude error is expressed in NED. For a small
		// angle error, delta(R*a) = -skew(R*a)*delta_angle.
		matrix::SquareMatrix<float, 6> transition;
		transition.setIdentity();
		const auto coupling = -earth_delta_velocity.hat();

		for (unsigned i = 0; i < 3; ++i) {
			for (unsigned j = 0; j < 3; ++j) { transition(i + 3, j) = coupling(i, j); }
		}

		_P = transition * _P * transition.transpose();

		for (unsigned i = 0; i < 3; ++i) {
			_P(i, i) += .02f * .02f * imu.angle_dt;
			_P(i + 3, i + 3) += .5f * .5f * imu.velocity_dt;
		}

		return check_covariance();
	}

	bool correct(const State &observation, float heading_accuracy)
	{
		if (!_healthy || !valid(observation) || observation.sample != _state.sample
		    || !std::isfinite(heading_accuracy) || heading_accuracy <= 0.f || heading_accuracy > .08726646f) {
			_healthy = false;
			return false;
		}

		matrix::Quatf error = matrix::Quatf(observation.q.normalized()) * _state.q.inversed();

		if (error(0) < 0.f) { error = -error; }

		const matrix::AxisAnglef attitude_error(error);
		matrix::Vector<float, 6> innovation;

		for (unsigned i = 0; i < 3; ++i) {
			innovation(i) = attitude_error(i);
			innovation(i + 3) = observation.velocity(i) - _state.velocity(i);
		}

		// The upstream temporal jump gate is still mandatory. This extra limit
		// detects a diverging filter and selects the protected direct path.
		if (attitude_error.norm() > .35f || (observation.velocity - _state.velocity).norm() > 3.f) {
			_healthy = false;
			return false;
		}

		matrix::Vector<float, 6> correction;

		for (unsigned axis = 0; axis < 6; ++axis) {
			const float variance = axis < 2 ? .03f * .03f : (axis == 2 ? heading_accuracy * heading_accuracy : .04f);
			const float s = _P(axis, axis) + variance;

			if (!std::isfinite(s) || s <= 0.f) { _healthy = false; return false; }

			matrix::Vector<float, 6> gain;

			for (unsigned i = 0; i < 6; ++i) { gain(i) = _P(i, axis) / s; }

			const float residual = innovation(axis) - correction(axis);
			correction += gain * residual;
			// Joseph form retains symmetry/positive variance in single precision.
			// Expand the scalar-observation form, avoiding six dense matrix
			// products per correction. Cache the original column before writing.
			matrix::Vector<float, 6> column;

			for (unsigned i = 0; i < 6; ++i) { column(i) = _P(i, axis); }

			for (unsigned i = 0; i < 6; ++i) {
				for (unsigned j = 0; j < 6; ++j) {
					_P(i, j) += -gain(i) * column(j) - column(i) * gain(j) + gain(i) * gain(j) * s;
				}
			}
		}

		const matrix::Vector3f dtheta(correction(0), correction(1), correction(2));
		_state.q = (matrix::Quatf(matrix::AxisAnglef(dtheta)) * _state.q).normalized();
		matrix::SquareMatrix<float, 6> reset_jacobian;
		reset_jacobian.setIdentity();
		// Left error: Log(Exp(delta) * Exp(-correction)).
		const auto attitude_jacobian = matrix::eye<float, 3>() + .5f * dtheta.hat();

		for (unsigned i = 0; i < 3; ++i) {
			for (unsigned j = 0; j < 3; ++j) { reset_jacobian(i, j) = attitude_jacobian(i, j); }
		}

		_P = reset_jacobian * _P * reset_jacobian.transpose();

		for (unsigned i = 0; i < 3; ++i) { _state.velocity(i) += correction(i + 3); }

		if (!valid(_state)) { _healthy = false; return false; }

		return check_covariance();
	}

	// Also used by the independent verifier, starting ONCE at the acknowledged
	// injection sample. Do not reset that verifier on each reference update.
	static bool propagate(State &state, const Imu &imu)
	{
		return propagate_impl(state, imu, nullptr);
	}

	const State &state() const { return _state; }
	const matrix::SquareMatrix<float, 6> &covariance() const { return _P; }
	bool healthy() const { return _healthy; }

private:
	static bool propagate_impl(State &state, const Imu &imu, matrix::Vector3f *earth_delta_velocity)
	{
		if (!valid(state) || imu.sample <= state.sample || imu.sample - state.sample > 30000
		    || !std::isfinite(imu.angle_dt) || !std::isfinite(imu.velocity_dt)
		    || imu.angle_dt < .0001f || imu.angle_dt > .03f
		    || imu.velocity_dt < .0001f || imu.velocity_dt > .03f
		    || !imu.delta_angle.isAllFinite() || !imu.delta_velocity.isAllFinite()) { return false; }

		// Reject missing intervals; the increments may not span a different time
		// than the timestamps. Small rounding/downsampling differences are allowed.
		const float elapsed = float(imu.sample - state.sample) * 1.e-6f;

		if (std::fabs(elapsed - imu.angle_dt) > .0005f || std::fabs(elapsed - imu.velocity_dt) > .0005f) { return false; }

		const matrix::Dcmf midpoint(state.q * matrix::Quatf(matrix::AxisAnglef(imu.delta_angle * .5f)));
		const matrix::Vector3f delta_velocity = midpoint * imu.delta_velocity;

		if (earth_delta_velocity) { *earth_delta_velocity = delta_velocity; }

		state.velocity += delta_velocity;
		state.velocity(2) += 9.80665f * imu.velocity_dt;
		state.q = (state.q * matrix::Quatf(matrix::AxisAnglef(imu.delta_angle))).normalized();
		state.sample = imu.sample;
		return valid(state);
	}

	static bool valid(const State &s)
	{
		return s.sample && s.q.isAllFinite() && s.velocity.isAllFinite()
		       && std::fabs(s.q.norm_squared() - 1.f) < .01f;
	}

	bool check_covariance()
	{
		if (!_P.isAllFinite()) { _healthy = false; return false; }

		for (unsigned i = 0; i < 6; ++i) {
			if (_P(i, i) <= 0.f || _P(i, i) > 100.f) { _healthy = false; return false; }

			for (unsigned j = 0; j < i; ++j) {
				const float average = .5f * (_P(i, j) + _P(j, i));
				_P(i, j) = _P(j, i) = average;
			}
		}

		return true;
	}

	State _state{};
	matrix::SquareMatrix<float, 6> _P{};
	bool _healthy{};
};

} // namespace moving_base
