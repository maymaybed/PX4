/****************************************************************************
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 ****************************************************************************/
#pragma once
#include <cmath>
#include <cstdint>

namespace moving_base
{
// 从车载参考速度点指向机载IMU，表达在车载FRD坐标系；零杆臂严格保留原结果。
class LeverArm
{
public:
	void set(const float l[3])
	{
		_zero = true; _valid = true;
		for (unsigned i = 0; i < 3; ++i) {
			_l[i] = l[i];
			_valid = _valid && std::isfinite(l[i]) && std::fabs(l[i]) <= 20.f;
			_zero = _zero && std::fabs(l[i]) <= 0.f;
		}
	}
	bool apply(const float q[4], const float w[3], float v[3], uint8_t &flags) const
	{
		if (_zero || !(flags & 12)) { return false; }
		// 转到NED需要完整姿态和角速度；缺失时仅撤销速度有效位，不伪造观测。
		if (!_valid || (flags & 19) != 19) { flags &= ~12; return false; }
		float norm = 0.f;
		for (unsigned i = 0; i < 4; ++i) { norm += q[i] * q[i]; }
		if (!std::isfinite(norm) || std::fabs(norm - 1.f) > .01f) { flags &= ~12; return false; }
		for (unsigned i = 0; i < 3; ++i) {
			if (!std::isfinite(w[i])) { flags &= ~12; return false; }
		}
		const float u[3] = {w[1] * _l[2] - w[2] * _l[1], w[2] * _l[0] - w[0] * _l[2], w[0] * _l[1] - w[1] * _l[0]};
		// 单位四元数主动旋转：u + 2*q0*(qv×u) + 2*qv×(qv×u)。
		const float t[3] = {2.f * (q[2] * u[2] - q[3] * u[1]), 2.f * (q[3] * u[0] - q[1] * u[2]), 2.f * (q[1] * u[1] - q[2] * u[0])};
		const float dv[3] = {u[0] + q[0] * t[0] + q[2] * t[2] - q[3] * t[1], u[1] + q[0] * t[1] + q[3] * t[0] - q[1] * t[2], u[2] + q[0] * t[2] + q[1] * t[1] - q[2] * t[0]};
		float corrected[3]{};
		for (unsigned i = 0; i < 3; ++i) {
			if (flags & (i < 2 ? 4 : 8)) {
				corrected[i] = v[i] + dv[i];
				if (!std::isfinite(corrected[i])) { flags &= ~12; return false; }
			}
		}
		for (unsigned i = 0; i < 3; ++i) { if (flags & (i < 2 ? 4 : 8)) { v[i] = corrected[i]; } }
		return (flags & 12) != 0;
	}
private:
	float _l[3]{};
	bool _zero{true}, _valid{true};
};
}
