/****************************************************************************
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 ****************************************************************************/
#pragma once
#include <cmath>
#include <cstdint>
#include <cstring>

namespace moving_base
{
// 纯算法层：不依赖线程、参数、MAVLink或uORB。固定容量，接收路径无动态分配。
class Clock
{
public:
	uint32_t generation{1};
	void reset() { _count = 0; _next = 0; _last = 0; _ready = false; _estimated = false; ++generation; }
	bool update(uint64_t sent, int64_t remote, uint64_t now)
	{
		if (remote <= 0 || sent > now || (_last && now <= _last) || now - sent >= 10000) { return false; }
		const double observed = double(sent) * .5 + double(now) * .5 - double(remote) / 1000.;
		if (_last && (now - _last > 1000000 || (_estimated && std::fabs(observed - offset(now)) > 100000))) { reset(); }
		// 保留至少2秒的拟合窗口。高频应答仍算合格，但不重复挤入相邻样本，
		// 避免20Hz时30槽只覆盖1.45秒、永远无法就绪，也减少重复拟合。
		if (_last && now - _last < MIN_SAMPLE_INTERVAL_US) { return true; }
		_samples[_next] = {double(now), observed, double(now - sent)};
		_next = (_next + 1) % N;
		if (_count < N) { ++_count; }
		_last = now; _ready = false;
		if (_count < MIN_SAMPLES) { return true; }
		const double oldest = _samples[(_next + N - _count) % N].time;
		if (double(now) - oldest < 2000000) { return true; }
		_anchor = double(now);
		double mean_t = 0, mean_o = 0;
		for (unsigned i = 0; i < _count; ++i) { mean_t += _samples[i].time - _anchor; mean_o += _samples[i].observed; }
		mean_t /= _count; mean_o /= _count;
		double xx = 0, xy = 0;
		double lower = -1.e30, upper = 1.e30;
		for (unsigned i = 0; i < _count; ++i) {
			const auto &s = _samples[i];
			const double t = s.time - _anchor - mean_t;
			xx += t * t; xy += t * (s.observed - mean_o);
			// 500ppm相对漂移假设，包含远端采样在往返区间内的位置不确定性。
			const double margin = .0005 * (_anchor - s.time + s.rtt);
			const double lo = s.observed - s.rtt * .5 - margin;
			const double hi = s.observed + s.rtt * .5 + margin;
			if (lo > lower) { lower = lo; }
			if (hi < upper) { upper = hi; }
		}
		_slope = xx > 0 ? xy / xx : 0;
		if (_slope > .0005) { _slope = .0005; }
		if (_slope < -.0005) { _slope = -.0005; }
		_offset = (lower + upper) * .5;
		_budget = lower <= upper ? (upper - lower) * .5 : 0;
		_estimated = true;
		_ready = lower <= upper && _budget <= 5000;
		return true;
	}
	bool ready(uint64_t now) const
	{
		return _ready && now >= _last && now - _last <= 1000000
		       && _budget + double(now - _last) * (.0005 + std::fabs(_slope)) <= 5000;
	}
	double offset(uint64_t local) const { return _offset + _slope * (double(local) - _anchor); }
	double budget() const { return _estimated ? _budget : 0; }
	uint64_t last() const { return _last; }
	bool to_local(uint64_t remote, uint64_t now, uint64_t &local) const
	{
		if (!remote || !ready(now)) { return false; }
		const double mapped = _anchor + (double(remote) - (_anchor - _offset)) / (1 - _slope);
		if (!std::isfinite(mapped) || mapped < 1 || mapped > double(UINT64_MAX) / 2
		    || _budget + std::fabs(mapped - _anchor) * (.0005 + std::fabs(_slope)) > 5000) { return false; }
		local = uint64_t(mapped); return true;
	}
	bool to_remote(uint64_t local, uint64_t now, double &remote) const
	{
		if (!local || !ready(now) || _budget + std::fabs(double(local) - _anchor) * (.0005 + std::fabs(_slope)) > 5000) { return false; }
		remote = double(local) - offset(local); return remote > 0 && std::isfinite(remote);
	}
private:
	static constexpr unsigned N = 30, MIN_SAMPLES = 20;
	static constexpr uint64_t MIN_SAMPLE_INTERVAL_US = (2000000 + N - 2) / (N - 1);
	struct Sample { double time{}, observed{}, rtt{}; };
	Sample _samples[N]{};
	unsigned _count{}, _next{};
	uint64_t _last{};
	double _anchor{}, _offset{}, _slope{}, _budget{};
	bool _ready{}, _estimated{};
};

struct Reference {
	uint64_t publication{}, attitude{}, velocity{}, angular{};
	float q[4]{}, v[3]{}, w[3]{};
	uint8_t version{}, flags{}, quat_reset{}, vxy_reset{}, vz_reset{}, estimator{};
};
struct Aligned {
	uint64_t target{};
	float q[4]{}, v[3]{}, w[3]{};
	uint8_t flags{};
};
class Receiver
{
public:
	enum Reason : uint8_t {
		NONE, // 0 当前正常，不代表全部导航量齐全
		SOURCE, VERSION, INVALID, ORDER, // 1～4 常用报文拒绝详情，保留在last_reject_reason；3也可表示对齐目标无效
		WAIT_REFERENCE, WAIT_SYNC, NO_BRACKET, // 5～7 等待可用参考、同步或新鲜对齐/时间覆盖
		TIMEOUT, // 8 已有参考接收超时，属于异常
		DISABLED, // 9 功能关闭，不是故障
		LEVER_UNAVAILABLE // 10 杆臂补偿输入条件未满足，不表示硬件损坏
	};
	Receiver(uint8_t sys, uint8_t comp, uint64_t timeout) : _sys(sys), _comp(comp), _timeout(timeout) {}
	Clock clock;
	uint32_t accepted{}, rejected{}, sync_accepted{}, sync_rejected{}, epoch{1};
	Reason reason{WAIT_REFERENCE};
	Reason last_reject_reason{NONE};
	uint64_t last_reject{};
	void reject_sync(uint64_t now, Reason why = INVALID)
	{
		++sync_rejected;
		last_reject_reason = why; last_reject = now;
	}
	uint64_t last_reference() const { return _last_good; }
	uint8_t source_system() const { return _sys; }
	uint8_t source_component() const { return _comp; }
	void clear()
	{
		clock.reset(); _size = 0; _next = 0; _last_pub = 0; _last_good = 0;
		std::memset(_pending, 0, sizeof(_pending)); ++epoch; reason = DISABLED;
	}
	void request(uint64_t token) { _pending[_pending_next] = token; _pending_next = (_pending_next + 1) % 16; }
	bool source(uint8_t sys, uint8_t comp) const { return sys == _sys && comp == _comp; }
	bool sync(uint8_t sys, uint8_t comp, int64_t remote, int64_t token, uint64_t now)
	{
		if (!source(sys, comp)) { reject_sync(now, SOURCE); return false; }
		if (remote <= 0 || token <= 0) { reject_sync(now); return false; }
		bool found = false;
		for (auto &p : _pending) { if (p == uint64_t(token)) { p = 0; found = true; break; } }
		if (!found) { reject_sync(now); return false; }
		const auto gen = clock.generation;
		const bool was_ready = clock.ready(now);
		const bool ok = clock.update(uint64_t(token) / 1000, remote, now);
		if (clock.generation != gen || (!was_ready && clock.ready(now))) { _size = 0; _next = 0; _last_pub = 0; _last_good = 0; ++epoch; }
		if (ok) { ++sync_accepted; } else { reject_sync(now); }
		return ok;
	}
	bool receive(uint8_t sys, uint8_t comp, const Reference &r, uint64_t now)
	{
		if (!source(sys, comp)) { return reject(SOURCE, now); }
		if (r.version != 1) { return reject(VERSION, now); }
		if (!r.publication || (r.flags & ~31) || (r.flags && r.estimator == 255)) { return reject(INVALID, now); }
		if (r.publication <= _last_pub) { return reject(ORDER, now); }
		if ((r.flags & 3) && (!stamp(r.attitude, r.publication) || !quaternion(r.q))) { return reject(INVALID, now); }
		if ((r.flags & 12) && !stamp(r.velocity, r.publication)) { return reject(INVALID, now); }
		for (unsigned i = 0; i < 3; ++i) {
			if (((r.flags & 4) && i < 2 && !std::isfinite(r.v[i])) || ((r.flags & 8) && i == 2 && !std::isfinite(r.v[i]))) { return reject(INVALID, now); }
			if ((r.flags & 16) && !std::isfinite(r.w[i])) { return reject(INVALID, now); }
		}
		if ((r.flags & 16) && !stamp(r.angular, r.publication)) { return reject(INVALID, now); }
		uint64_t mapped = 0;
		if (clock.to_local(r.publication, now, mapped)
		    && ((mapped > now && mapped - now > 5000) || (now > mapped && now - mapped > _timeout))) { return reject(INVALID, now); }
		if (_size) {
			const auto &last = at(_size - 1);
			// The first recovered packet may arrive before the next timeout poll.
			if (expired(now) || last.estimator != r.estimator || last.quat_reset != r.quat_reset || last.vxy_reset != r.vxy_reset || last.vz_reset != r.vz_reset) {
				_size = 0; _next = 0; ++epoch;
			}
		}
		_buffer[_next] = r; _next = (_next + 1) % CAPACITY;
		if (_size < CAPACITY) { ++_size; }
		_last_pub = r.publication;
		if (r.flags) { _last_good = now; }
		++accepted; reason = clock.ready(now) ? NONE : WAIT_SYNC; return true;
	}
	uint64_t latest_target(uint64_t now) const
	{
		if (!_size || !_last_good || expired(now)) { return 0; }
		const auto &r = at(_size - 1);
		uint64_t remote = UINT64_MAX;
		if (r.flags & 3) { remote = r.attitude; }
		if ((r.flags & 12) && r.velocity < remote) { remote = r.velocity; }
		if ((r.flags & 16) && r.angular < remote) { remote = r.angular; }
		uint64_t local = 0;
		return remote != UINT64_MAX && clock.to_local(remote, now, local) ? local : 0;
	}
	bool align(uint64_t target, uint64_t now, Aligned &out)
	{
		out = {}; out.target = target;
		if (!_last_good) { reason = WAIT_REFERENCE; return false; }
		if (expired(now)) { if (_size) { _size = 0; _next = 0; ++epoch; } reason = TIMEOUT; return false; }
		double remote = 0;
		if (!clock.to_remote(target, now, remote)) { reason = WAIT_SYNC; return false; }
		if (!target || target > now || now - target > 100000) { reason = INVALID; return false; }
		for (unsigned i = 1; i < _size; ++i) {
			const auto &a = at(i - 1); const auto &b = at(i);
			float f = 0;
			if (bracket(remote, a.attitude, b.attitude, f)) {
				const uint8_t flags = a.flags & b.flags & 3;
				if (flags) { slerp(a.q, b.q, f, out.q); out.flags |= flags; }
			}
			if (bracket(remote, a.velocity, b.velocity, f)) {
				const uint8_t flags = a.flags & b.flags & 12;
				for (unsigned j = 0; j < 3; ++j) {
					if ((j < 2 && (flags & 4)) || (j == 2 && (flags & 8))) { out.v[j] = a.v[j] + f * (b.v[j] - a.v[j]); }
				}
				out.flags |= flags;
			}
			if ((a.flags & b.flags & 16) && bracket(remote, a.angular, b.angular, f)) {
				for (unsigned j = 0; j < 3; ++j) { out.w[j] = a.w[j] + f * (b.w[j] - a.w[j]); }
				out.flags |= 16;
			}
			if (out.flags == 31) { break; }
		}
		reason = out.flags ? NONE : NO_BRACKET; return out.flags != 0;
	}
private:
	static constexpr unsigned CAPACITY = 16;
	Reference _buffer[CAPACITY]{};
	unsigned _next{}, _size{}, _pending_next{};
	uint64_t _pending[16]{}, _last_pub{}, _last_good{};
	uint8_t _sys, _comp;
	uint64_t _timeout;
	bool expired(uint64_t now) const
	{
		return _last_good && (now < _last_good || now - _last_good > _timeout);
	}
	const Reference &at(unsigned i) const { return _buffer[(_next + CAPACITY - _size + i) % CAPACITY]; }
	bool reject(Reason r, uint64_t now)
	{
		// 拒绝记录与当前对齐状态分离；偶发坏包不撤销仍然新鲜的有效输出。
		last_reject_reason = r; last_reject = now; ++rejected; return false;
	}
	static bool stamp(uint64_t sample, uint64_t pub) { return sample && sample <= pub && pub - sample <= 100000; }
	static bool quaternion(const float *q)
	{
		float n = 0;
		for (unsigned i = 0; i < 4; ++i) { if (!std::isfinite(q[i])) { return false; } n += q[i] * q[i]; }
		return std::fabs(n - 1.f) < .05f;
	}
	static bool bracket(double target, uint64_t a, uint64_t b, float &f)
	{
		if (!a || !b || b < a || b - a > 100000 || target < double(a) || target > double(b)) { return false; }
		f = b > a ? float((target - double(a)) / double(b - a)) : 0; return true;
	}
	static void slerp(const float *a, const float *b, float f, float *q)
	{
		float dot = 0, na = 0, nb = 0;
		for (unsigned j = 0; j < 4; ++j) { na += a[j] * a[j]; nb += b[j] * b[j]; }
		na = std::sqrt(na); nb = std::sqrt(nb);
		float qa[4], qb[4];
		// 缓存归一化输入供插值复用，减少重复浮点除法。
		for (unsigned j = 0; j < 4; ++j) {
			qa[j] = a[j] / na; qb[j] = b[j] / nb;
			// 保留原点积的舍入顺序，确保180度附近仍选择原来的插值方向。
			dot += qa[j] * b[j] / nb;
		}
		const float sign = dot < 0 ? -1.f : 1.f; dot = std::fabs(dot);
		if (dot > 1.f) { dot = 1.f; }
		float wa = 1 - f, wb = f;
		if (dot < .9995f) { const float angle = std::acos(dot); wa = std::sin((1 - f) * angle) / std::sin(angle); wb = std::sin(f * angle) / std::sin(angle); }
		float norm = 0;
		for (unsigned j = 0; j < 4; ++j) { q[j] = wa * qa[j] + wb * sign * qb[j]; norm += q[j] * q[j]; }
		const float inv_norm = 1.f / std::sqrt(norm);
		for (unsigned j = 0; j < 4; ++j) { q[j] *= inv_norm; }
	}
};
}
