// signal_sense.cpp : see signal_sense.h.
//
// The statistic is computed on the sample-to-sample phase step
//
//     d[n] = arg( z[n] * conj(z[n-1]) )
//
// and compared against the median of the block's steps, so a constant carrier offset (which
// adds a constant to every step) does not bias the count.  A block is coherent when few steps
// fall outside +/- step_rad of that median.
//
// A cheaper variant, if the atan2 ever shows up in a profile: the angle is only needed to
// (a) find the median and (b) decide whether it is outside the window.  Both can be done on
// the cosine of the step, cos = Re(z[n]*conj(z[n-1])) / (|z[n]| |z[n-1]|), and a median of
// cosines corresponds to a median of angles because cos is monotone on [0, pi].  That trades
// one atan2 for one sqrt per sample.
#include "stdafx.h"
#include <math.h>
#include <algorithm>
#include <vector>
#include "mdefs.h"
#include "signal_sense.h"

static bool config_ok(const SignalSenseConfig &c)
{
	if (c.block_samples < 2 || c.block_samples > (1 << 22)) return false;
	if (!(c.step_rad > 0.0f) || c.step_rad >= 3.14159265f) return false;
	if (!(c.busy_incoherent >= 0.0f) || c.busy_incoherent > 1.0f) return false;
	if (!(c.quiet_incoherent >= 0.0f) || c.quiet_incoherent > 1.0f) return false;
	if (c.quiet_incoherent < c.busy_incoherent) return false;
	if (c.hold_blocks < 0 || c.hold_blocks > 1000) return false;
	return true;
}

SignalSense::SignalSense(const SignalSenseConfig &cfg)
{
	if (config_ok(cfg)) m_cfg = cfg;
	m_steps.reserve((size_t)m_cfg.block_samples);
}

bool SignalSense::configure(const SignalSenseConfig &cfg)
{
	if (!config_ok(cfg)) return false;
	m_cfg = cfg;
	reset();
	return true;
}

void SignalSense::reset()
{
	m_result = SignalSenseResult{};
	m_prev = fcmplx{0.0f, 0.0f};
	m_have_prev = false;
	m_steps.clear();
	m_hold = 0;
	m_blocks = 0;
	m_busy_blocks = 0;
}

void SignalSense::finish_block()
{
	if (m_steps.size() < 2) { m_steps.clear(); return; }
	// Median of the block's steps: the natural centre for a stream with a carrier offset, and
	// insensitive to the heavy-tailed steps that noise produces.
	std::vector<float> tmp(m_steps);
	const size_t mid = tmp.size() / 2;
	std::nth_element(tmp.begin(), tmp.begin() + (long)mid, tmp.end());
	float median = tmp[mid];
	if ((tmp.size() & 1) == 0) {
		// Even count: average the two middle values.
		std::nth_element(tmp.begin(), tmp.begin() + (long)(mid - 1), tmp.end());
		median = 0.5f * (median + tmp[mid - 1]);
	}

	size_t outside = 0;
	for (float a : m_steps)
		if (fabsf(a - median) > m_cfg.step_rad) outside++;
	const float frac = (float)outside / (float)m_steps.size();

	bool coherent = frac <= m_cfg.busy_incoherent;
	if (coherent) {
		m_result.busy = true;
		m_hold = m_cfg.hold_blocks;
	} else if (m_hold > 0) {
		m_hold--;
	} else {
		m_result.busy = false;
	}
	m_result.incoherent = frac;
	m_result.median_step_rad = median;
	m_blocks++;
	if (m_result.busy) m_busy_blocks++;
	m_steps.clear();
}

bool SignalSense::push(const fcmplx *x, int n)
{
	if (!x || n <= 0) return false;
	bool completed = false;
	for (int i = 0; i < n; i++) {
		const fcmplx z = x[i];
		if (m_have_prev) {
			// d = z * conj(prev): its argument is the phase step.
			const float dr = z.re * m_prev.re + z.im * m_prev.im;
			const float di = z.im * m_prev.re - z.re * m_prev.im;
			m_steps.push_back(atan2f(di, dr));
			if ((int)m_steps.size() >= m_cfg.block_samples) {
				finish_block();
				completed = true;
			}
		}
		m_prev = z;
		m_have_prev = true;
	}
	return completed;
}

SignalSenseResult signal_sense_measure(const fcmplx *x, int n, float step_rad,
                                       float busy_incoherent)
{
	SignalSenseResult r;
	if (!x || n < 4) return r;
	std::vector<float> steps((size_t)n - 1);
	for (int i = 1; i < n; i++) {
		const float dr = x[i].re * x[i - 1].re + x[i].im * x[i - 1].im;
		const float di = x[i].im * x[i - 1].re - x[i].re * x[i - 1].im;
		steps[(size_t)(i - 1)] = atan2f(di, dr);
	}
	std::vector<float> tmp(steps);
	const size_t mid = tmp.size() / 2;
	std::nth_element(tmp.begin(), tmp.begin() + (long)mid, tmp.end());
	float median = tmp[mid];
	if ((tmp.size() & 1) == 0) {
		std::nth_element(tmp.begin(), tmp.begin() + (long)(mid - 1), tmp.end());
		median = 0.5f * (median + tmp[mid - 1]);
	}
	size_t outside = 0;
	for (float a : steps)
		if (fabsf(a - median) > step_rad) outside++;
	r.incoherent = (float)outside / (float)steps.size();
	r.median_step_rad = median;
	r.busy = r.incoherent <= busy_incoherent;
	return r;
}
