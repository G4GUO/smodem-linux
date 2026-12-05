// rrc.cpp : the transmit root-raised-cosine shaper.
//
// The RRC runs at the rate plan's samples per symbol (up to 20), with no
// halfband stages.  Each output sample uses only its polyphase branch: ~9 taps
// per output instead of the 8*sps+1-tap zero-stuffed FIR, which keeps the CPU
// well below the halfband plan even at 20 phases.
#include "stdafx.h"
#include <stdint.h>
#include <stdio.h>
#include <math.h>
#include "mdefs.h"
#include "rrc.h"

#define RRC_SYM_SPAN 8
#define RRC_MAX_TAPS (RRC_SYM_SPAN * RRC_SPS_MAX + 1)

static FLT    m_fc[RRC_MAX_TAPS];
static fcmplx m_fm[RRC_SYM_SPAN + 1];   // oldest first; newest at the end
static int    m_sps;
static int    m_taps;
static FLT    m_gain;

// Design a square-root raised-cosine impulse response with the given roll-off.
static void design_srrc(FLT *h, int ntaps, FLT rolloff, int sps)
{
	const int M = (ntaps - 1) / 2;
	const double a = rolloff, T = (double)sps;
	for (int i = 0; i < ntaps; i++) {
		const double t = ((double)i - (double)M) / T;
		double v;
		if (fabs(t) < 1e-12) {
			v = 1.0 + a * (4.0 / M_PI - 1.0);
		} else if (a > 0.0 && fabs(fabs(4.0 * a * t) - 1.0) < 1e-9) {
			v = (a / sqrt(2.0)) *
			    ((1.0 + 2.0 / M_PI) * sin(M_PI / (4.0 * a)) +
			     (1.0 - 2.0 / M_PI) * cos(M_PI / (4.0 * a)));
		} else {
			const double num = sin(M_PI * t * (1.0 - a)) +
			                   4.0 * a * t * cos(M_PI * t * (1.0 + a));
			const double den = M_PI * t * (1.0 - (4.0 * a * t) * (4.0 * a * t));
			v = num / den;
		}
		h[i] = (FLT)v;
	}
	double e = 0.0;
	for (int i = 0; i < ntaps; i++) e += (double)h[i] * h[i];
	e = sqrt(e);
	const FLT s = (FLT)(1.0 / (e > 0 ? e : 1.0));
	for (int i = 0; i < ntaps; i++) h[i] *= s;
}

// Number of taps the transmit shaper uses at a samples-per-symbol rate.
int rrc_shape_taps(int sps)
{
	return RRC_SYM_SPAN * sps + 1;
}

// Design the transmit shaper's taps for a samples-per-symbol rate.
void rrc_design(FLT *h, int sps)
{
	if (sps < 1) sps = 1;
	if (sps > RRC_SPS_MAX) sps = RRC_SPS_MAX;
	design_srrc(h, rrc_shape_taps(sps), (FLT)0.35, sps);
}

// Clear the transmit shaper's history and output buffer (start of a burst).
void rrc_reset(void)
{
	for (int i = 0; i <= RRC_SYM_SPAN; i++)
		m_fm[i].re = m_fm[i].im = 0;
}

// Select the transmit shaper for a samples-per-symbol rate.
void rrc_set_sps(int sps)
{
	if (sps < 1 || sps > RRC_SPS_MAX) {
		printf("RRC: %d samples per symbol is out of range\n", sps);
		return;
	}
	if (sps == m_sps)
		return;

	m_sps  = sps;
	m_taps = rrc_shape_taps(sps);
	design_srrc(m_fc, m_taps, (FLT)0.35, sps);
	m_gain = 0.5f / m_fc[(m_taps - 1) / 2];
	rrc_reset();
}

// Push one sample into the transmit shaper's history.
static void shift_in(fcmplx s)
{
	for (int i = 0; i < RRC_SYM_SPAN; i++)
		m_fm[i] = m_fm[i + 1];
	m_fm[RRC_SYM_SPAN] = s;
}

// Push one symbol through the shaper; the samples it completes are returned in out.
void rrc_push(fcmplx s, fcmplx *out)
{
	if (m_sps == 0)
		rrc_set_sps(2);

	shift_in(s);

	for (int p = 0; p < m_sps; p++) {
		FLT re = 0, im = 0;
		for (int i = 0; i <= RRC_SYM_SPAN; i++) {
			const int k = p + i * m_sps;
			if (k >= m_taps) break;
			const FLT c = m_fc[k];
			re += c * m_fm[RRC_SYM_SPAN - i].re;
			im += c * m_fm[RRC_SYM_SPAN - i].im;
		}
		out[p].re = re * m_gain;
		out[p].im = im * m_gain;
	}
}

// Emit the pulse tail of the last symbols.
int rrc_flush(fcmplx *out, int max)
{
	if (m_sps == 0)
		return 0;
	const int d = (m_taps - 1) / 2;
	int n = 0;
	fcmplx z = {0, 0};
	while (n < d && n < max) {
		fcmplx tmp[RRC_SPS_MAX];
		rrc_push(z, tmp);
		for (int i = 0; i < m_sps && n < d && n < max; i++)
			out[n++] = tmp[i];
	}
	return n;
}

// The transmit shaper's samples per symbol.
int rrc_sps(void)
{
	return m_sps;
}
