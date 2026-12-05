#include "stdafx.h"
#define _USE_MATH_DEFINES
#include <math.h>
#include "mdefs.h"
#include <stdlib.h>

static FLT m_tx_acc;
static FLT m_tx_delta;

// Set the transmit sub-carrier offset mixer for a sample rate and a frequency in Hz.
void tx_offset(FLT sr, FLT freq) {
	m_tx_delta =(FLT)( (2 * M_PI*freq) / sr);
}

// Rotate a block of transmit samples by the sub-carrier offset, in place; the mixer phase
// carries across calls.
void tx_offset(fcmplx *in, int len) {
	fcmplx s;
	fcmplx nco;
	for (int i = 0; i < len; i++) {
		nco.re =  (FLT)cos(m_tx_acc);
		nco.im =  (FLT)sin(m_tx_acc);
		s.re = cmultReal(in[i], nco);
		s.im = cmultImag(in[i], nco);
		m_tx_acc += m_tx_delta;
		in[i] = s;
	}
	// Check for overflow
	double iptr;
	double frac = modf(m_tx_acc/(2*M_PI), &iptr);
	m_tx_acc = (FLT)(2 * M_PI*frac);
}

// Rotate one transmit sample by the sub-carrier offset and scale it to the radio's int16
// wire format.  Saturates rather than wraps: a pulse-shaped peak must clip, not fold.
scmplx tx_offset(fcmplx in) {
	scmplx s;
	fcmplx nco;
	nco.re =  (FLT)cos(m_tx_acc);
	nco.im =  (FLT)sin(m_tx_acc);
	if (getenv("TXOFF_DEBUG")) {
		static int n = 0;
		if (n++ < 12) fprintf(stderr, "txoff in %.3f %.3f acc=%.4f delta=%.4f\n", in.re, in.im, m_tx_acc, m_tx_delta);
	}
	// Saturate, do not wrap: a pulse-shaped sample can exceed full scale, and
	// casting a value above 1.0 straight to int16 turns a peak into a large
	// negative sample -- a corrupted symbol, not a clipped one.
	FLT re = cmultReal(in, nco);
	FLT im = cmultImag(in, nco);
	if (re >  1.0f) re =  1.0f;
	if (re < -1.0f) re = -1.0f;
	if (im >  1.0f) im =  1.0f;
	if (im < -1.0f) im = -1.0f;
	s.re = (short)(re * 0x7FFF);
	s.im = (short)(im * 0x7FFF);
	m_tx_acc += m_tx_delta;
	// Check for accumulator overflow
	double iptr;
	double frac = modf(m_tx_acc / (2 * M_PI), &iptr);
	m_tx_acc = (FLT)(2 * M_PI*frac);
	return s;
}
