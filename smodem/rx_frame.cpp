// LEGACY -- not on the shipped receive path.
//
// The original frame-level processing: probe evaluation, frame adjustment, preamble and
// per-sample frame entry.  Driven by the stage A state machine in rx_stage_a.cpp.  The
// shipped receiver does all of this in appd_rx.cpp.  See LEGACY.md.
#include "stdafx.h"
#define _USE_MATH_DEFINES
#include <math.h>
#include "mdefs.h"
#include "tables.h"

// Reference probe
static fcmplx m_probe[576];
static fcmplx m_aprobe[576];
int m_plen;

// Array of maximum frame (probe + data + walsh)
static fcmplx m_frame[3840+576+512];
static int m_flen;

// Number of frames per interleave
static int m_nframes;
static int m_frcount;

// symbols received
static int m_sycount;

// samples received
static int m_sacount;

// Length of initial walsh symbol
static int m_wlen;

// Estimate a frame's complex gain from its mini-probe: the normalised correlation of the
// received probe with the known one.
fcmplx eval_frame(fcmplx *probe) {
	fcmplx s;
	s.re = cmultRealConj(m_frame[0], probe[0]);
	s.im = cmultImagConj(m_frame[0], probe[0]);
	for (int i = 1; i < m_plen; i++) {
		s.re += cmultRealConj(m_frame[i], probe[i]);
		s.im += cmultImagConj(m_frame[i], probe[i]);
	}
	FLT mag = sqrt((s.re*s.re + s.im*s.im) / m_plen);
	s.re = s.re / mag;
	s.im = s.im / mag;
	return s;
}

// Apply that gain to every symbol of the frame (the legacy coarse phase and magnitude
// correction).
void adjust_frame(fcmplx *in, fcmplx s) {
	fcmplx x;
	for (int i = 0; i < m_flen; i++) {
		x.re = cmultRealConj(in[i], s);
		x.im = cmultImagConj(in[i], s);
		in[i] = x;
	}
}

// End of a frame: advance the frame counter, pick the normal or rotated boundary probe, and
// correct the frame's phase and magnitude.
void rx_process_frame(void) {
	// Increment frame count
	m_frcount = (m_frcount + 1) % m_nframes;
	// reset the sample counter
	m_sacount = 0;
	// reset the symbol counter
	m_sycount = 0;
	// See which probe to use
	fcmplx *probe;
	if (m_frcount == (m_nframes - 2))
		probe = m_aprobe;
	else
		probe = m_probe;
	// Carry out coarse phase and mgnitude adjustment
	fcmplx s = eval_frame(probe);
	adjust_frame(m_frame, s);
}
//
// Called at the end of the premble sequence 
// symbols required for the initial impulse response calculation.
// len = length is symbols, x2 for samples
//
void rx_frame_preamble(fcmplx *in, int len) {
	for (int i = 0; i < len; i++) {
		m_frame[i].re = in[i * 2].re + in[(i * 2) + 1].re;
		m_frame[i].im = in[i * 2].im + in[(i * 2) + 1].im;
	}
	m_sycount = len;
	m_sacount = len*2;
	m_wlen    = len;
}

// Accept one two-samples-per-symbol input and emit one symbol; when a whole frame is in the
// buffer, process it.
void rx_frame_sample(fcmplx s) {
	static fcmplx old;
	// Average the 2 samples to generate 1 symbol
	if (m_sacount & 1) {
		m_frame[m_sycount].re = old.re + s.re;
		m_frame[m_sycount].im = old.im + s.im;
		m_sycount++;
	}
	else {
		old = s;
	}
	m_sacount++;

	if (m_sycount == (m_flen + m_plen + m_wlen)) {
		// We have a complete frame
		rx_process_frame();
	}
}

// Load the probe tables, frame length and frame count for a profile.
void rx_frame_config(MConfig cfg) {
	m_plen    = create_mini_probe(cfg, m_probe, m_aprobe);
	m_flen    = usym[cfg.bw][cfg.wn];
	m_nframes = iinfo[cfg.bw][cfg.wn][cfg.ilen].n_frames;
	m_frcount = 0;
	m_sycount = 0;
	m_sacount = 0;
}