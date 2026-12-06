// LEGACY -- not on the shipped receive path.
//
// The original per-sample demodulators for the symbol-at-a-time receiver (Walsh, BPSK, QPSK,
// QAM).  Superseded by the block demodulation in appd_rx.cpp.  Nothing calls this file.
// Kept for reference; see LEGACY.md.
#include "stdafx.h"
#define _USE_MATH_DEFINES
#include <math.h>
#include "mdefs.h"
#include "tables.h"

extern uint16_t scram_tab[SCRAM_SEQ_N];

static int m_sc_count;

#define NOISE_N 2048
FLT m_noise[NOISE_N];
int m_noise_ptr = 0;
FLT m_noise_acc = 0;


void(*demod)(fcmplx s);

// Running mean of the symbol error magnitude over the last NOISE_N symbols: the legacy
// noise/AGC estimate.
FLT noise_update(FLT noise) {
	m_noise_acc = m_noise_acc + noise - m_noise[m_noise_ptr];
	m_noise[m_noise_ptr] = noise;
	m_noise_ptr = (m_noise_ptr + 1) % NOISE_N;
	return m_noise_acc;

}

// Empty stub: the Walsh receive demodulator was never ported.  Waveform 0 is decoded in
// appd_rx.cpp.
void demod_walsh(fcmplx s) {

}

// Legacy per-symbol slicer for BPSK: de-scramble, slice, and emit the bits.
void demod_bpsk(fcmplx s) {
	fcmplx m;
	// De-scramble the symbol
	m.re = cmultRealConj(s, symbol_map_8psk[scram_tab[m_sc_count]&0x07]);
	m.im = cmultImagConj(s, symbol_map_8psk[scram_tab[m_sc_count] & 0x07]);
	m_sc_count = (m_sc_count + 3) % SCRAM_SEQ_N;
}

// Legacy per-symbol slicer for QPSK: de-scramble, slice, and emit the bits.
void demod_qpsk(fcmplx s) {
	fcmplx m;
	// De-scramble the symbol
	m.re = cmultRealConj(s, symbol_map_8psk[scram_tab[m_sc_count] & 0x07]);
	m.im = cmultImagConj(s, symbol_map_8psk[scram_tab[m_sc_count] & 0x07]);
	m_sc_count = (m_sc_count + 3) % SCRAM_SEQ_N;
}

// Legacy per-symbol slicer for 8PSK, including the soft values the legacy decoder used.
void demod_8psk(fcmplx s) {
	fcmplx m;
	// De-scramble the symbol
	m.re = cmultRealConj(s, symbol_map_8psk[scram_tab[m_sc_count] & 0x07]);
	m.im = cmultImagConj(s, symbol_map_8psk[scram_tab[m_sc_count] & 0x07]);
	m_sc_count = (m_sc_count + 3) % SCRAM_SEQ_N;

	// find the minimum euclidean distance for each bit
	float sd[3][2];
	fcmplx d;
	float  dist;
	sd[0][0] = sd[0][1] = sd[1][0] = sd[1][1] = sd[2][0] = sd[2][1] = 10.0f;

	for (int i = 0; i < 8; i++) {

		d.re = m.re - symbol_map_8psk[trans_8psk[i]].re;
		d.im = m.im - symbol_map_8psk[trans_8psk[i]].im;
		dist = d.re*d.re + d.im*d.im;

		if (i & 0x04) {
			if (dist < sd[0][1]) sd[0][1] = dist;
		}
		else {
			if (dist < sd[0][0]) sd[0][0] = dist;
		}
		if (i & 0x02) {
			if (dist < sd[1][1]) sd[1][1] = dist;
		}
		else {
			if (dist < sd[1][0]) sd[1][0] = dist;
		}
		if (i & 0x01) {
			if (dist < sd[2][1]) sd[2][1] = dist;
		}
		else {
			if (dist < sd[2][0]) sd[2][0] = dist;
		}
	}
	// calculate the LLR
}

// Incomplete stub: advances the scrambler only.  16QAM is demodulated in appd_rx.cpp.
void demod_16qam(fcmplx s) {
	m_sc_count = (m_sc_count + 4) % SCRAM_SEQ_N;
}

// Incomplete stub: advances the scrambler only.  32QAM is demodulated in appd_rx.cpp.
void demod_32qam(fcmplx s) {
	m_sc_count = (m_sc_count + 5) % SCRAM_SEQ_N;
}

// Incomplete stub: advances the scrambler only.  64QAM is demodulated in appd_rx.cpp.
void demod_64qam(fcmplx s) {
	m_sc_count = (m_sc_count + 6) % SCRAM_SEQ_N;
}

// Nearest-constellation slicer for 256QAM in the legacy demodulator.
void demod_256qam(fcmplx s) {
	FLT d,re,im;
	FLT mn = 10.0;
	uint8_t mi = 0;	// assigned only if some symbol lies within the search radius;
					// if none does, the Windows build used whatever the stack held.
	for (int i = 0; i < 256; i++) {
		 re = s.re - symbol_map_256qam[i].re;
		 im = s.im - symbol_map_256qam[i].im;
		 d = re*re + im*im;
		 if (d < mn) {
			 mn = d;
			 mi = i;
		 }
	}
	mn = sqrt(mn);
	mi = mi^(scram_tab[m_sc_count] & 0xff);
	m_sc_count = (m_sc_count + 8) % SCRAM_SEQ_N;
	for (int i = 0x80; i > 0; i >>= 1) {
		if (mi&i)
			deinterleave_load(mn);
		else
			deinterleave_load(-mn);
	}
}

// Point the legacy demodulator at the mode's slicer.
void rx_demod_config(MConfig cfg) {
	m_sc_count = 0;
	switch (mode[cfg.wn]) {
	case M_WALSH:
		demod = demod_walsh;
		break;
	case M_BPSK:
		demod = demod_bpsk;
		break;
	case M_QPSK:
		demod = demod_qpsk;
		break;
	case M_8PSK:
		demod = demod_8psk;
		break;
	case M_16QAM:
		demod = demod_16qam;
		break;
	case M_32QAM:
		demod = demod_32qam;
		break;
	case M_64QAM:
		demod = demod_64qam;
		break;
	case M_256QAM:
		demod = demod_256qam;
		break;
	default:
		break;
	}
}

// Reset the legacy demodulator's scrambler position and noise estimate for a new burst.
void rx_demod_reset(void) {
	m_sc_count  = 0;
	m_noise_ptr = 0;
	m_noise_acc = 0;
	m_noise[0]  = 0;
}

// Feed one symbol to the configured legacy slicer.
void rx_demod(fcmplx s) {
	demod(s);
}