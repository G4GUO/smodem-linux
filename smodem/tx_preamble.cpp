#include "stdafx.h"
#include <stdint.h>
#include <stdio.h>
#include "mdefs.h"
#include "tables.h"
#include "rrc.h"

// Encode the waveform, interleaver and constraint length into the WID section's five di-bits,
// including the three parity bits.
void fmt_wave_id(uint8_t *w) {
	int d[10];

	Wn wn = modem_get_tx_wn();
	d[9] = wmap[wn][0] >> 1;
	d[8] = wmap[wn][0]&1;
	d[7] = wmap[wn][1] >> 1;
	d[6] = wmap[wn][1] & 1;
	Ilen ilen = modem_get_interleaver_depth();
	d[5] = imap[ilen] >> 1;
	d[4] = imap[ilen] & 1;
	Ck ck = modem_get_cov_k();
	d[3] = kmap[ck];
	// parity check
	d[2] = d[9] ^ d[8] ^ d[7];
	d[1] = d[7] ^ d[6] ^ d[5];
	d[0] = d[5] ^ d[4] ^ d[3];
    // Pack into dibits.  The subsection is transmitted w4, w3, w2, w1, w0 --
    // d9,d8 first -- so the array is filled in transmission order.
	w[0] = (d[9] << 1) | d[8];
	w[1] = (d[7] << 1) | d[6];
	w[2] = (d[5] << 1) | d[4];
	w[3] = (d[3] << 1) | d[2];
	w[4] = (d[1] << 1) | d[0];
}

// turn a 5 bit count into a 4 dibit array
void fmt_down_count(int count, uint8_t *c) {
	int b[8];

	b[0] = count & 1;
	b[1] = (count>>1) & 1;
	b[2] = (count>>2) & 1;
	b[3] = (count>>3) & 1;
	b[4] = (count>>4) & 1;
	b[5] = b[0]^b[1]^b[2];
	b[6] = b[2]^b[3]^b[4];
	b[7] = b[1]^b[2]^b[3];

	c[3] = (b[7] << 1) | b[6];
	c[2] = (b[5] << 1) | b[4];
	c[1] = (b[3] << 1) | b[2];
	c[0] = (b[1] << 1) | b[0];
}

// Complex multiply: the PN scrambling applied to one section symbol.
fcmplx scramble(fcmplx a, fcmplx b) {
	fcmplx s;
	s.re = cmultReal(a, b);
	s.im = cmultImag(a, b);
	return s;
}

// Transmit the TLC section: n blocks, each the complex conjugate of the Fixed section.
void tx_tlc_section(int sz, int n) {
	fcmplx s;
	// D.5.2.1.2: N blocks, each the complex conjugate of the Fixed section.
	// Conjugation on the 8-PSK symbol number is negation modulo 8; each block
	// restarts the fixedPN sequence.
	for (int b = 0; b < n; b++) {
		for (int i = 0; i < sz; i++) {
			int sym = (8 - fixedPN[i % 256]) & 7;
			s = symbol_map_8psk[sym];
			tx_symbol(s);
		}
	}
}

// Transmit the one-symbol Fixed form, used when the super-frame is not repeated (M = 1).
void tx_single_sync_section(int sz) {
	int sc = 0; // Scramble count
	fcmplx s;
	// Send Sync section
	for (int i = 0; i < sz; i++) {
		int db = dibit_walsh[3][i % 4];
		s = symbol_map_8psk[(db + fixedPN[sc % 256])%8];
		tx_symbol(s);
		sc++;
	}
}

// Transmit the nine-symbol Fixed form, used when the super-frame is repeated (M > 1).
void tx_multi_sync_section(int sz) {
	fcmplx s;
	// Send Sync section.  D.5.2.1.1 aligns the expanded Walsh sequence with the
	// PN table, so the PN runs continuously through the subsection and wraps at
	// 256; restarting it per channel symbol would change every symbol but the
	// first.
	int sc = 0;
	for (int j = 0; j < 9; j++) {
		for (int i = 0; i < sz; i++) {
			int db = dibit_walsh[fixedw[j]][i % 4];
			s = symbol_map_8psk[(db + fixedPN[sc % 256]) % 8];
			tx_symbol(s);
			sc++;
		}
	}
}

// Transmit the Count section for the given number of remaining super-frames.
void tx_down_count_section(int sz, int cnt) {
	int sc = 0; // Scramble count
	fcmplx s;
	// Down count section
	sc = 0;//Reset scrambler
	uint8_t c[4];
	fmt_down_count(cnt, c);
	for (int j = 0; j < 4; j++) {
		for (int i = 0; i < sz; i++) {
			int db = dibit_walsh[c[j]][i % 4];
			// scramble
			s = symbol_map_8psk[(db + cntPN[sc % 256]) % 8];
			tx_symbol(s);
			sc++;
		}
	}
}

// Transmit the WID section.
void tx_waveform_id_section(int sz) {
	int sc = 0; // Scramble count
	fcmplx s;
	// Waveform section
	sc = 0;// reset scrambler
	uint8_t w[5];
	fmt_wave_id(w);
	for (int j = 0; j < 5; j++) {
		for (int i = 0; i < sz; i++) {
			int db = dibit_walsh[w[j]][i % 4];
			// scramble
			s = symbol_map_8psk[(db + widPN[sc % 256]) % 8];
			tx_symbol(s);
			sc++;
		}
	}
}
//
// Send the preamble
// 
void tx_preamble(void) {

	// A preamble starts a new burst: clear the pulse shaper so the previous
	// transmission's tail cannot leak into this one.
	rrc_reset();

	uint16_t n  = modem_get_tx_n();
	uint16_t m  = modem_get_tx_m();
	int      sz = winpre[modem_get_tx_bw()];

	tx_tlc_section( sz, n );

	// D.5.2.1: the super-frame is Fixed + Count + WID, repeated M times.  The
	// one-symbol Fixed form uses di-bit 3 and is defined only for M = 1; the
	// nine-symbol form is used whenever the super-frame is repeated.
	for (int cnt = m - 1; cnt >= 0; cnt--) {
		if (m == 1)
			tx_single_sync_section( sz );
		else
			tx_multi_sync_section( sz );
		tx_down_count_section( sz, cnt );
		tx_waveform_id_section( sz );
	}
	// Syncronise the following frame boundry
	tx_frames_reset_boundry();
}