#include "stdafx.h"
#define _USE_MATH_DEFINES
#include <math.h>
#include "mdefs.h"
#include "tables.h"


FLT m_array[MAX_INTERLEAVE_N];
int m_load_ptr;
int m_fetch_ptr;
int m_depth;
int m_inc;

// Load the mode's interleaver stride and block depth for the deinterleaver.
void deinterleave_config(MConfig cfg) {
	m_inc = istab[cfg.bw][cfg.wn][cfg.ilen];
	m_depth = iinfo[cfg.bw][cfg.wn][cfg.ilen].n_bits;

}

// Clear the array pointers for a new block.
void deinterleave_reset(void) {
	m_load_ptr  = 0;
	m_fetch_ptr = 0;
}

// Append one LLR to the deinterleaver array; a full array triggers depuncturing and
// decoding, which is how a whole interleaver block is decoded as a unit.
void deinterleave_load(FLT llr) {
	m_array[m_load_ptr++] = llr;
	if (m_load_ptr == m_depth) {
		// Array is full
		m_load_ptr  = 0;
		m_fetch_ptr = 0;
		// depuncture() ends by running the decoder; decode here as well would
		// emit every block twice.
		depuncture();
	}
}

// Read the next n LLRs in deinterleaved order, advancing by the interleaver stride.
void deinterleave_fetch(FLT *out, int n) {
	for (int i = 0; i < n; i++) {
		out[i] = m_array[m_fetch_ptr];
		m_fetch_ptr = (m_fetch_ptr + m_inc) % m_depth;
	}
}