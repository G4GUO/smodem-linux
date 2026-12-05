#include "stdafx.h"
#include <stdint.h>
#include <stdio.h>
#include "mdefs.h"
#include "tables.h"

static uint8_t m_data[MAX_INTERLEAVE_N];
static int m_depth;
static int m_inc;
static int m_in_ptr;
static int m_out_ptr;
static int m_symsz;

// Reset the interleaver's write and read pointers for a new block.
void tx_interleave_reset(void){
	m_in_ptr  = 0;
	m_out_ptr = 0;
}

// Write one coded bit into the interleaver matrix.
void tx_interleave_load(uint8_t bit) {
	m_data[m_in_ptr] = bit;
	m_in_ptr = (m_in_ptr + m_inc) % m_depth;
}

// Read the next interleaved bit (the order the frames transmit in).
uint8_t tx_interleave_fetch(void) {
	uint8_t b = 0;
	for (int i = 0; i < m_symsz; i++) {
		b <<= 1;
		b |= m_data[m_out_ptr++];
	}
	return b;
}

// True when the whole interleaver block has been read.
bool tx_interleave_fetch_end(void) {
	if (m_out_ptr == m_depth)
		return true;
	else
		return false;
}

// The coded bit at a given interleaver position (used by the tests).
uint8_t tx_interleave_data(int pos) { return m_data[pos]; }

// Load the interleaver depth and position stride for a configuration.
void tx_interleave_config(MConfig cfg) {
	m_inc   = istab[cfg.bw][cfg.wn][cfg.ilen];
	m_depth = iinfo[cfg.bw][cfg.wn][cfg.ilen].n_bits;
	m_symsz = symsz[cfg.wn];
}