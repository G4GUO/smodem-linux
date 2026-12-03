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

void tx_interleave_reset(void){
	m_in_ptr  = 0;
	m_out_ptr = 0;
}
void tx_interleave_load(uint8_t bit) {
	m_data[m_in_ptr] = bit;
	m_in_ptr = (m_in_ptr + m_inc) % m_depth;
}
uint8_t tx_interleave_fetch(void) {
	uint8_t b = 0;
	for (int i = 0; i < m_symsz; i++) {
		b <<= 1;
		b |= m_data[m_out_ptr++];
	}
	return b;
}
bool tx_interleave_fetch_end(void) {
	if (m_out_ptr == m_depth)
		return true;
	else
		return false;
}
uint8_t tx_interleave_data(int pos) { return m_data[pos]; }
void tx_interleave_config(MConfig cfg) {
	m_inc   = istab[cfg.bw][cfg.wn][cfg.ilen];
	m_depth = iinfo[cfg.bw][cfg.wn][cfg.ilen].n_bits;
	m_symsz = symsz[cfg.wn];
}