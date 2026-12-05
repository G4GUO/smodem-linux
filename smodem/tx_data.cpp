#include "stdafx.h"
#include <stdint.h>
#include <stdio.h>
#include "mdefs.h"
#include "tables.h"

uint8_t m_bits[2000000];
int     m_bit_cnt;
int     m_bits_in_block;

// Tell the bit packer the interleaver block size for a configuration.
void tx_data_conf(MConfig conf) {
	m_bits_in_block = iinfo[conf.bw][conf.wn][conf.ilen].n_in_bits;
	//printf("Bits %d\n", m_bits_in_block);
}

// Clear the partial-block bit buffer; call before a new transmission.
void tx_data_reset(void) {
	m_bit_cnt = 0;
}

// Pack the input bits into whole interleaver blocks and transmit each one (encode, puncture,
// interleave, map).  A trailing partial block is not sent; callers zero-pad.
void tx_data(uint8_t *in, int len) {
	if (m_bits_in_block <= 0 || m_bits_in_block > (int)sizeof(m_bits))
		return;
	for (int i = 0; i < len; i++) {
		for (int b = 7; b >= 0; b--) {
			m_bits[m_bit_cnt++] = (uint8_t)((in[i] >> b) & 1);
			if (m_bit_cnt >= m_bits_in_block) {
				tx_interleave_reset();
				// Each block is its own interleaver ensemble, so the frame position
				// that selects the rotated boundary probe starts again at zero.
				tx_frames_reset_boundry();
				// Encode, puncture, interleave
				tx_conv(m_bits, m_bits_in_block);
				// Map and send the frames
				tx_frames();
				m_bit_cnt = 0;
			}
		}
	}
}
