#include "stdafx.h"
#include <stdint.h>
#include <stdio.h>
#include "mdefs.h"
#include "tables.h"

static void(*mapper)(void);
void (*send_frames)(void);

int m_u_per_frame;
int m_k_per_frame;
int m_frames_per_block;
int m_interleave; 
int m_frame_boundry_count;
int m_frame_boundry;

// Map one interleaved group to a 32-chip Walsh symbol and transmit it (waveform 0).
void map_walsh_lo(void) {
	uint8_t sym = 0;
	uint8_t d   = 0;

	// create a dibit
	for (int i = 0; i < 2; i++) {
		sym <<= 1;
		sym |= tx_interleave_fetch();
	}
	if (tx_interleave_fetch_end() == false) {
		for (int i = 0; i < 32; i++) {
			d = dibit_walsh[sym][i % 4];
			d = tx_scramble_walsh(d);
			tx_symbol(symbol_map_8psk[d]);
		}
	}
	else {
		for (int i = 0; i < 32; i++) {
			d = alt_dibit_walsh[sym][i % 8];
			d = tx_scramble_walsh(d);
			tx_symbol(symbol_map_8psk[d]);
		}
	}
}

// Map one interleaved group to a 64-chip Walsh symbol and transmit it (waveform 0).
void map_walsh_hi(void) {
	uint8_t sym = 0;
	uint8_t d   = 0;
	// create a quad bit
	for (int i = 0; i < 4; i++) {
		sym <<= 1;
		sym |= tx_interleave_fetch();
	}
	if (tx_interleave_fetch_end() == false) {
		for (int i = 0; i < 64; i++) {
			d = quadbit_walsh[sym][i % 16];
			d = tx_scramble_walsh(d);
			tx_symbol(symbol_map_8psk[d]);
		}
	}
	else {
		for (int i = 0; i < 64; i++) {
			d = alt_quadbit_walsh[sym][i % 32];
			d = tx_scramble_walsh(d);
			tx_symbol(symbol_map_8psk[d]);
		}
	}
}

// Map one interleaved bit to a BPSK symbol, scrambled, and transmit it.
void map_bpsk(void) {
	uint8_t sym = tx_interleave_fetch();
	sym = trans_bpsk[sym];
	sym = tx_scramble_psk(sym);
	tx_symbol(symbol_map_8psk[sym]);
}

// Map one interleaved di-bit to a QPSK symbol, scrambled, and transmit it.
void map_qpsk(void) {
	uint8_t sym = tx_interleave_fetch();
	sym = trans_qpsk[sym];
	sym = tx_scramble_psk(sym);
	tx_symbol(symbol_map_8psk[sym]);
}

// Map one interleaved di-bit to an 8PSK symbol, scrambled, and transmit it.
void map_8psk(void) {
	uint8_t sym = tx_interleave_fetch();
	sym = trans_8psk[sym];
	sym = tx_scramble_psk(sym);
	tx_symbol(symbol_map_8psk[sym]);
}

// Map one interleaved group to a 16QAM symbol, scrambled, and transmit it.
void map_16qam(void) {
	uint8_t sym = tx_interleave_fetch();
	sym = tx_scramble_16qam(sym);
	tx_symbol(symbol_map_16qam[sym]);
}

// Map one interleaved group to a 32QAM symbol, scrambled, and transmit it.
void map_32qam(void) {
	uint8_t sym = tx_interleave_fetch();
	sym = tx_scramble_32qam(sym);
	tx_symbol(symbol_map_32qam[sym]);
}

// Map one interleaved group to a 64QAM symbol, scrambled, and transmit it.
void map_64qam(void) {
	uint8_t sym = tx_interleave_fetch();
	sym = tx_scramble_64qam(sym);
	tx_symbol(symbol_map_64qam[sym]);
}

// Map one interleaved group to a 256QAM symbol, scrambled, and transmit it.
void map_256qam(void) {
	uint8_t sym = tx_interleave_fetch();
	sym = tx_scramble_256qam(sym);
	tx_symbol(symbol_map_256qam[sym]);
}

// Transmit one interleaver block as frames of a mini-probe followed by data symbols,
// resetting the data scrambler at every frame.
void tx_non_walsh_frames(void) {

	for (int i = 0; i < m_frames_per_block; i++) {

		// The probe before frame i follows frame i-1.  D.5.2.2 puts the rotated
		// probe after the second-to-last data block of the long interleaver, so
		// it is the probe before the last frame: counter == long_frames - 1.
		if (m_frame_boundry > 0 && m_frame_boundry_count == (m_frame_boundry - 1)) {
			tx_boundry_mini_probe();
		}else {
			tx_mini_probe();
		}
		// D.5.1.3: the scrambling generator is initialised to 1 at the start of
		// each data frame.
		tx_scrambler_reset();
		for (int j = 0; j < m_u_per_frame; j++) {
			mapper();
		}
		if (m_frame_boundry > 0)
			m_frame_boundry_count = (m_frame_boundry_count+1)%m_frame_boundry;
	}
}

// Transmit waveform 0's Walsh symbols until the interleaver block is exhausted.
void tx_walsh_frames(void) {

	tx_scrambler_reset();
	while (tx_interleave_fetch_end() == false) mapper();

}
//
// Reset the counter that determines the long interleave boundry
//
void tx_frames_reset_boundry(void) {
	m_frame_boundry_count = 0;
}

// Load the mode's frame geometry, mapper and boundary-probe rule, and prepare the frame
// transmitter.
void tx_frames_config(MConfig cfg) {
	m_u_per_frame      = usym[cfg.bw][cfg.wn];
	m_k_per_frame      = ksym[cfg.bw][cfg.wn];
	m_frames_per_block = iinfo[cfg.bw][cfg.wn][cfg.ilen].n_frames;
	m_interleave       = cfg.ilen;
	// D.5.2.2 places the rotated probe before the last frame of a LONG interleaver
	// block only.  Coordinates are counted in that block's frames, so a medium or short
	// block must have no boundry at all: with the long length it would otherwise fire
	// partway through every fourth medium block of a multi-block burst.
	m_frame_boundry    = (cfg.ilen == I_L) ? iinfo[cfg.bw][cfg.wn][I_L].n_frames : 0;

	send_frames = tx_non_walsh_frames;

	switch (mode[cfg.wn]) {
	    case M_WALSH:
			send_frames = tx_walsh_frames;
			if(cfg.bw <= BW_24) mapper = map_walsh_lo;
			if(cfg.bw >= BW_30) mapper = map_walsh_hi;
			break;
	    case M_BPSK:
			mapper = map_bpsk;
			break;
	    case M_QPSK:
			mapper = map_qpsk;
			break;
	    case M_8PSK:
			mapper = map_8psk;
			break;
	    case M_16QAM:
			mapper = map_16qam;
			break;
	    case M_32QAM:
			mapper = map_32qam;
			break;
	    case M_64QAM:
			mapper = map_64qam;
			break;
	    case M_256QAM:
			mapper = map_256qam;
			break;
		default:
			break;
    }
}

// Transmit the block currently held in the interleaver.
void tx_frames(void) {
	send_frames();
}
