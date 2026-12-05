#include "stdafx.h"
#include <stdint.h>
#include <stdio.h>
#include "mdefs.h"

extern int scram_b_bitshift[159];
static uint8_t  w_tab[2048];
uint16_t scram_tab[SCRAM_SEQ_N];

static int      s_count;
static int      w_count;

// One step of a scrambler's shift-register PN generator with the taps in tab.
uint8_t w_shift(int *tab) {
	for (int j = 0; j < 16; j++) {
		int xout = tab[158];
		int xtap = tab[31];
		// i > 0, not i >= 0: at i = 0 the original read tab[-1], one int before the
		// array (an out-of-bounds read that AddressSanitizer catches at startup).
		// The value it stored was overwritten by the next line anyway, so bounding
		// the loop here leaves the contents of tab identical.
		for (int i = 158; i > 0; i--) {
			tab[i] = tab[i - 1];
		}
		tab[0] = xout^xtap;
	}
	return((tab[2] << 2) | (tab[1] << 1) | (tab[0]));
}

// Build the Walsh scrambler's PN sequence.
void build_w_tab(void) {
	int sreg[159];
	memcpy(sreg, scram_b_bitshift, sizeof(int) * 159);

	for (int i = 0; i < 2048; i++) {
		w_tab[i] = w_shift(sreg);
	}
}

// Build the data scrambler's 511-entry sequence from the 9-bit generator.
void build_scram_tab(void) {
	uint16_t sreg = 1;

	for(int i = 0; i < SCRAM_SEQ_N; i++){
		scram_tab[i] = sreg&0x1FF;
		if (((sreg >> 4) ^ sreg) & 1) sreg |= 0x200;
		sreg >>= 1;
		//printf("%d %.3X \n", i, scram_tab[i]);
	}
}
// Scramble
uint8_t tx_scramble_walsh(uint8_t in) {
	uint8_t s;
	s = (in + w_tab[w_count]) % 8;
	w_count = (w_count + 3) % SCRAM_SEQ_N;
	return s;
}

// Scramble one PSK symbol number: add the current scrambler value modulo 8, then advance.
uint8_t tx_scramble_psk(uint8_t in) {
	uint8_t s;
    s = (in + (scram_tab[s_count] & 0x7)) % 8;
	s_count = (s_count + 3) % SCRAM_SEQ_N;
	return s;
}

// Scramble one 16QAM symbol number: XOR with the scrambler value, then advance.
uint8_t tx_scramble_16qam(uint8_t in) {
	uint8_t s;
	s = (in ^ (scram_tab[s_count] & 0x0F))&0x0F;
    s_count = (s_count + 4) % SCRAM_SEQ_N;
	return s;
}

// Scramble one 32QAM symbol number: XOR with the scrambler value, then advance.
uint8_t tx_scramble_32qam(uint8_t in) {
	uint8_t s;
	s = (in ^ (scram_tab[s_count] & 0x1F)) & 0x1F;
	s_count = (s_count + 5) % SCRAM_SEQ_N;
	return s;
}

// Scramble one 64QAM symbol number: XOR with the scrambler value, then advance.
uint8_t tx_scramble_64qam(uint8_t in) {
	uint8_t s;
    s = (in ^ (scram_tab[s_count] & 0x3F)) & 0x3F;
	s_count = (s_count + 6) % SCRAM_SEQ_N;
	return s;
}

// Scramble one 256QAM symbol number: XOR with the scrambler value, then advance.
uint8_t tx_scramble_256qam(uint8_t in) {
	uint8_t s;
	s = (in ^ (scram_tab[s_count] & 0xFF)) & 0xFF;
	s_count = (s_count + 8) % SCRAM_SEQ_N;
	return s;
}
// Read-only view of the Walsh scrambler for the receiver; it must step in the
// same 3-per-chip order the transmitter uses.
uint8_t walsh_pn(int count) { return w_tab[count % 2048]; }

// Reset both scramblers to their start-of-frame state.
void tx_scrambler_reset(void) {
	s_count = 0;
	w_count = 0;
}

// Build the scrambler tables once, before the first transmission.
void tx_scrambler_init(void) {
	build_scram_tab();
	build_w_tab();
}