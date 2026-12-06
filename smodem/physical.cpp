// LEGACY INTERFACE -- the original physical-layer setters.
//
// Symbol rate, sub-carrier offset and RF frequency.  Still called by transmit.cpp, which is
// why it stays; the shipped receiver takes these from the rate plan and the mode instead.
// See LEGACY.md.
#include "stdafx.h"
#include <stdint.h>
#include <stdio.h>
#include "mdefs.h"

// Legacy physical-layer interface: set the symbol rate.
void phy_symbol_rate(double rate) {
#ifdef __RADIO__
	radioberry_set_tx_rate(rate);
#endif
}

// Legacy physical-layer interface: set the sub-carrier offset.
void phy_offset_freq(int freq) {

}

// Legacy physical-layer interface: set the RF frequency.
void phy_main_freq(uint64_t freq) {

}