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