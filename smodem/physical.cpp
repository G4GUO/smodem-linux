#include "stdafx.h"
#include <stdint.h>
#include <stdio.h>
#include "mdefs.h"

void phy_symbol_rate(double rate) {
#ifdef __RADIO__
	radioberry_set_tx_rate(rate);
#endif
}
void phy_offset_freq(int freq) {

}
void phy_main_freq(uint64_t freq) {

}