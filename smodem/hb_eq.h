// hb_eq.h : equaliser for the transmit+receive halfband cascade.
//
// The halfband interpolator and decimator are a matched pair, but their cascade
// is not exactly flat: the even polyphase taps low-pass the signal and the
// centre taps add a delayed copy.  PSK tolerates the resulting passband
// response; 16/32/64/256-QAM does not.  This designs a short symmetric FIR that
// inverts the cascade's magnitude over the RRC band; folding it into the receive
// RRC makes the end-to-end response the intended raised cosine again.
#ifndef HB_EQ_H
#define HB_EQ_H

#include "mdefs.h"

// e[] receives max_taps (odd) taps at the RRC rate; returns the tap count.
int hb_equalizer(FLT *e, int max_taps, int sps, int hb, FLT rolloff);

#endif
