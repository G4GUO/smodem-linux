// rrc.h : the transmit root-raised-cosine filter, at any number of samples per symbol.
//
// It used to be a two-phase filter with the phases written out by hand, which tied the
// transmitter to two samples per symbol and to a power-of-two interpolation chain after
// it.  The filter is now built with as many phases as the caller asks for, so the
// transmitter can hand the halfband chain the rate it needs: five samples per symbol
// from 2400 baud is 12 kHz, and two halfband stages take that to 48 kHz exactly.
//
// The filter is a polyphase decomposition of a zero-stuffed FIR: with SPS phases and
// SPAN symbols of history, phase p uses taps p, p+SPS, p+2*SPS ... one per symbol.
#ifndef RRC_H
#define RRC_H

#include "mdefs.h"          // fcmplx

#define RRC_SPS_MAX 20      // RRC-only rate plans need up to 20 phases
#define RRC_SPAN    35      // symbols in the impulse response

// Rebuild for sps samples per symbol (1..RRC_SPS_MAX).  Calls with the sps already in
// use are ignored, so this is safe to call from configuration code.
void rrc_set_sps(int sps);

// Clear the symbol history, for a clean start of a transmission.
void rrc_reset(void);

// Push one symbol; out receives rrc_sps() samples, oldest first.
void rrc_push(fcmplx s, fcmplx *out);

int  rrc_sps(void);

// The same unit-energy SRRC the transmitter uses, for a matched filter.
void rrc_design(FLT *h, int sps);
int  rrc_shape_taps(int sps);

// Emit the pulse tail at the end of a transmission.
int  rrc_flush(fcmplx *out, int max);

#endif
