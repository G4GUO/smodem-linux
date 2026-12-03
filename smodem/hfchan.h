// hfchan.h : HF channel simulator for receiver testing.
//
// Implements the two-path Watterson model of ITU-R F.1487 (two independently fading
// paths of equal mean power with Gaussian Doppler spectra) and the static multipath
// profiles of MIL-STD-188-110D Table D-LXV.  It is a test/validation aid: the modem
// itself never uses it.
#pragma once
#include "mdefs.h"

#define HFCHAN_MAX_PATHS 4

typedef struct {
	int    n_paths;
	double delay_ms[HFCHAN_MAX_PATHS]; // differential delay of each path
	double gain_db[HFCHAN_MAX_PATHS];  // mean power of each path
	double doppler_hz;                 // 2-sigma Gaussian Doppler spread
	double offset_hz;                  // carrier frequency offset
} HfChan;

// Fill *c from a profile name: "awgn" (single static path), "quiet", "moderate",
// "poor"/"disturbed" (F.1487 mid-latitude), "nvis" (7 ms), "static3"/"static48"
// (Table D-LXV worst cases).  Returns true on success.
bool hfchan_profile(const char *name, HfChan *c);

// Apply the channel in place.  fs is the sample rate of x.  Returns the linear scale
// factor the caller must apply to any noise variance it adds afterwards (1.0 unless the
// signal had to be scaled to stay inside the caller's numeric range, which this
// function does not do: it works in fcmplx and leaves scaling to the caller).
void hfchan_apply(fcmplx *x, int n, double fs, const HfChan &c, unsigned seed,
                  double *out_peak = 0);
