// signal_sense.h : phase-coherence detection of a modulated signal in a complex baseband
// stream.
//
// A PSK waveform is constant envelope and a QAM waveform is band-limited in phase, so after
// the receive pulse-shaping filter the step from one sample to the next is small and
// structured: it is the carrier offset plus the (band-limited) modulation.  Noise has no such
// structure -- even band-limited noise, whose phase steps are heavy-tailed.  The fraction of
// sample-to-sample phase steps that fall outside a small window around the block's *median*
// step is therefore a cheap, scale-invariant measure of "a signal is present": low for a
// modulated signal, high for noise.
//
// Properties that make it generally useful:
//   - modulation agnostic: it uses phase only, so PSK and QAM both read as coherent;
//   - scale invariant: no AGC or level calibration, unlike an energy detector;
//   - offset tolerant: the block median removes a carrier offset, so it works before the
//     frequency offset is known;
//   - streaming: feed any number of samples at a time, get one verdict per block;
//   - self contained: no modem globals, no profile, no symbol rate -- just samples.
//
// It says "a signal is present", not "our signal is present": the preamble correlation is the
// layer that establishes that.  For channel access, combine the two: an energy gate for other
// signals, this for coherent ones, the correlator for our own.
//
// Measured range, from `make sensetest` on a synthesised 8PSK stream (20 samples/symbol, RRC
// roll-off 0.35) in 480-sample blocks: noise alone reads 0.87 incoherent with no false alarm;
// the signal reads 0.53 at 5 dB Es/N0, 0.31 at 10 dB, 0.15 at 15 dB and 0.10 at 20 dB.  With
// the defaults below the detection edge is about 2-3 dB Es/N0; lowering busy_incoherent
// towards 0.80 reaches 0 dB at the cost of false alarms on heavy-tailed noise.  It is a
// squelch, not a demodulator -- the preamble correlation works far below this.
//
// Cost: one atan2 per sample (about 2-4 % of one core at 48 kSa/s on a modern x86, less on a
// stream that has already been decimated).  The implementation comment in the .cpp describes
// the cos()-based variant that avoids the atan2 if that ever matters.
#ifndef SIGNAL_SENSE_H
#define SIGNAL_SENSE_H

#include "mdefs.h"

struct SignalSenseConfig {
	// Samples per decision block.  Short enough to react before a burst's first symbols are
	// lost on the following blocks, long enough to average the statistic: 2-10 ms is a good
	// range, 10 ms at 48 kSa/s being the default.
	int    block_samples = 480;
	// A phase step further than this from the block median counts as incoherent.  Must be
	// above the signal's own per-sample phase change; 0.4 rad suits a few-kilohertz waveform
	// at 20+ samples per symbol.
	float  step_rad = 0.4f;
	// Incoherent fraction at or below which the block is called busy (a coherent signal).
	float  busy_incoherent = 0.60f;
	// Incoherent fraction at or above which the block counts as quiet.  Between the two the
	// decision holds for `hold_blocks` more blocks, which suppresses chatter at the threshold.
	float  quiet_incoherent = 0.72f;
	// Blocks the busy decision survives after a block that was not clearly coherent.
	int    hold_blocks = 2;
};

// Verdict of one completed block.
struct SignalSenseResult {
	bool  busy = false;             // hysteresis decision
	float incoherent = 1.0f;        // fraction of phase steps outside the window
	float median_step_rad = 0.0f;   // block median phase step (the residual carrier offset)
};

class SignalSense {
public:
	explicit SignalSense(const SignalSenseConfig &cfg = SignalSenseConfig());

	// Validate and adopt a configuration.  False when a field is out of range; the previous
	// configuration then stays in force.
	bool configure(const SignalSenseConfig &cfg);
	const SignalSenseConfig &config() const { return m_cfg; }

	// Back to the initial state: no history, not busy, counters cleared.
	void reset();

	// Feed n complex baseband samples at the configured rate.  Returns true when at least one
	// block completed (the result of the last one is then available).
	bool push(const fcmplx *x, int n);

	const SignalSenseResult &result() const { return m_result; }
	bool  busy() const { return m_result.busy; }
	// Blocks completed and blocks called busy since the last reset.
	long  blocks() const { return m_blocks; }
	long  busy_blocks() const { return m_busy_blocks; }

private:
	void finish_block();
	SignalSenseConfig m_cfg;
	SignalSenseResult m_result;
	fcmplx m_prev = {0.0f, 0.0f};
	bool   m_have_prev = false;
	std::vector<float> m_steps;      // phase steps of the block being collected
	int    m_hold = 0;
	long   m_blocks = 0;
	long   m_busy_blocks = 0;
};

// One-shot analysis of a finished buffer, for offline work and tests: the incoherent
// fraction and the median step.  Returns busy = incoherent <= busy_incoherent.
SignalSenseResult signal_sense_measure(const fcmplx *x, int n, float step_rad = 0.4f,
                                       float busy_incoherent = 0.60f);

#endif
