#include "stdafx.h"
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <vector>
#include "mdefs.h"
#include "tables.h"
#include "resample.h"
#include "rrc.h"
#include "rate_plan.h"
#include "hfchan.h"
extern uint16_t scram_tab[SCRAM_SEQ_N];

static std::vector<scmplx> g_tx;
static std::vector<fcmplx> g_sym;

// Transmitter symbol hook: collect the transmitted symbols for the oracle.
static void symhook(fcmplx s) { g_sym.push_back(s); }

// Transmitter sample hook: collect the burst's samples for the loopback.
static void txhook(const scmplx *s, int n) { g_tx.insert(g_tx.end(), s, s + n); }
static std::vector<fcmplx> g_rx2;

// Receive front-end hook: collect the demodulator-rate symbol stream.
static void rxhook(fcmplx s) { g_rx2.push_back(s); }
static std::vector<uint8_t> g_out;
static std::vector<fcmplx> g_z;

// Equaliser output hook: collect the equalised symbols for the EVM check.
static void zhook(fcmplx z) { g_z.push_back(z); }
static long g_data_start = 0, g_frames = 0, g_K = 0, g_U = 0;

// Oracle symbol at frame f, symbol u: the transmitted symbol, for the EVM diagnostic.
static fcmplx oracle_hook(int f, int u)
{
	long si = g_data_start + (long)f * (g_K + g_U) + g_K + u;
	if (si < 0 || si >= (long)g_sym.size()) return fcmplx{0, 0};
	return g_sym[(size_t)si];
}

// Decoder output hook: keep the last decoded block.
static void outhook(const uint8_t *b, int n) { g_out.assign(b, b + n); }


static uint32_t rng = 0x13579bdfu;

// Deterministic pseudo-random number: the seed is fixed so a failure reproduces.
static uint32_t rnd(void) { rng = rng * 1664525u + 1013904223u; return rng; }

// ---- AWGN / BER harness -------------------------------------------------
static double   g_ebn0_db = -1.0;      // used only when g_noise is set
static bool     g_noise    = false;    // SAMPLE_EBN0 given at all
static int      g_trials = 1;
static uint32_t g_nseed = 0x9e3779b9u;

// Apply SAMPLE_CHAN to a floating-point complex stream (no range limit).  Returns 1.0:
// the caller only needs a scale when it has to fit the stream into int16.
static double chan_apply_float(std::vector<fcmplx> &v, double fs, bool verbose)
{
	const char *cn = getenv("SAMPLE_CHAN");
	if (!cn || !*cn) return 1.0;
	HfChan hc;
	if (!hfchan_profile(cn, &hc)) {
		printf("  unknown SAMPLE_CHAN '%s'\n", cn);
		return 1.0;
	}
	// SAMPLE_CFO: a carrier offset in Hz, like two free-running radios have.
	if (getenv("SAMPLE_CFO")) hc.offset_hz = atof(getenv("SAMPLE_CFO"));
	// Diagnostic: force the second path's delay, to separate fractional-delay effects.
	if (getenv("SAMPLE_DELAY_MS") && hc.n_paths > 1)
		hc.delay_ms[1] = atof(getenv("SAMPLE_DELAY_MS"));
	if (getenv("SAMPLE_DOPPLER_HZ")) hc.doppler_hz = atof(getenv("SAMPLE_DOPPLER_HZ"));
	if (hc.n_paths <= 1 && hc.doppler_hz <= 0 && hc.offset_hz == 0) return 1.0;
	// Vary the channel realisation with the trial seed so a BER run averages over
	// fading realisations, not just noise.  SAMPLE_CHAN_SEED pins it.
	unsigned seed = (unsigned)(g_nseed * 2654435761u);
	if (getenv("SAMPLE_CHAN_SEED")) seed = (unsigned)atoi(getenv("SAMPLE_CHAN_SEED"));
	double peak = 0;
	hfchan_apply(v.data(), (int)v.size(), fs, hc, seed, &peak);
	if (verbose)
		printf("  chan %s: paths=%d delay=%.2f ms doppler=%.2f Hz peak=%.0f fs=%.0f\n",
		       cn, hc.n_paths, hc.delay_ms[1], hc.doppler_hz, peak, fs);
	return 1.0;
}
static int      g_last_err = 0;
static bool     g_last_decoded = false;
static std::vector<uint8_t> g_coded;   // transmitted interleaved coded bits
static int      g_raw_bits = 0, g_raw_err = 0;

// Uniform random number in [0,1), for the test noise.
static double urand(void)
{
	g_nseed = g_nseed * 1664525u + 1013904223u;
	return ((double)((g_nseed >> 8) & 0xFFFFFFu) + 1.0) / 16777217.0;
}

// Unit-variance Gaussian sample, for the test noise.
static double gauss(void)
{
	double u1 = urand(), u2 = urand();
	return sqrt(-2.0 * log(u1)) * cos(2.0 * M_PI * u2);
}

// Average symbol energy of the constellation the mode uses.
static double constellation_energy(int wn)
{
	const fcmplx *map = symbol_map_8psk;
	int m = 8;
	switch (mode[wn]) {
	case M_16QAM:  map = symbol_map_16qam;  m = 16;  break;
	case M_32QAM:  map = symbol_map_32qam;  m = 32;  break;
	case M_64QAM:  map = symbol_map_64qam;  m = 64;  break;
	case M_256QAM: map = symbol_map_256qam; m = 256; break;
	default: break;
	}
	double e = 0;
	for (int i = 0; i < m; i++) e += map[i].re * map[i].re + map[i].im * map[i].im;
	return e / m;
}

// Count hard-decision errors on the demodulated coded bits (before Viterbi).
static void llr_hook(const FLT *llr, int len)
{
	for (int i = 0; i < len && i < (int)g_coded.size(); i++) {
		g_raw_bits++;
		if ((llr[i] > 0) != (g_coded[(size_t)i] != 0))
			g_raw_err++;
	}
}

// Run one profile through transmit-chain, optional channel and noise, receiver and FEC, and
// return whether the payload came back exactly.  Records the bit error counts the trial loop
// aggregates.
static bool run(int bw, int wn, int ilen, int ck, bool verbose)
{
	MConfig cfg{};
	cfg.bw = (Bw)bw; cfg.wn = (Wn)wn; cfg.ilen = (Ilen)ilen; cfg.ck = (Ck)ck;
	cfg.n = 0; cfg.m = 1;   // no TLC, one super-frame (single-symbol Fixed)
	g_sym.clear();
	if (getenv("SAMPLE_M")) cfg.m = atoi(getenv("SAMPLE_M"));
	if (!modem_verify_params(cfg)) return false;
	// Default: the modem-interface loopback (shaped waveform at two samples per
	// symbol, receiver matched filter, synchroniser, decoder).  SAMPLE_FULLCHAIN=1
	// selects the radio-rate chain instead (still under development).
	const char *fc = getenv("SAMPLE_FULLCHAIN");
	const bool symrate = !(fc && strcmp(fc, "1") == 0);
	if (symrate) setenv("SMODEM_TX_2SPS", "1", 1);
	if (getenv("SAMPLE_NOOFFSET") || symrate) sr_off[bw][1] = 0;


	tx_conv_init();
	tx_scrambler_init();
	tx_init();
	tx_config(cfg);
	rx_config(cfg);
	modem_set_tx_params(cfg);
	appd_rx_init(cfg);
	// The default interface loopback is two samples per symbol; the full radio-rate
	// chain (and its diagnostic matched path) determine the raster below.
	appd_rx_set_sps(2);

	const int n = iinfo[bw][wn][ilen].n_in_bits;
	if (n % 8 != 0) { if (verbose) printf("  n not whole bytes\n"); return false; }
	std::vector<uint8_t> payload((size_t)n / 8);
	for (size_t i = 0; i < payload.size(); i++) payload[i] = (uint8_t)(rnd() >> 24);

	g_tx.clear(); g_rx2.clear(); g_out.clear(); g_sym.clear();
	tx_symbol_hook = symhook;
	tx_sample_hook = txhook;
	tx_dsp_bypass = 0;
	tx_preamble();
	tx_data_reset();
	tx_data(payload.data(), (int)payload.size());
	tx_flush();
	tx_sample_hook = 0;
	tx_symbol_hook = 0;

	{
		const int coded_depth = iinfo[bw][wn][ilen].n_bits;
		g_coded.resize((size_t)coded_depth);
		for (int i = 0; i < coded_depth; i++)
			g_coded[(size_t)i] = tx_interleave_data(i);
	}

	if (symrate && verbose && g_sym.size() > 400) {
		// Compare the streaming shaper with the reference's offline zero-stuffed shape.
		const int sps = 2, taps = rrc_shape_taps(sps), d = (taps - 1) / 2;
		std::vector<FLT> h((size_t)taps);
		rrc_design(h.data(), sps);
		const size_t n = g_sym.size() * (size_t)sps + (size_t)d;
		std::vector<fcmplx> y(n, {0.0f, 0.0f});
		for (size_t m = 0; m < n; m++) {
			float ar = 0, ai = 0;
			for (int j = 0; j < taps; j++) {
				if (m < (size_t)j) continue;
				size_t k = m - (size_t)j;
				if (k % (size_t)sps) continue;
				size_t si = k / (size_t)sps;
				if (si >= g_sym.size()) continue;
				ar += h[j] * g_sym[si].re;
				ai += h[j] * g_sym[si].im;
			}
			y[m].re = ar;
			y[m].im = ai;
		}
		const float sg = 1.0f / h[(size_t)d];
		double num = 0, ea = 0, eb = 0, maxabs = 0;
		size_t cnt = g_tx.size() < n ? g_tx.size() : n;
		for (size_t i = 0; i < cnt; i++) {
			float ar = (float)g_tx[i].re, ai = (float)g_tx[i].im;
			float br = y[i].re * sg, bi = y[i].im * sg;
			num += (double)ar * br + (double)ai * bi;
			ea += (double)ar * ar + (double)ai * ai;
			eb += (double)br * br + (double)bi * bi;
			float dr = ar - br, di = ai - bi;
			float a = sqrtf(dr * dr + di * di);
			if (a > maxabs) maxabs = a;
		}
		double corr = (ea > 0 && eb > 0) ? num / sqrt(ea * eb) : 0;
		printf("  streaming vs offline shape: corr %.6f maxabs %.1f\n", corr, maxabs);
		printf("  gtx:"); for (int i = 0; i < 10; i++) printf(" %.3f", (float)g_tx[i].re / 32767.0f); printf("\n");
		printf("  off:"); for (int i = 0; i < 10; i++) printf(" %.3f", y[i].re * sg); printf("\n");
		printf("  gsym:"); for (int i = 0; i < 6; i++) printf(" %.2f,%.2f", g_sym[i].re, g_sym[i].im); printf("\n");
		for (size_t i = 0; i < cnt; i++) {
			float ar = (float)g_tx[i].re / 32767.0f;
			float br = y[i].re * sg;
			if (fabsf(ar - br) > 0.05f) {
				printf("  first shape diff at %zu: gtx %.4f off %.4f\n", i, ar, br);
				for (size_t k = (i > 4 ? i - 4 : 0); k < i + 4 && k < cnt; k++)
					printf("    %zu gtx %.4f off %.4f\n", k, (float)g_tx[k].re / 32767.0f, y[k].re * sg);
				break;
			}
		}
	}

	std::vector<scmplx> rx;
	double chan_scale = 1.0;
	if (symrate) {
		// The transmitter already produced two samples per symbol at the modem
		// interface; hand those straight to the receiver.
		// Matched RRC at two samples per symbol: the transmitter's RRC is a
		// root, so the receiver needs the other root to make a raised cosine.
		const int RCN = rrc_shape_taps(2);
		std::vector<FLT> h((size_t)RCN);
		rrc_design(h.data(), 2);
		g_rx2.clear();
		g_rx2.reserve(g_tx.size());
		for (size_t n = 0; n < g_tx.size(); n++) {
			float ar = 0, ai = 0;
			size_t jmax = n + 1 < (size_t)RCN ? n + 1 : (size_t)RCN;
			for (size_t j = 0; j < jmax; j++) {
				ar += h[j] * (float)g_tx[n - j].re;
				ai += h[j] * (float)g_tx[n - j].im;
			}
			fcmplx r;
			r.re = ar;
			r.im = ai;
			g_rx2.push_back(r);
		}
		chan_apply_float(g_rx2, 2.0 * sr_off[bw][0], verbose);
	} else {
	// The rate plan makes the transmitter's halfband-output rate equal to the
	// receiver's front-end rate; only resample when they actually differ.
	if (tx_get_rate() == rx_get_rate()) {
		rx.assign(g_tx.begin(), g_tx.end());
	} else {
		Resampler rs;
		rs.setup(tx_get_rate(), rx_get_rate());
		rx.reserve((size_t)g_tx.size() * 3);
		for (size_t i = 0; i < g_tx.size(); i += 1024) {
			int take = (int)((g_tx.size() - i) < 1024 ? (g_tx.size() - i) : 1024);
			std::vector<short> in((size_t)take * 2);
			memcpy(in.data(), &g_tx[i], (size_t)take * sizeof(scmplx));
			std::vector<short> outbuf((size_t)rs.max_out(take) * 2);
			int got = rs.push_int16(in.data(), take, outbuf.data());
			for (int k = 0; k < got; k++) {
				scmplx s;
				s.re = outbuf[2 * k];
				s.im = outbuf[2 * k + 1];
				rx.push_back(s);
			}
		}
	}

	// Optional HF channel between the transmitter and the receiver.  The channel runs
	// at the receiver front-end rate, before the matched filter, so the receiver sees
	// the same distorted waveform it would get from the radio.
	{
		const char *cn = getenv("SAMPLE_CHAN");
		if (cn && *cn) {
			HfChan hc;
			if (!hfchan_profile(cn, &hc)) {
				printf("  unknown SAMPLE_CHAN '%s'\n", cn);
				return false;
			}
			if (getenv("SAMPLE_CFO")) hc.offset_hz = atof(getenv("SAMPLE_CFO"));
			if (getenv("SAMPLE_DELAY_MS") && hc.n_paths > 1)
				hc.delay_ms[1] = atof(getenv("SAMPLE_DELAY_MS"));
			if (getenv("SAMPLE_DOPPLER_HZ")) hc.doppler_hz = atof(getenv("SAMPLE_DOPPLER_HZ"));
			if (hc.n_paths > 1 || hc.doppler_hz > 0 || hc.offset_hz != 0) {
				unsigned seed = 1;
				if (getenv("SAMPLE_CHAN_SEED")) seed = (unsigned)atoi(getenv("SAMPLE_CHAN_SEED"));
				std::vector<fcmplx> cbuf(rx.size());
				for (size_t i = 0; i < rx.size(); i++) {
					cbuf[i].re = (float)rx[i].re;
					cbuf[i].im = (float)rx[i].im;
				}
				double peak = 0;
				hfchan_apply(cbuf.data(), (int)cbuf.size(), (double)rx_get_rate(), hc, seed, &peak);
				if (peak > 30000.0) chan_scale = 30000.0 / peak;
				for (size_t i = 0; i < rx.size(); i++) {
					double re = cbuf[i].re * chan_scale;
					double im = cbuf[i].im * chan_scale;
					rx[i].re = (short)lrint(re);
					rx[i].im = (short)lrint(im);
				}
				if (verbose)
					printf("  chan %s: paths=%d delay=%.2f ms doppler=%.2f Hz peak=%.0f scale=%.3f\n",
					       cn, hc.n_paths, hc.delay_ms[1], hc.doppler_hz, peak, chan_scale);
			}
		}
	}

	// Flush the receive filters: the last symbols of the burst are still inside
	// the resampler and matched filter when the transmit stream ends.
	for (int i = 0; i < 4096; i++) {
		scmplx z = {0, 0};
		rx.push_back(z);
	}

	if (getenv("SAMPLE_MATCHED")) {
		// Diagnostic path: matched RRC at the input rate, then decimate to two
		// samples per symbol.  This separates the transmitter waveform from the
		// receiver's decimate-then-RRC chain.
		const int baud = sr_off[bw][0];
		const int sps = rx_get_rate() / baud;
		const int ntaps = 35 * sps + 1;
		std::vector<FLT> h((size_t)ntaps);
		build_rrc_filter(h.data(), 0.35f, ntaps, sps);
		window_filter(h.data(), ntaps);
		set_filter_gain(h.data(), 0.99f, ntaps);
		std::vector<fcmplx> y(rx.size());
		for (size_t n = 0; n < rx.size(); n++) {
			float ar = 0, ai = 0;
			size_t jmax = n + 1 < (size_t)ntaps ? n + 1 : (size_t)ntaps;
			for (size_t j = 0; j < jmax; j++) {
				ar += h[j] * (float)rx[n - j].re;
				ai += h[j] * (float)rx[n - j].im;
			}
			y[n].re = ar;
			y[n].im = ai;
		}
		const int L = winpre[bw];
		std::vector<fcmplx> ref((size_t)L);
		for (int i = 0; i < L; i++)
			ref[(size_t)i] = symbol_map_8psk[(dibit_walsh[3][i % 4] + fixedPN[i % 256]) % 8];
		float best = 0;
		int bestp = -1, bestph = 0;
		int limit = (int)y.size() - sps * L - 1;
		if (limit > 4000) limit = 4000;
		for (int p = 0; p < limit; p++) {
			for (int ph = 0; ph < sps; ph += sps / 2) {
				float ar = 0, ai = 0, en = 0;
				for (int i = 0; i < L; i++) {
					const fcmplx &r = y[(size_t)(p + ph + i * sps)];
					const fcmplx &e = ref[(size_t)i];
					ar += r.re * e.re + r.im * e.im;
					ai += r.im * e.re - r.re * e.im;
					en += r.re * r.re + r.im * r.im;
				}
				float norm = en > 0 ? sqrtf(ar * ar + ai * ai) / sqrtf(en * (float)L) : 0;
				if (norm > best) { best = norm; bestp = p; bestph = ph; }
			}
		}
		if (verbose) printf("  matched sync best=%.4f p=%d ph=%d sps=%d\n", best, bestp, bestph, sps);
		if (bestp < 0) return false;
		g_rx2.clear();
		for (int k = 0; ; k++) {
			int idx = bestp + bestph + (sps / 2) * k;
			if (idx >= (int)y.size()) break;
			g_rx2.push_back(y[(size_t)idx]);
		}
	} else {
		// Run the receiver's own decimation and matched filter, capturing the
		// two-samples-per-symbol stream.
		rx_stage2_hook = rxhook;
		for (size_t i = 0; i < rx.size(); i += R_SAMPLES) {
			scmplx buf[R_SAMPLES];
			memset(buf, 0, sizeof(buf));
			int take = (int)((rx.size() - i) < R_SAMPLES ? (rx.size() - i) : R_SAMPLES);
			memcpy(buf, &rx[i], (size_t)take * sizeof(scmplx));
			rx_pre_samples(buf, R_SAMPLES);
		}
		rx_stage2_hook = 0;
	}
	} // !symrate

	if (verbose) printf("  tx=%zu radio=%zu rx2=%zu\n", g_tx.size(), rx.size(), g_rx2.size());
	if (g_rx2.size() < 200) { if (verbose) printf("  only %zu rx samples\n", g_rx2.size()); return false; }

	if (verbose && g_sym.size() > 700) {
		printf("  tx symbols 685..695:");
		for (int i = 685; i < 696; i++) {
			int bi = 0; float bd = 1e30f;
			for (int k = 0; k < 8; k++) {
				float dr = g_sym[i].re - symbol_map_8psk[k].re;
				float di = g_sym[i].im - symbol_map_8psk[k].im;
				float d = dr*dr + di*di;
				if (d < bd) { bd = d; bi = k; }
			}
			printf(" %d", bi);
		}
		printf("\n");
		printf("  tx symbols 680..690:");
		for (int i = 680; i < 691; i++) {
			int bi = 0; float bd = 1e30f;
			for (int k = 0; k < 8; k++) {
				float dr = g_sym[i].re - symbol_map_8psk[k].re;
				float di = g_sym[i].im - symbol_map_8psk[k].im;
				float d = dr*dr + di*di;
				if (d < bd) { bd = d; bi = k; }
			}
			printf(" %d", bi);
		}
		printf("\n");
	}
	if (verbose && g_sym.size() > 380) {
		printf("  tx symbols 368..373:");
		for (int i = 0; i < 6; i++) {
			int bi = 0; float bd = 1e30f;
			for (int k = 0; k < 8; k++) {
				float dr = g_sym[368+i].re - symbol_map_8psk[k].re;
				float di = g_sym[368+i].im - symbol_map_8psk[k].im;
				float d = dr*dr + di*di;
				if (d < bd) { bd = d; bi = k; }
			}
			printf(" %d", bi);
		}
		printf("\n");
	}
	g_last_err = 0;
	g_last_decoded = false;
	g_raw_bits = 0;
	g_raw_err = 0;

	if (g_noise) {
		// Calibration: the transmitted symbol energy at the matched-filter output is
		// (0.5/peak)^2 * Esym (the shaper emits 0.5/peak, the matched filter is unit
		// energy).  For a code rate R and m bits per symbol,
		// Es/N0 = Eb/N0 * R * m, and complex noise of variance sigma^2 per real
		// dimension gives Es/N0 = Es / (2 sigma^2).
		const int coded_depth = iinfo[bw][wn][ilen].n_bits;
		const double R = (double)n / (double)coded_depth;
		double m, Esym;
		if (wn == WN_0) {
			// W0 transmits nbits (2 or 4) data bits per Walsh symbol of
			// nchips 8PSK chips; the noise is added to the chips.
			const int nbits = (bw >= BW_30) ? 4 : 2;
			const int nchips = (bw >= BW_30) ? 64 : 32;
			m = (double)nbits / (double)nchips;
			Esym = 1.0;
		} else {
			m = (double)symsz[wn];
			Esym = constellation_energy(wn);
		}
		const double EsN0 = pow(10.0, g_ebn0_db / 10.0) * R * m;
		const int taps = rrc_shape_taps(2);
		std::vector<FLT> h((size_t)taps);
		rrc_design(h.data(), 2);
		const double peak = h[(size_t)((taps - 1) / 2)];
		// tx_offset() scales the shaped samples by 0x7FFF before they are stored as
		// scmplx, so the matched-filter stream carries the same 32767 factor.
		const double G = (0.5 / peak) * 32767.0;
		double sigma = chan_scale * sqrt(G * G * Esym / (2.0 * EsN0));
		if (getenv("SAMPLE_FULLCHAIN")) {
			// The full-rate chain has its own amplitude scale (the resampler and
			// matched filter change it), so calibrate from the measured signal RMS
			// instead of the transmitter-side constant.
			double pw = 0;
			for (const fcmplx &q : g_rx2) pw += (double)q.re * q.re + (double)q.im * q.im;
			double rms = g_rx2.empty() ? 0.0 : sqrt(pw / (double)g_rx2.size());
			sigma = rms / sqrt(2.0 * EsN0);
		}
		if (getenv("BER_DEBUG")) {
			double pw = 0;
			for (const fcmplx &q : g_rx2) pw += (double)q.re * q.re + (double)q.im * q.im;
			const double rms = g_rx2.empty() ? 0.0 : sqrt(pw / (double)g_rx2.size());
			printf("noise db=%.2f R=%.4f m=%.1f EsN0=%.4f Esym=%.3f G=%.3f sigma=%.4f "
			       "rx2=%zu rms=%.1f rms/sigma=%.1f\n",
			       g_ebn0_db, R, m, EsN0, Esym, G, sigma, g_rx2.size(), rms,
			       sigma > 0 ? rms / sigma : 0.0);
		}
		for (fcmplx &s : g_rx2) {
			s.re += (float)(gauss() * sigma);
			s.im += (float)(gauss() * sigma);
		}
	}

	if (!symrate && !getenv("SAMPLE_MATCHED")) {
		RatePlan rp;
		if (rate_plan_for((Bw)bw, rp)) appd_rx_set_sps(rp.rx_rrc_sps);
	}
	{
		const Iinfo &ii0 = iinfo[bw][wn][ilen];
		g_frames = ii0.n_frames; g_K = ksym[bw][wn]; g_U = usym[bw][wn];
		g_data_start = (long)g_sym.size() - g_frames * (g_K + g_U);
	}
	appd_oracle_hook = oracle_hook;
	appd_llr_hook = llr_hook;
	appd_z_hook = zhook;
	g_z.clear();
	modem_set_output_hook(outhook);
	MConfig parsed;
	int bo = 0;
	bool ok = appd_rx_process(g_rx2.data(), (int)g_rx2.size(), parsed, bo);
	appd_llr_hook = 0;
	appd_z_hook = 0;
	appd_oracle_hook = 0;
	modem_set_output_hook(0);
	g_last_decoded = ok;
	if (!ok) { if (verbose) printf("  receiver did not synchronise/decode\n"); return false; }

	if ((int)g_out.size() != n) {
		g_last_decoded = false;
		if (verbose) printf("  decoded %zu bits, expected %d\n", g_out.size(), n);
		return false;
	}
	int errors = 0, first = -1;
	for (int i = 0; i < n; i++) {
		uint8_t want = (payload[(size_t)i / 8] >> (7 - (i % 8))) & 1;
		if (g_out[(size_t)i] != want) { errors++; if (first < 0) first = i; }
	}
	g_last_err = errors;
	if (getenv("SAMPLE_ZVERR") && !g_z.empty()) {
		// Compare the equalised data symbols with the transmitted ones.
		const Iinfo &ii = iinfo[bw][wn][ilen];
		const int frames = ii.n_frames, Kc = ksym[bw][wn], Uc = usym[bw][wn];
		long total = (long)frames * Uc;
		if ((long)g_z.size() != total) {
			printf("  z count %zu vs %ld\n", g_z.size(), total);
		} else {
			long data_start = (long)g_sym.size() - (long)frames * (Kc + Uc);
			const fcmplx *map = symbol_map_8psk;
			int mn = 8;
			switch (mode[wn]) {
			case M_16QAM: map = symbol_map_16qam; mn = 16; break;
			case M_32QAM: map = symbol_map_32qam; mn = 32; break;
			case M_64QAM: map = symbol_map_64qam; mn = 64; break;
			case M_256QAM: map = symbol_map_256qam; mn = 256; break;
			default: break;
			}
			const bool qam_mode = (mode[wn] == M_16QAM || mode[wn] == M_32QAM ||
			                       mode[wn] == M_64QAM || mode[wn] == M_256QAM);
			std::vector<int> pn_seq((size_t)total);
			{
				int sc = 0;
				const int mk = (1 << symsz[wn]) - 1;
				for (long i = 0; i < total; i++) {
					if (i % Uc == 0) sc = 0;      // the receiver resets per frame
					pn_seq[(size_t)i] = qam_mode ? (scram_tab[sc] & mk) : (scram_tab[sc] & 7);
					sc = (sc + (qam_mode ? symsz[wn] : 3)) % SCRAM_SEQ_N;
				}
			}
			long bad = 0;
			printf("  zser:");
			for (int f = 0; f < frames; f++) {
				long fb = 0;
				for (int u = 0; u < Uc; u++) {
					long zi = (long)f * Uc + u;
					long si = data_start + (long)f * (Kc + Uc) + Kc + u;
					if (si < 0 || si >= (long)g_sym.size()) continue;
					fcmplx z = g_z[(size_t)zi];
					fcmplx ref = g_sym[(size_t)si];
					// Compare against the *valid* transmitted set: the mode's points
					// rotated by this symbol's scrambler offset.  Comparing against all
					// eight 8PSK points would count a 45-degree phase rotation as a
					// symbol error even when the BPSK/QPSK decision is correct.
					int pn = pn_seq[(size_t)((long)f * Uc + u)];
					int za = 0, ra = 0;
					float zd = 1e30f, rd = 1e30f;
					if (qam_mode) {
						for (int k = 0; k < mn; k++) {
							float dr = z.re - map[k].re, di = z.im - map[k].im;
							float d = dr * dr + di * di;
							if (d < zd) { zd = d; za = k; }
							dr = ref.re - map[k].re; di = ref.im - map[k].im;
							d = dr * dr + di * di;
							if (d < rd) { rd = d; ra = k; }
						}
					} else {
						const uint8_t *tab = trans_8psk;
						if (mode[wn] == M_BPSK) tab = trans_bpsk;
						else if (mode[wn] == M_QPSK) tab = trans_qpsk;
						for (int v = 0; v < mn; v++) {
							int k = (tab[v] + pn) & 7;
							float dr = z.re - symbol_map_8psk[k].re, di = z.im - symbol_map_8psk[k].im;
							float d = dr * dr + di * di;
							if (d < zd) { zd = d; za = k; }
							dr = ref.re - symbol_map_8psk[k].re; di = ref.im - symbol_map_8psk[k].im;
							d = dr * dr + di * di;
							if (d < rd) { rd = d; ra = k; }
						}
					}
					if (za != ra) { bad++; fb++; }
				}
				if (f % 6 == 0) printf(" [%d]%ld", f, fb);
			}
			printf("  total %ld/%ld (gsym %zu, frames %d, K %d, U %d, z %zu)\n",
			       bad, total, g_sym.size(), frames, Kc, Uc, g_z.size());
			{
				int bestoff = 0; double bestrate = -1;
				for (int off = -40; off <= 40; off++) {
					long ok = 0, n2 = 0;
					for (int i = 0; i < 300; i++) {
						long si2 = data_start + Kc + i + off;
						if (si2 < 0 || si2 >= (long)g_sym.size()) continue;
						fcmplx ref = g_sym[(size_t)si2];
						int ra = 0; float rd = 1e30f;
						for (int k = 0; k < 8; k++) {
							float dr = ref.re - symbol_map_8psk[k].re, di = ref.im - symbol_map_8psk[k].im;
							float d = dr*dr + di*di;
							if (d < rd) { rd = d; ra = k; }
						}
						int za = 0; float zd = 1e30f;
						for (int k = 0; k < 8; k++) {
							float dr = g_z[(size_t)i].re - symbol_map_8psk[k].re, di = g_z[(size_t)i].im - symbol_map_8psk[k].im;
							float d = dr*dr + di*di;
							if (d < zd) { zd = d; za = k; }
						}
						n2++; if (za == ra) ok++;
					}
					double rate = n2 ? (double)ok/n2 : 0;
					if (rate > bestrate) { bestrate = rate; bestoff = off; }
				}
				printf("  best offset %d rate %.2f\n", bestoff, bestrate);
			}
			printf("  gsym[320..327]:");
			for (int i = 320; i < 328 && i < (int)g_sym.size(); i++)
				printf(" %.2f,%.2f", g_sym[(size_t)i].re, g_sym[(size_t)i].im);
			printf("\n  gsym[352..359]:");
			for (int i = 352; i < 360 && i < (int)g_sym.size(); i++)
				printf(" %.2f,%.2f", g_sym[(size_t)i].re, g_sym[(size_t)i].im);
			printf("\n");
			printf("  z0..3:");
			for (int i = 0; i < 4; i++) printf(" %.2f,%.2f", g_z[(size_t)i].re, g_z[(size_t)i].im);
			printf("\n  tx0..3:");
			for (int i = 0; i < 4; i++) {
				long si2 = data_start + Kc + i;
				printf(" %.2f,%.2f", g_sym[(size_t)si2].re, g_sym[(size_t)si2].im);
			}
			printf("\n");
		}
	}
	if (errors && verbose)
		printf("  %d/%d bit errors (first %d), parsed wn=%d ilen=%d ck=%d\n",
		       errors, n, first, parsed.wn, parsed.ilen, parsed.ck);
	if (verbose)
		printf("  raw coded-bit errors %d/%d\n", g_raw_err, g_raw_bits);
	return errors == 0;
}

// Test entry point: run the cases this file covers and print PASS or FAIL.
int main(int argc, char **argv)
{
	setbuf(stdout, NULL);
	const bool verbose = argc > 1 && strcmp(argv[1], "-v") == 0;
	const int argi = verbose ? 2 : 1;
	const int only_bw = (argc > argi) ? atoi(argv[argi]) : -1;
	const int only_wn = (argc > argi + 1) ? atoi(argv[argi + 1]) : -1;

	const char *eb = getenv("SAMPLE_EBN0");
	if (eb && *eb) { g_ebn0_db = atof(eb); g_noise = true; }
	const char *tr = getenv("SAMPLE_TRIALS");
	if (tr && *tr) g_trials = atoi(tr);
	if (g_trials < 1) g_trials = 1;
	const char *oi = getenv("SAMPLE_ILEN");
	const int only_ilen = (oi && *oi) ? atoi(oi) : -1;
	const char *oc = getenv("SAMPLE_CK");
	const int only_ck = (oc && *oc) ? atoi(oc) : -1;

	int pass = 0, fail = 0, skip = 0;
	for (int bw = 0; bw < 12; bw++) {
		if (only_bw >= 0 && bw != only_bw) continue;
		for (int wn = 0; wn < 14; wn++) {
			if (only_wn >= 0 && wn != only_wn) continue;
			for (int ilen = 0; ilen < 4; ilen++) {
				if (only_ilen >= 0 && ilen != only_ilen) continue;
				for (int ck = 0; ck < 2; ck++) {
					if (only_ck >= 0 && ck != only_ck) continue;
					const Iinfo &ii = iinfo[bw][wn][ilen];
					if (ii.n_bits <= 0 || ii.n_in_bits <= 0 || istab[bw][wn][ilen] <= 0) { skip++; continue; }
					if (wn == WN_13 && bw != BW_3) { skip++; continue; }
					if (wn == WN_4 && (bw == BW_9 || bw == BW_18)) { skip++; continue; }
					if (g_trials > 1) {
						int blocks = 0, blockerr = 0, badblocks = 0;
						int dbits = 0, derr = 0, rbits = 0, rerr = 0;
						for (int t = 0; t < g_trials; t++) {
							g_nseed = 0x9e3779b9u ^ (uint32_t)(t * 2654435761u)
							        ^ ((uint32_t)bw << 24) ^ ((uint32_t)wn << 16)
							        ^ ((uint32_t)ilen << 8) ^ (uint32_t)ck;
							run(bw, wn, ilen, ck, false);
							blocks++;
							if (g_last_decoded) {
								dbits += ii.n_in_bits;
								derr += g_last_err;
								if (g_last_err > 0) badblocks++;
							} else blockerr++;
							rbits += g_raw_bits;
							rerr += g_raw_err;
						}
						// bler counts bursts the decoder could not decode at all;
						// bad_blocks counts decoded bursts that still contain bit errors.
						// The ARQ layer cares about both, and the second one is what
						// dominates at the fade margin.
						printf("BER bw=%d wn=%d ilen=%d ck=%d EbN0=%.1f N=%d "
						       "blocks=%d bler=%d bad_blocks=%d decoded_bits=%d "
						       "bit_errors=%d ber=%.3e raw_bits=%d raw_errors=%d raw_ber=%.3e\n",
						       bw, wn, ilen, ck, g_ebn0_db, g_trials, blocks, blockerr,
						       badblocks, dbits, derr, dbits ? (double)derr / dbits : 0.0,
						       rbits, rerr, rbits ? (double)rerr / rbits : 0.0);
					} else {
						if (verbose) printf("run bw=%d wn=%d ilen=%d ck=%d\n", bw, wn, ilen, ck);
						if (run(bw, wn, ilen, ck, verbose)) pass++;
						else { fail++; printf("FAIL bw=%d wn=%d ilen=%d ck=%d\n", bw, wn, ilen, ck); }
					}
				}
			}
		}
	}
	printf("sample loopback: %d pass, %d fail, %d skipped\n", pass, fail, skip);
	return fail ? 1 : 0;
}
