#pragma once
#include <stdint.h>
#include "chansim.h"

#define R_SAMPLES 1024
#define T_SAMPLES 1024
// Length of scrambler sequence
#define SCRAM_SEQ_N 511
// Maximum possible number of bits in the interleaver
#define MAX_INTERLEAVE_N 2211840
// comment out to do loop back tests
// The radio front end is compiled in unless the build says otherwise.  On Linux the
// SMODEM_NO_RADIO turns it off for a build with no radio attached.
#if !defined(SMODEM_NO_RADIO)
#define __RADIO__
#endif

#define FLT float

typedef struct{
    FLT re;
    FLT im;
}fcmplx;

typedef struct {
	short re;
	short im;
}scmplx;

typedef enum{ M_WALSH=0,M_BPSK,M_QPSK,M_8PSK,M_16QAM,M_32QAM,M_64QAM,M_256QAM}Mod; 
typedef enum{ WN_0=0, WN_1, WN_2, WN_3,  WN_4,  WN_5,  WN_6,  WN_7,  WN_8,  WN_9,  WN_10, WN_11, WN_12, WN_13}Wn;
typedef enum{ BW_3=0, BW_6, BW_9, BW_12, BW_15, BW_18, BW_21, BW_24, BW_30, BW_36, BW_42, BW_48}Bw;
typedef enum{I_US = 0, I_S, I_M, I_L}Ilen;
typedef enum{ CK_7 = 0, CK_9 }Ck;
typedef enum{CR_9_10, CR_8_9, CR_5_6, CR_4_5, CR_3_4, CR_2_3, CR_4_7, CR_9_16, CR_1_2, CR_2_5, CR_1_3, CR_2_7,
             CR_1_4, CR_1_6, CR_1_8, CR_1_12, CR_1_16}Crate;  

// Interleaver
typedef struct{
  int n_frames;
  int n_bits;
  int n_in_bits;
}Iinfo;
// Puncture
typedef struct{
 int mask_len;
 int k7_pat[2];
 int k9_pat[2];
 int rpts;
}Punc;

typedef struct {
	int n;
	int m;
	Bw bw;
	Wn wn;
	Ilen ilen;
	Ck ck;
}MConfig;

#define cmultReal(a,b) ((a.re*b.re) - (a.im*b.im))
#define cmultImag(a,b) ((a.re*b.im) + (a.im*b.re))

#define cmultRealConj(a,b) ((a.re*b.re) + (a.im*b.im))
#define cmultImagConj(a,b) ((a.im*b.re) - (a.re*b.im))

void k7_encode(uint8_t *inout, int len);
void k9_encode(uint8_t *inout, int len);
void tx_conv(uint8_t *inout, int len);
void tx_conv_init(void);
void tx_conv_conf(MConfig conf);

// Puncture
int puncture(int n, int mask, uint8_t *in, uint8_t *out, int len);
int de_puncture(int n, int mask, uint8_t *in, float *out, int len);

// The decoder uses the same parity table as the encoder.
const uint8_t (*conv_encode_table(Ck k))[2];

// Scrambler
void tx_scrambler_init();
void tx_scrambler_reset(void);
uint8_t tx_scramble_walsh(uint8_t in);
uint8_t walsh_pn(int count);
uint8_t tx_scramble_psk(uint8_t in);
uint8_t tx_scramble_16qam(uint8_t in);
uint8_t tx_scramble_32qam(uint8_t in);
uint8_t tx_scramble_64qam(uint8_t in);
uint8_t tx_scramble_256qam(uint8_t in);

void scramble(uint8_t *in, int length, Mod m);

// Transmit
void tx_symbol(fcmplx s);
extern void (*tx_symbol_hook)(fcmplx s);
extern int tx_dsp_bypass;
extern void (*tx_sample_hook)(const scmplx *s, int len);
int tx_get_rate(void);
void tx_flush(void);
void tx_preamble(void);
void tx_init(void);
void tx_config(MConfig cfg);

// DSP
void build_rrc_filter(FLT *filter, FLT rolloff, int ntaps, int samples_per_symbol);
void build_lpf_filter(FLT *filter, FLT bw, int ntaps);
void set_filter_gain(FLT *filter, FLT gain, int ntaps);
void window_filter(FLT *filter, int N);
void kaiser_window(FLT *filter, int N, double beta);
void compact_hbf(FLT *in, FLT *out, int len);

// Modem
bool modem_verify_params(MConfig cfg);
bool modem_set_tx_params(MConfig config);
void modem_data_output(uint8_t *b, int len);
// Test seam: receives every decoded block from the Viterbi decoder.
void modem_set_output_hook(void (*fn)(const uint8_t *bits, int len));
void (*modem_get_output_hook(void))(const uint8_t *, int);

Bw       modem_get_tx_bw(void);
Wn       modem_get_tx_wn(void);
Mod      modem_get_tx_mod(void);
uint16_t modem_get_tx_m(void);
uint16_t modem_get_tx_n(void);
Crate    modem_get_tx_coderate(void);
Ck       modem_get_cov_k(void);
Ilen     modem_get_interleaver_depth(void);

// Mini probe
int create_mini_probe(MConfig conf, fcmplx *probe, fcmplx *aprobe);
void tx_mini_probe_config(MConfig conf);
void tx_mini_probe(void);
void tx_boundry_mini_probe(void);

// Bits
int octet_to_bit(uint8_t *in, uint8_t *out, int len);

// tx data
void tx_data_conf(MConfig conf);
void tx_data_reset(void);
void tx_data(uint8_t *in, int len);

// Interleaver
void tx_interleave_reset(void);
void tx_interleave_load(uint8_t bit);
uint8_t tx_interleave_fetch(void);
bool tx_interleave_fetch_end(void);
void tx_interleave_config(MConfig cfg);

// Physical layer
void phy_symbol_rate(double rate);
void phy_offset_freq(int freq);
void phy_main_freq(uint64_t freq);

// Frames
void tx_frames(void);
void tx_frames_config(MConfig cfg);
void tx_frames_reset_boundry(void);

// Radio -- see radio.h, which declares the radioberry_* functions
#include "radio.h"

// Offset
void tx_offset(FLT sr, FLT freq);
void tx_offset(fcmplx *in, int len);
scmplx tx_offset(fcmplx in);

// Rx pre-process
void rx_pre_samples(scmplx *in, int len);
extern void (*rx_stage2_hook)(fcmplx s);
int rx_get_rate(void);
void appd_rx_init(MConfig cfg);
// Optional observation hook: the demodulator's LLR stream, before deinterleaving.
extern void (*appd_llr_hook)(const FLT *llr, int len);
extern void (*appd_z_hook)(fcmplx z);
extern fcmplx (*appd_oracle_hook)(int frame, int u);
void appd_rx_set_sps(int sps);
int  appd_rx_get_sps(void);
bool appd_rx_process(const fcmplx *s, int len, MConfig &cfg_out, int &bits_out);
// Same, also reporting where the decoded block started and how many samples it consumed,
// so a streaming caller can advance its buffer past it.
bool appd_rx_process_ex(const fcmplx *s, int len, MConfig &cfg_out, int &bits_out,
                        int &start_sample, int &consumed_samples);
// Decode the block that continues the burst the previous successful call decoded, without
// searching for a preamble again.  The caller's buffer must start where that call's
// consumed_samples ended; the call fails if no continuation is armed or the burst is gone.
bool appd_rx_process_cont_ex(const fcmplx *s, int len, MConfig &cfg_out, int &bits_out,
                             int &start_sample, int &consumed_samples);
// Whether a successful call left a continuation for appd_rx_process_cont_ex().
bool appd_rx_cont_armed(void);
// One interleaver block of the burst the continuation describes, in samples; 0 if none.
int appd_rx_cont_block_samples(void);
// Whether the burst behind the continuation is still at the start of the buffer.  The first
// frame's mini-probe answers that from a few hundred samples, so a caller can stop waiting
// for a block that will never arrive.  True also means "cannot tell yet".
bool appd_rx_cont_present(const fcmplx *s, int len);
// The mode the last call read from the preamble, in samples of the supplied stream: one
// interleaver block, and the preamble ahead of it.  Zero when no preamble was read.
int appd_rx_last_block_samples(void);
int appd_rx_last_pre_samples(void);
// Forget the continuation: the caller moved its buffer origin, so the stored sample
// positions no longer describe it.
void appd_rx_cont_clear(void);
// Where the last call locked (0 if it found no preamble), even when it returned false.
int appd_rx_last_sync(void);
// How many interleaver blocks may follow one preamble (default 1).
void appd_rx_set_max_blocks(int n);
void rx_config(MConfig cfg);

// Rx stage A
void rx_stage_a_bw(int bw);
void rx_stage_a(fcmplx s);
void rx_stage_a_late_entry(MConfig cfg);
void rx_stage_a_leave_late_entry(void);

// Walsh
uint8_t parse_fixed_section(fcmplx *in, int len);
uint8_t parse_count_section(fcmplx *in, int len);
uint8_t parse_wid_section(fcmplx *in, int len);
bool parse_count(uint8_t *c, uint8_t &cnt);
bool parse_wid(uint8_t *w, MConfig &cfg);

// Rx Frame
void rx_frame_sample(fcmplx s);
void rx_frame_config(MConfig cfg);
void rx_frame_preamble(fcmplx *in, int len);

// De-interleaver
uint8_t tx_interleave_data(int pos);
void deinterleave_config(MConfig cfg);
void deinterleave_reset(void);
void deinterleave_load(FLT llr);
void deinterleave_fetch(FLT *out, int n);

// Depuncture
void depuncture_config(MConfig cfg);
void depuncture_llrs(const FLT *in, int len);
void depuncture(void);

// Viterbi
void viterbi_load(FLT s0, FLT s1);
void viterbi_config(MConfig cfg);
void viterbi_reset(void);
void viterbi_decode(void);


// Channel simulator
void chansim_sample_rate(int sr);
void chansim_config(ChannelSim chan);
void chansim(scmplx *in, int len);
