// convolute.cpp : the Appendix D rate-1/2 convolutional code and its puncturing.
//
// D.5.3.2 requires "full tail biting": the encoder register is pre-loaded with the
// first K-1 information bits (no output), the block is encoded from bit K-1, and the
// saved K-1 head bits are re-encoded at the end, so N information bits produce exactly
// N coded bytes (T1,T2) with no tail appended.  The register advances on every bit,
// including the wrap, which is what makes the trellis close on itself.
//
// D.5.3.2.4 defines puncturing as two rows (T1 and T2) over the rate-1/2 stream.
// The rows are interleaved here into one flat mask, flat[2j]=T1[j], flat[2j+1]=T2[j],
// because the encoder emits T1(k),T2(k) for each information bit k.  Rates below 1/2
// repeat the rate-1/2 stream and then puncture it; 1/3 is the one exception, where the
// rate-2/3 punctured code is repeated.
#include "stdafx.h"
#include <stdint.h>
#include <vector>
#include "mdefs.h"
#include "tables.h"

static uint8_t m_k7[0x40][2];
static uint8_t m_k9[0x100][2];
static Crate m_fec;
static Ck m_k;
static bool m_configured = false;

// K=7: T1 = x^6+x^4+x^3+x^1+1 (0o133), T2 = x^6+x^5+x^4+x^3+1 (0o171).
// K=9: T1 = x^8+x^6+x^5+x^4+1 (0o561), T2 = x^8+x^7+x^6+x^5+x^3+x^1+1 (0o753).
// Figure D-9 puts the current input and the two outputs first; the register word is
// therefore (input << (K-1)) | state, and the state itself is the K-1 previous bits.
static uint8_t conv_parity(uint32_t x)
{
	x ^= x >> 8;
	x ^= x >> 4;
	x ^= x >> 2;
	x ^= x >> 1;
	return (uint8_t)(x & 1);
}

// Build the K=7 and K=9 encoder tables once.
void build_encode_tables(void)
{
	const uint32_t G1_7 = 0133, G2_7 = 0171;
	const uint32_t G1_9 = 0561, G2_9 = 0753;

	for (int s = 0; s < 0x40; s++) {
		for (int b = 0; b < 2; b++) {
			const uint32_t r = ((uint32_t)b << 6) | (uint32_t)s;
			m_k7[s][b] = (uint8_t)((conv_parity(r & G1_7) << 1) | conv_parity(r & G2_7));
		}
	}
	for (int s = 0; s < 0x100; s++) {
		for (int b = 0; b < 2; b++) {
			const uint32_t r = ((uint32_t)b << 8) | (uint32_t)s;
			m_k9[s][b] = (uint8_t)((conv_parity(r & G1_9) << 1) | conv_parity(r & G2_9));
		}
	}
}

// The decoder needs the same parity table the encoder used.
const uint8_t (*conv_encode_table(Ck k))[2] {
	if (!m_configured) tx_conv_init();
	return k == CK_7 ? m_k7 : m_k9;
}

//
// Full tail-biting encode, in place.
//
// inout holds len information bits on entry (one bit per byte) and len coded bytes on
// return, byte = (T1<<1)|T2.  Output index op is always <= input index ip, so the in
// place overwrite cannot destroy a bit that has not been read.
//
static void conv_encode(uint8_t *inout, int len, int k, uint8_t (*tab)[2])
{
	const int head = k - 1;
	const int top  = 1 << (head - 1);
	uint16_t s = 0;
	int ip = 0;
	int op = 0;
	uint8_t hb[8];

	if (len <= 0)
		return;

	// Pre-load the first K-1 bits; these produce no output.  Keep them: the body
	// overwrites inout[0..] in place, so they cannot be read back later.
	for (; ip < head && ip < len; ip++) {
		hb[ip] = inout[ip] ? 1 : 0;
		s = (uint16_t)((s >> 1) | (hb[ip] ? top : 0));
	}

	// Encode the body.  The table is indexed by the state *before* the shift.
	for (; ip < len; ip++) {
		const uint8_t b = inout[ip] ? 1 : 0;
		inout[op++] = tab[s][b];
		s = (uint16_t)((s >> 1) | (b ? top : 0));
	}

	// Re-encode the saved head.  The state advances as in the body: the wrap is
	// the tail of the circular block, not a flush.
	for (int i = 0; i < head && i < len; i++) {
		inout[op++] = tab[s][hb[i]];
		s = (uint16_t)((s >> 1) | (hb[i] ? top : 0));
	}
}

// Encode a block with the K=7 code.
void k7_encode( uint8_t *inout, int len ){ conv_encode(inout, len, 7, m_k7); }

// Encode a block with the K=9 code.
void k9_encode( uint8_t *inout, int len ){ conv_encode(inout, len, 9, m_k9); }

// Flat puncturing mask: position pos of the emitted rate-1/2 stream, with
// T1 at even positions and T2 at odd positions.  The printed masks are MSB first.
static int punc_bit(const Punc &p, Ck k, int pos)
{
	const int row = pos & 1;
	const int j   = pos >> 1;
	const int pat = (k == CK_7) ? p.k7_pat[row] : p.k9_pat[row];
	return (pat >> (p.mask_len - 1 - (j % p.mask_len))) & 1;
}

// Puncture an encoded stream with a mask, producing the bits actually transmitted.
int puncture(int n, int mask, uint8_t *in, uint8_t *out, int len){
	int m;
	int p = 0;
	for( int i = 0; i < len; i+= n){
		m = 1 << (n - 1);
		for( int j = 0; j < n; j++){
			if(mask & m ){
				out[p++] = in[i+j];
			}
			m >>= 1;
		}
	}
	return p;
}

// Expand a punctured stream back to the coded length, filling removed positions with zero
// (unknown) reliability.
int de_puncture(int n, int mask, uint8_t *in, float *out, int len){
	int m;
	int p = 0;
	for( int i = 0; i < len; i+= n){
		m = 1 << (n - 1);
		for( int j = 0; j < n; j++){
			out[p++] = in[i+j];
			if(!(mask & m)){
				out[p++] = 0.0;
			}
			m >>= 1;
		}
	}
	return p;
}

// Encode and puncture one information block, loading the result into the
// interleaver.  D.5.3.2.4 repeats the code word -- the T1,T2 pair for one
// information bit -- and then applies the puncturing pattern to that repeated
// stream.  Repeating the whole block instead would give a different bit order
// and a different code.
void tx_conv(uint8_t *inout, int len) {
	if (!m_configured)
		tx_conv_init();

	if (m_k == CK_7) k7_encode(inout, len);
	if (m_k == CK_9) k9_encode(inout, len);

	const Punc &p = punc[m_fec];
	const int reps = p.rpts > 0 ? p.rpts : 1;
	int pos = 0;

	for (int i = 0; i < len; i++) {
		const uint8_t t1 = (uint8_t)((inout[i] >> 1) & 1);
		const uint8_t t2 = (uint8_t)(inout[i] & 1);
		for (int c = 0; c < reps; c++) {
			if (p.mask_len == 0) {
				tx_interleave_load(t1);
				tx_interleave_load(t2);
			} else {
				if (punc_bit(p, m_k, pos)) tx_interleave_load(t1);
				pos++;
				if (punc_bit(p, m_k, pos)) tx_interleave_load(t2);
				pos++;
			}
		}
	}
}

// Build the encoder tables.
void tx_conv_init(void) {
	build_encode_tables();
	m_configured = true;
}

// Select the constraint length and rate for a configuration.
void tx_conv_conf(MConfig conf) {
	if (m_configured == false) tx_conv_init();
	m_fec  = crate[conf.bw][conf.wn];
	m_k    = conf.ck;
}
