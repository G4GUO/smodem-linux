// rx_depuncture.cpp : undo the Appendix D puncturing and feed the Viterbi decoder.
//
// The transmitter repeats the rate-1/2 stream (except 1/3, which punctures to 2/3
// first) and then keeps the bits its two mask rows select.  Undoing that here uses the
// same table and the same flat-mask convention (flat[2j]=T1[j], flat[2j+1]=T2[j]), so
// the transmitter and receiver cannot drift apart: repeated copies are summed, dropped
// positions become erasures (0.0, which the decoder treats as no information).
#include "stdafx.h"
#include <stdint.h>
#include <vector>
#include "mdefs.h"
#include "tables.h"

static MConfig m_cfg;
static Crate   m_fec;
static Ck      m_k;
static Punc    m_p;
static int     m_n;          // information bits in the block
static int     m_depth;      // interleaver depth = punctured coded bits
static int     m_reps;
static bool    m_valid = false;
static std::vector<FLT> m_llr;

// Whether the mode's puncturing mask keeps position pos of the repeated rate-1/2 stream.
static int mask_bit(int pos)
{
	if (m_p.mask_len == 0)
		return 1;
	const int row = pos & 1;
	const int j   = pos >> 1;
	const int pat = (m_k == CK_7) ? m_p.k7_pat[row] : m_p.k9_pat[row];
	return (pat >> (m_p.mask_len - 1 - (j % m_p.mask_len))) & 1;
}

// Select the mode's puncturing pattern, code length and repetition factor.
void depuncture_config(MConfig cfg) {
	m_cfg   = cfg;
	m_fec   = crate[cfg.bw][cfg.wn];
	m_k     = cfg.ck;
	m_p     = punc[m_fec];
	m_n     = iinfo[cfg.bw][cfg.wn][cfg.ilen].n_in_bits;
	m_depth = iinfo[cfg.bw][cfg.wn][cfg.ilen].n_bits;
	m_reps  = m_p.rpts > 0 ? m_p.rpts : 1;
	m_valid = (m_n > 0 && m_depth > 0);
}

// Undo the transmitter: expand the puncturing mask over the per-code-word
// repeated stream, then add the repeated copies of each T1,T2 pair.
void depuncture_llrs(const FLT *in, int len) {
	if (!m_valid)
		return;

	const int rep_len = 2 * m_n * m_reps;
	std::vector<FLT> exp((size_t)rep_len, 0.0f);
	int k = 0;
	for (int pos = 0; pos < rep_len; pos++)
		if (mask_bit(pos) && k < len)
			exp[pos] = in[k++];

	for (int i = 0; i < m_n; i++) {
		FLT t1 = 0.0f, t2 = 0.0f;
		for (int c = 0; c < m_reps; c++) {
			t1 += exp[2 * m_reps * i + 2 * c];
			t2 += exp[2 * m_reps * i + 2 * c + 1];
		}
		viterbi_load(t1, t2);
	}
	viterbi_decode();
}

// Deinterleave a whole block out of the array, depuncture it and decode it.
void depuncture(void) {
	if (!m_valid)
		return;
	m_llr.resize((size_t)m_depth);
	deinterleave_fetch(m_llr.data(), m_depth);
	depuncture_llrs(m_llr.data(), m_depth);
}
