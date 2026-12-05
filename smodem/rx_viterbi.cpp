// rx_viterbi.cpp : the Appendix D full-tail-biting Viterbi decoder.
//
// The trellis is built from the same parity table the encoder uses, so the branch
// metrics cannot be attached to the wrong edges.  For a tail-biting block every start
// state is equally likely, so the path metrics start at zero; the traceback starts at
// the best end state and the decoded bits are rotated back by K-1 because the encoder
// emits the bits from index K-1 and wraps the head to the end (D.5.3.2.3).
#include "stdafx.h"
#include <stdint.h>
#include <algorithm>
#include <vector>
#include "mdefs.h"
#include "tables.h"

static int     m_n_states;
static int     m_k;
static int     m_shift;      // K-2: the input bit is the destination's MSB
static int     m_umask;      // (1<<(K-2))-1
static const uint8_t (*m_tab)[2];

static std::vector<float> m_acm;
static std::vector<float> m_tm;
static std::vector<uint8_t> m_path;   // [step][state] = predecessor choice (0/1)
static int     m_cap;
static int     m_hp;                  // trellis steps loaded in this block

// Clear the accumulated path metrics and the trellis length (start of a block).
static void reset(void)
{
	m_hp = 0;
	m_acm.assign((size_t)m_n_states, 0.0f);
	m_tm.assign((size_t)m_n_states, 0.0f);
}

// Public reset for a new block.
void viterbi_reset(void)
{
	reset();
}

// Load the constraint length's trellis tables and the block length, then reset the metrics.
void viterbi_config(MConfig cfg) {
	m_k        = (cfg.ck == CK_9) ? 9 : 7;
	m_n_states = 1 << (m_k - 1);
	m_shift    = m_k - 2;
	m_umask    = (1 << m_shift) - 1;
	m_tab      = conv_encode_table(cfg.ck);

	int steps = 0;
	if ((unsigned)cfg.bw < 12 && (unsigned)cfg.wn < 14 && (unsigned)cfg.ilen < 4)
		steps = iinfo[cfg.bw][cfg.wn][cfg.ilen].n_in_bits;
	if (steps <= 0)
		steps = 1024;

	m_cap = steps;
	m_path.assign((size_t)m_cap * (size_t)m_n_states, 0);
	reset();
}

// Enlarge the path-memory buffer when a block is longer than the current capacity.
static void grow(void)
{
	int cap = m_cap > 0 ? m_cap : 1024;
	while (cap <= m_hp) cap *= 2;
	std::vector<uint8_t> p((size_t)cap * (size_t)m_n_states, 0);
	std::copy(m_path.begin(), m_path.begin() + (size_t)m_hp * m_n_states, p.begin());
	m_path.swap(p);
	m_cap = cap;
}

// Add one coded pair's soft metrics to the trellis: pick the better predecessor for every
// state and record the decision; metrics are renormalised to stay bounded.
void viterbi_load(FLT m0, FLT m1) {
	if (m_hp >= m_cap)
		grow();

	const float p0 = m0 > 0 ? m0 : 0, n0 = m0 < 0 ? -m0 : 0;
	const float p1 = m1 > 0 ? m1 : 0, n1 = m1 < 0 ? -m1 : 0;
	// metric[(T1<<1)|T2]: correlation of the expected pair with the soft values.
	const float metric[4] = { n0 + n1, n0 + p1, p0 + n1, p0 + p1 };

	uint8_t *path = &m_path[(size_t)m_hp * m_n_states];

	for (int v = 0; v < m_n_states; v++) {
		const int b   = v >> m_shift;
		const int u   = v & m_umask;
		const int pr0 = 2 * u;
		const int pr1 = pr0 + 1;
		const float c0 = m_acm[pr0] + metric[m_tab[pr0][b]];
		const float c1 = m_acm[pr1] + metric[m_tab[pr1][b]];
		if (c0 >= c1) {
			m_tm[v] = c0;
			path[v] = 0;
		} else {
			m_tm[v] = c1;
			path[v] = 1;
		}
	}

	// Renormalise so the accumulated metrics stay bounded.
	float best = m_tm[0];
	for (int v = 1; v < m_n_states; v++)
		if (m_tm[v] > best) best = m_tm[v];
	for (int v = 0; v < m_n_states; v++)
		m_tm[v] -= best;

	m_acm.swap(m_tm);
	m_hp++;
}

// Trace back the survivor whose path closes on its own start state (the tail-biting block is
// circular) and emit the hard-decided bits.
void viterbi_decode(void)
{
	if (m_hp <= 0)
		return;

	// Full-tail-biting path: the encoder starts and ends in the same state, so the
	// survivor whose traceback closes on its own start state is the maximum-likelihood
	// block.  Choosing the best end state without that test puts the error burst at
	// the start of the block, which is where the borrowed tail lives.
	static int no_close = -1;
	if (no_close < 0) no_close = getenv("SMODEM_VITERBI_NO_CLOSE") ? 1 : 0;
	int state = -1;
	float best_closed = 0;
	for (int s0 = 0; !no_close && s0 < m_n_states; s0++) {
		int c = s0;
		bool closed = true;
		for (int t = m_hp - 1; t >= 0; t--) {
			c = 2 * (c & m_umask) + m_path[(size_t)t * m_n_states + c];
		}
		if (closed && c == s0 && (state < 0 || m_acm[s0] > best_closed)) {
			state = s0;
			best_closed = m_acm[s0];
		}
	}
	if (state < 0) {
		state = 0;
		for (int v = 1; v < m_n_states; v++)
			if (m_acm[v] > m_acm[state]) state = v;
	}

	// Trellis order: the encoder emitted bits K-1..N-1, then 0..K-2.
	std::vector<uint8_t> trellis((size_t)m_hp, 0);
	for (int t = m_hp - 1; t >= 0; t--) {
		trellis[t] = (uint8_t)((state >> m_shift) & 1);
		const uint8_t choice = m_path[(size_t)t * m_n_states + state];
		state = 2 * (state & m_umask) + choice;
	}

	const int k1 = m_k - 1;
	std::vector<uint8_t> out((size_t)m_hp, 0);
	for (int t = 0; t < m_hp; t++)
		out[(size_t)((t + k1) % m_hp)] = trellis[t];

	modem_data_output(out.data(), m_hp);
}
