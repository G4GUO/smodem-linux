#include "stdafx.h"
#include <stdint.h>
#include <stdio.h>
#include "mdefs.h"
#include "tables.h"

static int     m_len;
static fcmplx m_probe[576];
static fcmplx m_aprobe[576];

// Transmit the ordinary frame mini-probe.
void tx_mini_probe(void) {
	for (int i = 0; i < m_len; i++) {
		tx_symbol(m_probe[i] );
	}
}

// Transmit the rotated boundary mini-probe, which precedes the last frame of a long
// interleaver block.
void tx_boundry_mini_probe(void) {
	for (int i = 0; i < m_len; i++) {
		tx_symbol(m_aprobe[i]);
	}
}

// Build the mini-probe and rotated boundary-probe symbol sequences for a mode from the
// standard's tables; returns the probe length in symbols.
int create_mini_probe(MConfig conf, fcmplx *probe, fcmplx *aprobe) {
	// find the length of the mini probes
	int len = ksym[conf.bw][conf.wn];
	// find the base table and offset for boundry mini probe
	fcmplx *tab = mini_probe13;// Default
	int offset = 0;
	int tlen = 0;
	for (int i = 0; i < 21; i++) {
		if (minprobinfo[i][0] == len) {
			// offset
			offset = minprobinfo[i][2];
			// table length
			tlen = minprobinfo[i][1];
			// table to use
			switch (tlen) {
			case 13:
				tab = mini_probe13;
				break;
			case 16:
				tab = mini_probe16;
				break;
			case 19:
				tab = mini_probe19;
				break;
			case 25:
				tab = mini_probe25;
				break;
			case 36:
				tab = mini_probe36;
				break;
			case 49:
				tab = mini_probe49;
				break;
			case 64:
				tab = mini_probe64;
				break;
			case 81:
				tab = mini_probe81;
				break;
			case 100:
				tab = mini_probe100;
				break;
			case 121:
				tab = mini_probe121;
				break;
			case 144:
				tab = mini_probe144;
				break;
			case 169:
				tab = mini_probe169;
				break;
			case 196:
				tab = mini_probe196;
				break;
			case 256:
				tab = mini_probe256;
				break;
			case 289:
				tab = mini_probe289;
				break;
			default:
				printf("Miniprobe setup error\n");
				return 0;
				break;
			}
		}
	}
	// Generate the probes
	for (int i = 0; i < len; i++) {
		probe[i]  = tab[i%tlen];
		aprobe[i] = tab[(i+offset)%tlen];
	}
	return len;
}

// Load the probe sequences for a configuration.
void tx_mini_probe_config(MConfig conf) {
	m_len = create_mini_probe(conf, m_probe, m_aprobe);
}
