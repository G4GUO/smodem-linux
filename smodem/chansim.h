#pragma once
#include "mdefs.h"

#define MAX_PATHS 20
#define MAX_SAMPLES 0xFFFFFF

typedef struct {
	float delay; //Seconds
	float mag; // Decibels
	float phase; // radians
	float phase_inc;//radians
	float offset_freq;// Offset frequency Hz
	float fade_depth; // depth in dB
	float fade_freq;// Hz
}Path;

typedef struct {
	// internal
	int inuse;// 0 = not in use
	uint32_t delay_inc;
	float offset_acc;//Phase accumulator
	float offset_inc;
	float mag; // path magnitude
	float fade_acc;
	float fade_inc;
	float fade_mag;
}PathVars;

typedef struct {
	int n_p;//Number of paths
	Path p[MAX_PATHS];
	float snr;// Signal to noise in dB
}ChannelSim;