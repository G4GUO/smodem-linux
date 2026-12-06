// radio.h : the radio the modem talks to.
//
// The modem's whole view of the radio is the handful of entry points below -- open,
// set the rate, set the frequency, key, send samples, receive samples -- and everything
// behind them is the Radioberry C library (radioberry/), HPSDR Protocol 1 over UDP.
//
// Three things to know about the Radioberry:
//
//   * Rates.  The gateware implements 48000, 96000, 192000 and 384000 only, while the
//     modem's rate is set by its bandwidth: 76.8 kHz at BW_3, 153.6 kHz at BW_6, and
//     so on.  radioberry_set_sample_rate() takes the modem's rate and runs the radio at
//     48 kHz, converting with a polyphase resampler.  Receive honours 96, 192 and
//     384 kSa/s after the rate-code fix in the library; transmit does not -- a tone
//     written as a 96 kSa/s stream arrives at half its frequency, because the transmit
//     DUC plays at 48 kHz whatever the rate word says.  Modes wider than 24 kHz can
//     therefore be received but not transmitted on this daemon.
//
//   * PTT.  The library keys per call by default.  Streaming needs the carrier to stay
//     up, so this layer uses the library's PTT hold, and sends a key-up delay of silence
//     before the first block of a transmission -- the first few hundred milliseconds
//     after key-down are mangled on this hardware.
//
//   * Half duplex.  There is one radio and one antenna: transmitting means not
//     receiving.  got_to_transmit() and got_to_receive() are real here, not a formality.
//
// Configuration comes from the environment, so the binary needs no rebuild to be
// pointed at the other board:
//
//     SMODEM_RADIO_MODEL  radioberry | hermeslite2   default radioberry
//     SMODEM_RADIO_IP     board address        default 10.168.1.33
//     SMODEM_RADIO_PORT   daemon UDP port      default 1024 (see radioberry.h)
//     SMODEM_TX_PORT      tx board port        default SMODEM_RADIO_PORT
//     SMODEM_RX_PORT      rx board port        default SMODEM_RADIO_PORT
//     SMODEM_RADIO_RATE   radio sample rate    default 48000
//     SMODEM_RADIO_FREQ   dial frequency, Hz   default 14000000
//     SMODEM_RADIO_DRIVE  tx drive word 0..255 default 0x40 (64)
//     SMODEM_RADIO_GAIN   rx gain word 0..255  default 0x60 (96)
//     SMODEM_RADIO_LEVEL  tx level multiplier  default 1.0
//     SMODEM_RADIO_KEYUP  key-up silence, ms   default 600
#ifndef RADIO_H
#define RADIO_H

#include <stdint.h>
#include "mdefs.h"          // scmplx

#ifdef __cplusplus
extern "C" {
#endif

// Open the radio and apply the defaults above.  Returns 0 on success, negative on an
// error from the library (rb_open returns RB_ERR_*).
int  radioberry_open(void);
void radioberry_close(void);

// The modem's sample rate, in Hz.  Sets up the resamplers; *not* the radio's rate,
// which stays at SMODEM_RADIO_RATE.  This sets both directions.
int  radioberry_set_sample_rate(double hz);
// Select the radio sample rate (48/96/192/384 kHz); rebuilds both resamplers.
int  radioberry_set_radio_rate(double hz);
// Ask a blocked receive to return -1; used to stop a receive thread cleanly.
void radioberry_cancel_receive(int on);

// The two directions can run at different rates.  With five samples per symbol the
// transmitter lands on 48 kHz itself, while the receiver still decimates from a
// power-of-two rate, so the two chains do not have to agree.
int  radioberry_set_tx_rate(double hz);
int  radioberry_set_rx_rate(double hz);

// Dial frequency in Hz.  Default 14 MHz.
int  radioberry_set_frequency(double hz);

// Key state.  duplex means unkeyed and listening.
int  radioberry_got_to_duplex(void);
int  radioberry_got_to_transmit(void);
int  radioberry_got_to_receive(void);

// Send len samples.  Blocking: returns once the radio has accepted them all (the
// library paces against the sample clock), or a negative error.
int  radioberry_transmit_samples(scmplx *s, int len);

// Read exactly len samples at the modem's rate.  Blocking: waits for the radio as
// needed.  Returns len, or a negative error.
int  radioberry_receive_samples(scmplx *s, int len);

// What the last error was, for logging.
const char *radioberry_error(void);

#ifdef __cplusplus
}
#endif

#endif
