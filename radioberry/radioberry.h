/* radioberry.h -- C library for the Radioberry, HPSDR Protocol 1.
 *
 * AUTHORITATIVE SPECIFICATION: docs/RADIOBERRY_PROTOCOL_1.md (in wbhf_lab), and the
 * daemon source `SBC/rpi-4/device_driver/firmware/radioberry.c`, whose handlePacket()
 * and processPacket() define the wire format.  Where this header and those disagree,
 * they are right and this is wrong.
 *
 * DESIGN
 *   Plain C99.  No allocation, no globals, no threads, no hidden state.  The caller
 *   declares an `rb` on the stack or in its own struct and owns it entirely.  Every
 *   function takes the context it works on.  Nothing in this library blocks on
 *   anything except the socket and the sample clock, and both can be told not to.
 *
 * THREADING
 *   None.  One context belongs to one thread.  Two contexts on the same socket address
 *   are two independent streams as far as this library is concerned.
 *
 * UNITS
 *   Samples are int16 pairs, interleaved I then Q, which is what the 12-bit radio
 *   hardware carries shifted up by four.  A full-scale signal is about +-32767;
 *   the radio's own 12-bit range is +-2047 before the shift, so realistic levels are
 *   quieter than that and it is the caller's business to scale.
 *
 * SAMPLE RATES
 *   Only four are implemented by the gateware: 48000, 96000, 192000, 384000 Hz.
 *   Anything else is refused rather than rounded.  A rate change restarts the stream,
 *   because the rate word is latched at playback start -- see rb_set_sample_rate().
 */
#ifndef RADIOBERRY_H
#define RADIOBERRY_H

#include <stddef.h>
#include <stdint.h>
#include <sys/types.h>   /* ssize_t */

#ifdef __cplusplus
extern "C" {
#endif

/* ------------------------------------------------------------------ constants */

#define RB_DEFAULT_PORT 1024      /* discovery and data, UDP                        */
#define RB_PACKET_SIZE 1032       /* every Protocol 1 datagram is 1032 bytes        */
#define RB_FRAME_OFFSET 8         /* first frame starts here                        */
#define RB_FRAME_SIZE 512         /* two frames per packet, 8 + 512 + 512 = 1032    */
#define RB_SAMPLES_PER_PACKET 126 /* 63 samples per frame, 8 bytes per sample       */

/* Error codes.  All functions that can fail return 0 for success and a negative
 * code below, so `if (rb_x(...) < 0)` is the whole error check. */
#define RB_OK 0
#define RB_ERR_ARG (-1)     /* null pointer, or a value outside its range           */
#define RB_ERR_SOCKET (-2)  /* socket()/bind()/setsockopt() failed -- see errno     */
#define RB_ERR_ADDR (-3)    /* the host name or address did not resolve             */
#define RB_ERR_RATE (-4)    /* a sample rate the gateware does not implement        */
#define RB_ERR_TIMEOUT (-5) /* nothing arrived inside the time asked for            */
#define RB_ERR_SHORT (-6)   /* a write could not be paced: no room this call        */
#define RB_ERR_CLOSED (-7)  /* the context is not open                              */

/* Which NCO to offset, for split-frequency working. */
typedef enum { RB_NCO_TX = 0, RB_NCO_RX = 1 } rb_nco;

/* What a board says about itself when it answers a discovery request. */
typedef struct {
    uint8_t mac[6];       /* reply bytes 3..8                                    */
    uint8_t gateware_major;
    uint8_t board_id;     /* 0x06 is Hermes Lite / Radioberry                    */
    uint8_t nrx;          /* receivers the firmware is configured for            */
    uint8_t gateware_minor;
    char ip[32];          /* where the reply came from                           */
} rb_info;

/* The context.  Fields are readable but you should not write them; use the setters,
 * which know what has to go on the wire and what has to be remembered. */
typedef struct rb {
    int fd;              /* connected UDP socket, or -1                        */
    int blocking;        /* 1 = blocking mode for read/write                   */
    int rate_hz;         /* current sample rate                                */
    int nrx;             /* receivers, from the config word                    */
    int tx_drive;        /* 0..255, the PA drive word                          */
    int rx_gain;         /* 0..255, the receive gain word                      */
    int amp;             /* 0/1, the attached PA                               */
    int keyed;           /* 0/1, PTT                                           */
    int ptt_hold;        /* 1 = rb_write leaves PTT keyed between calls         */

    /* Samples left over from the last rb_write().  A packet holds 126 samples and the
     * caller's blocks rarely are a multiple of that, so the tail is carried into the
     * next call rather than being sent as the silence the unused groups would be.
     * Without this, a continuous transmission is chopped into blocks. */
    int16_t carry[2 * 126];
    size_t  carry_n;
    int64_t freq_hz;     /* dial frequency, written with every TX packet        */
    uint32_t seq;        /* packet sequence number, incremented per datagram   */
    /* Receive assembly: one packet's worth decoded, handed out a sample at a time. */
    int16_t pending[RB_SAMPLES_PER_PACKET * 2];
    size_t pending_n;    /* samples decoded and not yet returned               */
    size_t pending_pos;  /* next sample to return                              */
    /* Transmit pacing: a model of the hardware FIFO, in samples. */
    double credit;       /* samples the FIFO can accept now                    */
    double last_tick;    /* CLOCK_MONOTONIC seconds at the last update         */
    /* Diagnostics. */
    unsigned long rx_packets, rx_dropped, tx_packets, tx_short;
} rb;

/* ------------------------------------------------------------------ lifecycle */

/* Open a context and connect it to a board.  `ip` is the board's address; `port` may
 * be 0 for RB_DEFAULT_PORT.  The socket is connected, so the kernel filters replies
 * from anything else.  Turns the stream on (rb_start is not needed unless you stopped
 * it).  Returns RB_OK or a negative code. */
int rb_open(rb *r, const char *ip, uint16_t port);

/* Turn the stream off and close the socket.  Safe on a zeroed context. */
void rb_close(rb *r);

/* Start and stop the sample stream without reopening the socket.  The board keeps
 * its configuration across a stop. */
int rb_start(rb *r);
int rb_stop(rb *r);

/* Ask a board to identify itself: sends a discovery datagram and waits up to
 * `timeout_ms` for the reply.  Does not need rb_open; it uses its own sendto and can
 * reach a broadcast address.  Returns RB_OK, RB_ERR_TIMEOUT or a negative code. */
int rb_discover(const char *ip, uint16_t port, rb_info *out, int timeout_ms);

/* ------------------------------------------------------------------ configuration
 * Each setter puts the value on the wire and returns RB_OK, or RB_ERR_CLOSED if the
 * context is not open.  Setters that change the stream are documented as such. */

/* Set the sample rate: 48000, 96000, 192000 or 384000.  The rate word is latched by
 * the gateware at playback start, so this stops the stream, reopens it with the new
 * config word and restarts -- a rate change is a stream restart, not a command.
 * RB_ERR_RATE for anything else. */
int rb_set_sample_rate(rb *r, int hz);

/* Tune.  The dial frequency goes in the C&C word; the NCO offsets are for split
 * working and default to zero. */
int rb_set_frequency(rb *r, int64_t hz);
int rb_set_nco(rb *r, rb_nco which, int hz);

/* Gain and drive.  rx_gain is 0..255 straight into the gain word; tx_drive is the
 * PA drive 0..255, and amp enables the attached amplifier.  These are the values the
 * hardware actually has, not dB. */
int rb_set_rx_gain(rb *r, int word);
int rb_set_tx_drive(rb *r, int word);
int rb_set_amp(rb *r, int on);

/* Receiver count, 1..4, as the config word carries it.  Changing this restarts the
 * stream for the same reason a rate change does. */
int rb_set_nrx(rb *r, int nrx);

/* Analogue filter bandwidth for one ADC, in Hz (0 = leave alone). */
int rb_set_filter(rb *r, int adc, int hz);

/* A raw C&C command: `addr` is the register address as printed in the protocol
 * document, `value` its 32-bit word.  This is the escape hatch for anything the
 * named setters do not cover; the setters themselves use it. */
int rb_command(rb *r, uint8_t addr, uint32_t value);

/* ------------------------------------------------------------------ transmit */

/* I and Q are presented the way the rest of the world presents them: a positive baseband
 * frequency is the upper sideband.  The gateware does not: in transmitter.v the CORDIC
 * is fed .in_data_I(y2_i) and .in_data_Q(y2_r), the interpolated Q into the I port and
 * the I into the Q port, which conjugates the baseband, and the receive CORDIC does the
 * same thing on the way in.  So this library conjugates once on transmit (Q negated as
 * the samples are packed) and once on receive (Q negated as the samples are unpacked),
 * which leaves a caller's spectrum where a caller put it.  Get this wrong one way and
 * the radio transmits the wrong sideband; get it wrong the other way and a standard
 * signal arrives inverted.
 */

/* Key or unkey.  Transmitting requires a stream: rb_write() sets PTT automatically
 * on the first packet and clears it after the last, so calling this by hand is only
 * needed for a bare carrier. */
int rb_set_ptt(rb *r, int on);

/* Streaming transmit.  Normally rb_write() unkeys when it returns, which suits a
 * one-shot transmission: the PA does not stay keyed and the caller does not have to
 * manage PTT.  A continuous stream is the opposite case -- a caller handing over
 * consecutive blocks would unkey and rekey the PA every block, which chops the signal
 * and hammers the relays.  In hold mode rb_write() leaves PTT keyed and sends no
 * unkey datagrams; the transmission ends when rb_set_ptt(r, 0) is called. */
int rb_set_ptt_hold(rb *r, int hold);

/* Send `n` interleaved int16 IQ samples.  Any length: the call splits the block into
 * 126-sample datagrams itself, so a block of one sample and a block of a million are
 * both one call.
 *
 * Blocking mode paces the call against the sample clock: it returns only when all n
 * samples have been accepted by the hardware FIFO model, sleeping as needed.  The
 * model is a 100 ms FIFO, which is conservative against the hardware's 85 ms.
 *
 * Non-blocking mode sends what the FIFO model will take without sleeping and returns
 * that count, which may be zero; the caller keeps the remainder and offers it again.
 * RB_ERR_SHORT is not an error in that mode -- a short return says the same thing.
 *
 * Returns the number of samples accepted, or a negative error code. */
ssize_t rb_write(rb *r, const int16_t *iq, size_t n);

/* Send the samples rb_write() is still holding, padded with silence, so the last part of
 * a transmission is not lost.  rb_set_ptt(r, 0) and the end of a non-streaming rb_write()
 * both do this for you.  (rb_flush() is the receive-side drain; this is the transmit
 * side.) */
int rb_tx_flush(rb *r);

/* ------------------------------------------------------------------ receive */

/* Read up to `max` interleaved int16 IQ samples into `iq`.
 *
 * Blocking mode waits for at least one sample and then returns as many whole samples
 * as are available up to `max`, so a short return is normal and not a timeout.
 * Non-blocking mode returns immediately with whatever is buffered, possibly zero.
 *
 * Returns the sample count (>= 0) or a negative error code. */
ssize_t rb_read(rb *r, int16_t *iq, size_t max);

/* Wait until a receive datagram is available or `timeout_ms` passes.
 * Returns 1 ready, 0 timeout, or a negative error code.  Useful in front of a
 * non-blocking rb_read() in a select()/poll() loop of the caller's own. */
int rb_wait(rb *r, int timeout_ms);

/* Switch blocking mode for rb_read and rb_write: 1 blocking (the default), 0 not. */
int rb_set_blocking(rb *r, int blocking);
// Give receive() a timeout (milliseconds); a timed-out read returns 0, so a receive
// thread can notice a cancellation request instead of blocking forever.
int rb_set_recv_timeout(rb *r, int ms);

/* Drain and discard anything already received: used after a rate change or after
 * transmitting, when the samples in flight belong to the old state. */
int rb_flush(rb *r);

/* ------------------------------------------------------------------ misc */

const char *rb_version(void);
const char *rb_strerror(int code);

#ifdef __cplusplus
}
#endif

#endif /* RADIOBERRY_H */
