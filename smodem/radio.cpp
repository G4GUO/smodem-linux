// radio.cpp : the Radioberry front end.
//
// See radio.h for what this layer does and why.  The library underneath is plain C99
// with a caller-owned context and no threads, so everything here is a straight
// translation: samples in, datagrams out.
#include "stdafx.h"
#include <string.h>
#include <stdlib.h>
#include <vector>
#include "mdefs.h"
#include <atomic>
#include <unistd.h>
#include "radio.h"
#include "resample.h"
#include "radioberry.h"

static rb         m_rb_tx, m_rb_rx;
static int        m_open_tx = 0, m_open_rx = 0;
static int        m_same_board = 0;   // one board does both directions

// The receiving side reads its own board when the two are different, otherwise the
// single context.  The transmitter always keys and writes m_rb_tx.
static rb *rx_ctx(void) { return m_same_board ? &m_rb_tx : &m_rb_rx; }

static Resampler  m_tx, m_rx;        // modem rate <-> radio rate
static int        m_tx_rate = 48000;     // what the transmit chain produces
static int        m_rx_rate = 48000;     // what the receive chain expects
static int        m_radio_rate = 48000;  // what the radio runs at

static double     m_level    = 1.0;
static double     m_tx_peak  = 0.0;      // largest |sample| seen before clamping
static long long  m_tx_clip  = 0;        // samples that hit the int16 rail
static long long  m_tx_seen  = 0;        // samples through the transmit path
static FILE      *m_tx_dump  = NULL;     // SMODEM_TXDUMP: raw int16 stream, for the bench
static int        m_keyup_ms = 600;
static int        m_keyed    = 0;

static std::vector<short> m_tx_in;   // modem samples, scaled
static std::vector<short> m_tx_out;  // radio-rate samples
static std::vector<short> m_rx_in;   // radio-rate samples
static std::vector<short> m_rx_out;  // modem-rate samples
static std::vector<short> m_rxfifo;  // produced, awaiting collection
static size_t     m_rxpos = 0;

static char       m_err[192] = "no error";

// Record the last radio error together with the operation that failed.
static void set_err(const char *what, int code)
{
    snprintf(m_err, sizeof(m_err), "%s: %s", what, rb_strerror(code));
    fprintf(stderr, "radioberry: %s\n", m_err);
}

// Integer environment setting (SMODEM_RADIO_*), or the default.
static int env_int(const char *name, int dflt)
{
    const char *v = getenv(name);
    return (v && *v) ? atoi(v) : dflt;
}

// Floating-point environment setting (SMODEM_RADIO_*), or the default.
static double env_double(const char *name, double dflt)
{
    const char *v = getenv(name);
    return (v && *v) ? atof(v) : dflt;
}

// ---------------------------------------------------------------- lifecycle

static std::atomic<int> m_rx_cancel{0};

// Which Hermes-class board this is.  HPSDR Protocol 1 is the same on all of them -- same
// discovery reply (board id 0x06), same datagram layout, same rate/PTT/NCO registers -- so
// the signal path is board-agnostic.  What differs is the meaning and range of the drive and
// gain words, and control that Protocol 1 does not standardise (the Hermes-Lite 2's band
// filter board and PA).  The model therefore only sets the field limits and defaults; the
// board cannot be auto-detected, because both identify themselves as Hermes.
enum RadioModel { MODEL_RADIOBERRY = 0, MODEL_HERMESLITE2 = 1 };
static RadioModel m_model = MODEL_RADIOBERRY;

static RadioModel model_from_env(void)
{
    const char *v = getenv("SMODEM_RADIO_MODEL");
    if (!v || !*v) return MODEL_RADIOBERRY;
    if (!strcasecmp(v, "hermeslite2") || !strcasecmp(v, "hermes-lite-2") ||
        !strcasecmp(v, "hl2") || !strcasecmp(v, "hermes_lite_2"))
        return MODEL_HERMESLITE2;
    return MODEL_RADIOBERRY;
}

// Ask a blocking receive to return.  The sample loop checks this flag, which is how
// Modem::stop_receive() breaks out of a wait.
void radioberry_cancel_receive(int on)
{
    m_rx_cancel = on;
}

// Apply the common radio settings (ADC rate, blocking mode, PTT hold, drive, gain,
// frequency) to one context.
static void configure_ctx(rb *r, int tx_role)
{
    rb_set_sample_rate(r, m_radio_rate);
    rb_set_blocking(r, 1);
    if (tx_role)
        rb_set_ptt_hold(r, 1);            // streaming: PTT stays up between blocks
    // Drive and gain are the two fields whose meaning is board-specific.  On the Radioberry
    // they are 8-bit words the daemon accepts whole (0x40 and 0x60 are the bench values).  On
    // the Hermes-Lite 2 the top byte of register 0x09 is its TX attenuation and register 0x0a
    // is its LNA/step attenuator, 0..31, so the same numbers would be out of range.
    const int is_hl2 = (m_model == MODEL_HERMESLITE2);
    int drive = env_int("SMODEM_RADIO_DRIVE", is_hl2 ? 32 : 0x40);
    int gain  = env_int("SMODEM_RADIO_GAIN",  is_hl2 ? 16 : 0x60);
    const int drive_max = is_hl2 ? 63 : 255;
    const int gain_max  = is_hl2 ? 31 : 255;
    if (drive < 0) drive = 0;
    if (gain < 0) gain = 0;
    if (drive > drive_max) {
        fprintf(stderr, "radio: drive %d is outside the %s range 0..%d, clamped\n",
                drive, is_hl2 ? "Hermes-Lite 2" : "Radioberry", drive_max);
        drive = drive_max;
    }
    if (gain > gain_max) {
        fprintf(stderr, "radio: gain %d is outside the %s range 0..%d, clamped\n",
                gain, is_hl2 ? "Hermes-Lite 2" : "Radioberry", gain_max);
        gain = gain_max;
    }
    rb_set_tx_drive(r, drive);
    rb_set_rx_gain(r,  gain);
    rb_set_frequency(r, (int64_t)env_double("SMODEM_RADIO_FREQ", 14e6));
}

// Open the transmit and receive boards named by SMODEM_TX_IP / SMODEM_RX_IP (or
// SMODEM_RADIO_IP, or the bench defaults) and apply the settings.  <0 on failure.
int radioberry_open(void)
{
    m_model = model_from_env();
    // Two boards are supported: one transmits and one receives.  SMODEM_TX_IP and
    // SMODEM_RX_IP name them; SMODEM_RADIO_IP sets both, and with neither set the
    // bench defaults below are used.
    const char *ip_env = getenv("SMODEM_RADIO_IP");
    const char *tx_ip  = getenv("SMODEM_TX_IP");
    const char *rx_ip  = getenv("SMODEM_RX_IP");
    if (!tx_ip || !*tx_ip) tx_ip = (ip_env && *ip_env) ? ip_env : "10.168.1.33";
    if (!rx_ip || !*rx_ip) rx_ip = (ip_env && *ip_env) ? ip_env : tx_ip;
    m_same_board = strcmp(tx_ip, rx_ip) == 0;

    // The daemon's UDP port.  SMODEM_RADIO_PORT sets both boards; SMODEM_TX_PORT and
    // SMODEM_RX_PORT override one each.  0 (the default) means the library's
    // RB_DEFAULT_PORT, 1024, which is what the Radioberry gateware listens on.
    const char *port_env    = getenv("SMODEM_RADIO_PORT");
    const char *tx_port_env = getenv("SMODEM_TX_PORT");
    const char *rx_port_env = getenv("SMODEM_RX_PORT");
    int base_port = (port_env && *port_env) ? atoi(port_env) : 0;
    int tx_port = (tx_port_env && *tx_port_env) ? atoi(tx_port_env) : base_port;
    int rx_port = (rx_port_env && *rx_port_env) ? atoi(rx_port_env) : base_port;
    if (tx_port < 0 || tx_port > 65535) tx_port = 0;
    if (rx_port < 0 || rx_port > 65535) rx_port = 0;

    m_radio_rate = env_int("SMODEM_RADIO_RATE", 48000);
    m_level      = env_double("SMODEM_RADIO_LEVEL", 1.0);
    m_keyup_ms   = env_int("SMODEM_RADIO_KEYUP", 600);

    memset(&m_rb_tx, 0, sizeof(m_rb_tx));
    int rc = rb_open(&m_rb_tx, tx_ip, (uint16_t)tx_port);
    if (rc < 0) {
        set_err("rb_open(tx)", rc);
        return rc;
    }
    m_open_tx = 1;
    configure_ctx(&m_rb_tx, 1);

    if (!m_same_board) {
        memset(&m_rb_rx, 0, sizeof(m_rb_rx));
        rc = rb_open(&m_rb_rx, rx_ip, (uint16_t)rx_port);
        if (rc < 0) {
            set_err("rb_open(rx)", rc);
            rb_close(&m_rb_tx);
            m_open_tx = 0;
            return rc;
        }
        m_open_rx = 1;
        configure_ctx(&m_rb_rx, 0);
        rb_set_recv_timeout(&m_rb_rx, 100);
    }

    // One board does both directions: it keeps blocking reads, but the timeout still
    // applies so the receive thread can be stopped.
    if (m_same_board)
        rb_set_recv_timeout(&m_rb_tx, 100);

    radioberry_set_tx_rate(m_tx_rate);
    radioberry_set_rx_rate(m_rx_rate);

    if (getenv("SMODEM_DEBUG"))
    fprintf(stderr, "radioberry: tx %s%s, %.6f MHz, radio %d Hz, tx %d Hz, rx %d Hz,"
                    " drive 0x%02X, gain 0x%02X\n",
            tx_ip, m_same_board ? "" : " / rx ",
            env_double("SMODEM_RADIO_FREQ", 14e6) / 1e6, m_radio_rate, m_tx_rate, m_rx_rate,
            m_rb_tx.tx_drive, m_rb_tx.rx_gain);
    if (!m_same_board && getenv("SMODEM_DEBUG"))
        fprintf(stderr, "radioberry: transmitting on %s, receiving on %s\n", tx_ip, rx_ip);
    return 0;
}

// Close both radios.
void radioberry_close(void)
{
    if (m_keyed) {
        rb_set_ptt(&m_rb_tx, 0);
        m_keyed = 0;
    }
    if (m_open_tx) {
        rb_close(&m_rb_tx);
        m_open_tx = 0;
    }
    if (!m_same_board && m_open_rx) {
        rb_close(&m_rb_rx);
        m_open_rx = 0;
    }
}

// ---------------------------------------------------------------- configuration

int radioberry_set_tx_rate(double hz)
{
    int r = (int)(hz + 0.5);
    if (r <= 0)
        return -1;
    m_tx_rate = r;
    m_tx.setup(m_tx_rate, m_radio_rate);
    {
        const char *d = getenv("SMODEM_TXDUMP");
        if (d && *d) {
            m_tx_dump = fopen(d, "wb");
            if (m_tx_dump)
                fprintf(stderr, "radioberry: dumping the transmit stream to %s\n", d);
        }
    }

    if (m_tx_rate == m_radio_rate)
        return 0;                            // passthrough: nothing to convert

    // The signal has to fit under the radio's Nyquist frequency, and the cascade of
    // halfband stages in the modem has already band-limited it, so a rate above the
    // radio's is only a problem when it is more than twice it -- that is when content
    // above the radio's Nyquist would fold.
    if (m_tx_rate > 2 * m_radio_rate)
        fprintf(stderr, "radioberry: tx rate %d exceeds twice the radio rate %d;"
                        " the signal will fold\n", m_tx_rate, m_radio_rate);
    return 0;
}

// Set the receiver's output rate and reset its converter and FIFO, so a profile change
// starts from a clean state.
int radioberry_set_rx_rate(double hz)
{
    int r = (int)(hz + 0.5);
    if (r <= 0)
        return -1;
    m_rx_rate = r;
    m_rx.setup(m_radio_rate, m_rx_rate);
    m_rxfifo.clear();
    m_rxpos = 0;
    return 0;
}

// Set the ADC rate (48, 96, 192 or 384 kSa/s -- the gateware supports only those) and
// reconfigure both converters for it.
int radioberry_set_radio_rate(double hz)
{
    int r = (int)(hz + 0.5);
    if (r <= 0)
        return -1;
    if (r != 48000 && r != 96000 && r != 192000 && r != 384000)
        return -1;                       // the gateware implements only these four
    m_radio_rate = r;
    if (m_open_tx)
        rb_set_sample_rate(&m_rb_tx, r);
    if (!m_same_board && m_open_rx)
        rb_set_sample_rate(&m_rb_rx, r);
    // The converters have to follow the new radio rate.
    m_tx.setup(m_tx_rate, m_radio_rate);
    m_rx.setup(m_radio_rate, m_rx_rate);
    m_rxfifo.clear();
    m_rxpos = 0;
    return 0;
}

// Set the transmit and the receive rate together.
int radioberry_set_sample_rate(double hz)
{
    int rc = radioberry_set_tx_rate(hz);
    if (rc < 0)
        return rc;
    return radioberry_set_rx_rate(hz);
}

// Tune both boards to hz.
int radioberry_set_frequency(double hz)
{
    if (!m_open_tx)
        return -1;
    int rc = rb_set_frequency(&m_rb_tx, (int64_t)hz);
    if (rc < 0)
        set_err("rb_set_frequency", rc);
    if (!m_same_board && m_open_rx) {
        int rc2 = rb_set_frequency(&m_rb_rx, (int64_t)hz);
        if (rc2 < 0)
            set_err("rb_set_frequency(rx)", rc2);
    }
    return rc;
}

// ---------------------------------------------------------------- keying

int radioberry_got_to_transmit(void)
{
    if (!m_open_tx)
        return -1;
    if (!m_keyed) {
        int rc = rb_set_ptt(&m_rb_tx, 1);
        if (rc < 0) {
            set_err("rb_set_ptt", rc);
            return rc;
        }
        m_keyed = 1;
    }
    return 0;
}

// Unkey the transmitter and flush its buffer: back to receiving.
int radioberry_got_to_receive(void)
{
    if (!m_open_tx)
        return -1;
    if (m_keyed) {
        rb_set_ptt(&m_rb_tx, 0);
        m_keyed = 0;
    }
    rb_flush(&m_rb_tx);
    return 0;
}

// One antenna, one radio: duplex means unkeyed and listening.
int radioberry_got_to_duplex(void)
{
    // One radio, one antenna: duplex means unkeyed and listening.
    return radioberry_got_to_receive();
}

// ---------------------------------------------------------------- transmit

int radioberry_transmit_samples(scmplx *s, int len)
{
    if (!m_open_tx || !s || len <= 0)
        return -1;

    // Key up, and hold the carrier through the settling time: the first few hundred
    // milliseconds of a transmission are mangled on this hardware.
    if (!m_keyed) {
        int rc = radioberry_got_to_transmit();
        if (rc < 0)
            return rc;

        if (m_keyup_ms > 0) {
            size_t n = (size_t)((long)m_radio_rate * m_keyup_ms / 1000);
            m_tx_out.assign(n * 2, 0);
            ssize_t w = rb_write(&m_rb_tx, (const int16_t *)m_tx_out.data(), n);
            if (w < 0) {
                set_err("rb_write (key-up)", (int)w);
                return (int)w;
            }
        }
    }

    m_tx_in.resize((size_t)len * 2);
    for (int i = 0; i < len; i++) {
        float re = (float)s[i].re * (float)m_level;
        float im = (float)s[i].im * (float)m_level;
        if (fabs(re) > m_tx_peak) m_tx_peak = fabs(re);
        if (fabs(im) > m_tx_peak) m_tx_peak = fabs(im);
        if (re >  32767.0f || re < -32768.0f || im > 32767.0f || im < -32768.0f)
            m_tx_clip++;
        if (re >  32767.0f) re =  32767.0f;
        if (re < -32768.0f) re = -32768.0f;
        if (im >  32767.0f) im =  32767.0f;
        if (im < -32768.0f) im = -32768.0f;
        m_tx_in[2 * i]     = (short)re;
        m_tx_in[2 * i + 1] = (short)im;
    }

    m_tx_out.resize((size_t)m_tx.max_out(len) * 2);
    m_tx_seen += len;
    if (m_tx_dump)
        fwrite(m_tx_in.data(), sizeof(short), (size_t)len * 2, m_tx_dump);
    if (m_tx_seen >= 48000) {
        if (getenv("SMODEM_DEBUG"))
        fprintf(stderr, "tx: %lld samples, peak %.0f of 32767 (%.1f dBFS), %lld clipped\n",
                m_tx_seen, m_tx_peak, 20.0 * log10(m_tx_peak / 32768.0 + 1e-12), m_tx_clip);
        m_tx_seen = 0;
        m_tx_peak = 0.0;
        m_tx_clip = 0;
    }

    int got = m_tx.push_int16(m_tx_in.data(), len, m_tx_out.data());
    if (got <= 0)
        return 0;

    ssize_t w = rb_write(&m_rb_tx, (const int16_t *)m_tx_out.data(), (size_t)got);
    if (w < 0) {
        set_err("rb_write", (int)w);
        return (int)w;
    }
    return len;
}

// ---------------------------------------------------------------- receive

int radioberry_receive_samples(scmplx *s, int len)
{
    rb *r = rx_ctx();
    if ((m_same_board ? !m_open_tx : !m_open_rx) || !s || len <= 0)
        return -1;

    while (m_rxfifo.size() - m_rxpos < (size_t)len * 2) {
        if (m_rx_cancel.load())
            return -1;
        // Radio samples needed for what is still owed, plus a margin for the filter.
        size_t owed   = (size_t)len * 2 - (m_rxfifo.size() - m_rxpos);
        int    need   = (int)((owed / 2) * m_rx.M() / (m_rx.L() ? m_rx.L() : 1)) + 64;

        m_rx_in.resize((size_t)need * 2);
        ssize_t got = rb_read(r, (int16_t *)m_rx_in.data(), (size_t)need);
        if (got < 0) {
            set_err("rb_read", (int)got);
            return (int)got;
        }
        if (got == 0) {
            // Nothing arrived within the receive timeout; let a cancel request land.
            usleep(500);
            continue;
        }

        // Compact the queue before growing it.
        if (m_rxpos > 0) {
            m_rxfifo.erase(m_rxfifo.begin(), m_rxfifo.begin() + (long)m_rxpos);
            m_rxpos = 0;
        }

        m_rx_out.resize((size_t)m_rx.max_out((int)got) * 2);
        int made = m_rx.push_int16(m_rx_in.data(), (int)got, m_rx_out.data());
        for (int i = 0; i < 2 * made; i++)
            m_rxfifo.push_back(m_rx_out[(size_t)i]);
    }

    memcpy(s, &m_rxfifo[m_rxpos], (size_t)len * sizeof(scmplx));
    m_rxpos += (size_t)len * 2;
    if (m_rxpos >= m_rxfifo.size()) {
        m_rxfifo.clear();
        m_rxpos = 0;
    }
    return len;
}

// Text of the last radio error.
const char *radioberry_error(void)
{
    return m_err;
}
