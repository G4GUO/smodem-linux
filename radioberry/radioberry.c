/* radioberry.c -- see radioberry.h.  Plain C99, no allocation, no globals.
 *
 * Wire format, from the daemon's handlePacket()/processPacket()/fillPacketToSend():
 *
 *   every datagram          1032 bytes
 *   header                  0xEF 0xFE 0x01 0x02 (host to radio), 0xEF 0xFE 0x01 0x06 (radio to host)
 *   sequence                4 bytes, big-endian
 *   two frames              at offset 8 and 520, 512 bytes each
 *     frame header          0x7F 0x7F 0x7F, one C0 byte, one 32-bit big-endian value
 *     C0                    bits 7..1 = register address, bit 0 = PTT (frame 0 only)
 *     frame body            63 sample groups of 8 bytes
 *
 *   transmit sample group   4 bytes envelope (the firmware discards them) then
 *                           I and Q as 16 bit big-endian.  126 samples per packet.
 *   receive sample group    6 bytes: I and Q as 24 bit big-endian, right-aligned
 *                           12 bit, then 2 spare bytes.  126 samples per packet at
 *                           nrx = 1, fewer at higher receiver counts.
 */
#include "radioberry.h"

#include <arpa/inet.h>
#include <errno.h>
#include <fcntl.h>
#include <netdb.h>
#include <netinet/in.h>
#include <poll.h>
#include <stdio.h>
#include <string.h>
#include <sys/socket.h>
#include <sys/time.h>
#include <time.h>
#include <unistd.h>

#define RB_FIFO_SECONDS 0.100 /* software model of the hardware FIFO              */
#define RB_MAX_RX_COPY 64     /* datagrams drained by rb_flush()                  */

static const int kRates[4] = {48000, 96000, 192000, 384000};

static void rb_sleep_ms(int ms)
{
    struct timespec ts;
    ts.tv_sec = ms / 1000;
    ts.tv_nsec = (long)(ms % 1000) * 1000000L;
    nanosleep(&ts, NULL);
}

static double now_s(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (double)ts.tv_sec + 1e-9 * (double)ts.tv_nsec;
}

static void put_be32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)(v >> 24);
    p[1] = (uint8_t)(v >> 16);
    p[2] = (uint8_t)(v >> 8);
    p[3] = (uint8_t)v;
}

/* One 512-byte frame: sync, C0, value, then as many sample groups as fit. */
static void put_frame(uint8_t *fr, uint8_t addr, int mox, uint32_t value,
                      const int16_t *iq, size_t nsamp)
{
    size_t i;

    fr[0] = 0x7F;
    fr[1] = 0x7F;
    fr[2] = 0x7F;
    fr[3] = (uint8_t)((addr << 1) | (mox ? 1 : 0));
    put_be32(fr + 4, value);

    memset(fr + 8, 0, 504);

    if (!iq)
        return;

    for (i = 0; i < 63 && i < nsamp; ++i) {
        uint8_t *g = fr + 8 + i * 8;
        const int16_t iv = iq[2 * i];
        const int16_t qv = (int16_t)-iq[2 * i + 1];   /* see the note in radioberry.h */
        /* 4 envelope bytes stay zero: the firmware reads and discards them. */
        g[4] = (uint8_t)((uint16_t)iv >> 8);
        g[5] = (uint8_t)((uint16_t)iv & 0xFF);
        g[6] = (uint8_t)((uint16_t)qv >> 8);
        g[7] = (uint8_t)((uint16_t)qv & 0xFF);
    }
}

/* Build and send one datagram.  Both frames carry samples and the same command,
 * because the daemon applies a command from each frame body and a register written
 * with a different value in frame 1 would undo frame 0. */
static int send_cmd(rb *r, uint8_t addr, uint32_t value, const int16_t *iq, size_t nsamp)
{
    uint8_t pkt[RB_PACKET_SIZE];
    ssize_t n;

    memset(pkt, 0, sizeof(pkt));
    pkt[0] = 0xEF;
    pkt[1] = 0xFE;
    pkt[2] = 0x01;
    pkt[3] = 0x02;
    put_be32(pkt + 4, r->seq++);

    put_frame(pkt + RB_FRAME_OFFSET, addr, r->keyed, value, iq, nsamp);
    put_frame(pkt + RB_FRAME_OFFSET + RB_FRAME_SIZE, addr, 0, value,
              iq ? iq + 2 * 63 : NULL, nsamp > 63 ? nsamp - 63 : 0);

    n = send(r->fd, pkt, sizeof(pkt), 0);
    if (n != (ssize_t)sizeof(pkt))
        return RB_ERR_SOCKET;
    ++r->tx_packets;
    return RB_OK;
}

static int set_nonblocking_fd(rb *r, int on)
{
    int fl = fcntl(r->fd, F_GETFL, 0);
    if (fl < 0)
        return RB_ERR_SOCKET;
    fl = on ? (fl | O_NONBLOCK) : (fl & ~O_NONBLOCK);
    if (fcntl(r->fd, F_SETFL, fl) < 0)
        return RB_ERR_SOCKET;
    return RB_OK;
}

/* ---------------------------------------------------------------- lifecycle */

int rb_open(rb *r, const char *ip, uint16_t port)
{
    struct sockaddr_in sa;
    struct hostent *he;
    int rcvbuf = 4 * 1024 * 1024;

    if (!r || !ip)
        return RB_ERR_ARG;

    memset(r, 0, sizeof(*r));
    r->fd = -1;
    r->blocking = 1;
    r->rate_hz = 48000;
    r->nrx = 1;
    r->rx_gain = 0x60;
    r->tx_drive = 0x40;
    r->freq_hz = 14000000;
    r->last_tick = now_s();

    memset(&sa, 0, sizeof(sa));
    sa.sin_family = AF_INET;
    sa.sin_port = htons(port ? port : RB_DEFAULT_PORT);
    if (inet_pton(AF_INET, ip, &sa.sin_addr) != 1) {
        he = gethostbyname(ip);
        if (!he || he->h_addrtype != AF_INET || !he->h_addr_list[0])
            return RB_ERR_ADDR;
        memcpy(&sa.sin_addr, he->h_addr_list[0], sizeof(sa.sin_addr));
    }

    r->fd = socket(AF_INET, SOCK_DGRAM, 0);
    if (r->fd < 0)
        return RB_ERR_SOCKET;

    /* The reply stream is bursty: two datagrams per 2.6 ms at 48 kHz, eight times
     * that at 384 kHz.  A small receive buffer loses them under any load. */
    setsockopt(r->fd, SOL_SOCKET, SO_RCVBUF, &rcvbuf, sizeof(rcvbuf));

    if (connect(r->fd, (struct sockaddr *)&sa, sizeof(sa)) < 0) {
        close(r->fd);
        r->fd = -1;
        return RB_ERR_SOCKET;
    }
    r->credit = RB_FIFO_SECONDS * r->rate_hz;
    return rb_start(r);
}

void rb_close(rb *r)
{
    if (!r)
        return;
    if (r->fd >= 0) {
        rb_stop(r);
        close(r->fd);
        r->fd = -1;
    }
}

int rb_start(rb *r)
{
    uint8_t pkt[4];

    if (!r || r->fd < 0)
        return RB_ERR_CLOSED;
    pkt[0] = 0xEF;
    pkt[1] = 0xFE;
    pkt[2] = 0x04;
    pkt[3] = 0x01;
    if (send(r->fd, pkt, sizeof(pkt), 0) != (ssize_t)sizeof(pkt))
        return RB_ERR_SOCKET;
    r->last_tick = now_s();
    return RB_OK;
}

int rb_stop(rb *r)
{
    uint8_t pkt[4];

    if (!r || r->fd < 0)
        return RB_ERR_CLOSED;
    pkt[0] = 0xEF;
    pkt[1] = 0xFE;
    pkt[2] = 0x04;
    pkt[3] = 0x00;
    if (send(r->fd, pkt, sizeof(pkt), 0) != (ssize_t)sizeof(pkt))
        return RB_ERR_SOCKET;
    return RB_OK;
}

int rb_discover(const char *ip, uint16_t port, rb_info *out, int timeout_ms)
{
    struct sockaddr_in sa;
    struct hostent *he;
    uint8_t req[60], rep[64];
    int fd, got;
    struct pollfd pfd;

    if (!ip || !out)
        return RB_ERR_ARG;

    memset(&sa, 0, sizeof(sa));
    sa.sin_family = AF_INET;
    sa.sin_port = htons(port ? port : RB_DEFAULT_PORT);
    if (inet_pton(AF_INET, ip, &sa.sin_addr) != 1) {
        he = gethostbyname(ip);
        if (!he || !he->h_addr_list[0])
            return RB_ERR_ADDR;
        memcpy(&sa.sin_addr, he->h_addr_list[0], sizeof(sa.sin_addr));
    }

    fd = socket(AF_INET, SOCK_DGRAM, 0);
    if (fd < 0)
        return RB_ERR_SOCKET;

    memset(req, 0, sizeof(req));
    req[0] = 0xEF;
    req[1] = 0xFE;
    req[2] = 0x02;
    if (sendto(fd, req, sizeof(req), 0, (struct sockaddr *)&sa, sizeof(sa)) < 0) {
        close(fd);
        return RB_ERR_SOCKET;
    }

    pfd.fd = fd;
    pfd.events = POLLIN;
    if (poll(&pfd, 1, timeout_ms) <= 0) {
        close(fd);
        return RB_ERR_TIMEOUT;
    }

    got = (int)recv(fd, rep, sizeof(rep), 0);
    close(fd);
    if (got < 22)
        return RB_ERR_TIMEOUT;

    memset(out, 0, sizeof(*out));
    memcpy(out->mac, rep + 3, 6);
    out->gateware_major = rep[9];
    out->board_id = rep[10];
    out->nrx = rep[19];
    out->gateware_minor = rep[21];
    snprintf(out->ip, sizeof(out->ip), "%s", ip);
    return RB_OK;
}

/* ---------------------------------------------------------------- configuration */

int rb_command(rb *r, uint8_t addr, uint32_t value)
{
    if (!r || r->fd < 0)
        return RB_ERR_CLOSED;
    return send_cmd(r, addr, value, NULL, 0);
}

int rb_set_sample_rate(rb *r, int hz)
{
    int i, ok = 0;
    uint32_t word;

    if (!r || r->fd < 0)
        return RB_ERR_CLOSED;
    for (i = 0; i < 4; ++i)
        if (kRates[i] == hz) {
            ok = 1;
            break;              /* keep the index: it is the rate code */
        }
    if (!ok)
        return RB_ERR_RATE;

    /* Bits: 31..24 rate code, bit 11 set above 48 kHz, bit 2 always, 5..3 (nrx - 1).
     * Measured on the bench: the gateware takes the word on the running stream, but
     * stopping the stream first makes it fall back to 48 kHz, so nothing here stops
     * it -- the word goes out, the stream restarts, and the word goes out again. */
    word = ((uint32_t)i << 24) | (((r->nrx - 1) & 0x7) << 3) | 0x4;
    if (hz > 48000)
        word |= 0x800;

    rb_command(r, 0x00, word);
    rb_sleep_ms(50);
    rb_start(r);
    rb_sleep_ms(50);
    r->rate_hz = hz;
    r->credit = RB_FIFO_SECONDS * hz;
    r->last_tick = now_s();
    r->pending_n = 0;
    r->pending_pos = 0;
    rb_sleep_ms(50);
    rb_command(r, 0x00, word);
    return RB_OK;
}

int rb_set_frequency(rb *r, int64_t hz)
{
    int rc;
    if (!r || r->fd < 0)
        return RB_ERR_CLOSED;
    if (hz < 0 || hz > 0xFFFFFFFFLL)
        return RB_ERR_ARG;
    /* Receive NCO (register 0x02) then transmit NCO (0x01): one frequency for both. */
    r->freq_hz = hz;
    rc = rb_command(r, 0x02, (uint32_t)hz);
    if (rc < 0)
        return rc;
    return rb_command(r, 0x01, (uint32_t)hz);
}

int rb_set_nco(rb *r, rb_nco which, int hz)
{
    if (!r || r->fd < 0)
        return RB_ERR_CLOSED;
    if (which == RB_NCO_TX)
        r->freq_hz = hz;
    return rb_command(r, which == RB_NCO_TX ? 0x01 : 0x02, (uint32_t)hz);
}

int rb_set_rx_gain(rb *r, int word)
{
    if (!r || r->fd < 0)
        return RB_ERR_CLOSED;
    if (word < 0 || word > 255)
        return RB_ERR_ARG;
    r->rx_gain = word;
    return rb_command(r, 0x0a, (uint32_t)word);
}

int rb_set_tx_drive(rb *r, int word)
{
    if (!r || r->fd < 0)
        return RB_ERR_CLOSED;
    if (word < 0 || word > 255)
        return RB_ERR_ARG;
    r->tx_drive = word;
    return rb_command(r, 0x09, (uint32_t)(word << 24));
}

int rb_set_amp(rb *r, int on)
{
    uint32_t v;
    if (!r || r->fd < 0)
        return RB_ERR_CLOSED;
    r->amp = on ? 1 : 0;
    /* Register 0x09 bits 11..10 hold the amplifier state with the drive word. */
    v = ((uint32_t)r->tx_drive << 24) | (on ? 0x300u : 0u);
    return rb_command(r, 0x09, v);
}

int rb_set_nrx(rb *r, int nrx)
{
    uint32_t word;
    if (!r || r->fd < 0)
        return RB_ERR_CLOSED;
    if (nrx < 1 || nrx > 4)
        return RB_ERR_ARG;
    r->nrx = nrx;
    word = (((r->rate_hz == 96000) ? 1u : (r->rate_hz == 192000) ? 2u
             : (r->rate_hz == 384000) ? 3u : 0u) << 24) |
           (((uint32_t)(nrx - 1) & 0x7) << 3);
    if (r->rate_hz > 48000)
        word |= 0x800;
    if (r->rate_hz == 48000)
        word |= 0x4;
    return rb_command(r, 0x00, word);
}

int rb_set_filter(rb *r, int adc, int hz)
{
    if (!r || r->fd < 0)
        return RB_ERR_CLOSED;
    if (adc < 0 || adc > 1 || hz < 0)
        return RB_ERR_ARG;
    return rb_command(r, (uint8_t)(0x08 + adc), (uint32_t)hz);
}

int rb_set_ptt(rb *r, int on)
{
    if (!r || r->fd < 0)
        return RB_ERR_CLOSED;
    if (!on)
        rb_tx_flush(r);          /* the tail of the transmission goes out before unkey */
    r->keyed = on ? 1 : 0;
    return send_cmd(r, 0x01, (uint32_t)r->freq_hz, NULL, 0);
}

int rb_set_ptt_hold(rb *r, int hold)
{
    if (!r)
        return RB_ERR_ARG;
    r->ptt_hold = hold ? 1 : 0;
    return RB_OK;
}

int rb_set_recv_timeout(rb *r, int ms)
{
    struct timeval tv;

    if (!r || r->fd < 0)
        return RB_ERR_CLOSED;
    tv.tv_sec = ms / 1000;
    tv.tv_usec = (ms % 1000) * 1000;
    if (setsockopt(r->fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv)) < 0)
        return RB_ERR_SOCKET;
    return RB_OK;
}

int rb_set_blocking(rb *r, int blocking)
{
    if (!r || r->fd < 0)
        return RB_ERR_CLOSED;
    r->blocking = blocking ? 1 : 0;
    return set_nonblocking_fd(r, !r->blocking);
}

/* ---------------------------------------------------------------- receive */

/* Decode one 1032-byte reply into r->pending.  Returns the sample count. */
static size_t decode_packet(rb *r, const uint8_t *pkt, ssize_t len)
{
    const int stride = 8 + (r->nrx - 1) * 6;
    const int per_frame = 504 / stride;
    size_t n = 0;
    int frame, i;

    if (len != RB_PACKET_SIZE || pkt[0] != 0xEF || pkt[1] != 0xFE ||
        pkt[2] != 0x01 || pkt[3] != 0x06) {
        ++r->rx_dropped;
        return 0;
    }

    for (frame = 0; frame < 2; ++frame) {
        /* 8 bytes of packet header, then each frame is 8 bytes of sync/C0/value and
         * 504 bytes of sample groups.  The first sample of frame 0 is at byte 16. */
        const uint8_t *body = pkt + 16 + frame * RB_FRAME_SIZE;
        for (i = 0; i < per_frame; ++i) {
            const uint8_t *g = body + i * stride;
            int32_t iv = ((int32_t)g[0] << 16) | ((int32_t)g[1] << 8) | g[2];
            int32_t qv = ((int32_t)g[3] << 16) | ((int32_t)g[4] << 8) | g[5];
            /* 24-bit big-endian, right-aligned 12-bit: take the top 12, scale to 16. */
            iv = (iv >> 12) << 4;
            qv = (qv >> 12) << 4;
            r->pending[2 * n] = (int16_t)iv;
            r->pending[2 * n + 1] = (int16_t)(-qv);   /* see the note in radioberry.h */
            ++n;
            if (n >= RB_SAMPLES_PER_PACKET)
                break;
        }
    }

    ++r->rx_packets;
    return n;
}

int rb_wait(rb *r, int timeout_ms)
{
    struct pollfd pfd;
    int rc;

    if (!r || r->fd < 0)
        return RB_ERR_CLOSED;
    pfd.fd = r->fd;
    pfd.events = POLLIN;
    rc = poll(&pfd, 1, timeout_ms);
    if (rc < 0)
        return errno == EINTR ? 0 : RB_ERR_SOCKET;
    return rc > 0 ? 1 : 0;
}

ssize_t rb_read(rb *r, int16_t *iq, size_t max)
{
    uint8_t pkt[RB_PACKET_SIZE];
    size_t got = 0;

    if (!r || !iq || r->fd < 0)
        return RB_ERR_ARG;
    if (max == 0)
        return 0;

    for (;;) {
        /* Hand out whatever the last datagram left behind. */
        if (r->pending_pos < r->pending_n) {
            size_t avail = r->pending_n - r->pending_pos;
            size_t want = max - got;
            size_t n = avail < want ? avail : want;
            memcpy(iq + 2 * got, r->pending + 2 * r->pending_pos, 2 * n * sizeof(int16_t));
            r->pending_pos += n;
            got += n;
            if (got == max)
                return (ssize_t)got;
            continue;
        }

        /* A short read is normal: in blocking mode hand back what we have rather
         * than waiting for a full block nobody promised. */
        if (r->blocking && got > 0)
            return (ssize_t)got;

        {
            ssize_t len = recv(r->fd, pkt, sizeof(pkt),
                               r->blocking ? 0 : MSG_DONTWAIT);
            if (len < 0) {
                if (errno == EAGAIN || errno == EWOULDBLOCK)
                    return (ssize_t)got;
                if (errno == EINTR)
                    continue;
                return RB_ERR_SOCKET;
            }
            r->pending_pos = 0;
            r->pending_n = decode_packet(r, pkt, len);
            if (r->pending_n == 0 && !r->blocking)
                return (ssize_t)got;
        }
    }
}

int rb_flush(rb *r)
{
    uint8_t pkt[RB_PACKET_SIZE];
    int i;

    if (!r || r->fd < 0)
        return RB_ERR_CLOSED;
    r->pending_n = r->pending_pos = 0;
    for (i = 0; i < RB_MAX_RX_COPY; ++i)
        if (recv(r->fd, pkt, sizeof(pkt), MSG_DONTWAIT) < 0)
            break;
    return RB_OK;
}

/* ---------------------------------------------------------------- transmit */

/* Send the first packet held in the carry buffer. */
static int pump_carry(rb *r)
{
    if (r->carry_n < RB_SAMPLES_PER_PACKET)
        return RB_OK;

    r->keyed = 1;
    if (send_cmd(r, 0x01, (uint32_t)r->freq_hz, r->carry,
                 RB_SAMPLES_PER_PACKET) < 0)
        return RB_ERR_SOCKET;
    return RB_OK;
}

int rb_tx_flush(rb *r)
{
    if (!r || r->fd < 0)
        return RB_ERR_ARG;
    if (r->carry_n == 0)
        return RB_OK;

    /* End of a transmission: the remainder is padded with silence, which is silence at
     * the end of the signal rather than a hole in the middle of it. */
    memset(r->carry + 2 * r->carry_n, 0,
           (RB_SAMPLES_PER_PACKET - r->carry_n) * 2 * sizeof(int16_t));
    r->keyed = 1;
    if (send_cmd(r, 0x01, (uint32_t)r->freq_hz, r->carry,
                 RB_SAMPLES_PER_PACKET) < 0)
        return RB_ERR_SOCKET;
    r->carry_n = 0;
    return RB_OK;
}

ssize_t rb_write(rb *r, const int16_t *iq, size_t n)
{
    double t, room;
    size_t sent = 0, have;
    int i;

    if (!r || !iq || r->fd < 0)
        return RB_ERR_ARG;

    for (;;) {
        t = now_s();
        room = r->credit + (t - r->last_tick) * (double)r->rate_hz;
        if (room > RB_FIFO_SECONDS * r->rate_hz)
            room = RB_FIFO_SECONDS * r->rate_hz;
        r->credit = room;
        r->last_tick = t;

        /* Top the carry buffer up and send whole packets out of it.  Every packet is
         * full, so the sample stream the radio plays is continuous across calls. */
        while (r->credit >= (double)RB_SAMPLES_PER_PACKET) {
            have = r->carry_n;
            if (have < RB_SAMPLES_PER_PACKET && sent < n) {
                size_t want = RB_SAMPLES_PER_PACKET - have;
                size_t take = n - sent < want ? n - sent : want;
                memcpy(r->carry + 2 * have, iq + 2 * sent, take * 2 * sizeof(int16_t));
                r->carry_n = have = have + take;
                sent += take;
            }
            if (have < RB_SAMPLES_PER_PACKET)
                break;
            if (pump_carry(r) < 0)
                return sent ? (ssize_t)sent : RB_ERR_SOCKET;
            memmove(r->carry, r->carry + 2 * RB_SAMPLES_PER_PACKET,
                    (r->carry_n - RB_SAMPLES_PER_PACKET) * 2 * sizeof(int16_t));
            r->carry_n -= RB_SAMPLES_PER_PACKET;
            r->credit -= (double)RB_SAMPLES_PER_PACKET;
        }

        if (sent == n)
            break;
        if (!r->blocking) {
            ++r->tx_short;
            break;
        }
        /* Blocking: sleep for the fraction of a packet still owed. */
        {
            double need = (double)(n - sent) - r->credit;
            if (need < 1.0)
                need = 1.0;
            if (need > (double)RB_SAMPLES_PER_PACKET)
                need = (double)RB_SAMPLES_PER_PACKET;
            {
                struct timespec ts;
                double sec = need / (double)r->rate_hz;
                ts.tv_sec = (time_t)sec;
                ts.tv_nsec = (long)((sec - (double)ts.tv_sec) * 1e9);
                nanosleep(&ts, NULL);
            }
        }
    }

    /* Unkey after the last packet, so the radio does not hold the PA keyed.  Repeated,
     * because the daemon debounces register writes and can drop a single one.  In hold
     * mode the caller is streaming and wants the carrier to stay up, so none of this
     * happens; rb_set_ptt(r, 0) ends the transmission instead. */
    if (!r->ptt_hold) {
        rb_tx_flush(r);
        r->keyed = 0;
        for (i = 0; i < 6; ++i) {
            struct timespec ts = {0, 10 * 1000 * 1000};
            send_cmd(r, 0x01, (uint32_t)r->freq_hz, NULL, 0);
            nanosleep(&ts, NULL);
        }
    }
    return (ssize_t)sent;
}

/* ---------------------------------------------------------------- misc */

const char *rb_version(void) { return "radioberry 0.1 (C99, Protocol 1)"; }

const char *rb_strerror(int code)
{
    switch (code) {
    case RB_OK: return "ok";
    case RB_ERR_ARG: return "bad argument";
    case RB_ERR_SOCKET: return "socket error";
    case RB_ERR_ADDR: return "address did not resolve";
    case RB_ERR_RATE: return "sample rate not supported by the gateware";
    case RB_ERR_TIMEOUT: return "timed out";
    case RB_ERR_SHORT: return "write could not be paced";
    case RB_ERR_CLOSED: return "context is not open";
    default: return "unknown error";
    }
}
