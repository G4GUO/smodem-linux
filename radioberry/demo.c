/* demo.c -- the small program that exercises the library by hand.
 *
 *   demo discover <ip>
 *   demo rx <ip> [seconds] [rate]
 *   demo tx <ip> <tone_hz> [seconds] [rate] [tune_hz]
 *   demo loop <ip> [seconds]        read non-blocking and report what arrives
 *
 * Build:  make        (or: cc -std=c99 -O2 -Wall demo.c radioberry.c -lm -o demo)
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#include "radioberry.h"

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

#define MAX_BLOCK 4096

static double now_s(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (double)ts.tv_sec + 1e-9 * (double)ts.tv_nsec;
}

static int cmd_discover(const char *ip)
{
    rb_info info;
    int rc = rb_discover(ip, 0, &info, 1000);
    if (rc < 0) {
        printf("discover %s: %s\n", ip, rb_strerror(rc));
        return 1;
    }
    printf("%s: mac %02X:%02X:%02X:%02X:%02X:%02X board 0x%02X nrx %u "
           "gateware %u.%u\n",
           info.ip, info.mac[0], info.mac[1], info.mac[2], info.mac[3], info.mac[4],
           info.mac[5], info.board_id, info.nrx, info.gateware_major,
           info.gateware_minor);
    return 0;
}

static int cmd_rx(const char *ip, double secs, int rate)
{
    static rb r;
    static int16_t buf[MAX_BLOCK * 2];
    long total = 0;
    double t0, rms = 0.0, peak = 0.0;
    int rc;

    rc = rb_open(&r, ip, 0);
    if (rc < 0) {
        printf("open: %s\n", rb_strerror(rc));
        return 1;
    }
    rb_set_sample_rate(&r, rate);
    rb_set_frequency(&r, 14000000);
    rb_set_rx_gain(&r, 0x60);
    rb_flush(&r);

    t0 = now_s();
    while (now_s() - t0 < secs) {
        ssize_t n = rb_read(&r, buf, 1024);
        ssize_t i;
        if (n < 0) {
            printf("read: %s\n", rb_strerror((int)n));
            break;
        }
        for (i = 0; i < 2 * n; i++) {
            double v = buf[i];
            rms += v * v;
            if (fabs(v) > peak)
                peak = fabs(v);
        }
        total += (long)n;
    }

    printf("rx %s: %ld samples in %.2fs = %.0f Sa/s, rms %.1f, peak %.0f, packets %lu "
           "dropped %lu\n",
           ip, total, secs, (double)total / secs, sqrt(rms / (double)(2 * total)),
           peak, r.rx_packets, r.rx_dropped);
    rb_close(&r);
    return 0;
}

static int cmd_tx(const char *ip, double tone_hz, double secs, int rate, int64_t tune)
{
    static rb r;
    static int16_t buf[MAX_BLOCK * 2];
    double phase = 0.0, inc = 2.0 * M_PI * tone_hz / (double)rate;
    double t0;
    long sent = 0;
    int rc;

    rc = rb_open(&r, ip, 0);
    if (rc < 0) {
        printf("open: %s\n", rb_strerror(rc));
        return 1;
    }
    rb_set_sample_rate(&r, rate);
    rb_set_frequency(&r, tune);
    rb_flush(&r);

    t0 = now_s();
    while (now_s() - t0 < secs) {
        int i;
        for (i = 0; i < MAX_BLOCK; i++) {
            /* Amplitude is deliberately small: the bench is a cable with a 36 dB pad
             * but the transmitter is still into a load, and full scale on a 12-bit
             * converter is not what a receiver 36 dB away wants to see. */
            buf[2 * i] = (int16_t)(6000.0 * cos(phase));
            buf[2 * i + 1] = (int16_t)(6000.0 * sin(phase));
            phase += inc;
            if (phase > 2.0 * M_PI)
                phase -= 2.0 * M_PI;
        }
        sent += (long)rb_write(&r, buf, MAX_BLOCK);
    }

    printf("tx %s: %ld samples at %.0f Hz tone, %.0f Sa/s, %lu packets\n", ip, sent,
           tone_hz, (double)rate, r.tx_packets);
    rb_close(&r);
    return 0;
}

static int cmd_loop(const char *ip, double secs)
{
    static rb r;
    static int16_t buf[MAX_BLOCK * 2];
    long total = 0, calls = 0, zeros = 0;
    double t0, t;

    if (rb_open(&r, ip, 0) < 0)
        return 1;
    rb_set_sample_rate(&r, 48000);
    rb_set_frequency(&r, 14000000);
    rb_set_blocking(&r, 0);
    rb_flush(&r);

    t0 = now_s();
    while ((t = now_s() - t0) < secs) {
        ssize_t n = rb_read(&r, buf, MAX_BLOCK / 2);
        ++calls;
        if (n == 0)
            ++zeros;
        else if (n > 0)
            total += (long)n;
    }
    printf("loop %s: %ld samples, %ld calls, %ld empty, %.0f Sa/s, packets %lu\n", ip,
           total, calls, zeros, (double)total / secs, r.rx_packets);
    rb_close(&r);
    return 0;
}

/* Capture for `secs` and report the strongest frequency in the baseband, by a coarse
 * Goertzel sweep at 1 Hz steps over +-3 kHz.  This is how the transmit and receive
 * paths are proved against each other: send a tone from one board, look for it here. */
static int cmd_tone(const char *ip, double secs)
{
    static rb r;
    static int16_t buf[48000 * 2];
    long total = 0;
    double t0, peak = 0.0, peak_hz = 0.0;
    int hz;

    if (rb_open(&r, ip, 0) < 0) {
        printf("open failed\n");
        return 1;
    }
    rb_set_sample_rate(&r, 48000);
    rb_set_frequency(&r, 14000000);
    rb_set_rx_gain(&r, 0x60);
    rb_flush(&r);

    t0 = now_s();
    while (now_s() - t0 < secs && total < 48000) {
        ssize_t n = rb_read(&r, buf + 2 * total, (size_t)(48000 - total));
        if (n > 0)
            total += (long)n;
    }

    for (hz = -3000; hz <= 3000; ++hz) {
        double w = 2.0 * M_PI * (double)hz / 48000.0;
        double c = 2.0 * cos(w), s1 = 0.0, s2 = 0.0, mag;
        long i;
        for (i = 0; i < total; ++i) {
            double s0 = buf[2 * i] + c * s1 - s2;
            s2 = s1;
            s1 = s0;
        }
        mag = s1 * s1 + s2 * s2 - c * s1 * s2;
        if (mag > peak) {
            peak = mag;
            peak_hz = (double)hz;
        }
    }

    printf("tone %s: %ld samples, strongest %.0f Hz, magnitude %.3e\n", ip, total,
           peak_hz, peak);
    rb_close(&r);
    return 0;
}

/* Capture raw interleaved int16 to a file, so the spectrum can be examined offline. */
static int cmd_capture(const char *ip, double secs, const char *path, int64_t freq, int gain)
{
    static rb r;
    static int16_t buf[4096 * 2];
    FILE *f;
    long total = 0;
    double t0;

    if (rb_open(&r, ip, 0) < 0) {
        printf("open failed\n");
        return 1;
    }
    rb_set_sample_rate(&r, 48000);
    rb_set_frequency(&r, freq);
    rb_set_rx_gain(&r, gain);
    rb_flush(&r);
    f = fopen(path, "wb");
    if (!f) {
        printf("cannot open %s\n", path);
        rb_close(&r);
        return 1;
    }
    t0 = now_s();
    while (now_s() - t0 < secs) {
        ssize_t n = rb_read(&r, buf, 4096);
        if (n > 0) {
            fwrite(buf, sizeof(int16_t), (size_t)(2 * n), f);
            total += (long)n;
        }
    }
    fclose(f);
    printf("capture %s: %ld samples -> %s\n", ip, total, path);
    rb_close(&r);
    return 0;
}

int main(int argc, char **argv)
{
    if (argc < 3) {
        printf("usage:\n"
               "  %s discover <ip>\n"
               "  %s rx <ip> [secs] [rate]\n"
               "  %s tone <ip> [secs]\n"
               "  %s capture <ip> <secs> <file>\n"
               "  %s loop <ip> [secs]\n"
               "  %s tx <ip> <tone_hz> [secs] [rate] [tune_hz]\n",
               argv[0], argv[0], argv[0], argv[0], argv[0], argv[0]);
        return 2;
    }
    if (strcmp(argv[1], "discover") == 0)
        return cmd_discover(argv[2]);
    if (strcmp(argv[1], "rx") == 0)
        return cmd_rx(argv[2], argc > 3 ? atof(argv[3]) : 2.0,
                      argc > 4 ? atoi(argv[4]) : 48000);
    if (strcmp(argv[1], "tone") == 0)
        return cmd_tone(argv[2], argc > 3 ? atof(argv[3]) : 2.0);
    if (strcmp(argv[1], "capture") == 0 && argc > 4)
        return cmd_capture(argv[2], atof(argv[3]), argv[4],
                           argc > 5 ? atoll(argv[5]) : 14000000,
                           argc > 6 ? atoi(argv[6]) : 0x60);
    if (strcmp(argv[1], "loop") == 0)
        return cmd_loop(argv[2], argc > 3 ? atof(argv[3]) : 2.0);
    if (strcmp(argv[1], "tx") == 0 && argc > 3)
        return cmd_tx(argv[2], atof(argv[3]), argc > 4 ? atof(argv[4]) : 2.0,
                      argc > 5 ? atoi(argv[5]) : 48000,
                      argc > 6 ? atoll(argv[6]) : 14000000);
    printf("unknown command %s\n", argv[1]);
    return 2;
}
