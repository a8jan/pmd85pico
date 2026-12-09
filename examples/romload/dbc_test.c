/*
 * The DBC module alone (core/pmd85/dbc.c), no sockets:
 *
 *   1. the firmware's own frames (the vectors from its encoder) decode, and
 *      dbc_encode reproduces them byte for byte; descriptor chains longer
 *      than the firmware sends, and ones that run off the packet;
 *   2. the demux: frames split at every byte boundary, escaped C0/DB in the
 *      data, DriveWire bytes around and between frames in order, C0 that is
 *      not a frame passing through, bad checksums and lengths passing
 *      through, END END, and an unterminated capture after 50 ms;
 *   3. the push protocol against a fake sink: what is ACKed, what NAKed, and
 *      that only a complete push commits, exactly once.
 *
 * Copyright (C) 2026 Jan Krupa, FujiNet Go contributors
 * SPDX-License-Identifier: MIT
 *
 * Permission is hereby granted, free of charge, to any person obtaining a copy
 * of this software and associated documentation files (the "Software"), to
 * deal in the Software without restriction, including without limitation the
 * rights to use, copy, modify, merge, publish, distribute, sublicense, and/or
 * sell copies of the Software, and to permit persons to whom the Software is
 * furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included in
 * all copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 * AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING
 * FROM, OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS
 * IN THE SOFTWARE.
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "dbc.h"

static int failures;
#define CHECK(cond, ...) do { if (!(cond)) { fprintf(stderr, "FAIL: " __VA_ARGS__); fputc('\n', stderr); failures++; } } while (0)

/* ---- the vectors -------------------------------------------------------------- */

static const uint8_t V_OPEN_32K[]  = { 0xC0, 0xFF, 0x4F, 0x0D, 0x00, 0xE1, 0x05, 0x00, 0x00, 0x00, 0x00, 0x80, 0x00, 0x00, 0xC0 };
static const uint8_t V_OPEN_512K[] = { 0xC0, 0xFF, 0x4F, 0x0D, 0x00, 0x69, 0x05, 0x00, 0x00, 0x00, 0x00, 0x00, 0x08, 0x00, 0xC0 };
static const uint8_t V_OPEN_4K[]   = { 0xC0, 0xFF, 0x4F, 0x0D, 0x00, 0x71, 0x05, 0x00, 0x00, 0x00, 0x00, 0x10, 0x00, 0x00, 0xC0 };
static const uint8_t V_WRITE_ESC[] = { 0xC0, 0xFF, 0x57, 0x0B, 0x00, 0x65, 0x00, 0x11, 0x22, 0xDB, 0xDC, 0xDB, 0xDD, 0x33, 0xC0 };
static const uint8_t V_CLOSE[]     = { 0xC0, 0xFF, 0x43, 0x06, 0x00, 0x49, 0x00, 0xC0 };
static const uint8_t V_CLOSE_ABORT[] = { 0xC0, 0xFF, 0x43, 0x07, 0x00, 0x4B, 0x00, 0x01, 0xC0 };
static const uint8_t V_RESET[]     = { 0xC0, 0xFF, 0xFF, 0x06, 0x00, 0x06, 0x00, 0xC0 };
static const uint8_t ESC_DATA[]    = { 0x11, 0x22, 0xC0, 0xDB, 0x33 };

static void open_data(uint8_t *d, uint8_t mapper, uint32_t size)
{
    d[0] = mapper;
    d[1] = (uint8_t)size;
    d[2] = (uint8_t)(size >> 8);
    d[3] = (uint8_t)(size >> 16);
    d[4] = (uint8_t)(size >> 24);
}

static int enc_open(uint8_t *w, size_t max, uint32_t segment, uint8_t mapper, uint32_t size)
{
    uint8_t d[5];
    open_data(d, mapper, size);
    return dbc_encode(DBC_SEGMENT_OPEN, &segment, 1, 2, d, 5, w, max);
}

static void test_vectors(void)
{
    static uint8_t w[DBC_MAX_WIRE];
    static dbc_packet p;
    uint8_t ff[512];
    int n;

    struct { const uint8_t *v; size_t n; uint32_t size; } opens[] = {
        { V_OPEN_32K, sizeof V_OPEN_32K, 32768 },
        { V_OPEN_512K, sizeof V_OPEN_512K, 524288 },
        { V_OPEN_4K, sizeof V_OPEN_4K, 4096 },
    };
    for (size_t i = 0; i < 3; i++) {
        CHECK(dbc_decode(opens[i].v, opens[i].n, &p) == 0, "OPEN %u does not decode", opens[i].size);
        CHECK(p.command == DBC_SEGMENT_OPEN && p.nparams == 1 && p.params[0] == 0 && p.len == 5 &&
              p.data[0] == 0 && (uint32_t)(p.data[1] | p.data[2] << 8 | p.data[3] << 16 |
                                           (uint32_t)p.data[4] << 24) == opens[i].size,
              "OPEN %u decoded wrong", opens[i].size);
        n = enc_open(w, sizeof w, 0, 0, opens[i].size);
        CHECK(n == (int)opens[i].n && memcmp(w, opens[i].v, opens[i].n) == 0,
              "OPEN %u encodes differently", opens[i].size);
    }

    CHECK(dbc_decode(V_WRITE_ESC, sizeof V_WRITE_ESC, &p) == 0 && p.command == DBC_SEGMENT_WRITE &&
          p.nparams == 0 && p.len == 5 && memcmp(p.data, ESC_DATA, 5) == 0, "WRITE with escapes");
    n = dbc_encode(DBC_SEGMENT_WRITE, NULL, 0, 0, ESC_DATA, 5, w, sizeof w);
    CHECK(n == (int)sizeof V_WRITE_ESC && memcmp(w, V_WRITE_ESC, (size_t)n) == 0, "WRITE encodes differently");

    memset(ff, 0xFF, sizeof ff);
    n = dbc_encode(DBC_SEGMENT_WRITE, NULL, 0, 0, ff, 512, w, sizeof w);
    CHECK(n == 520 && w[0] == 0xC0 && w[1] == 0xFF && w[2] == 0x57 && w[3] == 0x06 &&
          w[4] == 0x02 && w[5] == 0x5F && w[519] == 0xC0, "WRITE 512 x FF header");
    CHECK(dbc_decode(w, (size_t)n, &p) == 0 && p.len == 512 && memcmp(p.data, ff, 512) == 0,
          "WRITE 512 x FF round trip");

    CHECK(dbc_decode(V_CLOSE, sizeof V_CLOSE, &p) == 0 && p.command == DBC_SEGMENT_CLOSE && p.len == 0, "CLOSE");
    n = dbc_encode(DBC_SEGMENT_CLOSE, NULL, 0, 0, NULL, 0, w, sizeof w);
    CHECK(n == (int)sizeof V_CLOSE && memcmp(w, V_CLOSE, (size_t)n) == 0, "CLOSE encodes differently");
    CHECK(dbc_decode(V_CLOSE_ABORT, sizeof V_CLOSE_ABORT, &p) == 0 && p.len == 1 && p.data[0] == 1, "CLOSE 01");
    CHECK(dbc_decode(V_RESET, sizeof V_RESET, &p) == 0 && p.command == DBC_FUJI_RESET, "FUJI_RESET");

    /* the replies are frames of their own */
    CHECK(dbc_decode(DBC_ACK, DBC_REPLY_LEN, &p) == 0 && p.command == DBC_ACK_CMD && p.len == 0, "ACK");
    CHECK(dbc_decode(DBC_NAK, DBC_REPLY_LEN, &p) == 0 && p.command == DBC_NAK_CMD && p.len == 0, "NAK");
    n = dbc_encode(DBC_ACK_CMD, NULL, 0, 0, NULL, 0, w, sizeof w);
    CHECK(n == DBC_REPLY_LEN && memcmp(w, DBC_ACK, DBC_REPLY_LEN) == 0, "ACK encodes differently");

    /* broken frames */
    {
        uint8_t bad[sizeof V_CLOSE];
        memcpy(bad, V_CLOSE, sizeof bad);
        bad[5] ^= 1;
        CHECK(dbc_decode(bad, sizeof bad, &p) != 0, "a bad checksum decodes");
        memcpy(bad, V_CLOSE, sizeof bad);
        bad[3] = 0x07;
        CHECK(dbc_decode(bad, sizeof bad, &p) != 0, "a bad length decodes");
        uint8_t esc[] = { 0xC0, 0xFF, 0x57, 0x08, 0x00, 0x00, 0x00, 0xDB, 0x01, 0xC0 };
        CHECK(dbc_decode(esc, sizeof esc, &p) != 0, "an invalid escape decodes");
    }
}

/* ---- descriptor chains -------------------------------------------------------
 * The firmware's own frames carry one descriptor; a chain is read in place
 * (descriptor d is byte 5 + d), however long. */

/* An unescaped packet (length and checksum filled in) onto the wire. */
static size_t wrap(uint8_t *u, size_t n, uint8_t *w)
{
    size_t k = 0;
    u[2] = (uint8_t)n;
    u[3] = (uint8_t)(n >> 8);
    u[4] = 0;
    u[4] = dbc_checksum(u, n);
    w[k++] = DBC_SLIP_END;
    for (size_t i = 0; i < n; i++) {
        if (u[i] == DBC_SLIP_END || u[i] == DBC_SLIP_ESC) {
            w[k++] = DBC_SLIP_ESC;
            w[k++] = u[i] == DBC_SLIP_END ? DBC_SLIP_ESC_END : DBC_SLIP_ESC_ESC;
        } else {
            w[k++] = u[i];
        }
    }
    w[k++] = DBC_SLIP_END;
    return k;
}

static void test_descriptors(void)
{
    static dbc_packet p;
    static uint8_t u[DBC_MAX_PACKET], w[DBC_MAX_WIRE];
    size_t n;

    /* two descriptors: one 1-byte field, then one 2-byte field */
    {
        const uint8_t pkt[] = { 0xFF, 0x4F, 0, 0, 0, 0x81, 0x05, 0x11, 0x33, 0x22, 0xAA, 0xBB };
        memcpy(u, pkt, sizeof pkt);
        n = wrap(u, sizeof pkt, w);
        CHECK(dbc_decode(w, n, &p) == 0, "a two-descriptor chain does not decode");
        CHECK(p.nparams == 2 && p.params[0] == 0x11 && p.params[1] == 0x2233,
              "two-descriptor params: %d, %lX %lX", p.nparams,
              (unsigned long)p.params[0], (unsigned long)p.params[1]);
        CHECK(p.len == 2 && p.data[0] == 0xAA && p.data[1] == 0xBB, "two-descriptor data");
    }
    /* a long chain of descriptors with no fields, then the data */
    {
        const size_t chain = 600;
        memset(u, 0, sizeof u);
        u[0] = 0xFF;
        u[1] = 0x57;
        memset(u + 5, 0x80, chain - 1);
        u[5 + chain - 1] = 0x00;
        u[5 + chain] = 1;
        u[5 + chain + 1] = 2;
        u[5 + chain + 2] = 3;
        n = wrap(u, 5 + chain + 3, w);
        CHECK(dbc_decode(w, n, &p) == 0, "a %zu-descriptor chain does not decode", chain);
        CHECK(p.nparams == 0 && p.len == 3 && p.data[0] == 1 && p.data[2] == 3,
              "long chain: %d params, %zu B of data", p.nparams, p.len);
    }
    /* the chain promises another descriptor the packet does not have */
    {
        const uint8_t pkt[] = { 0xFF, 0x4F, 0, 0, 0, 0x80, 0x80 };
        memcpy(u, pkt, sizeof pkt);
        n = wrap(u, sizeof pkt, w);
        CHECK(dbc_decode(w, n, &p) != 0, "a chain running off the end decodes");
    }
    /* more fields than DBC_MAX_PARAMS */
    {
        const uint8_t pkt[] = { 0xFF, 0x4F, 0, 0, 0, 0x84, 0x84, 0x04,
                                1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12 };
        memcpy(u, pkt, sizeof pkt);
        n = wrap(u, sizeof pkt, w);
        CHECK(dbc_decode(w, n, &p) != 0, "12 params decode");
    }
    /* a field running off the end */
    {
        const uint8_t pkt[] = { 0xFF, 0x4F, 0, 0, 0, 0x07, 1, 2 };
        memcpy(u, pkt, sizeof pkt);
        n = wrap(u, sizeof pkt, w);
        CHECK(dbc_decode(w, n, &p) != 0, "a short 4-byte field decodes");
    }
}

/* ---- the demux ---------------------------------------------------------------- */

typedef struct {
    uint8_t cpu[8192];
    size_t ncpu;
    int frames;
    uint8_t cmd[64];
    size_t len[64];
} collect;

static void on_cpu(void *ctx, const uint8_t *b, size_t n)
{
    collect *c = ctx;
    if (c->ncpu + n <= sizeof c->cpu)
        memcpy(c->cpu + c->ncpu, b, n);
    c->ncpu += n;
}

static void on_frame(void *ctx, const dbc_packet *p, const uint8_t *wire, size_t n)
{
    collect *c = ctx;
    dbc_packet again;
    if (dbc_decode(wire, n, &again) != 0 || again.command != p->command)
        c->frames += 1000;   /* the raw frame handed on must be the frame */
    if (c->frames < 64) {
        c->cmd[c->frames] = p->command;
        c->len[c->frames] = p->len;
    }
    c->frames++;
}

static void feed_split(dbc_demux *d, collect *c, const uint8_t *s, size_t n, size_t at)
{
    dbc_demux_feed(d, s, at, 0, on_cpu, on_frame, c);
    dbc_demux_feed(d, s + at, n - at, 0, on_cpu, on_frame, c);
}

static void test_demux(void)
{
    static dbc_demux d;
    static collect c;
    uint8_t s[256];
    size_t n = 0;

    /* DriveWire, a frame, DriveWire, a frame with escapes, DriveWire */
    const uint8_t dw1[] = { 0x01, 0x23, 0x45 }, dw2[] = { 0x67 }, dw3[] = { 0x89, 0xAB };
    memcpy(s + n, dw1, 3); n += 3;
    memcpy(s + n, V_OPEN_32K, sizeof V_OPEN_32K); n += sizeof V_OPEN_32K;
    memcpy(s + n, dw2, 1); n += 1;
    memcpy(s + n, V_WRITE_ESC, sizeof V_WRITE_ESC); n += sizeof V_WRITE_ESC;
    memcpy(s + n, dw3, 2); n += 2;
    const uint8_t want_cpu[] = { 0x01, 0x23, 0x45, 0x67, 0x89, 0xAB };

    for (size_t at = 0; at <= n; at++) {
        memset(&c, 0, sizeof c);
        dbc_demux_reset(&d);
        feed_split(&d, &c, s, n, at);
        CHECK(c.frames == 2 && c.cmd[0] == DBC_SEGMENT_OPEN && c.cmd[1] == DBC_SEGMENT_WRITE &&
              c.len[1] == 5, "split at %zu: %d frames", at, c.frames);
        CHECK(c.ncpu == sizeof want_cpu && memcmp(c.cpu, want_cpu, sizeof want_cpu) == 0,
              "split at %zu: the CPU got %zu bytes, not the DriveWire ones in order", at, c.ncpu);
        CHECK(!dbc_demux_capturing(&d), "split at %zu: still capturing", at);
    }
    /* and a byte at a time */
    memset(&c, 0, sizeof c);
    dbc_demux_reset(&d);
    for (size_t i = 0; i < n; i++)
        dbc_demux_feed(&d, s + i, 1, 0, on_cpu, on_frame, &c);
    CHECK(c.frames == 2 && c.ncpu == sizeof want_cpu && memcmp(c.cpu, want_cpu, c.ncpu) == 0,
          "byte at a time");

    /* C0 then not FF: the CPU's, unchanged */
    {
        const uint8_t t[] = { 0x10, 0xC0, 0x42, 0x11 };
        memset(&c, 0, sizeof c);
        dbc_demux_reset(&d);
        dbc_demux_feed(&d, t, sizeof t, 0, on_cpu, on_frame, &c);
        CHECK(c.frames == 0 && c.ncpu == sizeof t && memcmp(c.cpu, t, sizeof t) == 0, "C0 42 passes through");
    }
    /* a frame with a bad checksum: the CPU's, unchanged, and the next frame still found */
    {
        uint8_t t[64];
        size_t m = 0;
        memcpy(t, V_CLOSE, sizeof V_CLOSE);
        t[5] ^= 0x10;
        m = sizeof V_CLOSE;
        memcpy(t + m, V_RESET, sizeof V_RESET);
        m += sizeof V_RESET;
        memset(&c, 0, sizeof c);
        dbc_demux_reset(&d);
        dbc_demux_feed(&d, t, m, 0, on_cpu, on_frame, &c);
        CHECK(c.ncpu == sizeof V_CLOSE && memcmp(c.cpu, t, sizeof V_CLOSE) == 0,
              "a bad checksum frame did not pass to the CPU whole (%zu)", c.ncpu);
        CHECK(c.frames == 1 && c.cmd[0] == DBC_FUJI_RESET, "the frame after a bad one was lost");
    }
    /* C0 FF that is DriveWire data, then a real frame: the data's closing C0
     * must not swallow the frame */
    {
        const uint8_t t[] = { 0xC0, 0xFF, 0x12, 0xC0, 0xFF, 0x43, 0x06, 0x00, 0x49, 0x00, 0xC0 };
        memset(&c, 0, sizeof c);
        dbc_demux_reset(&d);
        dbc_demux_feed(&d, t, sizeof t, 0, on_cpu, on_frame, &c);
        CHECK(c.frames == 1 && c.cmd[0] == DBC_SEGMENT_CLOSE && c.ncpu == 3 &&
              c.cpu[0] == 0xC0 && c.cpu[1] == 0xFF && c.cpu[2] == 0x12, "C0 FF data before a frame");
    }
    /* END END: the first C0 is the CPU's, the frame survives */
    {
        uint8_t t[32];
        t[0] = 0xC0;
        memcpy(t + 1, V_RESET, sizeof V_RESET);
        memset(&c, 0, sizeof c);
        dbc_demux_reset(&d);
        dbc_demux_feed(&d, t, 1 + sizeof V_RESET, 0, on_cpu, on_frame, &c);
        CHECK(c.frames == 1 && c.ncpu == 1 && c.cpu[0] == 0xC0, "C0 C0 FF ...");
    }
    /* an unterminated capture: held for 50 ms, then the CPU's */
    {
        const uint8_t t[] = { 0x55, 0xC0, 0xFF, 0x57, 0x0B };
        memset(&c, 0, sizeof c);
        dbc_demux_reset(&d);
        dbc_demux_feed(&d, t, sizeof t, 1000, on_cpu, on_frame, &c);
        CHECK(c.ncpu == 1 && dbc_demux_capturing(&d), "the capture was not held");
        dbc_demux_poll(&d, 1049, on_cpu, &c);
        CHECK(c.ncpu == 1, "flushed before 50 ms");
        dbc_demux_poll(&d, 1050, on_cpu, &c);
        CHECK(c.ncpu == sizeof t && memcmp(c.cpu, t, sizeof t) == 0 && !dbc_demux_capturing(&d),
              "not flushed to the CPU after 50 ms");
    }
    /* a lone C0 with nothing after it: the CPU's after the timeout too */
    {
        const uint8_t t[] = { 0xC0 };
        memset(&c, 0, sizeof c);
        dbc_demux_reset(&d);
        dbc_demux_feed(&d, t, 1, 0, on_cpu, on_frame, &c);
        dbc_demux_poll(&d, 60, on_cpu, &c);
        CHECK(c.ncpu == 1 && c.cpu[0] == 0xC0, "a lone C0");
    }
}

/* ---- the push protocol ---------------------------------------------------------- */

typedef struct {
    bool module;
    bool open;
    uint8_t *staged;
    size_t nstaged;
    int commits;
    uint8_t *committed;
    size_t ncommitted;
} fake_sink;

static bool s_can_open(void *ctx) { return ((fake_sink *)ctx)->module; }
static bool s_begin(void *ctx, uint32_t size)
{
    fake_sink *s = ctx;
    (void)size;
    free(s->staged);
    s->staged = NULL;
    s->nstaged = 0;
    s->open = true;
    return true;
}
static bool s_append(void *ctx, const uint8_t *d, size_t n)
{
    fake_sink *s = ctx;
    s->staged = realloc(s->staged, s->nstaged + n);
    memcpy(s->staged + s->nstaged, d, n);
    s->nstaged += n;
    return true;
}
static bool s_commit(void *ctx)
{
    fake_sink *s = ctx;
    free(s->committed);
    s->committed = malloc(s->nstaged);
    memcpy(s->committed, s->staged, s->nstaged);
    s->ncommitted = s->nstaged;
    s->commits++;
    return true;
}
static void s_discard(void *ctx)
{
    fake_sink *s = ctx;
    free(s->staged);
    s->staged = NULL;
    s->nstaged = 0;
    s->open = false;
}

static const uint8_t *send_wire(dbc_rx *rx, const uint8_t *w, size_t n)
{
    static dbc_packet p;
    if (dbc_decode(w, n, &p) != 0) return NULL;
    return dbc_rx_handle(rx, &p);
}

#define IS_ACK(r) ((r) == DBC_ACK)
#define IS_NAK(r) ((r) == DBC_NAK)

static void test_rx(void)
{
    static uint8_t w[DBC_MAX_WIRE];
    fake_sink s = { .module = true };
    dbc_sink sink = { s_can_open, s_begin, s_append, s_commit, s_discard, &s };
    dbc_rx rx;
    const uint32_t max = 256u * 32768u;
    int n;

    dbc_rx_init(&rx, &sink, max);

    /* a complete push: 4096 bytes in 8 blocks of 512 */
    {
        uint8_t img[4096];
        for (size_t i = 0; i < sizeof img; i++) img[i] = (uint8_t)(i * 13 + 7);
        CHECK(IS_ACK(send_wire(&rx, V_OPEN_4K, sizeof V_OPEN_4K)), "OPEN 4K refused");
        CHECK(dbc_rx_open(&rx), "not open after OPEN");
        for (int b = 0; b < 8; b++) {
            n = dbc_encode(DBC_SEGMENT_WRITE, NULL, 0, 0, img + b * 512, 512, w, sizeof w);
            CHECK(IS_ACK(send_wire(&rx, w, (size_t)n)), "WRITE %d refused", b);
        }
        CHECK(s.commits == 0, "committed before CLOSE");
        CHECK(IS_ACK(send_wire(&rx, V_CLOSE, sizeof V_CLOSE)), "CLOSE refused");
        CHECK(s.commits == 1 && s.ncommitted == sizeof img && memcmp(s.committed, img, sizeof img) == 0,
              "the push did not commit exactly the image once");
        CHECK(!dbc_rx_open(&rx) && !s.open, "still open after CLOSE");
    }

    /* OPEN refusals leave nothing open and commit nothing */
    {
        int commits = s.commits;
        n = enc_open(w, sizeof w, 0, 0, 0);
        CHECK(IS_NAK(send_wire(&rx, w, (size_t)n)), "OPEN size 0 accepted");
        n = enc_open(w, sizeof w, 0, 0, max + 1);
        CHECK(IS_NAK(send_wire(&rx, w, (size_t)n)), "OPEN over 8 MB accepted");
        n = enc_open(w, sizeof w, 0, 1, 64);
        CHECK(IS_NAK(send_wire(&rx, w, (size_t)n)), "OPEN of mapper info accepted");
        n = enc_open(w, sizeof w, 1, 0, 64);
        CHECK(IS_NAK(send_wire(&rx, w, (size_t)n)), "OPEN of segment 1 accepted");
        s.module = false;
        CHECK(IS_NAK(send_wire(&rx, V_OPEN_4K, sizeof V_OPEN_4K)), "OPEN without a module accepted");
        s.module = true;
        CHECK(!dbc_rx_open(&rx) && s.commits == commits, "a refused OPEN left something behind");
        /* the firmware sends nothing more after a NAKed OPEN; a stray WRITE
         * or CLOSE is refused */
        CHECK(IS_NAK(send_wire(&rx, V_WRITE_ESC, sizeof V_WRITE_ESC)), "WRITE without OPEN accepted");
        CHECK(IS_NAK(send_wire(&rx, V_CLOSE, sizeof V_CLOSE)), "CLOSE without OPEN accepted");
        CHECK(s.commits == commits, "committed without OPEN");
    }

    /* OPEN without data: accepted, the size limit is the maximum */
    {
        uint32_t seg = 0;
        n = dbc_encode(DBC_SEGMENT_OPEN, &seg, 1, 2, NULL, 0, w, sizeof w);
        CHECK(IS_ACK(send_wire(&rx, w, (size_t)n)), "OPEN without data refused");
        CHECK(IS_ACK(send_wire(&rx, V_WRITE_ESC, sizeof V_WRITE_ESC)), "WRITE after a sizeless OPEN");
        CHECK(IS_ACK(send_wire(&rx, V_CLOSE_ABORT, sizeof V_CLOSE_ABORT)), "abort refused");
    }

    /* WRITE past the announced size: NAK; then the firmware aborts */
    {
        int commits = s.commits;
        uint8_t blk[512];
        memset(blk, 0x5A, sizeof blk);
        n = enc_open(w, sizeof w, 0, 0, 1000);
        CHECK(IS_ACK(send_wire(&rx, w, (size_t)n)), "OPEN 1000 refused");
        n = dbc_encode(DBC_SEGMENT_WRITE, NULL, 0, 0, blk, 512, w, sizeof w);
        CHECK(IS_ACK(send_wire(&rx, w, (size_t)n)), "first block refused");
        CHECK(IS_NAK(send_wire(&rx, w, (size_t)n)), "a block past the size accepted");
        CHECK(IS_ACK(send_wire(&rx, V_CLOSE_ABORT, sizeof V_CLOSE_ABORT)), "CLOSE 01 refused");
        CHECK(s.commits == commits && !s.open && !dbc_rx_open(&rx), "an aborted push committed");
    }

    /* a short push committed: NAK */
    {
        int commits = s.commits;
        CHECK(IS_ACK(send_wire(&rx, V_OPEN_4K, sizeof V_OPEN_4K)), "OPEN 4K refused");
        CHECK(IS_ACK(send_wire(&rx, V_WRITE_ESC, sizeof V_WRITE_ESC)), "WRITE refused");
        CHECK(IS_NAK(send_wire(&rx, V_CLOSE, sizeof V_CLOSE)), "a short image committed");
        CHECK(s.commits == commits && !dbc_rx_open(&rx), "a short image left something");
    }

    /* FUJI_RESET drops an open push; a mapper command is refused */
    {
        int commits = s.commits;
        CHECK(IS_ACK(send_wire(&rx, V_OPEN_4K, sizeof V_OPEN_4K)), "OPEN 4K refused");
        CHECK(IS_ACK(send_wire(&rx, V_RESET, sizeof V_RESET)), "FUJI_RESET refused");
        CHECK(!dbc_rx_open(&rx) && !s.open && s.commits == commits, "FUJI_RESET kept the push");
        n = dbc_encode(0x49, NULL, 0, 0, NULL, 0, w, sizeof w);
        CHECK(IS_NAK(send_wire(&rx, w, (size_t)n)), "a mapper command accepted");
    }

    /* a link drop mid-push */
    {
        CHECK(IS_ACK(send_wire(&rx, V_OPEN_4K, sizeof V_OPEN_4K)), "OPEN 4K refused");
        dbc_rx_reset(&rx);
        CHECK(!dbc_rx_open(&rx) && !s.open, "reset kept the push");
    }

    free(s.staged);
    free(s.committed);
}

int main(void)
{
    test_vectors();
    test_descriptors();
    test_demux();
    test_rx();
    if (failures) {
        fprintf(stderr, "%d failure(s)\n", failures);
        return 1;
    }
    printf("dbc: ok\n");
    return 0;
}
