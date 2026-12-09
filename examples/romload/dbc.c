/*
 * dbc -- receiving ROM images FujiNet pushes to its cartridge companion. See
 * dbc.h.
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

#include "dbc.h"

#include <string.h>

const uint8_t DBC_ACK[DBC_REPLY_LEN] = { 0xC0, 0xFF, 0x06, 0x06, 0x00, 0x0C, 0x00, 0xC0 };
const uint8_t DBC_NAK[DBC_REPLY_LEN] = { 0xC0, 0xFF, 0x15, 0x06, 0x00, 0x1B, 0x00, 0xC0 };

/* A descriptor's low 3 bits: how many fields, and how wide. */
static const uint8_t k_field_count[8] = { 0, 1, 2, 3, 4, 1, 2, 1 };
static const uint8_t k_field_size[8]  = { 0, 1, 1, 1, 1, 2, 2, 4 };

/* ---- one frame --------------------------------------------------------------- */

uint8_t dbc_checksum(const uint8_t *pkt, size_t n)
{
    unsigned chk = 0;
    for (size_t i = 0; i < n; i++) {
        chk += i == 4 ? 0 : pkt[i];
        chk = (chk >> 8) + (chk & 0xFF);
    }
    return (uint8_t)chk;
}

int dbc_decode(const uint8_t *wire, size_t n, dbc_packet *out)
{
    uint8_t *u = out->buf;
    size_t len = 0, pos;
    int ndescr;

    if (n < 2 || wire[0] != DBC_SLIP_END || wire[n - 1] != DBC_SLIP_END)
        return -1;
    for (size_t i = 1; i + 1 < n; i++) {
        uint8_t b = wire[i];
        if (b == DBC_SLIP_END)
            return -1;
        if (b == DBC_SLIP_ESC) {
            if (++i + 1 >= n)
                return -1;
            if (wire[i] == DBC_SLIP_ESC_END) b = DBC_SLIP_END;
            else if (wire[i] == DBC_SLIP_ESC_ESC) b = DBC_SLIP_ESC;
            else return -1;
        }
        if (len >= DBC_MAX_PACKET)
            return -1;
        u[len++] = b;
    }

    if (len < DBC_HEADER || u[0] != DBC_DEVICE)
        return -1;
    if ((size_t)(u[2] | u[3] << 8) != len)
        return -1;
    if (dbc_checksum(u, len) != u[4])
        return -1;

    /* the descriptor chain: the first in the header, each with bit 7 set
     * followed by another; then every descriptor's fields, then the data.
     * Descriptor d is u[5 + d], so the chain is read in place (no copy: a
     * host with a small stack takes this as it is). */
    ndescr = 1;
    pos = DBC_HEADER;
    while (u[5 + ndescr - 1] & 0x80) {
        if (pos >= len)
            return -1;
        pos++;
        ndescr++;
    }
    out->device = u[0];
    out->command = u[1];
    out->nparams = 0;
    for (int d = 0; d < ndescr; d++) {
        int count = k_field_count[u[5 + d] & 7], size = k_field_size[u[5 + d] & 7];
        for (int f = 0; f < count; f++) {
            uint32_t v = 0;
            if (out->nparams >= DBC_MAX_PARAMS || pos + (size_t)size > len)
                return -1;
            for (int b = 0; b < size; b++)
                v |= (uint32_t)u[pos + b] << (8 * b);
            out->params[out->nparams++] = v;
            pos += (size_t)size;
        }
    }
    out->data = u + pos;
    out->len = len - pos;
    return 0;
}

/* One byte onto the wire, escaped; false when it does not fit (the closing
 * END kept room for). */
static bool put_escaped(uint8_t b, uint8_t *wire, size_t *w, size_t max)
{
    if (b == DBC_SLIP_END || b == DBC_SLIP_ESC) {
        if (*w + 2 > max - 1) return false;
        wire[(*w)++] = DBC_SLIP_ESC;
        wire[(*w)++] = b == DBC_SLIP_END ? DBC_SLIP_ESC_END : DBC_SLIP_ESC_ESC;
    } else {
        if (*w + 1 > max - 1) return false;
        wire[(*w)++] = b;
    }
    return true;
}

/* The packet is never built whole: the header and params (at most 10 bytes)
 * are, the data goes from the caller's buffer straight onto the wire, and the
 * checksum runs over both. Next to no stack, for small hosts that send. */
int dbc_encode(uint8_t command, const uint32_t *params, int nparams, int param_size,
               const uint8_t *data, size_t len, uint8_t *wire, size_t max)
{
    uint8_t h[DBC_HEADER + 4];
    uint8_t d;
    size_t nh = DBC_HEADER, n, w = 0;
    unsigned chk = 0;

    if (nparams == 0) d = 0;
    else if (param_size == 1 && nparams <= 4) d = (uint8_t)nparams;
    else if (param_size == 2 && nparams <= 2) d = (uint8_t)(4 + nparams);
    else if (param_size == 4 && nparams == 1) d = 7;
    else return -1;
    n = nh + (size_t)(nparams * param_size) + len;
    if (n > DBC_MAX_PACKET)
        return -1;

    for (int p = 0; p < nparams; p++)
        for (int b = 0; b < param_size; b++)
            h[nh++] = (uint8_t)(params[p] >> (8 * b));
    h[0] = DBC_DEVICE;
    h[1] = command;
    h[2] = (uint8_t)n;
    h[3] = (uint8_t)(n >> 8);
    h[4] = 0;
    h[5] = d;
    /* dbc_checksum over the header, then on over the data */
    for (size_t i = 0; i < nh; i++) {
        chk += h[i];
        chk = (chk >> 8) + (chk & 0xFF);
    }
    for (size_t i = 0; i < len; i++) {
        chk += data[i];
        chk = (chk >> 8) + (chk & 0xFF);
    }
    h[4] = (uint8_t)chk;

    if (max < 2) return -1;
    wire[w++] = DBC_SLIP_END;
    for (size_t i = 0; i < nh; i++)
        if (!put_escaped(h[i], wire, &w, max)) return -1;
    for (size_t i = 0; i < len; i++)
        if (!put_escaped(data[i], wire, &w, max)) return -1;
    wire[w++] = DBC_SLIP_END;
    return (int)w;
}

/* ---- the incoming stream ------------------------------------------------------ */

void dbc_demux_reset(dbc_demux *d)
{
    d->ncap = 0;
    d->last_ms = 0;
}

bool dbc_demux_capturing(const dbc_demux *d)
{
    return d->ncap > 0;
}

void dbc_demux_feed(dbc_demux *d, const uint8_t *bytes, size_t n, long long now_ms,
                    dbc_cpu_fn on_cpu, dbc_frame_fn on_frame, void *ctx)
{
    size_t i = 0;
    while (i < n) {
        uint8_t b = bytes[i];

        if (d->ncap == 0) {
            /* idle: everything up to the next END is the CPU's */
            size_t j = i;
            while (j < n && bytes[j] != DBC_SLIP_END)
                j++;
            if (j > i)
                on_cpu(ctx, bytes + i, j - i);
            if (j < n) {
                d->cap[0] = DBC_SLIP_END;
                d->ncap = 1;
                d->last_ms = now_ms;
                j++;
            }
            i = j;
            continue;
        }

        d->last_ms = now_ms;
        i++;
        if (d->ncap == 1) {
            if (b == DBC_DEVICE) {
                d->cap[d->ncap++] = b;
            } else if (b == DBC_SLIP_END) {
                /* END END: the first was the CPU's; the second may open a frame */
                on_cpu(ctx, d->cap, 1);
            } else {
                d->cap[d->ncap++] = b;
                on_cpu(ctx, d->cap, d->ncap);
                d->ncap = 0;
            }
            continue;
        }

        if (b == DBC_SLIP_END) {
            d->cap[d->ncap++] = b;
            if (dbc_decode(d->cap, d->ncap, &d->pkt) == 0) {
                size_t frame_len = d->ncap;
                d->ncap = 0;
                on_frame(ctx, &d->pkt, d->cap, frame_len);
            } else {
                /* not a frame: the CPU's, and its END may open the next one */
                on_cpu(ctx, d->cap, d->ncap - 1);
                d->cap[0] = DBC_SLIP_END;
                d->ncap = 1;
            }
            continue;
        }

        if (d->ncap >= sizeof d->cap - 1) {
            /* longer than any frame: it never was one */
            on_cpu(ctx, d->cap, d->ncap);
            d->ncap = 0;
            on_cpu(ctx, &b, 1);
            continue;
        }
        d->cap[d->ncap++] = b;
    }
}

void dbc_demux_poll(dbc_demux *d, long long now_ms, dbc_cpu_fn on_cpu, void *ctx)
{
    if (d->ncap > 0 && now_ms - d->last_ms >= DBC_CAPTURE_TIMEOUT_MS) {
        on_cpu(ctx, d->cap, d->ncap);
        d->ncap = 0;
    }
}

/* ---- the push protocol --------------------------------------------------------- */

void dbc_rx_init(dbc_rx *rx, const dbc_sink *sink, uint32_t max_size)
{
    memset(rx, 0, sizeof *rx);
    rx->sink = *sink;
    rx->max_size = max_size;
}

bool dbc_rx_open(const dbc_rx *rx)
{
    return rx->open;
}

static void rx_end(dbc_rx *rx)
{
    rx->sink.discard(rx->sink.ctx);
    rx->open = false;
    rx->size_known = false;
    rx->size = 0;
    rx->got = 0;
}

void dbc_rx_reset(dbc_rx *rx)
{
    rx_end(rx);
}

static const uint8_t *rx_open(dbc_rx *rx, const dbc_packet *pkt)
{
    bool known = false;
    uint32_t size = 0;

    if (rx->open)
        rx_end(rx);   /* a new push abandons the old one */
    if (!rx->sink.can_open(rx->sink.ctx))
        return DBC_NAK;
    if (pkt->nparams < 1 || pkt->params[0] != 0)
        return DBC_NAK;   /* the image is segment 0 */
    if (pkt->len > 0) {
        if (pkt->len < 5 || pkt->data[0] != 0)
            return DBC_NAK;   /* malformed, or mapper info: not for a PMD */
        size = (uint32_t)pkt->data[1] | (uint32_t)pkt->data[2] << 8 |
               (uint32_t)pkt->data[3] << 16 | (uint32_t)pkt->data[4] << 24;
        if (size == 0 || size > rx->max_size)
            return DBC_NAK;
        known = true;
    }
    if (!rx->sink.begin(rx->sink.ctx, size)) {
        rx->sink.discard(rx->sink.ctx);
        return DBC_NAK;
    }
    rx->open = true;
    rx->size_known = known;
    rx->size = size;
    rx->got = 0;
    return DBC_ACK;
}

static const uint8_t *rx_write(dbc_rx *rx, const dbc_packet *pkt)
{
    uint32_t limit = rx->size_known ? rx->size : rx->max_size;
    if (!rx->open)
        return DBC_NAK;
    if (pkt->len > limit - rx->got)
        return DBC_NAK;
    if (pkt->len && !rx->sink.append(rx->sink.ctx, pkt->data, pkt->len))
        return DBC_NAK;
    rx->got += (uint32_t)pkt->len;
    return DBC_ACK;
}

static const uint8_t *rx_close(dbc_rx *rx, const dbc_packet *pkt)
{
    bool ok;
    if (!rx->open)
        return DBC_NAK;
    if (pkt->len > 0) {
        /* 01: the push failed on FujiNet's side; drop it */
        bool abort = pkt->data[0] == 0x01;
        rx_end(rx);
        return abort ? DBC_ACK : DBC_NAK;
    }
    ok = rx->got > 0 && (!rx->size_known || rx->got == rx->size) &&
         rx->sink.commit(rx->sink.ctx);
    rx_end(rx);
    return ok ? DBC_ACK : DBC_NAK;
}

const uint8_t *dbc_rx_handle(dbc_rx *rx, const dbc_packet *pkt)
{
    switch (pkt->command) {
    case DBC_SEGMENT_OPEN:  return rx_open(rx, pkt);
    case DBC_SEGMENT_WRITE: return rx_write(rx, pkt);
    case DBC_SEGMENT_CLOSE: return rx_close(rx, pkt);
    case DBC_FUJI_RESET:
        rx_end(rx);
        return DBC_ACK;
    default:
        return DBC_NAK;   /* the mapper commands: nothing a PMD module has */
    }
}
