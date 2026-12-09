/*
 * dbc -- receiving ROM images FujiNet pushes to its cartridge companion ("DBC")
 *
 * FujiNet mounts a cartridge ROM (for the PMD 85 a .rmm/.mrm module) by
 * pushing it whole to the companion on its link: SLIP-framed FujiBus packets,
 * device FF, interleaved with the link's ordinary traffic (DriveWire here),
 * each answered with an ACK or a NAK. See fujinet-firmware's
 * lib/device/Cartridge and lib/bus/drivewire (readFujiBusPacket).
 *
 *   SEGMENT_OPEN  4F  param0 = segment (0); data {isMapperInfo u8, size u32le}
 *   SEGMENT_WRITE 57  data = the next up to 512 bytes of the image
 *   SEGMENT_CLOSE 43  no data = commit; data 01 = abort
 *   FUJI_RESET    FF  drop whatever is staged
 *
 * Three independent parts, none tied to an emulator, a socket, a clock or an
 * allocator, so a host in C or C++ (an emulator's Becker port, a Pico's link
 * code) takes this file as it is:
 *
 *   dbc_decode / dbc_encode  one frame, C0 ... C0, to and from a packet;
 *   dbc_demux                splits the incoming byte stream into the bytes
 *                            for the CPU and complete DBC frames;
 *   dbc_rx                   the push protocol: answers each packet and
 *                            drives a sink of the host's that stages the
 *                            image and commits it.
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

#ifndef PMD85_DBC_H
#define PMD85_DBC_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define DBC_SLIP_END        0xC0
#define DBC_SLIP_ESC        0xDB
#define DBC_SLIP_ESC_END    0xDC
#define DBC_SLIP_ESC_ESC    0xDD

#define DBC_DEVICE          0xFF
#define DBC_SEGMENT_OPEN    0x4F
#define DBC_SEGMENT_WRITE   0x57
#define DBC_SEGMENT_CLOSE   0x43
#define DBC_FUJI_RESET      0xFF
#define DBC_ACK_CMD         0x06
#define DBC_NAK_CMD         0x15

#define DBC_HEADER          6       /* device, command, length u16, checksum, descr */
#define DBC_MAX_PARAMS      8
/* An unescaped packet: a 512-byte WRITE and its header with room to spare. */
#define DBC_MAX_PACKET      1024
/* A frame on the wire: every byte escaped, plus the two ENDs. */
#define DBC_MAX_WIRE        (2 * DBC_MAX_PACKET + 2)
/* An unterminated capture goes to the CPU after this long without a byte. */
#define DBC_CAPTURE_TIMEOUT_MS 50

/* The replies, whole frames; the firmware checks only the command. */
#define DBC_REPLY_LEN 8
extern const uint8_t DBC_ACK[DBC_REPLY_LEN];   /* C0 FF 06 06 00 0C 00 C0 */
extern const uint8_t DBC_NAK[DBC_REPLY_LEN];   /* C0 FF 15 06 00 1B 00 C0 */

typedef struct {
    uint8_t device;
    uint8_t command;
    int nparams;
    uint32_t params[DBC_MAX_PARAMS];
    const uint8_t *data;    /* into buf */
    size_t len;
    uint8_t buf[DBC_MAX_PACKET];
} dbc_packet;

/* The FujiBus checksum of an unescaped packet, its checksum byte taken as 0. */
uint8_t dbc_checksum(const uint8_t *pkt, size_t n);

/* A whole frame (C0 ... C0) into a packet: 0, or -1 when it is not a valid
 * DBC frame (bad escape, device, length, checksum or descriptors). */
int dbc_decode(const uint8_t *wire, size_t n, dbc_packet *out);

/* A frame from a command, up to 4 params of param_size bytes (1, 2 or 4; one
 * descriptor) and data: the wire length, or -1 when it does not fit. */
int dbc_encode(uint8_t command, const uint32_t *params, int nparams, int param_size,
               const uint8_t *data, size_t len, uint8_t *wire, size_t max);

/* ---- the incoming stream ---------------------------------------------------
 * Bytes outside a frame are the CPU's, handed on in order. A C0 starts a
 * capture; unless the next byte is FF it was the CPU's after all. The capture
 * ends at the next C0: a frame that decodes goes to on_frame, anything else
 * to the CPU (the closing C0 then starts a new capture). Frame bytes never
 * reach on_cpu. */
typedef void (*dbc_cpu_fn)(void *ctx, const uint8_t *bytes, size_t n);
/* pkt is the frame decoded; wire/n the frame as it came, C0 to C0 */
typedef void (*dbc_frame_fn)(void *ctx, const dbc_packet *pkt,
                             const uint8_t *wire, size_t n);

typedef struct {
    uint8_t cap[DBC_MAX_WIRE];
    size_t ncap;
    long long last_ms;
    dbc_packet pkt;
} dbc_demux;

void dbc_demux_reset(dbc_demux *d);
void dbc_demux_feed(dbc_demux *d, const uint8_t *bytes, size_t n, long long now_ms,
                    dbc_cpu_fn on_cpu, dbc_frame_fn on_frame, void *ctx);
/* A capture with no byte for DBC_CAPTURE_TIMEOUT_MS goes to the CPU. */
void dbc_demux_poll(dbc_demux *d, long long now_ms, dbc_cpu_fn on_cpu, void *ctx);
/* Something is captured and held back from the CPU. */
bool dbc_demux_capturing(const dbc_demux *d);

/* ---- the push protocol ------------------------------------------------------
 * The sink is the host's: it holds the staged image. */
typedef struct {
    bool (*can_open)(void *ctx);                    /* something to load into */
    bool (*begin)(void *ctx, uint32_t size);        /* 0 = size not given */
    bool (*append)(void *ctx, const uint8_t *data, size_t n);
    bool (*commit)(void *ctx);                      /* the staged image goes live */
    void (*discard)(void *ctx);                     /* drop the staged image */
    void *ctx;
} dbc_sink;

typedef struct {
    dbc_sink sink;
    uint32_t max_size;
    bool open;
    bool size_known;
    uint32_t size;
    uint32_t got;
} dbc_rx;

void dbc_rx_init(dbc_rx *rx, const dbc_sink *sink, uint32_t max_size);
/* The reply to send, DBC_ACK or DBC_NAK. */
const uint8_t *dbc_rx_handle(dbc_rx *rx, const dbc_packet *pkt);
/* A segment is open: more is coming. */
bool dbc_rx_open(const dbc_rx *rx);
/* The link went away: drop whatever is staged. */
void dbc_rx_reset(dbc_rx *rx);

#ifdef __cplusplus
}
#endif

#endif /* PMD85_DBC_H */
