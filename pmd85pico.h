/*

MIT License

Copyright (c) 2022 Oliver Schmidt (https://a2retro.de/)
Copyright (c) 2026 PMD 85 port

Permission is hereby granted, free of charge, to any person obtaining a copy
of this software and associated documentation files (the "Software"), to deal
in the Software without restriction, including without limitation the rights
to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
copies of the Software, and to permit persons to whom the Software is
furnished to do so, subject to the following conditions:

The above copyright notice and this permission notice shall be included in all
copies or substantial portions of the Software.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
SOFTWARE.

*/

#ifndef _PMD85PICO_H
#define _PMD85PICO_H

#include <hardware/pio.h>

#if !PICO_RP2350
#error "pmd85pico requires a Raspberry Pi Pico 2 (RP2350)"
#endif

// PIO0 state machines
#define SM_ADDR     0
#define SM_READ     1
#define SM_WRITE    2

/*

Word returned by a2pico_getaddr():

    bits  0.. 7    A0-A7   8080 I/O port number
    bits  8..15    D0-D7   early sample, only valid on IN cycles - for OUT
                           cycles use a2pico_getdata() instead
    bit  16        /IOR    active low: 0 => 8080 IN  cycle (we drive the bus)
    bit  17        /IOW    active low: 0 => 8080 OUT cycle (we read the bus)

Note the inverted sense compared to the Apple II's R/W line: an 8080 read is
'!(pico & IOR_BIT)', not '(pico & RW_BIT)'.

*/

#define PORT_MASK   0x000FF
#define IOR_BIT     0x10000
#define IOW_BIT     0x20000

/*

PLATFORM QUIRK - read this before writing any device model.

The PMD 85 delivers every I/O read strobe in TWO pieces, so a single 8080 IN
instruction arrives here as two separate bus cycles. Measured on a logic
analyser at K1 with no card attached, so it is the machine's own behaviour:

    /IOR low 145ns  ->  high 542ns  ->  low 417ns

The cause is by design. The 8228's BUSEN (pin 22) is driven by the VIDEO net -
QA of IC41, a 74LS93 in the video/refresh counter chain - which also switches
the DRAM address multiplexers IC45/IC46 between the CPU address and the video
counters. While VIDEO is high the 8228 tri-states all of its control outputs,
including /IOR, so one strobe is chopped in half. Total low time, 562ns, is a
normal single strobe: the cycle is split, not stretched.

Consequences:

- A READ MUST HAVE NO SIDE EFFECT, or the device model must de-duplicate.
  Stock PMD 85 hardware is immune because every I/O read goes to an 8255 port,
  which reads the same value however often you ask. The original ROM module is
  immune for the same reason: its 8255A PA read is passive and the address is
  set entirely by writes. This is also why reading a 16-bit 8253 counter as two
  bytes from one port does not work on a PMD 85.

- De-duplication cannot be done in PIO. The second, real strobe is only 417ns
  and the 8080 needs data valid ~180ns before it ends, leaving ~237ns to
  respond; a filter long enough to reject a 145ns runt would consume most of
  that. It has to be done in the device model, by timestamp - see the FIFO
  demo, which absorbs a repeat arriving within ~2us. Genuine consecutive IN
  instructions are at least 10 T-states, ~4.9us, apart.

- BUSEN tri-states /IOW as well, so a write strobe could in principle be split
  the same way, but the evidence so far says it is not. In one Mega ROM Module
  session the card counted 102 PA read cycles for ~50 logical reads - doubled,
  as above - while 17 consecutive writes to the page register at 6Fh arrived
  exactly once each, matching the 8080 code byte for byte. A small sample and
  not a proof, so a device model whose writes have side effects should still be
  written to tolerate a repeat; but no workaround has yet been needed on the
  write path, and the FIFO demo's de-duplication is only on reads.

*/

// GPIO for the /INT line towards the 8080 - kept named GPIO_IRQ to match the
// upstream A2Pico naming.
#define GPIO_IRQ    0

/*

Diagnostic. Counts RES edges rejected as noise, either because both edge flags
arrived in one interrupt (a pulse shorter than the interrupt latency) or
because the level no longer matched the edge. A genuine reset is milliseconds
long and never trips either test.

*/

extern volatile uint32_t a2pico_res_glitches;

void a2pico_init(void);

bool a2pico_wifi(void);

int a2pico_led(void);

int a2pico_tx(void);

int a2pico_rx(void);

void a2pico_resethandler(void(*handler)(bool asserted));

void a2pico_synchandler(void(*handler)(void), uint32_t counter);

static __always_inline uint32_t a2pico_getaddr(void) {
    while (pio0->fstat & (1u << (PIO_FSTAT_RXEMPTY_LSB + SM_ADDR))) {
        tight_loop_contents();
    }
    return pio0->rxf[SM_ADDR];
}

static __always_inline uint32_t a2pico_getdata(void) {
    uint retry = 32;
    while (pio0->fstat & (1u << (PIO_FSTAT_RXEMPTY_LSB + SM_WRITE)) && --retry) {
        tight_loop_contents();
    }
    return pio0->rxf[SM_WRITE];
}

static __always_inline void a2pico_putdata(uint32_t data) {
    pio0->txf[SM_READ] = data;
}

/*

/INT (K1 pin 4) is ACTIVE LOW and wired-OR: the mainboard pulls it up with R4
(2k2) and inverts it into the 8080 INT input via IC33C, a 7486 XOR gate with
its second input tied to VCC. So assert by driving low and release to Hi-Z -
never drive it high.

Two things to keep in mind when using it:

- The 8080 INT input is LEVEL sensitive, not edge triggered. The CPU keeps
  re-entering the handler as long as the line is low and interrupts are
  enabled, so the handler must call a2pico_irq(false) before it returns.

- No opcode has to be supplied during the interrupt acknowledge cycle: R1 (1k)
  ties the 8228 INTA pin to +12V, which makes the 8228 insert an RST 7 by
  itself. The 8080 therefore always vectors to 0038h. That cycle is neither an
  /IOR nor an /IOW cycle, so the state machines stay asleep through it.

*/

static __always_inline void a2pico_irq(bool assert) {
    gpio_set_dir(GPIO_IRQ, assert ? GPIO_OUT : GPIO_IN);
}

#endif
