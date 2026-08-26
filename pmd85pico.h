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

PLATFORM QUIRK - and how this library deals with it.

The PMD 85 delivers every I/O read strobe in TWO pieces, so a single 8080 IN
instruction reaches the bus as two separate cycles. Measured on a logic
analyser at K1 with no card attached, so it is the machine's own behaviour:

    /IOR low 145ns  ->  high 542ns  ->  low 417ns

The cause is by design. The 8228's BUSEN (pin 22) is driven by the VIDEO net -
QA of IC41, a 74LS93 in the video/refresh counter chain - which also switches
the DRAM address multiplexers IC45/IC46 between the CPU address and the video
counters. While VIDEO is high the 8228 tri-states all of its control outputs,
including /IOR, so one strobe is chopped in half. Total low time, 562ns, is a
normal single strobe: the cycle is split, not stretched.

THE SPLIT IS PHASE-LOCKED TO FI2, and that is what makes it filterable. The
video counter runs off the same 8224 timebase as FI2, so the chop always lands
in the same place:

    runt   falls with FI2 LOW,  low for ~125-146ns
    gap    ~542ns
    real   falls with FI2 HIGH, low for ~396ns   <- the 8080 samples this one

Nine consecutive cycles on the analyser showed no exception, with FI2 stable
for at least 42ns around the runt's falling edge against a 5ns PIO sample at
200MHz. An examples/mrm soak then counted exactly 2 x 65536 read cycles for
65536 reads, so every read on that machine is split.

PMD85_FI2_FILTER (see below) uses that: the 'ior_fi2' state machine raises
IRQ_ADDR on the runt only, and 'read_fi2' holds the byte until the real strobe
falls. With it enabled the device model sees ONE cycle per read and needs to
know nothing about any of this - which is the point. Destructive reads become
ordinary reads.

With it disabled, both halves reach core 1 and the old rules apply:

- A READ MUST HAVE NO SIDE EFFECT, or the device model must de-duplicate by
  timestamp. Stock PMD 85 hardware is immune because every I/O read goes to an
  8255 port, which reads the same value however often you ask. This is also why
  reading a 16-bit 8253 counter as two bytes from one port does not work on a
  PMD 85.

- De-duplication in software is easy to get subtly wrong. Core 1 sees every I/O
  cycle in the machine, not just its own ports, so any "was this a repeat"
  state must be explicit about which port it belongs to. A timestamp alone is
  not enough: its reference goes stale during traffic to other ports while the
  24-bit SysTick counter wraps every 83.9ms, and good reads then get eaten.

WRITES ARE NOT SPLIT. BUSEN tri-states /IOW as well, so in principle they could
be, but the evidence is now substantial: the same soak counted exactly 65537
page-register writes and exactly 131073 address writes against an 8080 program
that performed exactly those numbers. Nothing on the write path needs a
workaround, and PMD85_FI2_FILTER does not touch it.

All of the above was measured on a PMD 85-2A. A -1 or a -3 may chop
differently, or not at all, which is why the filter is a build option and the
unfiltered path is still supported.

*/

/*

PMD85_FI2_FILTER - default ON.

    1  'ior_fi2' raises IRQ_ADDR on the runt only and 'read_fi2' holds the byte
       until the real strobe falls. The device model sees ONE cycle per read,
       destructive reads need no de-duplication, and core 1 gets the runt plus
       the gap - about 688ns - to produce its byte instead of ~216ns.

    0  both halves reach core 1, as they did before this existed. A destructive
       read must then de-duplicate in software; examples/fifo shows how, and
       the PLATFORM QUIRK block above says why that is harder than it looks.

Validated on a PMD 85-2A: an examples/mrm soak of 65536 verified reads at
random addresses across 65537 page switches reported zero mismatches, with the
read-cycle count exactly halved (131072 -> 65536) and the write counts exactly
unchanged. examples/term then ran a destructive serial port with no software
de-duplication at all, passing a large paste in both directions.

Set to 0 if the split ever turns out to be different on other hardware - the
phase relationship is a property of the video counter chain, and only the -2A
has been measured.

*/

#ifndef PMD85_FI2_FILTER
#define PMD85_FI2_FILTER 1
#endif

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
