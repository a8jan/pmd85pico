/*

A2Pico style FIFO demo for the PMD 85.

The card emulates a 32KB FIFO behind two 8080 I/O ports:

    IN  0x3F    pop a byte, or 0xFF if the FIFO is empty
    OUT 0x3F    push a byte, discarded if the FIFO is full
    IN  0x3E    1 if the FIFO holds at least one byte, 0 if it is empty
    OUT 0x3E    clear the FIFO (the value written is ignored)

Both ports have A2 set, while the original PMD 85 ROM module selects its 8255A
with A2 low, so this demo cannot collide with a real ROM module and leaves the
88h-8Bh space free.

Note that the card decodes all eight address lines, so it answers at exactly
0x3E and 0x3F. The PMD 85's own I/O decoding is much weaker and mirrors most
devices across many addresses.

An 8080 exercise for the monitor - two routines, three entry points, each
ending in RET so they can be called individually:

    1000h   flush the FIFO, then push 'A' and 'B'
    1004h   push 'A' and 'B' only, no flush
    1010h   drain up to 32 bytes into memory at 1100h

Routine 1 - fill. 1000h-100Ch, 13 bytes.

    1000  3E 00     flush:  MVI  A,00h      ; value is ignored by port 3Eh
    1002  D3 3E             OUT  3Eh        ; clear the FIFO
    1004  3E 41     push:   MVI  A,41h      ; <-- second entry point
    1006  D3 3F             OUT  3Fh        ; push 'A'
    1008  3E 42             MVI  A,42h
    100A  D3 3F             OUT  3Fh        ; push 'B'
    100C  C9                RET

Routine 2 - drain. 1010h-1023h, 20 bytes.

    1010  21 00 11  read:   LXI  H,1100h    ; HL = destination pointer
    1013  06 20             MVI  B,20h      ; limit = 32 bytes
    1015  DB 3E     rloop:  IN   3Eh        ; status
    1017  B7                ORA  A
    1018  CA 23 10          JZ   rdone      ; zero => FIFO empty, done
    101B  DB 3F             IN   3Fh        ; pop one byte into A
    101D  77                MOV  M,A        ; store it at (HL)
    101E  23                INX  H
    101F  05                DCR  B
    1020  C2 15 10          JNZ  rloop      ; until the 32 byte limit
    1023  C9        rdone:  RET

    1000:  3E 00 D3 3E 3E 41 D3 3F 3E 42 D3 3F C9
    1010:  21 00 11 06 20 DB 3E B7 CA 23 10 DB 3F 77 23 05 C2 15 10 C9

On return from routine 2, HL points one past the last byte stored, so
HL - 1100h is the number of bytes read and B holds 32 minus that. Call 1000h
then 1010h and HL should come back as 1102h, with 41h at 1100h and 42h at
1101h.

The 32 byte limit is not just tidiness. The loop's only other exit is the
status port reading zero, and if the card is absent or not answering, IN 3Eh
returns whatever floats on the bus - almost certainly FFh - which never looks
empty. Without the limit it would march through memory from 1100h upwards.
Sixteen or more FFh bytes at 1100h therefore means "the card never drove the
bus at all", which is a different fault from wrong data.

Reading 0x3F on an empty FIFO yields 0xFF, and the Pico LED is lit for as long
as the FIFO holds anything - handy to confirm that writes land even before any
byte has been read back.

Once a second the card reports over USB, with up to the first 16 bytes of the
FIFO shown oldest first - the order a subsequent IN 3Fh would return them:

    FIFO 0/32768  FI2 running
    FIFO 2/32768  FI2 running  41 42  "AB"
    FIFO 20/32768 FI2 running  41 42 41 42 41 42 41 42 41 42 41 42 41 42 41 42
                               "ABABABABABABABAB" ...

A trailing "..." means the FIFO holds more than the 16 bytes displayed.

'FI2 running' means the sync state machine is counting PMD 85 clock edges, so
the card is connected to a powered machine. 'FI2 absent' is what a bench test
with nothing attached looks like, and is not by itself a fault.

*/

#include <stdio.h>
#include <pico/stdlib.h>
#include <pico/multicore.h>
#include <hardware/clocks.h>
#include <hardware/structs/busctrl.h>
#include <hardware/structs/systick.h>

#include <pmd85pico.h>

#define PORT_DATA   0x3F
#define PORT_STAT   0x3E

/*

Bench aid. Set to 1 and jumper GP21 to GP1 to feed the sync state machine a
synthetic FI2 while no PMD 85 is attached - 'FI2 running' should then appear
once per second, exactly as it will on the real machine.

MUST be 0 before K1 is wired: GP21 is the SD card chip select, and an active
clock output there would fight it.

*/

#ifndef BENCH_FI2
#define BENCH_FI2   0
#endif

#define GPIO_GPOUT0 21          // the only GPOUT-capable pin free in our map

#define FIFO_SIZE   32768u              // must be a power of two
#define FIFO_MASK   (FIFO_SIZE - 1)

#define PREVIEW     16u             // bytes of FIFO head shown on the status line

// Set to 0 once the bus is trusted. Prints per-port cycle counts and raw PIO
// state on every status line.
#define PIO_DEBUG   1

/*

'head' and 'tail' are free running byte counters, masked only when indexing.
That keeps 'empty' and 'full' distinguishable without wasting a slot and makes
both tests a single subtraction:

    empty:  head == tail
    full:   head - tail == FIFO_SIZE

Unsigned wraparound at 2^32 is harmless because FIFO_SIZE is a power of two.

Only core 1 ever writes them, so no locking is needed. Core 0 reads them for
the status line, where a word tear cannot happen and being one byte out of
date does not matter.

*/

static uint8_t           fifo[FIFO_SIZE];
static volatile uint32_t head;
static volatile uint32_t tail;

/*

The PMD 85 emits a runt on /IOR before every genuine I/O read strobe. Measured
on a logic analyser at K1 with this card fully disconnected, so it is the
machine's own timing, not something we induce:

    /IOR low 145ns  ->  high 542ns  ->  low 417ns   (the real strobe)

Both edges look like ordinary read cycles to the state machines, so a single
IN instruction reaches core 1 twice and a naive pop consumes two bytes. It
also explains a piece of PMD 85 folklore: reading a 16-bit timer as two bytes
from one port does not work. The original ROM module is immune only because
its 8255A PA read has no side effect - the address is set purely by writes.

PMD85_FI2_FILTER, which is on by default, makes all of this go away: the runt
is discarded in PIO on its FI2 phase, so a pop is just a pop. Everything below
is the fallback for when it is off.

The runt is then absorbed here instead: a second capture arriving within
DEDUP_TICKS of the previous one, AND immediately after another read of this
same port, is treated as the same access - it re-presents the same byte and
does not advance the FIFO. The genuine gap between two IN instructions is at
least 10 T-states, ~4.9us, against the runt's ~0.7us.

Both conditions are needed. Core 1 sees every I/O cycle in the machine, so a
timestamp on its own goes stale during traffic to other ports while the 24-bit
SysTick counter wraps every 83.9ms - and good reads then get eaten. That bug
was real, and invisible here for a long time because a wrongly suppressed read
re-presents FFh and an empty FIFO returns FFh anyway.

*/

#define DEDUP_TICKS 400u        // ~2us of SysTick at 200MHz

static uint32_t rd_last_tick;   // core 1 only, no sharing
static uint8_t  rd_last_byte;
static uint32_t rd_last_port = ~0u;     // port of the previous bus cycle

// Bumped once per ~1s worth of FI2 edges. Core 0 watches it change to tell
// whether the PMD 85 clock is actually present.
static volatile uint32_t syncs;

static volatile bool reset;

#if PIO_DEBUG
// Counted by core 1, one per bus cycle actually decoded to one of our ports.
// A single IN 3Fh must raise n_rd_data by exactly 1.
static volatile uint32_t n_rd_data, n_rd_stat, n_wr_data, n_wr_stat;

// Captures absorbed as the /IOR runt of an access already served. Should end
// up roughly equal to n_rd_data / 2.
static volatile uint32_t n_rd_dup;

// RES edges. The rising edge is what disables the state machines, and it is
// otherwise completely silent - no console message - so a spurious one looks
// exactly like the card going deaf for no reason.
static volatile uint32_t n_res_hi, n_res_lo;

/*
Raw capture words of the last few PORT_DATA reads. The 'addr' state machine
samples D0-D7 at the same instant as the address, long before the card drives
anything, so on a genuine IN the data bits should read as an undriven bus.

If a phantom capture instead shows the byte we had just driven, the phantom is
happening at the END of the cycle, while the card still owns D0-D7. If both
captures look identical and undriven, the second trigger is a separate event
before or after the real one, not an artifact of our own driving.
*/
#define TRACE_N     8u
static volatile uint32_t trc[TRACE_N];
static volatile uint32_t trc_dt[TRACE_N];       // us since the previous capture
static volatile uint32_t trc_last;
static volatile uint32_t trc_n;
#endif

static void __time_critical_func(resethandler)(bool asserted) {
    if (asserted) {
#if PIO_DEBUG
        n_res_hi++;
#endif
        a2pico_irq(false);
    } else {
#if PIO_DEBUG
        n_res_lo++;
#endif
        reset = true;
    }
}

static void synchandler(void) {
    syncs++;
}

// Core 1 owns the bus. It runs from RAM, calls only inline functions and is
// never interrupted, so that it can always answer inside the /IOR window.
static void __time_critical_func(board)(void) {

    a2pico_init();

    a2pico_resethandler(&resethandler);

    // Core 1's own SysTick, free-running at the processor clock. Used only to
    // measure the gap between consecutive captures - it is core local, so
    // reading it costs far less than the hardware timer would.
    systick_hw->rvr = 0x00FFFFFF;
    systick_hw->cvr = 0;
    systick_hw->csr = 0x5;      // ENABLE | CLKSOURCE = processor

    while (true) {
        uint32_t pico = a2pico_getaddr();
        uint32_t port = pico & PORT_MASK;

        if (!(pico & IOR_BIT)) {                // 8080 IN cycle

            if (port == PORT_DATA) {
                /*
                The elapsed time only means anything if the cycle immediately
                before this one was also a DATA read. rd_last_tick is written
                nowhere else, so any other traffic on the bus - and core 1 sees
                every I/O cycle in the machine, not just ours - leaves it stale
                while the 24 bit SysTick counter free-runs and wraps every
                83.9ms. The difference then sweeps the whole range and dips
                below DEDUP_TICKS periodically, eating good reads.

                Harmless while the FIFO is empty, because a wrongly suppressed
                read re-presents FFh and an empty FIFO returns FFh anyway -
                which is exactly why this went unnoticed here and only showed
                up in examples/term, where a ROM transfer shares the loop.
                */
                uint32_t tick = systick_hw->cvr;    // counts down
                uint32_t dt   = (rd_last_tick - tick) & 0x00FFFFFFu;
                rd_last_tick  = tick;

                /*
                Only reachable with PMD85_FI2_FILTER off. Written as a runtime
                condition rather than #if so both paths keep compiling.
                */
                if (!PMD85_FI2_FILTER
                    && rd_last_port == PORT_DATA && dt < DEDUP_TICKS) {
                    // The /IOR runt and the real strobe of one access. Same
                    // byte again, and do not advance.
                    a2pico_putdata(rd_last_byte);
#if PIO_DEBUG
                    n_rd_dup++;
#endif
                } else {
                    uint32_t t = tail;
                    uint8_t  b;
                    if (head != t) {
                        b    = fifo[t & FIFO_MASK];
                        tail = t + 1;
                    } else {
                        b = 0xFF;
                    }
                    // Put the byte on the bus first, bookkeeping after.
                    a2pico_putdata(b);
                    rd_last_byte = b;
                }
#if PIO_DEBUG
                /*
                After the response, so this costs no read latency. An IN
                instruction is 10 T-states, ~4.9us at 2.048MHz. So a gap of
                5us or more means two genuine I/O machine cycles, while a
                sub-microsecond gap means one assertion split by a glitch.
                */
                uint32_t now = time_us_32();
                n_rd_data++;
                trc[trc_n & (TRACE_N - 1)]    = pico;
                trc_dt[trc_n & (TRACE_N - 1)] = now - trc_last;
                trc_last = now;
                trc_n++;
#endif
            } else if (port == PORT_STAT) {
#if PIO_DEBUG
                n_rd_stat++;
#endif
                a2pico_putdata(head != tail);
            }
            // Any other port belongs to someone else - stay off the bus.

        } else {                                // 8080 OUT cycle

            // Always drain the 'write' state machine, even for ports that are
            // not ours. Its RX FIFO is only four deep, and leaving bytes in it
            // would desynchronize every later write cycle.
            uint32_t data = a2pico_getdata();

            if (port == PORT_DATA) {
#if PIO_DEBUG
                n_wr_data++;
#endif
                uint32_t h = head;
                if (h - tail < FIFO_SIZE) {
                    fifo[h & FIFO_MASK] = data;
                    head = h + 1;
                }
                // Full - discard the byte.
            } else if (port == PORT_STAT) {
#if PIO_DEBUG
                n_wr_stat++;
#endif
                tail = head;                    // one store, always consistent
            }
        }

        // Last thing in the iteration, so it never delays a2pico_putdata().
        rd_last_port = port;
    }
}

int main(void) {
    // Settle the clock before core 1 starts, so that the PIO delay slots are
    // worth what the .pio file says they are (63 cycles = ~315ns at 200MHz).
    set_sys_clock_khz(200000, false);

    busctrl_hw->priority = BUSCTRL_BUS_PRIORITY_PROC1_BITS;
    multicore_launch_core1(board);

    if (a2pico_led() >= 0) {
        gpio_init(a2pico_led());
        gpio_set_dir(a2pico_led(), GPIO_OUT);
    }

    stdio_usb_init();

#if BENCH_FI2
    // 200MHz / 97.65625 = exactly 2.048MHz, the PMD 85's CPU clock.
    clock_gpio_init(GPIO_GPOUT0, CLOCKS_CLK_GPOUT0_CTRL_AUXSRC_VALUE_CLK_SYS,
                    97.65625f);
#endif

    // FI2 runs at 2.048MHz, so this (512000) fires roughly 4x per second.
    a2pico_synchandler(synchandler, 512000); // Change to 2048000 to get 1Hz syncs

    // Heartbeat driven by the Pico's own timer, so that it also runs on a
    // bench with nothing attached. FI2 only ticks when the PMD 85 is powered
    // and connected, so its state is reported rather than relied upon.
    uint32_t        seen = 0;
    absolute_time_t next = make_timeout_time_ms(1000);

    int led = a2pico_led();

    while (true) {
        if (time_reached(next)) {
            next = make_timeout_time_ms(1000);

            uint32_t now = syncs;

            // Snapshot both counters once: core 1 may move them underneath us,
            // and a torn 'used' count would be confusing rather than merely
            // one byte stale.
            uint32_t h = head, t = tail;
            uint32_t used = h - t;
            uint32_t show = used < PREVIEW ? used : PREVIEW;

            printf("FIFO %u/%u  FI2 %s", (unsigned)used, (unsigned)FIFO_SIZE,
                                         now != seen ? "running" : "absent");

            // Oldest bytes first - the order a subsequent IN 3Fh would see.
            if (show) {
                printf("  ");
                for (uint32_t i = 0; i < show; i++) {
                    printf("%02X ", fifo[(t + i) & FIFO_MASK]);
                }
                printf(" \"");
                for (uint32_t i = 0; i < show; i++) {
                    uint8_t c = fifo[(t + i) & FIFO_MASK];
                    putchar(c >= 0x20 && c < 0x7F ? c : '.');
                }
                printf("\"%s", used > show ? " ..." : "");
            }
            printf("\n");

#if PIO_DEBUG
            /*
            flevel packs 4-bit FIFO fill levels: TXn at bit 8n, RXn at bit
            8n+4. fdebug is sticky: RXUNDER at bit 8+n, TXOVER at 16+n,
            TXSTALL at 24+n. A wedged state machine shows up as a PC that
            never moves, or a FIFO level pinned at 4.
            */
            uint32_t fl = pio0->flevel, fd = pio0->fdebug;
            /*
            Read the actual SM_ENABLE bits rather than inferring the state
            from the edge counters. a2pico_init() synthesises one falling
            edge to start the machines before the demo's handler is even
            registered, so that edge is never counted and 'hi == lo' is not
            the right test. CTRL is the truth.
            */
            unsigned smen = pio0->ctrl & 0x7;   // addr | read | write

            printf("  cyc rd3F=%u(dup %u) rd3E=%u wr3F=%u wr3E=%u | res %u/%u sm=%u %s | "
                   "glitch %u | addr pc=%u rx=%u | read pc=%u tx=%u | write pc=%u rx=%u | "
                   "fdebug=%08lx\n",
                   (unsigned)n_rd_data, (unsigned)n_rd_dup, (unsigned)n_rd_stat,
                   (unsigned)n_wr_data, (unsigned)n_wr_stat,
                   (unsigned)n_res_hi, (unsigned)n_res_lo,
                   smen, smen == 0x7 ? "RUN" : "*STOPPED*",
                   (unsigned)a2pico_res_glitches,
                   pio_sm_get_pc(pio0, SM_ADDR),  (unsigned)((fl >>  4) & 0xF),
                   pio_sm_get_pc(pio0, SM_READ),  (unsigned)((fl >>  8) & 0xF),
                   pio_sm_get_pc(pio0, SM_WRITE), (unsigned)((fl >> 20) & 0xF),
                   (unsigned long)fd);
            pio0->fdebug = fd;          // clear the sticky bits just read

            // Last four PORT_DATA captures, oldest first: port, the data bits
            // sampled at capture time, and the two strobe bits.
            if (trc_n) {
                uint32_t n = trc_n < 4 ? trc_n : 4;
                printf("  trace");
                for (uint32_t i = n; i-- > 0; ) {
                    uint32_t k = (trc_n - 1 - i) & (TRACE_N - 1);
                    uint32_t w = trc[k];
                    printf(" [%02X d=%02X r%u w%u +%luus]",
                           (unsigned)(w & 0xFF), (unsigned)((w >> 8) & 0xFF),
                           (unsigned)((w >> 16) & 1), (unsigned)((w >> 17) & 1),
                           (unsigned long)trc_dt[k]);
                }
                printf("\n");
            }
#endif
            if (seen != now) {
#if BENCH_FI2
                if (led >= 0) gpio_xor_mask(1u << led);
#endif
                seen = now;
            }
            else {
#if BENCH_FI2
                if (led >= 0) gpio_put(led, false);
#endif
            }
        }

        if (reset) {
            reset = false;
            printf("** RESET **\n");
        }

#if !BENCH_FI2
        if (led >= 0) gpio_put(led, head != tail);
#endif
    }
}
