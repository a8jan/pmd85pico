/*

I/O logger: watches the PMD 85's bus and reports what the machine is doing.

This emulates nothing. It answers no port, drives no data, and is invisible to
the software running on the machine - so it can sit alongside a real peripheral
on a pass-through connector and watch the two talk.

It works because /IOR and /IOW reach K1 undecoded, straight off the 8228 with
no address pre-decoding anywhere between. Every card therefore sees EVERY I/O
cycle in the machine, not only the ones addressed to it. That is normally a
nuisance - it is why a card must decode A0-A7 itself - but it makes a logger
free.

Once a second it prints what happened in that second:

    IOLOG int: 3 (low)
        rd: F5=142 F8=1054 F9=2 FA=2
        wr: 6F=17 F9=527 FA=527 FB=1

Counts are LOGICAL accesses, one per 8080 IN or OUT instruction, not bus
strobes. The PMD 85 delivers every read strobe twice and the library filters
the repeat out - see the top level README.md - so what is reported is what the
software did, which is the interesting question.

A second with no I/O at all prints nothing, so a quiet machine leaves a quiet
console.

/INT is sampled rather than driven. The library leaves it an input unless
a2pico_irq() is called, and this example never calls it, so the pin is simply
read. The count is assertions - high-to-low transitions - and the level in
brackets is where it sits at the moment of printing, which distinguishes a busy
line from one stuck low with an unacknowledged interrupt.

Sampling is done on core 1 between bus cycles rather than by GPIO interrupt,
because the library already owns the GPIO IRQ callback for RES. /INT is level
sensitive and the 8080 holds it until its handler acknowledges, so anything
long enough to interrupt the CPU is long enough to be seen here.

*/

#include <stdio.h>
#include <pico/stdlib.h>
#include <pico/multicore.h>
#include <hardware/clocks.h>
#include <hardware/structs/busctrl.h>

#include <pmd85pico.h>

#if !PMD85_FI2_FILTER
#error "examples/iologger needs PMD85_FI2_FILTER, so that counts are one per \
8080 instruction rather than one per bus strobe."
#endif

/*
One counter per port per direction. Core 1 increments, core 0 reads and clears
- a count lost to that race is one access in a report of thousands, and not
worth a lock on the bus path.

32 bit, not 16. A tight unrolled polling loop - IN 3Eh three times then JMP -
manages about 62000 reads per second on a 2.048MHz 8080, which is close enough
to 65536 that a 16 bit counter silently wraps and reports a plausible but wrong
number. 4.3 billion per second is not a limit this machine can approach.
*/
static volatile uint32_t rd_count[256];
static volatile uint32_t wr_count[256];

static volatile uint32_t int_asserts;   // /INT high-to-low transitions
static volatile uint32_t resets;        // RES released, i.e. machine restarted

/*
The library reports RES on RELEASE, not assertion, and only after rejecting
spikes - so this counts genuine restarts rather than noise on the line. There
is no state here to clear; a reset is worth reporting purely because it
explains the burst of unfamiliar ports that follows it.
*/
static void __time_critical_func(resethandler)(bool asserted) {
    if (!asserted) {
        resets++;
    }
}

// Core 1 owns the bus. Runs from RAM, never interrupted.
static void __time_critical_func(board)(void) {

    bool int_prev = true;               // /INT idles high

    a2pico_init();

    a2pico_resethandler(&resethandler);

    while (true) {
        uint32_t pico = a2pico_getaddr();
        uint32_t port = pico & PORT_MASK;

        if (!(pico & IOR_BIT)) {                    // 8080 IN cycle

            rd_count[port]++;

        } else {                                    // 8080 OUT cycle

            // Drain the write state machine even though we ignore the value -
            // its RX FIFO is four deep and stale entries desynchronise later
            // writes.
            (void)a2pico_getdata();

            wr_count[port]++;
        }

        // Between cycles, so it never delays anything on the bus.
        bool int_now = gpio_get(GPIO_IRQ);
        if (int_prev && !int_now) {
            int_asserts++;
        }
        int_prev = int_now;
    }
}

/*
Snapshot one direction and clear it in the same pass, so a port is read exactly
once per report. Anything core 1 counts between the read and the clear is lost,
which is one access in a report of thousands - not worth a lock on the bus
path. Returns how many ports had traffic.
*/
static unsigned snapshot(volatile uint32_t *count, uint32_t *out) {
    unsigned seen = 0;

    for (unsigned port = 0; port < 256; port++) {
        uint32_t n = count[port];
        if (n) {
            count[port] -= n;   // subtract, so a concurrent increment survives
            seen++;
        }
        out[port] = n;
    }
    return seen;
}

static void report(const char *what, const uint32_t *count) {
    printf("    %s:", what);
    for (unsigned port = 0; port < 256; port++) {
        if (count[port]) {
            printf(" %02X=%u", port, (unsigned)count[port]);
        }
    }
    printf("\n");
}

int main(void) {
    set_sys_clock_khz(200000, false);

    busctrl_hw->priority = BUSCTRL_BUS_PRIORITY_PROC1_BITS;
    multicore_launch_core1(board);

    const int led = a2pico_led();
    if (led >= 0) {
        gpio_init(led);
        gpio_set_dir(led, GPIO_OUT);
    }

    stdio_usb_init();

    absolute_time_t next = make_timeout_time_ms(1000);

    while (true) {
        if (time_reached(next)) {
            next = make_timeout_time_ms(1000);

            uint32_t ints = int_asserts;
            int_asserts -= ints;        // subtract rather than zero, so an
                                        // assertion arriving mid-report is
                                        // carried into the next one

            uint32_t rst = resets;
            resets -= rst;

            /*
            Snapshot both directions before printing anything, so each counter
            is read exactly once and a silent second stays silent.
            */
            static uint32_t rd[256], wr[256];
            unsigned rd_seen = snapshot(rd_count, rd);
            unsigned wr_seen = snapshot(wr_count, wr);

            if (rd_seen || wr_seen || ints || rst) {
                printf("IOLOG int: %u (%s)%s\n",
                       (unsigned)ints, gpio_get(GPIO_IRQ) ? "high" : "low",
                       rst ? "  ** RESET **" : "");
                if (rd_seen) report("rd", rd);
                if (wr_seen) report("wr", wr);
            }

            if (led >= 0) {
                gpio_put(led, rd_seen || wr_seen);
            }
        }
    }
}
