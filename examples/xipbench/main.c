/*

How fast is a flash read, really?

The Mega ROM Module emulation needs images larger than the RP2350's SRAM (see
examples/mrm - a 512KB image misses the RAM ceiling by exactly one page), so
rom_byte() has to reach flash somehow. There are two ways to do that and the
choice is decided by one number:

    if a cold XIP read fits in the ~237ns read budget
        rom_byte() reads flash directly and mrm stays as simple as rmm

    if it does not
        the current 32KB page is copied into RAM behind a watermark, and
        rom_byte() only ever touches SRAM

Guessing is possible - 8 byte cache line, ~100MHz flash clock, a few dozen
serial clocks for address, dummy and data - but it lands close enough to 237ns
that the answer would be a coin toss. So measure it.

Conditions match examples/mrm exactly, because that is the whole point:

    - clk_sys at 200MHz
    - core 1, with BUSCTRL priority set to PROC1 as the bus code does
    - the measuring routines in RAM, so their own instruction fetches cannot
      miss and pollute the result
    - interrupts off

WHAT IS MEASURED

    baseline    the timing harness itself, against an SRAM byte. Subtracted
                from everything else.

    warm        an XIP byte already in the cache. This is the floor: what a
                flash read costs once the line is resident.

    cold        an XIP byte whose line is not cached. This is the number that
                decides the design. Sampled over a 1MB window with a prime
                stride so no two samples share a cache line and every one is a
                genuine first touch.

    line probe  sixteen consecutive bytes from a cold line, timed one at a
                time. The pattern shows the cache line size directly rather
                than taking XIP_CACHE_LINE_SIZE on faith.

    bulk        memcpy and DMA of a 32KB page from flash to RAM. This is the
                page buffer's fill rate, which sets how fast the watermark
                advances if the page buffer turns out to be needed.

Reading is done straight from XIP_BASE + offset rather than from an embedded
image. The timing is a property of the QMI and the cache, not of the data, and
this way the example carries no payload.

*/

#include <stdio.h>
#include <pico/stdlib.h>
#include <pico/multicore.h>
#include <hardware/clocks.h>
#include <hardware/dma.h>
#include <hardware/sync.h>
#include <hardware/structs/busctrl.h>
#include <hardware/structs/systick.h>
#include <hardware/structs/qmi.h>
#include <hardware/regs/qmi.h>
#include <hardware/xip_cache.h>

// The PMD 85 gives us this long from /IOR falling to needing data on the bus.
// See the PLATFORM QUIRK block in pmd85pico.h for where it comes from.
#define BUDGET_NS   237

#define WINDOW      (1u << 20)              // 1MB of flash to sample
#define LINE        XIP_CACHE_LINE_SIZE     // 8 bytes on RP2350
#define LINES       (WINDOW / LINE)
#define STRIDE      4099u                   // prime, so the walk never repeats
#define SAMPLES     4096u

#define PAGE_SIZE   0x8000u                 // one Mega ROM Module page

static uint8_t  page_buf[PAGE_SIZE] __attribute__((aligned(4)));
static volatile uint8_t ram_probe;

static uint32_t clk_mhz;

// SysTick counts down, 24 bits, at the processor clock.
static inline uint32_t tick(void) { return systick_hw->cvr; }

static inline uint32_t elapsed(uint32_t t0, uint32_t t1) {
    return (t0 - t1) & 0x00FFFFFFu;
}

static uint32_t ticks_to_ns(uint32_t t) {
    return (uint32_t)(((uint64_t)t * 1000u) / clk_mhz);
}

// Saturating, because a warm XIP read can land a tick under the SRAM
// baseline's minimum and wrapping that would print a nonsense microsecond.
static uint32_t sub_base(uint32_t v, uint32_t b) { return v > b ? v - b : 0; }

/*

Time one byte load. The asm barrier forces the loaded value into a register
before the second SysTick read, so the load has to have completed - otherwise
an in-order core would happily retire the timestamp read first and we would
measure nothing at all.

*/

static uint32_t __not_in_flash_func(time_read8)(const volatile uint8_t *p) {
    uint32_t t0 = tick();
    uint8_t v = *p;
    __asm volatile ("" :: "r" (v) : "memory");
    uint32_t t1 = tick();
    return elapsed(t0, t1);
}

typedef struct { uint32_t min, max; uint64_t sum; uint32_t n; } stat_t;

// Filled by core 1, printed by core 0 - stdio belongs to the core that
// initialised it, and printing from the measuring core is a needless risk.
static struct {
    stat_t   base, warm, cold;
    uint32_t probe[16];
    uint32_t cpy_ticks, dma_ticks;
    volatile bool done;
} r;

static void stat_add(stat_t *s, uint32_t v) {
    if (!s->n || v < s->min) s->min = v;
    if (!s->n || v > s->max) s->max = v;
    s->sum += v;
    s->n++;
}

static uint32_t stat_mean(const stat_t *s) {
    return s->n ? (uint32_t)(s->sum / s->n) : 0;
}

static const volatile uint8_t *xip_at(uint32_t off) {
    return (const volatile uint8_t *)(XIP_BASE + (off & (WINDOW - 1)));
}

/*

A word copy that lives in RAM, so its own instruction fetches cannot miss and
be counted as flash read time. Unrolled by four to make sure the loop, not the
QMI, is what we are not measuring.

*/

static void __not_in_flash_func(copy_words)(uint32_t *dst, const uint32_t *src,
                                            uint32_t words) {
    while (words >= 4) {
        dst[0] = src[0]; dst[1] = src[1]; dst[2] = src[2]; dst[3] = src[3];
        dst += 4; src += 4; words -= 4;
    }
    while (words--) *dst++ = *src++;
}

static void __not_in_flash_func(run)(void) {

    busctrl_hw->priority = BUSCTRL_BUS_PRIORITY_PROC1_BITS;

    systick_hw->csr = 0;
    systick_hw->rvr = 0x00FFFFFF;
    systick_hw->cvr = 0;
    systick_hw->csr = 0x5;              // ENABLE | CLKSOURCE = processor

    uint32_t irq = save_and_disable_interrupts();

    // Baseline: the harness measuring an SRAM byte.
    for (uint32_t i = 0; i < SAMPLES; i++) {
        stat_add(&r.base, time_read8(&ram_probe));
    }

    // Warm: an XIP byte whose line is already resident.
    const volatile uint8_t *w = xip_at(0x1000);
    (void)*w;
    for (uint32_t i = 0; i < SAMPLES; i++) {
        stat_add(&r.warm, time_read8(w));
    }

    /*
    Cold. The prime stride walks whole cache lines and, being coprime with the
    line count, never revisits one - so every sample is a first touch and
    therefore a genuine miss. 4096 samples out of 131072 lines, against a cache
    that holds 2048, so there is no chance of an accidental hit.
    */
    uint32_t line = 0;
    for (uint32_t i = 0; i < SAMPLES; i++) {
        line = (line + STRIDE) & (LINES - 1);
        stat_add(&r.cold, time_read8(xip_at(line * LINE)));
    }

    // Line size probe: sixteen consecutive bytes from an untouched line.
    xip_cache_invalidate_all();
    const volatile uint8_t *q = xip_at(0x9A000);
    for (uint32_t i = 0; i < 16; i++) {
        r.probe[i] = time_read8(q + i);
    }

    // Bulk: fill a 32KB page buffer, the way the flash-backed mrm would.
    xip_cache_invalidate_all();
    uint32_t t0 = tick();
    copy_words((uint32_t *)page_buf,
               (const uint32_t *)(XIP_BASE + 0x40000), PAGE_SIZE / 4);
    uint32_t t1 = tick();
    r.cpy_ticks = elapsed(t0, t1);

    // Configure the channel outside the timed region - only the transfer
    // itself is of interest, not the SDK's setup calls.
    int ch = dma_claim_unused_channel(true);
    dma_channel_config c = dma_channel_get_default_config(ch);
    channel_config_set_transfer_data_size(&c, DMA_SIZE_32);
    channel_config_set_read_increment(&c, true);
    channel_config_set_write_increment(&c, true);
    dma_channel_configure(ch, &c, page_buf,
                          (const void *)(XIP_BASE + 0x50000),
                          PAGE_SIZE / 4, false);

    xip_cache_invalidate_all();
    t0 = tick();
    dma_channel_start(ch);
    while (dma_channel_is_busy(ch)) tight_loop_contents();
    t1 = tick();
    r.dma_ticks = elapsed(t0, t1);
    dma_channel_unclaim(ch);

    restore_interrupts(irq);

    r.done = true;
    while (true) tight_loop_contents();
}

static void report(void) {

    // ---- report ----

    uint32_t timing = qmi_hw->m[0].timing;
    uint32_t rfmt   = qmi_hw->m[0].rfmt;
    uint32_t clkdiv = (timing & QMI_M0_TIMING_CLKDIV_BITS) >> QMI_M0_TIMING_CLKDIV_LSB;
    uint32_t rxdly  = (timing & QMI_M0_TIMING_RXDELAY_BITS) >> QMI_M0_TIMING_RXDELAY_LSB;
    uint32_t dummy  = (rfmt & QMI_M0_RFMT_DUMMY_LEN_BITS) >> QMI_M0_RFMT_DUMMY_LEN_LSB;

    printf("\nXIP read benchmark\n");
    printf("==================\n\n");
    printf("clk_sys        %u MHz\n", clk_mhz);
    printf("QMI clkdiv     %u  -> flash clock %u MHz\n",
           clkdiv, clkdiv ? clk_mhz / clkdiv : 0);
    printf("QMI rxdelay    %u    dummy_len %u\n", rxdly, dummy);
    printf("cache          %u KB, %u byte lines\n\n",
           XIP_CACHE_SIZE / 1024, LINE);

    uint32_t b = r.base.min;      // the harness floor, subtracted below

    printf("                       min      mean       max\n");
    printf("baseline (SRAM)    %5u ns %5u ns %5u ns   <- harness cost\n",
           ticks_to_ns(r.base.min), ticks_to_ns(stat_mean(&r.base)),
           ticks_to_ns(r.base.max));
    printf("XIP warm (hit)     %5u ns %5u ns %5u ns\n",
           ticks_to_ns(sub_base(r.warm.min, b)),
           ticks_to_ns(sub_base(stat_mean(&r.warm), b)),
           ticks_to_ns(sub_base(r.warm.max, b)));
    printf("XIP cold (miss)    %5u ns %5u ns %5u ns   <- decides the design\n\n",
           ticks_to_ns(sub_base(r.cold.min, b)),
           ticks_to_ns(sub_base(stat_mean(&r.cold), b)),
           ticks_to_ns(sub_base(r.cold.max, b)));

    printf("cache line probe, 16 consecutive bytes from a cold line:\n  ");
    for (uint32_t i = 0; i < 16; i++) {
        printf("%4u", ticks_to_ns(sub_base(r.probe[i], b)));
    }
    printf("  ns\n  (a miss every %u bytes confirms the line size)\n\n", LINE);

    uint64_t hz = (uint64_t)clk_mhz * 1000000u;
    printf("32KB page fill:\n");
    printf("  memcpy  %6u us   %4u MB/s\n",
           (unsigned)(ticks_to_ns(r.cpy_ticks) / 1000),
           (unsigned)((uint64_t)PAGE_SIZE * hz / r.cpy_ticks / 1000000u));
    printf("  DMA     %6u us   %4u MB/s\n\n",
           (unsigned)(ticks_to_ns(r.dma_ticks) / 1000),
           (unsigned)((uint64_t)PAGE_SIZE * hz / r.dma_ticks / 1000000u));

    // ---- verdict ----

    uint32_t worst = ticks_to_ns(sub_base(r.cold.max, b));
    printf("PMD 85 read budget is %u ns.\n", BUDGET_NS);
    if (worst <= BUDGET_NS) {
        printf("VERDICT: a cold read fits with %u ns to spare.\n"
               "         rom_byte() can read flash directly - no page buffer.\n",
               BUDGET_NS - worst);
    } else {
        printf("VERDICT: a cold read overruns by %u ns.\n"
               "         mrm needs the 32KB page buffer; rom_byte() must only\n"
               "         ever touch SRAM.\n", worst - BUDGET_NS);
        uint32_t fill_us = ticks_to_ns(r.dma_ticks) / 1000;
        printf("         At the DMA rate above a page fills in ~%u us, while\n"
               "         the 8080 consumes a byte every ~50 us - so a watermark\n"
               "         is ahead of the reader by ~%u bytes before the first\n"
               "         IN of the new page even arrives.\n",
               fill_us, fill_us ? PAGE_SIZE / (fill_us / 50 + 1) : 0);
    }
    printf("\n");
}

int main(void) {
    set_sys_clock_khz(200000, false);
    stdio_usb_init();

    clk_mhz = clock_get_hz(clk_sys) / 1000000u;

    // Wait for the USB console, otherwise the report goes nowhere.
    for (int i = 0; i < 50 && !stdio_usb_connected(); i++) {
        sleep_ms(100);
    }
    sleep_ms(500);

    multicore_launch_core1(run);

    while (!r.done) {
        tight_loop_contents();
    }

    report();

    // Repeat the report every few seconds - the console is often attached
    // after the board has already booted.
    while (true) {
        sleep_ms(5000);
        report();
    }
}
