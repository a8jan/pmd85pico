/*

MIT License

Copyright (c) 2026 Oliver Schmidt (https://a2retro.de/)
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

#include <hardware/adc.h>

#include "pmd85pico2.pio.h"

#include "pmd85pico.h"

// PIO0
#define SM_SYNC   3

// PIO1
#define SM_IOR    0
#define SM_IOW    1

/*

Drive strength for D0-D7. Upstream A2Pico uses 12mA because an Apple II
backplane is heavily loaded; a PMD 85 K1 cable is a single CMOS load, so the
extra current buys nothing and costs di/dt. Eight outputs switching together
at 12mA is enough to bounce the local ground reference on a breadboard, which
shows up as phantom edges on nearby inputs - /IOR re-triggering, or worse, a
phantom RES assertion that silently stops the state machines.

Raise it only if the data lines fail to reach a valid level in time.

*/

#ifndef PMD85_DATA_DRIVE
#define PMD85_DATA_DRIVE GPIO_DRIVE_STRENGTH_4MA
#endif

/*

RES is driven actively by the 8224, so no pull is needed in principle, and
upstream disables all pulls. Enabling a pull-down costs nothing electrically
(it cannot fight the 8224) and biases the line towards 'not in reset', which
hardens the one input whose false assertion is silent and fatal.

*/

#ifndef PMD85_RESET_PULLDOWN
#define PMD85_RESET_PULLDOWN 1
#endif

static volatile int wifi = -1;

static struct {
    uint          offset;
    pio_sm_config config;
} a2_sm[3];

static void(*a2_resethandler)(bool);

static void(*a2_synchandler)(void);

/*

The PMD 85 RES line on K1 pin 17 is ACTIVE HIGH - on the original ROM module it
drives the 8255A RESET input (pin 35) directly, with no inversion in between.
So the edges here are inverted compared to the Apple II's active low /RESET:
a rising edge asserts reset, a falling edge releases it.

*/

volatile uint32_t a2pico_res_glitches;

/*

RES is noise sensitive in practice - switching a CRT on nearby is enough to
inject edges. Two filters run before either edge is acted on:

- Both edge flags set in one call means the pulse was shorter than the
  interrupt latency. That is never a real reset. The 8224 holds RES for the
  entire power-on pulse, or for as long as the key is held, so its edges are
  milliseconds apart and always arrive separately.

- Otherwise the level must still match the edge. A spike is long over by the
  time this handler runs.

The upstream code did neither, and its 'else' made the failure silent and
permanent: a narrow spike set both flags, took the rise branch, disabled the
state machines, and discarded the matching fall. Only the falling edge reports
to the application, so the card simply went deaf with nothing on the console.
Each such spike showed up as one unmatched rising edge in the counters.

*/

static void __time_critical_func(a2_reset)(uint gpio, uint32_t events) {
    const uint32_t both = GPIO_IRQ_EDGE_RISE | GPIO_IRQ_EDGE_FALL;

    if ((events & both) == both) {
        a2pico_res_glitches++;
        return;
    }

    if (events & GPIO_IRQ_EDGE_RISE) {
        if (!gpio_get(GPIO_RESET)) {    // already gone, so it was a spike
            a2pico_res_glitches++;
            return;
        }

        pio_set_sm_mask_enabled(pio0, 0b0111, false);
        // make sure to get off the bus no matter what
        pio_sm_set_pindirs_with_mask(pio0, 0, 0, 0b11111111 << GPIO_DATA);

        void(*handler)(bool) = a2_resethandler;
        if (handler) {
            handler(true);
        }
    }
    else
    if (events & GPIO_IRQ_EDGE_FALL) {
        if (gpio_get(GPIO_RESET)) {     // already back high, so a spike
            a2pico_res_glitches++;
            return;
        }

        for (uint sm = 0; sm < 3; sm++) {
            pio_sm_init(pio0, sm, a2_sm[sm].offset, &a2_sm[sm].config);
        }
        pio_set_sm_mask_enabled(pio0, 0b0111, true);

        void(*handler)(bool) = a2_resethandler;
        if (handler) {
            handler(false);
        }
    }
}

void a2pico_init(void) {
    // see 'Connecting to the Internet with Raspberry Pi Pico W-series.'
    //     section 'Which hardware am I running on?'
    adc_init();
    adc_gpio_init(29);
    adc_select_input(3);
    wifi = adc_read() < 500;

    // A0-A7, D0-D7, /IOR and /IOW form one contiguous block so that the 'addr'
    // state machine can latch all of them with a single 'in pins, SIZE_ADDR'.
    for (uint gpio = GPIO_ADDR; gpio < GPIO_ADDR + SIZE_ADDR; gpio++) {
        pio_gpio_init(pio0, gpio);
        gpio_disable_pulls(gpio);
        gpio_set_input_hysteresis_enabled(gpio, false);
        gpio_set_drive_strength(gpio, PMD85_DATA_DRIVE);
    }

    pio_gpio_init(pio0, GPIO_FI2);
    gpio_disable_pulls(GPIO_FI2);

    gpio_init(GPIO_IRQ);
    gpio_disable_pulls(GPIO_IRQ);
    gpio_set_drive_strength(GPIO_IRQ, GPIO_DRIVE_STRENGTH_12MA);
    gpio_put(GPIO_IRQ, false);  // active low, asserted by switching to output

    gpio_init(GPIO_RESET);
#if PMD85_RESET_PULLDOWN
    gpio_pull_down(GPIO_RESET);
#else
    gpio_disable_pulls(GPIO_RESET);
#endif

    pio_claim_sm_mask(pio0, 0b1111);  // incl. sync

    a2_sm[SM_ADDR].offset = pio_add_program(pio0, &addr_program);
    a2_sm[SM_ADDR].config = addr_program_get_default_config(a2_sm[SM_ADDR].offset);
    addr_program_set_config(&a2_sm[SM_ADDR].config);

#if PMD85_FI2_FILTER
    a2_sm[SM_READ].offset = pio_add_program(pio0, &read_fi2_program);
    a2_sm[SM_READ].config = read_fi2_program_get_default_config(a2_sm[SM_READ].offset);
    read_fi2_program_set_config(&a2_sm[SM_READ].config);
#else
    a2_sm[SM_READ].offset = pio_add_program(pio0, &read_program);
    a2_sm[SM_READ].config = read_program_get_default_config(a2_sm[SM_READ].offset);
    read_program_set_config(&a2_sm[SM_READ].config);
#endif

    a2_sm[SM_WRITE].offset = pio_add_program(pio0, &write_program);
    a2_sm[SM_WRITE].config = write_program_get_default_config(a2_sm[SM_WRITE].offset);
    write_program_set_config(&a2_sm[SM_WRITE].config);

    // The /IOR and /IOW watchers live on PIO1 because PIO0 is full. They need
    // no pio_gpio_init() of their own: a PIO block can sample any GPIO whose
    // input buffer is enabled, regardless of which block the pin is function
    // selected to - and GPIO_IOR/GPIO_IOW were already initialized above as
    // part of the GPIO_ADDR block. These two state machines are never stopped,
    // not even while the PMD 85 is held in reset.
    pio_claim_sm_mask(pio1, 0b0011);

    uint          offset;
    pio_sm_config config;

#if PMD85_FI2_FILTER
    offset = pio_add_program(pio1, &ior_fi2_program);
    config = ior_fi2_program_get_default_config(offset);
    ior_fi2_program_set_config(&config);
#else
    offset = pio_add_program(pio1, &ior_program);
    config = ior_program_get_default_config(offset);
    ior_program_set_config(&config);
#endif
    pio_sm_init(pio1, SM_IOR, offset, &config);

    offset = pio_add_program(pio1, &iow_program);
    config = iow_program_get_default_config(offset);
    iow_program_set_config(&config);
    pio_sm_init(pio1, SM_IOW, offset, &config);

    pio_set_sm_mask_enabled(pio1, 0b0011, true);

    gpio_set_irq_enabled_with_callback(GPIO_RESET, GPIO_IRQ_EDGE_FALL
                                                 | GPIO_IRQ_EDGE_RISE, true, a2_reset);
    if (!gpio_get(GPIO_RESET)) {  // active high, so low means 'not in reset'
        a2_reset(GPIO_RESET, GPIO_IRQ_EDGE_FALL);
    }
}

bool a2pico_wifi(void) {
    while (wifi == -1) {
        tight_loop_contents();
    }
    return wifi;
}

int a2pico_led(void) {
    return a2pico_wifi() ? -1 : 25;
}

// No GPIO is left over for a hardware UART - GPIO 21/22 are the only free ones
// and neither carries a UART TX function. Use USB CDC for diagnostics instead.
int a2pico_tx(void) {
    return -1;
}

int a2pico_rx(void) {
    return -1;
}

void a2pico_resethandler(void(*handler)(bool)) {
    a2_resethandler = handler;
}

static void a2_sync(void) {
    a2_synchandler();
    pio_interrupt_clear(pio0, 0);
}

void a2pico_synchandler(void(*handler)(void), uint32_t counter) {
    static int           offset = -1;
    static pio_sm_config config;

    if (offset < 0) {
        offset = pio_add_program(pio0, &sync_program);
        config = sync_program_get_default_config(offset);
        pio_set_irq0_source_enabled(pio0, pis_interrupt0, true);
        irq_set_exclusive_handler(PIO0_IRQ_0, a2_sync);
    }

    pio_sm_set_enabled(pio0, SM_SYNC, false);
    irq_set_enabled(PIO0_IRQ_0, false);
    pio_interrupt_clear(pio0, 0);

    a2_synchandler = handler;

    if (handler != NULL) {
        pio_sm_init(pio0, SM_SYNC, offset, &config);
        pio_sm_put(pio0, SM_SYNC, counter - 1);

        irq_set_enabled(PIO0_IRQ_0, true);
        pio_sm_set_enabled(pio0, SM_SYNC, true);
    }
}
