/*

A 32KB FIFO behind two 8080 I/O ports.

    IN  3Fh     pop a byte, or FFh if the FIFO is empty
    OUT 3Fh     push a byte, discarded if the FIFO is full
    IN  3Eh     1 if the FIFO holds anything, 0 if it is empty
    OUT 3Eh     clear the FIFO (the value written is ignored)

Both ports have A2 high, while a PMD 85 ROM module selects its 8255A with A2
low, so this cannot collide with one. All eight address lines are decoded, so
the card answers at exactly 3Eh and 3Fh.

The Pico LED is lit while the FIFO holds anything - handy for confirming that
writes land before any byte has been read back.

An 8080 exercise for the monitor - two routines, three entry points, each
ending in RET so they can be called individually:

    1000h   flush the FIFO, then push 'A' and 'B'
    1004h   push 'A' and 'B' only, no flush
    1010h   drain up to 32 bytes into memory at 1100h

    1000  3E 00     flush:  MVI  A,00h      ; value is ignored by port 3Eh
    1002  D3 3E             OUT  3Eh        ; clear the FIFO
    1004  3E 41     push:   MVI  A,41h      ; <-- second entry point
    1006  D3 3F             OUT  3Fh        ; push 'A'
    1008  3E 42             MVI  A,42h
    100A  D3 3F             OUT  3Fh        ; push 'B'
    100C  C9                RET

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

Call 1000h then 1010h and HL comes back as 1102h, with 41h at 1100h and 42h at
1101h.

The 32 byte limit is not tidiness. The loop's only other exit is the status
port reading zero, and if the card is absent, IN 3Eh returns whatever floats on
the bus - almost certainly FFh - which never looks empty. Sixteen or more FFh
bytes at 1100h therefore means "the card never drove the bus", which is a
different fault from wrong data.

A FIFO pop is destructive, so this example depends on the library filtering the
PMD 85's split read strobe - see the top level README.md. examples/fifo-read-
dedupe is the same card with that filter off, showing what a device model has
to do for itself instead.

*/

#include <stdio.h>
#include <pico/stdlib.h>
#include <pico/multicore.h>
#include <hardware/clocks.h>
#include <hardware/structs/busctrl.h>

#include <pmd85pico.h>

#if !PMD85_FI2_FILTER
#error "examples/fifo needs PMD85_FI2_FILTER - a FIFO pop is destructive. \
See examples/fifo-read-dedupe for the unfiltered version."
#endif

#define PORT_DATA   0x3F
#define PORT_STAT   0x3E

#define FIFO_SIZE   32768u              // must be a power of two
#define FIFO_MASK   (FIFO_SIZE - 1)

static uint8_t           fifo[FIFO_SIZE];

/*
Free-running indices, never wrapped: empty is head == tail, full is
head - tail == FIFO_SIZE, and clearing is the single store tail = head.
Only core 1 writes them, so no locking is needed.
*/
static volatile uint32_t head, tail;

static void __time_critical_func(resethandler)(bool asserted) {
    if (asserted) {
        a2pico_irq(false);
    } else {
        tail = head;                    // one store, always consistent
    }
}

// Core 1 owns the bus. Runs from RAM, never interrupted.
static void __time_critical_func(board)(void) {

    a2pico_init();

    a2pico_resethandler(&resethandler);

    while (true) {
        uint32_t pico = a2pico_getaddr();
        uint32_t port = pico & PORT_MASK;

        if (!(pico & IOR_BIT)) {                    // 8080 IN cycle

            if (port == PORT_DATA) {

                uint32_t t = tail;
                uint8_t  b = 0xFF;                  // empty reads as FFh

                if (head != t) {
                    b    = fifo[t & FIFO_MASK];
                    tail = t + 1;
                }
                a2pico_putdata(b);

            } else if (port == PORT_STAT) {

                a2pico_putdata(head != tail ? 1 : 0);
            }

        } else {                                    // 8080 OUT cycle

            // Drain the write state machine even for foreign ports - its RX
            // FIFO is four deep and stale entries desynchronise later writes.
            uint32_t data = a2pico_getdata();

            if (port == PORT_DATA) {

                uint32_t h = head;
                if (h - tail < FIFO_SIZE) {         // silently drop when full
                    fifo[h & FIFO_MASK] = (uint8_t)data;
                    head = h + 1;
                }

            } else if (port == PORT_STAT) {

                tail = head;                        // clear
            }
        }
    }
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
            printf("FIFO %u/%u\n", (unsigned)(head - tail), (unsigned)FIFO_SIZE);
        }

        if (led >= 0) {
            gpio_put(led, head != tail);
        }
    }
}
