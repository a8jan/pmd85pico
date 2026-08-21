/*

PMD 85 Mega ROM Module emulation.

The Mega module is the v3 ROM module with a page register bolted on top. Same
8255A, same CS on A2, same register layout - so everything in examples/rmm
applies here, and a plain 32KB v3 image runs unchanged with the page left at
zero.

Everything below was traced from the rev 2.0 schematic, published at
web.archive.org/web/20170906110934/http://www.nostalcomp.cz/pmd_megamodul.php

    address = (page << 15) | ((PC & 0x7F) << 8) | PB

Three differences from the v1/v3 module, all traced from the schematic:

- THE PAGE REGISTER IS AT PORT 6Fh, WRITE ONLY, AND FULLY DECODED. IO5 (7430,
  8-input NAND) takes /A7, /A4, A1, A0, A2, A3, A5, A6, so it answers only to
  0110 1111. IO7D inverts that, IO7C inverts /IOW, and IO7B NANDs the two into
  the active-low LD of the counters. Nothing drives the bus on a read of 6Fh,
  so IN 6Fh is simply not ours - and because 6Fh has A2 HIGH it falls outside
  IS_OURS() anyway, which is exactly how the hardware keeps the two decodes
  from colliding.

- THE PAGE IS FOUR OR FIVE BITS, AND THE REST MIRROR. IO8 (74193) latches
  D0-D3 into AR15-AR18. IO9, a second 74193, latches D4 into CE0 - whose
  inverse is CE1 - selecting between the two 27C040/29F040 sockets; its B/C/D
  inputs are grounded. So the map is linear and D5-D7 are discarded.

  How many bits actually latch depends on which module you have. The original
  512KB build has one socket and needs only IO8, so nothing latches D4 at all
  and THE PAGE WRAPS MODULO 16: writing 255 selects page 15, writing 16
  selects page 0. The rev 2.0 board in the schematic fits IO9 as well, giving
  32 pages of 32KB = 1MB, wrapping modulo 32.

  This is not academic. The Bad Apple demo drives the page register with values
  well past 15 and relies on the wrap; emulating five bits on a 512KB image
  sends it reading page 30, which is past the end of the image and returns FFh.

  So the mask follows the image: 4 bits at 512KB or below, 5 bits above, which
  is the same as asking how many sockets a module that size would have had.
  Define MRM_PAGE_BITS to override, if you want to go beyond real hardware.

- PC7 IS NOT CONNECTED. Pin 10 of the 8255 is a stub on the schematic - every
  other PC pin carries a named AR8-AR14 net, PC7 has a short line ending in
  nothing. There are no EPROM bias rails to switch (v1) and no 7442 to steer
  (v3), so the customary "disconnect" write of FFh to PC just sets AR8-AR14 to
  all ones. The module keeps answering PA reads for ever.

  We reproduce that: PC7 does not gate the data path. It still drives the LED,
  because ROM software written for the older modules sets and clears it exactly
  as before, so it remains a decent activity indicator.

Both 74193s have CLR tied to the connector's RES, so a machine reset selects
page 0. (The net is labelled /RES on the schematic, but it drives 8255 pin 35
and 74193 pin 14, both active HIGH - if the label were literal the module would
sit permanently in reset. It is the active-high RES from K1 pin 17.)

The 8080 side, from the Mega module's own loader:

    MVI  A,90h  /  OUT FBh      ; mode 0, PA input, PB and PC output
    MOV  A,n    /  OUT 6Fh      ; select page
    MOV  A,E    /  OUT F9h      ; address low
    MOV  A,D    /  OUT FAh      ; address high
    IN   F8h                    ; read the byte
    ...
    DCR  A      /  OUT FAh      ; A=FFh, "disconnect" - a no-op on this module

Reading past 8000h is the loader's business, not ours: it watches for H reaching
80h, bumps the page and restarts at offset zero.

As in examples/rmm there is no de-duplication. The PMD 85 delivers every read
strobe twice (see the PLATFORM QUIRK block in pmd85pico.h) but a PA read is
passive, and a page write is idempotent, so both halves of a split strobe are
harmless.

ADDRESS-WRITE PREFETCH - how a 512KB image is served from flash.

The image is too big for RAM. A 512KB image misses the RP2350's ceiling by
exactly one page, and the ones in circulation are 512KB. So it stays in flash,
where examples/xipbench measured the cost of reading it:

    XIP warm (cache hit)      0 ns, below the measurement floor
    XIP cold (cache miss)   550 ns typical, 1065 ns worst
    budget                  237 ns

A cold read is two to four times over budget, and no cache built out of RAM can
change that: a miss cannot be repaired inside the strobe that caused it.

But it does not have to be. THE HARDWARE ANNOUNCES EVERY ADDRESS BEFORE IT ASKS
FOR THE BYTE. An 8255 offers no way to name an address except by writing PB and
PC, so a read from a new address is always preceded by writes naming it - not
usually, not heuristically, but by construction of the interface. The only read
not preceded by an address write is a re-read of the same address, whose line
is already resident.

The warning is enormous by our standards:

    MOV  A,D    5T
    OUT  0FAh  10T      <- the full address is known here
    IN   0F8h  10T      <- the byte is needed here

That is about 4.6us as the Mega loader writes it, and even the tightest
possible 8080 sequence - OUT followed immediately by IN, nothing between -
leaves about 3.4us. Against a 1065ns worst-case miss there is threefold margin
in the worst case the instruction set permits.

So on every write to PB, PC or the page register, core 1 reads the byte that
address now points at and throws it away. It blocks for at most ~1us in a
window where nothing else is on the bus, and the read that follows finds the
line already in the XIP cache. Prefetching on PB as well as PC costs nothing
and makes the order of the two writes irrelevant.

The split /IOR strobe stops mattering too: both halves find the line warm.

MEASURED, on a real 512KB game collection - two full game loads, ~64000 PA
reads, reaching 145KB into the image across six page switches:

    win_min   3845 ns     write to read, the whole window
    pf_max     620 ns     uncontended prefetch
              1820 ns     worst seen, queued behind core 0's flash traffic
    margin    ~2025 ns    win_min - pf_max, 53% of the window unused

    slow=0  late=0  unannounced=0

win_min barely moves - 3845, 3845, 3835 - because it is not a property of this
card at all. It is the 8080 executing OUT then IN, about 7.9 T-states, and it
is the minimum over every read the loader made.

pf_max comes in steps of 600ns: 620, 1220, 1820. One flash cache line fill per
step. The fill below reads a single line, so it can miss only once; the extra
steps are core 0's own flash traffic queued ahead of ours in the QMI. If that
ever needs to go away, the lever is getting core 0 off flash - but with 2us of
margin there is no reason to.

The instrumentation below is what produced these numbers and what would catch a
regression - see MRM_INSTRUMENT. n_slow is the headline, but note that it
cannot see an overrun on its own; that is what win_min and n_late are for.

An SD card will not fit in this window - its latency is milliseconds, three
orders of magnitude too slow - so image sources other than flash will still
need a chunk cache with the resident set prepared in advance.

*/

/*

An 8080 exercise for the monitor, matching the test pattern from
tools/mkpattern.py. That image is not a real module - the monitor will not
detect it at boot - so the card has to be exercised by hand.

Load once, run either routine:

    JOB 0010,00AB,1000      ; 171 bytes from module offset 10h to 1000h
    JUMP 1003               ; quick check
    JUMP 1030               ; soak
    DUMP 1100               ; results

JOB does not CALL the loaded code, it JUMPS to it - so a RET at the end pops
whatever the monitor left on the stack and lands nowhere. Hence 1000h is a jump
straight back to the monitor at 8C40h: JOB loads, starts it, and hands you the
prompt. JUMP does call properly, so RET works from there. It also keeps the
load and the run in separate bursts of bus activity, which makes them legible
as separate lines in the status output.

TEST 1, at 1003h. One byte from offset 0101h of each of sixteen pages into
1100h..110Fh. Expect 00 01 02 ... up to the last page in the image, then FFh.

Offset 0101h rather than 0000h because offset zero holds the ASCII tag, and
0101h is where the body pattern - page ^ high ^ low - reduces to just the page
number, so the expected values stay readable.

TEST 2, at 1030h. The soak. 65536 reads at pseudo-random offsets across all
sixteen pages, every byte verified against the pattern, in about seven seconds.

Three things make it a harder test than any real software we have:

- EVERY READ IS A FRESH ADDRESS, from a 16 bit LFSR, so no read is ever served
  out of the prefetch window left over from the last one. Sequential software
  gets seven of every eight reads for free; this gets none. It is the worst
  case for the card by construction.

- NOTHING SITS BETWEEN OUT 0FAh AND IN 0F8h, so the card is given the narrowest
  window the 8080 can produce. That is what win_min should show.

- THE PAGE IS WRITTEN UNMASKED, counting 0..255, so three quarters of the
  writes exercise the four bit counter's wrap on a 512KB image.

Results at 1100h:

    1100/1101   mismatches, 16 bit, low byte first
    1102/1103   offset of the last mismatch
    1104        page of the last mismatch, as written
    1105/1106   expected, got

Anything but zero at 1100h/1101h is a real fault. Cross-check against the
card's own counters: the soak should show pgwr=65536 and rom about 131072,
which is two bus cycles per read - the split /IOR strobe, as ever.

The pattern deliberately depends on the offset as well as the page. The earlier
version filled page n with the byte n, which cannot catch the failure that
matters most here: if the card ever served a byte from the wrong offset within
the right page, a page-constant pattern returns the correct value anyway.

tools/check8080.py runs both routines against a simulated module before any of
this reaches hardware, and checks that a deliberately corrupted byte is
detected - so the test is known to be capable of failing.

    1000  C3 40 8C  entry:  JMP  8C40h      ; straight back to the monitor
    1003  3E 90     test1:  MVI  A,90h      ; mode 0, PA in, PB and PC out
    1005  D3 FB             OUT  0FBh
    1007  21 00 11          LXI  H,1100h    ; destination pointer
    100A  0E 00             MVI  C,00h      ; page counter
    100C  79        t1lp:   MOV  A,C
    100D  D3 6F             OUT  6Fh        ; select page
    100F  3E 01             MVI  A,01h
    1011  D3 F9             OUT  0F9h       ; address low  = 01
    1013  D3 FA             OUT  0FAh       ; address high = 01, so offset 0101h
    1015  DB F8             IN   0F8h
    1017  77                MOV  M,A
    1018  23                INX  H
    1019  0C                INR  C
    101A  79                MOV  A,C
    101B  FE 10             CPI  10h        ; all sixteen pages
    101D  C2 0C 10          JNZ  t1lp
    1020  AF                XRA  A          ; leave page 0 selected
    1021  D3 6F             OUT  6Fh
    1023  C9                RET
    1024  00 x12           (padding)
    1030  3E 90     test2:  MVI  A,90h
    1032  D3 FB             OUT  0FBh
    1034  AF                XRA  A
    1035  32 00 11          STA  1100h      ; error count, low
    1038  32 01 11          STA  1101h      ; error count, high
    103B  11 E1 AC          LXI  D,0ACE1h   ; LFSR seed, any non-zero value
    103E  06 00             MVI  B,00h      ; outer count, 256
    1040  0E 00             MVI  C,00h      ; inner count and page source
    1042  7A        t2lp:   MOV  A,D        ; DE >>= 1, taps B400h - a 16 bit LFSR
    1043  B7                ORA  A          ;   clears carry
    1044  1F                RAR
    1045  57                MOV  D,A
    1046  7B                MOV  A,E
    1047  1F                RAR
    1048  5F                MOV  E,A
    1049  D2 50 10          JNC  t2nf
    104C  7A                MOV  A,D
    104D  EE B4             XRI  0B4h
    104F  57                MOV  D,A
    1050  7A        t2nf:   MOV  A,D        ; offset high, forced to 01..7F so the
    1051  E6 7F             ANI  7Fh        ;   tag and this code are never read
    1053  C2 57 10          JNZ  t2h
    1056  3C                INR  A
    1057  67        t2h:    MOV  H,A
    1058  6B                MOV  L,E        ; offset low
    1059  79                MOV  A,C        ; expected = page ^ high ^ low
    105A  E6 0F             ANI  0Fh        ;   page as the module will mask it
    105C  AC                XRA  H
    105D  AD                XRA  L
    105E  32 07 11          STA  1107h      ; stash it before A is needed elsewhere
    1061  79                MOV  A,C        ; select page UNMASKED, so C >= 16 tests
    1062  D3 6F             OUT  6Fh        ;   the 4 bit counter's wrap
    1064  7D                MOV  A,L
    1065  D3 F9             OUT  0F9h
    1067  7C                MOV  A,H        ; nothing between this and the IN, so the
    1068  D3 FA             OUT  0FAh       ;   card gets its narrowest possible window
    106A  DB F8             IN   0F8h
    106C  21 07 11          LXI  H,1107h
    106F  BE                CMP  M
    1070  CA 9F 10          JZ   t2ok
    1073  32 06 11          STA  1106h      ; --- mismatch: record the last one ---
    1076  7B                MOV  A,E
    1077  32 02 11          STA  1102h      ; offset low
    107A  7A                MOV  A,D
    107B  E6 7F             ANI  7Fh
    107D  C2 81 10          JNZ  t2e
    1080  3C                INR  A
    1081  32 03 11  t2e:    STA  1103h      ; offset high
    1084  79                MOV  A,C
    1085  32 04 11          STA  1104h      ; page, as written
    1088  3A 07 11          LDA  1107h
    108B  32 05 11          STA  1105h      ; expected
    108E  3A 00 11          LDA  1100h
    1091  3C                INR  A
    1092  32 00 11          STA  1100h
    1095  C2 9F 10          JNZ  t2ok
    1098  3A 01 11          LDA  1101h
    109B  3C                INR  A
    109C  32 01 11          STA  1101h
    109F  0C        t2ok:   INR  C
    10A0  C2 42 10          JNZ  t2lp
    10A3  05                DCR  B
    10A4  C2 42 10          JNZ  t2lp
    10A7  AF                XRA  A          ; leave page 0 selected
    10A8  D3 6F             OUT  6Fh
    10AA  C9                RET

*/

#include <stdio.h>
#include <pico/stdlib.h>
#include <pico/multicore.h>
#include <pico/stdio_usb.h>
#include <hardware/clocks.h>
#include <hardware/structs/busctrl.h>
#include <hardware/structs/systick.h>

#include <pmd85pico.h>

// 8255 register, from A1:A0
#define REG_PA      0
#define REG_PB      1
#define REG_PC      2
#define REG_CWR     3

#define PC_ADDR     0x7F        // PC0-PC6 = A8-A14
#define PC_OFF      0x80        // PC7 = unconnected here, LED only

// The 8255's CS is A2, active low
#define IS_OURS(p)  (((p) & 0x04) == 0)

// The page register, decoded on all eight address bits
#define BANK_PORT   0x6F

#define PAGE_SIZE   0x8000u     // 15 bits from PB and PC0-PC6

// One socket (IO8 only) or two (IO8 + IO9). Set in board() from the image
// size unless MRM_PAGE_BITS overrides it. Written once, before any bus traffic.
static uint32_t page_mask;

extern const uint8_t  pmd_rom[];
extern const uint32_t pmd_rom_size;

/*

The storage seam.

Both halves are hot, but only one of them is urgent.

rom_byte() runs inside the ~237ns the 8080 allows between /IOR falling and
needing data on the bus. It reads a RAM buffer.

rom_prefetch() runs on the write side, where there are microseconds to spare,
and fills that buffer from flash. It blocks for as long as the miss takes,
deliberately: that is the whole point, to spend the 550ns here rather than in
the read.

WHY THE BUFFER, RATHER THAN TRUSTING THE XIP CACHE

The first version of this simply touched the address and let the XIP cache hold
it. That measured slow=0 on the test pattern but leaked on a real 512KB image:
11 slow reads out of ~38600 during a game load, with unannounced=0 - every one
of them on the line that had just been prefetched.

Prefetched and still slow means EVICTED. Core 0 runs printf, tinyusb and the
USB stack out of flash, so it is streaming instruction fetches through the same
16KB cache. In the ~3us between our prefetch and the read it executes several
hundred instructions, and if two of them collide with our set, our line is
gone. Probabilistic, hence 0.03% rather than nothing or everything - and hence
a game that loads correctly most times and not others.

Copying into RAM removes the entire failure mode. Nothing evicts SRAM.

The window is one XIP cache line, so a prefetch costs exactly one line fill -
the same 550ns as before - while a sequential walk now touches flash once per
eight bytes instead of every byte. Less flash traffic also means less to
contend with core 0 over.

rom_base and rom_len are RAM copies too. pmd_rom_size lives in .rodata, so
reading it on the read path would itself be a flash access.

*/

#ifndef MRM_PF_WIN
#define MRM_PF_WIN 8                    // XIP_CACHE_LINE_SIZE on RP2350
#endif

#define PF_MASK  ((uint32_t)(MRM_PF_WIN - 1))

static const uint8_t *rom_base;         // RAM copies, see above
static uint32_t       rom_len;

/*
The prefetch window. pf_base is the aligned image offset currently held in
pf_buf, or ~0u for "nothing" - a value it can never legitimately take, since an
aligned base has its low bits clear.
*/
static uint32_t pf_base = ~0u;
static uint8_t  pf_buf[MRM_PF_WIN] __attribute__((aligned(4)));

static __always_inline uint8_t rom_byte(uint32_t addr) {
    if ((addr & ~PF_MASK) == pf_base) {
        return pf_buf[addr & PF_MASK];
    }
    // Not announced. Late, but a right answer beats a fast wrong one.
    return addr < rom_len ? rom_base[addr] : 0xFF;
}

static __always_inline void rom_prefetch(uint32_t addr) {
    uint32_t base = addr & ~PF_MASK;

    if (base == pf_base) {
        return;                         // already in RAM, no flash access
    }

    if (base + MRM_PF_WIN <= rom_len) {
        /*
        Word loads, back to back, NOT a byte loop.

        The window is one cache line, so only the first load should reach
        flash. But core 0 streams instruction fetches through that same cache
        the whole time, so every separate load is another chance for the line
        to be evicted underneath us. Eight byte loads gave it eight chances and
        drove pf_max from 570ns to 3150ns - most of the ~4us window. Two word
        loads a couple of cycles apart give it essentially none.

        pmd_rom is 8-aligned by rom.S and base is aligned by construction, so
        the window is exactly one cache line rather than straddling two.
        */
        const uint32_t *src = (const uint32_t *)(const void *)(rom_base + base);
        uint32_t       *dst = (uint32_t *)(void *)pf_buf;

        for (uint32_t i = 0; i < MRM_PF_WIN / 4; i++) {
            dst[i] = src[i];
        }
    } else {
        // Tail of the image: part of the window is past the end.
        for (uint32_t i = 0; i < MRM_PF_WIN; i++) {
            uint32_t a = base + i;
            pf_buf[i] = a < rom_len ? rom_base[a] : 0xFF;
        }
    }
    pf_base = base;
}

// 8255 and page state. Only core 1 writes these; core 0 reads them for status.
static volatile uint8_t reg_pb;
static volatile uint8_t reg_pc = PC_OFF;    // start disabled, as after reset
static volatile uint8_t reg_cwr;
static volatile uint8_t reg_bank;           // 74193 pair, cleared by RES

/*
Cycle counts, not values. n_bank in particular is how many writes reached the
page register, not which page is selected - that is reg_bank, printed as page=.
The status line calls it pgwr= for exactly that reason.
*/
static volatile uint32_t n_rd, n_wr, n_rom, n_bank;
static volatile bool     reset;

static __always_inline uint32_t cur_addr(void) {
    return (uint32_t)reg_bank * PAGE_SIZE
         | ((uint32_t)(reg_pc & PC_ADDR) << 8)
         | reg_pb;
}

/*

Instrumentation.

The prefetch argument is sound but it is still an argument, so this counts what
the machine actually does. Costs a few cycles of the ~47 in the budget; set
MRM_INSTRUMENT to 0 once the numbers are believed.

    n_slow          PA reads that took longer than MRM_SLOW_TICKS to serve.
                    A cache hit is a handful of cycles and a miss is 550ns, so
                    this is a direct count of reads that missed. THE NUMBER
                    THAT MATTERS - if it stays at zero the scheme works.

    n_unannounced   PA reads whose cache line was not the one most recently
                    prefetched. The protocol-level version of the same question,
                    and it catches software that reads without writing first.

    gap_min         shortest observed interval from an address write to the
                    read that followed it. The claim is ~3.4us at worst; if
                    this drops near the 1065ns cost of a miss, the margin is
                    gone.

    pf_max          longest a prefetch blocked core 1. Should sit near the
                    1065ns worst case from examples/xipbench.

*/

#ifndef MRM_INSTRUMENT
#define MRM_INSTRUMENT 1
#endif

/*

Port access capture.

/IOR and /IOW reach this card undecoded, straight off the 8228 with no address
pre-decoding anywhere between - so core 1 sees EVERY I/O cycle in the machine,
not only the ones addressed to us. That makes the card a bus analyser for free:
a bitmap of which port numbers were read and which were written says exactly
what a piece of software is talking to.

Useful when software does not behave and the module is only a suspect. It also
answers a question specific to this design: the 8255's CS is A2 alone, so 128
port numbers are ours, and a program probing for some other device at an A2-low
port gets module data back rather than the floating FFh it would see with
nothing fitted. Ports we answer are flagged with * in the output.

Marked at the end of the loop, after the data is already on its way to the bus,
so it adds nothing to the read latency.

*/

#ifndef MRM_PORT_LOG
#define MRM_PORT_LOG 1
#endif

#if MRM_PORT_LOG
static volatile uint8_t port_rd[32], port_wr[32];
#define PORT_MARK(map, p) ((map)[(p) >> 3] |= (uint8_t)(1u << ((p) & 7)))

/*
The page selections, as written. Kept as a ring of the most recent ones rather
than from the start, because the interesting part comes last: the menu loader
pages across the whole module to fetch a program, and only then does the
program itself start selecting pages. The tail is what lines up with an
emulator's "Selected page N" trace.

Raw values are stored, so the printout can show where the module's four bit
counter folded a larger number - the mirroring that a 512KB module does and a
1MB one does not.
*/
#define PAGE_LOG_LEN 64u                // power of two, for the ring wrap
static volatile uint8_t  page_log[PAGE_LOG_LEN];
static volatile uint32_t page_log_n;
#endif

#ifndef MRM_SLOW_TICKS
#define MRM_SLOW_TICKS 40u          // 200ns at 200MHz, just under the budget
#endif

#if MRM_INSTRUMENT
static volatile uint32_t n_slow, n_unannounced, gap_min = ~0u, pf_max;
static uint32_t last_pf_tick;

/*
Counters are per session, zeroed by RES, with the outgoing values kept in
snap_* so the session that just ended can still be reported. Without this every
boot's signature probe piles onto the previous experiment's totals, and since
getting back to the monitor to DUMP requires a reset, that happens constantly.
*/
static volatile uint32_t snap_rd, snap_wr, snap_rom, snap_bank;
static volatile uint32_t snap_slow, snap_unann, snap_gap, snap_pf, snap_late;
static volatile bool     have_snap;

/*
Where the first slow read happened, and how slow. A bare count says the scheme
leaked without saying where, and with a real image the answer is the whole
question - a menu seek behaves differently from a sequential load. Captured in
a branch that should never be taken, so it costs nothing while slow stays 0.

addr_max is the high water mark of the image actually touched. It answers "did
this test exercise anything?", which matters when the interesting case is a
program living near the end of a 512KB image.
*/
static volatile uint32_t slow_addr = ~0u, slow_ticks, addr_max;

/*
win_min and n_late exist because n_slow cannot see the failure that actually
threatens this design.

If a prefetch overruns the window, core 1 still finishes filling pf_buf and
then answers the read from RAM - so the service time stays short, n_slow stays
zero, and the byte goes onto the bus too late anyway. Invisible.

    win_min   the whole window, prefetch START to read. gap_min measures only
              what is left after the prefetch, so win_min is the budget and
              pf_max is the spend. win_min - pf_max is the real margin.

    n_late    prefetches that finished with a bus cycle already waiting in the
              addr FIFO. Not fatal on its own - the FIFO is four deep and the
              cycle may still be served in time - but it is the earliest sign
              that the prefetch is no longer comfortably ahead of the machine.
*/
static volatile uint32_t win_min = ~0u, n_late;
static uint32_t pf_start_tick;

static __always_inline uint32_t sys_tick(void) { return systick_hw->cvr; }
static __always_inline uint32_t since(uint32_t t) {
    return (t - systick_hw->cvr) & 0x00FFFFFFu;
}
#endif

static void __time_critical_func(resethandler)(bool asserted) {
    if (asserted) {
        a2pico_irq(false);
    } else {
        // An 8255 RESET puts all ports back to input and clears the latches;
        // the 74193 CLR inputs go to the same line and select page 0.
        reg_pb   = 0;
        reg_pc   = PC_OFF;
        reg_cwr  = 0;
        reg_bank = 0;
        pf_base  = ~0u;                 // window contents no longer relevant
        reset    = true;

#if MRM_INSTRUMENT
        snap_rd    = n_rd;      snap_wr    = n_wr;
        snap_rom   = n_rom;     snap_bank  = n_bank;
        snap_slow  = n_slow;    snap_unann = n_unannounced;
        snap_gap   = gap_min;   snap_pf    = pf_max;
        snap_late  = n_late;
        have_snap  = true;

        n_rd = n_wr = n_rom = n_bank = 0;
        n_slow = n_unannounced = pf_max = 0;
        gap_min = ~0u;
        win_min = ~0u;
        n_late = 0;
        slow_addr = ~0u;
        addr_max = 0;
#endif
#if MRM_PORT_LOG
        for (uint32_t i = 0; i < 32; i++) {
            port_rd[i] = 0;
            port_wr[i] = 0;
        }
        page_log_n = 0;
#endif
    }
}

// Core 1 owns the bus. Runs from RAM, never interrupted.
static void __time_critical_func(board)(void) {

    a2pico_init();

    a2pico_resethandler(&resethandler);

#if MRM_INSTRUMENT
    // Core 1's own SysTick, free-running at the processor clock.
    systick_hw->rvr = 0x00FFFFFF;
    systick_hw->cvr = 0;
    systick_hw->csr = 0x5;              // ENABLE | CLKSOURCE = processor
#endif

    while (true) {
        uint32_t pico = a2pico_getaddr();
        uint32_t port = pico & PORT_MASK;

        if (!(pico & IOR_BIT)) {                    // 8080 IN cycle

            if (IS_OURS(port)) {
                uint8_t d;

                if ((port & 3) == REG_PA) {

                    // PC7 deliberately absent: it drives nothing on this module.
                    uint32_t a = cur_addr();
#if MRM_INSTRUMENT
                    uint32_t t0 = sys_tick();
#endif
                    d = rom_byte(a);
                    a2pico_putdata(d);
#if MRM_INSTRUMENT
                    uint32_t svc = since(t0);
                    if (svc > MRM_SLOW_TICKS) {
                        n_slow++;
                        if (slow_addr == ~0u) {     // keep the first one
                            slow_addr  = a;
                            slow_ticks = svc;
                        }
                    }
                    if (a > addr_max) addr_max = a;

                    if ((a & ~PF_MASK) != pf_base) {
                        n_unannounced++;
                    } else {
                        // How much warning the prefetch actually had. Measured
                        // to t0 rather than to now, so it excludes our own
                        // service time.
                        uint32_t gap = (last_pf_tick - t0) & 0x00FFFFFFu;
                        if (gap < gap_min) gap_min = gap;

                        uint32_t win = (pf_start_tick - t0) & 0x00FFFFFFu;
                        if (win < win_min) win_min = win;
                    }
#endif
                    n_rom++;

                } else {

                    switch (port & 3) {
                    // Mode 0 output ports read back their latch.
                    case REG_PB:  d = reg_pb;  break;
                    case REG_PC:  d = reg_pc;  break;

                    // The control register is write only on a real 8255.
                    default:      d = 0xFF;    break;
                    }

                    a2pico_putdata(d);
                }

                n_rd++;
            }

            // 6Fh is not read here. Nothing on the module drives the bus for
            // it, and it fails IS_OURS() because A2 is high, so it falls
            // through and the PMD reads its floating bus - as on real hardware.

        } else {                                    // 8080 OUT cycle

            // Drain the write state machine even for foreign ports - its RX
            // FIFO is four deep and stale entries desynchronise later writes.
            uint32_t data = a2pico_getdata();

            /*
            Every branch below that moves the address ends by prefetching it.
            This is where the design spends its time on purpose: a miss costs
            ~550ns here, in a window of microseconds with nothing else on the
            bus, instead of ~550ns in a 237ns read.
            */

            bool moved = false;

            if (port == BANK_PORT) {

                uint8_t page = data & page_mask;
                if (page != reg_bank) {
                    reg_bank = page;
                }
                moved = true;
                n_bank++;
#if MRM_PORT_LOG
                page_log[page_log_n & (PAGE_LOG_LEN - 1)] = (uint8_t)data;
                page_log_n++;
#endif

            } else if (IS_OURS(port)) {

                switch (port & 3) {
                case REG_PB:
                    reg_pb = data;
                    moved  = true;
                    break;

                case REG_PC:
                    reg_pc = data;
                    moved  = true;
                    break;

                case REG_CWR:
                    if (data & 0x80) {
                        reg_cwr = data;             // mode set
                    } else {
                        // Bit set/reset addresses a single PC bit.
                        uint8_t bit = 1u << ((data >> 1) & 7);
                        if (data & 1) {
                            reg_pc |= bit;
                        } else {
                            reg_pc &= (uint8_t)~bit;
                        }
                        moved = true;               // PC0-PC6 are address bits
                    }
                    break;

                default:                            // PA is an input
                    break;
                }
                n_wr++;
            }

            if (moved) {
                uint32_t a = cur_addr();
#if MRM_INSTRUMENT
                uint32_t t0 = sys_tick();
#endif
                rom_prefetch(a);
#if MRM_INSTRUMENT
                uint32_t pf = since(t0);
                if (pf > pf_max) pf_max = pf;
                pf_start_tick = t0;
                last_pf_tick  = sys_tick();

                // Did the read beat us to it while we were still filling?
                if (!(pio0->fstat & (1u << (PIO_FSTAT_RXEMPTY_LSB + SM_ADDR)))) {
                    n_late++;
                }
#endif
            }
        }

#if MRM_PORT_LOG
        // Every I/O cycle in the machine, ours or not.
        if (!(pico & IOR_BIT)) {
            PORT_MARK(port_rd, port);
        } else {
            PORT_MARK(port_wr, port);
        }
#endif
    }
}

#if MRM_INSTRUMENT
// SysTick ticks to nanoseconds. Core 1 clocks it at clk_sys, 200MHz here.
static unsigned ns(uint32_t ticks) {
    return (unsigned)(((uint64_t)ticks * 1000u) / (clock_get_hz(clk_sys) / 1000000u));
}
#endif

/*

Status output.

Printed on a one second heartbeat, and again as soon as a burst of bus activity
settles. The burst line matters for the workflow: a JOB command loads the test
routine from the module and starts it immediately, so the load and the run land
inside the same heartbeat and appear as one jump in the counters. Anything
separated by more than SETTLE_MS now gets its own line.

*/

#define SETTLE_MS 150

#if MRM_INSTRUMENT
static void fmt_gap(char *buf, size_t n, uint32_t g) {
    if (g == ~0u) {
        snprintf(buf, n, "n/a");
    } else {
        snprintf(buf, n, "%u ns", ns(g));
    }
}
#endif

/*

Identify the embedded image. Reflashing the firmware and reflashing the image
are the same operation here, so "am I running the one I think I am" is worth
answering without a hex editor. Reprinted whenever the console reconnects,
since the first one is lost if nothing was listening at boot.

*/

static void banner(void) {
    printf("\nmrm: %u bytes, %u pages, page mask %02X (wraps every %u), head",
           (unsigned)pmd_rom_size,
           (unsigned)((pmd_rom_size + PAGE_SIZE - 1) / PAGE_SIZE),
           (unsigned)page_mask, (unsigned)page_mask + 1);
    for (unsigned i = 0; i < 8 && i < pmd_rom_size; i++) {
        printf(" %02X", pmd_rom[i]);
    }
    printf("\n");
}

#if MRM_PORT_LOG
/*

Dump the ports touched, flagging the ones this card answers - A2 low for the
8255, plus 6Fh for the page register on writes. A * next to a port the software
did not intend for us is the interesting case.

Printed only when the set changes, so it appears once and then stays quiet.

*/

static uint8_t shadow_rd[32], shadow_wr[32];

static void print_ports(const char *what, const volatile uint8_t *map,
                        bool writing) {
    printf("  ports %s:", what);

    unsigned n = 0;
    for (unsigned port = 0; port < 256; port++) {
        if (!(map[port >> 3] & (1u << (port & 7)))) {
            continue;
        }
        if (n && (n % 16) == 0) {
            printf("\n              ");
        }
        bool ours = IS_OURS(port) || (writing && port == BANK_PORT);
        printf(" %02X%s", port, ours ? "*" : " ");
        n++;
    }

    printf(n ? "\n" : " none\n");
}

/*

Print the page selections in the order they were written, for direct comparison
against an emulator trace. A value the counter folded is shown as masked(raw) -
so 14(1E) means the software asked for 30 and a 512KB module gives it page 14.

*/

static uint32_t page_log_shown = ~0u;

static void print_pages(void) {
    uint32_t total = page_log_n;
    uint32_t show  = total < PAGE_LOG_LEN ? total : PAGE_LOG_LEN;
    uint32_t first = total - show;

    printf("  pages: %u write%s", (unsigned)total, total == 1 ? "" : "s");
    if (show < total) {
        printf(", last %u", (unsigned)show);
    }
    printf(":");

    for (uint32_t i = 0; i < show; i++) {
        uint8_t raw    = page_log[(first + i) & (PAGE_LOG_LEN - 1)];
        uint8_t masked = raw & (uint8_t)page_mask;

        if (i && (i % 16) == 0) {
            printf("\n        ");
        }
        if (raw == masked) {
            printf(" %u", masked);
        } else {
            printf(" %u(%02X)", masked, raw);
        }
    }

    printf(total ? "\n" : " none\n");
}

static bool ports_changed(void) {
    bool changed = false;
    for (uint32_t i = 0; i < 32; i++) {
        if (shadow_rd[i] != port_rd[i]) { shadow_rd[i] = port_rd[i]; changed = true; }
        if (shadow_wr[i] != port_wr[i]) { shadow_wr[i] = port_wr[i]; changed = true; }
    }
    return changed;
}
#endif

static void status(const char *tag) {
    uint8_t  pc   = reg_pc;
    uint8_t  bank = reg_bank;
    uint32_t a    = (uint32_t)bank * PAGE_SIZE
                  | ((uint32_t)(pc & PC_ADDR) << 8)
                  | reg_pb;

    printf("%sROM %uK %u pages  cwr=%02X pb=%02X pc=%02X page=%02u  "
           "addr=%05lX %s  rd=%u wr=%u rom=%u pgwr=%u\n",
           tag,
           (unsigned)(pmd_rom_size >> 10),
           (unsigned)((pmd_rom_size + PAGE_SIZE - 1) / PAGE_SIZE),
           reg_cwr, reg_pb, pc, bank,
           (unsigned long)a, (a < pmd_rom_size) ? "in" : "OOR",
           (unsigned)n_rd, (unsigned)n_wr,
           (unsigned)n_rom, (unsigned)n_bank);

#if MRM_INSTRUMENT
    /*
    slow is the verdict: PA reads that took longer than MRM_SLOW_TICKS, i.e.
    reads that missed the XIP cache. Zero means every read was already resident
    when the strobe arrived.

    gap_min is the slack left AFTER the prefetch had finished - last_pf_tick is
    taken once rom_prefetch() returns - so it is what remains, not the whole
    window.
    */
    char gap[16], win[16];
    fmt_gap(gap, sizeof gap, gap_min);
    fmt_gap(win, sizeof win, win_min);
    printf("  prefetch: slow=%u late=%u unannounced=%u  win_min=%s "
           "pf_max=%u ns gap_min=%s  touched=%05lX\n",
           (unsigned)n_slow, (unsigned)n_late, (unsigned)n_unannounced,
           win, (unsigned)ns(pf_max), gap, (unsigned long)addr_max);

    if (n_slow) {
        printf("  ** FIRST SLOW READ at %05lX, %u ns **\n",
               (unsigned long)slow_addr, (unsigned)ns(slow_ticks));
    }
#endif

#if MRM_PORT_LOG
    if (ports_changed()) {
        print_ports("read   ", port_rd, false);
        print_ports("written", port_wr, true);
    }
    if (page_log_n != page_log_shown) {
        page_log_shown = page_log_n;
        print_pages();
    }
#endif
}

int main(void) {
    set_sys_clock_khz(200000, false);

    /*
    RAM copies of the flash-resident image parameters, so the read path never
    touches .rodata. Set before core 1 launches, so neither core can observe
    them half-initialised.
    */
    rom_base = pmd_rom;
    rom_len  = pmd_rom_size;

#ifdef MRM_PAGE_BITS
    page_mask = (1u << MRM_PAGE_BITS) - 1u;
#else
    page_mask = (rom_len > 512u * 1024u) ? 0x1Fu : 0x0Fu;
#endif

    busctrl_hw->priority = BUSCTRL_BUS_PRIORITY_PROC1_BITS;
    multicore_launch_core1(board);

    const int led = a2pico_led();
    if (led >= 0) {
        gpio_init(led);
        gpio_set_dir(led, GPIO_OUT);
    }

    stdio_usb_init();

    banner();
    bool was_connected = stdio_usb_connected();

    absolute_time_t next   = make_timeout_time_ms(1000);
    absolute_time_t settle = next;
    uint32_t        last_sig = 0;
    bool            busy     = false;

    while (true) {

        /*
        Counters only ever increase, so their sum is an exact change detector.
        */
        uint32_t sig = n_rd + n_wr + n_rom + n_bank;
        if (sig != last_sig) {
            last_sig = sig;
            settle   = make_timeout_time_ms(SETTLE_MS);
            busy     = true;
        } else if (busy && time_reached(settle)) {
            busy = false;
            status("> ");
            next = make_timeout_time_ms(1000);
        }

        if (time_reached(next)) {
            next = make_timeout_time_ms(1000);

            bool now_connected = stdio_usb_connected();
            if (now_connected && !was_connected) {
                banner();
            }
            was_connected = now_connected;

            status("");
        }

        if (reset) {
            reset = false;
            printf("  ** RESET **  page 0 selected\n");
#if MRM_INSTRUMENT
            if (have_snap) {
                have_snap = false;
                char gap[16];
                fmt_gap(gap, sizeof gap, snap_gap);
                printf("  session ended: rd=%u wr=%u rom=%u pgwr=%u | "
                       "slow=%u late=%u unannounced=%u gap_min=%s pf_max=%u ns\n",
                       (unsigned)snap_rd, (unsigned)snap_wr,
                       (unsigned)snap_rom, (unsigned)snap_bank,
                       (unsigned)snap_slow, (unsigned)snap_late,
                       (unsigned)snap_unann, gap, (unsigned)ns(snap_pf));
            }
            last_sig = 0;
#endif
        }

        /*
        PC7 drives nothing on the Mega module, but ROM software written for the
        v1 and v3 modules still sets and clears it around every transfer - it
        has no way to know it is talking to a Mega. So the bit remains a fair
        activity indicator even though the data path ignores it: lit while the
        software considers the module selected, dark once it writes 80h or FFh
        to "disconnect".

        Updated every pass rather than once per second, so short accesses are
        visible.
        */
        if (led >= 0) {
            gpio_put(led, !(reg_pc & PC_OFF));
        }
    }
}
