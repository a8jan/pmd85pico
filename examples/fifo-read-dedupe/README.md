# fifo-read-dedupe

[`fifo`](../fifo), with `PMD85_FI2_FILTER` **off**.

It exists for one reason: to show what a device model has to do when the
library is not filtering the PMD 85's split read strobe for it. Diff the two
`main.c` files — everything except the de-duplication is identical.

The build fails if `PMD85_FI2_FILTER` is on.

## The problem

The PMD 85 delivers every I/O read strobe in two pieces, so one 8080 `IN`
reaches the bus code as two cycles. See the top-level
[README](../../README.md) for why. A FIFO pop is **destructive**, so serving
both would eat every other byte.

## The fix, and the trap

A repeat is one that arrives **within `DEDUP_TICKS`** of the previous cycle,
**and immediately after another read of this same port**.

Both conditions are needed, and the second is the one that is easy to miss.
Core 1 sees *every* I/O cycle in the machine, not only its own ports, so a
timestamp alone goes stale whenever traffic goes elsewhere — while the 24-bit
SysTick counter free-runs and wraps every 83.9 ms. The difference then sweeps
the whole range, dips below the threshold periodically, and eats good reads.

That bug was real. It hid for a long time because a wrongly suppressed read
re-presents the previous byte, and on an empty FIFO both that and a correct
read return `FFh` — indistinguishable. It only became visible once a ROM module
shared the loop.

Genuine consecutive `IN` instructions are at least 10 T-states apart, about
4.9 µs, against the runt's ~0.7 µs, so the two are never confused.

## Which to use

`fifo`. This one is documentation.
