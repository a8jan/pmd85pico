# portproxy

A **transparent byte pipe** between two PMD 85 I/O ports and the USB host, plus
a bootable ROM module to carry the 8080 side.

This is [`term`](../term) with the console output removed. Same ports, same
rings, same module — the only difference is that nothing is printed.

## Why that difference matters

With USB CDC as the transport, **anything printed is injected into the byte
stream**. A banner or a status line lands in the middle of whatever the PMD 85
is sending: noise to a human terminal, corruption to anything parsing the
stream.

So `/dev/ttyACM0` carries the PMD 85's bytes and nothing else.

Use [`term`](../term) when you want to see what the card is doing. Use this when
something on the other end is reading the stream.

## Ports

    IN  3Eh     status: bit 0 = room to send, bit 1 = byte waiting
    IN  3Fh     read a byte received from the PC
    OUT 3Fh     send a byte to the PC
    OUT 3Eh     control: bit 0 discard pending output, bit 1 pending input
                (write 1 to discard, 03h for both, 00h is a no-op)

    F8h-FBh     the ROM module's 8255A

Identical to `term` — see its [README](../term/README.md) for the status bits,
the control bits, the buffering, the flow control and the boot header format.

## The LED

Lit for 25 ms after any byte crosses either port, rather than following the
USB connection. A DriveWire-style exchange can be a few bytes and over in
microseconds — invisible without the hold — so this makes short transfers
show up as a blink and sustained ones as a steady glow.

## No framing

Bytes in, bytes out, in both directions. Nothing is escaped, counted or
checksummed. Framing can be added later without changing the transport.

Flow control is still real, though, and costs nothing: when the ring fills,
core 0 stops draining the CDC port, TinyUSB starts NAKing, and the sender's
`write()` blocks. Nothing is lost.

## Getting diagnostics back

`PROXY_VERBOSE=1` restores the banner and the once-a-second status line — for
bring-up only, since it breaks transparency by definition:

```bash
cmake -B build -DPROXY_VERBOSE=1 . && cmake --build build
```

If you want diagnostics **and** a clean stream, two options:

**A UART for stdio.** `GP28` is free and UART-capable. One wire to a USB-serial
adapter's RX, `pico_enable_stdio_uart`, and `PICO_DEFAULT_UART_TX_PIN`
overridden — the default is `GP0`, which is `/INT` on this card. `printf` keeps
working unchanged and the 1200-baud reflash trick survives, because
`pico_stdio_usb` is out of the picture and the proxy owns CDC.

**A second CDC interface.** One physical connector, two logical ttys — the host
enumerates `/dev/ttyACM0` for logs and `/dev/ttyACM1` for data. No extra GPIOs.
Costs TinyUSB configuration rather than a CMake setting, and the 1200-baud
reflash needs reimplementing.
