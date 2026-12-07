# XU networking: a software DEUNA on the Zynq PS

*Current design. The previous "virtual ESP32" bridge is kept below as
history - it still builds, and its debugging notes are still the first thing
to reach for if it is ever switched back on.*

## Status

**Working on hardware, 2026-09-13.** 2.11BSD brings `de0` up and pings with
**0% loss**, and the port's own counters say the bridge is no longer the
limit:

| test | result |
|---|---|
| 8 pings, 1/s | 8/8, 0% loss |
| 100 pings at 20/s | 100/100, 0% loss |
| 40 pings at 100/s | 40/40, 0% loss |
| 200 pings at 1400 bytes, 100/s | 200/200, 0% loss, 2.48 s (~115 KB/s each way) |
| 6 parallel streams, ~300/s aggregate | ~55% loss **in the guest** - port counters still `stall=0 drop=0` |

That last row is the point. At a rate the guest's own IP stack cannot sustain,
the port still delivered **everything it was handed** - receive-queue high
water mark 4 of 256, zero stalls, zero drops - and the loss was entirely
above the driver. Under the old design that same condition destroyed frames
inside the microcode with no counter anywhere.

**DECnet works too** (2026-09-13). RSX brings its line up and the port does
natively what the old design could not: `FC_WPA` sets the real Phase IV
station address (`aa:00:04:00:9f:74`), and `FC_WMAL` programs the multicast
list, so the old "learn the DECnet address by snooping transmits and accept
two addresses at once" workaround is gone. On the wire:

```
TX 60 bytes  ab:00:00:03:00:00 <- aa:00:04:00:9f:74  type 6003   endnode hello out, every 15s
RX 60 bytes  ab:00:00:04:00:00 <- aa:00:04:00:14:04  type 6003   router hello in
```

RTT is 10-30 ms, still dominated by the guest (see
[Round-trip time](#round-trip-time-why-the-guest-always-says-16667-ms)).
The console stays fully responsive under load, and the disks logged no errors
throughout - both explicit failure modes of the old design.

One defect had to be found first: see
[The UNIBUS map](#the-unibus-map-the-one-that-was-missed).

## The problem with the previous design

The bridge that worked before this (see [History](#history-the-virtual-esp32-bridge))
kept upstream's architecture: a *second, embedded PDP-11* inside `xu.vhd`
running real DEUNA microcode (`xubw.mac`), with `pdp11-hostd` impersonating
an ESP32 on the far end of that microcode's byte-shuttle interface. It
worked, and reached 0% loss on a quiet link - but it paid three times over,
per *poll of the microcode's main loop*, not per packet:

- a fixed **1530-byte DMA in each direction**, word at a time, on the gated
  `cpuclk` (12.5 MHz at best - `ddr_mem.vhd`, `min_half_cycles = 4`): about
  **370 us of bus time burnt whether or not a packet existed**;
- a full **Linux UIO interrupt round-trip** inside that same poll, because
  `xuaxi.vhd`'s run engine blocked in `s_wait_daemon` until the daemon
  answered;
- **one frame per direction per run**, which together with the above capped
  the interface at roughly one frame each way per 500 us (the ~2000 runs/sec
  the old code's comments record).

And the loss was structural, not a tuning problem. `serve_net()` popped a
frame off the tap queue and handed it over **blind**. If the guest's receive
ring (2.11BSD's `NRCV` is 6) had no free descriptor, `xubw.mac` discarded the
frame at `pktin` - `bit #100000,rdre+4 / beq 80$` - with **no error flag and
no counter anywhere**. There was no back-pressure in the design at all, which
is why the loss could only ever be characterised statistically and "fixed" by
rebooting.

## The observation

**PDP-11 main memory is PS DDR.** It is a `no-map` reserved region at
`0x1F800000` (`ddr_mem.vhd`'s `ddr_base`, `system-user.dtsi`'s `pdp11ram`
node), reached from the fabric over S_AXI_HP0 - so Linux can simply `mmap`
the guest's own memory.

That means the ARM can *be* the DEUNA. And `xu.vhd` already splits exactly
where it needs to: a guest-facing PCSR0-3 block plus BR5 interrupt FSM on one
side, and the microcode engine reaching those same registers over a private
local unibus on the other. **The ARM replaces `cpu0`** - same register
contract, different CPU.

## Architecture

```
guest 11/70 --unibus 774510, BR5 vec 120--+
                                          |
              xusoft.vhd: PCSR0-3 + interrupt FSM only
              (lifted from xu.vhd; no cpu0, no microcode, no NPR)
                                          |
                        AXI-Lite 0x43030000 + irq (UIO "pdp11xu")
                                          |
              pdp11-hostd / xu_deuna.c: software DEUNA
                    |                                    |
        mmap /dev/mem 0x1F800000 (256 KB)        tap0 -- br0 -- eth0
        = the guest's own memory, direct
```

The guest sees a bit-identical device: same CSR address, same vector, same BR
level, same PCSR semantics. Nothing in 2.11BSD, RSX or DECnet changes.

| | before | after |
|---|---|---|
| bus time per idle poll | ~370 us | none - there is no polling engine |
| per-frame data movement | ~370 us gated DMA, stalling the guest via NPR | ~45 us of uncached `memcpy`-equivalent, no guest stall |
| Linux round-trip | every poll (~2000/s) | only on a real port command |
| RX with a full ring | frame silently destroyed | frame stays queued; `stall` counter rises |
| `xu` in the fabric | 2798 LUTs (15.9%), 6.5 BRAM | `xusoft`: 131 LUTs, 353 FFs, 0 BRAM |

**What will not change: `ping` still reports 16.667 ms.** That is the guest's
own ~7.1 ms IP stack plus 2.11BSD's 60 Hz softclock quantisation - see
[Round-trip time](#round-trip-time-why-the-guest-always-says-16667-ms) below,
which still applies unaltered. What changes is throughput, loss, and the
*bridge's* share of the latency (~500 us to ~50 us).

## Two things the guest gains besides speed

Neither was possible through the microcode:

- **`FC_WPA` (write physical address) now works.** `xu.vhd` had no path for
  it - the microcode only ever *latched* an address out of the `rx_buf`
  header - so DECnet, which always rewrites the station address to its Phase
  IV `AA-00-04-00-<lo>-<hi>` form, could not. `pdp11-hostd` had to guess the
  guest's address from the source field of what it transmitted and then
  accept two addresses at once. The port now simply receives on the address
  the guest programs.
- **`FC_WMAL` and `FC_WMODE` now work**, so the receive filter is the guest's
  own multicast list plus its promiscuous/all-multicast mode bits, instead of
  a hand-tuned guess at which DEC multicast groups DECnet needs (the guess
  that was inverted for a week - see the `is_dec_multicast()` history and
  memory `xu-bridge-mcast-inverted`).

## FPGA side

`vivado/pdp2011_core/core/xusoft.vhd` is `xu.vhd`'s PCSR process copied
wholesale - interrupt FSM, guest-side read decode, guest-side write decode
including its write-one-to-clear odd-byte path - with only the microcode half
replaced by an AXI-Lite interface. There is no `npr`/`bus_master_*` at all,
so the port never arbitrates for the unibus and the guest CPU is no longer
stalled while packets move.

AXI-Lite map at `0x43030000` (expansion interconnect M03, irq concat `In6`,
UIO name `pdp11xu`):

| Offset | Dir | Contents |
|---|---|---|
| `0x00` | R | PCSR0 as the microcode saw it (includes `rset`/`pcmw`) |
| `0x04` | R | PCSR1 |
| `0x08` / `0x0C` | R | PCSR2 / PCSR3 - the PCB base |
| `0x10` | W | CMD: `op(19:16)` + payload. 1 SET_EVENTS, 4 CLR_EVENTS, 2 CLR_FLAGS, 3 SET_PCSR1 |
| `0x1C` | R | STATUS: pcmw, rset, reset_seen, cmd_busy, guest-write count, cmd-overrun count |
| `0x20` | W | ack reset_seen |
| `0x24` | R | free-running heartbeat (PDP-11 clock domain) |

`irq` is level-triggered and is exactly `pcmw or rset` - precisely the
condition the microcode's `pcsrsrv` serviced - so the daemon is woken for
real port commands only.

Two details worth keeping in mind:

- **SET_EVENTS/CLR_EVENTS set and clear bits in place**, rather than
  assigning all seven at once the way the microcode's byte write did. The
  guest clears those same bits asynchronously (write-one-to-clear), so a
  read-modify-write from the daemon would lose a guest clear that landed
  between its read and its write - resurrecting an interrupt the guest had
  just acknowledged. Doing it in one PL cycle removes the race instead of
  narrowing it.
- **The CDC is one channel.** PCSR bits live in the `nclk` (gated cpuclk)
  domain, AXI runs at 100 MHz. Every daemon write goes through one CMD
  register with one 4-phase handshake, the same shape as `sddisk.vhd`'s
  `read_start`/`read_done`. The AXI write is acknowledged immediately and
  `cmd_busy` reports the handshake still running - deliberately, because
  holding BVALID would park the ARM in an uninterruptible store for as long
  as the PDP-11 clock is stretched, and hang the daemon outright if that
  clock ever stopped.

`have_xu_net` and `have_xu_soft` in `zynq_top.vhd` select between the two
designs and **must never both be 1** - both decode `774510`.

## PS side

`petalinux/meta-user/recipes-apps/pdp11-hostd/files/xu_deuna.c`. The port
command and ring-walking logic derives from **SIMH's `pdp11_xu.c`**
(open-simh; copyright David T. Hittner and Robert M Supnik, notice retained
in the file). Re-deriving the DEUNA protocol from scratch a third time was
the one clearly avoidable risk here - see memory `xu-ethernet-bridge` for the
two attempts that were abandoned. `Map_ReadW`/`Map_WriteW` become direct
accesses to the mmapped window; the `eth_*` layer becomes the tap code. Every
command was cross-checked against `xubw.mac`, the microcode being replaced.

Structure: **one thread**, a `poll()` over `{uio, tap, timerfd}`, where the
old design needed four (`serve_net` + rx + tx + heartbeat) and two
mutex-protected queues. The ring state has a single owner, so there is
nothing to lock.

The receive path is the part to read first, because it is what the rewrite is
*for*:

```
while (frames queued) {
    nseg = rx_owned_run(framelen);   /* enough descriptors, ALL owned? */
    if (!nseg) { stall++; set RCBI; break; }   /* leave it queued */
    ...deliver...
}
```

Checking the whole chain before writing any of it also closes a hole SIMH
has: SIMH copies segment by segment and, if it runs out part-way, throws the
half-delivered frame away. Here a frame is either delivered completely or
left untouched at the head of a 256-deep queue (the old one was 20) for the
next pass.

### The UNIBUS map: the one that was missed

**A bus master's 18-bit address is not a physical address on this machine.**
`mmu.vhd` translates it - `phys = ubmo[addr(17:13)] + addr(12:0)` - whenever
MMR3<5> is set, which 2.11BSD does on an 11/70 (`modelcode 70` =>
`have_ubm = 1`, `mmu.vhd:572`). The old design never had to care: its DMA went
out through the PL's own bus-master path, so the hardware did the translation
for it. A port that reaches guest memory directly has to do the same
translation itself.

This was missed during planning - the check was a grep of `unibus.vhd` for UBA
map registers, which found nothing, and the conclusion "there is no unibus map
in this core" was wrong: the map lives in `mmu.vhd`. First bring-up therefore
failed at the very first port command:

```
de0: read addr failed, csr0=4882<PCEI,DNI,INTR>, csr1=22
```

with the daemon reading a PCB that was not a PCB. The measurement that
localised it: the guest handed us `pcbb = 0460000`, and a scan of 8 KB-aligned
physical addresses found the real PCB - function code `02`, `FC_RDPA`, exactly
the command that had just failed - at physical `0300000`. `0460000 >> 13` is
entry 19, so `ubmo[19] = 0300000`.

Worth noting *why* this was slow to see: the untranslated address did not
return obvious garbage. It returned a plausible, regular, live structure
(pointers at 32-byte intervals), because it was real guest memory - just not
the guest memory we wanted. "The window is clearly working" and "the window is
showing the right thing" are different claims.

The fix, and the reason the register map above has a `UBM` entry: `mmu.vhd`
gained a read-only tap on the map (`ubm_index`/`ubm_data`/`ubm_enable`),
`xusoft.vhd` exposes it, and `xu_deuna.c` caches all 32 entries and translates
every guest-memory access through `ub_phys()`. Two consequences worth keeping
in mind:

- **Accesses must be split at 8 KB boundaries.** Consecutive UNIBUS segments
  can map anywhere relative to each other, and a 1518-byte frame straddling a
  boundary is entirely ordinary - so `ub_read()`/`ub_write()` chunk by segment.
  Getting this wrong would corrupt precisely the large transfers that matter.
- **The memory window is 4 MB, not 256 KB.** Translated addresses are 22-bit.

The cache is refreshed on every port command - which is exactly when 2.11BSD
programs the map (init, ring format, start) - and on a 250 ms timer as
insurance, rather than per frame.

### Port state has to survive a daemon restart

A restart of `pdp11-hostd` under a live guest loses every piece of port state
the guest programmed. That is not recoverable by asking: raising USCI (the
Unsolicited State Change Interrupt, which is exactly "my state changed without
you asking, re-initialise me") does make the driver re-init, and it re-issues
`FC_WRF`, `FC_WPA` and `FC_WMODE` - but **measured here, it does not re-issue
`FC_WMAL`**.

So the multicast list stays empty while everything else comes back, and DECnet
fails in a way that is genuinely hard to read: hellos still go **out** to
`AB-00-00-03-00-00`, the router's replies to `AB-00-00-04-00-00` are filtered
away, and neither end sees an adjacency form. Nothing in the counters says
"multicast list is empty".

Hence `/srv/pdp11/xu_filter.conf`: the station address, multicast list and
mode are written whenever the guest programs them, and restored when the
daemon restarts under a still-RUNNING port. A guest that genuinely
re-initialises overwrites it. The file can also be hand-seeded to recover a
session without touching the guest.

Two related conveniences, both earned the hard way during that bring-up:
`NORESET=1 ./scripts/deploy_pdp11_hostd.sh` restarts the daemon without
pulsing the PDP-11 reset (otherwise every deploy destroys the session you are
trying to watch), and the daemon logs its own wire traffic - first frames each
way, every distinct multicast group accepted or dropped, per-category filter
counters, and a transmit-ring dump on a PDMD that finds nothing to send.
**tcpdump does not work on this board**, so that logging is the only wire
visibility there is.

### The memory window, and why `memcpy()` is banned on it

`pdp11ram` is `no-map`, so the kernel never registers it as RAM and ARM's
`phys_mem_access_prot()` returns `pgprot_noncached` - we get **Device**
memory, with `O_SYNC` or without. ARMv7 forbids unaligned and LDM/STM/NEON
multi-word accesses to Device memory, and glibc's `memcpy` uses exactly
those. So `memcpy()`/`memset()` on that window (including one the compiler
synthesises from a struct assignment) is UNPREDICTABLE - it may work on one
toolchain and fault or silently corrupt on the next. Hence the plain 16-bit
accessors in `xu_deuna.c`, and the read-modify-write for an odd-addressed
byte.

Coherency needs no cache maintenance: `ddr_mem.vhd` reaches DDR over
S_AXI_HP0 non-cacheably and waits for `BVALID` before releasing the PDP-11
clock, and this mapping is uncached, so both sides meet at the DDR
controller.

## Diagnostics

`/status` reports the port's own state rather than a DMA engine's: PCSR0/1,
the port state nibble, ring bases/lengths/cursors, the filter (station
address, whether the guest has programmed one, multicast count, promiscuous),
and the flow counters.

**`stall` is the counter that matters.** It counts frames that had to wait
because the guest owned no free descriptor - the exact condition the old
design destroyed frames on, silently, with nothing anywhere to show for it.
A rising `stall` with a flat `drops.rxq` means back-pressure is working;
drops only begin once the 256-deep queue itself fills.

The web panel's RUN lamp now follows PCSR1's state nibble (3 = RUNNING),
which states outright what it previously tried to infer - first from a
free-running heartbeat (lit whenever the fabric was powered) and then from a
DMA run counter.

---

# History: the "virtual ESP32" bridge

Everything below describes the **previous** design, still in the tree and
still buildable (`have_xu_net := 1`, `have_xu_soft := 0`). It is kept because
the two bugs it took to bring up, and the theories that turned out wrong, are
the map of this hardware - and because if the software DEUNA ever has to be
backed out, this is what it backs out to.

The design: reuse `xu.vhd`'s embedded PDP-11 and its `xubw.mac` DEUNA
microcode completely unmodified, and replace only the *physical
SPI-to-a-real-ESP32* half with an AXI-Lite bridge (`xuaxi.vhd`) exposing the
identical XF/RT/RL/SRDY contract to `pdp11-hostd`, which reimplemented
`app_spitask.c`'s exact framing (`hdrlen=12`, RX magic `0xaa 0x55`, TX magic
`0xa0a0`, CRC32 on RX only) against a Linux tap device. It reached **0%
packet loss** on 2.11BSD (41/41 pings) before being superseded.

## What it took: two bugs

Both were in the new bridge (`xuaxi.vhd`), not in the microcode, the
daemon, or the AXI fabric. Neither could have been caught by synthesis —
both needed hardware.

### 1. SRDY polarity was inverted (the "guest hang")

**Symptom**: `ifconfig de0` worked, then `ping` froze the guest completely —
console dead, and *all* other guest activity stopped too (RH disk I/O went
silent). Linux and the daemon stayed perfectly healthy. It looked exactly
like a guest CPU or bus-arbitration fault, and a lot of time went into
chasing it as one.

**Cause**: **SRDY is active LOW.** `xuaxi.vhd` had
`srdy <= '1' when state = s_idle else '0'` — reporting "busy" precisely when
it was idle and ready.

Three independent sources agree on the polarity, and any one of them would
have settled it:

- `xubf.vhd` (the module `xuaxi.vhd` replaces, still in the tree): `srdy`
  comes straight off the physical ESP32's `xubf_srdy` pin, is **reset to
  `'1'`**, and its DMA engine proceeds only `if npg = '1' and srdy = '0'`.
  Its status-word assignment is byte-identical to ours.
- `xubw.mac`'s main loop: `xubfc` (read that status word) then `bmi 30$` —
  if **bit 15 is SET** it treats the frontend as *not* ready.
- `30$` is nothing but `pcsrsrv` (host command servicing). The `20$` block
  it skips is the **only** place the transmit ring is ever polled.

So: idle → reported busy → the microcode branched past all payload
processing forever → it never executed `xubf` → no run ever started → the
engine stayed in `s_idle`. A self-sustaining deadlock.

Every observed symptom follows from it, including the confusing ones:
`run_start_count` stuck at 0, the transmit ring never polled, `ifetch_count`
racing (it was spinning the main loop at full speed), and PCSR port commands
*still being serviced* — because `30$`, the label it kept branching to, is
exactly where command servicing lives. The guest wedge on top is 2.11BSD's
`deintr()` → `destart()` → PDMD → DNI → BR5 loop livelocking at BR5, which
starves the KL11 console at BR4 and stops all base-level work — hence disk
I/O going quiet too.

### 2. TX DMA captured one cycle too early (100% of transmits dropped)

**Symptom**: after fixing SRDY, the guest transmitted and `ping` ran without
hanging, but with **100% packet loss** and not a single error logged
anywhere.

**Cause**: `s_tx_req` asserted the address and `bus_master_control_dati`,
then `s_tx_cap` latched `bus_master_dati` on the very next cycle. On xu0's
local unibus — RAM behind its own `mmu0` — the data is not valid that soon,
so `tx_buf(k)` received the word for address `k-1`. Every frame reached the
daemon shifted two bytes, putting the `0xa0a0` magic at bytes 2-3 instead of
0-1, so the daemon's magic check failed and it silently discarded
everything.

Proved directly from the daemon's own header dump:

```
NET: txbuf hdr 00 00 a0 a0 b0 00 ...   (before: magic at bytes 2-3)
NET: txbuf hdr a0 a0 be 00 00 00 ...   (after:  magic at bytes 0-1)
```

**Fix**: an `s_tx_wait` state between request and capture. Note that
`rh11.vhd` (production, works daily) and `xubf.vhd` both capture one cycle
after asserting and are fine against *main* memory — so this is specific to
the local unibus. `xubf.vhd` very likely carries the same latent bug; its
DMA has never run on hardware either, since `have_xu` was 0 in every build
before this work.

RX was unaffected throughout, because writes are fire-and-forget (address,
data and `dato` all asserted together).

## Theories that were wrong

Recorded because each cost real time, and re-deriving them would cost it
again:

- **`xubm.vhd` clock-domain crossing.** Its two processes run on `clk` and
  `xubmclk`, which looked like an unsynchronised async crossing. It is not:
  `nclk <= not clk` (`unibus.vhd:2593`), so they are the same net on
  opposite edges, and `rh11.vhd` uses the identical idiom in production.
- **BR5 interrupt starvation by RH.** Tested directly with RH idle; the
  guest still hung.
- **Descriptor `ERRS`/`BUFL` flagging.** Predicted `Ierrs` would track the
  losses; measured `Ierrs` = 6 lifetime against 6000+ packets. Refuted.
- **Payload corruption in the RX path.** Predicted ICMP bad-checksums would
  climb with the losses; measured **+0** across a run with 7 losses.
  Refuted.

## The 1-in-6 receive loss (resolved)

For a while the guest lost exactly every 6th inbound frame — `NRCV` is 6
(`if_de.h`), one slot per ring revolution. The frames died silently in
`xubw.mac`'s `pktin`, at `bit #100000,rdre+4 / beq 80$` ("descriptor not
owned by the port"), which discards with **no error flag and no counter** —
which is why nothing in `netstat` accounted for them.

The measurement that localised it: daemon delivered 198/198 with zero queue
drops; guest ping 42 sent / 35 received; `ip: total packets received` +35;
`icmp: echo reply` +35; `icmp: bad checksums` +0. So the missing frames
never reached IP, weren't corrupt, and weren't error-counted.

**A clean reboot cleared it entirely (41/41, 0% loss)**, so it is not a
standing defect. The cause was a persistent one-slot phase offset between
the microcode's `rcurr` and the driver's `ds_rindex` — a fixed offset makes
the port hit an un-recycled descriptor exactly once per lap, at any traffic
rate, which is why it looked so structural. It was most likely self-inflicted
by repeatedly restarting the daemon under a live guest during debugging;
each restart can lose an in-flight run and shift the phase by one, and
nothing resyncs the cursors short of a re-init.

**If it recurs**, try `ifconfig de0 down` then `ifconfig de0 <ip> up` before
rebooting: `deinit()` re-hangs all `NRCV` descriptors and issues `CMD_START`,
whose microcode handler does `mov rdrbh,rcurrh / mov rdrbl,rcurrl`, resetting
`rcurr` to the ring base. (Untested — a reboot is what actually fixed it.)

## Round-trip time: why the guest always says 16.667 ms

It is not transit time. On the wire, Linux answers in **90 µs**, and the
bridge adds well under a millisecond. Three things stack up:

- **~7.1 ms** is the guest itself — a PDP-11/70-class CPU running the
  2.11BSD IP stack. This is the irreducible floor.
- **0–16.7 ms** waiting for the next 60 Hz tick, because BSD defers
  received-packet processing to software-interrupt level, which runs in step
  with the KW11-L line clock (`kw11l_hz => 60`).
- **Display quantisation**: 2.11BSD measures RTT in whole ticks, and a tick
  *is* 16.667 ms, so any sub-tick round trip prints as exactly one tick.

`ping` sends once per second, and 1 s is *exactly* 60 ticks, so the tick wait
is the same every time — which is why the guest's own figure is always
precisely 16.667. Measured from Linux (µs resolution), a 1.0 s interval gives
a tightly phase-locked 7.302/7.718/8.446 ms, while a 0.37 s interval (22.2
ticks, so the phase drifts) spreads to 7.144/15.783/22.960 — one full tick
period, exactly as the explanation predicts.
