# pdp11-hostd

Serves every PS-facing PDP-11 device bridge from one process: the RL and
RH/RP06 disks from image files on the ARM side (a fake SD card in Linux),
and the XU (DEUNA) network port onto a Linux tap device bridged with eth0.
All the PL bridges (`sddisk.vhd` x2, `xusoft.vhd`) share one AXI-Lite
expansion bus in the FPGA fabric (`vivado/scripts/02_create_bd.tcl`); this
daemon is the PS-side match - one binary, one init service, replacing the
earlier separate `pdp11-diskd`/`pdp11-espd` pair.

The recipe ships three things: the daemon (`/usr/bin/pdp11-hostd`), its
SysV init script, and `dlctl` (`/usr/bin/dlctl`), the client for the
runtime disk image-swap API. It `RDEPENDS` on `curl`, which `dlctl` uses.

The daemon also serves a **web front panel** on the same port - point a
browser at `http://<board>:8080/` and you get the drives and the DEUNA
drawn as the real peripherals, lamps and all. See "Web front panel" below.

Each served device is independently optional at runtime: RL is required
(fatal if its UIO device isn't found), RH and the network bridge are both
"disabled this run" if their UIO devices aren't present - e.g. a bitstream
built with `have_xu_soft=0` (see `zynq_top.vhd`) still serves disks normally.

## Disks: how they talk to the PL

Each disk bus is its own AXI-Lite `sddisk.vhd` instance + UIO interrupt.
The UIO region is a handful of registers:

| Offset | Meaning |
|---|---|
| `0x000`-`0x3FC` | sector buffer |
| `0x800` | STATUS: bit0 = request pending, bit1 = is_write |
| `0x804` | BLOCK: 24-bit linear sector index |
| `0x808` | DONE: daemon writes here when finished (bit0 = error) |

RL02 sectors are 256 bytes (low 128 words of the buffer); RP06 sectors are
a full 512 bytes/256 words, no padding needed. `BLOCK` is linear across all
units on a bus with more than one (RL only), so the daemon splits it:
`unit = BLOCK / unit_sectors`, `local = BLOCK % unit_sectors`.

## Network: a software DEUNA

The whole controller lives in `xu_deuna.c`. The PL (`xusoft.vhd`) carries
only the guest-facing PCSR0-3 port registers and the BR5 interrupt; the port
commands, the PCB, the descriptor rings and the address filter all run here,
against the guest's own memory - the PDP-11's RAM is PS DDR at `0x1F800000`,
so the daemon `mmap`s it. See `docs/xu-networking-plan.md` for the full
writeup, and `xu_deuna.c`'s own header for the details.

| Offset | Meaning |
|---|---|
| `0x00`-`0x0C` | PCSR0-3, read as the port sees them |
| `0x10` | CMD: set/clear PCSR0 event bits, clear pcmw/rset, set PCSR1 state |
| `0x1C` | STATUS: pcmw, rset, reset_seen, cmd_busy, guest-write + overrun counts |
| `0x20` | ack reset_seen |
| `0x24` | HEARTBEAT (diagnostic) |

The interrupt is level-triggered and is exactly `pcmw or rset` - a real port
command, nothing else - so the daemon is woken only when there is something
to do.

### Threading

One thread, a `poll()` over `{uio, tap, timerfd}`. The ring state has a
single owner, so there is nothing to lock. (The previous design needed four
threads and two mutex-protected queues, because the PL half blocked on the
daemon.)

The timer ticks at 1 ms while the port is RUNNING, 100 ms otherwise. It
covers the two things the interrupt cannot: a transmit the guest queued
without ringing PDMD, and retrying a receive that stalled on a full ring.

### Port state across a daemon restart

Restarting the daemon under a live guest loses every piece of port state the
guest programmed, and the guest will **not** simply re-send it. The port
raises USCI (the Unsolicited State Change Interrupt - "my state changed
without you asking, re-initialise me"), and the driver does re-init: it
re-issues `FC_WRF`, `FC_WPA` and `FC_WMODE`. But measured on hardware it does
**not** re-issue `FC_WMAL`, so the multicast list stays empty.

That failure is nasty to read, because it is one-sided and silent: DECnet
hellos still go **out** to `AB-00-00-03-00-00`, the router's replies to
`AB-00-00-04-00-00` are filtered away, and neither end forms an adjacency.
No counter says "the multicast list is empty".

So the station address, multicast list and mode are persisted to
`/srv/pdp11/xu_filter.conf` whenever the guest programs them, and restored
when the daemon restarts while the port is still RUNNING. A guest that
genuinely re-initialises overwrites it. The file is plain text and can be
hand-seeded to recover a session without touching the guest:

```
mode 6145
station aa:00:04:00:9f:74
mcast ab:00:00:01:00:00
mcast ab:00:00:04:00:00
```

### Iterating on the port

`NORESET=1 ./scripts/deploy_pdp11_hostd.sh` restarts the daemon **without**
pulsing the PDP-11 reset. Use it whenever the guest is live - the default
path resets the PDP-11, which is right at boot and destroys exactly the
session you are trying to watch otherwise.

**tcpdump does not work on this board**, so the daemon logs its own wire
visibility instead: the first frames each way with addresses and ethertype,
every distinct multicast group accepted or dropped (once each), per-category
filter counters in `/status`, and a transmit-ring dump when a PDMD finds
nothing to send. All bounded, so none of it can flood the log. That logging
is what localised both the UNIBUS-map defect and the lost multicast list -
keep it.

### Receive filter and back-pressure

The filter is a real DEUNA's: the station address (which the guest programs
with `FC_WPA` - DECnet always does), broadcast, the multicast list the guest
loads with `FC_WMAL`, and the promiscuous/all-multicast bits of `FC_WMODE`.
The previous design could not see any of those - none of those commands
reached the port at all - so it had to guess all three from snooped traffic.
`-F` disables the filter entirely as a diagnostic.

**Back-pressure is the thing to understand here.** A frame is delivered only
into descriptors the guest actually owns, and only when enough are free to
hold all of it; otherwise it stays at the head of a 256-deep queue and
`stall` rises. That replaces the old behaviour, where an unavailable
descriptor meant the frame was destroyed inside the microcode with nothing
anywhere to show for it. So in `/status`: a climbing `stall` means the guest
is slow and the queue is absorbing it; `drops.rxq` only moves once that
queue is genuinely full.

## Web front panel

`http://<board>:8080/` - the peripherals as they actually look, driven by
the counters the daemon already keeps:

* **RL11 / RL02** - a drive front per configured unit. Each has the pack turning
  behind its smoked window (stopped and greyed when nothing is mounted), a
  head-positioner rail whose carriage sits on the cylinder the last request
  landed on, and the drive's own four legend switches: **LOAD** (lit = no
  pack), **READY**, **FAULT** (lit for a couple of seconds after an I/O
  error), **WRITE PROT** (lit when the image could only be opened
  read-only). Under each: the image path and size, the cylinder, the last
  block in octal, and read/write/error counts.
* **RH11 / RP06** - the same, one drive (DB0), on RP06 geometry (418
  sectors/cylinder, 815 cylinders) instead of RL02's.
* **TU58 / DECtape II** - only when `tu58fs` is running; see below.
* **DEUNA / XU0** - RUN, RINGS, XMIT, RECV, CARRIER and DROP lamps, log-scaled
  frame-rate meters, the station-address plate and the frame/byte/flow
  counters. (The lamp was "DMA" under the old design; there is no DMA engine
  any more, so it follows whether the guest has programmed the descriptor
  rings.)

  The plate carries the two rows that make a dead port obvious at a glance,
  both of which were invisible during bring-up and cost an evening:
  **ADDRESS SOURCE** - "set by guest (FC_WPA)" or "ROM default", where a
  DECnet node still showing the ROM default has never been programmed - and
  **GROUPS JOINED**, the multicast list the guest actually asked for. An
  empty group list on a DECnet node is exactly the state in which hellos go
  out and nothing comes back.

  The counters carry a FLOW block (queued, high water, ring stalls, aged out,
  dropped) and an ADDRESS FILTER block (accepted to-us/broadcast/group,
  dropped not-ours/broadcast/group, and whether `-B` is narrowing broadcast).
  **RING STALLS is the number to watch**: frames that had to wait for the
  guest to free a descriptor. A stall is not a loss - it deliberately does
  not light DROP - so a rising stall count against flat drops is
  back-pressure doing its job.

  **RUN means the guest is driving the device**, not that the fabric is
  powered. It follows PCSR1's own state nibble: `RUNNING` means the guest's
  driver has issued START and the rings are live. That is a direct statement
  rather than an inference - the lamp previously followed the free-running
  heartbeat (lit whenever the fabric was up, including while the receive ring
  overflowed) and then a DMA run counter. The rack header spells out the same
  thing: `port ready · no driver started`, `rings not programmed`, or
  `port running · driver active`.

  `RING STALLS` is the number to watch: frames that had to wait for the guest
  to free a descriptor. A climbing stall count with `RX DROPPED` flat means
  back-pressure is absorbing a slow guest, which is working as intended.
* **Console strip** - a 16-lamp register showing the last sector address in
  octal, plus LINK/DISK/NET/ERR.
* **Event log** - mounts, unmounts, resets and I/O errors as they happen.

There is also a **RESET** key on the console plate. It pulses the PDP-11-only
reset - the same thing the init script's `-r` does at boot and the U15 button
does in hardware, so only the PDP-11 core and its DDR bridge restart; Linux,
this daemon and the mounted disks are untouched and the machine reboots from
whatever is in DL0/DB0 right now. It is guarded by an arm/fire pair (press
once to arm, again within 5s to fire, and it disarms itself) rather than a
dialog, because anything that can reach this page can reboot the PDP-11 with
it. The daemon rate-limits it to one reset per 3s, so a double-click can't
interrupt the boot it just started, and reports a real error if `/dev/mem`
isn't reachable rather than claiming success.

Lamps aren't CSS transitions: each carries an intensity that rises fast and
decays slowly, so a lamp lit by one sector transfer flickers the way a
filament does rather than snapping on and off.

### Which drives get a front

The RL11 core addresses four units, but a real installation here runs two, and
a panel padded out with drives that were never wired up is just noise. So the
daemon marks a unit `show` in the panel JSON when it is below the bus's
`min_units` (2 for RL, 1 for RH) **or** when the persistent config actually put
an image in it - mount DL2 and its front appears, unmount it and the front goes
away. To mount into a unit that has no front, the rack head offers a **+ DL2**
button that reveals the next one.

Change `min_units` in the `bus_t` initialisers in `pdp11-hostd.c` if the
installation grows a third and fourth RL drive.

Every drive has a **MOUNT / UNMOUNT** control with a dropdown of the images
in the daemon's image directory (`-D`, default `/srv/pdp11`) - the same
`/load` and `/unload` calls `dlctl` makes, so a swap made in the browser is
persisted to `diskd.conf` and survives a reboot exactly as one made from the
command line. The RT-11 caveat applies just as much here: don't swap DL0/DB0
out from under a running system.

### TU58 (tu58fs)

The DECtape II is the odd one out: `tu58fs` is a **separate process** driving a
real serial line to the PDP-11 (a `ttyUL*`), not one of our AXI bridges, and it
carries its own HTTP control API (`--api`, default `:8081`). See the top-level
README, "Serial consoles and TU58".

So the daemon polls it (once a second - tape state changes at human speed) and
passes its `/status` body through **verbatim** as the `tu58` member of
`/api/state`. No JSON parser on this side, and any field a later `tu58fs` adds
arrives for free. `/tu58/status`, `/tu58/images`, `/tu58/load`, `/tu58/unload`,
`/tu58/save` and `/tu58/offline` proxy the control routes, so the page stays
same-origin and no second port has to be exposed. `-T <port>` picks the port,
`-T 0` disables both the poll and the proxy.

`tu58fs` is started by hand on whichever port the tape is wired to, so **"not
running" is a normal state, not an error**: `tu58` comes back `null` and the
panel hides the whole TU58 rack rather than showing dead hardware. Start
`tu58fs --api` and the rack appears on its own within a second.

The tiles are cartridges: reels, a paper label carrying the DEC filesystem
(or `TU58` for a raw image), and LOAD / READY / WRITE PROT / MODIFIED lamps.
MODIFIED is `tu58fs`'s `changed` - the image in memory differs from the file,
and **SAVE** writes it back. MOUNT takes a file, or a directory, which is
mounted as a shared drive (`shared=1`) with the filesystem from the picker
beside it. **TAKE OFFLINE** is `tu58fs`'s own offline mode, which lifts every
cartridge so they can be swapped safely.

One honest limitation: `tu58fs` keeps no per-block transfer counters, so
there is nothing to flicker a lamp per read the way the disks do. READY blips
when a poll shows the drive's state moved, and MODIFIED covers the write side;
per-transfer activity would need counters added upstream.

### How it's served

`libhttpd` (`files/httpd.c`, built as `libhttpd.a`) is a small embedded
HTTP/1.1 + WebSocket server written for this: no external dependencies (its
own SHA-1 and base64 for the RFC 6455 handshake, so nothing new enters the
rootfs), one thread per connection, keep-alive, and a broadcast call any
thread can make. It replaced the previous hand-rolled request loop; the REST
endpoints below are byte-for-byte the same, so `dlctl` and the scripts in
`scripts/` are unaffected.

| Endpoint | What |
|---|---|
| `GET /` | the front panel |
| `GET /api/state` | the panel's snapshot (per-unit counters, net counters) |
| `GET /ws` | WebSocket: the same snapshot ~10x/s, plus event lines |
| `GET /status`, `/images`, `/load`, `/unload` | the original REST API, unchanged |
| `POST /reset` | pulse the PDP-11-only reset (GET works too) |
| `GET /tu58/*` | proxied to `tu58fs`'s control API (see above) |

The panel pushes nothing when no browser is connected, and every action goes
through the REST endpoints - the socket carries no commands.

The page (`files/www/`) is compiled into the binary by `mkwww.sh` at build
time, because `scripts/deploy_pdp11_hostd.sh` installs the daemon by copying
a single ARM ELF to the board: assets under `/usr/share` would silently go
stale behind every quick redeploy. `-W <dir>` serves them from a directory
instead when you want to iterate on the CSS without a cross-compile.

## Running it

```
pdp11-hostd [-v] [-s] [-r] [-d] [-p <port>] [-D <dir>] [-c <config>] \
            [-R <rh0.img>] [-i <tap-ifname>] [-W <wwwdir>] [-T <tu58-port>] \
            [-l <log>] [<dl0.img> [<dl1.img> ...]]
```
