/*
 * xu_deuna.h - software DEUNA/DELUA for pdp11-hostd.
 *
 * The PL (xusoft.vhd) carries only the guest-facing PCSR0-3 port registers
 * and the BR5 interrupt; everything else the controller does - port
 * commands, the PCB, the transmit/receive descriptor rings, the address
 * filter - happens here, in C, against the guest's own memory, which is PS
 * DDR and therefore directly mmap-able (see xu_deuna.c's header).
 *
 * Interface to pdp11-hostd.c is deliberately tiny: set up, run a thread,
 * stop. Everything else below is the counters the web front panel and
 * /status render, kept as plain externs (the same shape they had when this
 * code lived inside pdp11-hostd.c) so the JSON builders there did not have
 * to be restructured around an accessor API for no benefit.
 */

#ifndef XU_DEUNA_H
#define XU_DEUNA_H

#include <stdint.h>
#include <stddef.h>

/* ---- lifecycle ------------------------------------------------------- */

/* Map the xusoft AXI-Lite registers, map the guest's memory window, open and
 * bridge the tap device. Returns 0 on success, -1 if this bitstream has no
 * XU port at all (have_xu_soft=0), which is not an error: the daemon just
 * serves disks. `ifname` is the tap device to use. */
int xu_setup(const char *ifname);

/* The event loop: blocks on the UIO interrupt, the tap device and a timer.
 * Runs until xu_stop(). Signature suits pthread_create(). */
void *xu_thread(void *arg);

/* Ask xu_thread() to exit. Safe from a signal handler. */
void xu_stop(void);

/* 1 once xu_setup() has found a port, 0 otherwise. */
int xu_present(void);

/* ---- reporting ------------------------------------------------------- */

/* Render the "net" object's *contents* (no braces) into b, for
 * build_status_json(). Returns bytes written. */
size_t xu_status_json(char *b, size_t n);

/* The XU-specific half of the web panel's JSON: the address the guest
 * programmed, the multicast groups it joined, and the filter's tallies.
 * Emitted as bare "key":value pairs, no surrounding braces. */
size_t xu_panel_json(char *b, size_t n);

/* Small accessors the web front panel's own JSON needs. The panel used to
 * read xuaxi.vhd's DMA-engine diagnostics directly (FSM state, srdy, run
 * counters, the embedded cpu0's instruction-fetch count); none of those
 * exist any more, and these say the same things better. In particular
 * xu_port_state() == 3 (RUNNING) is a direct statement that the guest's
 * driver has started the port, which is exactly what the panel's RUN lamp
 * was trying to infer from run_start_count moving. */
int  xu_port_state(void);            /* PCSR1 state nibble; 3 = RUNNING */
int  xu_rings_ready(void);           /* guest has programmed the descriptor rings */
int  xu_heartbeat_alive(void);       /* the PDP-11 clock domain is ticking */
uint64_t xu_heartbeat_change_ms(void);
const char *xu_tapname(void);
int  xu_rxq_count(void);

/* The guest's own IPv4 address, snooped from what it transmits, big-endian
 * as on the wire; 0 = not seen yet. Display only - unlike the old design,
 * nothing in the receive path depends on knowing it. */
extern volatile uint32_t xu_guest_ip;

/* The station address the port is currently receiving on, for logging and
 * the panel's MAC readout. Six bytes. */
extern uint8_t xu_mac[6];

/* Counters the panel renders. Plain unsigned longs updated only by
 * xu_thread and read by the HTTP thread: a stale sample in a display
 * refreshed ten times a second is harmless, and the alternative (locking
 * the packet path against the web server) is not. */
extern volatile unsigned long      xu_tx_frames, xu_rx_frames;
extern volatile unsigned long long xu_tx_bytes,  xu_rx_bytes;
extern volatile uint64_t           xu_last_tx_ms, xu_last_rx_ms;

/* Diagnostics. xu_rxq_stall is the one that matters most: it counts how
 * often a frame had to WAIT because the guest owned no free receive
 * descriptor. Under the old xuaxi design that same condition destroyed the
 * frame silently inside xubw.mac's `pktin` with no counter anywhere - it is
 * the whole reason this rewrite exists, so it is measured rather than
 * assumed. A rising stall count with a flat drop count means back-pressure
 * is doing its job; drops only begin once the queue itself fills. */
extern volatile unsigned long xu_rxq_stall, xu_rxq_drop, xu_rxq_depth_max;
/* Frames dropped for age rather than for want of room - see XU_RXQ_MAX_AGE_MS. */
extern volatile unsigned long xu_rxq_stale;

/* Receive-filter accounting, by category: what was accepted (and why) and
 * what was turned away. The previous design had these and they are what
 * eventually localised the inverted DEC-multicast test; "the guest is not
 * seeing traffic" is not answerable without them. */
extern volatile unsigned long xu_flt_uni, xu_flt_bcast, xu_flt_mcast,
                              xu_drop_uni, xu_drop_mcast, xu_drop_other;
extern volatile unsigned long xu_drop_bcast;
extern volatile unsigned long xu_tx_drop, xu_pcei, xu_seri;

/* -F: hand the guest every frame off tap0, bypassing the address filter.
 * Purely a diagnostic - answers "is the filter what is stopping this
 * traffic?" without a rebuild. */
extern int xu_filter_off;

/* -B: narrow accepted broadcast to ARP asking about the guest's own address
 * plus DEC's own protocols, instead of passing all of it the way real
 * hardware does. Opt-in. On a busy LAN broadcast is the overwhelming majority
 * of what a guest with a handful of receive descriptors has to chew through
 * (86% measured on this segment), which is the documented cause of DECnet
 * adjacencies flapping here. */
extern int xu_narrow_bcast;

/* -v: verbose per-frame logging, shared with the rest of the daemon. */
extern int xu_verbose;

#endif /* XU_DEUNA_H */
