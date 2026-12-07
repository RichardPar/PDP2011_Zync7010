/*
 * xu_deuna.c - a software DEUNA/DELUA for the PDP-11, running on the Zynq PS.
 *
 *
 * WHY THIS EXISTS
 *
 * The previous XU bridge (xuaxi.vhd + serve_net() in pdp11-hostd.c, see
 * docs/xu-networking-plan.md) kept upstream's design: a SECOND, EMBEDDED
 * PDP-11 inside xu.vhd running pre-assembled DEUNA microcode (xubw.mac),
 * with the PS acting as a "virtual ESP32" on the far end of the microcode's
 * tiny byte-shuttle interface. It worked, but every poll of that microcode's
 * main loop - packet or no packet - cost a fixed 1530-byte DMA in each
 * direction on the gated cpuclk (~370 us) plus a full Linux interrupt
 * round-trip, capping the interface at roughly one frame per direction per
 * 500 us. Worse, a received frame was handed over BLIND: if the guest's
 * receive ring had no free descriptor, xubw.mac discarded it at `pktin`
 * with no error flag and no counter. There was no back-pressure anywhere.
 *
 * PDP-11 main memory, though, is PS DDR - a no-map reserved region at
 * 0x1F800000 (ddr_mem.vhd's ddr_base, system-user.dtsi's pdp11ram node) -
 * so Linux can mmap the guest's own memory. That means the ARM can simply
 * BE the DEUNA. xusoft.vhd keeps the guest-facing PCSR0-3 registers and the
 * BR5 interrupt (lifted unchanged from xu.vhd, so the guest sees a
 * bit-identical device at 774510/vector 120) and this file does everything
 * the embedded PDP-11 used to: port commands, the PCB, the descriptor
 * rings, the address filter. Packet payloads move with ordinary loads and
 * stores instead of word-at-a-time DMA on a 12.5 MHz gated clock, and the
 * port never arbitrates for the unibus at all, so the guest CPU is no longer
 * stalled while packets move.
 *
 *
 * WHERE THE PROTOCOL COMES FROM
 *
 * The port-command and ring-walking logic is derived from SIMH's
 * pdp11_xu.c (open-simh), by David T. Hittner and Robert M Supnik -
 * see the copyright notice below. This project has twice abandoned a
 * from-scratch DEUNA implementation (memory [[xu-ethernet-bridge]]:
 * branches backup/deuna-swring-attempt-2026-09-06 and
 * backup/networking-v2-attempt-2026-09-07), so re-deriving the port
 * protocol a third time was the one clearly avoidable risk here.
 * SIMH's Map_ReadW/Map_WriteW become direct accesses to the mmapped
 * window, and its eth_* layer becomes the tap code below.
 *
 * Original SIMH copyright, retained:
 *
 *   Copyright (c) 2003-2011, David T. Hittner
 *   Portions Copyright (c) 2011, Robert M Supnik
 *
 *   Permission is hereby granted, free of charge, to any person obtaining a
 *   copy of this software and associated documentation files (the
 *   "Software"), to deal in the Software without restriction, including
 *   without limitation the rights to use, copy, modify, merge, publish,
 *   distribute, sublicense, and/or sell copies of the Software, and to
 *   permit persons to whom the Software is furnished to do so, subject to
 *   the following conditions:
 *
 *   The above copyright notice and this permission notice shall be included
 *   in all copies or substantial portions of the Software.
 *
 *   THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS
 *   OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF
 *   MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT.
 *   IN NO EVENT SHALL THE AUTHORS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 *   LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING
 *   FROM, OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER
 *   DEALINGS IN THE SOFTWARE.
 *
 * Every command was additionally cross-checked against xubw.mac, the
 * microcode this replaces - it is the second known-good implementation, and
 * the one this guest has actually been talking to on this board.
 *
 *
 * WHAT THE GUEST GAINS BESIDES SPEED
 *
 * Two things the microcode path could not do at all:
 *
 *   - FC_WPA (write physical address) now works. xu.vhd had no path for it
 *     (the microcode only ever latched an address out of the rx_buf header),
 *     so DECnet - which always rewrites the station address to its
 *     AA-00-04-00-<lo>-<hi> Phase IV form - could not, and pdp11-hostd had
 *     to guess the guest's address from the source field of what it
 *     transmitted and then accept two addresses at once. The port now simply
 *     receives on the address the guest programs, as real hardware does.
 *
 *   - FC_WMAL (write multicast address list) and FC_WMODE now work, so the
 *     receive filter is the guest's own list plus its promiscuous/
 *     all-multicast mode bits, rather than a hand-tuned guess at which
 *     multicast groups DECnet needs.
 *
 *
 * THE MEMORY WINDOW, AND WHY memcpy() IS NOT USED ON IT
 *
 * The window is mapped from /dev/mem. Because pdp11ram is a `no-map`
 * reserved region the kernel never registers it as RAM, so ARM's
 * phys_mem_access_prot() returns pgprot_noncached for it and we get DEVICE
 * memory, not Normal memory - with O_SYNC or without.
 *
 * On Device memory ARMv7 forbids unaligned accesses and LDM/STM/NEON
 * multi-word accesses. glibc's memcpy uses exactly those, so memcpy() (and
 * memset(), and a struct assignment the compiler turns into either) on this
 * window is UNPREDICTABLE - it may work on one toolchain and fault or
 * silently corrupt on the next. Hence the deliberately plain 16-bit
 * accessors below. They are also why an odd-addressed byte is written with a
 * read-modify-write of its containing word rather than a byte store.
 *
 * Coherency needs no cache maintenance: ddr_mem.vhd reaches DDR over
 * S_AXI_HP0 (non-cacheable, and it waits for BVALID before releasing the
 * PDP-11 clock), and this mapping is uncached, so both sides meet at the
 * DDR controller.
 */

#define _GNU_SOURCE
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <unistd.h>
#include <fcntl.h>
#include <errno.h>
#include <poll.h>
#include <dirent.h>
#include <sys/mman.h>
#include <sys/ioctl.h>
#include <sys/timerfd.h>
#include <sys/eventfd.h>
#include <net/if.h>
#include <linux/if_tun.h>

#include "xu_deuna.h"

/* provided by pdp11-hostd.c */
void     log_msg(const char *fmt, ...);
uint64_t now_ms(void);
int      find_uio(uint32_t phys, const char *name, char *devpath, size_t n);

/* ------------------------------------------------------------------ *
 * Hardware interface: xusoft.vhd's AXI-Lite registers
 * ------------------------------------------------------------------ */

#define XU_PHYS_BASE     0x43030000UL
#define XU_UIO_NAME      "pdp11xu"
#define XU_MAP_SIZE      0x1000

#define XU_REG_PCSR0     (0x00 / 4)
#define XU_REG_PCSR1     (0x04 / 4)
#define XU_REG_PCSR2     (0x08 / 4)
#define XU_REG_PCSR3     (0x0c / 4)
#define XU_REG_CMD       (0x10 / 4)
#define XU_REG_STATUS    (0x1c / 4)
#define XU_REG_RESET_ACK (0x20 / 4)
#define XU_REG_HEARTBEAT (0x24 / 4)
#define XU_REG_UBM       (0x28 / 4)   /* selected UNIBUS map entry + enable */

#define XU_OP_SET_EVENTS 1u
#define XU_OP_CLR_FLAGS  2u
#define XU_OP_SET_PCSR1  3u
#define XU_OP_CLR_EVENTS 4u
#define XU_OP_SET_UBM    5u

#define XU_ST_PCMW       (1u << 0)
#define XU_ST_RSET       (1u << 1)
#define XU_ST_RESETSEEN  (1u << 2)
#define XU_ST_BUSY       (1u << 3)

/* PCSR0, as the PS reads it (xusoft.vhd's 0x00). The event bits use the same
 * bit positions as the guest-visible register - and as a CMD payload's
 * bits 15:8 - so one set of masks serves all three. RSET and PCMW at bits
 * 5 and 4 are visible only on this side, exactly as they were only visible
 * to the microcode over its local unibus. */
#define P0_SERI  0100000
#define P0_PCEI  0040000
#define P0_RXI   0020000
#define P0_TXI   0010000
#define P0_DNI   0004000
#define P0_RCBI  0002000
#define P0_USCI  0000400
#define P0_INTR  0000200
#define P0_INTE  0000100
#define P0_RSET  0000040
#define P0_PCMW  0000020
#define P0_PCMD  0000017

/* port commands (PCSR0 bits 3:0) */
#define CMD_NOOP     000
#define CMD_GETPCBB  001
#define CMD_GETCMD   002
#define CMD_SELFTEST 003
#define CMD_START    004
#define CMD_BOOT     005
#define CMD_PDMD     010
#define CMD_HALT     016
#define CMD_STOP     017

/* PCSR1 states */
#define STATE_RESET   000
#define STATE_READY   002
#define STATE_RUNNING 003
#define STATE_HALT    010

/* PCB function codes */
#define FC_NOOP    0000000
#define FC_RDPA    0000002      /* read DEFAULT physical address */
#define FC_RPA     0000004      /* read current physical address */
#define FC_WPA     0000005      /* write current physical address */
#define FC_RMAL    0000006      /* read multicast address list */
#define FC_WMAL    0000007      /* write multicast address list */
#define FC_RRF     0000010      /* read ring format */
#define FC_WRF     0000011      /* write ring format */
#define FC_RDCTR   0000012      /* read counters */
#define FC_RDCLCTR 0000013      /* read and clear counters */
#define FC_RMODE   0000014
#define FC_WMODE   0000015
#define FC_RSTAT   0000016
#define FC_RCSTAT  0000017
#define FC_RSID    0000022      /* read system ID parameters */
#define FC_WSID    0000023
#define FC_RLSA    0000024      /* read load server address */
#define FC_WLSA    0000025

/* mode register */
#define MODE_PROM 0100000       /* promiscuous */
#define MODE_ENAL 0040000       /* enable all multicasts */
#define MODE_DRDC 0020000       /* disable data chaining */
#define MODE_TPAD 0010000       /* transmit pad enable */

/* extended status */
#define STAT_ERRS 0100000
#define STAT_MERR 0040000
#define STAT_TMOT 0004000
#define STAT_RRNG 0001000
#define STAT_TRNG 0000400

/* descriptor word 2 */
#define DSC_OWN  0100000
#define DSC_ERRS 0040000
#define TXR_MTCH 0020000
#define DSC_STF  0001000
#define DSC_ENF  0000400
#define RXR_FRAM 0020000
#define RXR_OFLO 0010000
#define RXR_CRC  0004000

/* descriptor word 3 */
#define TXR_BUFL 0100000
#define TXR_RTRY 0002000
#define TXR_TDR  0001777
#define RXR_NCHN 0020000
#define RXR_BUFL 0100000
#define RXR_MLEN 0007777

/* ------------------------------------------------------------------ *
 * Guest memory window
 * ------------------------------------------------------------------ */

#define PDP_MEM_BASE 0x1F800000UL
/* 256 KB: the full reach of an 18-bit DEUNA device address. There is no
 * unibus map in this core (mmu.vhd/unibus.vhd have no UBA map registers),
 * so a device address IS a physical address - the same constraint the
 * microcode already had through xubm.vhd, not a new one. */
#define PDP_MEM_SIZE 0x400000u
#define PDP_MEM_MASK (PDP_MEM_SIZE - 1u)

/* UNIBUS map: 32 entries, each covering an 8 KB segment of the 18-bit UNIBUS
 * address space and supplying a 22-bit physical base. */
#define UBM_ENTRIES  32
#define UBM_SEG      8192u
#define UBM_REFRESH_MS 250

/* Where the programmed filter is remembered across a daemon restart. See
 * xu_save_filter() for why this has to exist. */
#define XU_FILTER_PATH "/srv/pdp11/xu_filter.conf"

#define ETH_MIN_FRAME 60
#define ETH_MAX_FRAME 1514
#define XU_RXQ_DEPTH  256       /* was 20 under xuaxi; back-pressure makes a
                                 * deep queue useful rather than decorative */
#define XU_RXQ_MAX_AGE_MS 250   /* past this a queued frame is only a backlog */
#define XU_FILTER_MAX 12        /* station + broadcast + 10 multicast */
#define UDB_WORDS     200

/* ------------------------------------------------------------------ *
 * State
 * ------------------------------------------------------------------ */

typedef struct {
    uint8_t  buf[ETH_MAX_FRAME];
    int      len;
    uint64_t queued_ms;         /* for the staleness check in delivery */
} rxframe_t;

static struct {
    volatile uint32_t *regs;
    int      uiofd;
    int      tapfd;
    int      timerfd;
    int      present;
    char     ifname[IFNAMSIZ];

    volatile uint8_t  *mem8;
    volatile uint16_t *mem16;

    /* port state - names follow SIMH's xu_device so the two stay diffable */
    uint32_t pcbb;
    uint16_t stat;                      /* extended status */
    uint16_t mode;
    uint32_t tdrb, telen, trlen, txnext;
    uint32_t rdrb, relen, rrlen, rxnext;
    int      state;                     /* PCSR1 state nibble */

    /* address filter, exactly a real DEUNA's: [0] station address (settable
     * by FC_WPA), [1] broadcast, [2..] the guest's multicast list */
    uint8_t  macs[XU_FILTER_MAX][6];
    int      mac_count;
    int      promiscuous;
    int      all_multicast;
    int      wpa_seen;                  /* guest has programmed an address */

    uint8_t  rom_mac[6];                /* the "default physical address" */
    uint8_t  load_server[6];

    /* receive queue - frames off tap0 waiting for a free descriptor */
    rxframe_t rxq[XU_RXQ_DEPTH];
    int       rxq_head, rxq_tail, rxq_count;

    /* accumulated PCSR0 event bits to push in one CMD at the end of a
     * service pass, rather than one AXI write per event */
    uint16_t pend_set, pend_clr;

    /* Transmit frame under assembly. Persistent across passes, not local to
     * xu_process_transmit(), so a data-chained frame whose later segments the
     * guest has not handed over yet survives until they arrive. (SIMH keeps
     * these on the stack and silently loses the head of such a frame. In
     * practice 2.11BSD hands over the whole chain before ringing PDMD, so
     * this is belt-and-braces - but it costs a struct field and removes a
     * whole shape of corruption.) The first descriptor of every frame carries
     * STF, which resets the assembly, so a chain the guest abandons cannot
     * contaminate the next one. */
    uint8_t  txfrm[ETH_MAX_FRAME];
    int      txoff, txgiant, txrunt;

    /* DEUNA counters, reported to the guest by FC_RDCTR */
    struct {
        uint16_t secs;
        uint32_t frecv, mfrecv, frecve, rbytes, mrbytes;
        uint16_t rlossi, rlossl;
        uint32_t ftrans, mftrans, tbytes, mtbytes;
        uint16_t ftransa, porterr;
    } st;
    uint64_t stats_epoch_ms;

    /* heartbeat tracking, sampled on the timer tick - proves the PDP-11's
     * clock domain is running at all, which no PCSR value can tell us
     * (they simply read as zero either way) */
    uint32_t hb_last;
    uint64_t hb_change_ms;
    int      hb_alive;

    /* Cached copy of the guest's UNIBUS map - see ub_phys() below. */
    uint32_t ubm[UBM_ENTRIES];
    int      ubm_enabled;
    uint64_t ubm_read_ms;
} xu;

volatile uint32_t xu_guest_ip = 0;

uint8_t xu_mac[6] = { 0x08, 0x00, 0x2b, 0x11, 0x22, 0x33 };

volatile unsigned long      xu_tx_frames, xu_rx_frames;
volatile unsigned long long xu_tx_bytes,  xu_rx_bytes;
volatile uint64_t           xu_last_tx_ms, xu_last_rx_ms;
volatile unsigned long      xu_rxq_stall, xu_rxq_drop, xu_rxq_depth_max, xu_rxq_stale;
volatile unsigned long      xu_flt_uni, xu_flt_bcast, xu_flt_mcast,
                            xu_drop_uni, xu_drop_mcast, xu_drop_other;
volatile unsigned long      xu_drop_bcast;
volatile unsigned long      xu_tx_drop, xu_pcei, xu_seri;
int xu_filter_off = 0;
int xu_narrow_bcast = 0;
int xu_verbose = 0;

static volatile int xu_stopping = 0;
static int xu_stop_evfd = -1;

void xu_stop(void)
{
    uint64_t one = 1;
    xu_stopping = 1;
    if (xu_stop_evfd >= 0) {
        ssize_t r = write(xu_stop_evfd, &one, sizeof(one));
        (void)r;
    }
}

int xu_present(void) { return xu.present; }
int xu_port_state(void) { return xu.state; }
int xu_rings_ready(void) { return xu.rrlen > 0 && xu.trlen > 0; }
int xu_heartbeat_alive(void) { return xu.hb_alive; }
uint64_t xu_heartbeat_change_ms(void) { return xu.hb_change_ms; }
const char *xu_tapname(void) { return xu.ifname; }
int xu_rxq_count(void) { return xu.rxq_count; }

/* Snoop the guest's IPv4 address off what it transmits, purely so the web
 * panel can show it. The old design NEEDED this - its receive filter fell
 * back to matching ARP against the guest's address - but the port now has
 * the guest's real station address and multicast list, so nothing in the
 * packet path depends on it. */
static void learn_guest_ip(const uint8_t *buf, int len)
{
    uint32_t ip = 0;
    if (len >= 14 && buf[12] == 0x08 && buf[13] == 0x06) {          /* ARP  */
        if (len >= 32) ip = ((uint32_t)buf[28] << 24) | ((uint32_t)buf[29] << 16) |
                            ((uint32_t)buf[30] << 8)  |  (uint32_t)buf[31];
    } else if (len >= 14 && buf[12] == 0x08 && buf[13] == 0x00) {   /* IPv4 */
        if (len >= 30) ip = ((uint32_t)buf[26] << 24) | ((uint32_t)buf[27] << 16) |
                            ((uint32_t)buf[28] << 8)  |  (uint32_t)buf[29];
    }
    if (ip == 0 || ip == 0xffffffffu || ip == xu_guest_ip) return;
    log_msg("XU: guest IP %u.%u.%u.%u (snooped from its own traffic)",
            (ip >> 24) & 0xff, (ip >> 16) & 0xff, (ip >> 8) & 0xff, ip & 0xff);
    xu_guest_ip = ip;
}

/* ------------------------------------------------------------------ *
 * Guest memory accessors - see the header note on why these are plain
 * 16-bit accesses and never memcpy().
 * ------------------------------------------------------------------ */

static uint16_t pdp_rw(uint32_t a)
{
    return xu.mem16[(a & PDP_MEM_MASK) >> 1];
}

static void pdp_ww(uint32_t a, uint16_t v)
{
    xu.mem16[(a & PDP_MEM_MASK) >> 1] = v;
}

/* Read n bytes of guest memory starting at byte address a (which may be
 * odd) into dst. */
static void pdp_read(uint32_t a, int n, uint8_t *dst)
{
    int i = 0;
    if (n <= 0) return;
    if (a & 1) {                        /* leading odd byte = high half */
        dst[0] = (uint8_t)(pdp_rw(a - 1) >> 8);
        i = 1;
    }
    for (; i + 1 < n; i += 2) {
        uint16_t w = pdp_rw(a + i);
        dst[i]     = (uint8_t)(w & 0xff);
        dst[i + 1] = (uint8_t)(w >> 8);
    }
    if (i < n)                          /* trailing byte = low half */
        dst[i] = (uint8_t)(pdp_rw(a + i) & 0xff);
}

/* The mirror image. Partial (odd) words are read-modify-written: a byte
 * store to Device memory would be legal, but doing it uniformly in 16-bit
 * units keeps every access on this window the same shape and the same
 * alignment, which is the property that makes it safe. */
static void pdp_write(uint32_t a, int n, const uint8_t *src)
{
    int i = 0;
    if (n <= 0) return;
    if (a & 1) {
        uint16_t w = pdp_rw(a - 1);
        pdp_ww(a - 1, (uint16_t)((w & 0x00ff) | ((uint16_t)src[0] << 8)));
        i = 1;
    }
    for (; i + 1 < n; i += 2)
        pdp_ww(a + i, (uint16_t)(src[i] | ((uint16_t)src[i + 1] << 8)));
    if (i < n) {
        uint16_t w = pdp_rw(a + i);
        pdp_ww(a + i, (uint16_t)((w & 0xff00) | src[i]));
    }
}

/* ------------------------------------------------------------------ *
 * UNIBUS map
 *
 * A bus master's 18-bit address is NOT a physical address on this machine.
 * mmu.vhd translates it - phys = ubmo[addr(17:13)] + addr(12:0) - whenever
 * MMR3<5> is set, and 2.11BSD sets it on an 11/70 (modelcode 70 =>
 * have_ubm=1). The old design got that for free: its DMA went through the
 * PL's own bus-master path, so the hardware did the translation. This port
 * reaches guest memory directly and therefore has to do it itself.
 *
 * Measured on hardware before this existed: the guest handed us a PCB at
 * UNIBUS 0460000, which actually lives at physical 0300000. Reading the
 * untranslated address returned unrelated live memory - a plausible-looking
 * structure, not obvious garbage, which is exactly why this is worth stating
 * plainly rather than leaving to be rediscovered.
 *
 * The cache is refreshed on every port command (which covers init, ring
 * setup and start - the only times 2.11BSD programs these) and on a slow
 * timer as insurance. Reading all 32 entries costs ~32 AXI round trips, so
 * it is deliberately not done per frame.
 * ------------------------------------------------------------------ */

static void xu_cmd(unsigned op, uint16_t payload)
{
    /* xusoft acknowledges the AXI write immediately and runs the handshake
     * into the (slow, gated) PDP-11 clock domain afterwards, so a command
     * issued while the previous one is still crossing would be dropped and
     * counted. Wait for it - this is microseconds at worst, and only ever
     * happens if we issue two commands back to back. */
    int spins = 0;
    while ((xu.regs[XU_REG_STATUS] & XU_ST_BUSY) && spins++ < 100000)
        ;
    if (spins >= 100000)
        log_msg("XU: timed out waiting for CMD handshake (PDP-11 clock stopped?)");
    xu.regs[XU_REG_CMD] = ((uint32_t)(op & 0xf) << 16) | payload;
}

static void ubm_refresh(void)
{
    int i;
    uint32_t raw;

    for (i = 0; i < UBM_ENTRIES; i++) {
        uint32_t hb0;
        int spins = 0;

        xu_cmd(XU_OP_SET_UBM, (uint16_t)i);
        while ((xu.regs[XU_REG_STATUS] & XU_ST_BUSY) && spins++ < 100000)
            ;

        /* cmd_busy dropping is NOT on its own proof the selected entry is
         * readable. The PL raises its ack in the same PDP-11-clock cycle it
         * registers the index, but the map value it reports is sampled on the
         * cycle after - so on a bitstream without the combinational-index fix
         * in xusoft.vhd, reading here returns the PREVIOUS entry. Waiting for
         * two heartbeat ticks guarantees two PDP-11 clock edges have passed,
         * which covers that sampling delay and its 2-FF crossing back. Costs a
         * few microseconds per entry, only on port commands, and makes the
         * daemon correct against either bitstream. */
        hb0 = xu.regs[XU_REG_HEARTBEAT];
        spins = 0;
        while (xu.regs[XU_REG_HEARTBEAT] == hb0 && spins++ < 100000)
            ;
        hb0 = xu.regs[XU_REG_HEARTBEAT];
        spins = 0;
        while (xu.regs[XU_REG_HEARTBEAT] == hb0 && spins++ < 100000)
            ;

        raw = xu.regs[XU_REG_UBM];
        xu.ubm[i] = raw & 0x3fffffu;
        xu.ubm_enabled = (raw & (1u << 24)) ? 1 : 0;
    }
    xu.ubm_read_ms = now_ms();

    /* Log the map whenever it changes. Every guest-memory address this port
     * touches goes through it, so when something reads as the wrong memory
     * this is the first table to want - and deriving an entry by hand from a
     * unibus address is exactly the arithmetic that is easy to get wrong. */
    {
        static uint32_t prev[UBM_ENTRIES];
        static int prev_valid = 0, prev_en = -1;
        if (!prev_valid || prev_en != xu.ubm_enabled ||
            memcmp(prev, xu.ubm, sizeof(prev)) != 0) {
            char line[320];
            int o = 0, j;
            log_msg("XU: UNIBUS map changed (enable=%d):", xu.ubm_enabled);
            for (j = 0; j < UBM_ENTRIES; j++) {
                o += snprintf(line + o, sizeof(line) - (size_t)o, "%08o ", xu.ubm[j]);
                if ((j & 7) == 7) { log_msg("XU:   [%2d] %s", j - 7, line); o = 0; }
            }
            memcpy(prev, xu.ubm, sizeof(prev));
            prev_en = xu.ubm_enabled;
            prev_valid = 1;
        }
    }
}

/* UNIBUS address -> physical address. */
static uint32_t ub_phys(uint32_t ua)
{
    if (!xu.ubm_enabled) return ua & PDP_MEM_MASK;
    return (xu.ubm[(ua >> 13) & (UBM_ENTRIES - 1)] + (ua & (UBM_SEG - 1)))
           & PDP_MEM_MASK;
}

/* Bytes left in ua's 8 KB segment - an access that spans a boundary has to be
 * split, because the two halves can map anywhere relative to each other. A
 * 1518-byte frame straddling a boundary is entirely ordinary, so getting this
 * wrong would corrupt exactly the large transfers that matter most. */
static uint32_t ub_span(uint32_t ua)
{
    return UBM_SEG - (ua & (UBM_SEG - 1));
}

static uint16_t ub_rw(uint32_t ua) { return pdp_rw(ub_phys(ua)); }
static void ub_ww(uint32_t ua, uint16_t v) { pdp_ww(ub_phys(ua), v); }

static void ub_read(uint32_t ua, int n, uint8_t *dst)
{
    while (n > 0) {
        uint32_t span = ub_span(ua);
        int k = (span < (uint32_t)n) ? (int)span : n;
        pdp_read(ub_phys(ua), k, dst);
        ua += (uint32_t)k; dst += k; n -= k;
    }
}

static void ub_write(uint32_t ua, int n, const uint8_t *src)
{
    while (n > 0) {
        uint32_t span = ub_span(ua);
        int k = (span < (uint32_t)n) ? (int)span : n;
        pdp_write(ub_phys(ua), k, src);
        ua += (uint32_t)k; src += k; n -= k;
    }
}

static void ub_read_words(uint32_t ua, int nwords, uint16_t *dst)
{
    int i;
    for (i = 0; i < nwords; i++) dst[i] = ub_rw(ua + (uint32_t)i * 2);
}

static void ub_write_words(uint32_t ua, int nwords, const uint16_t *src)
{
    int i;
    for (i = 0; i < nwords; i++) ub_ww(ua + (uint32_t)i * 2, src[i]);
}

/* Queue PCSR0 event bits to be set/cleared; flushed by xu_flush_events(). */
static void xu_set_events(uint16_t bits) { xu.pend_set |= bits; xu.pend_clr &= (uint16_t)~bits; }
static void xu_clr_events(uint16_t bits) { xu.pend_clr |= bits; xu.pend_set &= (uint16_t)~bits; }

static void xu_flush_events(void)
{
    if (xu.pend_clr) { xu_cmd(XU_OP_CLR_EVENTS, xu.pend_clr); xu.pend_clr = 0; }
    if (xu.pend_set) { xu_cmd(XU_OP_SET_EVENTS, xu.pend_set); xu.pend_set = 0; }
}

/* Spin until the PL has applied whatever we last asked it to and the
 * interrupt condition (pcmw/rset) has actually gone away. Without this we
 * would re-arm the UIO interrupt while the level was still asserted and take
 * one spurious wake per command - harmless, since the service pass is
 * idempotent, but it fills the log and hides real events. Bounded, because a
 * stopped PDP-11 clock must not wedge the daemon. */
static void xu_settle(uint32_t bits)
{
    int spins = 0;
    while ((xu.regs[XU_REG_STATUS] & (bits | XU_ST_BUSY)) && spins++ < 100000)
        ;
}

static void xu_set_state(int state)
{
    xu.state = state;
    /* payload(3:0) = state; the other PCSR1 fields (xpwr, icab, self-test
     * code, pcto) all stay zero - we have no transceiver to lose power and
     * no self-test to fail. */
    xu_cmd(XU_OP_SET_PCSR1, (uint16_t)(state & 0xf));
}

/* ------------------------------------------------------------------ *
 * Address filter
 * ------------------------------------------------------------------ */

/*
 * Persist the filter the guest programmed - station address, multicast list,
 * mode.
 *
 * These are PORT state, set once by the host with FC_WPA/FC_WMAL/FC_WMODE,
 * and a restart of this daemon would otherwise silently throw them away. That
 * is not recoverable by asking the guest nicely: raising USCI does make the
 * driver re-initialise, and it re-issues FC_WRF, FC_WPA and FC_WMODE - but
 * measured here, it does NOT re-issue FC_WMAL. So the datapath comes back
 * while every multicast group the guest had joined stays lost, and the
 * failure is maddeningly one-sided: DECnet hellos still go OUT to
 * AB-00-00-03-00-00, but the router's replies to AB-00-00-04-00-00 are
 * filtered away, so neither end sees an adjacency form.
 *
 * Remembering them here makes restarting the daemon a non-event for a running
 * guest, which matters because iterating on this code means restarting it a
 * lot.
 */
static void xu_save_filter(void)
{
    FILE *f = fopen(XU_FILTER_PATH, "w");
    int i;

    if (!f) return;
    fprintf(f, "# pdp11-hostd XU port filter, written automatically.\n");
    fprintf(f, "# Restored only when the daemon restarts under a guest whose\n"
               "# port is still RUNNING; a guest that re-initialises overwrites it.\n");
    fprintf(f, "mode %u\n", xu.mode);
    fprintf(f, "station %02x:%02x:%02x:%02x:%02x:%02x\n",
            xu.macs[0][0], xu.macs[0][1], xu.macs[0][2],
            xu.macs[0][3], xu.macs[0][4], xu.macs[0][5]);
    for (i = 2; i < xu.mac_count && i < XU_FILTER_MAX; i++)
        fprintf(f, "mcast %02x:%02x:%02x:%02x:%02x:%02x\n",
                xu.macs[i][0], xu.macs[i][1], xu.macs[i][2],
                xu.macs[i][3], xu.macs[i][4], xu.macs[i][5]);
    fclose(f);
}

static int xu_load_filter(void)
{
    FILE *f = fopen(XU_FILTER_PATH, "r");
    char line[128];
    int n = 2, loaded = 0;

    if (!f) return 0;
    while (fgets(line, sizeof(line), f)) {
        unsigned m[6], mode;
        if (line[0] == '#') continue;
        if (sscanf(line, "mode %u", &mode) == 1) {
            xu.mode = (uint16_t)mode;
            xu.promiscuous   = (xu.mode & MODE_PROM) ? 1 : 0;
            xu.all_multicast = (xu.mode & MODE_ENAL) ? 1 : 0;
            loaded = 1;
        } else if (sscanf(line, "station %x:%x:%x:%x:%x:%x",
                          &m[0],&m[1],&m[2],&m[3],&m[4],&m[5]) == 6) {
            int k; for (k = 0; k < 6; k++) xu.macs[0][k] = (uint8_t)m[k];
            memcpy(xu_mac, xu.macs[0], 6);
            xu.wpa_seen = 1;
            loaded = 1;
        } else if (sscanf(line, "mcast %x:%x:%x:%x:%x:%x",
                          &m[0],&m[1],&m[2],&m[3],&m[4],&m[5]) == 6) {
            if (n < XU_FILTER_MAX) {
                int k; for (k = 0; k < 6; k++) xu.macs[n][k] = (uint8_t)m[k];
                n++;
                loaded = 1;
            }
        }
    }
    fclose(f);
    if (n > 2) xu.mac_count = n;
    return loaded;
}

static void filter_reset(void)
{
    memset(xu.macs, 0, sizeof(xu.macs));
    memcpy(xu.macs[0], xu.rom_mac, 6);
    memset(xu.macs[1], 0xff, 6);
    xu.mac_count = 2;
    xu.promiscuous = 0;
    xu.all_multicast = 0;
    xu.wpa_seen = 0;
    memcpy(xu_mac, xu.rom_mac, 6);
}

/* The filter a real DEUNA applies in hardware: our station address, plus
 * broadcast, plus whatever multicast addresses the host programmed, plus
 * the promiscuous/all-multicast mode bits. Nothing heuristic - under the
 * old microcode path none of FC_WPA/FC_WMAL/FC_WMODE reached the port at
 * all, so pdp11-hostd had to guess at all three; here the guest simply
 * tells us. */
static int xu_filter(const uint8_t *buf, int len)
{
    int i;
    int group;

    if (len < 6) return 0;
    group = buf[0] & 0x01;

    if (xu.promiscuous) {
        if (group) xu_flt_mcast++; else xu_flt_uni++;
        return 1;
    }

    for (i = 0; i < xu.mac_count && i < XU_FILTER_MAX; i++) {
        if (memcmp(buf, xu.macs[i], 6) == 0) {
            if (i == 1) {                       /* macs[1] is broadcast */
                /* -B: a real DEUNA passes ALL broadcast, and by default so do
                 * we. But on a modern LAN that is overwhelmingly traffic for
                 * other hosts - measured on this segment, 86% of everything
                 * the guest had to process - and each frame costs it one of
                 * its handful of receive descriptors plus an interrupt its
                 * slow CPU must service. That is the documented cause of
                 * DECnet adjacencies flapping here. So this narrows broadcast
                 * to what the guest can actually want: ARP asking about its
                 * own address, and DEC's own protocols. Opt-in, because it is
                 * a deliberate departure from what the hardware does. */
                if (xu_narrow_bcast && len >= 14) {
                    uint16_t et = (uint16_t)((buf[12] << 8) | buf[13]);
                    int keep = 0;
                    if (et == 0x0806) {                 /* ARP */
                        uint32_t gip = xu_guest_ip;
                        /* target protocol address sits at offset 38 */
                        if (gip == 0 || len < 42 ||
                            (((uint32_t)buf[38] << 24) | ((uint32_t)buf[39] << 16) |
                             ((uint32_t)buf[40] << 8)  |  (uint32_t)buf[41]) == gip)
                            keep = 1;                   /* fail open until known */
                    } else if (et == 0x6003 || et == 0x6004 || et == 0x6002 ||
                               et == 0x8038 || et < 0x0600) {
                        keep = 1;                       /* DECnet, LAT, MOP, LAVC */
                    }
                    if (!keep) { xu_drop_bcast++; return 0; }
                }
                xu_flt_bcast++;
            }
            else if (group)  xu_flt_mcast++;    /* a programmed group */
            else             xu_flt_uni++;      /* our station address */
            if (group && i != 1) {
                static uint8_t accd[16][6];
                static int nacc = 0;
                int j;
                for (j = 0; j < nacc; j++)
                    if (memcmp(accd[j], buf, 6) == 0) break;
                if (j == nacc && nacc < 16) {
                    memcpy(accd[nacc++], buf, 6);
                    log_msg("XU: filter ACCEPTS group %02x:%02x:%02x:%02x:%02x:%02x "
                            "(the guest joined it)",
                            buf[0], buf[1], buf[2], buf[3], buf[4], buf[5]);
                }
            }
            return 1;
        }
    }

    if (group) {
        if (xu.all_multicast) { xu_flt_mcast++; return 1; }
        xu_drop_mcast++;                /* group we were never asked to join */
        /* Name each distinct group we turn away, once. "The guest is not
         * seeing traffic" is unanswerable without knowing WHICH groups are on
         * the wire versus which ones it asked to join - and tcpdump does not
         * work on this board. Bounded: one line per distinct address. */
        {
            static uint8_t seen[16][6];
            static int nseen = 0;
            int j;
            for (j = 0; j < nseen; j++)
                if (memcmp(seen[j], buf, 6) == 0) break;
            if (j == nseen && nseen < 16) {
                memcpy(seen[nseen++], buf, 6);
                log_msg("XU: filter DROPS group %02x:%02x:%02x:%02x:%02x:%02x "
                        "(ethertype %02x%02x) - not in the guest's multicast list",
                        buf[0], buf[1], buf[2], buf[3], buf[4], buf[5],
                        len > 13 ? buf[12] : 0, len > 13 ? buf[13] : 0);
            }
        }
        return 0;
    }

    xu_drop_uni++;                      /* unicast to somebody else */
    return 0;
}

/* ------------------------------------------------------------------ *
 * Receive queue
 * ------------------------------------------------------------------ */

static void rxq_push(const uint8_t *buf, int len)
{
    if (len < 1 || len > ETH_MAX_FRAME) return;

    /* A port that has not been STARTed is not receiving - a real DEUNA sits
     * with its receiver off until the driver issues CMD_START, and there are
     * no descriptor rings to deliver into anyway. Without this the queue
     * fills with LAN broadcast while the guest is still booting (measured on
     * this LAN: 97 frames within seconds of the daemon starting), so the
     * first thing a freshly-started driver would be handed is a backlog of
     * minutes-old ARP. */
    if (xu.state != STATE_RUNNING) return;
    if (xu.rxq_count >= XU_RXQ_DEPTH) {
        /* Only now, with a 256-deep queue already full, do we drop - and a
         * real overloaded NIC drops here too. Under xuaxi this happened at
         * the FIRST unavailable descriptor, silently, inside the microcode. */
        xu_rxq_drop++;
        xu.st.rlossl++;
        return;
    }
    memcpy(xu.rxq[xu.rxq_head].buf, buf, (size_t)len);
    xu.rxq[xu.rxq_head].len = len;
    xu.rxq[xu.rxq_head].queued_ms = now_ms();
    xu.rxq_head = (xu.rxq_head + 1) % XU_RXQ_DEPTH;
    xu.rxq_count++;
    if ((unsigned long)xu.rxq_count > xu_rxq_depth_max)
        xu_rxq_depth_max = (unsigned long)xu.rxq_count;
}

static void rxq_pop(void)
{
    if (xu.rxq_count > 0) {
        xu.rxq_tail = (xu.rxq_tail + 1) % XU_RXQ_DEPTH;
        xu.rxq_count--;
    }
}

/* ------------------------------------------------------------------ *
 * Descriptor rings
 * ------------------------------------------------------------------ */

static uint32_t dsc_addr(uint32_t base, uint32_t elen, uint32_t idx)
{
    return base + elen * 2 * idx;
}

/* Segment address from a descriptor: 16 low bits in word 1, high 2 bits in
 * word 2 - an 18-bit unibus address. */
static uint32_t dsc_segb(const uint16_t *h)
{
    return (uint32_t)h[1] + (((uint32_t)h[2] & 3u) << 16);
}

/*
 * Transmit: walk the ring from txnext until we meet a descriptor the port
 * does not own. Data chaining (STF/ENF) handled as SIMH does.
 */
static void xu_process_transmit(void)
{
    uint8_t *frame = xu.txfrm;
    uint16_t h[4];
    int guard;

    if (xu.state != STATE_RUNNING || xu.trlen == 0) return;

    /* One lap of the ring at most. Reaching a descriptor we do not own ends
     * the pass normally; this only bounds the pathological case of a guest
     * handing back ownership as fast as we take it, which would otherwise
     * spin this thread forever and take the whole port down silently. */
    for (guard = (int)xu.trlen; guard > 0; guard--) {
        uint32_t ba = dsc_addr(xu.tdrb, xu.telen, xu.txnext);
        uint32_t segb;
        int slen, wlen;

        ub_read_words(ba, 4, h);
        if (!(h[2] & DSC_OWN)) break;           /* end of ring */

        slen = h[0];
        segb = dsc_segb(h);
        wlen = slen;

        if (h[2] & DSC_STF) { xu.txoff = 0; xu.txgiant = xu.txrunt = 0; }

        if (xu.txoff + wlen > ETH_MAX_FRAME) { wlen = ETH_MAX_FRAME - xu.txoff; xu.txgiant = 1; }
        if (wlen > 0) ub_read(segb, wlen, frame + xu.txoff);
        xu.txoff += wlen;

        if (h[2] & DSC_ENF) {
            int len = xu.txoff;

            if (len < ETH_MIN_FRAME) {
                memset(frame + len, 0, (size_t)(ETH_MIN_FRAME - len));
                len = ETH_MIN_FRAME;
                if (!(xu.mode & MODE_TPAD)) xu.txrunt = 1;
            }

            /* The DEUNA inserts the station address into the source field of
             * every outgoing frame (DEUNA User Guide section 4.7). */
            memcpy(frame + 6, xu.macs[0], 6);

            for (;;) {
                ssize_t w = write(xu.tapfd, frame, (size_t)len);
                if (w >= 0) {
                    xu_tx_frames++;
                    xu_tx_bytes += (unsigned long long)len;
                    xu_last_tx_ms = now_ms();
                    xu.st.ftrans++;
                    xu.st.tbytes += (uint32_t)(len - 14);
                    if (frame[0] & 1) { xu.st.mftrans++; xu.st.mtbytes += (uint32_t)(len - 14); }
                    break;
                }
                if (errno == EINTR) continue;
                if (errno == EAGAIN || errno == EWOULDBLOCK) {
                    /* tap0 is backed up. Report it as a transmit retry
                     * failure, exactly as a real port would after 16
                     * collisions, and move on rather than blocking the
                     * whole port on one frame. */
                    h[3] |= TXR_RTRY | (uint16_t)((100 + len * 8) & TXR_TDR);
                    h[2] |= DSC_ERRS;
                    xu_tx_drop++;
                    xu.st.ftransa++;
                    break;
                }
                log_msg("XU: write(tap) failed: %s", strerror(errno));
                h[2] |= DSC_ERRS;
                xu_tx_drop++;
                break;
            }

            if (xu.txgiant || xu.txrunt) { h[3] |= TXR_BUFL; h[2] |= DSC_ERRS; }

            {   /* was it addressed to ourselves? */
                int i;
                for (i = 0; i < xu.mac_count && i < XU_FILTER_MAX; i++)
                    if (memcmp(frame, xu.macs[i], 6) == 0) h[2] |= TXR_MTCH;
            }

            learn_guest_ip(frame, len);
            xu_set_events(P0_TXI);
            /* First few frames each way, unconditionally. "Neither side sees
             * a hello" cannot be answered from counters: it needs to know
             * WHICH frames went out and came in. Bounded so it cannot flood. */
            {
                static int ntx = 0;
                if (ntx < 20) {
                    ntx++;
                    log_msg("XU: TX[%d] %d bytes  %02x:%02x:%02x:%02x:%02x:%02x"
                            " <- %02x:%02x:%02x:%02x:%02x:%02x  type %02x%02x",
                            ntx, len,
                            frame[0],frame[1],frame[2],frame[3],frame[4],frame[5],
                            frame[6],frame[7],frame[8],frame[9],frame[10],frame[11],
                            frame[12], frame[13]);
                }
            }
            if (xu_verbose) log_msg("XU: TX %d bytes", len);
        }

        h[2] &= (uint16_t)~DSC_OWN;             /* give the buffer back */
        ub_write_words(ba, 4, h);

        if (++xu.txnext >= xu.trlen) xu.txnext = 0;
    }
}

/* Do we own enough consecutive descriptors from rxnext to hold need_bytes?
 * Returns how many to use, or 0 if not.
 *
 * Checking the WHOLE chain before writing any of it is deliberate. SIMH
 * copies segment by segment and, if it runs out of descriptors part-way,
 * throws the half-delivered frame away and counts it lost. Deciding up front
 * means a frame is either delivered completely or left untouched at the head
 * of the queue for the next pass - which is the entire point of the rewrite,
 * so it should not have a partial-delivery hole left in it. */
static int rx_owned_run(int need_bytes)
{
    uint32_t idx = xu.rxnext;
    int have = 0, n = 0;

    while (n < (int)xu.rrlen) {
        uint16_t h[4];
        ub_read_words(dsc_addr(xu.rdrb, xu.relen, idx), 4, h);
        if (!(h[2] & DSC_OWN)) break;
        have += h[0];
        n++;
        if (have >= need_bytes) return n;
        if (xu.mode & MODE_DRDC) break;         /* chaining disabled */
        if (++idx >= xu.rrlen) idx = 0;
    }
    return 0;
}

/*
 * Receive: hand queued frames to the guest, but ONLY into descriptors it has
 * actually given us, and only when enough of them are free to hold the whole
 * frame. This is the structural fix the rewrite is for. The old path popped
 * a frame off the queue and pushed it at the core unconditionally; if the
 * ring was full the microcode destroyed it at `pktin` with no counter, so a
 * slow guest silently lost traffic and nothing anywhere said so. Here an
 * un-owned descriptor simply ends the pass, the frame stays queued, and
 * xu_rxq_stall records that it happened.
 */
static void xu_process_receive(void)
{
    if (xu.state != STATE_RUNNING || xu.rrlen == 0) return;

    while (xu.rxq_count > 0) {
        rxframe_t *f = &xu.rxq[xu.rxq_tail];
        int len = f->len;
        int used = 0;
        int crc_len, nseg;

        /* Back-pressure must not become unbounded delay. A frame the guest
         * could not take for this long is worthless to every protocol above
         * it - the sender has retransmitted or given up - and a real NIC's
         * handful of buffers would have overwritten it long ago. Dropping it
         * here keeps the queue a shock absorber rather than a backlog. */
        if (now_ms() - f->queued_ms > XU_RXQ_MAX_AGE_MS) {
            rxq_pop();
            xu_rxq_stale++;
            continue;
        }

        /* 2.11BSD's if_de rejects undersized frames outright, so pad to the
         * Ethernet minimum before measuring - SIMH does the same, for the
         * same reason (an ARP request is only 42 bytes on the wire). */
        if (len < ETH_MIN_FRAME) {
            memset(f->buf + len, 0, (size_t)(ETH_MIN_FRAME - len));
            len = f->len = ETH_MIN_FRAME;
        }
        /* MLEN counts the 4-byte FCS a real DEUNA would have received, even
         * though the CRC itself is not transferred (see SIMH's long note on
         * this; the RSX and VMS drivers both assume it is included). */
        crc_len = len + 4;

        nseg = rx_owned_run(crc_len);
        if (nseg == 0) {
            xu_rxq_stall++;
            /* Tell the guest its receive buffers ran out - a real port sets
             * RCBI here, and 2.11BSD's deintr() uses it to re-hang buffers. */
            xu_set_events(P0_RCBI);
            break;
        }

        while (used < crc_len) {
            uint32_t ba = dsc_addr(xu.rdrb, xu.relen, xu.rxnext);
            uint16_t h[4];
            uint32_t segb;
            int slen, wlen;
            /* rx_owned_run() already proved these nseg descriptors hold the
             * whole frame, so this only bounds the loop against a guest that
             * rewrote a length field underneath us - and, more usefully,
             * guarantees end-of-frame is always marked on the last one. A
             * chain left with STF and no ENF would hang the driver waiting
             * for a frame that never finishes arriving. */
            int last = (--nseg <= 0);

            ub_read_words(ba, 4, h);
            slen = h[0];
            segb = dsc_segb(h);

            h[2] &= (uint16_t)~(RXR_FRAM | RXR_OFLO | RXR_CRC | DSC_STF | DSC_ENF);
            if (used == 0) h[2] |= DSC_STF;

            wlen = crc_len - used;
            if (wlen > slen) wlen = slen;
            /* never write the notional CRC bytes - they are counted in MLEN
             * but were never transferred by real hardware either */
            {
                int dlen = wlen;
                if (used + dlen > len) dlen = len - used;
                if (dlen > 0) ub_write(segb, dlen, f->buf + used);
            }
            used += wlen;

            h[3] = (uint16_t)((h[3] & (uint16_t)~RXR_MLEN) | (crc_len & RXR_MLEN));

            if (used >= crc_len || last || (xu.mode & MODE_DRDC)) {
                h[2] |= DSC_ENF;
                if (xu.mode & MODE_DRDC) h[3] |= RXR_NCHN;
                if (used < crc_len) {           /* should be unreachable */
                    h[2] |= DSC_ERRS;
                    h[3] |= RXR_BUFL;
                    xu.st.rlossi++;
                    log_msg("XU: receive chain too short for a %d-byte frame "
                            "- descriptor lengths changed under us?", crc_len);
                }

                xu.st.frecv++;
                xu.st.rbytes += (uint32_t)(len - 14);
                if (f->buf[0] & 1) { xu.st.mfrecv++; xu.st.mrbytes += (uint32_t)(len - 14); }

                xu_rx_frames++;
                xu_rx_bytes += (unsigned long long)len;
                xu_last_rx_ms = now_ms();
                xu_set_events(P0_RXI);
                {
                    static int nrx = 0;
                    if (nrx < 20) {
                        nrx++;
                        log_msg("XU: RX[%d] %d bytes  %02x:%02x:%02x:%02x:%02x:%02x"
                                " <- %02x:%02x:%02x:%02x:%02x:%02x  type %02x%02x"
                                "  -> desc %u",
                                nrx, len,
                                f->buf[0],f->buf[1],f->buf[2],f->buf[3],f->buf[4],f->buf[5],
                                f->buf[6],f->buf[7],f->buf[8],f->buf[9],f->buf[10],f->buf[11],
                                f->buf[12], f->buf[13], xu.rxnext);
                    }
                }
                if (xu_verbose) log_msg("XU: RX %d bytes (queue %d)", len, xu.rxq_count - 1);
                used = crc_len;                  /* done either way */
            }

            h[2] &= (uint16_t)~DSC_OWN;          /* give the buffer back */
            ub_write_words(ba, 4, h);

            if (++xu.rxnext >= xu.rrlen) xu.rxnext = 0;
        }

        rxq_pop();
        /* We just delivered, so whatever "no buffers" state the guest was in
         * no longer applies. */
        xu_clr_events(P0_RCBI);
    }
}

/* ------------------------------------------------------------------ *
 * PCB commands (the GETCMD function codes)
 * ------------------------------------------------------------------ */

static uint16_t xu_command(void)
{
    uint16_t pcb[4], udb[UDB_WORDS];
    uint32_t udbb;
    int fnc, i;

    ub_read_words(xu.pcbb, 4, pcb);

    log_msg("XU: GETCMD pcbb=0%o pcb=[0%o 0%o 0%o 0%o]",
            xu.pcbb, pcb[0], pcb[1], pcb[2], pcb[3]);

    if (pcb[0] & 0177400) {
        /* The PCB's function code is a byte; anything in the high half means
         * we are not looking at a PCB at all - almost always because pcbb
         * itself is wrong (GETPCBB never ran, or the memory window is
         * misaligned), not because the guest sent a bad command. Say which,
         * because the two have completely different fixes. */
        log_msg("XU: PCB at UNIBUS 0%o (phys 0%o) does not look like a PCB "
                "(word0=0%o, high byte must be zero). Reporting PCEI.",
                xu.pcbb, ub_phys(xu.pcbb), pcb[0]);
        {
            /* Dump a window around pcbb. A PCB is unmistakable once you see
             * one - a small function code then mostly zeroes - so if it is
             * sitting a few words either side of where we looked, this says
             * so immediately and says by how much. */
            int k;
            char line[256];
            int o = 0;
            uint32_t base = (xu.pcbb >= 32) ? xu.pcbb - 32 : 0;
            for (k = 0; k < 32; k++) {
                o += snprintf(line + o, sizeof(line) - (size_t)o, "%06o ",
                              ub_rw(base + (uint32_t)k * 2));
                if ((k & 7) == 7) {
                    log_msg("XU:   unibus[0%o] %s", base + (uint32_t)(k - 7) * 2, line);
                    o = 0;
                }
            }
        }
        return P0_PCEI;
    }
    fnc = pcb[0] & 0377;
    udbb = (uint32_t)pcb[1] + (((uint32_t)pcb[2] & 3u) << 16);

    switch (fnc) {

    case FC_NOOP:
        break;

    case FC_RDPA:                               /* default (ROM) address */
        ub_write(xu.pcbb + 2, 6, xu.rom_mac);
        break;

    case FC_RPA:                                /* current address */
        ub_write(xu.pcbb + 2, 6, xu.macs[0]);
        break;

    case FC_WPA:                                /* write current address */
        if (pcb[1] & 1) return P0_PCEI;
        ub_read(xu.pcbb + 2, 6, xu.macs[0]);
        memcpy(xu_mac, xu.macs[0], 6);
        xu.wpa_seen = 1;
        xu_save_filter();
        log_msg("XU: station address set to %02x:%02x:%02x:%02x:%02x:%02x "
                "by the guest (FC_WPA)",
                xu_mac[0], xu_mac[1], xu_mac[2], xu_mac[3], xu_mac[4], xu_mac[5]);
        break;

    case FC_RMAL: {                             /* read multicast list */
        /* DELIBERATE DEVIATION FROM SIMH: it writes back mtlen*3 bytes
         * (Map_WriteB(udbb, mtlen * 3, ...)), which is half an address
         * short per entry - almost certainly a typo for mtlen*6. Since
         * FC_RMAL is a read-back of what FC_WMAL stored, 6 is what makes
         * the pair consistent. */
        int mtlen = (pcb[2] & 0xff00) >> 8;
        if (mtlen > XU_FILTER_MAX - 2) mtlen = XU_FILTER_MAX - 2;
        for (i = 0; i < mtlen; i++)
            ub_write(udbb + (uint32_t)i * 6, 6, xu.macs[i + 2]);
        break;
    }

    case FC_WMAL: {                             /* write multicast list */
        int mtlen = (pcb[2] & 0xff00) >> 8;
        if (mtlen > XU_FILTER_MAX - 2) return P0_PCEI;
        memset(&xu.macs[2], 0, sizeof(xu.macs) - 2 * 6);
        for (i = 0; i < mtlen; i++)
            ub_read(udbb + (uint32_t)i * 6, 6, xu.macs[i + 2]);
        xu.mac_count = mtlen + 2;
        xu_save_filter();
        log_msg("XU: guest programmed %d multicast address%s", mtlen,
                mtlen == 1 ? "" : "es");
        for (i = 0; i < mtlen; i++)
            log_msg("XU:   mcast[%d] = %02x:%02x:%02x:%02x:%02x:%02x", i,
                    xu.macs[i+2][0], xu.macs[i+2][1], xu.macs[i+2][2],
                    xu.macs[i+2][3], xu.macs[i+2][4], xu.macs[i+2][5]);
        break;
    }

    case FC_RRF:                                /* read ring format */
        /* DELIBERATE DEVIATION FROM SIMH: it builds the answer in udb[] and
         * then writes pcb[] to the host instead (Map_WriteW(udbb, 12,
         * xu->var->pcb)), so the guest gets the command block back rather
         * than the ring format it asked for. */
        if ((pcb[1] & 1) || (pcb[2] & 0374)) return P0_PCEI;
        udb[0] = (uint16_t)(xu.tdrb & 0177776);
        udb[1] = (uint16_t)((xu.telen << 8) + ((xu.tdrb >> 16) & 3));
        udb[2] = (uint16_t)xu.trlen;
        udb[3] = (uint16_t)(xu.rdrb & 0177776);
        udb[4] = (uint16_t)((xu.relen << 8) + ((xu.rdrb >> 16) & 3));
        udb[5] = (uint16_t)xu.rrlen;
        ub_write_words(udbb, 6, udb);
        break;

    case FC_WRF:                                /* write ring format */
        if ((pcb[1] & 1) || (pcb[2] & 0374)) return P0_PCEI;
        if (xu.state == STATE_RUNNING) return P0_PCEI;
        ub_read_words(udbb, 6, udb);
        if ((udb[0] & 1) || (udb[1] & 0374) ||
            (udb[3] & 1) || (udb[4] & 0374) || (udb[5] < 2))
            return P0_PCEI;
        xu.tdrb  = (((uint32_t)udb[1] & 3u) << 16) + (udb[0] & 0177776);
        xu.telen = (udb[1] >> 8) & 0377;
        xu.trlen = udb[2];
        xu.rdrb  = (((uint32_t)udb[4] & 3u) << 16) + (udb[3] & 0177776);
        xu.relen = (udb[4] >> 8) & 0377;
        xu.rrlen = udb[5];
        xu.txnext = xu.rxnext = 0;
        log_msg("XU: rings set: tx %u entries of %u words at 0%o, "
                "rx %u entries of %u words at 0%o",
                xu.trlen, xu.telen, xu.tdrb, xu.rrlen, xu.relen, xu.rdrb);
        break;

    case FC_RDCTR:                              /* read (and clear) counters */
    case FC_RDCLCTR: {
        uint64_t now = now_ms();
        memset(udb, 0, sizeof(udb));
        xu.st.secs = (uint16_t)((now - xu.stats_epoch_ms) / 1000);
        udb[0]  = 68;                           /* udb length in bytes */
        udb[1]  = xu.st.secs;
        udb[2]  = (uint16_t)xu.st.frecv;        udb[3]  = (uint16_t)(xu.st.frecv >> 16);
        udb[4]  = (uint16_t)xu.st.mfrecv;       udb[5]  = (uint16_t)(xu.st.mfrecv >> 16);
        udb[7]  = (uint16_t)xu.st.frecve;
        udb[8]  = (uint16_t)xu.st.rbytes;       udb[9]  = (uint16_t)(xu.st.rbytes >> 16);
        udb[10] = (uint16_t)xu.st.mrbytes;      udb[11] = (uint16_t)(xu.st.mrbytes >> 16);
        udb[12] = xu.st.rlossi;
        udb[13] = xu.st.rlossl;
        udb[14] = (uint16_t)xu.st.ftrans;       udb[15] = (uint16_t)(xu.st.ftrans >> 16);
        udb[16] = (uint16_t)xu.st.mftrans;      udb[17] = (uint16_t)(xu.st.mftrans >> 16);
        udb[24] = (uint16_t)xu.st.tbytes;       udb[25] = (uint16_t)(xu.st.tbytes >> 16);
        udb[26] = (uint16_t)xu.st.mtbytes;      udb[27] = (uint16_t)(xu.st.mtbytes >> 16);
        udb[29] = xu.st.ftransa;
        udb[32] = xu.st.porterr;
        ub_write_words(udbb, 34, udb);
        if (fnc == FC_RDCLCTR) {
            memset(&xu.st, 0, sizeof(xu.st));
            xu.stats_epoch_ms = now;
        }
        break;
    }

    case FC_RMODE: {
        uint16_t v = xu.mode;
        ub_write_words(xu.pcbb + 2, 1, &v);
        break;
    }

    case FC_WMODE:
        xu.mode = pcb[1];
        xu.promiscuous   = (xu.mode & MODE_PROM) ? 1 : 0;
        xu.all_multicast = (xu.mode & MODE_ENAL) ? 1 : 0;
        xu_save_filter();
        log_msg("XU: mode = 0%o%s%s", xu.mode,
                xu.promiscuous ? " promiscuous" : "",
                xu.all_multicast ? " all-multicast" : "");
        break;

    case FC_RSTAT:
    case FC_RCSTAT: {
        uint16_t v;
        v = xu.stat;  ub_write_words(xu.pcbb + 2, 1, &v);
        v = 10;       ub_write_words(xu.pcbb + 4, 1, &v);
        v = 32;       ub_write_words(xu.pcbb + 6, 1, &v);
        if (fnc == FC_RCSTAT) xu.stat &= 0377;
        break;
    }

    case FC_RSID:                               /* read system ID (MOP) */
        memset(udb, 0, sizeof(udb));
        udb[11] = 0x260;                        /* type */
        udb[12] = 28;                           /* ccount */
        udb[13] = 7;                            /* code */
        udb[15] = 1;                            /* mvtype */
        udb[16] = 0x0303;
        udb[18] = 2;                            /* ftype */
        udb[19] = 0x0502;
        udb[20] = 0x0700;
        udb[21] = 0x0600;
        udb[22] = (uint16_t)(xu.macs[0][0] | (xu.macs[0][1] << 8));
        udb[23] = (uint16_t)(xu.macs[0][2] | (xu.macs[0][3] << 8));
        udb[24] = (uint16_t)(xu.macs[0][4] | (xu.macs[0][5] << 8));
        udb[25] = 0x64;
        udb[26] = (11 << 8) + 1;
        ub_write_words(udbb, 26, udb);
        break;

    case FC_WSID:
        break;                                  /* accepted and ignored */

    case FC_RLSA: {
        static const uint8_t mcast_load_server[6] = { 0xAB, 0x00, 0x00, 0x01, 0x00, 0x00 };
        static const uint8_t zero[6] = { 0, 0, 0, 0, 0, 0 };
        if (memcmp(xu.load_server, zero, 6) == 0)
            ub_write(xu.pcbb + 2, 6, mcast_load_server);
        else
            ub_write(xu.pcbb + 2, 6, xu.load_server);
        break;
    }

    case FC_WLSA:
        ub_read(xu.pcbb + 2, 6, xu.load_server);
        break;

    default:
        log_msg("XU: unimplemented PCB function 0%o - reporting PCEI", fnc);
        return P0_PCEI;
    }

    return P0_DNI;
}

/* ------------------------------------------------------------------ *
 * Port commands (PCSR0 bits 3:0)
 * ------------------------------------------------------------------ */

static void xu_port_reset(void)
{
    xu.pcbb = 0;
    xu.mode = 0;
    xu.stat = 0;
    xu.tdrb = xu.telen = xu.trlen = xu.txnext = 0;
    xu.rdrb = xu.relen = xu.rrlen = xu.rxnext = 0;
    xu.rxq_head = xu.rxq_tail = xu.rxq_count = 0;
    xu.txoff = xu.txgiant = xu.txrunt = 0;
    memset(xu.load_server, 0, sizeof(xu.load_server));
    memset(&xu.st, 0, sizeof(xu.st));
    xu.stats_epoch_ms = now_ms();
    filter_reset();

    /* A reset leaves DNI SET, not cleared - this is load-bearing. 2.11BSD's
     * deinit() writes PCSR0_RSET and then spins in dewait() until DNI comes
     * back, so a port that reset itself to "no events pending" would hang
     * `ifconfig de0 up` outright. SIMH's xu_sw_reset() ends with
     * pcsr0 = PCSR0_DNI | PCSR0_INTR for exactly this reason (INTR is not
     * ours to set - xusoft derives it from the event bits).
     *
     * Note the guest's own RSET write also registers a NOOP port command and
     * clears DNI on its way through xusoft's decode, so the reset must be
     * serviced BEFORE the command - which is the order xu_thread() uses -
     * and NOOP must not set DNI, which is why it is the one command that
     * deliberately does not. */
    xu_clr_events(P0_SERI | P0_PCEI | P0_RXI | P0_TXI | P0_RCBI | P0_USCI);
    xu_set_events(P0_DNI);
    xu_set_state(STATE_READY);
}

static const char *port_cmd_name(int c)
{
    switch (c) {
    case CMD_NOOP:     return "NOOP";
    case CMD_GETPCBB:  return "GETPCBB";
    case CMD_GETCMD:   return "GETCMD";
    case CMD_SELFTEST: return "SELFTEST";
    case CMD_START:    return "START";
    case CMD_BOOT:     return "BOOT";
    case CMD_PDMD:     return "PDMD";
    case CMD_HALT:     return "HALT";
    case CMD_STOP:     return "STOP";
    default:           return "reserved";
    }
}

static void xu_port_command(uint16_t pcsr0)
{
    int cmd = pcsr0 & P0_PCMD;

    /* Re-read the UNIBUS map before acting. Port commands are exactly when
     * the guest has been setting the map up (init, ring format, start), and
     * they are rare enough that ~32 AXI reads costs nothing here. */
    ubm_refresh();

    /* One line per port command. There are only a handful per ifconfig, and
     * without them the guest<->port handshake is completely invisible - which
     * is exactly the position the old design's bring-up kept ending up in. */
    log_msg("XU: port command %s (0%o), pcsr0=0%o state=%d, ubm %s",
            port_cmd_name(cmd), cmd, pcsr0, xu.state,
            xu.ubm_enabled ? "on" : "off");

    switch (cmd) {

    case CMD_PDMD: {                            /* polling demand */
        unsigned long before = xu_tx_frames;
        xu_process_transmit();
        if (xu_tx_frames == before) {
            /* The guest rang the doorbell and we found nothing to send. That
             * means the two of us disagree about the transmit ring, which no
             * counter can show - so dump it. Rate-limited: the guest may
             * poll every second forever in this state. */
            static uint64_t last_dump_ms = 0;
            uint64_t nowms = now_ms();
            if (nowms - last_dump_ms >= 5000) {
                uint32_t k;
                last_dump_ms = nowms;
                log_msg("XU: PDMD with nothing to send - tx ring base 0%o, "
                        "%u entries of %u words, txnext=%u:",
                        xu.tdrb, xu.trlen, xu.telen, xu.txnext);
                for (k = 0; k < xu.trlen && k < 8; k++) {
                    uint32_t ba = dsc_addr(xu.tdrb, xu.telen, k);
                    uint16_t h[4];
                    ub_read_words(ba, 4, h);
                    log_msg("XU:   tx[%u] @0%o (phys 0%o) = %06o %06o %06o %06o%s",
                            k, ba, ub_phys(ba), h[0], h[1], h[2], h[3],
                            (h[2] & DSC_OWN) ? "  <- OWNED" : "");
                }
            }
        }
        xu_set_events(P0_DNI);
        break;
    }

    case CMD_GETCMD:
        xu_set_events(xu_command());
        xu_set_events(P0_DNI);
        break;

    case CMD_GETPCBB:
        xu.pcbb = (((uint32_t)xu.regs[XU_REG_PCSR3] & 3u) << 16)
                | ((uint32_t)xu.regs[XU_REG_PCSR2] & 0xffffu);
        log_msg("XU: GETPCBB -> pcbb = 0%o (pcsr2=0%o pcsr3=0%o) -> phys 0%o "
                "[ubm %s, entry %u = 0%o]", xu.pcbb,
                xu.regs[XU_REG_PCSR2] & 0xffff, xu.regs[XU_REG_PCSR3] & 3,
                ub_phys(xu.pcbb), xu.ubm_enabled ? "on" : "off",
                (xu.pcbb >> 13) & (UBM_ENTRIES - 1),
                xu.ubm[(xu.pcbb >> 13) & (UBM_ENTRIES - 1)]);
        xu_set_events(P0_DNI);
        break;

    case CMD_SELFTEST:
        /* A real port takes up to 15 seconds over this. Nothing here can
         * fail, so report success at once - same simplification SIMH makes,
         * and the same one the microcode effectively made. */
        xu_clr_events(P0_USCI);
        xu_set_events(P0_DNI);
        xu_set_state(STATE_READY);
        break;

    case CMD_START:
        if (xu.state == STATE_READY) {
            /* Re-derive the ring cursors from scratch rather than trusting
             * whatever this process last had them at. That is what makes a
             * daemon restart under a live guest safe: the old design could
             * lose an in-flight run across a restart and leave the port's
             * cursor one slot out of step with the driver's forever, which
             * presented as losing exactly every Nth frame at any traffic
             * rate (see docs/xu-networking-plan.md's "1-in-6 receive loss"). */
            xu.txnext = xu.rxnext = 0;
            xu_set_state(STATE_RUNNING);
            xu_set_events(P0_DNI);
            log_msg("XU: port RUNNING (station %02x:%02x:%02x:%02x:%02x:%02x)",
                    xu.macs[0][0], xu.macs[0][1], xu.macs[0][2],
                    xu.macs[0][3], xu.macs[0][4], xu.macs[0][5]);
        } else {
            xu_set_events(P0_PCEI);
        }
        break;

    case CMD_HALT:
        if (xu.state == STATE_READY || xu.state == STATE_RUNNING) {
            xu_set_state(STATE_HALT);
            xu_set_events(P0_DNI);
        } else {
            xu_set_events(P0_PCEI);
        }
        break;

    case CMD_STOP:
        if (xu.state == STATE_RUNNING) {
            xu_set_state(STATE_READY);
            xu_set_events(P0_DNI);
        } else {
            xu_set_events(P0_PCEI);
        }
        break;

    case CMD_BOOT:
        log_msg("XU: BOOT command not implemented");
        xu_set_events(P0_PCEI);
        break;

    case CMD_NOOP:
        /* NOOP deliberately does NOT set DNI */
        break;

    default:
        /* reserved commands are a no-op that still sets DNI */
        xu_set_events(P0_DNI);
        break;
    }
}

/* ------------------------------------------------------------------ *
 * tap device
 * ------------------------------------------------------------------ */

static int open_tap(const char *ifname)
{
    int fd = open("/dev/net/tun", O_RDWR);
    struct ifreq ifr;

    if (fd < 0) {
        log_msg("XU: open /dev/net/tun failed: %s", strerror(errno));
        return -1;
    }

    memset(&ifr, 0, sizeof(ifr));
    ifr.ifr_flags = IFF_TAP | IFF_NO_PI;
    strncpy(ifr.ifr_name, ifname, IFNAMSIZ - 1);

    if (ioctl(fd, TUNSETIFF, &ifr) < 0) {
        log_msg("XU: TUNSETIFF %s failed: %s", ifname, strerror(errno));
        close(fd);
        return -1;
    }

    /* Without this, every system() call in setup_bridge() below forks a
     * child that INHERITS this fd. udhcpc's "-b" backgrounds itself, so that
     * child ends up permanently holding tap0 open - confirmed on real
     * hardware: a restarted daemon's open_tap() then fails with "Device or
     * resource busy" against a tap0 kept alive only by a leaked udhcpc. */
    if (fcntl(fd, F_SETFD, FD_CLOEXEC) < 0)
        log_msg("XU: warning: fcntl(FD_CLOEXEC) on tap fd failed: %s", strerror(errno));

    if (fcntl(fd, F_SETFL, fcntl(fd, F_GETFL, 0) | O_NONBLOCK) < 0)
        log_msg("XU: warning: fcntl(O_NONBLOCK) on tap fd failed: %s", strerror(errno));

    log_msg("XU: opened tap device %s (fd %d, non-blocking)", ifname, fd);
    return fd;
}

/* Best-effort: bring the tap up and join it to br0 alongside eth0. Carried
 * over unchanged from the previous daemon, including the two fixes its
 * comments record. */
static void setup_bridge(const char *ifname)
{
    char cmd[256];
    int rc;

    snprintf(cmd, sizeof(cmd), "ip link set %s up", ifname);
    rc = system(cmd); (void)rc;

    if (system("brctl show br0 >/dev/null 2>&1") != 0) {
        /* Moving eth0 into the bridge drops whatever DHCP lease the boot-time
         * network scripts obtained on it (br0 is the interface that should
         * carry the IP from here on) - re-acquire one explicitly on br0, or
         * the board goes silently unreachable over IPv4 the moment this
         * daemon starts at boot. See memory [[xu-ethernet-bridge]]. */
        log_msg("XU: creating br0 and moving eth0 into it");
        rc = system("pkill -f 'udhcpc.*-i eth0' 2>/dev/null");
        /* Killing udhcpc does NOT remove the address it already assigned to
         * eth0. Without this flush, eth0 keeps its old IP alongside br0's
         * new one - two local interfaces answering for the same address,
         * which reliably breaks return-path routing (confirmed on hardware:
         * intermittent one-way SSH once both interfaces held it). */
        rc = system("ip addr flush dev eth0");
        rc = system("brctl addbr br0");
        rc = system("ip link set eth0 down");
        rc = system("brctl addif br0 eth0");
        rc = system("ip link set eth0 up");
        rc = system("ip link set br0 up");
        rc = system("udhcpc -i br0 -b >/dev/null 2>&1");
        (void)rc;
        log_msg("XU: requested a fresh DHCP lease on br0");
    } else {
        log_msg("XU: br0 already exists - not rebuilding");
    }

    snprintf(cmd, sizeof(cmd), "brctl addif br0 %s 2>/dev/null", ifname);
    rc = system(cmd); (void)rc;
}

static void drain_tap(void)
{
    uint8_t buf[ETH_MAX_FRAME];

    for (;;) {
        ssize_t n = read(xu.tapfd, buf, sizeof(buf));
        if (n < 0) {
            if (errno == EINTR) continue;
            if (errno == EAGAIN || errno == EWOULDBLOCK) break;
            log_msg("XU: read(tap) failed: %s", strerror(errno));
            break;
        }
        if (n < 1) break;
        if (!xu_filter(buf, (int)n) && !xu_filter_off) continue;
        rxq_push(buf, (int)n);
    }
}

/* ------------------------------------------------------------------ *
 * Setup and the event loop
 * ------------------------------------------------------------------ */

int xu_setup(const char *ifname)
{
    char uiodev[64];
    int memfd;

    memset(&xu, 0, sizeof(xu));
    xu.uiofd = xu.tapfd = xu.timerfd = -1;
    snprintf(xu.ifname, sizeof(xu.ifname), "%s", ifname ? ifname : "tap0");
    memcpy(xu.rom_mac, xu_mac, 6);
    filter_reset();
    xu.state = STATE_READY;
    xu.stats_epoch_ms = now_ms();

    if (find_uio(XU_PHYS_BASE, XU_UIO_NAME, uiodev, sizeof(uiodev)) < 0) {
        log_msg("XU: no UIO device found (phys 0x%lx) - disabled this run "
                "(is this a have_xu_soft=0 bitstream?)", XU_PHYS_BASE);
        return -1;
    }
    log_msg("XU: using %s", uiodev);

    xu.uiofd = open(uiodev, O_RDWR);
    if (xu.uiofd < 0) {
        log_msg("XU: open %s: %s", uiodev, strerror(errno));
        return -1;
    }
    xu.regs = mmap(NULL, XU_MAP_SIZE, PROT_READ | PROT_WRITE, MAP_SHARED, xu.uiofd, 0);
    if (xu.regs == MAP_FAILED) {
        log_msg("XU: mmap registers: %s", strerror(errno));
        close(xu.uiofd); xu.uiofd = -1;
        return -1;
    }

    /* The guest's own memory. See the file header for why this is Device
     * memory and what that forbids. */
    memfd = open("/dev/mem", O_RDWR | O_SYNC);
    if (memfd < 0) {
        log_msg("XU: open /dev/mem: %s - cannot reach PDP-11 memory", strerror(errno));
        return -1;
    }
    xu.mem8 = mmap(NULL, PDP_MEM_SIZE, PROT_READ | PROT_WRITE, MAP_SHARED,
                   memfd, (off_t)PDP_MEM_BASE);
    close(memfd);
    if (xu.mem8 == MAP_FAILED) {
        log_msg("XU: mmap PDP-11 memory at 0x%lx: %s", PDP_MEM_BASE, strerror(errno));
        return -1;
    }
    xu.mem16 = (volatile uint16_t *)xu.mem8;
    log_msg("XU: mapped %u KB of PDP-11 memory at 0x%lx -> %p",
            PDP_MEM_SIZE / 1024, PDP_MEM_BASE, (void *)xu.mem8);
    /* Dump the guest's low core - addresses 0..17 are the trap vectors, so on
     * a booted machine these read as plausible PDP-11 addresses and PSWs, and
     * on a misaligned or wrong mapping they read as zeroes or noise. One line,
     * once, and it settles "is the window actually showing guest memory?"
     * without any guesswork later. */
    log_msg("XU: guest low core (physical): %06o %06o %06o %06o %06o %06o %06o %06o",
            pdp_rw(0), pdp_rw(2), pdp_rw(4), pdp_rw(6),
            pdp_rw(010), pdp_rw(012), pdp_rw(014), pdp_rw(016));

    xu.tapfd = open_tap(xu.ifname);
    if (xu.tapfd < 0) return -1;
    setup_bridge(xu.ifname);

    xu.timerfd = timerfd_create(CLOCK_MONOTONIC, TFD_NONBLOCK);
    if (xu.timerfd < 0) {
        log_msg("XU: timerfd_create: %s", strerror(errno));
        return -1;
    }
    xu_stop_evfd = eventfd(0, EFD_NONBLOCK);

    xu.present = 1;
    xu.hb_last = xu.regs[XU_REG_HEARTBEAT];
    xu.hb_change_ms = now_ms();
    xu.hb_alive = 1;
    log_msg("XU: software DEUNA ready - heartbeat 0x%08x, PCSR0 0%o",
            xu.regs[XU_REG_HEARTBEAT], xu.regs[XU_REG_PCSR0]);
    return 0;
}

/* Re-arm the tick: 1 ms while the port is running, 10 ms otherwise. Cheap
 * either way - a wakeup plus one or two descriptor reads, against the ~2000
 * full AXI round-trips per second the old design needed just to idle.
 *
 * The tick covers two things the interrupt cannot: a transmit the guest
 * queued without ringing PDMD, and retrying a receive that stalled on a full
 * ring. It is also the reason a misrouted interrupt degrades instead of
 * failing - if the device tree's `interrupts` cell for xu_uio is wrong (the
 * one gotcha every AXI bridge in this project has hit), the port still works,
 * just with up to a tick of latency on each port command. 10 ms rather than
 * something lazier for the idle case specifically so that still leaves margin
 * inside 2.11BSD's dewait() while the driver is bringing the interface up. */
static void arm_timer(void)
{
    struct itimerspec its;
    long ns = (xu.state == STATE_RUNNING) ? 1000000L : 10000000L;

    its.it_interval.tv_sec = 0;
    its.it_interval.tv_nsec = ns;
    its.it_value.tv_sec = 0;
    its.it_value.tv_nsec = ns;
    timerfd_settime(xu.timerfd, 0, &its, NULL);
}

void *xu_thread(void *arg)
{
    int last_state = -1;
    int reset_pending = 0;
    (void)arg;

    if (!xu.present) return NULL;

    log_msg("XU: serving the DEUNA port: station %02x:%02x:%02x:%02x:%02x:%02x, tap=%s",
            xu_mac[0], xu_mac[1], xu_mac[2], xu_mac[3], xu_mac[4], xu_mac[5], xu.ifname);

    /* If the PL says the port was RUNNING, a previous instance of this daemon
     * was serving a live guest and we have just inherited its hardware with
     * none of its software state: no ring addresses, no station address, and
     * an empty multicast list. The guest has no way to discover that - it
     * keeps ringing PDMD into a port that can no longer find its rings, and
     * every group it had joined is silently filtered out. Observed exactly
     * that here: DECnet hellos to AB-00-00-03/04-00-00 dropped because the
     * list they were on died with the previous process.
     *
     * A real DEUNA has a way to say this: drop to READY and raise USCI, the
     * Unsolicited State Change Interrupt, which is precisely "my state changed
     * without you asking, re-initialise me". Both 2.11BSD's and RSX's drivers
     * re-run their init on it. So say it, rather than sitting mute. */
    {
        int plstate = (int)(xu.regs[XU_REG_PCSR1] & 0xf);
        if (plstate == STATE_RUNNING) {
            int restored;
            log_msg("XU: port was RUNNING but this daemon has no state for it "
                    "(restarted under a live guest) - dropping to READY and "
                    "raising USCI so the driver re-initialises");
            xu_port_reset();
            /* Put the filter back AFTER the reset wiped it. The driver's
             * USCI re-init restores the rings, the station address and the
             * mode, but not the multicast list - so without this the guest
             * transmits happily and hears nothing addressed to a group. */
            restored = xu_load_filter();
            if (restored) {
                int i;
                log_msg("XU: restored the programmed filter from %s: station "
                        "%02x:%02x:%02x:%02x:%02x:%02x, mode 0%o, %d multicast",
                        XU_FILTER_PATH,
                        xu.macs[0][0], xu.macs[0][1], xu.macs[0][2],
                        xu.macs[0][3], xu.macs[0][4], xu.macs[0][5],
                        xu.mode, xu.mac_count - 2);
                for (i = 2; i < xu.mac_count && i < XU_FILTER_MAX; i++)
                    log_msg("XU:   mcast[%d] = %02x:%02x:%02x:%02x:%02x:%02x", i - 2,
                            xu.macs[i][0], xu.macs[i][1], xu.macs[i][2],
                            xu.macs[i][3], xu.macs[i][4], xu.macs[i][5]);
            }
            xu_set_events(P0_USCI);
            xu_flush_events();
        }
    }

    arm_timer();

    for (;;) {
        struct pollfd pfd[4];
        int nfd = 0, uio_i, tap_i, tmr_i, stop_i;
        uint32_t status;

        if (xu_stopping) break;

        /* Arm the UIO interrupt. uio_pdrv_genirq masks the interrupt in its
         * handler; write(1) unmasks it. Same idiom as serve_bus(). */
        {
            uint32_t one = 1;
            if (write(xu.uiofd, &one, sizeof(one)) < 0)
                log_msg("XU: write(uio, enable) failed: %s", strerror(errno));
        }

        uio_i = nfd; pfd[nfd].fd = xu.uiofd;   pfd[nfd].events = POLLIN; pfd[nfd++].revents = 0;
        tap_i = nfd; pfd[nfd].fd = xu.tapfd;   pfd[nfd].events = POLLIN; pfd[nfd++].revents = 0;
        tmr_i = nfd; pfd[nfd].fd = xu.timerfd; pfd[nfd].events = POLLIN; pfd[nfd++].revents = 0;
        stop_i = -1;
        if (xu_stop_evfd >= 0) {
            stop_i = nfd; pfd[nfd].fd = xu_stop_evfd; pfd[nfd].events = POLLIN; pfd[nfd++].revents = 0;
        }

        if (poll(pfd, (nfds_t)nfd, 1000) < 0) {
            if (errno == EINTR) continue;
            log_msg("XU: poll failed: %s", strerror(errno));
            break;
        }
        if (xu_stopping) break;
        if (stop_i >= 0 && (pfd[stop_i].revents & POLLIN)) break;

        if (pfd[uio_i].revents & POLLIN) {
            uint32_t cnt;
            ssize_t r = read(xu.uiofd, &cnt, sizeof(cnt));
            if (r < 0 && errno != EINTR && errno != EAGAIN)
                log_msg("XU: read(uio) failed: %s", strerror(errno));
        }
        if (pfd[tmr_i].revents & POLLIN) {
            uint64_t ticks;
            uint32_t hb;
            ssize_t r = read(xu.timerfd, &ticks, sizeof(ticks));
            (void)r;

            if (now_ms() - xu.ubm_read_ms > UBM_REFRESH_MS)
                ubm_refresh();

            hb = xu.regs[XU_REG_HEARTBEAT];
            if (hb != xu.hb_last) {
                xu.hb_last = hb;
                xu.hb_change_ms = now_ms();
                if (!xu.hb_alive) {
                    xu.hb_alive = 1;
                    log_msg("XU: PDP-11 clock domain alive again (heartbeat 0x%08x)", hb);
                }
            } else if (xu.hb_alive && xu.hb_change_ms &&
                       now_ms() - xu.hb_change_ms > 5000) {
                xu.hb_alive = 0;
                log_msg("XU: heartbeat STALLED at 0x%08x for >5s - the PDP-11 "
                        "clock domain appears wedged or held in reset", hb);
            }
        }
        if (pfd[tap_i].revents & POLLIN)
            drain_tap();

        /* ---- service the port ---- */

        status = xu.regs[XU_REG_STATUS];

        if (status & XU_ST_RESETSEEN) {
            /* A unibus INIT wiped every PCSR, so all of our port state is
             * stale. xusoft latches this in the AXI clock domain precisely
             * because the register values themselves just quietly go to zero
             * and give no sign it happened.
             *
             * The ack is refused while reset is still ASSERTED (xusoft
             * re-latches the sticky bit every cycle reset is high), so this
             * branch repeats for as long as the reset line is held - which
             * pulse_reset() does for milliseconds. Log the edge, not every
             * pass, or a single reset fills the log. */
            if (!reset_pending) {
                log_msg("XU: unibus reset seen - reinitialising the port");
                reset_pending = 1;
            }
            xu.regs[XU_REG_RESET_ACK] = 0;
            xu_port_reset();
            status = xu.regs[XU_REG_STATUS];
        } else {
            reset_pending = 0;
        }

        if (status & XU_ST_RSET) {
            xu_port_reset();
            xu_cmd(XU_OP_CLR_FLAGS, 2);         /* clear rset */
            xu_settle(XU_ST_RSET);
        }

        if (status & XU_ST_PCMW) {
            uint16_t pcsr0 = (uint16_t)xu.regs[XU_REG_PCSR0];
            xu_port_command(pcsr0);
            xu_cmd(XU_OP_CLR_FLAGS, 1);         /* clear pcmw */
            xu_settle(XU_ST_PCMW);
        }

        /* Always poll the transmit ring and try to drain the receive queue,
         * whatever woke us: the guest can queue a transmit without ringing
         * PDMD, and a receive that stalled on a full ring has to be retried
         * once the guest hands descriptors back. */
        xu_process_transmit();
        xu_process_receive();

        xu_flush_events();

        if (xu.state != last_state) { arm_timer(); last_state = xu.state; }
    }

    log_msg("XU: serving thread exiting");
    return NULL;
}

/* ------------------------------------------------------------------ *
 * Reporting
 * ------------------------------------------------------------------ */

/* The XU-specific half of the web panel's JSON. Kept here rather than in
 * pdp11-hostd.c because it is all port state - the address the guest
 * programmed, the groups it joined, and what the filter is doing with them.
 * Those are exactly the things that were invisible during bring-up: a panel
 * that had shown "station address: ROM default" and "groups joined: none"
 * would have made the lost-multicast-list failure obvious at a glance
 * instead of taking an evening. */
size_t xu_panel_json(char *b, size_t n)
{
    size_t o = 0;
    int i;

    o += (size_t)snprintf(b + o, n - o,
        "\"wpa\":%s,\"mode\":%u,\"promisc\":%s,\"allmulti\":%s,\"groups\":[",
        xu.wpa_seen ? "true" : "false", xu.mode,
        xu.promiscuous ? "true" : "false",
        xu.all_multicast ? "true" : "false");

    for (i = 2; i < xu.mac_count && i < XU_FILTER_MAX && o < n - 32; i++)
        o += (size_t)snprintf(b + o, n - o,
            "%s\"%02x:%02x:%02x:%02x:%02x:%02x\"", i > 2 ? "," : "",
            xu.macs[i][0], xu.macs[i][1], xu.macs[i][2],
            xu.macs[i][3], xu.macs[i][4], xu.macs[i][5]);

    o += (size_t)snprintf(b + o, n - o,
        "],\"filter\":{\"uni\":%lu,\"bcast\":%lu,\"mcast\":%lu,"
        "\"drop_uni\":%lu,\"drop_bcast\":%lu,\"drop_mcast\":%lu,"
        "\"narrow\":%s}",
        xu_flt_uni, xu_flt_bcast, xu_flt_mcast,
        xu_drop_uni, xu_drop_bcast, xu_drop_mcast,
        xu_narrow_bcast ? "true" : "false");
    return o;
}

size_t xu_status_json(char *b, size_t n)
{
    uint32_t hb = 0, status = 0, pcsr0 = 0, pcsr1 = 0;

    if (xu.present && xu.regs) {
        hb     = xu.regs[XU_REG_HEARTBEAT];
        status = xu.regs[XU_REG_STATUS];
        pcsr0  = xu.regs[XU_REG_PCSR0];
        pcsr1  = xu.regs[XU_REG_PCSR1];
    }

    return (size_t)snprintf(b, n,
        "\"present\":%s,\"if\":\"%s\","
        "\"mac\":\"%02x:%02x:%02x:%02x:%02x:%02x\",\"wpa\":%s,"
        "\"state\":%d,\"mode\":%u,\"promisc\":%s,\"macs\":%d,"
        "\"hb\":%u,\"pcsr0\":%u,\"pcsr1\":%u,"
        "\"guest_writes\":%u,\"cmd_overrun\":%u,"
        "\"tx_ring\":{\"base\":%u,\"len\":%u,\"next\":%u},"
        "\"rx_ring\":{\"base\":%u,\"len\":%u,\"next\":%u},"
        "\"tx_frames\":%lu,\"tx_bytes\":%llu,"
        "\"rx_frames\":%lu,\"rx_bytes\":%llu,"
        "\"rxq\":{\"depth\":%d,\"max\":%lu,\"stall\":%lu,\"drop\":%lu,\"stale\":%lu},"
        "\"filter\":{\"uni\":%lu,\"bcast\":%lu,\"mcast\":%lu,"
        "\"drop_uni\":%lu,\"drop_mcast\":%lu,\"drop_bcast\":%lu,"
        "\"narrow_bcast\":%s},"
        "\"tx_drop\":%lu",
        xu.present ? "true" : "false", xu.ifname,
        xu_mac[0], xu_mac[1], xu_mac[2], xu_mac[3], xu_mac[4], xu_mac[5],
        xu.wpa_seen ? "true" : "false",
        xu.state, xu.mode, xu.promiscuous ? "true" : "false", xu.mac_count,
        hb, pcsr0, pcsr1,
        (status >> 8) & 0xff, (status >> 16) & 0xff,
        xu.tdrb, xu.trlen, xu.txnext,
        xu.rdrb, xu.rrlen, xu.rxnext,
        xu_tx_frames, (unsigned long long)xu_tx_bytes,
        xu_rx_frames, (unsigned long long)xu_rx_bytes,
        xu.rxq_count, xu_rxq_depth_max, xu_rxq_stall, xu_rxq_drop, xu_rxq_stale,
        xu_flt_uni, xu_flt_bcast, xu_flt_mcast, xu_drop_uni, xu_drop_mcast,
        xu_drop_bcast, xu_narrow_bcast ? "true" : "false",
        xu_tx_drop);
}
