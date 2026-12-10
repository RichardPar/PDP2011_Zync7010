/*
 * mscp.c - a software MSCP disk controller for the PDP-11, on the Zynq PS.
 *
 * The guest sees a UDA50-compatible UQSSP port at o"772150" (IP, SA), BR5,
 * with the vector it programs in init step 1. mscp.vhd implements only those
 * two registers and the interrupt; this file is the controller: the four-step
 * initialisation handshake, the command and response rings in the guest's
 * communications area, the MSCP command set, and block I/O on the DU0..DU3
 * image files pdp11-hostd manages (/load?unit=du0&path=..., diskd.conf).
 *
 * As with the software DEUNA (xu_deuna.c), PDP-11 memory is PS DDR, so the
 * comm area, the packets and every transfer buffer are reached with ordinary
 * loads and stores through a /dev/mem window. Addresses the guest gives us
 * are UNIBUS addresses and go through the UNIBUS map (11/70, MMR3<5>), read
 * on demand through mscp.vhd's own tap on mmu.vhd.
 *
 * Commands are executed synchronously, one at a time, in ring order: a
 * command is fetched, its I/O done, its end packet posted, then the next.
 * That removes SIMH's per-unit packet queues, ABORT has nothing to abort,
 * and GET COMMAND STATUS always reports no command in progress - all legal
 * MSCP, since a controller may complete commands as fast as it likes.
 *
 * WHERE THE PROTOCOL COMES FROM
 *
 * The port protocol (init steps, ring and descriptor handling, credits) and
 * the MSCP command semantics are derived from SIMH's pdp11_rq.c (open-simh)
 * by Robert M Supnik, with the field layouts from pdp11_mscp.h and
 * pdp11_uqssp.h - the same "derive, don't re-invent" approach that made the
 * software DEUNA work first time. Original copyright, retained:
 *
 *   Copyright (c) 2002-2013, Robert M Supnik
 *   Derived from work by Stephen F. Shirron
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
 *   IN NO EVENT SHALL ROBERT M SUPNIK BE LIABLE FOR ANY CLAIM, DAMAGES OR
 *   OTHER LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE,
 *   ARISING FROM, OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR
 *   OTHER DEALINGS IN THE SOFTWARE.
 *
 *   Except as contained in this notice, the name of Robert M Supnik shall
 *   not be used in advertising or otherwise to promote the sale, use or
 *   other dealings in this Software without prior written authorization
 *   from Robert M Supnik.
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
#include <strings.h>
#include <sys/mman.h>
#include <sys/timerfd.h>
#include <time.h>
#include <sys/eventfd.h>

#include "pdpmem.h"
#include "mscp.h"

/* provided by pdp11-hostd.c */
void     log_msg(const char *fmt, ...);
uint64_t now_ms(void);
int      find_uio(uint32_t phys, const char *name, char *devpath, size_t n);

/* ------------------------------------------------------------------ *
 * mscp.vhd register interface
 * ------------------------------------------------------------------ */

#define MSCP_PHYS_BASE   0x43040000UL
#define MSCP_UIO_NAME    "pdp11mscp"
#define MSCP_MAP_SIZE    0x10000

#define R_SA       0
#define R_SAW      1
#define R_COUNTS   2
#define R_STATUS   3
#define R_CMD      4
#define R_HB       5
#define R_UBM      6
#define R_VEC      7

#define HOP_SET_SA      1u
#define HOP_CLR_IRQ     2u
#define HOP_INT_REQ     3u
#define HOP_SET_VEC     4u
#define HOP_SET_UBM     5u
#define HOP_INT_CANCEL  6u

#define HS_IRQ      0x01u
#define HS_INTPEND  0x02u
#define HS_BUSY     0x08u

/* PDP_MEM_SIZE and the two guest-memory windows: see pdpmem.h */

#ifdef MSCP_TEST
uint32_t mscp_test_rd(int r);
void     mscp_test_wr(int r, uint32_t v);
#define RD(r)    mscp_test_rd(r)
#define WR(r, v) mscp_test_wr((r), (v))
#else
#define RD(r)    (m.regs[(r)])
#define WR(r, v) (m.regs[(r)] = (v))
#endif

/* ------------------------------------------------------------------ *
 * UQSSP / MSCP definitions (from SIMH pdp11_uqssp.h / pdp11_mscp.h)
 * ------------------------------------------------------------------ */

#define SA_ER           0x8000
#define SA_S4           0x4000
#define SA_S3           0x2000
#define SA_S2           0x1000
#define SA_S1           0x0800
#define SA_S1C_DI       0x0100
#define SA_S1C_MP       0x0040
#define SA_S1H_VL       0x8000
#define SA_S1H_WR       0x4000
#define SA_S1H_IE       0x0080
#define SA_S1H_VEC      0x007F
#define SA_S1H_CQ(x)    (1u << (((x) >> 11) & 7))
#define SA_S1H_RQ(x)    (1u << (((x) >> 8) & 7))
#define SA_S2C_EC(x)    (((x) >> 8) & 0xFF)
#define SA_S2H_CLO      0xFFFE
#define SA_S2H_PI       0x0001
#define SA_S3C_EC(x)    ((x) & 0xFF)
#define SA_S3H_PP       0x8000
#define SA_S3H_CHI      0x7FFF
#define SA_S4C_V_MOD    4
#define SA_S4H_LF       0x0002
#define SA_S4H_GO       0x0001

#define PE_PRE          1
#define PE_PWE          2
#define PE_QRE          6
#define PE_QWE          7
#define PE_ICI          14
#define PE_PIE          20
#define PE_PPF          21

#define SA_COMM_QQ      (-8)
#define SA_COMM_CI      (-4)
#define SA_COMM_RI      (-2)

#define UQ_DESC_OWN     0x80000000u
#define UQ_DESC_F       0x40000000u
#define UQ_ADDR         0x003FFFFEu
#define UQ_HLNT         0
#define UQ_HCTC         1
#define UQ_TYP_SEQ      0
#define UQ_TYP_DAT      1
#define UQ_CID_MSCP     0
#define UQ_CID_DUP      2

#define UID_DISK        2

#define OP_ABO 1
#define OP_GCS 2
#define OP_GUS 3
#define OP_SCC 4
#define OP_AVL 8
#define OP_ONL 9
#define OP_SUC 10
#define OP_DAP 11
#define OP_ACC 16
#define OP_CCD 17
#define OP_ERS 18
#define OP_FLU 19
#define OP_CMP 32
#define OP_RD  33
#define OP_WR  34
#define OP_FMT 47
#define OP_AVA 64
#define OP_END 0x80

#define MD_NXU 0x0001
#define MD_SWP 0x0004

#define CF_RPL 0x8000
#define CF_ATN 0x0080

#define UF_RPL 0x8000
#define UF_WPH 0x2000
#define UF_WPS 0x1000
#define UF_CMW 0x0002
#define UF_CMR 0x0001
#define UF_MSK (UF_CMR | UF_CMW)

#define ST_SUC 0
#define ST_CMD 1
#define ST_OFL 3
#define ST_AVL 4
#define ST_WPR 6
#define ST_CMP 7
#define ST_HST 9
#define ST_DRV 11
#define SB_SUC_ON  (8 << 5)
#define SB_OFL_NV  (1 << 5)
#define SB_WPR_SW  (128 << 5)
#define SB_WPR_HW  (256 << 5)
#define SB_HST_OA  (1 << 5)
#define SB_HST_OC  (2 << 5)
#define SB_HST_NXM (3 << 5)
#define I_OPCD (8 << 8)
#define I_BCNT (12 << 8)
#define I_LBN  (28 << 8)
#define I_VRSN (12 << 8)

#define CMD_REFL 2
#define CMD_REFH 3
#define CMD_UN   4
#define CMD_OPC  6
#define CMD_MOD  7
#define RSP_LNT  12
#define RSP_REFL 2
#define RSP_REFH 3
#define RSP_UN   4
#define RSP_RSV  5
#define RSP_OPF  6
#define RSP_STS  7
#define ABO_LNT  16
#define AVL_LNT  12
#define GCS_LNT  20
#define GCS_STSL 10
#define GCS_STSH 11
#define FMT_LNT  12
#define GUS_LNT_D 48
#define GUS_SHUN 18
#define GUS_SHST 19
#define GUS_TRK  20
#define GUS_GRP  21
#define GUS_CYL  22
#define GUS_UVER 23
#define GUS_RCTS 24
#define GUS_RBSC 25
#define ONL_LNT  44
#define ONL_MLUN 8
#define ONL_UFL  9
#define ONL_RSVL 10
#define ONL_RSVH 11
#define ONL_UIDA 12
#define ONL_UIDB 13
#define ONL_UIDC 14
#define ONL_UIDD 15
#define ONL_MEDL 16
#define ONL_MEDH 17
#define ONL_SHUN 18
#define ONL_SHST 19
#define ONL_SIZL 20
#define ONL_SIZH 21
#define ONL_VSNL 22
#define ONL_VSNH 23
#define SCC_LNT  32
#define SCC_MSV  8
#define SCC_CFL  9
#define SCC_TMO  10
#define SCC_VER  11
#define SCC_CIDA 12
#define SCC_CIDB 13
#define SCC_CIDC 14
#define SCC_CIDD 15
#define SCC_MBCL 16
#define SCC_MBCH 17
#define SUC_LNT  44
#define RW_LNT_D 32
#define RW_BCL   8
#define RW_BCH   9
#define RW_BAL   10
#define RW_BAH   11
#define RW_LBNL  16
#define RW_LBNH  17
#define UNA_LNT  32

#define RQ_CLASS 1
#define RQ_HVER  1
#define RQ_SVER  3
#define RQ_DCTMO 120
#define RQ_DHTMO 60
#define RQ_NUMBY 512
#define RQ_MAXFR (1u << 16)

#define PKT_W    32             /* packet payload words, as SIMH (64 bytes) */
#define RSPQ_MAX 32

/* Controller identity. The Emulex UD33 (like Emulex's other MSCP boards)
 * presents itself to the host as a DEC UDA50, so that is what the port model
 * in step 4 and the controller ID in SET CONTROLLER CHARACTERISTICS say. */
#define CTRL_UQPM   2           /* UDA50 */
#define CTRL_MODEL  2

/* ------------------------------------------------------------------ *
 * Drive types. Identity (model, media ID) and geometry are what GET UNIT
 * STATUS / ONLINE report; the capacity is ALWAYS the image file's size, so
 * any of these can front an image of any size (SIMH's RAUSER approach).
 * ------------------------------------------------------------------ */

typedef struct {
    const char *name;
    uint16_t mod;
    uint32_t media;
    uint16_t sect, surf;        /* sectors/track, tracks/group (surfaces) */
    uint16_t rcts;              /* RCT size in blocks */
} drvtype_t;

static const drvtype_t drv_tab[] = {
    { "RA81",  5, 0x25641051u, 51, 14, 2856 },
    { "RA82", 11, 0x25641052u, 57, 15, 3420 },
    { "RA90", 19, 0x2564105Au, 69, 13, 1794 },
    { "RA92", 29, 0x2564105Cu, 73, 13,  949 },
    { "RD54", 13, 0x25644036u, 17, 15,    7 },
};
#define NDRV (int)(sizeof(drv_tab) / sizeof(drv_tab[0]))

/* ------------------------------------------------------------------ *
 * State
 * ------------------------------------------------------------------ */

enum { CST_S1, CST_S1_WR, CST_S2, CST_S3, CST_S3_PPA, CST_S3_PPB, CST_S4, CST_UP, CST_DEAD };
static const char *cst_name[] = { "S1", "S1-WRAP", "S2", "S3", "S3-PPA", "S3-PPB", "S4", "UP", "DEAD" };

struct ring { uint32_t ba, lnt, idx; int ioff; };

static struct {
    volatile uint32_t *regs;
    pdpmem_t mem;
    int      uiofd, timerfd, stopfd;
    int      present;
    const drvtype_t *drv;

    /* port */
    int      csta;
    uint16_t sa;                /* shadow of what the guest reads */
    uint16_t s1dat;
    uint32_t comm;
    int      prgi;
    uint16_t perr;
    struct ring cq, rq;
    uint32_t credits;
    uint16_t cflgs, htmo, vec;

    uint16_t rspq[RSPQ_MAX][PKT_W];
    int      rspq_head, rspq_n;

    struct { int online; uint16_t uf; unsigned gen; } u[MSCP_NUNITS];

    uint8_t  last[4];           /* iprd, ipwr, sawr, init - binary */

    uint32_t ubm[32], ubm_valid;
    int      ubm_en;
    int      nxm;

    /* stats */
    unsigned long n_cmds, n_rd, n_wr, n_err, n_inits, n_polls, n_ints, n_fatal, n_cmd_retry;
    unsigned long long rd_bytes, wr_bytes;
    uint32_t hb_last;
    uint64_t hb_ms;
    int      hb_alive;
} m;

static volatile int mscp_stopping;

/* Delay before an END packet is posted (and its interrupt raised), in us.
 * This controller can answer within microseconds of the host's IP read;
 * a real UDA50 takes milliseconds, and a driver that kicks the controller
 * before raising priority / going to sleep can lose the wakeup to a reply
 * that fast. SIMH delays its responses for the same reason. -Q sets it. */
static unsigned resp_delay_us;

void mscp_set_resp_delay(unsigned us) { resp_delay_us = us; }

/* -X: per-command trace + ring dump when the host goes quiet */
static int trace;
static uint64_t last_act_ms;
static int stall_dumped;
void mscp_set_trace(int on) { trace = on; }
#ifdef MSCP_TEST
#define TRACE(...) do { if (trace) log_msg(__VA_ARGS__); } while (0)
#else
#define TRACE(...) do { if (trace) log_msg(__VA_ARGS__); } while (0)
#endif

static uint8_t buf8[RQ_MAXFR];
static uint8_t cmp8[RQ_MAXFR];

/* ------------------------------------------------------------------ *
 * Hardware helpers
 * ------------------------------------------------------------------ */

static uint8_t gray2bin(uint8_t g)
{
    uint8_t b = g;
    while (g >>= 1) b ^= g;
    return b;
}

/* One command through the single CDC channel in mscp.vhd. A write that lands
 * while a previous command is still crossing is DROPPED by the PL and counted
 * in STATUS 23:16 - so wait for idle first, check the counter afterwards, and
 * retry the rare drop rather than assume posted-write ordering on the GP port. */
static int hw_cmd(unsigned op, uint16_t payload)
{
    int tries, i;
    for (tries = 0; tries < 4; tries++) {
        uint32_t st0;
        for (i = 0; i < 100000 && (RD(R_STATUS) & HS_BUSY); i++) ;
        st0 = RD(R_STATUS);
        WR(R_CMD, (op << 16) | payload);
        for (i = 0; i < 100000; i++) {
            uint32_t st = RD(R_STATUS);
            if (!(st & HS_BUSY)) {
                if (((st >> 16) & 0xff) == ((st0 >> 16) & 0xff)) return 0;
                break;          /* dropped - retry */
            }
        }
        m.n_cmd_retry++;
    }
    log_msg("MSCP: command %u/0x%04x did not complete (PDP-11 clock stopped or held in reset?)",
            op, payload);
    return -1;
}

static void set_sa(uint16_t v)
{
    m.sa = v;
    hw_cmd(HOP_SET_SA, v);
}

/* latency probes, reported in /status: how long one service pass takes,
 * and how long the guest takes from our interrupt to its next IP poll */
static uint64_t pr_t_int, pr_svc_sum, pr_svc_max, pr_svc_n;
static uint64_t pr_gap_sum, pr_gap_max, pr_gap_n;

#define NB 9      /* <100us <250 <500 <1ms <2 <5 <10 <20 >=20ms */
static unsigned long pr_gaph[NB];
static void pr_hist(unsigned long *h, uint64_t us)
{
    static const uint64_t lim[NB - 1] = { 100, 250, 500, 1000, 2000, 5000, 10000, 20000 };
    int i;
    for (i = 0; i < NB - 1 && us >= lim[i]; i++) ;
    h[i]++;
}

static uint64_t now_us(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000u + (uint64_t)ts.tv_nsec / 1000u;
}

static void setint(void)
{
    if (m.vec) {
        hw_cmd(HOP_INT_REQ, 0);
        m.n_ints++;
        pr_t_int = now_us();
    }
}

/* ---- UNIBUS addressing ---- */

static uint32_t ub_phys(uint32_t ua)
{
    unsigned idx;
    ua &= 0777777u;
    idx = ua >> 13;
    if (!(m.ubm_valid & (1u << idx))) {
        uint32_t raw;
        hw_cmd(HOP_SET_UBM, (uint16_t)idx);
        raw = RD(R_UBM);
        m.ubm[idx] = raw & 0x3fffffu;
        m.ubm_en = (raw >> 24) & 1;
        m.ubm_valid |= 1u << idx;
    }
    if (!m.ubm_en) return ua;
    return (m.ubm[idx] + (ua & 017777u)) & 0x3fffffu;
}

static uint16_t rdw(uint32_t ua)
{
    uint32_t pa = ub_phys(ua);
    if (pa >= PDP_MEM_SIZE) { m.nxm = 1; return 0; }
    return pdpmem_rd(&m.mem, pa);
}

static void wrw(uint32_t ua, uint16_t v)
{
    uint32_t pa = ub_phys(ua);
    if (pa >= PDP_MEM_SIZE) { m.nxm = 1; return; }
    pdpmem_wr(&m.mem, pa, v);
}

/* Bulk copies, one UNIBUS-map segment at a time. Return bytes NOT moved
 * (0 = all ok), like SIMH's Map_ReadW/Map_WriteW. ua and n are even. */
static uint32_t mem_read(uint32_t ua, uint32_t n, uint8_t *dst)
{
    uint32_t done = 0;
    while (done < n) {
        uint32_t a = (ua + done) & 0777777u;
        uint32_t seg = 8192u - (a & 8191u);
        uint32_t pa = ub_phys(a), i;
        if (seg > n - done) seg = n - done;
        if (pa + seg > PDP_MEM_SIZE) return n - done;
        for (i = 0; i < seg; i += 2) {
            uint16_t w = pdpmem_rd(&m.mem, pa + i);
            dst[done + i] = (uint8_t)w;
            dst[done + i + 1] = (uint8_t)(w >> 8);
        }
        done += seg;
    }
    return 0;
}

static uint32_t mem_write(uint32_t ua, uint32_t n, const uint8_t *src)
{
    uint32_t done = 0;
    while (done < n) {
        uint32_t a = (ua + done) & 0777777u;
        uint32_t seg = 8192u - (a & 8191u);
        uint32_t pa = ub_phys(a), i;
        if (seg > n - done) seg = n - done;
        if (pa + seg > PDP_MEM_SIZE) return n - done;
        for (i = 0; i < seg; i += 2)
            pdpmem_wr(&m.mem, pa + i, (uint16_t)(src[done + i] | (src[done + i + 1] << 8)));
        done += seg;
    }
    return 0;
}

/* ------------------------------------------------------------------ *
 * Port: reset, init steps, fatal
 * ------------------------------------------------------------------ */

static void ctrl_reset(void)
{
    int u;
    m.csta = CST_S1;
    m.s1dat = 0;
    m.vec = 0;
    hw_cmd(HOP_INT_CANCEL, 0);
    hw_cmd(HOP_SET_VEC, 0);
    m.comm = 0;
    m.prgi = 0;
    m.cflgs = CF_RPL;
    m.htmo = RQ_DHTMO;
    memset(&m.cq, 0, sizeof(m.cq));
    memset(&m.rq, 0, sizeof(m.rq));
    m.credits = 15;             /* SIMH: (RQ_NPKTS / 2) - 1 */
    m.rspq_head = m.rspq_n = 0;
    for (u = 0; u < MSCP_NUNITS; u++) { m.u[u].online = 0; m.u[u].uf = 0; }
    set_sa(SA_S1 | SA_S1C_DI | SA_S1C_MP);
}

static int fatal(uint16_t err)
{
    log_msg("MSCP: FATAL port error %u in state %s - controller dead until the host re-inits",
            err, cst_name[m.csta]);
    ctrl_reset();
    set_sa(SA_ER | err);
    m.csta = CST_DEAD;
    m.perr = err;
    m.n_fatal++;
    return -1;
}

static void init_int(void)
{
    if ((m.s1dat & SA_S1H_IE) && (m.s1dat & SA_S1H_VEC))
        setint();
}

static void step4(void)
{
    uint32_t base, lnt, a;

    m.rq.ioff = SA_COMM_RI;
    m.rq.ba = m.comm;
    m.rq.lnt = SA_S1H_RQ(m.s1dat) << 2;
    m.cq.ioff = SA_COMM_CI;
    m.cq.ba = m.comm + m.rq.lnt;
    m.cq.lnt = SA_S1H_CQ(m.s1dat) << 2;
    m.cq.idx = m.rq.idx = 0;
    base = m.prgi ? m.comm + SA_COMM_QQ : m.comm + SA_COMM_CI;
    lnt = m.comm + m.cq.lnt + m.rq.lnt - base;
    m.nxm = 0;
    for (a = 0; a < lnt; a += 2) wrw(base + a, 0);
    if (m.nxm) { fatal(PE_QWE); return; }
    set_sa(SA_S4 | (CTRL_UQPM << SA_S4C_V_MOD) | RQ_SVER);
    m.csta = CST_S4;
    log_msg("MSCP: init step 4 - comm area %06o, %u command / %u response slots",
            m.comm, m.cq.lnt / 4, m.rq.lnt / 4);
    init_int();
}

/* A host write to SA during initialisation (SIMH rq_quesvc's init branch). */
static void sa_write(uint16_t saw)
{
    switch (m.csta) {
    case CST_S1:
        if (saw & SA_S1H_VL) {
            if (saw & SA_S1H_WR) {
                set_sa(saw);
                m.csta = CST_S1_WR;
            } else {
                m.s1dat = saw;
                m.vec = (uint16_t)((saw & SA_S1H_VEC) << 2);
                hw_cmd(HOP_SET_VEC, m.vec);
                set_sa(SA_S2 | SA_S2C_EC(m.s1dat));
                m.csta = CST_S2;
                log_msg("MSCP: init step 2 - vector %03o, interrupts during init %s",
                        m.vec, (saw & SA_S1H_IE) ? "on" : "off");
                init_int();
            }
        }
        break;
    case CST_S1_WR:
        set_sa(saw);
        break;
    case CST_S2:
        m.comm = saw & SA_S2H_CLO;
        m.prgi = saw & SA_S2H_PI;
        set_sa(SA_S3 | SA_S3C_EC(m.s1dat));
        m.csta = CST_S3;
        init_int();
        break;
    case CST_S3:
        m.comm = ((uint32_t)(saw & SA_S3H_CHI) << 16) | m.comm;
        if (saw & SA_S3H_PP) {
            set_sa(0);
            m.csta = CST_S3_PPA;
        } else
            step4();
        break;
    case CST_S3_PPA:
        if (saw) fatal(PE_PPF);
        else m.csta = CST_S3_PPB;
        break;
    case CST_S4:
        if (saw & SA_S4H_GO) {
            m.csta = CST_UP;
            set_sa(0);
            m.perr = 0;
            m.n_inits++;
            log_msg("MSCP: controller up (init #%lu)", m.n_inits);
        }
        break;
    default:
        break;
    }
}

/* ------------------------------------------------------------------ *
 * Rings
 * ------------------------------------------------------------------ */

static void ring_int(struct ring *r)
{
    TRACE("MSCP:   ring_int %s ring idx %u", r == &m.rq ? "rsp" : "cmd", r->idx / 4);
    wrw(m.comm + (uint32_t)r->ioff, 1);
    if (m.s1dat & SA_S1H_VEC)
        setint();
}

static int getdesc(struct ring *r, uint32_t *desc)
{
    uint32_t a = r->ba + r->idx;
    uint16_t lo, hi;
    m.nxm = 0;
    lo = rdw(a);
    hi = rdw(a + 2);
    if (m.nxm) return fatal(PE_QRE);
    *desc = lo | ((uint32_t)hi << 16);
    return 0;
}

static int putdesc(struct ring *r, uint32_t desc)
{
    uint32_t newd = (desc & ~UQ_DESC_OWN) | UQ_DESC_F;
    uint32_t a = r->ba + r->idx;

    m.nxm = 0;
    __sync_synchronize();       /* packet contents before ownership */
    wrw(a, (uint16_t)newd);
    wrw(a + 2, (uint16_t)(newd >> 16));
    if (m.nxm) return fatal(PE_QWE);
    if (desc & UQ_DESC_F) {
        if (r->lnt <= 4)
            ring_int(r);
        else {
            uint32_t pa = r->ba + ((r->idx - 4) & (r->lnt - 1));
            uint32_t prvd = rdw(pa) | ((uint32_t)rdw(pa + 2) << 16);
            if (m.nxm) return fatal(PE_QRE);
            if (prvd & UQ_DESC_OWN)
                ring_int(r);
        }
    }
    r->idx = (r->idx + 4) & (r->lnt - 1);
    return 0;
}

/* 1 = got a command packet, 0 = ring empty, -1 = fatal */
static int getpkt(uint16_t *pkt)
{
    uint32_t desc, addr;
    int i;
    if (getdesc(&m.cq, &desc) < 0) return -1;
    if (!(desc & UQ_DESC_OWN)) return 0;
    addr = desc & UQ_ADDR;
    m.nxm = 0;
    for (i = 0; i < PKT_W; i++) pkt[i] = rdw(addr - 4 + 2 * i);
    if (m.nxm) return fatal(PE_PRE);
    return putdesc(&m.cq, desc) < 0 ? -1 : 1;
}

/* Send to the response ring: 1 sent, 0 no host buffer, -1 fatal */
static int sendpkt(uint16_t *pkt)
{
    uint32_t desc, addr, lnt, i;
    if (getdesc(&m.rq, &desc) < 0) return -1;
    if (!(desc & UQ_DESC_OWN)) { TRACE("MSCP:   no response buffer at slot %u (desc %08x) - parked", m.rq.idx / 4, desc); return 0; }
    addr = desc & UQ_ADDR;
    lnt = pkt[UQ_HLNT] + 4;
    if (lnt > PKT_W * 2) lnt = PKT_W * 2;
    if ((((pkt[UQ_HCTC] >> 4) & 0xF) == UQ_TYP_SEQ) && (pkt[RSP_OPF] & OP_END)) {
        uint32_t cr = m.credits >= 14 ? 14 : m.credits;
        m.credits -= cr;
        pkt[UQ_HCTC] = (uint16_t)((pkt[UQ_HCTC] & ~0xF) | (cr + 1));
    }
    m.nxm = 0;
    for (i = 0; i < lnt / 2; i++) wrw(addr - 4 + 2 * i, pkt[i]);
    if (m.nxm) return fatal(PE_PWE);
    TRACE("MSCP:   rsp slot %u desc %08x: ref %06o%06o opf %03o sts %06o len %u cr %u",
          m.rq.idx / 4, desc, pkt[RSP_REFH], pkt[RSP_REFL], pkt[RSP_OPF], pkt[RSP_STS],
          pkt[UQ_HLNT], pkt[UQ_HCTC] & 0xF);
    return putdesc(&m.rq, desc) < 0 ? -1 : 1;
}

/* Post a response; park it if the host has no response buffer free. */
static int putpkt(uint16_t *pkt)
{
    int rc;
#ifndef MSCP_TEST
    if (resp_delay_us && (pkt[RSP_OPF] & OP_END)) usleep(resp_delay_us);
#endif
    if (m.rspq_n == 0) {
        rc = sendpkt(pkt);
        if (rc != 0) return rc;
    }
    if (m.rspq_n >= RSPQ_MAX) return fatal(PE_PWE);   /* host ignoring credits */
    memcpy(m.rspq[(m.rspq_head + m.rspq_n) % RSPQ_MAX], pkt, PKT_W * 2);
    m.rspq_n++;
    return 0;
}

static int flush_rspq(void)
{
    while (m.rspq_n) {
        int rc = sendpkt(m.rspq[m.rspq_head]);
        if (rc <= 0) return rc;
        m.rspq_head = (m.rspq_head + 1) % RSPQ_MAX;
        m.rspq_n--;
    }
    return 0;
}

/* ------------------------------------------------------------------ *
 * MSCP commands
 * ------------------------------------------------------------------ */

static void putr(uint16_t *pkt, uint16_t cmd, uint16_t flg, uint16_t sts, uint16_t lnt, uint16_t typ)
{
    pkt[RSP_OPF] = (uint16_t)(cmd | (flg << 8));
    pkt[RSP_STS] = sts;
    pkt[UQ_HLNT] = lnt;
    pkt[UQ_HCTC] = (uint16_t)((typ << 4) | (UQ_CID_MSCP << 8));
}

#define GETP32(p, w) ((uint32_t)(p)[w] | ((uint32_t)(p)[(w) + 1] << 16))
#define PUTP32(p, w, v) do { (p)[w] = (uint16_t)(v); (p)[(w) + 1] = (uint16_t)((v) >> 16); } while (0)

/* Current state of a unit's image. Returns capacity in blocks, -1 if no
 * image. A changed image (swap/unload/load) knocks the unit back to
 * available, exactly as a pack change would. */
static long long unit_state(int u, int *ro)
{
    unsigned gen;
    long long cap = hostd_du_info(u, ro, &gen);
    if (gen != m.u[u].gen) {
        m.u[u].gen = gen;
        m.u[u].online = 0;
        m.u[u].uf = 0;
    }
    return cap;
}

static void setf_unit(uint16_t *pkt, int u)
{
    m.u[u].uf = pkt[ONL_UFL] & UF_MSK;
    if ((pkt[CMD_MOD] & MD_SWP) && (pkt[ONL_UFL] & UF_WPS))
        m.u[u].uf |= UF_WPS;
}

static void putr_unit(uint16_t *pkt, int u, long long cap, int ro, int all)
{
    pkt[ONL_MLUN] = (uint16_t)u;
    pkt[ONL_UFL] = (uint16_t)(m.u[u].uf | UF_RPL | (ro ? UF_WPH : 0));
    pkt[ONL_RSVL] = 0;
    pkt[ONL_RSVH] = 0;
    pkt[ONL_UIDA] = (uint16_t)u;
    pkt[ONL_UIDB] = 0;
    pkt[ONL_UIDC] = 0;
    pkt[ONL_UIDD] = (uint16_t)((UID_DISK << 8) | m.drv->mod);
    PUTP32(pkt, ONL_MEDL, m.drv->media);
    if (all) {
        PUTP32(pkt, ONL_SIZL, (uint32_t)(cap > 0 ? cap : 0));
        pkt[ONL_VSNL] = (uint16_t)(01234 + u);
        pkt[ONL_VSNH] = 0;
    }
}

static int unit_ok(int lu) { return lu >= 0 && lu < MSCP_NUNITS; }

static uint16_t rw_valid(uint16_t *pkt, int u, long long cap, int ro, uint16_t cmd)
{
    uint32_t lbn = GETP32(pkt, RW_LBNL);
    uint32_t bc = GETP32(pkt, RW_BCL);
    uint32_t maxlbn = (uint32_t)cap;

    if (cap < 0) return ST_OFL | SB_OFL_NV;
    if (!m.u[u].online) return ST_AVL;
    if (cmd != OP_ACC && cmd != OP_ERS && (pkt[RW_BAL] & 1)) return ST_HST | SB_HST_OA;
    if (bc & 1) return ST_HST | SB_HST_OC;
    if (bc & 0xF0000000u) return ST_CMD | I_BCNT;
    if (lbn >= maxlbn) {
        if (lbn >= maxlbn + m.drv->rcts) return ST_CMD | I_LBN;
        if (bc != RQ_NUMBY) return ST_CMD | I_BCNT;
    } else if ((uint64_t)lbn + ((bc + RQ_NUMBY - 1) / RQ_NUMBY) > maxlbn)
        return ST_CMD | I_BCNT;
    if (cmd == OP_WR || cmd == OP_ERS) {
        if (lbn >= maxlbn) return ST_CMD | I_LBN;
        if (m.u[u].uf & UF_WPS) return ST_WPR | SB_WPR_SW;
        if (ro) return ST_WPR | SB_WPR_HW;
    }
    return 0;
}

/* Data transfer commands, done start to finish here. */
static int cmd_rw(uint16_t *pkt, uint16_t cmd)
{
    int lu = pkt[CMD_UN], ro = 0;
    uint16_t sts = ST_SUC;
    uint32_t bc, done = 0, ba, lbn;
    long long cap;

    if (!unit_ok(lu)) { sts = ST_OFL; bc = 0; goto end; }
    cap = unit_state(lu, &ro);
    sts = rw_valid(pkt, lu, cap, ro, cmd);
    bc = GETP32(pkt, RW_BCL);
    if (sts) { bc = 0; goto end; }

    ba = GETP32(pkt, RW_BAL) & 0777777u;
    lbn = GETP32(pkt, RW_LBNL);

    while (done < bc) {
        uint32_t tbc = bc - done, nblk, nbytes;
        if (tbc > RQ_MAXFR) tbc = RQ_MAXFR;
        nblk = (tbc + RQ_NUMBY - 1) / RQ_NUMBY;
        nbytes = nblk * RQ_NUMBY;

        if (cmd == OP_WR || cmd == OP_ERS) {
            memset(buf8, 0, nbytes);
            if (cmd == OP_WR && mem_read(ba + done, tbc, buf8)) { sts = ST_HST | SB_HST_NXM; break; }
            if (hostd_du_io(lu, 1, lbn, buf8, nbytes) < 0) { sts = ST_DRV; break; }
            m.n_wr++; m.wr_bytes += tbc;
        } else {
            if (lbn >= (uint32_t)cap) memset(buf8, 0, nbytes);   /* RCT: reads as zeroes */
            else if (hostd_du_io(lu, 0, lbn, buf8, nbytes) < 0) { sts = ST_DRV; break; }
            if (cmd == OP_RD) {
                if (mem_write(ba + done, tbc, buf8)) { sts = ST_HST | SB_HST_NXM; break; }
                m.n_rd++; m.rd_bytes += tbc;
            } else if (cmd == OP_CMP) {
                uint32_t i;
                if (mem_read(ba + done, tbc, cmp8)) { sts = ST_HST | SB_HST_NXM; break; }
                for (i = 0; i < tbc && cmp8[i] == buf8[i]; i++) ;
                if (i < tbc) { done += i; sts = ST_CMP; break; }
            }
        }
        done += tbc;
        lbn += nblk;
    }
    bc = done;
    if (sts) m.n_err++;
end:
    PUTP32(pkt, RW_BCL, bc);
    memset(&pkt[18], 0, 8 * 2);         /* SIMH's work fields WBAL..WMPH */
    putr(pkt, cmd | OP_END, 0, sts, RW_LNT_D, UQ_TYP_SEQ);
    return putpkt(pkt);
}

static int cmd_mscp(uint16_t *pkt)
{
    uint16_t cmd = pkt[CMD_OPC] & 0xFF;
    int lu = pkt[CMD_UN], ro = 0;
    uint16_t sts;
    long long cap;

    m.n_cmds++;
    switch (cmd) {

    case OP_ABO:                    /* nothing is ever in progress */
        putr(pkt, cmd | OP_END, 0, ST_SUC, ABO_LNT, UQ_TYP_SEQ);
        return putpkt(pkt);

    case OP_AVL:
        if (unit_ok(lu)) {
            unit_state(lu, &ro);
            m.u[lu].online = 0;
            m.u[lu].uf = 0;
            sts = ST_SUC;
        } else sts = ST_OFL;
        putr(pkt, cmd | OP_END, 0, sts, AVL_LNT, UQ_TYP_SEQ);
        return putpkt(pkt);

    case OP_FMT:                    /* floppies only */
        putr(pkt, cmd | OP_END, 0, ST_CMD | I_OPCD, FMT_LNT, UQ_TYP_SEQ);
        return putpkt(pkt);

    case OP_GCS:
        pkt[GCS_STSL] = 0;
        pkt[GCS_STSH] = 0;
        putr(pkt, cmd | OP_END, 0, ST_SUC, GCS_LNT, UQ_TYP_SEQ);
        return putpkt(pkt);

    case OP_GUS:
        if ((pkt[CMD_MOD] & MD_NXU) && lu >= MSCP_NUNITS) {
            lu = 0;
            pkt[RSP_UN] = 0;
        }
        if (unit_ok(lu)) {
            cap = unit_state(lu, &ro);
            if (cap < 0) sts = ST_OFL | SB_OFL_NV;
            else if (m.u[lu].online) sts = ST_SUC;
            else sts = ST_AVL;
            putr_unit(pkt, lu, cap, ro, 0);
            pkt[GUS_TRK] = m.drv->sect;
            pkt[GUS_GRP] = m.drv->surf;
            pkt[GUS_CYL] = 1;
            pkt[GUS_UVER] = 0;
            pkt[GUS_RCTS] = m.drv->rcts;
            pkt[GUS_RBSC] = (1 << 0) | (1 << 8);
        } else sts = ST_OFL;
        pkt[GUS_SHUN] = (uint16_t)lu;
        pkt[GUS_SHST] = 0;
        putr(pkt, cmd | OP_END, 0, sts, GUS_LNT_D, UQ_TYP_SEQ);
        return putpkt(pkt);

    case OP_ONL:
        if (unit_ok(lu)) {
            cap = unit_state(lu, &ro);
            if (cap < 0) sts = ST_OFL | SB_OFL_NV;
            else if (m.u[lu].online) sts = ST_SUC | SB_SUC_ON;
            else {
                sts = ST_SUC;
                m.u[lu].online = 1;
                setf_unit(pkt, lu);
                log_msg("MSCP: DU%d online - %lld blocks%s", lu, cap, ro ? ", write protected" : "");
            }
            putr_unit(pkt, lu, cap, ro, 1);
        } else sts = ST_OFL;
        pkt[ONL_SHUN] = (uint16_t)lu;
        pkt[ONL_SHST] = 0;
        putr(pkt, cmd | OP_END, 0, sts, ONL_LNT, UQ_TYP_SEQ);
        return putpkt(pkt);

    case OP_SCC:
        if (pkt[SCC_MSV]) {
            sts = ST_CMD | I_VRSN;
            cmd = 0;
        } else {
            sts = ST_SUC;
            m.cflgs = (uint16_t)((m.cflgs & CF_RPL) | pkt[SCC_CFL]);
            m.htmo = pkt[SCC_TMO];
            if (m.htmo) m.htmo += 2;
            pkt[SCC_CFL] = m.cflgs;
            pkt[SCC_TMO] = RQ_DCTMO;
            pkt[SCC_VER] = (RQ_HVER << 8) | RQ_SVER;
            pkt[SCC_CIDA] = 0;
            pkt[SCC_CIDB] = 0;
            pkt[SCC_CIDC] = 0;
            pkt[SCC_CIDD] = (RQ_CLASS << 8) | CTRL_MODEL;
            pkt[SCC_MBCL] = 0;
            pkt[SCC_MBCH] = 0;
        }
        putr(pkt, cmd | OP_END, 0, sts, SCC_LNT, UQ_TYP_SEQ);
        return putpkt(pkt);

    case OP_SUC:
        if (unit_ok(lu)) {
            cap = unit_state(lu, &ro);
            if (cap < 0) sts = ST_OFL | SB_OFL_NV;
            else { sts = ST_SUC; setf_unit(pkt, lu); }
            putr_unit(pkt, lu, cap, ro, 1);
        } else sts = ST_OFL;
        pkt[ONL_SHUN] = (uint16_t)lu;
        pkt[ONL_SHST] = 0;
        putr(pkt, cmd | OP_END, 0, sts, SUC_LNT, UQ_TYP_SEQ);
        return putpkt(pkt);

    case OP_ACC:
    case OP_CMP:
    case OP_ERS:
    case OP_RD:
    case OP_WR:
        return cmd_rw(pkt, cmd);

    case OP_FLU:                    /* images are write-back: make it real */
        sts = ST_SUC;
        if (unit_ok(lu) && hostd_du_flush(lu) < 0) sts = ST_DRV;
        putr(pkt, cmd | OP_END, 0, sts, RSP_LNT, UQ_TYP_SEQ);
        return putpkt(pkt);

    case OP_CCD:
    case OP_DAP:
        putr(pkt, cmd | OP_END, 0, ST_SUC, RSP_LNT, UQ_TYP_SEQ);
        return putpkt(pkt);

    default:
        putr(pkt, OP_END, 0, ST_CMD | I_OPCD, RSP_LNT, UQ_TYP_SEQ);
        return putpkt(pkt);
    }
}

/* Unit-available attention message, sent when a pack is loaded on a running
 * controller and the host asked for attention messages. */
static void send_una(int u)
{
    uint16_t pkt[PKT_W];
    int ro;
    long long cap = hostd_du_info(u, &ro, &m.u[u].gen);
    memset(pkt, 0, sizeof(pkt));
    pkt[RSP_UN] = (uint16_t)u;
    putr_unit(pkt, u, cap, ro, 0);
    putr(pkt, OP_AVA, 0, 0, UNA_LNT, UQ_TYP_SEQ);
    putpkt(pkt);
}

/* Fetch and execute commands until the ring is empty. */
static void service_rings(void)
{
    int guard;
    uint16_t pkt[PKT_W];

    if (m.csta != CST_UP) return;
    if (flush_rspq() < 0) return;

    for (guard = 0; guard < 256 && m.csta == CST_UP && m.rspq_n == 0; guard++) {
        int got, typ, cid;
        m.ubm_valid = 0;            /* the map may change between commands */
        got = getpkt(pkt);
        if (got <= 0) break;
        typ = (pkt[UQ_HCTC] >> 4) & 0xF;
        cid = (pkt[UQ_HCTC] >> 8) & 0xFF;
        last_act_ms = now_ms(); stall_dumped = 0;
        TRACE("MSCP: cmd slot %u: ref %06o%06o unit %u opc %03o mod %06o bc %u ba %06o lbn %u hlnt %u hctc %06o",
              (m.cq.idx / 4 + (m.cq.lnt / 4) - 1) % (m.cq.lnt / 4), pkt[CMD_REFH], pkt[CMD_REFL], pkt[CMD_UN],
              pkt[CMD_OPC], pkt[CMD_MOD], GETP32(pkt, RW_BCL), GETP32(pkt, RW_BAL) & 0777777u,
              GETP32(pkt, RW_LBNL), pkt[UQ_HLNT], pkt[UQ_HCTC]);
        if (typ != UQ_TYP_SEQ) { fatal(PE_PIE); break; }
        if (cid == UQ_CID_MSCP) {
            if (cmd_mscp(pkt) < 0) break;
        } else if (cid == UQ_CID_DUP) {
            putr(pkt, OP_END, 0, ST_CMD | I_OPCD, RSP_LNT, UQ_TYP_SEQ);
            if (putpkt(pkt) < 0) break;
        } else { fatal(PE_ICI); break; }
    }
}

/* ------------------------------------------------------------------ *
 * Event handling
 * ------------------------------------------------------------------ */

static void read_counts(uint8_t c[4])
{
    uint32_t v = RD(R_COUNTS);
    int i;
    for (i = 0; i < 4; i++) c[i] = gray2bin((uint8_t)(v >> (8 * i)));
}

/* Everything that can happen: called on every interrupt and every tick. */
#ifndef MSCP_TEST
static
#endif
void mscp_service(void)
{
    uint8_t c[4], d[4];
    int i;
    uint64_t t0 = now_us(), n0 = m.n_cmds;

    hw_cmd(HOP_CLR_IRQ, 0);         /* clear FIRST, then look - see mscp.vhd */
    m.ubm_valid = 0;
    read_counts(c);
    for (i = 0; i < 4; i++) { d[i] = (uint8_t)(c[i] - m.last[i]); m.last[i] = c[i]; }

    if (d[3] || d[1]) {             /* unibus INIT or IP write: hard init */
#ifndef MSCP_TEST
        /* INIT is counted on its leading edge; give the line time to drop
         * so the commands below are not held off by a PL still in reset */
        if (d[3]) usleep(20000);
#endif
        ctrl_reset();
        d[2] = 0;                   /* any SA write predates the init */
        d[0] = 0;
    }
    if (d[2]) {
        if (d[2] > 1)
            log_msg("MSCP: %u SA writes since last service - only the last is visible", d[2]);
        sa_write((uint16_t)RD(R_SAW));
    }
    if (trace && (d[0] || d[1] || d[2] || d[3]))
        TRACE("MSCP: event iprd+%u ipwr+%u sawr+%u init+%u (state %s)", d[0], d[1], d[2], d[3], cst_name[m.csta]);
    if (d[0]) {
        if (pr_t_int) {
            uint64_t g = t0 - pr_t_int;
            pr_gap_sum += g; pr_gap_n++;
            pr_hist(pr_gaph, g);
            if (g > pr_gap_max) pr_gap_max = g;
            pr_t_int = 0;
        }
        m.n_polls += d[0];
        last_act_ms = now_ms(); stall_dumped = 0;
        if (m.csta == CST_S3_PPB) step4();
    }

    if (m.csta == CST_UP) {
        /* image swaps: knock the unit back to available, tell the host if
         * it asked for attention messages and a pack is now present */
        for (i = 0; i < MSCP_NUNITS; i++) {
            int ro;
            unsigned gen;
            long long cap = hostd_du_info(i, &ro, &gen);
            if (gen != m.u[i].gen) {
                m.u[i].online = 0;
                m.u[i].uf = 0;
                if (cap >= 0 && (m.cflgs & CF_ATN)) send_una(i);
                else m.u[i].gen = gen;
                log_msg("MSCP: DU%d image changed - unit now %s", i, cap >= 0 ? "available" : "offline");
            }
        }
        service_rings();
        hostd_du_maybe_sync();
        if (trace && !stall_dumped && last_act_ms && now_ms() - last_act_ms > 3000) {
            uint32_t k;
            stall_dumped = 1;
            m.ubm_valid = 0;
            log_msg("MSCP: quiet for 3s - comm %06o: purge %06o cmdint %06o rspint %06o; next cmd slot %u, next rsp slot %u, credits %u, rspq %d",
                    m.comm, rdw(m.comm - 6), rdw(m.comm - 4), rdw(m.comm - 2), m.cq.idx / 4, m.rq.idx / 4, m.credits, m.rspq_n);
            for (k = 0; k < m.rq.lnt; k += 4)
                log_msg("MSCP:   rsp[%u] = %06o %06o", k / 4, rdw(m.rq.ba + k + 2), rdw(m.rq.ba + k));
            for (k = 0; k < m.cq.lnt; k += 4)
                log_msg("MSCP:   cmd[%u] = %06o %06o", k / 4, rdw(m.cq.ba + k + 2), rdw(m.cq.ba + k));
            log_msg("MSCP:   STATUS %08x (grants gray %02x) SA %06o", RD(R_STATUS), RD(R_STATUS) >> 24, RD(R_SA));
        }
    }
    if (m.n_cmds != n0) {
        uint64_t s = now_us() - t0;
        pr_svc_sum += s; pr_svc_n++;
        if (s > pr_svc_max) pr_svc_max = s;
    }
}

/* ------------------------------------------------------------------ *
 * Lifecycle
 * ------------------------------------------------------------------ */

int mscp_set_drive_type(const char *name)
{
    int i;
    for (i = 0; i < NDRV; i++)
        if (strcasecmp(drv_tab[i].name, name) == 0) { m.drv = &drv_tab[i]; return 0; }
    return -1;
}

int mscp_present(void) { return m.present; }

void mscp_stop(void)
{
    mscp_stopping = 1;
    if (m.stopfd >= 0) {
        uint64_t one = 1;
        ssize_t r = write(m.stopfd, &one, sizeof(one));
        (void)r;
    }
}

static void init_common(void)
{
    int i;
    if (!m.drv) m.drv = &drv_tab[1];        /* RA82 */
    for (i = 0; i < MSCP_NUNITS; i++) {
        int ro;
        hostd_du_info(i, &ro, &m.u[i].gen);
    }
    read_counts(m.last);
    ctrl_reset();
}

#ifdef MSCP_TEST
void mscp_test_init(uint16_t *mem)
{
    const drvtype_t *drv = m.drv;
    memset(&m, 0, sizeof(m));
    m.drv = drv;
    m.mem.ddr = mem;            /* tests: one flat array, no block RAM */
    m.mem.low = NULL;
    m.mem.low_bytes = 0;
    m.stopfd = -1;
    m.present = 1;
    init_common();
}
int mscp_test_state(void) { return m.csta; }
#endif

#ifndef MSCP_TEST
int mscp_setup(void)
{
    char uiodev[64];
    const char *what;
    const drvtype_t *drv = m.drv;

    memset(&m, 0, sizeof(m));
    m.drv = drv;
    m.uiofd = m.timerfd = m.stopfd = -1;

    if (find_uio(MSCP_PHYS_BASE, MSCP_UIO_NAME, uiodev, sizeof(uiodev)) < 0) {
        log_msg("MSCP: no UIO device found (phys 0x%lx) - disabled this run "
                "(is this a have_mscp=0 bitstream?)", MSCP_PHYS_BASE);
        return -1;
    }
    m.uiofd = open(uiodev, O_RDWR);
    if (m.uiofd < 0) { log_msg("MSCP: open %s: %s", uiodev, strerror(errno)); return -1; }
    m.regs = mmap(NULL, MSCP_MAP_SIZE, PROT_READ | PROT_WRITE, MAP_SHARED, m.uiofd, 0);
    if (m.regs == MAP_FAILED) {
        log_msg("MSCP: mmap registers: %s", strerror(errno));
        close(m.uiofd); m.uiofd = -1;
        return -1;
    }
    if (pdpmem_open(&m.mem, &what) < 0) {
        log_msg("MSCP: %s: %s", what, strerror(errno));
        return -1;
    }
    log_msg("MSCP: guest memory: %u KB block RAM at 0x%lx, rest in DDR at 0x%lx",
            m.mem.low_bytes / 1024, PDP_LOWMEM_BASE, PDP_MEM_BASE);
    m.timerfd = timerfd_create(CLOCK_MONOTONIC, TFD_NONBLOCK);
    m.stopfd = eventfd(0, EFD_NONBLOCK);

    m.hb_last = RD(R_HB);
    m.hb_ms = now_ms();
    m.hb_alive = 1;
    m.present = 1;
    init_common();
    log_msg("MSCP: software UDA50 port at 772150 ready on %s - units DU0-DU%d report as %s, "
            "response delay %u us, heartbeat 0x%08x", uiodev, MSCP_NUNITS - 1, m.drv->name,
            resp_delay_us, m.hb_last);
    return 0;
}

void *mscp_thread(void *arg)
{
    struct itimerspec its;
    (void)arg;
    if (!m.present) return NULL;

    /* 10 ms tick: picks up commands queued without an IP read, retries a
     * parked response, notices image swaps, and covers a misrouted UIO
     * interrupt (degraded latency instead of a dead controller). */
    memset(&its, 0, sizeof(its));
    its.it_interval.tv_nsec = 10000000L;
    its.it_value.tv_nsec = 10000000L;
    timerfd_settime(m.timerfd, 0, &its, NULL);

    while (!mscp_stopping) {
        struct pollfd pfd[3];
        uint32_t one = 1;

        if (write(m.uiofd, &one, sizeof(one)) < 0)
            log_msg("MSCP: write(uio, enable): %s", strerror(errno));

        pfd[0].fd = m.uiofd;   pfd[0].events = POLLIN; pfd[0].revents = 0;
        pfd[1].fd = m.timerfd; pfd[1].events = POLLIN; pfd[1].revents = 0;
        pfd[2].fd = m.stopfd;  pfd[2].events = POLLIN; pfd[2].revents = 0;
        if (poll(pfd, 3, 1000) < 0) {
            if (errno == EINTR) continue;
            log_msg("MSCP: poll: %s", strerror(errno));
            break;
        }
        if (mscp_stopping || (pfd[2].revents & POLLIN)) break;
        if (pfd[0].revents & POLLIN) {
            uint32_t cnt;
            ssize_t r = read(m.uiofd, &cnt, sizeof(cnt));
            (void)r;
        }
        if (pfd[1].revents & POLLIN) {
            uint64_t ticks;
            uint32_t hb;
            ssize_t r = read(m.timerfd, &ticks, sizeof(ticks));
            (void)r;
            hb = RD(R_HB);
            if (hb != m.hb_last) {
                m.hb_last = hb;
                m.hb_ms = now_ms();
                if (!m.hb_alive) { m.hb_alive = 1; log_msg("MSCP: PDP-11 clock alive again"); }
            } else if (m.hb_alive && now_ms() - m.hb_ms > 5000) {
                m.hb_alive = 0;
                log_msg("MSCP: heartbeat stalled - PDP-11 clock stopped or in reset");
            }
            if (!m.hb_alive) continue;      /* every CMD would time out */
        }
        mscp_service();
    }
    log_msg("MSCP: serving thread exiting");
    return NULL;
}
#endif

size_t mscp_status_json(char *b, size_t n)
{
    return (size_t)snprintf(b, n,
        "\"present\":%s,\"state\":\"%s\",\"sa\":%u,\"vector\":%u,\"drive\":\"%s\","
        "\"comm\":%u,\"cq_slots\":%u,\"rq_slots\":%u,\"credits\":%u,"
        "\"online\":[%d,%d,%d,%d],"
        "\"inits\":%lu,\"polls\":%lu,\"cmds\":%lu,\"reads\":%lu,\"writes\":%lu,"
        "\"rd_bytes\":%llu,\"wr_bytes\":%llu,\"errors\":%lu,\"ints\":%lu,"
        "\"fatal\":%lu,\"last_perr\":%u,\"cmd_retry\":%lu,\"rspq\":%d,"
        "\"svc_avg_us\":%llu,\"svc_max_us\":%llu,\"gap_avg_us\":%llu,\"gap_max_us\":%llu,"
        "\"gap_hist\":[%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu]",
        m.present ? "true" : "false", cst_name[m.csta], m.sa, m.vec,
        m.drv ? m.drv->name : "?",
        m.comm, m.cq.lnt / 4, m.rq.lnt / 4, m.credits,
        m.u[0].online, m.u[1].online, m.u[2].online, m.u[3].online,
        m.n_inits, m.n_polls, m.n_cmds, m.n_rd, m.n_wr,
        m.rd_bytes, m.wr_bytes, m.n_err, m.n_ints,
        m.n_fatal, m.perr, m.n_cmd_retry, m.rspq_n,
        (unsigned long long)(pr_svc_n ? pr_svc_sum / pr_svc_n : 0), (unsigned long long)pr_svc_max,
        (unsigned long long)(pr_gap_n ? pr_gap_sum / pr_gap_n : 0), (unsigned long long)pr_gap_max,
        pr_gaph[0], pr_gaph[1], pr_gaph[2], pr_gaph[3], pr_gaph[4], pr_gaph[5], pr_gaph[6], pr_gaph[7], pr_gaph[8]);
}
