/*
 * pdpmem.h - PDP-11 guest physical memory as the PS sees it.
 *
 * Guest memory lives in two places:
 *
 *   - the bottom LOW bytes in a block RAM inside the PL (fast memory: the
 *     CPU reads it with no AXI round trip). The PS reaches it through
 *     axi_bram_ctrl at PDP_LOWMEM_BASE. LOW comes from the bitstream: bits
 *     [15:8] of the dbg GPIO hold its size in 8 KB pages, and 0 means there
 *     isn't one (every older bitstream reads 0 there);
 *   - everything else in the reserved DDR3 window at PDP_MEM_BASE (ddr_mem's
 *     ddr_base, system-user.dtsi's pdp11ram node).
 *
 * The two never alias: with block RAM present, the CPU no longer touches
 * DDR below LOW at all, so a DMA written there would be invisible to the
 * guest. Every direct guest-memory access in pdp11-hostd (MSCP, XU) must
 * therefore go through pdpmem_rd()/pdpmem_wr(), never a raw pointer.
 *
 * Both windows are Device memory (/dev/mem, O_SYNC): plain 16-bit accesses
 * only, never memcpy() - see xu_deuna.c's header.
 */
#ifndef PDPMEM_H
#define PDPMEM_H

#include <stdint.h>
#include <stddef.h>
#include <fcntl.h>
#include <unistd.h>
#include <sys/mman.h>

#define PDP_MEM_BASE      0x1F800000UL   /* DDR3 window (4 MB) */
#define PDP_MEM_SIZE      0x400000u
#define PDP_LOWMEM_BASE   0x40000000UL   /* axi_bram_ctrl (lowmem_ctrl) */
#define PDP_DBG_GPIO_BASE 0x41210000UL   /* axi_gpio_dbg, DATA at +0 */

typedef struct {
    volatile uint16_t *ddr;      /* whole 4 MB DDR window */
    volatile uint16_t *low;      /* block RAM window, or NULL */
    uint32_t low_bytes;          /* 0 = no block RAM */
} pdpmem_t;

static inline uint16_t pdpmem_rd(const pdpmem_t *pm, uint32_t pa)
{
    if (pa < pm->low_bytes)
        return pm->low[pa >> 1];
    return pm->ddr[pa >> 1];
}

static inline void pdpmem_wr(const pdpmem_t *pm, uint32_t pa, uint16_t v)
{
    if (pa < pm->low_bytes)
        pm->low[pa >> 1] = v;
    else
        pm->ddr[pa >> 1] = v;
}

/* Map both windows. Returns 0, or -1 with *what naming the step that
 * failed (errno is left from it). */
static inline int pdpmem_open(pdpmem_t *pm, const char **what)
{
    int fd;
    volatile uint32_t *gpio;
    void *p;

    pm->ddr = NULL;
    pm->low = NULL;
    pm->low_bytes = 0;

    fd = open("/dev/mem", O_RDWR | O_SYNC);
    if (fd < 0) { *what = "open /dev/mem"; return -1; }

    /* how much block RAM does this bitstream have? */
    p = mmap(NULL, 4096, PROT_READ, MAP_SHARED, fd, (off_t)PDP_DBG_GPIO_BASE);
    if (p == MAP_FAILED) { *what = "mmap dbg GPIO"; close(fd); return -1; }
    gpio = (volatile uint32_t *)p;
    pm->low_bytes = ((gpio[0] >> 8) & 0xffu) * 8192u;
    munmap(p, 4096);

    p = mmap(NULL, PDP_MEM_SIZE, PROT_READ | PROT_WRITE, MAP_SHARED, fd, (off_t)PDP_MEM_BASE);
    if (p == MAP_FAILED) { *what = "mmap DDR window"; close(fd); return -1; }
    pm->ddr = (volatile uint16_t *)p;

    if (pm->low_bytes) {
        p = mmap(NULL, pm->low_bytes, PROT_READ | PROT_WRITE, MAP_SHARED, fd,
                 (off_t)PDP_LOWMEM_BASE);
        if (p == MAP_FAILED) {
            *what = "mmap low-memory window";
            munmap((void *)pm->ddr, PDP_MEM_SIZE);
            pm->ddr = NULL;
            pm->low_bytes = 0;
            close(fd);
            return -1;
        }
        pm->low = (volatile uint16_t *)p;
    }
    close(fd);
    return 0;
}

#endif
