/*
 * mscp.h - software MSCP disk controller (UDA50-compatible UQSSP port) for
 * pdp11-hostd. The PL (mscp.vhd) carries only the IP/SA registers and the
 * BR5 interrupt at o"772150"; the controller runs here, against the guest's
 * own memory. See mscp.c's header.
 */

#ifndef MSCP_H
#define MSCP_H

#include <stdint.h>
#include <stddef.h>

#define MSCP_NUNITS 4           /* DU0..DU3 */

/* ---- provided by pdp11-hostd.c: the DU drives' backing images ---- */

/* Capacity of unit's image in 512-byte blocks, or -1 if nothing is loaded.
 * *ro = image is read-only (write protected), *gen changes whenever the
 * unit's image is loaded, swapped or unloaded. */
long long hostd_du_info(int unit, int *ro, unsigned *gen);

/* Block I/O on unit's image under the image lock. 0 = ok, -errno on error. */
int hostd_du_io(int unit, int write, uint32_t lbn, void *buf, uint32_t nbytes);

/* DU images are written back lazily (no O_SYNC). Flush one unit (-1 = all)
 * to the SD card now; and the periodic check that flushes once the disk has
 * been idle 200 ms or 1 s has passed since the last flush. */
int  hostd_du_flush(int unit);
void hostd_du_maybe_sync(void);

/* ---- lifecycle ---- */

/* Pick the drive type reported for every DU unit ("ra81", "ra82", "ra90",
 * "ra92", "rd54"). Must be called before mscp_setup(). 0 ok, -1 unknown. */
int  mscp_set_drive_type(const char *name);

/* Microseconds to wait before posting each END packet (default 0). */
void mscp_set_resp_delay(unsigned us);

/* Log every command/response and dump the rings when the host goes quiet. */
void mscp_set_trace(int on);

/* Map the mscp.vhd registers and the guest memory window. -1 if this
 * bitstream has no MSCP port (have_mscp=0): not an error. */
int  mscp_setup(void);
void *mscp_thread(void *arg);
void mscp_stop(void);
int  mscp_present(void);

/* "MSCP" object contents (no braces) for /status. */
size_t mscp_status_json(char *b, size_t n);

#endif
