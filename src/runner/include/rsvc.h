/* rsvc.h — runner side of the "runner services" swilib entry (protocol: rsvc_proto.h; src/dev/rsvc*.c).
 * Everything here runs on thread F (an HLE stub), except the CPU worker thread of rsvc_cpu.c, which never touches
 * guest memory (it works on host copies). */
#pragma once
#include "el71.h"
#include "rsvc_proto.h"

/* ELF-accessible memory: reads A0000000..AFFFFFFF (flash constants too), writes A8000000..AFFFFFFF; mapped with
 * the needed protection right now (mem.c / mmu.c).  len 0 is fine. */
bool rsvc_rd(uint32_t addr, uint32_t len);
bool rsvc_wr(uint32_t addr, uint32_t len);
/* 0-terminated string in readable ELF memory, at most max-1 bytes; copied into out.  -RSVC_EFAULT /
 * -RSVC_ENAMETOOLONG / 0 */
int rsvc_str(uint32_t addr, char *out, unsigned max);

/* services: op dispatch (r = guest registers: r[0] = op, r[1..3] = a1..a3; set r[0] (and r[1] for 64-bit)) */
void rsvc_fs_call(cpu_regs_t *r);
void rsvc_net_call(cpu_regs_t *r);
void rsvc_cpu_call(cpu_regs_t *r);
bool rsvc_fs_available(void);
bool rsvc_net_available(void);
unsigned rsvc_fs_max(void);
unsigned rsvc_net_max(void);
unsigned rsvc_cpu_max_jobs(void);
void rsvc_fs_fini(void);
void rsvc_net_fini(void);
void rsvc_cpu_fini(void);
/* gamepad (rsvc_pad.c over dev/btpad.c) */
int32_t rsvc_pad_call(uint32_t op, uint32_t a1, uint32_t a2, uint32_t a3);
bool rsvc_pad_available(void);

/* game overlay (rsvc_ovl.c) */
int32_t rsvc_ovl_call(uint32_t op, uint32_t a1, uint32_t a2, uint32_t a3);
bool rsvc_ovl_available(void);
void rsvc_ovl_init(bool off);          /* device init: the Xbox-button hook */
void rsvc_ovl_fini(void);              /* finishes a running recording */
bool rsvc_ovl_grabbed(void);           /* thread F: the overlay is open (rsvc_pad: games see an idle pad) */
int  rsvc_ovl_rec_active(void);        /* any thread: recording (fb.c: the REC dot on the panel) */
void rsvc_ovl_test_reset(void);

/* entry (tests call it directly) */
void rsvc_call(cpu_regs_t *r);
void rsvc_poke(void);

/* present: state for tests */
int rsvc_present_state(void);      /* 1 acquired, 0 not, -RSVC_EPIPE taken back */

/* inflate (rsvc_inflate.c): returns 0 / -RSVC_EBADMSG / -RSVC_ENOSPC; *out_len, *in_used set */
int rsvc_inflate(const uint8_t *in, uint32_t in_len, uint8_t *out, uint32_t out_cap, int format,
                 uint32_t *out_len, uint32_t *in_used);
