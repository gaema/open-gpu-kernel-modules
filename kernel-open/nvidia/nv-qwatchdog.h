/*
 * nv-qwatchdog.h — AORUS Lever Q-watchdog (Phase 1c B4, 2026-05-05)
 *
 * Per-device kthread that periodically probes NV_PMC_BOOT_0 via direct
 * volatile MMIO. On 0xFFFFFFFF (dead bus), declares the GPU disconnected
 * via os_pci_set_disconnected — same kernel-side propagation Q-active
 * uses, but driven from an active heartbeat that runs even when no
 * userspace ioctl path is reading registers.
 *
 * See nv-qwatchdog.c for design rationale, scope, and lifecycle notes.
 */

#ifndef _NV_QWATCHDOG_H_
#define _NV_QWATCHDOG_H_

#include <linux/atomic.h>

struct task_struct;
struct nv_linux_state_s;
typedef struct nv_linux_state_s nv_linux_state_t;

struct tb_egpu_qwatchdog
{
    struct task_struct *thread;
    atomic_t            cycles;
    atomic_t            detections;
};

int  tb_egpu_qwatchdog_init(nv_linux_state_t *nvl);
void tb_egpu_qwatchdog_stop(nv_linux_state_t *nvl);

#endif /* _NV_QWATCHDOG_H_ */
