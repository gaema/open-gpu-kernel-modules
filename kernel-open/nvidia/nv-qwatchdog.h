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
#include <linux/types.h>

struct task_struct;
struct nv_linux_state_s;
typedef struct nv_linux_state_s nv_linux_state_t;

/* AORUS Mode B telemetry S3 (2026-05-08): compact AER snapshot recorded
 * at moment of last Q-watchdog detection. Populated atomically by
 * tb_egpu_dump_aer_trigger_event() via its `out` parameter. Exposed to
 * userspace via tb_egpu_qwatchdog_last_aer_summary sysfs. */
struct tb_egpu_qwatchdog_aer_snapshot
{
    u32 gpu_aer_uesta;
    u32 gpu_aer_cesta;
    u32 br_aer_uesta;
    u32 br_aer_cesta;
    u32 root_aer_uesta;
    u32 root_aer_cesta;
    u32 root_rootsta;
    u16 dpc_status;
    u8  valid;  /* 0 = never populated; 1 = populated at least once */
};

struct tb_egpu_qwatchdog
{
    struct task_struct *thread;
    atomic_t            cycles;
    atomic_t            detections;

    /* S3 telemetry — populated on detection events. Read-only once set. */
    unsigned long       last_detection_jiffies;
    u32                 last_pmc_boot_0;
    struct tb_egpu_qwatchdog_aer_snapshot last_aer;
};

int  tb_egpu_qwatchdog_init(nv_linux_state_t *nvl);
void tb_egpu_qwatchdog_stop(nv_linux_state_t *nvl);

#endif /* _NV_QWATCHDOG_H_ */
