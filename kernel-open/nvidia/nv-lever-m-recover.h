/*
 * nv-lever-m-recover.h — AORUS Lever M-recover scaffolding
 *  (Phase 4, design 2026-05-06)
 *
 * Per-device state for in-driver recovery via the kernel's
 * pci_error_handlers framework + upstream-bridge bus reset. This header
 * publishes the opaque struct + init/stop prototypes so nv-pci.c can
 * embed a forward-declared pointer in nv_linux_state_t without pulling
 * the implementation surface into common headers.
 *
 * Scope of THIS scaffolding (Commit 1 of patch 0016):
 *   - per-pdev struct allocation + free
 *   - module parameters (kill switch, max attempts, settle delay)
 *   - sysfs counters (fires, successes, surrenders, last_fire_jiffies)
 *   - workqueue allocation (one work_struct per pdev)
 *   - NO behaviour change — the work handler is a no-op stub
 *
 * Subsequent commits (2, 3) add probe-time WPR2 detection, the actual
 * pci_reset_bus() recovery action, and the runtime AER callback path.
 *
 * See docs/lever-M-recover-design.md for the full design.
 */

#ifndef _NV_LEVER_M_RECOVER_H_
#define _NV_LEVER_M_RECOVER_H_

#include <linux/atomic.h>
#include <linux/workqueue.h>
#include <linux/types.h>

struct nv_linux_state_s;
typedef struct nv_linux_state_s nv_linux_state_t;

struct tb_egpu_lever_m_recover
{
    /* Recovery action serialised via this work item. Triggered by either
     * the probe-time WPR2 detection path (commit 2) or the runtime AER
     * error_detected callback (commit 3). For now: no-op stub. */
    struct work_struct  reset_work;

    /* Re-entry guard. Set on schedule_work, cleared at end of handler.
     * Prevents recovery storms if multiple triggers fire simultaneously. */
    atomic_t            in_progress;

    /* Cumulative counters for visibility. Read-only via sysfs. */
    atomic_t            fire_count;       /* schedule_work invocations */
    atomic_t            success_count;    /* recoveries that completed */
    atomic_t            surrender_count;  /* MaxAttempts exhaustions */

    /* Last fire timestamp (jiffies) — userspace can compute "is recovery
     * happening NOW" by comparing to current jiffies. */
    unsigned long       last_fire_jiffies;

    /* Per-pdev attempt counter — current burst, resets on success. */
    unsigned int        attempt_count;
};

/* Lifecycle */
int  tb_egpu_lever_m_recover_init(nv_linux_state_t *nvl);
void tb_egpu_lever_m_recover_stop(nv_linux_state_t *nvl);

/* Probe-time WPR2-stuck detection (Commit 2 of patch 0016).
 *
 * Reads the GSP MMU WPR2 status register at BAR0 + 0x88a828
 * (NV_HUBMMU0_PRI_BASE + NV_HUBMMU_PRI_MMU_WPR2_ADDR_HI on Blackwell
 * GB100/GB202). If bits [31:4] are non-zero, WPR2 is stuck up from a
 * previous boot cycle and GSP boot will fail (see H13 in
 * docs/reliability-hypothesis-ledger.md).
 *
 * Detection-only in this commit — increments lever_m->fire_count and
 * logs a marker. No recovery action; probe continues normally. The
 * existing failure path (rm_init_adapter returns error in nv_start_device,
 * L4 helper aorus-egpu-wpr2-recovery.service does the recovery) is
 * unchanged. Provides real-world fire rate via sysfs counter.
 *
 * Commit 3 will replace the no-op recovery action with pci-level
 * remove + rescan + reset, eliminating the userspace race per
 * docs/lever-M-recover-design.md.
 *
 * Caller must pass the BAR0 physical address (from nv->bars[REGS]).
 * Function does its own temporary ioremap+iounmap; safe to call any
 * time after pci_enable_device has succeeded and the BAR address is
 * known. Cheap (~1 register read).
 *
 * Returns: NV_TRUE if WPR2 detected up, NV_FALSE if clear or any other
 *          error (e.g. ioremap failed). Either way, probe should
 *          continue — return value is informational.
 */
bool tb_egpu_lever_m_check_wpr2_at_probe(nv_linux_state_t *nvl,
                                        u64 bar0_phys_addr);

/* Diagnostic telemetry for Commit 3 design (2026-05-06).
 *
 * Reads NV_PMC_BOOT_0 (bus-alive sanity, BAR0+0) and
 * NV_HUBMMU_PRI_MMU_WPR2_ADDR_HI (BAR0+0x88a828) at multiple driver
 * lifecycle points; logs each at NV_DBG_ERRORS so the timeline is
 * visible at default verbosity. Also logs upstream bridge BDF (Commit 3
 * reset target candidate). This is instrumentation-only — no behaviour
 * change, no recovery action.
 *
 * Goal: after one reboot with this diagnostic, dmesg `[DIAG]` markers
 * conclusively answer "where in the lifecycle should Commit 3 hook the
 * trigger?" — by showing timeline of WPR2 register state across:
 *   - nv_pci_probe entry (post pci_enable_device)
 *   - nv_pci_probe end (post BAR0 mapping; current Commit 2 site)
 *   - nv_start_device entry (open path)
 *   - nv_start_device just before rm_init_adapter
 *
 * Caller passes `site` as a short string label (e.g. "probe-entry").
 * The helper handles bar0_phys_addr=0 / nvl=NULL gracefully.
 *
 * After Commit 3 design is finalised, this diagnostic is removed; or
 * alternatively kept as a NVreg_TbEgpuLeverMDiagEnable opt-in.
 */
void tb_egpu_lever_m_diag_dump(nv_linux_state_t *nvl, const char *site);

/* AORUS Mode B telemetry S1 (2026-05-08): trigger-event AER capture.
 * Reactive helper called from Q-watchdog detection and AER error_detected
 * callback. Walks GPU -> bridge -> root_port (via aorus_walk_to_root_port
 * in the .c file), dumps full AER + DPC + link state in one printk block.
 * `out` (optional) receives a compact snapshot for sysfs persistence (S3). */
struct pci_dev;
struct tb_egpu_qwatchdog_aer_snapshot;  /* full def in nv-qwatchdog.h */
void tb_egpu_dump_aer_trigger_event(struct pci_dev *gpu_pdev,
                                   const char *trigger,
                                   struct tb_egpu_qwatchdog_aer_snapshot *out);

#endif /* _NV_LEVER_M_RECOVER_H_ */
