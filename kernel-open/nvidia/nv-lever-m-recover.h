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
#include <linux/pci.h>

struct nv_linux_state_s;
typedef struct nv_linux_state_s nv_linux_state_t;

struct tb_egpu_lever_m_recover
{
    /* Recovery action serialised via this work item. Triggered by either
     * the post-rmInit-FAIL hook (Commit 3) or the AER error_detected
     * NEED_RESET path (Commit 3 H4). Handler now performs real
     * pci_reset_bus on the upstream bridge. */
    struct work_struct  reset_work;

    /* pdev refcounted at trigger time (pci_dev_get); released at handler
     * completion (pci_dev_put). Lets the work handler reach the device
     * without traversing nvl from container_of. */
    struct pci_dev     *pdev_for_work;

    /* Re-entry guard. Set on schedule_work, cleared at end of handler.
     * Prevents recovery storms if multiple triggers fire simultaneously. */
    atomic_t            in_progress;

    /* Cumulative counters for visibility. Read-only via sysfs. */
    atomic_t            fire_count;       /* schedule_work invocations */
    atomic_t            success_count;    /* recoveries that completed */
    atomic_t            surrender_count;  /* MaxAttempts exhaustions */

    /* Last fire timestamp (jiffies) — also used by H2 rate-limit gate
     * (NVreg_TbEgpuLeverMMinAttemptIntervalMs). */
    unsigned long       last_fire_jiffies;

    /* Per-pdev attempt counter — current burst, resets to 0 on
     * successful slot_reset/resume (H1), or after
     * NVreg_TbEgpuLeverMSurrenderResetSec idle since last_fire_jiffies. */
    atomic_t            attempt_count;
};

/* Module parameter externs — defined in nv-lever-m-recover.c, referenced
 * from nv-pci.c (H4 error_detected gates) and from this file. */
extern unsigned int NVreg_TbEgpuLeverMRecoverEnable;
extern unsigned int NVreg_TbEgpuLeverMMaxAttempts;
extern unsigned int NVreg_TbEgpuLeverMResetSettleMs;
extern unsigned int NVreg_TbEgpuLeverMMinAttemptIntervalMs;
extern unsigned int NVreg_TbEgpuLeverMSurrenderResetSec;
extern unsigned int NVreg_TbEgpuLeverMTestForceTrigger;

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

/* Commit 3 (Patch 0024): post-rmInit-FAIL trigger.
 *
 * Called from nv_start_device() immediately after rm_init_adapter
 * returns failure. Reads WPR2 status; if non-zero AND Lever M-recover
 * is enabled, runs the H1/H2 gates and schedules the recovery work.
 * Returns 0 in all cases (caller continues to its existing failure
 * path; recovery happens asynchronously via the workqueue). */
int  tb_egpu_lever_m_trigger_post_rminit_fail(nv_linux_state_t *nvl);

/* Commit 3: emit a uevent to userspace with TB_EGPU_GPU_STATE=<state>.
 * `state` should be one of "READY", "RECOVERING", "PERMANENT_FAIL".
 * Used by udev rules / userspace subscribers to react to recovery
 * lifecycle events. */
void tb_egpu_lever_m_emit_uevent(struct pci_dev *pdev, const char *state);

/* Commit 3 (H4): pci_error_handlers slot_reset / resume helpers.
 * Called from nv-pci.c thin dispatchers (nv_pci_slot_reset / nv_pci_resume)
 * registered in nv_pci_err_handlers. */
pci_ers_result_t tb_egpu_lever_m_slot_reset(struct pci_dev *pdev);
void              tb_egpu_lever_m_slot_reset_resume(struct pci_dev *pdev);

/* Patch 0028 (2026-05-08): hook for nv.c's post-rmInit-OK site.
 * Resets attempt_count to 0 — verified end-to-end recovery. Safe to
 * call on every successful adapter init (idempotent on cold boot). */
void tb_egpu_lever_m_record_post_rminit_ok(nv_linux_state_t *nvl);

/* Patch 0030 (2026-05-08): pdev-based DIAG dump for cross-module callers
 * (UVM module specifically). Same state capture as tb_egpu_lever_m_diag_dump
 * but takes pci_dev directly rather than nv_linux_state_t. Output uses an
 * [UVM-DIAG] tag to distinguish from /dev/nvidia0-side [DIAG] events. */
void tb_egpu_lever_m_diag_dump_pdev(struct pci_dev *pdev, const char *site);

/* Patch 0029 (2026-05-08): close-path DIAG marker.
 *
 * Extends the open-side DIAG infrastructure (probe-end / startdev-entry
 * / pre-rmInit / post-rmInit-{OK,FAIL}) into the close path. Lets us
 * capture state diff across the open->work->close->reopen lifecycle,
 * which is what we need to diagnose the close-path-bug class
 * (architecture.md Problem 2 + Problem 4).
 *
 * Behaviour:
 *   - Always emits a one-line marker logging usage_count at the site.
 *   - On the "last close" path (usage_count==0 after decrement, or about
 *     to be 0 going in), additionally calls tb_egpu_lever_m_diag_dump
 *     and tb_egpu_dump_aer_trigger_event for full state + AER capture.
 *   - Cheap when the call is NOT a last-close (e.g. persistenced still
 *     holds an fd) — just one printk line.
 *
 * Sites (called from nv.c):
 *   - close-entry      — entry of nvidia_close_callback
 *   - pre-stop         — after usage_count decremented to 0, before nv_stop_device
 *   - post-shutdown    — inside nv_stop_device after rm_disable/nv_shutdown_adapter
 *   - close-exit       — end of nvidia_close_callback
 *
 * `is_last_close` parameter — caller's determination. true means do
 * full DIAG + AER dump. false means just the marker line.
 */
void tb_egpu_lever_m_close_path_diag(nv_linux_state_t *nvl,
                                    const char *site,
                                    long usage_count,
                                    bool is_last_close);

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
