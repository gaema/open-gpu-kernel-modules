/*
 * nv-lever-m-recover.c — AORUS Lever M-recover scaffolding
 *  (Phase 4 / Lever M-recover, 2026-05-06)
 *
 * In-driver recovery state machine for two failure paths:
 *
 *   1. Boot-time WPR2-stuck (cold-cold-boot WPR2 persists across power
 *      cycle, blocking GSP boot). Detected at probe time via direct
 *      MMIO read of NV_HUBMMU0_PRI_BASE + NV_HUBMMU_PRI_MMU_WPR2_ADDR_HI
 *      (BAR0 offset 0x88a828 on Blackwell GB100/GB202). Triggers
 *      pci_reset_bus() on the upstream Thunderbolt switch downstream
 *      port (0000:03:00.0 on this hardware), then EPROBE_DEFER for
 *      kernel re-probe.
 *
 *   2. Runtime AER errors (PCIe link drop / link errors). Detected via
 *      the pci_error_handlers callback machinery already scaffolded in
 *      Lever M-base (patch 0007). error_detected returns NEED_RESET;
 *      kernel does the bus reset; slot_reset/resume callbacks run our
 *      re-init logic.
 *
 * THIS COMMIT (1 of 3) is scaffolding only — per-pdev struct, module
 * params, sysfs counters, workqueue plumbing. The work handler is a
 * no-op stub. error_detected still returns DISCONNECT (Lever M-base
 * behaviour). Probe path is unmodified.
 *
 * Empirical justification:
 *   archive/boot-recovery-fail-2026-05-06-125648/ — the L4 helper
 *   (Lever R Tier 1 v3) is structurally race-prone with userspace
 *   bind-retriers (nvidia-persistenced opens /dev/nvidia0 every ~10s,
 *   each open triggers _kgspBootGspRm against unsettled GSP state).
 *   Single-arbiter recovery is only achievable in the driver itself.
 *
 * Sovereign layer:
 *   L1 — this is THE destination. Retires aorus-egpu-wpr2-recovery
 *   (L4 helper) per docs/service-retirement-roadmap.md upon n>=10
 *   PROVEN cold-cold-boot reproductions through this in-driver path.
 *
 * Tier 2 features (kobject_uevent state emission, more granular
 * counters) layered on top after PROVEN.
 *
 * See docs/lever-M-recover-design.md for full design.
 */

#include "nv-lever-m-recover.h"
#include "nv-linux.h"
#include "nv-pci-types.h"
#include "nv-qwatchdog.h"  /* tb_egpu_qwatchdog_aer_snapshot */

#include <linux/module.h>
#include <linux/workqueue.h>
#include <linux/atomic.h>
#include <linux/jiffies.h>
#include <linux/sysfs.h>
#include <linux/slab.h>
#include <linux/device.h>
#include <linux/io.h>      /* ioremap, ioread32, iounmap */
#include <linux/types.h>
#include <linux/pci.h>
#include <linux/pci_regs.h>
#include <linux/fs.h>      /* kernel_read_file_from_path */
#include <linux/kernel_read_file.h>
#include <linux/vmalloc.h>
#include <linux/delay.h>   /* msleep */
#include <linux/kobject.h> /* kobject_uevent_env */

/* WPR2 status register: NV_HUBMMU0_PRI_BASE + NV_HUBMMU_PRI_MMU_WPR2_ADDR_HI
 * for Blackwell GB100/GB202 (per published headers
 * src/common/inc/swref/published/blackwell/gb100/{hwproject.h,
 * dev_hubmmu_base.h}). DRF field _VAL is bits [31:4]; non-zero means
 * WPR2 is up. */
#define TB_EGPU_LEVER_M_WPR2_REG_OFFSET   0x88a828u
#define TB_EGPU_LEVER_M_WPR2_VAL_MASK     0xfffffff0u    /* bits 31:4 */

/* Module parameters — kill switch + tunables. Default-OFF in Commit 3
 * (Patch 0024) per the storm postmortem: validate Enable=1 cmdline
 * override BEFORE flipping the default, then only after n>=10 PROVEN
 * cold-cold-boot recoveries. The kill-switch file at
 * /var/lib/aorus-egpu/lever-m-killswitch (read at module init) is the
 * persistent layer; this module param is the runtime layer.
 */
unsigned int NVreg_TbEgpuLeverMRecoverEnable = 0;
module_param(NVreg_TbEgpuLeverMRecoverEnable, uint, 0644);
MODULE_PARM_DESC(NVreg_TbEgpuLeverMRecoverEnable,
    "AORUS Lever M-recover: enable in-driver recovery (0=off default Patch 0024, 1=engage; killswitch file at /var/lib/aorus-egpu/lever-m-killswitch overrides to 0 if present and content is '0')");

unsigned int NVreg_TbEgpuLeverMMaxAttempts = 3;
module_param(NVreg_TbEgpuLeverMMaxAttempts, uint, 0644);
MODULE_PARM_DESC(NVreg_TbEgpuLeverMMaxAttempts,
    "AORUS Lever M-recover: max bus-reset attempts per burst before surrendering (H1; default 3). Counter resets on successful recovery or after NVreg_TbEgpuLeverMSurrenderResetSec idle.");

unsigned int NVreg_TbEgpuLeverMResetSettleMs = 500;
module_param(NVreg_TbEgpuLeverMResetSettleMs, uint, 0644);
MODULE_PARM_DESC(NVreg_TbEgpuLeverMResetSettleMs,
    "AORUS Lever M-recover: settle delay (ms) after bus reset before re-checking (default 500)");

/* H2 (rate limit) — refuse to schedule another attempt if the previous
 * fire was less than this many ms ago. Defends against AER storms and
 * recovery storms (the 2026-05-06 21-attempt-in-4-min incident). */
unsigned int NVreg_TbEgpuLeverMMinAttemptIntervalMs = 30000;
module_param(NVreg_TbEgpuLeverMMinAttemptIntervalMs, uint, 0644);
MODULE_PARM_DESC(NVreg_TbEgpuLeverMMinAttemptIntervalMs,
    "AORUS Lever M-recover (H2): min interval (ms) between recovery attempts (default 30000 = 30s). Earlier triggers are rate-limited and DISCONNECT'd.");

/* H1 (burst boundary) — if the last fire was longer than this many
 * seconds ago, treat the new trigger as a fresh burst and reset
 * attempt_count to 0. Prevents one-fire-per-day from accumulating. */
unsigned int NVreg_TbEgpuLeverMSurrenderResetSec = 300;
module_param(NVreg_TbEgpuLeverMSurrenderResetSec, uint, 0644);
MODULE_PARM_DESC(NVreg_TbEgpuLeverMSurrenderResetSec,
    "AORUS Lever M-recover (H1): seconds of idle after last fire before attempt_count resets to 0 (default 300 = 5min)");

/* Test-only: deliberately force the post-rmInit-FAIL trigger to fire
 * even when WPR2 is clear. Used in Phase 3 to exercise the recovery
 * path without waiting for natural occurrence. Default 0 (disabled). */
unsigned int NVreg_TbEgpuLeverMTestForceTrigger = 0;
module_param(NVreg_TbEgpuLeverMTestForceTrigger, uint, 0644);
MODULE_PARM_DESC(NVreg_TbEgpuLeverMTestForceTrigger,
    "AORUS Lever M-recover (test only): force post-rmInit-FAIL trigger to fire even when WPR2 is clear (default 0; set 1 to exercise recovery in Phase 3)");

/* G3-H (2026-05-07): Match Windows AER configuration.
 *
 * Empirical (windows-test/powershell-cmds.txt 2026-05-07):
 *   Windows DEVPKEY_PciDevice_Uncorrectable_Error_Mask = 0
 *
 * Linux observed (archive/gen3-fail-2026-05-07-165158, port-A and port-B
 * boots): GPU_AER_UncMsk = 0x00400000 (bit 22 = Uncorrectable Internal
 * Error MASKED). When Internal Error fires, masking demotes it to
 * Advisory Non-Fatal (Cor bit 13 = 0x00002000) — observed at every
 * probe-end. Header Log is bypassed.
 *
 * Setting UncMask = 0 lets Internal Error fire as Uncorrectable Non-Fatal,
 * which:
 *   - Triggers standard AER recovery flow (pci_error_handlers callbacks)
 *   - Hooks into our Lever M-recover state machine via slot_reset/resume
 *   - Populates Header Log with the offending TLP for diagnosis
 *
 * Default-on. Disable via NVreg_TbEgpuUncMaskClearEnable=0 if it causes
 * regressions. Task #106. */
unsigned int NVreg_TbEgpuUncMaskClearEnable = 0;
module_param(NVreg_TbEgpuUncMaskClearEnable, uint, 0644);
MODULE_PARM_DESC(NVreg_TbEgpuUncMaskClearEnable,
    "AORUS G3-H: clear GPU AER UncMask at probe to match Windows (1=on default, 0=off)");

/* H3 (kill-switch persistence) — read the persistent kill-switch file
 * at /var/lib/aorus-egpu/lever-m-killswitch.
 *
 * Returns:
 *   0 — file present and content begins with '0' → kill switch ENGAGED
 *   1 — file present and content begins with '1' → kill switch released
 *  -1 — file absent or unreadable → no override (use module param as-is)
 *
 * Read with hard 16-byte cap to defend against pathological files.
 * kernel_read_file_from_path allocates via vmalloc; we vfree it.
 */
static int tb_egpu_lever_m_read_killswitch_file(void)
{
    void   *buf = NULL;
    size_t  file_size = 0;
    ssize_t bytes;
    int     result = -1;
    char    first;

    bytes = kernel_read_file_from_path(
        "/var/lib/aorus-egpu/lever-m-killswitch",
        0, &buf, 16, &file_size, READING_UNKNOWN);

    if (bytes < 0 || !buf)
        return -1;

    if (bytes > 0)
    {
        first = ((char *)buf)[0];
        if (first == '0')
            result = 0;
        else if (first == '1')
            result = 1;
    }

    vfree(buf);
    return result;
}

/* H4 (uevent emission) — emit TB_EGPU_GPU_STATE=<state> uevent on the
 * pdev's kobject. Used to notify userspace subscribers (udev rules,
 * services) of recovery lifecycle transitions. */
void tb_egpu_lever_m_emit_uevent(struct pci_dev *pdev, const char *state)
{
    char  envbuf[64];
    char *envp[2] = { envbuf, NULL };

    if (!pdev || !state)
        return;

    /* scnprintf is bounded; envbuf is more than enough for the longest
     * state string ("PERMANENT_FAIL"). */
    (void)scnprintf(envbuf, sizeof(envbuf), "TB_EGPU_GPU_STATE=%s", state);

    (void)kobject_uevent_env(&pdev->dev.kobj, KOBJ_CHANGE, envp);
}
EXPORT_SYMBOL(tb_egpu_lever_m_emit_uevent);

/* Forward decls — referenced by the work handler. Definitions follow. */
static int  tb_egpu_lever_m_apply_killswitch_file(void);

/* The recovery work handler.
 *
 * Triggered via schedule_work from either:
 *   - tb_egpu_lever_m_trigger_post_rminit_fail() (post-rmInit-FAIL path)
 *   - the H4 NEED_RESET path in nv_pci_error_detected (kernel-driven)
 *
 * Performs an upstream-bridge bus reset. The kernel's pci_error_handlers
 * machinery delivers slot_reset / resume callbacks AFTER the reset
 * completes; success accounting + uevent emission happen there.
 *
 * Refcount: pdev_for_work was pinned at trigger via pci_dev_get; we
 * pci_dev_put it before returning.
 */
static void tb_egpu_lever_m_reset_work_handler(struct work_struct *work)
{
    struct tb_egpu_lever_m_recover *lm =
        container_of(work, struct tb_egpu_lever_m_recover, reset_work);
    struct pci_dev *pdev   = lm->pdev_for_work;
    struct pci_dev *bridge = NULL;
    int rc;

    if (!pdev) {
        nv_printf(NV_DBG_ERRORS,
            "AORUS Lever M-recover: reset_work fired but pdev_for_work=NULL; "
            "skipping (recovery aborted)\n");
        atomic_set(&lm->in_progress, 0);
        return;
    }

    bridge = pci_upstream_bridge(pdev);
    if (!bridge) {
        nv_printf(NV_DBG_ERRORS,
            "AORUS Lever M-recover: reset_work — no upstream bridge for %s; "
            "cannot bus-reset; surrendering\n",
            pci_name(pdev));
        atomic_inc(&lm->surrender_count);
        tb_egpu_lever_m_emit_uevent(pdev, "PERMANENT_FAIL");
        goto out_put;
    }

    nv_printf(NV_DBG_ERRORS,
        "AORUS Lever M-recover: bus-reset starting on bridge %s "
        "(GPU=%s; attempt=%d/%u; settle=%ums)\n",
        pci_name(bridge), pci_name(pdev),
        atomic_read(&lm->attempt_count), NVreg_TbEgpuLeverMMaxAttempts,
        NVreg_TbEgpuLeverMResetSettleMs);

    tb_egpu_lever_m_emit_uevent(pdev, "RECOVERING");

    /* Serialise vs the kernel's PCI rescan/remove paths. */
    pci_lock_rescan_remove();
    rc = pci_reset_bus(bridge);
    pci_unlock_rescan_remove();

    /* Settle before any verification; gives the link time to retrain. */
    msleep(NVreg_TbEgpuLeverMResetSettleMs);

    if (rc != 0) {
        nv_printf(NV_DBG_ERRORS,
            "AORUS Lever M-recover: pci_reset_bus(%s) FAILED rc=%d; "
            "emitting PERMANENT_FAIL\n",
            pci_name(bridge), rc);
        atomic_inc(&lm->surrender_count);
        tb_egpu_lever_m_emit_uevent(pdev, "PERMANENT_FAIL");
        goto out_put;
    }

    nv_printf(NV_DBG_ERRORS,
        "AORUS Lever M-recover: pci_reset_bus(%s) OK; dispatching "
        "slot_reset + resume helpers explicitly\n",
        pci_name(bridge));

    /* Patch 0027: pci_reset_bus does NOT dispatch err_handlers->slot_reset
     * or ->resume callbacks — those only fire when the AER subsystem
     * drives recovery via PCI_ERS_RESULT_NEED_RESET. To unify the manual
     * trigger path (post-rmInit-FAIL hook + sysfs force_trigger) with the
     * AER path so both finish recovery accounting — PMC_BOOT_0 verify,
     * success_count++, attempt_count reset to 0, TB_EGPU_GPU_STATE=READY
     * uevent — we invoke our slot_reset helper here, and on RECOVERED
     * also the resume helper. Both helpers handle their own logging and
     * uevent emission. The DISCONNECT branch's surrender accounting is
     * handled inside tb_egpu_lever_m_slot_reset(). */
    {
        pci_ers_result_t rs = tb_egpu_lever_m_slot_reset(pdev);
        if (rs == PCI_ERS_RESULT_RECOVERED) {
            tb_egpu_lever_m_slot_reset_resume(pdev);
        }
    }

out_put:
    pci_dev_put(pdev);
    lm->pdev_for_work = NULL;
    atomic_set(&lm->in_progress, 0);
}

/* Helper — apply the kill-switch file override to NVreg_TbEgpuLeverMRecoverEnable.
 * Called from per-device init AND from any path that wants the persistent
 * file to win over a runtime sysfs param flip. Idempotent. */
static int tb_egpu_lever_m_apply_killswitch_file(void)
{
    int file_state = tb_egpu_lever_m_read_killswitch_file();

    if (file_state == 0 && NVreg_TbEgpuLeverMRecoverEnable != 0)
    {
        nv_printf(NV_DBG_ERRORS,
            "AORUS Lever M-recover: kill-switch file engaged "
            "(/var/lib/aorus-egpu/lever-m-killswitch=0); "
            "overriding NVreg_TbEgpuLeverMRecoverEnable to 0\n");
        NVreg_TbEgpuLeverMRecoverEnable = 0;
    }
    return file_state;
}

/* sysfs counter exposure — per-device, read-only.
 *
 * Userspace can read:
 *   /sys/bus/pci/devices/0000:04:00.0/tb_egpu_lever_m_fires
 *   /sys/bus/pci/devices/0000:04:00.0/tb_egpu_lever_m_successes
 *   /sys/bus/pci/devices/0000:04:00.0/tb_egpu_lever_m_surrenders
 *   /sys/bus/pci/devices/0000:04:00.0/tb_egpu_lever_m_last_fire_jiffies
 *
 * Pattern reused from Lever Q-watchdog patch 0015. Persists for the
 * device's driver-bound lifetime; reset by module reload or device
 * remove.
 */
static ssize_t tb_egpu_lever_m_fires_show(struct device *dev,
                                         struct device_attribute *attr,
                                         char *buf)
{
    struct pci_dev *pdev = to_pci_dev(dev);
    nv_linux_state_t *nvl = pci_get_drvdata(pdev);
    if (!nvl || !nvl->lever_m)
        return scnprintf(buf, PAGE_SIZE, "0\n");
    return scnprintf(buf, PAGE_SIZE, "%d\n", atomic_read(&nvl->lever_m->fire_count));
}

static ssize_t tb_egpu_lever_m_successes_show(struct device *dev,
                                             struct device_attribute *attr,
                                             char *buf)
{
    struct pci_dev *pdev = to_pci_dev(dev);
    nv_linux_state_t *nvl = pci_get_drvdata(pdev);
    if (!nvl || !nvl->lever_m)
        return scnprintf(buf, PAGE_SIZE, "0\n");
    return scnprintf(buf, PAGE_SIZE, "%d\n", atomic_read(&nvl->lever_m->success_count));
}

static ssize_t tb_egpu_lever_m_surrenders_show(struct device *dev,
                                              struct device_attribute *attr,
                                              char *buf)
{
    struct pci_dev *pdev = to_pci_dev(dev);
    nv_linux_state_t *nvl = pci_get_drvdata(pdev);
    if (!nvl || !nvl->lever_m)
        return scnprintf(buf, PAGE_SIZE, "0\n");
    return scnprintf(buf, PAGE_SIZE, "%d\n", atomic_read(&nvl->lever_m->surrender_count));
}

static ssize_t tb_egpu_lever_m_last_fire_jiffies_show(struct device *dev,
                                                     struct device_attribute *attr,
                                                     char *buf)
{
    struct pci_dev *pdev = to_pci_dev(dev);
    nv_linux_state_t *nvl = pci_get_drvdata(pdev);
    if (!nvl || !nvl->lever_m)
        return scnprintf(buf, PAGE_SIZE, "0\n");
    return scnprintf(buf, PAGE_SIZE, "%lu\n", nvl->lever_m->last_fire_jiffies);
}

static DEVICE_ATTR(tb_egpu_lever_m_fires, 0444,
                   tb_egpu_lever_m_fires_show, NULL);
static DEVICE_ATTR(tb_egpu_lever_m_successes, 0444,
                   tb_egpu_lever_m_successes_show, NULL);
static DEVICE_ATTR(tb_egpu_lever_m_surrenders, 0444,
                   tb_egpu_lever_m_surrenders_show, NULL);
static DEVICE_ATTR(tb_egpu_lever_m_last_fire_jiffies, 0444,
                   tb_egpu_lever_m_last_fire_jiffies_show, NULL);

/* Patch 0026 (Phase 3 test path) — write-only sysfs trigger.
 *
 *   echo 1 > /sys/bus/pci/devices/0000:04:00.0/tb_egpu_lever_m_force_trigger
 *
 * Calls tb_egpu_lever_m_trigger_post_rminit_fail() directly, as if the
 * post-rmInit-FAIL hook in nv.c had fired. The trigger function still
 * applies all H1/H2/Enable gates internally; if Enable=0 it's a no-op,
 * if rate-limited it defers, etc. Combined with NVreg_TbEgpuLever-
 * MTestForceTrigger=1 (which overrides the WPR2-clear branch inside
 * the trigger function), this exercises the full recovery path on a
 * healthy system without having to deliberately fail rm_init_adapter.
 *
 * Mode 0200 (root write only). Writing 0 is a no-op so the file can
 * be safely tab-completed/echoed without firing.
 */
static ssize_t tb_egpu_lever_m_force_trigger_store(struct device *dev,
                                                  struct device_attribute *attr,
                                                  const char *buf, size_t count)
{
    struct pci_dev *pdev = to_pci_dev(dev);
    nv_linux_state_t *nvl;
    unsigned long val;
    int rc;

    if (!pdev)
        return -ENODEV;

    nvl = pci_get_drvdata(pdev);
    if (!nvl)
        return -ENODEV;

    rc = kstrtoul(buf, 0, &val);
    if (rc != 0)
        return rc;

    if (val == 0)
        return count;

    nv_printf(NV_DBG_ERRORS,
        "AORUS Lever M-recover: sysfs force_trigger fired (val=%lu) — "
        "invoking trigger as if from post-rmInit-FAIL\n", val);
    (void)tb_egpu_lever_m_trigger_post_rminit_fail(nvl);

    return count;
}

static DEVICE_ATTR(tb_egpu_lever_m_force_trigger, 0200,
                   NULL, tb_egpu_lever_m_force_trigger_store);

/* Diagnostic telemetry helper (2026-05-06).
 *
 * Reads PMC_BOOT_0 (bus-alive sanity) and WPR2_ADDR_HI (stuck check) via
 * temporary ioremap, logs both at NV_DBG_ERRORS along with upstream
 * bridge BDF. Called from 4 lifecycle points to build a timeline that
 * conclusively determines where Commit 3 should hook its trigger.
 *
 * After Commit 3 design is finalised, this diagnostic is removed or
 * gated behind a kill switch. For now it's always-on — no perf concern,
 * runs ~4 times per boot + once per persistenced retry.
 */
/* AORUS Mode B telemetry helpers (S1, 2026-05-08).
 * Walker: walks pci_upstream_bridge from `start` until it finds a device
 * whose Express type is ROOT_PORT, or runs out of parents. Returns NULL
 * if not found within 8 hops. Fixes the original "one-hop" bug that
 * landed on the AORUS hub upstream port instead of the host root port. */
static struct pci_dev *aorus_walk_to_root_port(struct pci_dev *start)
{
    struct pci_dev *p = start;
    int hops = 0;
    while (p && hops < 8) {
        if (pci_pcie_type(p) == PCI_EXP_TYPE_ROOT_PORT)
            return p;
        p = pci_upstream_bridge(p);
        hops++;
    }
    return NULL;
}

/* Read DPC capability registers if present. */
static void aorus_read_dpc_state(struct pci_dev *pdev,
                                  bool *present_out,
                                  u16 *dpc_status_out,
                                  u16 *dpc_ctl_out)
{
    int dpc_pos;
    u16 stat = 0, ctl = 0;
    *present_out = false;
    *dpc_status_out = 0;
    *dpc_ctl_out = 0;
    if (!pdev) return;
    dpc_pos = pci_find_ext_capability(pdev, PCI_EXT_CAP_ID_DPC);
    if (!dpc_pos) return;
    *present_out = true;
    (void)pci_read_config_word(pdev, dpc_pos + 0x04, &ctl);
    (void)pci_read_config_word(pdev, dpc_pos + 0x06, &stat);
    *dpc_ctl_out = ctl;
    *dpc_status_out = stat;
}

/* Read full AER status set for a device. */
static void aorus_read_aer_full(struct pci_dev *pdev, int *pos_out,
                                 u32 *uesta, u32 *uemsk, u32 *uesvrt,
                                 u32 *cesta, u32 *cemsk,
                                 u32 hdrlog[4],
                                 u32 *rootcmd, u32 *rootsta, u32 *errsrc)
{
    *pos_out = 0;
    *uesta = *uemsk = *uesvrt = *cesta = *cemsk = 0;
    if (hdrlog) { hdrlog[0] = hdrlog[1] = hdrlog[2] = hdrlog[3] = 0; }
    if (rootcmd) *rootcmd = 0;
    if (rootsta) *rootsta = 0;
    if (errsrc)  *errsrc  = 0;
    if (!pdev) return;
    *pos_out = pci_find_ext_capability(pdev, PCI_EXT_CAP_ID_ERR);
    if (!*pos_out) return;
    (void)pci_read_config_dword(pdev, *pos_out + PCI_ERR_UNCOR_STATUS, uesta);
    (void)pci_read_config_dword(pdev, *pos_out + PCI_ERR_UNCOR_MASK,   uemsk);
    (void)pci_read_config_dword(pdev, *pos_out + PCI_ERR_UNCOR_SEVER,  uesvrt);
    (void)pci_read_config_dword(pdev, *pos_out + PCI_ERR_COR_STATUS,   cesta);
    (void)pci_read_config_dword(pdev, *pos_out + PCI_ERR_COR_MASK,     cemsk);
    if (hdrlog) {
        (void)pci_read_config_dword(pdev, *pos_out + PCI_ERR_HEADER_LOG + 0,  &hdrlog[0]);
        (void)pci_read_config_dword(pdev, *pos_out + PCI_ERR_HEADER_LOG + 4,  &hdrlog[1]);
        (void)pci_read_config_dword(pdev, *pos_out + PCI_ERR_HEADER_LOG + 8,  &hdrlog[2]);
        (void)pci_read_config_dword(pdev, *pos_out + PCI_ERR_HEADER_LOG + 12, &hdrlog[3]);
    }
    if (rootcmd) (void)pci_read_config_dword(pdev, *pos_out + PCI_ERR_ROOT_COMMAND, rootcmd);
    if (rootsta) (void)pci_read_config_dword(pdev, *pos_out + PCI_ERR_ROOT_STATUS, rootsta);
    if (errsrc)  (void)pci_read_config_dword(pdev, *pos_out + PCI_ERR_ROOT_ERR_SRC, errsrc);
}

/* AORUS Mode B telemetry S1 (2026-05-08): trigger-event AER capture.
 * Walks GPU -> immediate bridge -> true root port (via walker), reads
 * full AER + DPC + link state, emits one printk block. */
void tb_egpu_dump_aer_trigger_event(struct pci_dev *gpu_pdev,
                                   const char *trigger,
                                   struct tb_egpu_qwatchdog_aer_snapshot *out)
{
    struct pci_dev *bridge, *root;
    u16 gpu_lnksta = 0xffff, br_lnksta = 0xffff, root_lnksta = 0xffff;
    u16 gpu_devsta = 0xffff, br_devsta = 0xffff, root_devsta = 0xffff;
    int gpu_aer_pos = 0, br_aer_pos = 0, root_aer_pos = 0;
    u32 gpu_uesta=0, gpu_uemsk=0, gpu_uesvrt=0, gpu_cesta=0, gpu_cemsk=0;
    u32 gpu_hdrlog[4] = {0,0,0,0};
    u32 br_uesta=0, br_uemsk=0, br_uesvrt=0, br_cesta=0, br_cemsk=0;
    u32 root_uesta=0, root_uemsk=0, root_uesvrt=0, root_cesta=0, root_cemsk=0;
    u32 root_rootcmd=0, root_rootsta=0, root_errsrc=0;
    bool dpc_present = false;
    u16  dpc_status = 0, dpc_ctl = 0;
    const char *trig = trigger ? trigger : "?";

    if (!gpu_pdev) {
        pr_info("AORUS Mode-B Trigger [event=%s]: gpu_pdev=NULL\n", trig);
        return;
    }

    bridge = pci_upstream_bridge(gpu_pdev);
    /* Walk to TRUE host root port, not just immediate grandparent. */
    root   = aorus_walk_to_root_port(gpu_pdev);

    (void)pcie_capability_read_word(gpu_pdev, PCI_EXP_LNKSTA, &gpu_lnksta);
    (void)pcie_capability_read_word(gpu_pdev, PCI_EXP_DEVSTA, &gpu_devsta);
    aorus_read_aer_full(gpu_pdev, &gpu_aer_pos,
                        &gpu_uesta, &gpu_uemsk, &gpu_uesvrt, &gpu_cesta, &gpu_cemsk,
                        gpu_hdrlog, NULL, NULL, NULL);
    if (bridge) {
        (void)pcie_capability_read_word(bridge, PCI_EXP_LNKSTA, &br_lnksta);
        (void)pcie_capability_read_word(bridge, PCI_EXP_DEVSTA, &br_devsta);
        aorus_read_aer_full(bridge, &br_aer_pos,
                            &br_uesta, &br_uemsk, &br_uesvrt, &br_cesta, &br_cemsk,
                            NULL, NULL, NULL, NULL);
    }
    if (root) {
        (void)pcie_capability_read_word(root, PCI_EXP_LNKSTA, &root_lnksta);
        (void)pcie_capability_read_word(root, PCI_EXP_DEVSTA, &root_devsta);
        aorus_read_aer_full(root, &root_aer_pos,
                            &root_uesta, &root_uemsk, &root_uesvrt, &root_cesta, &root_cemsk,
                            NULL, &root_rootcmd, &root_rootsta, &root_errsrc);
        aorus_read_dpc_state(root, &dpc_present, &dpc_status, &dpc_ctl);
    }

    pr_info("AORUS Mode-B Trigger [event=%s]:\n"
            "  GPU(%s)    LnkSta=0x%04x DevSta=0x%04x  AER UESta=0x%08x UEMsk=0x%08x UESvrt=0x%08x CESta=0x%08x CEMsk=0x%08x\n"
            "             AER HdrLog=%08x_%08x_%08x_%08x\n"
            "  Bridge(%s) LnkSta=0x%04x DevSta=0x%04x  AER UESta=0x%08x UEMsk=0x%08x UESvrt=0x%08x CESta=0x%08x CEMsk=0x%08x\n"
            "  Root(%s)   LnkSta=0x%04x DevSta=0x%04x  AER UESta=0x%08x UEMsk=0x%08x CESta=0x%08x CEMsk=0x%08x\n"
            "             RootCmd=0x%08x RootSta=0x%08x ErrorSrc=0x%08x\n"
            "  DPC: %s\n",
            trig,
            pci_name(gpu_pdev), gpu_lnksta, gpu_devsta,
            gpu_uesta, gpu_uemsk, gpu_uesvrt, gpu_cesta, gpu_cemsk,
            gpu_hdrlog[0], gpu_hdrlog[1], gpu_hdrlog[2], gpu_hdrlog[3],
            bridge ? pci_name(bridge) : "NULL",
            br_lnksta, br_devsta,
            br_uesta, br_uemsk, br_uesvrt, br_cesta, br_cemsk,
            root ? pci_name(root) : "NULL",
            root_lnksta, root_devsta,
            root_uesta, root_uemsk, root_cesta, root_cemsk,
            root_rootcmd, root_rootsta, root_errsrc,
            dpc_present ? "(see follow-up)" : "absent");
    if (dpc_present) {
        pr_info("AORUS Mode-B Trigger [event=%s]: DPC Status=0x%04x Ctl=0x%04x\n",
                trig, dpc_status, dpc_ctl);
    }

    if (out) {
        out->gpu_aer_uesta  = gpu_uesta;
        out->gpu_aer_cesta  = gpu_cesta;
        out->br_aer_uesta   = br_uesta;
        out->br_aer_cesta   = br_cesta;
        out->root_aer_uesta = root_uesta;
        out->root_aer_cesta = root_cesta;
        out->root_rootsta   = root_rootsta;
        out->dpc_status     = dpc_status;
        out->valid          = 1;
    }
    (void)gpu_aer_pos; (void)br_aer_pos; (void)root_aer_pos;
}
EXPORT_SYMBOL(tb_egpu_dump_aer_trigger_event);

void tb_egpu_lever_m_diag_dump(nv_linux_state_t *nvl, const char *site)
{
    nv_state_t   *nv;
    struct pci_dev *pdev;
    struct pci_dev *parent;
    void __iomem *map_pmc;
    void __iomem *map_wpr2;
    u64           bar0_phys;
    u64           wpr2_page_aligned;
    u32           wpr2_page_offset;
    u32           pmc_boot_0 = 0xdeadbeefu;
    u32           wpr2_raw   = 0xdeadbeefu;
    bool          pmc_ok = false, wpr2_ok = false;

    if (!nvl)
    {
        nv_printf(NV_DBG_ERRORS,
            "AORUS Lever M-recover [DIAG]: site=%s nvl=NULL — cannot read\n",
            site);
        return;
    }

    nv   = NV_STATE_PTR(nvl);
    pdev = nvl->pci_dev;
    bar0_phys = nv->bars[NV_GPU_BAR_INDEX_REGS].cpu_address;

    if (bar0_phys == 0)
    {
        NV_DEV_PRINTF(NV_DBG_ERRORS, nv,
            "AORUS Lever M-recover [DIAG]: site=%s bar0_phys=0 — BAR not yet captured; skipping\n",
            site);
        return;
    }

    /* Read PMC_BOOT_0 at offset 0 — bus-alive canary. */
    map_pmc = ioremap(bar0_phys, PAGE_SIZE);
    if (map_pmc)
    {
        pmc_boot_0 = ioread32(map_pmc);
        iounmap(map_pmc);
        pmc_ok = true;
    }

    /* Read WPR2_ADDR_HI at offset 0x88a828. */
    wpr2_page_aligned = (bar0_phys + TB_EGPU_LEVER_M_WPR2_REG_OFFSET) & PAGE_MASK;
    wpr2_page_offset  = (bar0_phys + TB_EGPU_LEVER_M_WPR2_REG_OFFSET) & ~PAGE_MASK;
    map_wpr2 = ioremap(wpr2_page_aligned, PAGE_SIZE);
    if (map_wpr2)
    {
        wpr2_raw = ioread32(map_wpr2 + wpr2_page_offset);
        iounmap(map_wpr2);
        wpr2_ok = true;
    }

    /* Parent bridge — Commit 3's pci_reset_bus() target candidate. */
    parent = pdev ? pci_upstream_bridge(pdev) : NULL;

    /* Phase A telemetry (2026-05-07): read PCIe LnkSta + AER status on
     * GPU and parent bridge. Targets H16 (PCIe link transient) which
     * persists even with iommu=off. PCIe capability register reads are
     * passive (config-space only, no MMIO, no DMA) so this telemetry
     * does NOT perturb the bug per feedback_observability_perturbs_bug.
     *
     * G3-G extension (2026-05-07): when AER status is non-zero, dump
     * Header Log + Uncor Mask + Cap/Control on a follow-up line. The
     * Header Log captures the first TLP that triggered an Uncorrectable
     * error; Uncor Mask shows which Unc bits are demoted to Advisory
     * Non-Fatal Cor (explaining Cor=0x2000 source). Task #106.
     *
     * G3-G2 extension (2026-05-07): also capture ASPM control bits and
     * Link Bandwidth Management Status (LBMS/LABS) on the [DIAG] line
     * itself. ASPM L1 entry/exit triggers retraining which at Gen3 must
     * repeat the equalisation phase — a candidate Gen3 GSP_LOCKDOWN
     * trigger. LBMS/LABS distinguish explicit (kernel/driver wrote
     * LnkCtl2) from autonomous (hardware-initiated) bandwidth changes. */
    {
        u16 gpu_lnksta = 0xffff, br_lnksta = 0xffff;
        u16 gpu_lnkctl = 0xffff, br_lnkctl = 0xffff;
        u32 gpu_aer_unc = 0, gpu_aer_cor = 0;
        u32 gpu_aer_unc_msk = 0, gpu_aer_capctl = 0;
        u32 gpu_aer_hdr[4] = {0, 0, 0, 0};
        u32 br_aer_unc = 0, br_aer_cor = 0;
        int gpu_aer_pos = 0, br_aer_pos = 0;

        if (pdev) {
            (void)pcie_capability_read_word(pdev, PCI_EXP_LNKSTA, &gpu_lnksta);
            (void)pcie_capability_read_word(pdev, PCI_EXP_LNKCTL, &gpu_lnkctl);
            gpu_aer_pos = pci_find_ext_capability(pdev, PCI_EXT_CAP_ID_ERR);
            if (gpu_aer_pos) {
                (void)pci_read_config_dword(pdev, gpu_aer_pos + PCI_ERR_UNCOR_STATUS, &gpu_aer_unc);
                (void)pci_read_config_dword(pdev, gpu_aer_pos + PCI_ERR_COR_STATUS, &gpu_aer_cor);
                (void)pci_read_config_dword(pdev, gpu_aer_pos + PCI_ERR_UNCOR_MASK, &gpu_aer_unc_msk);
                (void)pci_read_config_dword(pdev, gpu_aer_pos + PCI_ERR_CAP, &gpu_aer_capctl);
                (void)pci_read_config_dword(pdev, gpu_aer_pos + PCI_ERR_HEADER_LOG + 0,  &gpu_aer_hdr[0]);
                (void)pci_read_config_dword(pdev, gpu_aer_pos + PCI_ERR_HEADER_LOG + 4,  &gpu_aer_hdr[1]);
                (void)pci_read_config_dword(pdev, gpu_aer_pos + PCI_ERR_HEADER_LOG + 8,  &gpu_aer_hdr[2]);
                (void)pci_read_config_dword(pdev, gpu_aer_pos + PCI_ERR_HEADER_LOG + 12, &gpu_aer_hdr[3]);
            }
        }
        if (parent) {
            (void)pcie_capability_read_word(parent, PCI_EXP_LNKSTA, &br_lnksta);
            (void)pcie_capability_read_word(parent, PCI_EXP_LNKCTL, &br_lnkctl);
            br_aer_pos = pci_find_ext_capability(parent, PCI_EXT_CAP_ID_ERR);
            if (br_aer_pos) {
                (void)pci_read_config_dword(parent, br_aer_pos + PCI_ERR_UNCOR_STATUS, &br_aer_unc);
                (void)pci_read_config_dword(parent, br_aer_pos + PCI_ERR_COR_STATUS, &br_aer_cor);
            }
        }

        NV_DEV_PRINTF(NV_DBG_ERRORS, nv,
            "AORUS Lever M-recover [DIAG]: site=%-18s bar0=0x%llx "
            "PMC_BOOT_0=%s%08x WPR2=%s%08x WPR2_up=%s parent=%s "
            "GPU_LnkSta=0x%04x(Speed=%u Width=x%u Active=%c LBMS=%c LABS=%c) "
            "GPU_LnkCtl=0x%04x(ASPM=%u ClkPM=%c) "
            "Br_LnkSta=0x%04x(Speed=%u Width=x%u Active=%c LBMS=%c LABS=%c) "
            "Br_LnkCtl=0x%04x(ASPM=%u ClkPM=%c) "
            "GPU_AER_Unc=0x%08x Cor=0x%08x Br_AER_Unc=0x%08x Cor=0x%08x\n",
            site,
            (unsigned long long)bar0_phys,
            pmc_ok ? "0x" : "MAPFAIL:", pmc_boot_0,
            wpr2_ok ? "0x" : "MAPFAIL:", wpr2_raw,
            ((wpr2_raw & TB_EGPU_LEVER_M_WPR2_VAL_MASK) != 0) ? "YES" : "no",
            parent ? pci_name(parent) : "NULL",
            gpu_lnksta,
            (gpu_lnksta & PCI_EXP_LNKSTA_CLS),
            (gpu_lnksta & PCI_EXP_LNKSTA_NLW) >> 4,
            (gpu_lnksta & PCI_EXP_LNKSTA_DLLLA) ? 'Y' : 'N',
            (gpu_lnksta & PCI_EXP_LNKSTA_LBMS) ? '1' : '0',
            (gpu_lnksta & PCI_EXP_LNKSTA_LABS) ? '1' : '0',
            gpu_lnkctl,
            (gpu_lnkctl & PCI_EXP_LNKCTL_ASPMC),
            (gpu_lnkctl & PCI_EXP_LNKCTL_CLKREQ_EN) ? '1' : '0',
            br_lnksta,
            (br_lnksta & PCI_EXP_LNKSTA_CLS),
            (br_lnksta & PCI_EXP_LNKSTA_NLW) >> 4,
            (br_lnksta & PCI_EXP_LNKSTA_DLLLA) ? 'Y' : 'N',
            (br_lnksta & PCI_EXP_LNKSTA_LBMS) ? '1' : '0',
            (br_lnksta & PCI_EXP_LNKSTA_LABS) ? '1' : '0',
            br_lnkctl,
            (br_lnkctl & PCI_EXP_LNKCTL_ASPMC),
            (br_lnkctl & PCI_EXP_LNKCTL_CLKREQ_EN) ? '1' : '0',
            gpu_aer_unc, gpu_aer_cor, br_aer_unc, br_aer_cor);

        /* G3-G follow-up: Header Log + masks ONLY when GPU-side AER
         * status is non-zero. Keeps clean-boot logs uncluttered. */
        if (gpu_aer_pos && (gpu_aer_unc || gpu_aer_cor)) {
            NV_DEV_PRINTF(NV_DBG_ERRORS, nv,
                "AORUS Lever M-recover [DIAG-AER]: site=%-18s "
                "GPU_AER_UncMsk=0x%08x CapCtl=0x%08x "
                "HdrLog=%08x_%08x_%08x_%08x "
                "FirstErrPtr=%u\n",
                site,
                gpu_aer_unc_msk, gpu_aer_capctl,
                gpu_aer_hdr[0], gpu_aer_hdr[1], gpu_aer_hdr[2], gpu_aer_hdr[3],
                (gpu_aer_capctl & 0x1f));
        }

        /* AORUS Mode B telemetry S2 (2026-05-08): expanded DIAG-AER2 with
         * actual host root port AER + DPC + bridge masks. Always emitted. */
        {
            struct pci_dev *root_pdev = pdev ? aorus_walk_to_root_port(pdev) : NULL;
            int br_aer_pos2 = 0, root_aer_pos2 = 0;
            u32 br_uemsk2 = 0, br_cemsk2 = 0;
            u32 root_uesta2 = 0, root_uemsk2 = 0, root_cesta2 = 0, root_cemsk2 = 0;
            u32 root_rootsta2 = 0;
            u16 root_lnksta2 = 0xffff;
            bool dpc_p2 = false;
            u16 dpc_s2 = 0, dpc_c2 = 0;

            if (parent) {
                br_aer_pos2 = pci_find_ext_capability(parent, PCI_EXT_CAP_ID_ERR);
                if (br_aer_pos2) {
                    (void)pci_read_config_dword(parent, br_aer_pos2 + PCI_ERR_UNCOR_MASK, &br_uemsk2);
                    (void)pci_read_config_dword(parent, br_aer_pos2 + PCI_ERR_COR_MASK,   &br_cemsk2);
                }
            }
            if (root_pdev) {
                (void)pcie_capability_read_word(root_pdev, PCI_EXP_LNKSTA, &root_lnksta2);
                root_aer_pos2 = pci_find_ext_capability(root_pdev, PCI_EXT_CAP_ID_ERR);
                if (root_aer_pos2) {
                    (void)pci_read_config_dword(root_pdev, root_aer_pos2 + PCI_ERR_UNCOR_STATUS, &root_uesta2);
                    (void)pci_read_config_dword(root_pdev, root_aer_pos2 + PCI_ERR_UNCOR_MASK,   &root_uemsk2);
                    (void)pci_read_config_dword(root_pdev, root_aer_pos2 + PCI_ERR_COR_STATUS,   &root_cesta2);
                    (void)pci_read_config_dword(root_pdev, root_aer_pos2 + PCI_ERR_COR_MASK,     &root_cemsk2);
                    (void)pci_read_config_dword(root_pdev, root_aer_pos2 + PCI_ERR_ROOT_STATUS,  &root_rootsta2);
                }
                aorus_read_dpc_state(root_pdev, &dpc_p2, &dpc_s2, &dpc_c2);
            }

            NV_DEV_PRINTF(NV_DBG_ERRORS, nv,
                "AORUS Lever M-recover [DIAG-AER2]: site=%-18s "
                "Br_UncMsk=0x%08x Br_CorMsk=0x%08x "
                "Root=%s Root_LnkSta=0x%04x "
                "Root_UESta=0x%08x Root_UEMsk=0x%08x Root_CESta=0x%08x Root_CEMsk=0x%08x Root_RootSta=0x%08x "
                "DPC=%s\n",
                site,
                br_uemsk2, br_cemsk2,
                root_pdev ? pci_name(root_pdev) : "NULL", root_lnksta2,
                root_uesta2, root_uemsk2, root_cesta2, root_cemsk2, root_rootsta2,
                dpc_p2 ? "(see follow-up)" : "absent");
            if (dpc_p2) {
                NV_DEV_PRINTF(NV_DBG_ERRORS, nv,
                    "AORUS Lever M-recover [DIAG-AER2]: site=%-18s DPC Status=0x%04x Ctl=0x%04x\n",
                    site, dpc_s2, dpc_c2);
            }
        }
    }
}

/* Patch 0030 (2026-05-08): pdev-based DIAG dump for cross-module callers.
 *
 * Callable from nvidia-uvm.ko (and any other future module that doesn't
 * have nv_linux_state_t access) for state capture at UVM lifecycle
 * points. Reads BAR0 directly from pdev->resource[0].start (kernel's
 * PCI resource table) instead of nvl->bars, then performs the same
 * PMC_BOOT_0 + WPR2 + LnkSta + AER captures as tb_egpu_lever_m_diag_dump.
 * Output uses an [UVM-DIAG] tag so dmesg distinguishes from the
 * /dev/nvidia0-side [DIAG] events.
 *
 * The pdev argument is the GPU's pci_dev. UVM looks it up via
 * pci_get_domain_bus_and_slot() since it doesn't have nvl access.
 */
void tb_egpu_lever_m_diag_dump_pdev(struct pci_dev *pdev, const char *site)
{
    struct pci_dev *parent;
    void __iomem *map_pmc;
    void __iomem *map_wpr2;
    u64           bar0_phys;
    u64           wpr2_page_aligned;
    u32           wpr2_page_offset;
    u32           pmc_boot_0 = 0xdeadbeefu;
    u32           wpr2_raw   = 0xdeadbeefu;
    bool          pmc_ok = false, wpr2_ok = false;
    u16 gpu_lnksta = 0xffff, br_lnksta = 0xffff;
    u32 gpu_aer_unc = 0, gpu_aer_cor = 0;
    u32 br_aer_unc = 0, br_aer_cor = 0;
    int gpu_aer_pos = 0, br_aer_pos = 0;

    if (!pdev) {
        nv_printf(NV_DBG_ERRORS,
            "AORUS Lever M-recover [UVM-DIAG]: site=%s pdev=NULL — cannot read\n",
            site);
        return;
    }

    bar0_phys = pci_resource_start(pdev, 0);
    if (bar0_phys == 0) {
        nv_printf(NV_DBG_ERRORS,
            "AORUS Lever M-recover [UVM-DIAG]: site=%s bar0=0 — skipping\n",
            site);
        return;
    }

    /* PMC_BOOT_0 */
    map_pmc = ioremap(bar0_phys, PAGE_SIZE);
    if (map_pmc) {
        pmc_boot_0 = ioread32(map_pmc);
        iounmap(map_pmc);
        pmc_ok = true;
    }

    /* WPR2_ADDR_HI */
    wpr2_page_aligned = (bar0_phys + TB_EGPU_LEVER_M_WPR2_REG_OFFSET) & PAGE_MASK;
    wpr2_page_offset  = (bar0_phys + TB_EGPU_LEVER_M_WPR2_REG_OFFSET) & ~PAGE_MASK;
    map_wpr2 = ioremap(wpr2_page_aligned, PAGE_SIZE);
    if (map_wpr2) {
        wpr2_raw = ioread32(map_wpr2 + wpr2_page_offset);
        iounmap(map_wpr2);
        wpr2_ok = true;
    }

    /* LnkSta + AER on GPU + parent bridge. Pure config-space reads. */
    parent = pci_upstream_bridge(pdev);
    (void)pcie_capability_read_word(pdev, PCI_EXP_LNKSTA, &gpu_lnksta);
    gpu_aer_pos = pci_find_ext_capability(pdev, PCI_EXT_CAP_ID_ERR);
    if (gpu_aer_pos) {
        (void)pci_read_config_dword(pdev, gpu_aer_pos + PCI_ERR_UNCOR_STATUS, &gpu_aer_unc);
        (void)pci_read_config_dword(pdev, gpu_aer_pos + PCI_ERR_COR_STATUS,   &gpu_aer_cor);
    }
    if (parent) {
        (void)pcie_capability_read_word(parent, PCI_EXP_LNKSTA, &br_lnksta);
        br_aer_pos = pci_find_ext_capability(parent, PCI_EXT_CAP_ID_ERR);
        if (br_aer_pos) {
            (void)pci_read_config_dword(parent, br_aer_pos + PCI_ERR_UNCOR_STATUS, &br_aer_unc);
            (void)pci_read_config_dword(parent, br_aer_pos + PCI_ERR_COR_STATUS,   &br_aer_cor);
        }
    }

    nv_printf(NV_DBG_ERRORS,
        "AORUS Lever M-recover [UVM-DIAG]: site=%-18s pdev=%s bar0=0x%llx "
        "PMC_BOOT_0=%s%08x WPR2=%s%08x WPR2_up=%s parent=%s "
        "GPU_LnkSta=0x%04x(Speed=%u Width=x%u Active=%c) "
        "Br_LnkSta=0x%04x(Speed=%u Width=x%u Active=%c) "
        "GPU_AER_Unc=0x%08x Cor=0x%08x Br_AER_Unc=0x%08x Cor=0x%08x\n",
        site, pci_name(pdev),
        (unsigned long long)bar0_phys,
        pmc_ok ? "0x" : "MAPFAIL:", pmc_boot_0,
        wpr2_ok ? "0x" : "MAPFAIL:", wpr2_raw,
        ((wpr2_raw & TB_EGPU_LEVER_M_WPR2_VAL_MASK) != 0) ? "YES" : "no",
        parent ? pci_name(parent) : "NULL",
        gpu_lnksta,
        (gpu_lnksta & PCI_EXP_LNKSTA_CLS),
        (gpu_lnksta & PCI_EXP_LNKSTA_NLW) >> 4,
        (gpu_lnksta & PCI_EXP_LNKSTA_DLLLA) ? 'Y' : 'N',
        br_lnksta,
        (br_lnksta & PCI_EXP_LNKSTA_CLS),
        (br_lnksta & PCI_EXP_LNKSTA_NLW) >> 4,
        (br_lnksta & PCI_EXP_LNKSTA_DLLLA) ? 'Y' : 'N',
        gpu_aer_unc, gpu_aer_cor, br_aer_unc, br_aer_cor);

    (void)gpu_aer_pos; (void)br_aer_pos;
}
EXPORT_SYMBOL(tb_egpu_lever_m_diag_dump_pdev);

/* Commit 2: probe-time WPR2-stuck detection.
 *
 * Reads the GSP MMU WPR2 status register via a temporary ioremap of a
 * single page covering the register offset. We can't use nv->regs->map
 * because at this point in nv_pci_probe (before RM init), NVIDIA's RM
 * code hasn't yet ioremapped BAR0. Our own ioremap is safe and
 * exclusive — we map for the duration of the read, then iounmap.
 *
 * Detection-only in this commit. No recovery action; probe continues.
 * Increments lever_m->fire_count to track real-world rate.
 */
bool tb_egpu_lever_m_check_wpr2_at_probe(nv_linux_state_t *nvl,
                                        u64 bar0_phys_addr)
{
    nv_state_t  *nv;
    void __iomem *tmp_map;
    u64          page_aligned_phys;
    u32          page_offset;
    u32          wpr2_raw;
    u32          wpr2_val;

    if (!nvl)
        return false;

    if (!NVreg_TbEgpuLeverMRecoverEnable || !nvl->lever_m)
    {
        /* Lever disabled or per-pdev state not allocated; nothing to do. */
        return false;
    }

    nv = NV_STATE_PTR(nvl);

    /* Page-align the mapping. We only need to read 4 bytes at offset
     * 0x88a828, but ioremap must operate on page boundaries. */
    page_aligned_phys = (bar0_phys_addr + TB_EGPU_LEVER_M_WPR2_REG_OFFSET) & PAGE_MASK;
    page_offset       = (bar0_phys_addr + TB_EGPU_LEVER_M_WPR2_REG_OFFSET) & ~PAGE_MASK;

    tmp_map = ioremap(page_aligned_phys, PAGE_SIZE);
    if (!tmp_map)
    {
        NV_DEV_PRINTF(NV_DBG_INFO, nv,
            "AORUS Lever M-recover: WPR2 detection — ioremap failed at probe; "
            "skipping check (probe continues normally)\n");
        return false;
    }

    wpr2_raw = ioread32(tmp_map + page_offset);
    iounmap(tmp_map);

    wpr2_val = wpr2_raw & TB_EGPU_LEVER_M_WPR2_VAL_MASK;

    if (wpr2_val == 0)
    {
        NV_DEV_PRINTF(NV_DBG_INFO, nv,
            "AORUS Lever M-recover: WPR2 check at probe — clear (raw=0x%08x); "
            "GSP boot should proceed normally\n", wpr2_raw);
        return false;
    }

    /* WPR2 is up. Increment counter and log marker. Recovery action is
     * deferred to Commit 3 — for now, probe continues; the existing
     * failure path (rm_init_adapter fails on first nv_start_device,
     * aorus-egpu-wpr2-recovery.service performs L4 recovery) is
     * unchanged. */
    atomic_inc(&nvl->lever_m->fire_count);
    nvl->lever_m->last_fire_jiffies = jiffies;

    NV_DEV_PRINTF(NV_DBG_ERRORS, nv,
        "AORUS Lever M-recover: WPR2 DETECTED UP at probe (raw=0x%08x val=0x%08x). "
        "Commit 2 detection only — recovery action pending Commit 3. "
        "L4 helper (aorus-egpu-wpr2-recovery.service) will handle recovery via "
        "the existing dmesg-pattern-detection path. fire_count=%d\n",
        wpr2_raw, wpr2_val,
        atomic_read(&nvl->lever_m->fire_count));

    return true;
}

/* Commit 3 (Patch 0024): post-rmInit-FAIL trigger.
 *
 * Called from nv_start_device() right after rm_init_adapter returns
 * failure. Reads WPR2 via the same mechanism as the probe-time check
 * (Commit 2), then runs the H1/H2 gates and schedules the recovery
 * work item.
 *
 * Returns 0 in all cases. Caller continues to its existing failure
 * path (rc = -EIO; goto failed_release_irq) regardless. Recovery
 * happens asynchronously on the kernel-global workqueue.
 *
 * H1 logic:
 *   - if SurrenderResetSec idle elapsed since last_fire_jiffies:
 *       reset attempt_count to 0 (this is a fresh burst)
 *   - atomic_inc_return; if > MaxAttempts: surrender + emit
 *     PERMANENT_FAIL; do NOT schedule
 *
 * H2 logic:
 *   - if elapsed_ms < MinAttemptIntervalMs: rate-limit; do NOT
 *     schedule, do NOT increment attempt_count (we never "tried")
 *
 * Re-entry guard:
 *   - in_progress flag set when we schedule_work; cleared at handler
 *     completion. If already set, skip (the previous attempt is still
 *     running; let it finish).
 */
int tb_egpu_lever_m_trigger_post_rminit_fail(nv_linux_state_t *nvl)
{
    struct tb_egpu_lever_m_recover *lm;
    nv_state_t *nv;
    struct pci_dev *pdev;
    u64 bar0_phys;
    void __iomem *tmp_map;
    u64 page_aligned_phys;
    u32 page_offset;
    u32 wpr2_raw = 0, wpr2_val = 0;
    bool wpr2_stuck = false;
    unsigned long elapsed_ms;
    int attempts;

    if (!nvl)
        return 0;

    if (!NVreg_TbEgpuLeverMRecoverEnable || !nvl->lever_m)
        return 0;   /* M-base fallback: leave existing path in place */

    lm   = nvl->lever_m;
    nv   = NV_STATE_PTR(nvl);
    pdev = nvl->pci_dev;
    bar0_phys = nv->bars[NV_GPU_BAR_INDEX_REGS].cpu_address;

    if (!pdev || bar0_phys == 0)
        return 0;

    /* Step 1: read WPR2 (or honour TestForceTrigger). */
    page_aligned_phys = (bar0_phys + TB_EGPU_LEVER_M_WPR2_REG_OFFSET) & PAGE_MASK;
    page_offset       = (bar0_phys + TB_EGPU_LEVER_M_WPR2_REG_OFFSET) & ~PAGE_MASK;

    tmp_map = ioremap(page_aligned_phys, PAGE_SIZE);
    if (tmp_map)
    {
        wpr2_raw = ioread32(tmp_map + page_offset);
        iounmap(tmp_map);
        wpr2_val = wpr2_raw & TB_EGPU_LEVER_M_WPR2_VAL_MASK;
    }
    wpr2_stuck = (wpr2_val != 0);

    if (NVreg_TbEgpuLeverMTestForceTrigger && !wpr2_stuck)
    {
        NV_DEV_PRINTF(NV_DBG_ERRORS, nv,
            "AORUS Lever M-recover: TestForceTrigger=1 — forcing trigger "
            "even though WPR2 is clear (raw=0x%08x)\n", wpr2_raw);
        wpr2_stuck = true;
    }

    if (!wpr2_stuck)
    {
        NV_DEV_PRINTF(NV_DBG_INFO, nv,
            "AORUS Lever M-recover: post-rmInit-FAIL but WPR2 clear "
            "(raw=0x%08x); not the WPR2-stuck failure mode; not triggering\n",
            wpr2_raw);
        return 0;
    }

    /* Step 2: re-entry guard. */
    if (atomic_xchg(&lm->in_progress, 1) != 0)
    {
        NV_DEV_PRINTF(NV_DBG_ERRORS, nv,
            "AORUS Lever M-recover: trigger fired but in_progress=1; "
            "previous attempt still running; skipping\n");
        return 0;
    }

    /* Step 3: H1 burst-boundary reset — if idle longer than
     * SurrenderResetSec, treat as a fresh burst. */
    if (lm->last_fire_jiffies != 0 &&
        time_after(jiffies,
                   lm->last_fire_jiffies +
                   msecs_to_jiffies(NVreg_TbEgpuLeverMSurrenderResetSec * 1000U)))
    {
        NV_DEV_PRINTF(NV_DBG_ERRORS, nv,
            "AORUS Lever M-recover: idle > %us since last fire; "
            "resetting attempt_count to 0 (fresh burst)\n",
            NVreg_TbEgpuLeverMSurrenderResetSec);
        atomic_set(&lm->attempt_count, 0);
    }

    /* Step 4: H2 rate-limit gate. */
    if (lm->last_fire_jiffies != 0)
    {
        elapsed_ms = jiffies_to_msecs(jiffies - lm->last_fire_jiffies);
        if (elapsed_ms < NVreg_TbEgpuLeverMMinAttemptIntervalMs)
        {
            NV_DEV_PRINTF(NV_DBG_ERRORS, nv,
                "AORUS Lever M-recover (H2): rate-limited "
                "(last fire %lums ago, min %ums); deferring\n",
                elapsed_ms, NVreg_TbEgpuLeverMMinAttemptIntervalMs);
            atomic_set(&lm->in_progress, 0);
            return 0;
        }
    }

    /* Step 5: H1 MaxAttempts gate. */
    attempts = atomic_inc_return(&lm->attempt_count);
    if (attempts > (int)NVreg_TbEgpuLeverMMaxAttempts)
    {
        NV_DEV_PRINTF(NV_DBG_ERRORS, nv,
            "AORUS Lever M-recover (H1): surrender after %d attempts "
            "(max=%u); emitting PERMANENT_FAIL\n",
            attempts, NVreg_TbEgpuLeverMMaxAttempts);
        atomic_inc(&lm->surrender_count);
        tb_egpu_lever_m_emit_uevent(pdev, "PERMANENT_FAIL");
        atomic_set(&lm->in_progress, 0);
        return 0;
    }

    /* Step 6: schedule the work. */
    atomic_inc(&lm->fire_count);
    lm->last_fire_jiffies = jiffies;

    if (lm->pdev_for_work)
    {
        /* Defensive: stale pdev_for_work from a previous trigger that
         * didn't properly clean up. Drop the old refcount. */
        pci_dev_put(lm->pdev_for_work);
        lm->pdev_for_work = NULL;
    }
    lm->pdev_for_work = pci_dev_get(pdev);

    NV_DEV_PRINTF(NV_DBG_ERRORS, nv,
        "AORUS Lever M-recover: scheduling recovery (attempt=%d/%u, "
        "WPR2=0x%08x, ForceTrigger=%u, fires=%d)\n",
        attempts, NVreg_TbEgpuLeverMMaxAttempts, wpr2_raw,
        NVreg_TbEgpuLeverMTestForceTrigger,
        atomic_read(&lm->fire_count));

    schedule_work(&lm->reset_work);
    return 0;
}
EXPORT_SYMBOL(tb_egpu_lever_m_trigger_post_rminit_fail);

/* Commit 3 (H4): pci_error_handlers slot_reset helper.
 *
 * Called from nv_pci_slot_reset() in nv-pci.c after the kernel has
 * driven a bus reset (in response to NEED_RESET from error_detected).
 * Verifies the GPU is alive on the bus by reading PMC_BOOT_0; if
 * 0xffffffff, the bus is still down and we DISCONNECT (giving up the
 * recovery attempt). Otherwise RECOVERED — the kernel will then call
 * the resume callback. */
pci_ers_result_t tb_egpu_lever_m_slot_reset(struct pci_dev *pdev)
{
    nv_linux_state_t *nvl;
    nv_state_t *nv;
    void __iomem *tmp_map;
    u64 bar0_phys;
    u32 pmc_boot_0 = 0xffffffffu;

    if (!pdev)
        return PCI_ERS_RESULT_DISCONNECT;

    nvl = pci_get_drvdata(pdev);
    if (!nvl)
        return PCI_ERS_RESULT_DISCONNECT;

    nv = NV_STATE_PTR(nvl);
    bar0_phys = nv->bars[NV_GPU_BAR_INDEX_REGS].cpu_address;
    if (bar0_phys == 0)
    {
        NV_DEV_PRINTF(NV_DBG_ERRORS, nv,
            "AORUS Lever M-recover: slot_reset — bar0_phys=0; cannot verify; "
            "DISCONNECT\n");
        return PCI_ERS_RESULT_DISCONNECT;
    }

    tmp_map = ioremap(bar0_phys, PAGE_SIZE);
    if (tmp_map)
    {
        pmc_boot_0 = ioread32(tmp_map);
        iounmap(tmp_map);
    }

    if (pmc_boot_0 == 0xffffffffu)
    {
        NV_DEV_PRINTF(NV_DBG_ERRORS, nv,
            "AORUS Lever M-recover: slot_reset — PMC_BOOT_0=0xffffffff "
            "(bus still down); DISCONNECT\n");
        if (nvl->lever_m)
        {
            atomic_inc(&nvl->lever_m->surrender_count);
            tb_egpu_lever_m_emit_uevent(pdev, "PERMANENT_FAIL");
        }
        return PCI_ERS_RESULT_DISCONNECT;
    }

    NV_DEV_PRINTF(NV_DBG_ERRORS, nv,
        "AORUS Lever M-recover: slot_reset — PMC_BOOT_0=0x%08x; RECOVERED\n",
        pmc_boot_0);
    return PCI_ERS_RESULT_RECOVERED;
}
EXPORT_SYMBOL(tb_egpu_lever_m_slot_reset);

/* Commit 3 (H4): pci_error_handlers resume helper.
 *
 * Called from nv_pci_resume() in nv-pci.c after slot_reset returned
 * RECOVERED. This increments success_count (counting bus reset cycles
 * that completed) and emits TB_EGPU_GPU_STATE=READY.
 *
 * Patch 0028 (2026-05-08): attempt_count is NO LONGER reset here.
 * slot_reset_resume only proves the GPU is alive on the bus — but
 * rm_init_adapter can still fail on the next call (e.g. WPR2 still
 * stuck). Per design § H1, attempt_count must reset only on
 * "successful recovery (slot_reset + verify GSP boots)" — slot_reset
 * is half of that. The other half is verified at the post-rmInit-OK
 * site in nv.c, which calls tb_egpu_lever_m_record_post_rminit_ok()
 * below. Without this fix the H1 MaxAttempts gate is unreachable in
 * the real-world storm scenario (the very pattern we lived through
 * 2026-05-06): each failed full-recovery cycles attempt_count 0->1->0
 * and the gate never engages.
 *
 * Patch 0024 v1 does NOT re-enter rm_init_adapter from this callback —
 * doing so safely requires preserving CUDA context state across reset,
 * which is M-preserve scope. v1 successful recovery is "GPU is alive
 * on the bus again"; userspace must rebind to use it.
 */
void tb_egpu_lever_m_slot_reset_resume(struct pci_dev *pdev)
{
    nv_linux_state_t *nvl;

    if (!pdev)
        return;

    nvl = pci_get_drvdata(pdev);
    if (!nvl || !nvl->lever_m)
        return;

    atomic_inc(&nvl->lever_m->success_count);

    nv_printf(NV_DBG_ERRORS,
        "AORUS Lever M-recover: resume — success_count=%d, bus reset done; "
        "emitting READY (attempt_count cleared at next post-rmInit-OK)\n",
        atomic_read(&nvl->lever_m->success_count));

    tb_egpu_lever_m_emit_uevent(pdev, "READY");
}
EXPORT_SYMBOL(tb_egpu_lever_m_slot_reset_resume);

/* Patch 0028 (2026-05-08): post-rmInit-OK hook.
 *
 * Called from nv.c after rm_init_adapter returns success — i.e. after
 * GSP firmware has booted and the adapter is ready for use. This is
 * the moment we can declare an end-to-end successful recovery (or a
 * normal cold-boot init). Resets attempt_count to 0 so the next burst
 * starts fresh.
 *
 * Safe to call on every cold-boot too (attempt_count is already 0 in
 * the no-recovery-needed case, so this is idempotent). When the call
 * follows a Lever M-recover bus reset cycle, this is what makes the
 * H1 MaxAttempts gate meaningful: only verified-end-to-end recoveries
 * clear the counter; failed retries accumulate and eventually surrender.
 */
void tb_egpu_lever_m_record_post_rminit_ok(nv_linux_state_t *nvl)
{
    int prev;

    if (!nvl || !nvl->lever_m)
        return;

    prev = atomic_read(&nvl->lever_m->attempt_count);
    if (prev > 0) {
        nv_printf(NV_DBG_ERRORS,
            "AORUS Lever M-recover: post-rmInit-OK observed with attempt_count=%d; "
            "verified end-to-end recovery — resetting attempt_count to 0\n",
            prev);
    }
    atomic_set(&nvl->lever_m->attempt_count, 0);
}
EXPORT_SYMBOL(tb_egpu_lever_m_record_post_rminit_ok);

/* Patch 0029 (2026-05-08): close-path DIAG marker + last-close full dump.
 *
 * Companion to the existing 4 open-side DIAG sites. Always emits a
 * one-line marker logging usage_count at the call site. On the
 * last-close path (caller passes is_last_close=true), additionally
 * calls tb_egpu_lever_m_diag_dump and tb_egpu_dump_aer_trigger_event for
 * the full state + AER snapshot — the diff between this and the
 * preceding open-side DIAG entries is the close path's hardware/
 * firmware footprint, which is what we need to diagnose the close-path
 * bug class (architecture.md Problem 2 + Problem 4).
 *
 * Passive: uses the existing diag_dump (ioremap+ioread32+iounmap, no
 * DMA) and tb_egpu_dump_aer_trigger_event (PCI config-space reads only).
 * Both have been live since 2026-05-06 in DIAG sites without perturbing
 * observed behaviour. Per feedback_observability_perturbs_bug, verify
 * via baseline-vs-instrumented comparison if the close path is observed
 * to behave differently after this patch lands.
 */
void tb_egpu_lever_m_close_path_diag(nv_linux_state_t *nvl,
                                    const char *site,
                                    long usage_count,
                                    bool is_last_close)
{
    nv_state_t *nv;

    if (!nvl)
        return;

    nv = NV_STATE_PTR(nvl);

    NV_DEV_PRINTF(NV_DBG_ERRORS, nv,
        "AORUS Lever M-recover [CLOSE]: site=%-15s usage_count=%ld%s\n",
        site, usage_count, is_last_close ? " (LAST-CLOSE)" : "");

    if (is_last_close)
    {
        /* Full state dump + AER snapshot. Same helper used by the open
         * side, so the dmesg format is consistent across both halves of
         * the open->close lifecycle. */
        tb_egpu_lever_m_diag_dump(nvl, site);
        if (nvl->pci_dev)
            tb_egpu_dump_aer_trigger_event(nvl->pci_dev, site, NULL);
    }
}
EXPORT_SYMBOL(tb_egpu_lever_m_close_path_diag);

int tb_egpu_lever_m_recover_init(nv_linux_state_t *nvl)
{
    struct tb_egpu_lever_m_recover *lm;
    nv_state_t *nv = NV_STATE_PTR(nvl);

    /* H3 (kill-switch persistence): the file at
     * /var/lib/aorus-egpu/lever-m-killswitch can force NVreg_TbEgpuLever-
     * MRecoverEnable to 0 even if the module param says 1. Read it once
     * per device init; idempotent across multiple devices. */
    (void)tb_egpu_lever_m_apply_killswitch_file();

    /* G3-H: clear GPU AER UncMask at probe to match Windows behavior.
     * Runs regardless of NVreg_TbEgpuLeverMRecoverEnable since unmasking
     * is independent of the recovery state machine — even with M-recover
     * disabled, we want errors visible rather than silently demoted. */
    if (NVreg_TbEgpuUncMaskClearEnable && nvl->pci_dev)
    {
        struct pci_dev *pdev = nvl->pci_dev;
        int aer_pos = pci_find_ext_capability(pdev, PCI_EXT_CAP_ID_ERR);
        if (aer_pos)
        {
            u32 old_mask = 0;
            (void)pci_read_config_dword(pdev, aer_pos + PCI_ERR_UNCOR_MASK, &old_mask);
            if (old_mask != 0)
            {
                (void)pci_write_config_dword(pdev, aer_pos + PCI_ERR_UNCOR_MASK, 0);
                NV_DEV_PRINTF(NV_DBG_ERRORS, nv,
                    "AORUS UncMaskClear (G3-H): GPU AER UncMask 0x%08x -> 0x00000000 "
                    "(matching Windows; un-masks Internal Error so Unc Non-Fatal fires "
                    "instead of Cor=0x2000 demotion)\n",
                    old_mask);
            }
            else
            {
                NV_DEV_PRINTF(NV_DBG_INFO, nv,
                    "AORUS UncMaskClear (G3-H): GPU AER UncMask already 0x00000000; no change\n");
            }
        }
    }

    if (!NVreg_TbEgpuLeverMRecoverEnable)
    {
        NV_DEV_PRINTF(NV_DBG_INFO, nv,
            "AORUS Lever M-recover: disabled at module load "
            "(NVreg_TbEgpuLeverMRecoverEnable=0); state not allocated\n");
        nvl->lever_m = NULL;
        return 0;
    }

    lm = kzalloc(sizeof(*lm), GFP_KERNEL);
    if (!lm)
    {
        NV_DEV_PRINTF(NV_DBG_ERRORS, nv,
            "AORUS Lever M-recover: kzalloc failed; "
            "continuing without in-driver recovery\n");
        return -ENOMEM;
    }

    INIT_WORK(&lm->reset_work, tb_egpu_lever_m_reset_work_handler);
    atomic_set(&lm->in_progress, 0);
    atomic_set(&lm->fire_count, 0);
    atomic_set(&lm->success_count, 0);
    atomic_set(&lm->surrender_count, 0);
    lm->last_fire_jiffies = 0;
    atomic_set(&lm->attempt_count, 0);
    lm->pdev_for_work     = NULL;

    nvl->lever_m = lm;

    /* Register sysfs counters. Failure is non-fatal — recovery still
     * works (when implemented in commits 2+3), just without userspace-
     * visible cumulative counters. */
    if (nvl->pci_dev)
    {
        if (device_create_file(&nvl->pci_dev->dev, &dev_attr_tb_egpu_lever_m_fires) != 0)
            NV_DEV_PRINTF(NV_DBG_INFO, nv,
                "AORUS Lever M-recover: device_create_file(fires) failed\n");
        if (device_create_file(&nvl->pci_dev->dev, &dev_attr_tb_egpu_lever_m_successes) != 0)
            NV_DEV_PRINTF(NV_DBG_INFO, nv,
                "AORUS Lever M-recover: device_create_file(successes) failed\n");
        if (device_create_file(&nvl->pci_dev->dev, &dev_attr_tb_egpu_lever_m_surrenders) != 0)
            NV_DEV_PRINTF(NV_DBG_INFO, nv,
                "AORUS Lever M-recover: device_create_file(surrenders) failed\n");
        if (device_create_file(&nvl->pci_dev->dev, &dev_attr_tb_egpu_lever_m_last_fire_jiffies) != 0)
            NV_DEV_PRINTF(NV_DBG_INFO, nv,
                "AORUS Lever M-recover: device_create_file(last_fire_jiffies) failed\n");
        if (device_create_file(&nvl->pci_dev->dev, &dev_attr_tb_egpu_lever_m_force_trigger) != 0)
            NV_DEV_PRINTF(NV_DBG_INFO, nv,
                "AORUS Lever M-recover: device_create_file(force_trigger) failed\n");
    }

    NV_DEV_PRINTF(NV_DBG_INFO, nv,
        "AORUS Lever M-recover: scaffolding initialised "
        "(MaxAttempts=%u, SettleMs=%u; work handler is no-op stub in Commit 1)\n",
        NVreg_TbEgpuLeverMMaxAttempts, NVreg_TbEgpuLeverMResetSettleMs);

    return 0;
}

void tb_egpu_lever_m_recover_stop(nv_linux_state_t *nvl)
{
    struct tb_egpu_lever_m_recover *lm;

    if (!nvl)
        return;

    /* Remove sysfs entries before tearing down state, mirroring qwd
     * pattern. */
    if (nvl->pci_dev)
    {
        device_remove_file(&nvl->pci_dev->dev, &dev_attr_tb_egpu_lever_m_fires);
        device_remove_file(&nvl->pci_dev->dev, &dev_attr_tb_egpu_lever_m_successes);
        device_remove_file(&nvl->pci_dev->dev, &dev_attr_tb_egpu_lever_m_surrenders);
        device_remove_file(&nvl->pci_dev->dev, &dev_attr_tb_egpu_lever_m_last_fire_jiffies);
        device_remove_file(&nvl->pci_dev->dev, &dev_attr_tb_egpu_lever_m_force_trigger);
    }

    lm = nvl->lever_m;
    if (!lm)
        return;

    /* Flush any pending work item. cancel_work_sync waits for the
     * handler to return; safe even if no work was queued. */
    cancel_work_sync(&lm->reset_work);

    kfree(lm);
    nvl->lever_m = NULL;
}
