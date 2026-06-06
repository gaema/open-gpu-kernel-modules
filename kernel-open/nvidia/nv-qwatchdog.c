/*
 * nv-qwatchdog.c — AORUS Lever Q-watchdog (Phase 1c B4, 2026-05-05)
 *
 * Per-device kthread that periodically reads NV_PMC_BOOT_0 (offset 0 of
 * BAR0) via direct volatile MMIO. On 0xFFFFFFFF, declares the GPU
 * disconnected via os_pci_set_disconnected — same kernel-side
 * propagation that Q-active uses, but driven from an active heartbeat
 * instead of waiting for an ioctl-path MMIO read.
 *
 * Closes the gap exposed by the 2026-05-05 Mode B silent freeze
 * (loop-2026-05-05-165029): that freeze locus was DMA-path (mid model
 * upload), where no MMIO reads fire from userspace context, so Q-active
 * stayed silent. With Q-watchdog, the bus drop is detected within
 * ~NVreg_TbEgpuWatchdogIntervalMs of failure regardless of which
 * subsystem caused the wedge.
 *
 * Scope (v1):
 *   - Active heartbeat at fixed interval (default 200 ms)
 *   - On dead-bus detection: log marker, increment counter, mark
 *     disconnected via os_pci_set_disconnected — Q-passive then
 *     short-circuits all subsequent osDevReadReg* calls
 *   - Per-device counters (cycles run, detections fired) for
 *     A/B characterisation
 *   - Module-param kill switch (NVreg_TbEgpuWatchdogEnable=0)
 *
 * Out of scope for v1 (future enhancements):
 *   - Auto-FLR on detection (requires workqueue + reset orchestration)
 *   - kobject_uevent emission (couples with Phase B3 watchdog daemon)
 *   - sysfs counter exposure (counters live in struct, not yet exposed)
 *   - DPM-aware backoff: unneeded now that the kthread is gated to
 *     Thunderbolt-attached GPUs only (tb_egpu_qwatchdog_init), and the
 *     watched eGPU is pinned out of D3cold (power/control=on). An internal
 *     GPU left on RTD3 is never probed. So the probe target is always
 *     powered without a blanket NVreg_DynamicPowerManagement=0.
 *
 * Sovereignty / layer (per docs/architecture-and-modularity.md):
 *   L1 (NVIDIA fork) — justified because the kthread needs:
 *     - access to nv_state_t internals (regs->map)
 *     - lifecycle binding to nvidia.ko probe/remove
 *     - call into os_pci_set_disconnected (project-added kernel-open API)
 *
 * Heisenbug acknowledgement (per memory feedback_observability_perturbs_bug):
 *   A 5 Hz active MMIO read is more perturbing than passive bpftrace.
 *   The runtime kill-switch (NVreg_TbEgpuWatchdogEnable) and per-device
 *   counters exist so we can A/B characterise whether the watchdog
 *   itself materially changes the bug rate. The 2026-05-05 freeze
 *   (which fired without heavy observability) suggests the bug is
 *   not purely Heisenbug-driven; we expect the watchdog to provide
 *   real signal rather than perturb the bug away.
 */

#include "os-interface.h"
#include "nv-linux.h"
#include "nv-qwatchdog.h"

#include <linux/kthread.h>
#include <linux/delay.h>
#include <linux/slab.h>
#include <linux/err.h>
#include <linux/moduleparam.h>

/* Module parameters */

static unsigned int NVreg_TbEgpuWatchdogEnable = 1;
module_param(NVreg_TbEgpuWatchdogEnable, uint, 0644);
MODULE_PARM_DESC(NVreg_TbEgpuWatchdogEnable,
    "AORUS Lever Q-watchdog: enable kthread heartbeat MMIO probe "
    "(1 = on (default), 0 = off). Runtime-toggleable; takes effect "
    "next probe cycle.");

static unsigned int NVreg_TbEgpuWatchdogIntervalMs = 200;
module_param(NVreg_TbEgpuWatchdogIntervalMs, uint, 0644);
MODULE_PARM_DESC(NVreg_TbEgpuWatchdogIntervalMs,
    "AORUS Lever Q-watchdog: probe period in milliseconds "
    "(default 200, clamped to [10, 60000]).");

#define TB_EGPU_QWATCHDOG_MIN_INTERVAL_MS  10
#define TB_EGPU_QWATCHDOG_MAX_INTERVAL_MS  60000

/* PMC_BOOT_0 lives at BAR0 offset 0 across all NVIDIA architectures.
 * Hardcoded here to keep this file independent of the RM-side
 * NV_PMC_BOOT_0 constant from src/common/inc/swref/published/nv_ref.h. */
#define TB_EGPU_QWATCHDOG_PMC_BOOT_0_OFFSET  0u
#define TB_EGPU_QWATCHDOG_DEAD_BUS_VALUE     0xFFFFFFFFu

static int tb_egpu_qwatchdog_thread(void *data)
{
    nv_linux_state_t        *nvl = (nv_linux_state_t *)data;
    nv_state_t              *nv  = NV_STATE_PTR(nvl);
    struct tb_egpu_qwatchdog  *qwd = nvl->qwd;
    volatile NvU32          *regs32;
    NvU32                    boot_0;
    unsigned int             interval_ms;
    int                      detected_logged = 0;

    NV_DEV_PRINTF(NV_DBG_INFO, nv,
        "AORUS Lever Q-watchdog: kthread started (interval=%ums, enable=%u)\n",
        NVreg_TbEgpuWatchdogIntervalMs, NVreg_TbEgpuWatchdogEnable);

    while (!kthread_should_stop())
    {
        /* Re-read interval each cycle so runtime tuning takes effect */
        interval_ms = NVreg_TbEgpuWatchdogIntervalMs;
        if (interval_ms < TB_EGPU_QWATCHDOG_MIN_INTERVAL_MS)
            interval_ms = TB_EGPU_QWATCHDOG_MIN_INTERVAL_MS;
        if (interval_ms > TB_EGPU_QWATCHDOG_MAX_INTERVAL_MS)
            interval_ms = TB_EGPU_QWATCHDOG_MAX_INTERVAL_MS;

        msleep_interruptible(interval_ms);

        if (kthread_should_stop())
            break;

        /* Skip cycle if disabled at runtime */
        if (!NVreg_TbEgpuWatchdogEnable)
            continue;

        /* Defensive: skip if regs torn down (early probe / late remove
         * race window — kthread_stop should prevent this but belt and
         * suspenders) */
        if (!nv || !nv->regs || !nv->regs->map)
            continue;

        /* Skip if already declared disconnected — Q-passive will
         * short-circuit subsequent userspace reads, no need to log
         * additional Q-watchdog detections during the same disconnect
         * episode */
        if (os_pci_is_disconnected(nv->handle))
            continue;

        /* Active heartbeat: read PMC_BOOT_0 directly via volatile MMIO.
         * Bypasses osDevReadReg032 (Q-active wrapper) deliberately so
         * Q-watchdog firings are cleanly attributable in dmesg vs
         * Q-active firings. PMC_BOOT_0 returns the chip ID on a healthy
         * GPU and 0xFFFFFFFF on a dead bus — single read suffices for
         * the dead-bus determination. */
        regs32 = (volatile NvU32 *)nv->regs->map;
        boot_0 = regs32[TB_EGPU_QWATCHDOG_PMC_BOOT_0_OFFSET];
        atomic_inc(&qwd->cycles);

        if (boot_0 == TB_EGPU_QWATCHDOG_DEAD_BUS_VALUE)
        {
            atomic_inc(&qwd->detections);

            if (!detected_logged)
            {
                detected_logged = 1;
                NV_DEV_PRINTF(NV_DBG_ERRORS, nv,
                    "AORUS Lever Q-watchdog: kthread DETECTED dead bus "
                    "(PMC_BOOT_0=0x%08x after %d cycles).\n"
                    "  action: os_pci_set_disconnected called; "
                    "subsequent ioctl-path MMIO reads will short-circuit "
                    "via Q-passive.\n",
                    boot_0, atomic_read(&qwd->cycles));
            }

            os_pci_set_disconnected(nv->handle);
            /* keep looping: counters keep ticking; if disconnect ever
             * clears we'll re-fire and re-log */
        }
        else
        {
            /* Healthy reading; reset latch so a future episode logs again */
            detected_logged = 0;
        }
    }

    NV_DEV_PRINTF(NV_DBG_INFO, nv,
        "AORUS Lever Q-watchdog: kthread stopped "
        "(cycles=%d detections=%d)\n",
        atomic_read(&qwd->cycles), atomic_read(&qwd->detections));

    return 0;
}

/*
 * AORUS Lever Q-watchdog Tier 2 (Gap 2 closer, 2026-05-06): expose
 * per-device atomic counters via sysfs. Userspace can read:
 *   /sys/bus/pci/devices/0000:04:00.0/tb_egpu_qwatchdog_cycles
 *   /sys/bus/pci/devices/0000:04:00.0/tb_egpu_qwatchdog_detections
 * to observe kthread probe rate and dead-bus detection events
 * cumulatively. Read-only (mode 0444). Persists for the device's
 * driver-bound lifetime; reset by module reload or device remove.
 */
static ssize_t tb_egpu_qwatchdog_cycles_show(struct device *dev,
                                            struct device_attribute *attr,
                                            char *buf)
{
    struct pci_dev *pdev = to_pci_dev(dev);
    nv_linux_state_t *nvl = pci_get_drvdata(pdev);
    if (!nvl || !nvl->qwd)
        return scnprintf(buf, PAGE_SIZE, "0\n");
    return scnprintf(buf, PAGE_SIZE, "%d\n", atomic_read(&nvl->qwd->cycles));
}

static ssize_t tb_egpu_qwatchdog_detections_show(struct device *dev,
                                                struct device_attribute *attr,
                                                char *buf)
{
    struct pci_dev *pdev = to_pci_dev(dev);
    nv_linux_state_t *nvl = pci_get_drvdata(pdev);
    if (!nvl || !nvl->qwd)
        return scnprintf(buf, PAGE_SIZE, "0\n");
    return scnprintf(buf, PAGE_SIZE, "%d\n", atomic_read(&nvl->qwd->detections));
}

static DEVICE_ATTR(tb_egpu_qwatchdog_cycles, 0444,
                   tb_egpu_qwatchdog_cycles_show, NULL);
static DEVICE_ATTR(tb_egpu_qwatchdog_detections, 0444,
                   tb_egpu_qwatchdog_detections_show, NULL);

int tb_egpu_qwatchdog_init(nv_linux_state_t *nvl)
{
    struct tb_egpu_qwatchdog *qwd;
    nv_state_t             *nv = NV_STATE_PTR(nvl);

    if (!NVreg_TbEgpuWatchdogEnable)
    {
        NV_DEV_PRINTF(NV_DBG_INFO, nv,
            "AORUS Lever Q-watchdog: disabled at module load "
            "(NVreg_TbEgpuWatchdogEnable=0); kthread not spawned\n");
        nvl->qwd = NULL;
        return 0;
    }

    /* Only watch Thunderbolt/USB4-attached (external) GPUs. The watchdog
     * exists to catch the TB-tunnel dead-bus wedge, which an internal GPU
     * cannot hit; gating here also means an internal GPU left on RTD3 is
     * never probed by the 5 Hz MMIO heartbeat. Same external-GPU signal the
     * ReBAR patch (nv-pci.c) keys on. The watched eGPU is separately pinned
     * out of D3cold (power/control=on), so its heartbeat MMIO stays valid. */
    if (!nvl->pci_dev || !pci_is_thunderbolt_attached(nvl->pci_dev))
    {
        NV_DEV_PRINTF(NV_DBG_INFO, nv,
            "AORUS Lever Q-watchdog: GPU is not Thunderbolt-attached; "
            "kthread not spawned (internal GPU)\n");
        nvl->qwd = NULL;
        return 0;
    }

    qwd = kzalloc(sizeof(*qwd), GFP_KERNEL);
    if (!qwd)
    {
        NV_DEV_PRINTF(NV_DBG_ERRORS, nv,
            "AORUS Lever Q-watchdog: kzalloc failed; "
            "continuing without watchdog\n");
        return -ENOMEM;
    }

    atomic_set(&qwd->cycles, 0);
    atomic_set(&qwd->detections, 0);

    /* Publish nvl->qwd BEFORE kthread_run. kthread_run creates AND wakes
     * the thread, which may run on another CPU before kthread_run returns;
     * the thread reads `qwd = nvl->qwd` at entry, so assigning after the
     * spawn left a window where it dereferenced a NULL nvl->qwd
     * (atomic_inc(&qwd->cycles)). cycles/detections are already initialized
     * above and the thread never reads qwd->thread, so publishing here is
     * safe. On kthread_run failure, unpublish before freeing. */
    nvl->qwd = qwd;

    qwd->thread = kthread_run(tb_egpu_qwatchdog_thread, nvl,
                              "aorus-qwd-%02x%02x",
                              nv->pci_info.bus, nv->pci_info.slot);
    if (IS_ERR(qwd->thread))
    {
        int err = PTR_ERR(qwd->thread);
        NV_DEV_PRINTF(NV_DBG_ERRORS, nv,
            "AORUS Lever Q-watchdog: kthread_run failed: %d; "
            "continuing without watchdog\n", err);
        nvl->qwd = NULL;
        kfree(qwd);
        return err;
    }

    /* Tier 2: register sysfs counters. Failure is non-fatal — kthread
     * still runs, just without userspace-visible counters. */
    if (nvl->pci_dev)
    {
        if (device_create_file(&nvl->pci_dev->dev, &dev_attr_tb_egpu_qwatchdog_cycles) != 0)
            NV_DEV_PRINTF(NV_DBG_INFO, nv,
                "AORUS Lever Q-watchdog: device_create_file(cycles) failed\n");
        if (device_create_file(&nvl->pci_dev->dev, &dev_attr_tb_egpu_qwatchdog_detections) != 0)
            NV_DEV_PRINTF(NV_DBG_INFO, nv,
                "AORUS Lever Q-watchdog: device_create_file(detections) failed\n");
    }

    return 0;
}

void tb_egpu_qwatchdog_stop(nv_linux_state_t *nvl)
{
    struct tb_egpu_qwatchdog *qwd;

    if (!nvl)
        return;

    /* Tier 2: remove sysfs counters before tearing down the kthread. */
    if (nvl->pci_dev)
    {
        device_remove_file(&nvl->pci_dev->dev, &dev_attr_tb_egpu_qwatchdog_cycles);
        device_remove_file(&nvl->pci_dev->dev, &dev_attr_tb_egpu_qwatchdog_detections);
    }

    qwd = nvl->qwd;
    if (!qwd)
        return;

    if (qwd->thread)
    {
        /* kthread_stop blocks until the thread returns from its
         * current sleep — bounded by interval_ms (max 60s) */
        kthread_stop(qwd->thread);
        qwd->thread = NULL;
    }

    kfree(qwd);
    nvl->qwd = NULL;
}
