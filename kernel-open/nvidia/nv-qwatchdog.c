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
 *   - DPM-aware backoff (this driver is configured with
 *     NVreg_DynamicPowerManagement=0, so probe is always safe)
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

#include "nv-lever-m-recover.h"  /* tb_egpu_dump_aer_trigger_event() */

#include <linux/kthread.h>
#include <linux/delay.h>
#include <linux/slab.h>
#include <linux/err.h>
#include <linux/moduleparam.h>
#include <linux/jiffies.h>
#include <linux/device.h>
#include <linux/sysfs.h>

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

                /* AORUS Mode B telemetry S1 + S3 (2026-05-08): on first
                 * detection of an episode, dump full AER + DPC + link
                 * state to dmesg AND populate persistent S3 state. Inside
                 * the latch so it fires once per episode. */
                qwd->last_detection_jiffies = jiffies;
                qwd->last_pmc_boot_0        = boot_0;
                tb_egpu_dump_aer_trigger_event(nvl->pci_dev, "qwatchdog-detect",
                                              &qwd->last_aer);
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

/* AORUS Mode B telemetry S3 (2026-05-08): persistent detection state. */

static ssize_t tb_egpu_qwatchdog_last_detection_jiffies_show(
    struct device *dev, struct device_attribute *attr, char *buf)
{
    struct pci_dev *pdev = to_pci_dev(dev);
    nv_linux_state_t *nvl = pci_get_drvdata(pdev);
    if (!nvl || !nvl->qwd)
        return scnprintf(buf, PAGE_SIZE, "0\n");
    return scnprintf(buf, PAGE_SIZE, "%lu\n", nvl->qwd->last_detection_jiffies);
}

static ssize_t tb_egpu_qwatchdog_last_pmc_boot_0_show(
    struct device *dev, struct device_attribute *attr, char *buf)
{
    struct pci_dev *pdev = to_pci_dev(dev);
    nv_linux_state_t *nvl = pci_get_drvdata(pdev);
    if (!nvl || !nvl->qwd)
        return scnprintf(buf, PAGE_SIZE, "0x00000000\n");
    return scnprintf(buf, PAGE_SIZE, "0x%08x\n", nvl->qwd->last_pmc_boot_0);
}

static ssize_t tb_egpu_qwatchdog_last_aer_summary_show(
    struct device *dev, struct device_attribute *attr, char *buf)
{
    struct pci_dev *pdev = to_pci_dev(dev);
    nv_linux_state_t *nvl = pci_get_drvdata(pdev);
    struct tb_egpu_qwatchdog_aer_snapshot *s;

    if (!nvl || !nvl->qwd)
        return scnprintf(buf, PAGE_SIZE, "(no qwatchdog state)\n");
    s = &nvl->qwd->last_aer;
    if (!s->valid)
        return scnprintf(buf, PAGE_SIZE,
            "(no detection event yet — qwatchdog has run %d cycles)\n",
            atomic_read(&nvl->qwd->cycles));
    return scnprintf(buf, PAGE_SIZE,
        "GPU_AER_UESta=0x%08x  CESta=0x%08x\n"
        "Br_AER_UESta=0x%08x   CESta=0x%08x\n"
        "Root_AER_UESta=0x%08x CESta=0x%08x\n"
        "Root_RootSta=0x%08x   DPC_Status=0x%04x\n"
        "captured_at_jiffies=%lu pmc_boot_0=0x%08x\n",
        s->gpu_aer_uesta, s->gpu_aer_cesta,
        s->br_aer_uesta, s->br_aer_cesta,
        s->root_aer_uesta, s->root_aer_cesta,
        s->root_rootsta, s->dpc_status,
        nvl->qwd->last_detection_jiffies, nvl->qwd->last_pmc_boot_0);
}

static DEVICE_ATTR(tb_egpu_qwatchdog_last_detection_jiffies, 0444,
                   tb_egpu_qwatchdog_last_detection_jiffies_show, NULL);
static DEVICE_ATTR(tb_egpu_qwatchdog_last_pmc_boot_0, 0444,
                   tb_egpu_qwatchdog_last_pmc_boot_0_show, NULL);
static DEVICE_ATTR(tb_egpu_qwatchdog_last_aer_summary, 0444,
                   tb_egpu_qwatchdog_last_aer_summary_show, NULL);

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

    qwd->thread = kthread_run(tb_egpu_qwatchdog_thread, nvl,
                              "aorus-qwd-%02x%02x",
                              nv->pci_info.bus, nv->pci_info.slot);
    if (IS_ERR(qwd->thread))
    {
        int err = PTR_ERR(qwd->thread);
        NV_DEV_PRINTF(NV_DBG_ERRORS, nv,
            "AORUS Lever Q-watchdog: kthread_run failed: %d; "
            "continuing without watchdog\n", err);
        kfree(qwd);
        nvl->qwd = NULL;
        return err;
    }

    nvl->qwd = qwd;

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
        /* S3 telemetry sysfs (2026-05-08). */
        if (device_create_file(&nvl->pci_dev->dev, &dev_attr_tb_egpu_qwatchdog_last_detection_jiffies) != 0)
            NV_DEV_PRINTF(NV_DBG_INFO, nv,
                "AORUS Lever Q-watchdog: device_create_file(last_detection_jiffies) failed\n");
        if (device_create_file(&nvl->pci_dev->dev, &dev_attr_tb_egpu_qwatchdog_last_pmc_boot_0) != 0)
            NV_DEV_PRINTF(NV_DBG_INFO, nv,
                "AORUS Lever Q-watchdog: device_create_file(last_pmc_boot_0) failed\n");
        if (device_create_file(&nvl->pci_dev->dev, &dev_attr_tb_egpu_qwatchdog_last_aer_summary) != 0)
            NV_DEV_PRINTF(NV_DBG_INFO, nv,
                "AORUS Lever Q-watchdog: device_create_file(last_aer_summary) failed\n");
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
        /* S3 telemetry sysfs cleanup (2026-05-08). */
        device_remove_file(&nvl->pci_dev->dev, &dev_attr_tb_egpu_qwatchdog_last_detection_jiffies);
        device_remove_file(&nvl->pci_dev->dev, &dev_attr_tb_egpu_qwatchdog_last_pmc_boot_0);
        device_remove_file(&nvl->pci_dev->dev, &dev_attr_tb_egpu_qwatchdog_last_aer_summary);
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
