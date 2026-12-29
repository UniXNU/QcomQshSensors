// SPDX-License-Identifier: BSD-2-Clause-Patent
// Pure-kernel SM8550 ADSP sensors PD FastRPC reverse file service over Sm8550Platform IPC
// (QcomGlink / QcomQrtr / SmmuBypass / AppsSmmuLock).
// 16 KiB CPU page safe: all FastRPC arena, bounce, and SMMU mappings are PAGE_SIZE (>= 16 KiB) aligned.
#include <IOKit/IOLib.h>
#include <IOKit/IODeviceMemory.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <kern/thread.h>
#include <kern/sched_prim.h>
#include <kern/clock.h>
#include <mach/vm_param.h>
#include <pexpert/pexpert.h>
#include <sys/types.h>
#include <sys/fcntl.h>
#include <sys/vnode.h>
#include <sys/uio.h>
#include <sys/kauth.h>
#include <sys/proc.h>
#include "AppsSmmuLock.h"

extern "C" int vn_rdwr(enum uio_rw rw, struct vnode *vp, caddr_t base, int len, off_t offset, enum uio_seg segflg, int ioflg,
                       kauth_cred_t cred, int *aresid, proc_t p);
extern "C" {
#include "QcomGlink.h"
#include "QcomQrtr.h"
#include "SmmuBypass.h"
#include "SensorsRpc.h"
QcomQrtr *qcom_qsh_qrtr_get(void);
QcomGlinkChannel *qcom_qsh_fastrpc_channel(void);
int qcom_qsh_fastrpc_send(QcomGlinkChannel *ch, const void *data, uint32_t length);
void qcom_qsh_fastrpc_set_rx(void (*fn)(void *, const uint8_t *, uint32_t));
int fuxi_sensors_rpc_start(uint32_t log_level);
int fuxi_sensors_rpc_status(SsrStatus *out);
void fuxi_sensors_rpc_log_smmu(const char *tag);
}

namespace {
constexpr uint64_t kPageSize = (PAGE_SIZE > 0x4000ULL) ? static_cast<uint64_t>(PAGE_SIZE) : 0x4000ULL;
constexpr uint64_t kPageMask = kPageSize - 1ULL;

constexpr uint64_t kArenaPa = 0xd0800000ULL;
constexpr uint32_t kBank = 4;
constexpr uint64_t kSmmuPhys = 0x15000000ULL, kSmmuSize = 0x00100000ULL;
constexpr uint16_t kStreams[] = {0x1004u, 0x1084u, 0x1064u};
constexpr uint32_t kSnsClientSvc = 0x190;
const char kPackAddon[] = "/private/var/ngpu/sensors/pack.bin";
const char kPackPersist[] = "/private/var/db/fuxi-sensors/pack.bin";
// This phone's own calibration: make-sensor-pack.py with only STAGE/persist. fuxisensorspersist=0 leaves it out.
const char kPersistRegistry[] = "/private/var/db/fuxi-sensors/persist.bin";
const char *gActivePack = kPackAddon;

static_assert((kArenaPa & (0x4000ULL - 1ULL)) == 0, "FastRPC arena PA must be 16 KiB aligned");
static_assert((SSR_ARENA_BYTES & (0x4000u - 1u)) == 0, "FastRPC arena size must be 16 KiB aligned");
static_assert((SSR_BOUNCE & (0x4000u - 1u)) == 0, "FastRPC bounce size must be 16 KiB aligned");
static_assert((kSmmuPhys & (0x4000ULL - 1ULL)) == 0 && (kSmmuSize & (0x4000ULL - 1ULL)) == 0, "SMMU MMIO must be 16 KiB aligned");

SsrCore *gCore;
IOMemoryMap *gArena;
volatile uint32_t gPending;

uint64_t nowMs(void *) {
    uint64_t ns = 0;
    absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
    return ns / 1000000ull;
}
// Lock-free wakeup: receive() runs synchronously on the high-priority ADSP GLINK pump
// thread (shared with audio) and must never acquire a blocking IOLock.
void wake() {
    __atomic_store_n(&gPending, 1u, __ATOMIC_SEQ_CST);
    thread_wakeup((event_t)&gPending);
}
void receive(void *, const uint8_t *data, uint32_t length) {
    if (!gCore || length < 12 || data[0] != SSR_PD_SENSORS) return;
    ssr_core_receive(gCore, data, length);
    wake();
}
int send(void *, const uint8_t *m, uint32_t n) { return qcom_qsh_fastrpc_send(qcom_qsh_fastrpc_channel(), m, n) ? -1 : 0; }
void waitFor(void *, uint32_t ms) {
    if (__atomic_exchange_n(&gPending, 0u, __ATOMIC_SEQ_CST)) return;
    uint64_t deadline = 0;
    clock_interval_to_deadline(ms ? ms : 1u, kMillisecondScale, &deadline);
    assert_wait_deadline((event_t)&gPending, THREAD_UNINT, deadline);
    if (__atomic_exchange_n(&gPending, 0u, __ATOMIC_SEQ_CST)) {
        clear_wait(current_thread(), THREAD_AWAKENED);
        return;
    }
    (void)thread_block(THREAD_CONTINUE_NULL);
    (void)__atomic_exchange_n(&gPending, 0u, __ATOMIC_ACQ_REL);
}
void trace(void *, const char *line) { if (line) { IOLog("%s\n", line); } }
void publish(void *) { __asm__ volatile("dsb sy" ::: "memory"); }

uint32_t smmuRd(void *ctx, unsigned o) { return *reinterpret_cast<volatile uint32_t *>(reinterpret_cast<uintptr_t>(ctx) + o); }
void smmuWr(void *ctx, unsigned o, uint32_t v) {
    *reinterpret_cast<volatile uint32_t *>(reinterpret_cast<uintptr_t>(ctx) + o) = v;
    __asm__ volatile("dsb sy" ::: "memory");
}
int prepare(void *) {
    const uint64_t alignedPhys = kSmmuPhys & ~kPageMask;
    const uint64_t pageOff = kSmmuPhys & kPageMask;
    const uint64_t alignedSize = (pageOff + kSmmuSize + kPageMask) & ~kPageMask;
    IOMemoryDescriptor *md = IOMemoryDescriptor::withPhysicalAddress(alignedPhys, alignedSize, kIODirectionInOut);
    IOMemoryMap *map = md ? md->map(kIOMapInhibitCache) : nullptr;
    OSSafeReleaseNULL(md);
    if (!map) return -12;
    uint32_t mask = 0;
    const char *why = "";
    {
        AppsSmmuLock lock;
        struct smmu_io io = { reinterpret_cast<void *>(map->getVirtualAddress() + pageOff), smmuRd, smmuWr };
        for (unsigned i = 0; i < sizeof kStreams / sizeof *kStreams; ++i) {
            struct smmu_plan plan = smmu_plan_bypass(&io, kStreams[i], kArenaPa, SSR_ARENA_BYTES);
            const char *e = plan.error ? plan.error : smmu_configure_bypass(&io, &plan, kStreams[i]);
            if (!e) mask |= 1u << i; else why = e;
        }
    }
    map->release();
    IOLog("[sensors] smmu pass-through mask %#x %s\n", mask, why);
    return (mask & 1u) ? 0 : -5;
}

int openedSize(const char *const *paths, unsigned count, const char **opened, uint64_t *size) {
    vfs_context_t ctx = vfs_context_create(nullptr);
    if (!ctx) return SsrPackError;
    vnode_t vp = nullptr;
    int err = ENOENT;
    for (unsigned i = 0; i < count; ++i) {
        err = vnode_open(paths[i], FREAD | O_NOFOLLOW, 0, 0, &vp, ctx);
        if (!err) { *opened = paths[i]; break; }
        if (err != ENOENT) break;
    }
    int rc = err == ENOENT ? SsrPackNotYet : err ? SsrPackError : SsrPackOk;
    if (!err) {
        struct vnode_attr va;
        VATTR_INIT(&va);
        VATTR_WANTED(&va, va_data_size);
        if (vnode_getattr(vp, &va, ctx) || !VATTR_IS_SUPPORTED(&va, va_data_size)) rc = SsrPackError;
        else *size = va.va_data_size;
        vnode_close(vp, FREAD, ctx);
    }
    vfs_context_rele(ctx);
    return rc;
}
int readAt(const char *path, uint64_t offset, void *to, uint32_t length) {
    if (!length) return 0;
    vfs_context_t ctx = vfs_context_create(nullptr);
    if (!ctx) return -1;
    vnode_t vp = nullptr;
    int err = vnode_open(path, FREAD | O_NOFOLLOW, 0, 0, &vp, ctx);
    int resid = 0;
    if (!err) {
        err = vn_rdwr(UIO_READ, vp, (caddr_t)to, (int)length, (off_t)offset, UIO_SYSSPACE, IO_NOAUTH,
                      vfs_context_ucred(ctx), &resid, vfs_context_proc(ctx));
        vnode_close(vp, FREAD, ctx);
    }
    vfs_context_rele(ctx);
    return (!err && !resid) ? 0 : -1;
}
int packSize(void *, uint64_t *size) {
    static const char *const kPaths[] = { kPackAddon, kPackPersist };
    return openedSize(kPaths, 2, &gActivePack, size);
}
int packRead(void *, uint64_t offset, void *to, uint32_t length) { return readAt(gActivePack, offset, to, length); }
int persistSize(void *, uint64_t *size) {
    static const char *const kPaths[] = { kPersistRegistry };
    uint32_t enabled = 1;
    const char *opened = nullptr;
    if (PE_parse_boot_argn("fuxisensorspersist", &enabled, sizeof enabled) && !enabled) return SsrPackAbsent;
    return openedSize(kPaths, 1, &opened, size);
}
int persistRead(void *, uint64_t offset, void *to, uint32_t length) { return readAt(kPersistRegistry, offset, to, length); }
void *alloc(void *, uint32_t bytes) { return bytes ? IOMallocZero(bytes) : nullptr; }

void rpcThread(void *, wait_result_t) {
    QcomGlinkChannel *ch = nullptr;
    for (int i = 0; i < 1800 && !(ch = qcom_qsh_fastrpc_channel()); ++i) IOSleep(100);
    if (!ch) { IOLog("[sensors] no fastrpc channel\n"); thread_terminate(current_thread()); return; }
    qcom_qsh_fastrpc_set_rx(receive);
    ssr_core_channel(gCore, 1);
    wake();
    bool announced = false;
    uint64_t lastCheck = 0;
    while (ssr_core_step(gCore)) {
        const uint64_t now = nowMs(nullptr);
        if (!announced && now - lastCheck > 2000) {
            lastCheck = now;
            QcomQrtr *q = qcom_qsh_qrtr_get();
            if (q && qcom_qrtr_find_remote(q, kSnsClientSvc) >= 0) {
                announced = true;
                IOLog("[sensors] SNS client service 0x190 is up (stage %d calls %u opens %u missing %u)\n",
                      (int)gCore->status.stage, gCore->status.calls, gCore->status.opens, gCore->status.missing);
            }
        }
    }
    IOLog("[sensors] rpc stopped stage %d err %d calls %u opens %u missing %u note %s\n",
          (int)gCore->status.stage, (int)gCore->status.error, gCore->status.calls,
          gCore->status.opens, gCore->status.missing, gCore->status.note);
    thread_terminate(current_thread());
}
} // namespace

extern "C" int fuxi_sensors_rpc_status(SsrStatus *out) {
    if (!out || !gCore) return -19;
    *out = gCore->status;
    return 0;
}
extern "C" void fuxi_sensors_rpc_log_smmu(const char *) {}

extern "C" int fuxi_sensors_rpc_start(uint32_t log_level) {
    if (gCore) return 0;
    if ((kArenaPa & kPageMask) != 0 || (SSR_ARENA_BYTES & kPageMask) != 0) return -22;
    IODeviceMemory *d = IODeviceMemory::withRange(kArenaPa, SSR_ARENA_BYTES);
    gArena = d ? d->map(kIOMapAnywhere | kIOMapWriteCombineCache) : nullptr;
    OSSafeReleaseNULL(d);
    gCore = static_cast<SsrCore *>(IOMallocZero(sizeof(SsrCore)));
    uint8_t *bounce = static_cast<uint8_t *>(IOMallocZero(SSR_BOUNCE));
    if (!gArena || !gCore || !bounce) { IOLog("[sensors] setup failed\n"); return -12; }
    volatile uint8_t *a = reinterpret_cast<volatile uint8_t *>(gArena->getVirtualAddress());
    for (uint32_t i = 0; i < SSR_ARENA_BYTES; ++i) a[i] = 0;
    __asm__ volatile("dsb sy" ::: "memory");
    static const SsrOps kOps = { nullptr, nowMs, send, waitFor, trace, publish, prepare, packSize, packRead, alloc, persistSize, persistRead };
    const SsrConfig cfg = {
        reinterpret_cast<uint8_t *>(gArena->getVirtualAddress()), kArenaPa, SSR_ARENA_BYTES, bounce, 4242, kBank, log_level
    };
    ssr_core_init(gCore, &kOps, &cfg);
    thread_t th = nullptr;
    if (kernel_thread_start(rpcThread, nullptr, &th) == KERN_SUCCESS) thread_deallocate(th);
    IOLog("[sensors] rpc service started (arena %#llx size %#x bank %u page %#llx)\n",
          kArenaPa, SSR_ARENA_BYTES, kBank, kPageSize);
    return 0;
}
