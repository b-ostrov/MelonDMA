/*
 * MlxUserClient.cpp — DriverKit user client (app ↔ DEXT boundary).
 *
 * Selector table and POD ABI structs live in MlxUCIO.h (shared with userspace).
 * The kext used IOExternalMethodDispatch + OSArray/OSData ownership tracking;
 * the DEXT uses IOUserClientMethodDispatch + the same ownership logic via
 * OSArray/OSData (both available in DriverKit).
 *
 * Doorbell model: Option B (kernel-mediated posting, REMEDIATION_PLAN §7.1).
 * SQ/RQ/CQ/UAR and DB records are deliberately not mapped into the client;
 * posting and CQ polling use bounded kernel-mediated methods.
 *
 * iig dispatch: Start/Stop/CopyClientMemoryForType/AsyncCompletion are LOCAL
 * → defined as *_Impl; init/free/ExternalMethod are virtual overrides → direct.
 */
#include "MlxDriverKitCompat.h"
#include "../ib/MlxRoCE.hpp"
#include "../ib/MlxCQ.hpp"
#include "../ib/MlxMR.hpp"
#include "../ib/MlxQP.hpp"
#include "../ib/MlxAH.hpp"
#include "../ib/MlxGID.hpp"
#include "../ib/MlxCC.hpp"
#include "core/MlxCmd.hpp"
#include "core/MlxFwPages.hpp"
#include "core/MlxEQ.hpp"
#include "core/MlxHealth.hpp"
#include "core/MlxUAR.hpp"
#include "hw/MlxHCA.hpp"
#include "hw/MlxIfcHelpers.hpp"
#include "MlxUCIO.h"
#include "MlxSafety.hpp"
#include "MlxSRQ.hpp"
#include "MlxPCIDriver.h"

#include <DriverKit/IOLib.h>
#include <DriverKit/IOService.h>
#include <DriverKit/OSArray.h>
#include <DriverKit/OSBoolean.h>
#include <DriverKit/OSData.h>
#include <DriverKit/OSDictionary.h>
#include <DriverKit/IOMemoryDescriptor.h>
#include <string.h>
#include <time.h>

#define MLX_UC_LOG(fmt, ...)  IOLog("MlxUserClient: " fmt "\n", ##__VA_ARGS__)

/* Opaque client-token registry (P0.3). Raw firmware IDs are resolved only at
 * this ABI boundary; MlxQP/MlxCQ/MlxMR keep working with raw IDs. A token is
 * (type << 21) | (generation << 9) | slot — 24 bits total, so it fits the
 * 24-bit handle field of IOConnectMapMemory64's uint32_t memoryType (kind byte
 * + 24-bit handle); a 32-bit token's top 8 bits were truncated there, which
 * broke the CQE/SQ/RQ memory mapping with kIOReturnNotPermitted. Generation
 * comes from ONE global counter shared by every UserClient in this DEXT
 * process, so two clients can never mint the same token (cross-client
 * isolation) and a stale token never aliases a recycled raw ID within a
 * 12-bit generation epoch (4096 mints per slot). */
enum { MLX_T_PD = 0, MLX_T_QP, MLX_T_CQ, MLX_T_MR, MLX_T_MW, MLX_T_SRQ, MLX_T_COUNT };
#define MLX_T_SLOT_BITS 9u
#define MLX_T_SLOTS     (1u << MLX_T_SLOT_BITS)          /* 512 */
#define MLX_T_GEN_BITS  12u
#define MLX_T_GEN_MASK  ((1u << MLX_T_GEN_BITS) - 1u)    /* 0xfff */
#define MLX_T_GEN_SHIFT MLX_T_SLOT_BITS
#define MLX_T_TYPE_SHIFT (MLX_T_SLOT_BITS + MLX_T_GEN_BITS) /* 21 */

/* Global generation counter: shared by all UserClients of one DEXT
 * process (DriverKit keeps all clients in one process). 12 bits =>
 * 4096 mints before wrap — (type, slot, gen) collisions between clients
 * are impossible until the generation wraps (unreachable in a live session). */
static uint32_t sTokenGen = 0;

struct MlxTokenSlot { uint32_t raw; uint32_t generation; uint8_t used; };

struct MlxUserClient_IVars {
    MlxRoCE        *fRoce;
    MlxPCIDriver   *fCore;
    bool            fDetached;   /* the driver tore down under this client */
    OSArray        *fOwnedPd;
    OSArray        *fOwnedQp;
    OSArray        *fOwnedSrq;
    OSArray        *fOwnedCq;
    OSArray        *fOwnedMr;
    OSArray        *fOwnedMw;
    OSArray        *fOwnedAh;
    OSArray        *fOwnedGid;
    struct MlxTokenSlot fToken[MLX_T_COUNT][MLX_T_SLOTS];
    IOLock         *fOwnedLock;
    /* Serializes ExternalMethod, CopyClientMemoryForType and Cleanup so token
     * resolution, ownership checks and teardown can never interleave. */
    IOLock         *fMethodLock;
    MlxClientDoorbellBundle *fFastBundle;
    /* P1.1: data-path methods are excluded from fMethodLock. fDataInflight
     * counts in-flight data-path calls; fDataTeardown blocks new ones once
     * Cleanup starts. Both are guarded by fOwnedLock. */
    uint32_t        fDataInflight;
    bool            fDataTeardown;
    bool            fPrivilegedDiagnostics;
    /* com.melondma.rdma.entitlement: raise QP/CQ/MR/MW quotas to the firmware
     * capability instead of the default per-client policy ceilings. */
    bool            fEntitledQuotas;
    /* P1.1 per-client quota counters (see MLX_UC_MAX_*_PER_CLIENT). */
    uint32_t        fQuotaPd;
    uint32_t        fQuotaQp;
    uint32_t        fQuotaCq;
    uint32_t        fQuotaMr;
    uint32_t        fQuotaMw;
    uint32_t        fQuotaMkeys;
    uint32_t        fQuotaAh;
    uint32_t        fQuotaGid;
    uint32_t        fQuotaDbRecords;
    uint64_t        fPinnedBytes;
    uint64_t        fFwCmdWindowStart;
    uint32_t        fFwCmdBurstUsed;

    /* P0 performance counters. Atomic increments keep data-path calls
     * independent while QueryPerf snapshots this client. */
    uint64_t        fPerfExternalMethods;
    uint64_t        fPerfExternalMethodNs;
    uint64_t        fPerfPostSendCalls;
    uint64_t        fPerfPostRecvCalls;
    uint64_t        fPerfPollCqCalls;
    uint64_t        fPerfSyncFastPathCalls;
    uint64_t        fPerfSyncQpTailsCalls;
    uint64_t        fPerfArmCqCalls;
    uint64_t        fPerfMrRegisters;
    uint64_t        fPerfMrDeregisters;
    uint64_t        fPerfMrBytes;
    uint64_t        fPerfCopiedBytes;
    /* Kernel-mediated MMIO doorbells rung for this client. A direct-UAR
     * client rings its own from userspace, so this stays flat there and the
     * two counters separate the direct path from the kernel path. */
    uint64_t        fPerfDoorbells;
    uint64_t        fPerfCqeConsumed;
    uint64_t        fPerfCqeErrors;
};

static inline void
MlxPerfAdd(uint64_t *counter, uint64_t value = 1)
{
    __atomic_fetch_add(counter, value, __ATOMIC_RELAXED);
}

/* Wraps a call that rings exactly one MMIO doorbell when it succeeds. Failed
 * posts unwind the producer index before returning, so they ring none. */
static inline kern_return_t
MlxPerfDoorbell(MlxUserClient_IVars *v, kern_return_t r)
{
    if (v && r == kIOReturnSuccess) MlxPerfAdd(&v->fPerfDoorbells);
    return r;
}

static void
MlxPerfCountSelector(MlxUserClient_IVars *v, uint64_t selector)
{
    if (!v) return;
    switch (selector) {
    case kMlxUCMethodPostSend:
    case kMlxUCMethodPostSendBatch:
    case kMlxUCMethodPostSendSge:
    case kMlxUCMethodPostSendInline:
    case kMlxUCMethodPostSendAtomic:
        MlxPerfAdd(&v->fPerfPostSendCalls); break;
    case kMlxUCMethodPostRecv:
    case kMlxUCMethodPostRecvBatch:
    case kMlxUCMethodPostRecvSge:
        MlxPerfAdd(&v->fPerfPostRecvCalls); break;
    case kMlxUCMethodPollCQ:
        MlxPerfAdd(&v->fPerfPollCqCalls); break;
    case kMlxUCMethodSyncFastPath:
    case kMlxUCMethodSyncRecvFastPath:
    case kMlxUCMethodSyncSendSge:
    case kMlxUCMethodSyncRecvSge:
        MlxPerfAdd(&v->fPerfSyncFastPathCalls); break;
    case kMlxUCMethodSyncQpTails:
        MlxPerfAdd(&v->fPerfSyncQpTailsCalls); break;
    case kMlxUCMethodArmCQ:
        MlxPerfAdd(&v->fPerfArmCqCalls); break;
    default: break;
    }
}

struct MlxPerfTimer {
    MlxUserClient_IVars *v;
    uint64_t start;
    MlxPerfTimer(MlxUserClient_IVars *value) : v(value),
        start(clock_gettime_nsec_np(CLOCK_UPTIME_RAW)) {}
    ~MlxPerfTimer()
    {
        if (v) MlxPerfAdd(&v->fPerfExternalMethodNs,
                         clock_gettime_nsec_np(CLOCK_UPTIME_RAW) - start);
    }
};

#define MlxUserClient_DECLARE_IVARS  struct MlxUserClient_IVars * ivars;

/* RAII: releases fMethodLock on every return path out of a serialized method
 * (ExternalMethod / CopyClientMemoryForType / Cleanup hold this per client). */
struct MlxMethodLockGuard {
    IOLock *lock;
    MlxMethodLockGuard(IOLock *l) : lock(l) { if (lock) IOLockLock(lock); }
    ~MlxMethodLockGuard() { if (lock) IOLockUnlock(lock); }
};

/* P1.1: data-path selectors (post/poll/sync/arm) skip fMethodLock and are
 * refcounted under fOwnedLock instead. They only read the token/ownership
 * tables (already under fOwnedLock) and take per-QP/CQ locks below, so they
 * need no cross-method serialization. Cleanup sets fDataTeardown and drains
 * fDataInflight to zero before freeing those tables. */
static bool
MlxIsDataPathSelector(uint64_t selector)
{
    switch (selector) {
    case kMlxUCMethodPollCQ:
    case kMlxUCMethodPostSend:
    case kMlxUCMethodPostRecv:
    case kMlxUCMethodPostSendBatch:
    case kMlxUCMethodPostRecvBatch:
    case kMlxUCMethodSyncFastPath:
    case kMlxUCMethodSyncRecvFastPath:
    case kMlxUCMethodPostSendSge:
    case kMlxUCMethodPostRecvSge:
    case kMlxUCMethodSyncSendSge:
    case kMlxUCMethodSyncRecvSge:
    case kMlxUCMethodPostLocalInv:
    case kMlxUCMethodPostSendInline:
    case kMlxUCMethodPostSendAtomic:
    case kMlxUCMethodPostUmrKlm:
    case kMlxUCMethodQueryCqCompletions:
    case kMlxUCMethodArmCQ:
    case kMlxUCMethodGetAsyncEvent:
    case kMlxUCMethodUpdateCqConsumer:
        return true;
    default:
        return false;
    }
}

struct MlxDataPathGuard {
    MlxUserClient_IVars *ivars;
    bool entered;
    MlxDataPathGuard(MlxUserClient_IVars *v) : ivars(v), entered(false) {
        if (!v || !v->fOwnedLock) return;
        IOLockLock(v->fOwnedLock);
        if (!v->fDataTeardown) { v->fDataInflight++; entered = true; }
        IOLockUnlock(v->fOwnedLock);
    }
    ~MlxDataPathGuard() {
        if (!entered || !ivars || !ivars->fOwnedLock) return;
        IOLockLock(ivars->fOwnedLock);
        ivars->fDataInflight--;
        IOLockUnlock(ivars->fOwnedLock);
    }
    bool ok() const { return entered; }
};

static uint32_t TokenMake(uint32_t type, uint32_t slot, uint32_t gen)
{
    return (type << MLX_T_TYPE_SHIFT) |
           ((gen & MLX_T_GEN_MASK) << MLX_T_GEN_SHIFT) |
           (slot & (MLX_T_SLOTS - 1u));
}

static uint32_t TokenCreate(MlxUserClient_IVars *v, uint32_t type, uint32_t raw)
{
    if (!v || !v->fOwnedLock || type >= MLX_T_COUNT || !raw) return 0;
    uint32_t gen = __atomic_fetch_add(&sTokenGen, 1u, __ATOMIC_RELAXED) &
                   MLX_T_GEN_MASK;
    if (!gen)
        gen = __atomic_fetch_add(&sTokenGen, 1u, __ATOMIC_RELAXED) &
              MLX_T_GEN_MASK;
    IOLockLock(v->fOwnedLock);
    for (uint32_t i = 0; i < MLX_T_SLOTS; i++) {
        struct MlxTokenSlot *s = &v->fToken[type][i];
        if (s->used) continue;
        s->generation = gen;
        s->raw = raw;
        s->used = 1;
        uint32_t t = TokenMake(type, i, gen);
        IOLockUnlock(v->fOwnedLock);
        return t;
    }
    IOLockUnlock(v->fOwnedLock);
    return 0;
}

/* Is there a slot left to track one more object of this type?
 *
 * Asked before an object is created, because the alternative is worse: a
 * resource that firmware has already created but this client cannot name has
 * to be destroyed again, and a destroy that fails puts the whole device into
 * DMA quarantine. Refusing early turns "the card stopped serving anyone" into
 * an ordinary out-of-resources answer, which a caller can act on. */
static bool TokenSlotAvailable(MlxUserClient_IVars *v, uint32_t type)
{
    if (!v || !v->fOwnedLock || type >= MLX_T_COUNT) return false;
    bool available = false;
    IOLockLock(v->fOwnedLock);
    for (uint32_t i = 0; i < MLX_T_SLOTS && !available; i++)
        if (!v->fToken[type][i].used) available = true;
    IOLockUnlock(v->fOwnedLock);
    return available;
}

/* Resolve/forRaw take fOwnedLock so a concurrent TokenDrop / slot reuse cannot
 * flip a live token into a different raw ID mid-read. */
static uint32_t TokenResolve(MlxUserClient_IVars *v, uint32_t token, uint32_t type)
{
    if (!v || !v->fOwnedLock || type >= MLX_T_COUNT ||
        (token >> MLX_T_TYPE_SHIFT) != type) return 0;
    uint32_t slot = token & (MLX_T_SLOTS - 1u);
    uint32_t gen = (token >> MLX_T_GEN_SHIFT) & MLX_T_GEN_MASK;
    IOLockLock(v->fOwnedLock);
    struct MlxTokenSlot *s = &v->fToken[type][slot];
    uint32_t raw = (s->used && s->generation == gen) ? s->raw : 0;
    IOLockUnlock(v->fOwnedLock);
    return raw;
}

static bool TokenDrop(MlxUserClient_IVars *v, uint32_t token, uint32_t type,
                      uint32_t *raw)
{
    if (!v || !v->fOwnedLock || type >= MLX_T_COUNT ||
        (token >> MLX_T_TYPE_SHIFT) != type) return false;
    uint32_t slot = token & (MLX_T_SLOTS - 1u);
    uint32_t gen = (token >> MLX_T_GEN_SHIFT) & MLX_T_GEN_MASK;
    if (slot >= MLX_T_SLOTS) return false;
    IOLockLock(v->fOwnedLock);
    struct MlxTokenSlot *s = &v->fToken[type][slot];
    bool ok = s->used && s->generation == gen;
    if (ok) {
        if (raw) *raw = s->raw;
        s->used = 0;
        s->raw = 0;
    }
    IOLockUnlock(v->fOwnedLock);
    return ok;
}

static uint32_t TokenForRaw(MlxUserClient_IVars *v, uint32_t type, uint32_t raw)
{
    if (!v || !v->fOwnedLock || type >= MLX_T_COUNT || !raw) return 0;
    IOLockLock(v->fOwnedLock);
    for (uint32_t i = 0; i < MLX_T_SLOTS; i++)
        if (v->fToken[type][i].used && v->fToken[type][i].raw == raw) {
            uint32_t t = TokenMake(type, i, v->fToken[type][i].generation);
            IOLockUnlock(v->fOwnedLock);
            return t;
        }
    IOLockUnlock(v->fOwnedLock);
    return 0;
}

/* Called under MlxRoCE's event lock. TokenForRaw takes this client's own lock
 * only long enough to inspect its generation table; it neither publishes a
 * raw handle nor mutates ownership. Device and port state remain device-wide
 * notifications, as they were before QP/CQ/SRQ events became tokenized. */
static bool AsyncEventBelongsToClient(void *context,
                                      const struct mlx_async_event *event)
{
    MlxUserClient_IVars *v = (MlxUserClient_IVars *)context;
    if (!v || !event) return false;
    switch (event->elementType) {
    case MLX_ASYNC_ELEMENT_CQ:
        return TokenForRaw(v, MLX_T_CQ, event->elementHandle) != 0;
    case MLX_ASYNC_ELEMENT_QP:
        return TokenForRaw(v, MLX_T_QP, event->elementHandle) != 0;
    case MLX_ASYNC_ELEMENT_SRQ:
        return TokenForRaw(v, MLX_T_SRQ, event->elementHandle) != 0;
    case MLX_ASYNC_ELEMENT_DEVICE:
    case MLX_ASYNC_ELEMENT_PORT:
        return true;
    default:
        return false;
    }
}

/* ---- P1.1 per-client quotas (DoS protection) ----
 * Reserving BEFORE the firmware command is the guarantee that a refused
 * request never leaves a partially-created resource. Counters are protected
 * by the same fOwnedLock that serializes ownership-table mutation. */
/* An entitled client may pin more; see MLX_UC_PINNED_BYTES_PER_CLIENT. */
static uint64_t ClientPinLimit(MlxUserClient_IVars *v)
{
    return v && v->fEntitledQuotas ? MLX_UC_PINNED_BYTES_PER_CLIENT_ENTITLED
                                   : MLX_UC_PINNED_BYTES_PER_CLIENT;
}

class MlxClientPinReservation {
    MlxUserClient_IVars *v;
    uint64_t bytes;
    bool reserved;
public:
    MlxClientPinReservation(MlxUserClient_IVars *client, uint64_t size)
        : v(client), bytes(size), reserved(false) {
        IOLockLock(v->fOwnedLock);
        reserved = mlxBytesCanReserve(v->fPinnedBytes, bytes, ClientPinLimit(v));
        if (reserved) v->fPinnedBytes += bytes;
        IOLockUnlock(v->fOwnedLock);
    }
    bool ok() const { return reserved; }
    void commit() { reserved = false; }
    ~MlxClientPinReservation() {
        if (reserved) {
            IOLockLock(v->fOwnedLock); v->fPinnedBytes -= bytes; IOLockUnlock(v->fOwnedLock);
        }
    }
};

static bool QuotaReserve(MlxUserClient_IVars *v, uint32_t *counter, uint32_t limit)
{
    if (!v || !counter || !v->fOwnedLock) return false;
    IOLockLock(v->fOwnedLock);
    bool ok = *counter < limit;
    if (ok) (*counter)++;
    IOLockUnlock(v->fOwnedLock);
    return ok;
}

static void QuotaRelease(MlxUserClient_IVars *v, uint32_t *counter)
{
    if (!v || !counter || !v->fOwnedLock) return;
    IOLockLock(v->fOwnedLock);
    if (*counter) (*counter)--;
    IOLockUnlock(v->fOwnedLock);
}

static uint32_t CapLimit(uint32_t policy, uint32_t firmware)
{
    return firmware && firmware < policy ? firmware : policy;
}

/* Front C, task 2: quotas are policy, not constants. A client signed with
 * com.melondma.rdma.entitlement gets the firmware capability as its ceiling
 * (still bounded by the DEXT-wide tables and, for QP/CQ, the DB-record
 * capacity). Everyone else keeps the default MLX_UC_MAX_* policy ceiling.
 * firmware==0 means the caps were never read: fall back to the policy. */
static uint32_t PolicyLimit(MlxUserClient_IVars *v, uint32_t policy,
                            uint32_t firmware)
{
    if (v && v->fEntitledQuotas) return firmware ? firmware : policy;
    return CapLimit(policy, firmware);
}

static const MlxHcaCaps *ClientCaps(MlxUserClient_IVars *v)
{
    return v && v->fCore && v->fCore->GetHCA()
        ? &v->fCore->GetHCA()->Caps() : NULL;
}

static uint32_t DbRecordLimit(MlxUserClient_IVars *v)
{
    if (!v || !v->fCore || !v->fCore->GetUAR()) return 0;
    /* A fast-path client draws doorbell records from its own growable pool,
     * so its ceiling is the pool, not the one device-global page that clients
     * without a bundle still share. Before the pool existed this returned 32
     * for everyone, which silently capped QPs and CQs at 32 apiece even though
     * the ABI and the firmware both allowed more. */
    if (v->fFastBundle)
        return MLX_CLIENT_MAX_DB_PAGES * MLX_CLIENT_DB_SLOTS_PER_PAGE;
    return v->fCore->GetUAR()->GetDbSlotCapacity();
}

static uint32_t ClientQpLimit(MlxUserClient_IVars *v)
{
    const MlxHcaCaps *caps = ClientCaps(v);
    uint32_t limit = PolicyLimit(v, MLX_UC_MAX_QP_PER_CLIENT,
                                 caps ? caps->maxQp : 0);
    uint32_t db = DbRecordLimit(v);
    return db && db < limit ? db : limit;
}

static uint32_t ClientCqLimit(MlxUserClient_IVars *v)
{
    const MlxHcaCaps *caps = ClientCaps(v);
    uint32_t limit = PolicyLimit(v, MLX_UC_MAX_CQ_PER_CLIENT,
                                 caps ? caps->maxCq : 0);
    uint32_t db = DbRecordLimit(v);
    return db && db < limit ? db : limit;
}

static uint32_t ClientMrLimit(MlxUserClient_IVars *v)
{
    const MlxHcaCaps *caps = ClientCaps(v);
    return PolicyLimit(v, MLX_UC_MAX_MR_PER_CLIENT, caps ? caps->maxMr : 0);
}

static uint32_t ClientMwLimit(MlxUserClient_IVars *v)
{
    const MlxHcaCaps *caps = ClientCaps(v);
    return PolicyLimit(v, MLX_UC_MAX_MW_PER_CLIENT, caps ? caps->maxMr : 0);
}

/* Token-bucket firmware-command gate for the raw passthrough selectors. */
static bool QuotaReserveDb(MlxUserClient_IVars *v)
{
    uint32_t limit = DbRecordLimit(v);
    return limit && QuotaReserve(v, &v->fQuotaDbRecords, limit);
}

static void QuotaReleaseDb(MlxUserClient_IVars *v)
{
    QuotaRelease(v, &v->fQuotaDbRecords);
}

static bool QuotaReserveMkey(MlxUserClient_IVars *v)
{
    return QuotaReserve(v, &v->fQuotaMkeys, ClientMrLimit(v));
}

static void QuotaReleaseMkey(MlxUserClient_IVars *v)
{
    QuotaRelease(v, &v->fQuotaMkeys);
}

static bool FwCmdAllowed(MlxUserClient_IVars *v)
{
    if (!v) return false;
    uint64_t now = clock_gettime_nsec_np(CLOCK_UPTIME_RAW);
    if (now - v->fFwCmdWindowStart >= MLX_UC_FW_CMD_WINDOW_NS) {
        v->fFwCmdWindowStart = now;
        v->fFwCmdBurstUsed = 0;
    }
    if (v->fFwCmdBurstUsed >= MLX_UC_FW_CMD_BURST) return false;
    v->fFwCmdBurstUsed++;
    return true;
}

#include "MlxUserClient.h"

bool
MlxUserClient::init()
{
    if (!super::init())
        return false;
    ivars = IONewZero(MlxUserClient_IVars, 1);
    return ivars != NULL;
}

void
MlxUserClient::free()
{
    Cleanup();
    if (ivars)
        IODelete(ivars, MlxUserClient_IVars, 1);
    super::free();
}

kern_return_t
MlxUserClient::Start_Impl(IOService * provider)
{
    kern_return_t kr = Start(provider, SUPERDISPATCH);
    if (kr != kIOReturnSuccess)
        return kr;

    /* The provider is MlxPCIDriver; the verbs object lives on the core. */
    MlxPCIDriver *core = OSDynamicCast(MlxPCIDriver, provider);
    if (!core) {
        MLX_UC_LOG("provider is not MlxPCIDriver");
        (void)Stop(provider, SUPERDISPATCH);
        return kIOReturnNoDevice;
    }
    ivars->fCore = core;

    /* Only a separately signed diagnostic client may use recovery/raw-FW
     * selectors. Never infer privilege from uid, process name, or env. */
    OSDictionary *entitlements = NULL;
    if (CopyClientEntitlements(&entitlements) == kIOReturnSuccess && entitlements) {
        ivars->fPrivilegedDiagnostics =
            entitlements->getObject("com.melondma.rdma.diagnostic") == kOSBooleanTrue;
        ivars->fEntitledQuotas =
            entitlements->getObject("com.melondma.rdma.entitlement") == kOSBooleanTrue;
        entitlements->release();
    }
    /* RoCE may not be up yet (FwInit stopped at boot pages) —
    * UserClient still starts: kMlxUCMethodFwReinit works without RoCE
    * and is exactly what brings it up (notes/31). Verbs methods are gated on
    * fRoce in ExternalMethod. */
    ivars->fRoce = core->GetRoCE();

    ivars->fOwnedPd = OSArray::withCapacity(8);
    ivars->fOwnedQp = OSArray::withCapacity(8);
    ivars->fOwnedSrq = OSArray::withCapacity(4);
    ivars->fOwnedCq = OSArray::withCapacity(8);
    ivars->fOwnedMr = OSArray::withCapacity(8);
    ivars->fOwnedMw = OSArray::withCapacity(8);
    ivars->fOwnedAh = OSArray::withCapacity(8);
    ivars->fOwnedGid = OSArray::withCapacity(4);
    ivars->fOwnedLock = IOLockAlloc();
    ivars->fMethodLock = IOLockAlloc();
    if (!ivars->fOwnedSrq ||
        !ivars->fOwnedPd || !ivars->fOwnedQp || !ivars->fOwnedCq || !ivars->fOwnedMr ||
        !ivars->fOwnedMw || !ivars->fOwnedAh || !ivars->fOwnedGid ||
        !ivars->fOwnedLock || !ivars->fMethodLock) {
        Cleanup();
        (void)Stop(provider, SUPERDISPATCH);
        return kIOReturnNoMemory;
    }
    /* The driver must be able to detach this client before it frees what
     * fRoce and the doorbell bundle point at; a client it cannot track is
     * refused rather than left to dangle. */
    if (!core->RegisterClient(this)) {
        Cleanup();
        (void)Stop(provider, SUPERDISPATCH);
        return kIOReturnNoResources;
    }
    return kIOReturnSuccess;
}

kern_return_t
MlxUserClient::Stop_Impl(IOService * provider)
{
    Cleanup();
    return Stop(provider, SUPERDISPATCH);
}

void
MlxUserClient::Cleanup()
{
    if (!ivars) return;
    /* Leave the driver's registry before taking our own method lock: the
     * driver holds its registry lock while it takes ours to detach us, so the
     * opposite order here could deadlock. After this the driver no longer
     * knows about us; if it detached us first, fCore is already NULL. */
    if (ivars->fCore) ivars->fCore->UnregisterClient(this);
    /* Serialize teardown against in-flight ExternalMethod/CopyClientMemory so
     * a concurrent resolve/post cannot observe half-freed ownership tables. */
    IOLock *methodLock = ivars->fMethodLock;
    if (methodLock) IOLockLock(methodLock);

    /* P1.1: block new data-path methods and drain in-flight ones before
     * freeing the ownership tables they read. */
    if (ivars->fOwnedLock) {
        IOLockLock(ivars->fOwnedLock);
        ivars->fDataTeardown = true;
        while (ivars->fDataInflight > 0) {
            IOLockUnlock(ivars->fOwnedLock);
            IOSleep(1);
            IOLockLock(ivars->fOwnedLock);
        }
        IOLockUnlock(ivars->fOwnedLock);
    }

    ReleaseOwnedResources();
    if (ivars->fFastBundle && ivars->fCore && ivars->fCore->GetUAR()) {
        ivars->fCore->GetUAR()->FreeClientBundle(ivars->fFastBundle);
        IODelete(ivars->fFastBundle, MlxClientDoorbellBundle, 1);
        ivars->fFastBundle = NULL;
    }
    if (ivars->fOwnedPd && ivars->fCore && !ivars->fCore->DmaQuarantined()) {
        for (uint32_t i = 0; i < ivars->fOwnedPd->getCount(); i++) {
            OSData *record = OSDynamicCast(OSData, ivars->fOwnedPd->getObject(i));
            if (!record || record->getLength() != sizeof(uint32_t)) continue;
            uint32_t pd = *(const uint32_t *)record->getBytesNoCopy();
            uint8_t in[16] = {}, out[16] = {};
            mlxSetBits(in, 0x00, 16, MLX_CMD_OP_DEALLOC_PD);
            mlxSetBits(in, 0x48, 24, pd);
            (void)ivars->fCore->Exec(MLX_CMD_OP_DEALLOC_PD, in, sizeof(in), out, sizeof(out), 5000);
        }
    }
    if (ivars->fOwnedPd)  { ivars->fOwnedPd->release();  ivars->fOwnedPd = NULL; }
    if (ivars->fOwnedQp)  { ivars->fOwnedQp->release();  ivars->fOwnedQp = NULL; }
    if (ivars->fOwnedSrq) { ivars->fOwnedSrq->release(); ivars->fOwnedSrq = NULL; }
    if (ivars->fOwnedCq)  { ivars->fOwnedCq->release();  ivars->fOwnedCq = NULL; }
    if (ivars->fOwnedMr)  { ivars->fOwnedMr->release();  ivars->fOwnedMr = NULL; }
    if (ivars->fOwnedMw)  { ivars->fOwnedMw->release();  ivars->fOwnedMw = NULL; }
    if (ivars->fOwnedAh)  { ivars->fOwnedAh->release();  ivars->fOwnedAh = NULL; }
    if (ivars->fOwnedGid) { ivars->fOwnedGid->release(); ivars->fOwnedGid = NULL; }
    if (ivars->fOwnedLock){ IOLockFree(ivars->fOwnedLock); ivars->fOwnedLock = NULL; }
    ivars->fMethodLock = NULL;
    if (methodLock) IOLockUnlock(methodLock);
    ivars->fRoce = NULL;
    ivars->fCore = NULL;
    if (methodLock) IOLockFree(methodLock);
}

/* The driver is about to free fRoce, the UAR pool and the command queue.
 * Firmware objects this client owns die with fRoce->Free(), which issues the
 * destroy commands itself, so only bookkeeping is dropped here; issuing them
 * again later from Cleanup is what crashed on a freed fRoce. The doorbell
 * bundle is not freed here: QP teardown inside fRoce->Free() still reads the
 * DB records and shadow it holds (crash 2026-10-16 18:06 in
 * RefreshFastPathStateLocked), so ownership passes to the driver. */
void
MlxUserClient::DetachFromCore(void **bundleOut)
{
    if (bundleOut) *bundleOut = NULL;
    if (!ivars) return;
    IOLock *methodLock = ivars->fMethodLock;
    if (methodLock) IOLockLock(methodLock);
    if (ivars->fOwnedLock) {
        IOLockLock(ivars->fOwnedLock);
        ivars->fDataTeardown = true;
        while (ivars->fDataInflight > 0) {
            IOLockUnlock(ivars->fOwnedLock);
            IOSleep(1);
            IOLockLock(ivars->fOwnedLock);
        }
        IOLockUnlock(ivars->fOwnedLock);
    }
    OSArray *tables[] = { ivars->fOwnedPd, ivars->fOwnedQp, ivars->fOwnedSrq,
                          ivars->fOwnedCq, ivars->fOwnedMr, ivars->fOwnedMw,
                          ivars->fOwnedAh, ivars->fOwnedGid };
    for (OSArray *table : tables)
        if (table) table->flushCollection();
    if (bundleOut) *bundleOut = ivars->fFastBundle;
    ivars->fFastBundle = NULL;
    ivars->fDetached = true;
    ivars->fRoce = NULL;
    ivars->fCore = NULL;
    if (methodLock) IOLockUnlock(methodLock);
}

/* ---- per-client resource ownership ---- */

bool
MlxUserClient::AddOwned(OSArray *table, uint32_t handle)
{
    if (!table || !ivars->fOwnedLock) return false;
    OSData *record = OSData::withBytes(&handle, sizeof(handle));
    if (!record) return false;
    IOLockLock(ivars->fOwnedLock);
    bool added = table->setObject(record);
    IOLockUnlock(ivars->fOwnedLock);
    record->release();
    return added;
}

bool
MlxUserClient::RemoveOwned(OSArray *table, uint32_t handle)
{
    if (!table || !ivars->fOwnedLock) return false;
    bool found = false;
    IOLockLock(ivars->fOwnedLock);
    for (uint32_t i = 0; i < table->getCount(); i++) {
        OSData *record = OSDynamicCast(OSData, table->getObject(i));
        if (!record || record->getLength() != sizeof(handle)) continue;
        if (*(const uint32_t *)record->getBytesNoCopy() != handle) continue;
        table->removeObject(i);
        found = true;
        break;
    }
    IOLockUnlock(ivars->fOwnedLock);
    return found;
}

bool
MlxUserClient::Owns(OSArray *table, uint32_t handle)
{
    if (!table || !ivars->fOwnedLock) return false;
    bool found = false;
    IOLockLock(ivars->fOwnedLock);
    for (uint32_t i = 0; i < table->getCount(); i++) {
        OSData *record = OSDynamicCast(OSData, table->getObject(i));
        if (record && record->getLength() == sizeof(handle) &&
            *(const uint32_t *)record->getBytesNoCopy() == handle) {
            found = true;
            break;
        }
    }
    IOLockUnlock(ivars->fOwnedLock);
    return found;
}

bool
MlxUserClient::TakeOwned(OSArray *table, uint32_t *handle)
{
    if (!table || !handle || !ivars->fOwnedLock) return false;
    bool found = false;
    IOLockLock(ivars->fOwnedLock);
    if (table->getCount()) {
        OSData *record = OSDynamicCast(OSData, table->getObject(0));
        if (record && record->getLength() == sizeof(*handle)) {
            *handle = *(const uint32_t *)record->getBytesNoCopy();
            found = true;
        }
        table->removeObject(0);
    }
    IOLockUnlock(ivars->fOwnedLock);
    return found;
}

void
MlxUserClient::ReleaseOwnedResources()
{
    if (!ivars->fRoce) return;
    uint32_t handle;
    /* SRQs are torn down after QPs below: a QP bound to one must go first. */
    while (TakeOwned(ivars->fOwnedQp, &handle)) {
        kern_return_t kr = ivars->fRoce->DestroyQP(handle);
        /* DestroyQP refuses a QP with in-flight SQ/RQ WQEs. Force it to RESET
         * (flushes both queues) and retry so teardown cannot leak QP/DMA. */
        if (kr == kIOReturnBusy && ivars->fRoce->GetQP()) {
            (void)ivars->fRoce->GetQP()->ResetQP(handle);
            kr = ivars->fRoce->DestroyQP(handle);
        }
        if (kr != kIOReturnSuccess)
            MLX_UC_LOG("QP[%u] cleanup failed: 0x%x", handle, kr);
    }
    while (TakeOwned(ivars->fOwnedMw,  &handle)) ivars->fRoce->DeallocMW(handle);
    while (TakeOwned(ivars->fOwnedMr,  &handle)) ivars->fRoce->DeregMR(handle);
    while (TakeOwned(ivars->fOwnedAh,  &handle)) ivars->fRoce->DestroyAH(handle);
    while (TakeOwned(ivars->fOwnedCq,  &handle)) ivars->fRoce->DestroyCQ(handle);
    while (TakeOwned(ivars->fOwnedGid, &handle)) {
        if (ivars->fRoce->GetGID()) {
            kern_return_t kr = ivars->fRoce->GetGID()->DelGID(handle);
            if (kr != kIOReturnSuccess)
                MLX_UC_LOG("GID[%u] cleanup failed: 0x%x", handle, kr);
        }
    }
}

/* ---- external method dispatch ---- */

/* DriverKit added checkCompletionExists ahead of the four scalar/structure
 * counts.  Keeping the selector next to a fully spelled six-field dispatch
 * prevents accidentally reusing the old five-field kext initializer. */
struct MlxMethodSpec {
    uint64_t selector;
    IOUserClientMethodDispatch dispatch;
};

#define MLX_UC_METHOD(sel, inSize, outSize) \
    { (sel), { NULL, 0, 0, (inSize), 0, (outSize) } }

static const MlxMethodSpec sMlxMethods[] = {
    MLX_UC_METHOD(kMlxUCMethodQueryDevice, 0,
                  sizeof(struct mlx_query_device_resp)),
    MLX_UC_METHOD(kMlxUCMethodQueryPort, 0,
                  sizeof(struct mlx_query_port_resp)),
    MLX_UC_METHOD(kMlxUCMethodQueryCapRegs, 0,
                  sizeof(struct mlx_query_cap_regs_resp)),
    MLX_UC_METHOD(kMlxUCMethodPortStats, 0,
                  sizeof(struct mlx_port_stats_resp)),
    MLX_UC_METHOD(kMlxUCMethodAccessReg, sizeof(struct mlx_access_reg_req),
                  sizeof(struct mlx_access_reg_resp)),
    MLX_UC_METHOD(kMlxUCMethodQueryHealth, 0,
                  sizeof(struct mlx_health_resp)),
    MLX_UC_METHOD(kMlxUCMethodQueryInterrupts, 0,
                  sizeof(struct mlx_interrupts_resp)),
    MLX_UC_METHOD(kMlxUCMethodProbeCompletionVector,
                  sizeof(struct mlx_probe_completion_vector_req),
                  sizeof(struct mlx_probe_completion_vector_resp)),
    MLX_UC_METHOD(kMlxUCMethodQueryMsixState, 0,
                  sizeof(struct mlx_msix_state_resp)),
    MLX_UC_METHOD(kMlxUCMethodProgramMsix,
                  sizeof(struct mlx_program_msix_req),
                  sizeof(struct mlx_program_msix_req)),
    MLX_UC_METHOD(kMlxUCMethodQueryEqState,
                  sizeof(struct mlx_query_eq_req),
                  sizeof(struct mlx_query_eq_resp)),
    MLX_UC_METHOD(kMlxUCMethodSetEqTimerPaused, sizeof(uint32_t), 0),
    MLX_UC_METHOD(kMlxUCMethodProbeRmpLayout, 0,
                  sizeof(struct mlx_probe_rmp_layout_resp)),
    MLX_UC_METHOD(kMlxUCMethodCreateSrq, sizeof(struct mlx_create_srq_req),
                  sizeof(struct mlx_create_srq_resp)),
    MLX_UC_METHOD(kMlxUCMethodDestroySrq, sizeof(uint32_t), 0),
    MLX_UC_METHOD(kMlxUCMethodPostSrqRecv,
                  sizeof(struct mlx_post_srq_recv_req), 0),
    MLX_UC_METHOD(kMlxUCMethodQuerySrq, sizeof(uint32_t),
                  sizeof(struct mlx_query_srq_resp)),
    MLX_UC_METHOD(kMlxUCMethodModifySrq, sizeof(struct mlx_modify_srq_req), 0),
    MLX_UC_METHOD(kMlxUCMethodQpLastRefusal, sizeof(uint32_t),
                  sizeof(struct mlx_qp_refusal_resp)),
    MLX_UC_METHOD(kMlxUCMethodPcieDevCtl,
                  sizeof(struct mlx_pcie_devctl_req),
                  sizeof(struct mlx_pcie_devctl_req)),
    MLX_UC_METHOD(kMlxUCMethodQueryAbi, 0,
                  sizeof(struct mlx_query_abi_resp)),
    MLX_UC_METHOD(kMlxUCMethodQueryLimits, 0,
                  sizeof(struct mlx_query_limits_resp)),
    MLX_UC_METHOD(kMlxUCMethodQueryStats, 0,
                  sizeof(struct mlx_stats_resp)),
    MLX_UC_METHOD(kMlxUCMethodQueryPerf, 0,
                  sizeof(struct mlx_perf_resp)),
    MLX_UC_METHOD(kMlxUCMethodQueryRuntime, 0, sizeof(struct mlx_runtime_resp)),
    MLX_UC_METHOD(kMlxUCMethodWaitCqEvent,
                  sizeof(struct mlx_wait_cq_event_req),
                  sizeof(struct mlx_wait_cq_event_resp)),
    MLX_UC_METHOD(kMlxUCMethodAllocPD, 0, sizeof(uint32_t)),
    MLX_UC_METHOD(kMlxUCMethodDeallocPD, sizeof(uint32_t), 0),
    MLX_UC_METHOD(kMlxUCMethodCreateQP, sizeof(struct mlx_create_qp_req),
                  sizeof(struct mlx_create_qp_resp)),
    MLX_UC_METHOD(kMlxUCMethodModifyQP, sizeof(struct mlx_modify_qp_req), 0),
    MLX_UC_METHOD(kMlxUCMethodDestroyQP, sizeof(uint32_t), 0),
    MLX_UC_METHOD(kMlxUCMethodQueryQP, sizeof(uint32_t),
                  sizeof(struct mlx_query_qp_resp)),
    MLX_UC_METHOD(kMlxUCMethodCreateCQ, sizeof(struct mlx_create_cq_req),
                  sizeof(struct mlx_create_cq_resp)),
    MLX_UC_METHOD(kMlxUCMethodDestroyCQ, sizeof(uint32_t), 0),
    MLX_UC_METHOD(kMlxUCMethodRegMR, sizeof(struct mlx_reg_mr_req),
                  sizeof(struct mlx_reg_mr_resp)),
    MLX_UC_METHOD(kMlxUCMethodRegMRIndirect,
                  sizeof(struct mlx_reg_mr_indirect_req),
                  sizeof(struct mlx_reg_mr_resp)),
    MLX_UC_METHOD(kMlxUCMethodDeregMR, sizeof(uint32_t), 0),
    MLX_UC_METHOD(kMlxUCMethodAllocMW, sizeof(struct mlx_alloc_mw_req), sizeof(struct mlx_alloc_mw_resp)),
    MLX_UC_METHOD(kMlxUCMethodDeallocMW, sizeof(struct mlx_dealloc_mw_req), 0),
    MLX_UC_METHOD(kMlxUCMethodBindMW, sizeof(struct mlx_bind_mw_req), sizeof(struct mlx_bind_mw_resp)),
    MLX_UC_METHOD(kMlxUCMethodCreateAH, sizeof(struct mlx_create_ah_req),
                  sizeof(struct mlx_create_ah_resp)),
    MLX_UC_METHOD(kMlxUCMethodDestroyAH, sizeof(uint32_t), 0),
    MLX_UC_METHOD(kMlxUCMethodGetGidIndex, 0, sizeof(uint32_t)),
    MLX_UC_METHOD(kMlxUCMethodSetGid, sizeof(struct mlx_set_gid_req), 0),
    MLX_UC_METHOD(kMlxUCMethodDelGid, sizeof(uint32_t), 0),
    MLX_UC_METHOD(kMlxUCMethodQueryGid, sizeof(uint32_t),
                  sizeof(struct mlx_query_gid_resp)),
    MLX_UC_METHOD(kMlxUCMethodCCQuery, 0, sizeof(struct mlx_cc_params)),
    MLX_UC_METHOD(kMlxUCMethodCCModify, sizeof(struct mlx_cc_params), 0),
    MLX_UC_METHOD(kMlxUCMethodCCStats, sizeof(struct mlx_cc_stats_req),
                  sizeof(struct mlx_cc_stats_resp)),
    MLX_UC_METHOD(kMlxUCMethodQueryQCounters,
                  sizeof(struct mlx_q_counters_req),
                  sizeof(struct mlx_q_counters_resp)),
    MLX_UC_METHOD(kMlxUCMethodQueryHcaClock, 0,
                  sizeof(struct mlx_hca_clock_resp)),
    MLX_UC_METHOD(kMlxUCMethodQueryLinkState, 0,
                  sizeof(struct mlx_link_state_resp)),
    MLX_UC_METHOD(kMlxUCMethodQueryTemperature, 0,
                  sizeof(struct mlx_temperature_resp)),
    MLX_UC_METHOD(kMlxUCMethodQueryCqCompletions, sizeof(uint32_t),
                  sizeof(uint64_t)),
    MLX_UC_METHOD(kMlxUCMethodGetAsyncEvent, 0,
                  sizeof(struct mlx_async_event)),
    MLX_UC_METHOD(kMlxUCMethodUpdateCqConsumer,
                  sizeof(struct mlx_update_cq_consumer_req), 0),
    MLX_UC_METHOD(kMlxUCMethodPollCQ, sizeof(struct mlx_poll_cq_req),
                  sizeof(struct mlx_poll_cq_resp)),
    MLX_UC_METHOD(kMlxUCMethodPostSend, sizeof(struct mlx_post_send_req), 0),
    MLX_UC_METHOD(kMlxUCMethodPostRecv, sizeof(struct mlx_post_recv_req), 0),
    MLX_UC_METHOD(kMlxUCMethodPostSendBatch,
                  sizeof(struct mlx_post_send_batch_req), 0),
    MLX_UC_METHOD(kMlxUCMethodPostRecvBatch,
                  sizeof(struct mlx_post_recv_batch_req), 0),
    MLX_UC_METHOD(kMlxUCMethodEnableFastPath, 0,
                  sizeof(struct mlx_fast_path_resp)),
    MLX_UC_METHOD(kMlxUCMethodSyncFastPath,
                  sizeof(struct mlx_sync_fast_path_req), 0),
    MLX_UC_METHOD(kMlxUCMethodSyncRecvFastPath,
                  sizeof(struct mlx_sync_recv_fast_path_req), 0),
    MLX_UC_METHOD(kMlxUCMethodSyncSendSge,
                  sizeof(struct mlx_sync_send_sge_req), 0),
    MLX_UC_METHOD(kMlxUCMethodSyncRecvSge,
                  sizeof(struct mlx_sync_recv_sge_req), 0),
    MLX_UC_METHOD(kMlxUCMethodPostLocalInv,
                  sizeof(struct mlx_post_local_inv_req), 0),
    MLX_UC_METHOD(kMlxUCMethodPostUmrKlm,
                  sizeof(struct mlx_post_umr_klm_req), 0),
    MLX_UC_METHOD(kMlxUCMethodPostSendSge,
                  sizeof(struct mlx_post_send_sge_req), 0),
    MLX_UC_METHOD(kMlxUCMethodPostRecvSge,
                  sizeof(struct mlx_post_recv_sge_req), 0),
    MLX_UC_METHOD(kMlxUCMethodFwReinit, 0, 0),
    MLX_UC_METHOD(kMlxUCMethodDbgFlr, 0, 0),
    MLX_UC_METHOD(kMlxUCMethodDbgExec, sizeof(struct mlx_dbg_exec_req),
                  sizeof(struct mlx_dbg_exec_resp)),
    MLX_UC_METHOD(kMlxUCMethodDbgQueryPages,
                  sizeof(struct mlx_dbg_query_pages_req),
                  sizeof(struct mlx_dbg_query_pages_resp)),
    MLX_UC_METHOD(kMlxUCMethodDbgProvidePages,
                  sizeof(struct mlx_dbg_provide_pages_req),
                  sizeof(struct mlx_dbg_provide_pages_resp)),
    MLX_UC_METHOD(kMlxUCMethodDbgDumpState, 0,
                  sizeof(struct mlx_dbg_state_resp)),
    MLX_UC_METHOD(kMlxUCMethodStableInitCycle, 0,
                  sizeof(struct mlx_stable_init_cycle_resp)),
    MLX_UC_METHOD(kMlxUCMethodPostSendInline,
                  sizeof(struct mlx_post_send_inline_req), 0),
    MLX_UC_METHOD(kMlxUCMethodPostSendAtomic,
                  sizeof(struct mlx_post_send_atomic_req), 0),
    MLX_UC_METHOD(kMlxUCMethodQueryGidTable,
                  sizeof(struct mlx_query_gid_table_req),
                  sizeof(struct mlx_query_gid_table_resp)),
    MLX_UC_METHOD(kMlxUCMethodArmCQ, sizeof(struct mlx_arm_cq_req), 0),
    MLX_UC_METHOD(kMlxUCMethodModifyCqModeration,
                  sizeof(struct mlx_modify_cq_moderation_req), 0),
    MLX_UC_METHOD(kMlxUCMethodSyncQpTails, sizeof(struct mlx_sync_qp_tails_req), 0),
};

#undef MLX_UC_METHOD

kern_return_t
MlxUserClient::ExternalMethod(uint64_t selector,
                              IOUserClientMethodArguments *arguments,
                              const IOUserClientMethodDispatch *dispatch,
                              OSObject *target, void *reference)
{
    if (!ivars || !arguments)
        return kIOReturnBadArgument;

    MlxPerfTimer perfTimer(ivars);
    MlxPerfAdd(&ivars->fPerfExternalMethods);
    MlxPerfCountSelector(ivars, selector);

    /* P1.1: data-path selectors skip fMethodLock (refcounted under
     * fOwnedLock instead) so concurrent post/poll are not serialized. */
    bool dataPath = MlxIsDataPathSelector(selector);
    MlxDataPathGuard dataGuard(dataPath ? ivars : NULL);
    if (dataPath && !dataGuard.ok())
        return kIOReturnNotReady;
    MlxMethodLockGuard methodGuard(dataPath ? NULL : ivars->fMethodLock);
    if (ivars->fDetached)
        return kIOReturnNotAttached;

    const MlxMethodSpec *spec = NULL;
    for (uint32_t i = 0; i < sizeof(sMlxMethods) / sizeof(sMlxMethods[0]); i++) {
        if (sMlxMethods[i].selector == selector) {
            spec = &sMlxMethods[i];
            break;
        }
    }
    /* Firmware administration is not part of the public verbs UserClient.
     * Recovery is performed by the driver lifecycle, never by a peer client. */
    if (!ivars->fPrivilegedDiagnostics &&
        (selector == kMlxUCMethodFwReinit || selector == kMlxUCMethodStableInitCycle ||
         selector == kMlxUCMethodProbeCompletionVector ||
         selector == kMlxUCMethodDbgFlr || selector == kMlxUCMethodDbgExec ||
         selector == kMlxUCMethodDbgProvidePages || selector == kMlxUCMethodFwReset ||
         selector == kMlxUCMethodFwCmd || selector == kMlxUCMethodAccessReg ||
         selector == kMlxUCMethodQueryMsixState ||
         selector == kMlxUCMethodProgramMsix ||
         selector == kMlxUCMethodPcieDevCtl ||
         selector == kMlxUCMethodQueryEqState ||
         selector == kMlxUCMethodProbeRmpLayout ||
         selector == kMlxUCMethodSetEqTimerPaused))
        return kIOReturnNotPermitted;
    if (!spec)
        return kIOReturnUnsupported;

    /* ABI negotiation is valid while fRoce is still being initialized. It
     * also must bypass the normal inline-structure validation: DriverKit has
     * already populated structureOutput for IOConnectCallStructMethod. */
    if (selector == kMlxUCMethodQueryAbi) {
        void *zero = IOMallocZero(sizeof(struct mlx_query_abi_resp));
        if (!zero) return kIOReturnNoMemory;
        OSData *output = OSData::withBytes(zero, sizeof(struct mlx_query_abi_resp));
        IOFree(zero, sizeof(struct mlx_query_abi_resp));
        if (!output) return kIOReturnNoMemory;
        struct mlx_query_abi_resp *resp =
            (struct mlx_query_abi_resp *)output->getBytesNoCopy();
        if (!resp) { output->release(); return kIOReturnNoMemory; }
        resp->version = MLX_UC_ABI_VERSION;
        resp->features = MLX_UC_FEATURE_RC | MLX_UC_FEATURE_UC |
                         MLX_UC_FEATURE_ROCE_V2 |
                         MLX_UC_FEATURE_DIRECT_PATH |
                         MLX_UC_FEATURE_ASYNC_EVENTS |
                         MLX_UC_FEATURE_INDIRECT_MR |
                         MLX_UC_FEATURE_QP_RECOVERY |
                         MLX_UC_FEATURE_MULTI_SGE |
                         MLX_UC_FEATURE_IMMEDIATE_DATA |
                         MLX_UC_FEATURE_HEALTH_QUERY |
                         MLX_UC_FEATURE_STATS |
                         MLX_UC_FEATURE_INLINE |
                         MLX_UC_FEATURE_ATOMIC |
                         MLX_UC_FEATURE_TRUSTED_FAST_PATH |
                         MLX_UC_FEATURE_COHERENT_UMA_MR |
                         MLX_UC_FEATURE_RUNTIME_STATUS;
        if (ivars->fCore && ivars->fCore->CompletionEventReady())
            resp->features |= MLX_UC_FEATURE_CQ_EVENT_WAIT;
        if (ivars->fCore && ivars->fCore->GetHCA() &&
            ivars->fCore->GetHCA()->Caps().logBfRegSize)
            resp->features |= MLX_UC_FEATURE_BLUE_FLAME;
        if (ivars->fCore && ivars->fCore->CompletionInterruptReady())
            resp->features |= MLX_UC_FEATURE_CQ_INTERRUPT;
        arguments->structureOutput = output;
        return kIOReturnSuccess;
    }

    /* All other published selectors intentionally use the bounded
     * inline-structure IOConnectCallStructMethod ABI. Descriptor-backed calls
     * need a separate copy path and are rejected. */
    if (arguments->structureInputDescriptor ||
        arguments->structureOutputDescriptor || arguments->structureOutput)
        return kIOReturnUnsupported;

    kern_return_t kr = super::ExternalMethod(selector, arguments,
                                              &spec->dispatch, target, reference);
    if (kr != kIOReturnSuccess && kr != kIOReturnNoCompletion)
        return kr;

    const void *in = arguments->structureInput ?
        arguments->structureInput->getBytesNoCopy() : NULL;
    void *out = NULL;
    const uint32_t outputSize = spec->dispatch.checkStructureOutputSize;
    if (outputSize) {
        void *zero = IOMallocZero(outputSize);
        if (!zero) return kIOReturnNoMemory;
        OSData *output = OSData::withBytes(zero, outputSize);
        IOFree(zero, outputSize);
        if (!output) return kIOReturnNoMemory;
        arguments->structureOutput = output; /* consumed/released by DriverKit */
        out = const_cast<void *>(output->getBytesNoCopy());
        if (!out) return kIOReturnNoMemory;
    }

    /* kMlxUCMethodFwReinit is available BEFORE RoCE comes up (that is exactly
     * its purpose — restarting initialization) — don't gate on fRoce. */
    if (selector == kMlxUCMethodFwReinit) {
        if (!ivars->fCore) return kIOReturnNotAttached;
        /* Reinit replaces the whole MlxRoCE object graph.  Do not invalidate
         * live handles and refresh the cached pointer after a rebuild. */
        if ((ivars->fOwnedQp && ivars->fOwnedQp->getCount()) ||
            (ivars->fOwnedCq && ivars->fOwnedCq->getCount()) ||
            (ivars->fOwnedMr && ivars->fOwnedMr->getCount()) ||
            (ivars->fOwnedAh && ivars->fOwnedAh->getCount()) ||
            (ivars->fOwnedGid && ivars->fOwnedGid->getCount()))
            return kIOReturnBusy;
        kern_return_t reinitKr = ivars->fCore->ReinitFw();
        ivars->fRoce = ivars->fCore->GetRoCE();
        return reinitKr;
    }

    if (selector == kMlxUCMethodStableInitCycle) {
        if (!ivars->fCore || !out) return kIOReturnNotAttached;
        if ((ivars->fOwnedPd && ivars->fOwnedPd->getCount()) ||
            ivars->fFastBundle ||
            (ivars->fOwnedQp && ivars->fOwnedQp->getCount()) ||
            (ivars->fOwnedCq && ivars->fOwnedCq->getCount()) ||
            (ivars->fOwnedMr && ivars->fOwnedMr->getCount()) ||
            (ivars->fOwnedAh && ivars->fOwnedAh->getCount()) ||
            (ivars->fOwnedGid && ivars->fOwnedGid->getCount()))
            return kIOReturnBusy;
        struct mlx_stable_init_cycle_resp *report =
            (struct mlx_stable_init_cycle_resp *)out;
        (void)ivars->fCore->StableInitCycle(report);
        ivars->fRoce = ivars->fCore->GetRoCE();
        /* The operation status is carried in report->kr so diagnostics are
         * preserved even when the no-FLR cycle failed and auto-recovered. */
        return kIOReturnSuccess;
    }

    /* Debug interface (notes/35): available BEFORE RoCE comes up — mlx_probe
     * runs init stages from userspace without rebuilding the dext. */
    if (selector >= kMlxUCMethodDbgFlr && selector <= kMlxUCMethodDbgDumpState) {
        if (!ivars->fCore) return kIOReturnNotAttached;
        return DispatchDebugMethod(selector, arguments);
    }

    if (!ivars->fRoce)
        return kIOReturnNotReady;

    /* Queries and teardown remain available for diagnosis/recovery, but no
     * new work may reach hardware until the persistent Phase 2 dependencies
     * and continuous EQ service have passed their readback gate. */
    switch (selector) {
    case kMlxUCMethodCreateQP:
    case kMlxUCMethodModifyQP:
    case kMlxUCMethodCreateCQ:
    case kMlxUCMethodRegMR:
    case kMlxUCMethodAllocMW:
    case kMlxUCMethodBindMW:
    case kMlxUCMethodCreateAH:
    case kMlxUCMethodGetGidIndex:
    case kMlxUCMethodSetGid:
    case kMlxUCMethodPostSend:
    case kMlxUCMethodPostRecv:
    case kMlxUCMethodPostSendBatch:
    case kMlxUCMethodPostRecvBatch:
    case kMlxUCMethodSyncFastPath:
    case kMlxUCMethodPostUmrKlm:
    case kMlxUCMethodPostSendSge:
    case kMlxUCMethodPostRecvSge:
    case kMlxUCMethodPostLocalInv:
    case kMlxUCMethodPostSendInline:
    case kMlxUCMethodPostSendAtomic:
    case kMlxUCMethodEnableFastPath:
        if (!ivars->fCore || !ivars->fCore->Phase2Ready())
            return kIOReturnNotReady;
        break;
    default:
        break;
    }

    switch (selector) {
    case kMlxUCMethodQueryDevice:
        return ivars->fRoce->QueryDevice((struct mlx_query_device_resp *)out);
    case kMlxUCMethodQueryPort:
        return ivars->fRoce->QueryPort((struct mlx_query_port_resp *)out);
    case kMlxUCMethodQueryCapRegs: {
        if (!out || !ivars->fRoce) return kIOReturnBadArgument;
        struct mlx_query_cap_regs_resp *resp =
            (struct mlx_query_cap_regs_resp *)out;
        memset(resp, 0, sizeof(*resp));
        resp->version = 1;
        const MlxHcaCaps &caps = ivars->fCore->GetHCA()->Caps();
        resp->validMask = (caps.pcamValid ? 1u : 0u) |
                          (caps.mcamValid ? 2u : 0u) |
                          (caps.qcamValid ? 4u : 0u);
        memcpy(resp->pcam, caps.pcam, sizeof(resp->pcam));
        memcpy(resp->mcam, caps.mcam, sizeof(resp->mcam));
        memcpy(resp->qcam, caps.qcam, sizeof(resp->qcam));
        return kIOReturnSuccess;
    }
    case kMlxUCMethodPortStats:
        if (!out) return kIOReturnBadArgument;
        return ivars->fRoce->PortStats((struct mlx_port_stats_resp *)out);
    case kMlxUCMethodAccessReg: {
        /* Privileged: the early diagnostics gate above rejects this selector
         * for ordinary clients. Raw register access stays a debugging tool. */
        if (!in || !out) return kIOReturnBadArgument;
        const struct mlx_access_reg_req *req = (const struct mlx_access_reg_req *)in;
        struct mlx_access_reg_resp *resp = (struct mlx_access_reg_resp *)out;
        if (req->dataSize > sizeof(req->data)) return kIOReturnBadArgument;
        if (req->registerId > 0xffff) return kIOReturnBadArgument;
        kern_return_t regKr = ivars->fRoce->AccessReg((uint16_t)req->registerId,
                                                      req->opMod == 0, req->argument,
                                                      req->data, req->dataSize,
                                                      resp->data, req->dataSize);
        resp->dataSize = (regKr == kIOReturnSuccess) ? req->dataSize : 0;
        return regKr;
    }
    case kMlxUCMethodQueryHealth: {
        struct mlx_health_resp *resp = (struct mlx_health_resp *)out;
        MlxHealth *health = ivars->fCore ? ivars->fCore->GetHealth() : NULL;
        resp->healthy = health && health->IsHealthy();
        resp->syndrome = health ? health->Syndrome() : 0;
        resp->extSyndrome = health ? health->ExtSynd() : 0;
        resp->ownedPd = ivars->fOwnedPd ? ivars->fOwnedPd->getCount() : 0;
        resp->ownedQp = ivars->fOwnedQp ? ivars->fOwnedQp->getCount() : 0;
        resp->ownedCq = ivars->fOwnedCq ? ivars->fOwnedCq->getCount() : 0;
        /* Keep the stable field as total MKey ownership; MW has a separate
         * internal table so MR/MW teardown cannot cross-remove handles. */
        resp->ownedMr = (ivars->fOwnedMr ? ivars->fOwnedMr->getCount() : 0) +
                        (ivars->fOwnedMw ? ivars->fOwnedMw->getCount() : 0);
        resp->ownedAh = ivars->fOwnedAh ? ivars->fOwnedAh->getCount() : 0;
        /* The decoded health buffer. Firmware fills it only on an assert, so
         * on a healthy card it is all zeros; that is the answer, not a gap. */
        MlxHealthSnapshot snap = {};
        if (health) health->ReadBuffer(&snap);
        for (uint32_t i = 0; i < 6; i++) resp->assertVar[i] = snap.assertVar[i];
        resp->assertExitPtr = snap.assertExitPtr;
        resp->assertCallra = snap.assertCallra;
        resp->healthTime = snap.time;
        resp->fwVer = snap.fwVer;
        resp->hwId = snap.hwId;
        resp->rfrSeverity = snap.rfrSeverity;
        resp->iriscIndex = snap.iriscIndex;
        resp->deviceRemoved = snap.deviceRemoved ? 1u : 0u;
        return kIOReturnSuccess;
    }
    case kMlxUCMethodProbeCompletionVector: {
        const struct mlx_probe_completion_vector_req *req =
            (const struct mlx_probe_completion_vector_req *)in;
        struct mlx_probe_completion_vector_resp *resp =
            (struct mlx_probe_completion_vector_resp *)out;
        if (!ivars->fCore) return kIOReturnNotAttached;
        return ivars->fCore->ProbeCompletionVector(req->intr, &resp->eqn);
    }
    case kMlxUCMethodQueryInterrupts: {
        struct mlx_interrupts_resp *resp = (struct mlx_interrupts_resp *)out;
        memset(resp, 0, sizeof(*resp));
        if (!ivars->fCore) return kIOReturnNotAttached;
        ivars->fCore->GetInterruptStatus(&resp->vectors, &resp->setupStatus,
                                         &resp->setupStage);
        MlxEQ *asyncEq = ivars->fCore->GetEQ();
        MlxEQ *compEq = ivars->fCore->GetCompletionEQ();
        resp->asyncEqn = asyncEq ? asyncEq->EqNumber() : 0;
        resp->completionEqn = compEq ? compEq->EqNumber() : 0;
        resp->completionReady = ivars->fCore->CompletionInterruptReady() ? 1 : 0;
        resp->completionEvents = ivars->fCore->CompletionEventCount();
        ivars->fCore->GetCompletionEqStatus(&resp->completionEqStatus,
                                            &resp->completionEqStage,
                                            &resp->completionEqSyndrome,
                                            &resp->completionEqFwStatus);
        ivars->fCore->GetCompletionEqVariants(&resp->completionEqVariant,
                                              &resp->completionEqVariantTried,
                                              resp->completionEqVariantSyndrome);
        ivars->fCore->GetEqServiceStats(&resp->asyncInterrupts,
                                        &resp->completionInterrupts,
                                        &resp->eqTimerTicks,
                                        &resp->eqTimerPeriodMs);
        ivars->fCore->GetInterruptIndexMap(&resp->indexCount,
                                           &resp->indexCountPre,
                                           &resp->msixIndexBase,
                                           &resp->asyncIndex,
                                           &resp->completionIndex,
                                           &resp->indexProbeStatus,
                                           resp->indexKind,
                                           resp->indexKindPre,
                                           resp->indexTypeRaw,
                                           resp->indexBind,
                                           &resp->completionEqCount,
                                           resp->completionIrqByEq);
        return kIOReturnSuccess;
    }
    case kMlxUCMethodQueryMsixState: {
        if (!out) return kIOReturnBadArgument;
        if (!ivars->fCore) return kIOReturnNotAttached;
        return ivars->fCore->ReadMsixState((struct mlx_msix_state_resp *)out);
    }
    case kMlxUCMethodQueryEqState: {
        if (!in || !out) return kIOReturnBadArgument;
        if (!ivars->fCore) return kIOReturnNotAttached;
        if (!FwCmdAllowed(ivars)) return kIOReturnNoResources;
        struct mlx_query_eq_req raw = *(const struct mlx_query_eq_req *)in;
        return ivars->fCore->QueryEqState(&raw,
                                          (struct mlx_query_eq_resp *)out);
    }
    case kMlxUCMethodCreateSrq: {
        if (!in || !out || !ivars->fRoce) return kIOReturnBadArgument;
        MlxSRQ *srqs = ivars->fRoce->GetSRQ();
        if (!srqs) return kIOReturnUnsupported;
        struct mlx_create_srq_req raw = *(const struct mlx_create_srq_req *)in;
        raw.pd = TokenResolve(ivars, raw.pd, MLX_T_PD);
        if (!raw.pd || !Owns(ivars->fOwnedPd, raw.pd)) return kIOReturnNotPermitted;
        struct mlx_create_srq_resp *resp = (struct mlx_create_srq_resp *)out;
        kern_return_t r = srqs->CreateSRQ(&raw, resp);
        if (r != kIOReturnSuccess) return r;
        uint32_t rawSrqn = resp->srqn;
        uint32_t token = TokenCreate(ivars, MLX_T_SRQ, rawSrqn);
        if (!token || !AddOwned(ivars->fOwnedSrq, rawSrqn)) {
            (void)srqs->DestroySRQ(rawSrqn);
            return kIOReturnNoMemory;
        }
        resp->srqn = token;
        return kIOReturnSuccess;
    }
    case kMlxUCMethodDestroySrq: {
        if (!in || !ivars->fRoce) return kIOReturnBadArgument;
        MlxSRQ *srqs = ivars->fRoce->GetSRQ();
        if (!srqs) return kIOReturnUnsupported;
        uint32_t srqn = TokenResolve(ivars, *(const uint32_t *)in, MLX_T_SRQ);
        if (!srqn || !Owns(ivars->fOwnedSrq, srqn)) return kIOReturnNotPermitted;
        kern_return_t r = srqs->DestroySRQ(srqn);
        if (r == kIOReturnSuccess) { uint32_t h; (void)h; RemoveOwned(ivars->fOwnedSrq, srqn); }
        return r;
    }
    case kMlxUCMethodPostSrqRecv: {
        if (!in || !ivars->fRoce) return kIOReturnBadArgument;
        MlxSRQ *srqs = ivars->fRoce->GetSRQ();
        if (!srqs) return kIOReturnUnsupported;
        struct mlx_post_srq_recv_req raw = *(const struct mlx_post_srq_recv_req *)in;
        raw.srqn = TokenResolve(ivars, raw.srqn, MLX_T_SRQ);
        if (!raw.srqn || !Owns(ivars->fOwnedSrq, raw.srqn)) return kIOReturnNotPermitted;
        /* Every scatter entry must land in a region this client registered. */
        for (uint32_t i = 0; i < raw.numSge && i < MLX_SRQ_MAX_SGE; i++) {
            MlxMRContext *mr = ivars->fRoce->GetMR()->LookupByLkey(raw.sge[i].lkey);
            if (!mr || !Owns(ivars->fOwnedMr, mr->mrHandle))
                return kIOReturnNotPermitted;
        }
        return srqs->PostRecv(&raw);
    }
    case kMlxUCMethodQuerySrq: {
        if (!in || !out || !ivars->fRoce) return kIOReturnBadArgument;
        MlxSRQ *srqs = ivars->fRoce->GetSRQ();
        if (!srqs) return kIOReturnUnsupported;
        uint32_t srqn = TokenResolve(ivars, *(const uint32_t *)in, MLX_T_SRQ);
        if (!srqn || !Owns(ivars->fOwnedSrq, srqn)) return kIOReturnNotPermitted;
        return srqs->QuerySRQ(srqn, (struct mlx_query_srq_resp *)out);
    }
    case kMlxUCMethodModifySrq: {
        if (!in || !ivars->fRoce) return kIOReturnBadArgument;
        MlxSRQ *srqs = ivars->fRoce->GetSRQ();
        if (!srqs) return kIOReturnUnsupported;
        struct mlx_modify_srq_req raw = *(const struct mlx_modify_srq_req *)in;
        raw.srqn = TokenResolve(ivars, raw.srqn, MLX_T_SRQ);
        if (!raw.srqn || !Owns(ivars->fOwnedSrq, raw.srqn)) return kIOReturnNotPermitted;
        return srqs->ModifyLimit(raw.srqn, raw.limit);
    }
    case kMlxUCMethodProbeRmpLayout: {
        if (!out || !ivars->fCore) return kIOReturnBadArgument;
        if (!FwCmdAllowed(ivars)) return kIOReturnNoResources;
        return ivars->fCore->ProbeRmpLayout(
            (struct mlx_probe_rmp_layout_resp *)out);
    }
    case kMlxUCMethodSetEqTimerPaused: {
        if (!in || !ivars->fCore) return kIOReturnBadArgument;
        uint32_t paused = *(const uint32_t *)in;
        if (paused > 1) return kIOReturnBadArgument;
        return ivars->fCore->SetEqTimerPaused(paused != 0);
    }
    case kMlxUCMethodPcieDevCtl: {
        if (!in || !out) return kIOReturnBadArgument;
        if (!ivars->fCore) return kIOReturnNotAttached;
        struct mlx_pcie_devctl_req raw = *(const struct mlx_pcie_devctl_req *)in;
        kern_return_t dkr = ivars->fCore->PcieDevCtl(&raw);
        *(struct mlx_pcie_devctl_req *)out = raw;
        return dkr;
    }
    case kMlxUCMethodProgramMsix: {
        if (!in || !out) return kIOReturnBadArgument;
        if (!ivars->fCore) return kIOReturnNotAttached;
        struct mlx_program_msix_req raw =
            *(const struct mlx_program_msix_req *)in;
        kern_return_t pkr = ivars->fCore->ProgramMsix(&raw);
        /* PEEK returns its dword in the request echoed back. */
        *(struct mlx_program_msix_req *)out = raw;
        return pkr;
    }
    case kMlxUCMethodQueryLimits: {
        struct mlx_query_limits_resp *resp = (struct mlx_query_limits_resp *)out;
        const MlxHcaCaps *caps = ClientCaps(ivars);
        /* Posting-path capabilities. The dev machine's kernel log channel is
         * dead, so without these there is no way to see whether the card even
         * reports blue flame, and a doorbell that silently stays a plain
         * 64-bit write looks identical to one that does not. */
        {
            const uint8_t logBf = caps ? caps->logBfRegSize : 0;
            const uint32_t bfRegSize = logBf && logBf < 13 ? (1u << logBf) : 0;
            const uint32_t uarPageSize = caps && caps->uarPageSize ?
                caps->uarPageSize : MLX_UAR_ADAPTER_PAGE_SIZE;
            resp->bfSupported   = bfRegSize ? 1u : 0u;
            resp->logBfRegSize  = logBf;
            resp->uarPageSize   = uarPageSize;
            resp->bfRegsPerUar  = mlxBfRegsPerUar(uarPageSize, bfRegSize);
            resp->maxInlineData = MLX_UC_MAX_INLINE_DATA;
            resp->maxSge        = MLX_UC_MAX_SGE;
            resp->cacheLine128  = caps && caps->cacheLine128 ? 1u : 0u;
            resp->logUarPageSz  = caps ? caps->logUarPageSize : 0u;
            if (ivars->fCore) {
                const char *board = ivars->fCore->GetBoardId();
                if (board) strncpy(resp->boardId, board, sizeof(resp->boardId));
            }
        }
        if (ivars->fCore)
            ivars->fCore->GetPcieLink(&resp->pcieLinkSpeed,
                                      &resp->pcieLinkWidth);
        resp->maxPd = MLX_UC_MAX_PD_PER_CLIENT;
        resp->maxQp = ClientQpLimit(ivars);
        resp->maxCq = ClientCqLimit(ivars);
        resp->maxMr = ClientMrLimit(ivars);
        resp->maxMw = ClientMwLimit(ivars);
        resp->maxAh = MLX_UC_MAX_AH_PER_CLIENT;
        resp->maxGid = CapLimit(MLX_UC_MAX_GID_PER_CLIENT,
                                caps ? caps->roceMaxGid : 0);
        resp->maxSqDepth = MLX_UC_MAX_SQ_DEPTH;
        resp->maxRqDepth = MLX_UC_MAX_RQ_DEPTH;
        resp->fwCmdBurst = MLX_UC_FW_CMD_BURST;
        resp->fwCmdWindowNs = MLX_UC_FW_CMD_WINDOW_NS;
        resp->maxDbRecords = DbRecordLimit(ivars);
        return kIOReturnSuccess;
    }
    case kMlxUCMethodQueryRuntime: {
        if (!ivars->fCore) return kIOReturnNotAttached;
        struct mlx_runtime_resp *r = (struct mlx_runtime_resp *)out;
        ivars->fCore->GetRuntimeStatus(r);
        IOLockLock(ivars->fOwnedLock); r->clientPinnedBytes = ivars->fPinnedBytes;
        IOLockUnlock(ivars->fOwnedLock);
        /* The core reports the ordinary policy; this client may have more. */
        r->clientPinnedLimit = ClientPinLimit(ivars);
        return kIOReturnSuccess;
    }
    case kMlxUCMethodQueryPerf: {
        struct mlx_perf_resp *resp = (struct mlx_perf_resp *)out;
        memset(resp, 0, sizeof(*resp));
        resp->externalMethods = __atomic_load_n(&ivars->fPerfExternalMethods, __ATOMIC_RELAXED);
        resp->externalMethodNs = __atomic_load_n(&ivars->fPerfExternalMethodNs, __ATOMIC_RELAXED);
        resp->postSendCalls = __atomic_load_n(&ivars->fPerfPostSendCalls, __ATOMIC_RELAXED);
        resp->postRecvCalls = __atomic_load_n(&ivars->fPerfPostRecvCalls, __ATOMIC_RELAXED);
        resp->pollCqCalls = __atomic_load_n(&ivars->fPerfPollCqCalls, __ATOMIC_RELAXED);
        resp->syncFastPathCalls = __atomic_load_n(&ivars->fPerfSyncFastPathCalls, __ATOMIC_RELAXED);
        resp->syncQpTailsCalls = __atomic_load_n(&ivars->fPerfSyncQpTailsCalls, __ATOMIC_RELAXED);
        resp->armCqCalls = __atomic_load_n(&ivars->fPerfArmCqCalls, __ATOMIC_RELAXED);
        resp->mrRegisters = __atomic_load_n(&ivars->fPerfMrRegisters, __ATOMIC_RELAXED);
        resp->mrDeregisters = __atomic_load_n(&ivars->fPerfMrDeregisters, __ATOMIC_RELAXED);
        resp->mrBytes = __atomic_load_n(&ivars->fPerfMrBytes, __ATOMIC_RELAXED);
        resp->copiedBytes = __atomic_load_n(&ivars->fPerfCopiedBytes, __ATOMIC_RELAXED);
        resp->doorbells = __atomic_load_n(&ivars->fPerfDoorbells, __ATOMIC_RELAXED);
        resp->cqeConsumed = __atomic_load_n(&ivars->fPerfCqeConsumed, __ATOMIC_RELAXED);
        resp->cqeErrors = __atomic_load_n(&ivars->fPerfCqeErrors, __ATOMIC_RELAXED);
        resp->cqEvents = ivars->fCore ? ivars->fCore->CompletionEventCount() : 0;
        resp->cqEventWakeups = ivars->fCore ?
            ivars->fCore->CompletionWakeupCount() : 0;
        if (ivars->fCore && ivars->fCore->GetCmd())
            ivars->fCore->GetCmd()->CommandStats(&resp->fwCommands,
                                                 &resp->fwCommandSleeps,
                                                 &resp->fwCommandSlotWaits);
        return kIOReturnSuccess;
    }
    case kMlxUCMethodQueryStats: {
        struct mlx_stats_resp *resp = (struct mlx_stats_resp *)out;
        memset(resp, 0, sizeof(*resp));
        MlxQP *qpTable = ivars->fRoce->GetQP();
        if (qpTable && ivars->fOwnedQp) {
            for (uint32_t i = 0; i < ivars->fOwnedQp->getCount(); i++) {
                OSData *record = OSDynamicCast(OSData, ivars->fOwnedQp->getObject(i));
                if (!record || record->getLength() != sizeof(uint32_t)) continue;
                MlxQPContext *qp = qpTable->Lookup(
                    *(const uint32_t *)record->getBytesNoCopy());
                if (!qp) continue;
                (void)qpTable->RefreshFastPathState(qp->qpNum);
                resp->postedSend       += qp->postedSend;
                resp->postedRead       += qp->postedRead;
                resp->postedWrite      += qp->postedWrite;
                resp->postedUmr        += qp->postedUmr;
                resp->postedBindMw     += qp->postedBindMw;
                resp->postedLocalInv   += qp->postedLocalInv;
                resp->postedRecv       += qp->rqPkts;
                resp->completedSend    += qp->completedSend;
                resp->completedRead    += qp->completedRead;
                resp->completedWrite   += qp->completedWrite;
                resp->completedRecv    += qp->completedRecv;
                resp->completedUmr     += qp->completedUmr;
                resp->completedLocalInv += qp->completedLocalInv;
                resp->cqeError         += qp->cqeError;
                resp->cqeRetryExc      += qp->cqeRetryExc;
                resp->cqeRnrRetry      += qp->cqeRnrRetry;
                resp->sqOccupancy      += (uint32_t)(qp->sqHead - qp->sqTail);
                resp->rqOccupancy      += (uint32_t)(qp->rqHead - qp->rqTail);
            }
        }
        MlxCQ *cqTable = ivars->fRoce->GetCQ();
        if (cqTable && ivars->fOwnedCq) {
            for (uint32_t i = 0; i < ivars->fOwnedCq->getCount(); i++) {
                OSData *record = OSDynamicCast(OSData, ivars->fOwnedCq->getObject(i));
                if (!record || record->getLength() != sizeof(uint32_t)) continue;
                MlxCQContext *cq = cqTable->Lookup(
                    *(const uint32_t *)record->getBytesNoCopy());
                if (cq) resp->cqLost += cq->lost;
            }
        }
        return kIOReturnSuccess;
    }
    case kMlxUCMethodAllocPD:
        {
            if (!QuotaReserve(ivars, &ivars->fQuotaPd, MLX_UC_MAX_PD_PER_CLIENT))
                return kIOReturnNoResources;
            uint8_t cmdIn[16] = {}, cmdOut[16] = {};
            mlxSetBits(cmdIn, 0x00, 16, MLX_CMD_OP_ALLOC_PD);
            kern_return_t pdKr = ivars->fCore->Exec(
                MLX_CMD_OP_ALLOC_PD, cmdIn, sizeof(cmdIn), cmdOut,
                sizeof(cmdOut), 5000);
            if (pdKr != kIOReturnSuccess) {
                QuotaRelease(ivars, &ivars->fQuotaPd);
                return pdKr;
            }
            uint32_t pd = (uint32_t)mlxGetBits(cmdOut, 0x48, 24);
            if (!pd) { QuotaRelease(ivars, &ivars->fQuotaPd); return kIOReturnNoMemory; }
            if (!AddOwned(ivars->fOwnedPd, pd)) {
                QuotaRelease(ivars, &ivars->fQuotaPd);
                uint8_t freeIn[16] = {}, freeOut[16] = {};
                mlxSetBits(freeIn, 0x00, 16, MLX_CMD_OP_DEALLOC_PD);
                mlxSetBits(freeIn, 0x48, 24, pd);
                (void)ivars->fCore->Exec(MLX_CMD_OP_DEALLOC_PD, freeIn,
                                         sizeof(freeIn), freeOut, sizeof(freeOut), 5000);
                return kIOReturnNoMemory;
            }
            uint32_t token = TokenCreate(ivars, MLX_T_PD, pd);
            if (!token) {
                QuotaRelease(ivars, &ivars->fQuotaPd);
                (void)RemoveOwned(ivars->fOwnedPd, pd);
                uint8_t freeIn[16] = {}, freeOut[16] = {};
                mlxSetBits(freeIn, 0x00, 16, MLX_CMD_OP_DEALLOC_PD);
                mlxSetBits(freeIn, 0x48, 24, pd);
                (void)ivars->fCore->Exec(MLX_CMD_OP_DEALLOC_PD, freeIn,
                                         sizeof(freeIn), freeOut, sizeof(freeOut), 5000);
                return kIOReturnNoMemory;
            }
            *(uint32_t *)out = token;
        }
        return kIOReturnSuccess;
    case kMlxUCMethodDeallocPD: {
        uint32_t token = *(const uint32_t *)in;
        uint32_t pd = TokenResolve(ivars, token, MLX_T_PD);
        if (!pd || !Owns(ivars->fOwnedPd, pd)) return kIOReturnNotPermitted;
        if (ivars->fOwnedQp && ivars->fRoce && ivars->fRoce->GetQP())
            for (uint32_t i = 0; i < ivars->fOwnedQp->getCount(); i++) {
                OSData *record = OSDynamicCast(OSData, ivars->fOwnedQp->getObject(i));
                MlxQPContext *qp = record && record->getLength() == sizeof(uint32_t)
                    ? ivars->fRoce->GetQP()->Lookup(
                        *(const uint32_t *)record->getBytesNoCopy()) : NULL;
                if (qp && qp->pd == pd) return kIOReturnBusy;
            }
        if (ivars->fOwnedMr && ivars->fRoce && ivars->fRoce->GetMR())
            for (uint32_t i = 0; i < ivars->fOwnedMr->getCount(); i++) {
                OSData *record = OSDynamicCast(OSData, ivars->fOwnedMr->getObject(i));
                MlxMRContext *mr = record && record->getLength() == sizeof(uint32_t)
                    ? ivars->fRoce->GetMR()->Lookup(
                        *(const uint32_t *)record->getBytesNoCopy()) : NULL;
                if (mr && mr->pd == pd) return kIOReturnBusy;
            }
        if (ivars->fOwnedMw && ivars->fRoce && ivars->fRoce->GetMR())
            for (uint32_t i = 0; i < ivars->fOwnedMw->getCount(); i++) {
                OSData *record = OSDynamicCast(OSData, ivars->fOwnedMw->getObject(i));
                MlxMRContext *mw = record && record->getLength() == sizeof(uint32_t)
                    ? ivars->fRoce->GetMR()->Lookup(
                        *(const uint32_t *)record->getBytesNoCopy()) : NULL;
                if (mw && mw->pd == pd) return kIOReturnBusy;
            }
        if (!RemoveOwned(ivars->fOwnedPd, pd)) return kIOReturnNotPermitted;
        {
            uint8_t cmdIn[16] = {}, cmdOut[16] = {};
            mlxSetBits(cmdIn, 0x00, 16, MLX_CMD_OP_DEALLOC_PD);
            mlxSetBits(cmdIn, 0x48, 24, pd);
            kern_return_t pdKr = ivars->fCore->Exec(
                MLX_CMD_OP_DEALLOC_PD, cmdIn, sizeof(cmdIn), cmdOut,
                sizeof(cmdOut), 5000);
            if (pdKr != kIOReturnSuccess)
                AddOwned(ivars->fOwnedPd, pd);
            else {
                (void)TokenDrop(ivars, token, MLX_T_PD, NULL);
                QuotaRelease(ivars, &ivars->fQuotaPd);
            }
            return pdKr;
        }
    }
    case kMlxUCMethodCreateQP: {
        const struct mlx_create_qp_req *req =
            (const struct mlx_create_qp_req *)in;
        if (req->sqSize > MLX_UC_MAX_SQ_DEPTH ||
            req->rqSize > MLX_UC_MAX_RQ_DEPTH)
            return kIOReturnBadArgument;
        struct mlx_create_qp_req raw = *req;
        raw.pd = TokenResolve(ivars, req->pd, MLX_T_PD);
        raw.sendCq = TokenResolve(ivars, req->sendCq, MLX_T_CQ);
        raw.recvCq = TokenResolve(ivars, req->recvCq, MLX_T_CQ);
        if (req->srqn) {
            raw.srqn = TokenResolve(ivars, req->srqn, MLX_T_SRQ);
            if (!raw.srqn || !Owns(ivars->fOwnedSrq, raw.srqn))
                return kIOReturnNotPermitted;
        }
        if (!raw.pd || !raw.sendCq || !raw.recvCq ||
            !Owns(ivars->fOwnedPd, raw.pd) ||
            !Owns(ivars->fOwnedCq, raw.sendCq) ||
            !Owns(ivars->fOwnedCq, raw.recvCq))
            return kIOReturnNotPermitted;
        if (!QuotaReserve(ivars, &ivars->fQuotaQp, ClientQpLimit(ivars)))
            return kIOReturnNoResources;
        if (!QuotaReserveDb(ivars)) {
            QuotaRelease(ivars, &ivars->fQuotaQp);
            return kIOReturnNoResources;
        }
        struct mlx_create_qp_resp *resp = (struct mlx_create_qp_resp *)out;
        kern_return_t r = ivars->fRoce->CreateQP(&raw, resp,
                                                  ivars->fFastBundle);
        if (r == kIOReturnSuccess) {
            uint32_t rawQpn = resp->qpn;
            uint32_t token = TokenCreate(ivars, MLX_T_QP, rawQpn);
            if (!token || !AddOwned(ivars->fOwnedQp, rawQpn)) {
                ivars->fRoce->DestroyQP(rawQpn);
                QuotaReleaseDb(ivars);
                QuotaRelease(ivars, &ivars->fQuotaQp);
                return kIOReturnNoMemory;
            }
            resp->qpn = token;
            resp->hwQpn = rawQpn;
        } else {
            QuotaReleaseDb(ivars);
            QuotaRelease(ivars, &ivars->fQuotaQp);
        }
        return r;
    }
    case kMlxUCMethodModifyQP: {
        const struct mlx_modify_qp_req *req =
            (const struct mlx_modify_qp_req *)in;
        struct mlx_modify_qp_req raw = *req;
        raw.qpn = TokenResolve(ivars, req->qpn, MLX_T_QP);
        if (!raw.qpn || !Owns(ivars->fOwnedQp, raw.qpn))
            return kIOReturnNotPermitted;
        return ivars->fRoce->ModifyQP(&raw);
    }
    case kMlxUCMethodDestroyQP: {
        uint32_t token = *(const uint32_t *)in;
        uint32_t h = TokenResolve(ivars, token, MLX_T_QP);
        if (!h || !RemoveOwned(ivars->fOwnedQp, h))
            return kIOReturnNotPermitted;
        kern_return_t r = ivars->fRoce->DestroyQP(h);
        if (r != kIOReturnSuccess) AddOwned(ivars->fOwnedQp, h);
        else {
            (void)TokenDrop(ivars, token, MLX_T_QP, NULL);
            QuotaReleaseDb(ivars);
            QuotaRelease(ivars, &ivars->fQuotaQp);
        }
        return r;
    }
    case kMlxUCMethodQpLastRefusal: {
        if (!in || !out || !ivars->fRoce || !ivars->fRoce->GetQP())
            return kIOReturnBadArgument;
        uint32_t token = *(const uint32_t *)in;
        uint32_t qpn = TokenResolve(ivars, token, MLX_T_QP);
        if (!qpn || !Owns(ivars->fOwnedQp, qpn)) return kIOReturnNotPermitted;
        struct mlx_qp_refusal_resp *r = (struct mlx_qp_refusal_resp *)out;
        r->qpn = token;
        r->rsvd = 0;
        return ivars->fRoce->GetQP()->LastRefusal(qpn, &r->fwStatus,
                                                  &r->syndrome);
    }
    case kMlxUCMethodQueryQP: {
        uint32_t token = *(const uint32_t *)in;
        uint32_t qpn = TokenResolve(ivars, token, MLX_T_QP);
        if (!qpn || !Owns(ivars->fOwnedQp, qpn))
            return kIOReturnNotPermitted;
        struct mlx_query_qp_resp *resp = (struct mlx_query_qp_resp *)out;
        kern_return_t r = ivars->fRoce->GetQP()->QueryQP(qpn, resp);
        if (r == kIOReturnSuccess) {
            /* Filled here, not inside QueryQP: ModifyQP calls that one while
             * already holding the QP lock, and taking it again deadlocks every
             * transition. Nothing is held on this path. */
            (void)ivars->fRoce->GetQP()->LastRefusal(qpn, &resp->lastFwStatus,
                                                     &resp->lastFwSyndrome);
            resp->qpn = token;
            uint32_t scq = TokenForRaw(ivars, MLX_T_CQ, resp->sendCq);
            uint32_t rcq = TokenForRaw(ivars, MLX_T_CQ, resp->recvCq);
            if (scq) resp->sendCq = scq;
            if (rcq) resp->recvCq = rcq;
        }
        return r;
    }
    case kMlxUCMethodCreateCQ: {
        const struct mlx_create_cq_req *req = (const struct mlx_create_cq_req *)in;
        if (!QuotaReserve(ivars, &ivars->fQuotaCq, ClientCqLimit(ivars)))
            return kIOReturnNoResources;
        if (!QuotaReserveDb(ivars)) {
            QuotaRelease(ivars, &ivars->fQuotaCq);
            return kIOReturnNoResources;
        }
        struct mlx_create_cq_resp *resp = (struct mlx_create_cq_resp *)out;
        kern_return_t r = ivars->fRoce->CreateCQ(req->entries, resp,
                                                  ivars->fFastBundle);
        if (r == kIOReturnSuccess) {
            uint32_t rawCq = resp->cqHandle;
            uint32_t token = TokenCreate(ivars, MLX_T_CQ, rawCq);
            if (!token || !AddOwned(ivars->fOwnedCq, rawCq)) {
                ivars->fRoce->DestroyCQ(rawCq);
                QuotaReleaseDb(ivars);
                QuotaRelease(ivars, &ivars->fQuotaCq);
                return kIOReturnNoMemory;
            }
            resp->cqHandle = token;
        } else {
            QuotaReleaseDb(ivars);
            QuotaRelease(ivars, &ivars->fQuotaCq);
        }
        return r;
    }
    case kMlxUCMethodDestroyCQ: {
        uint32_t token = *(const uint32_t *)in;
        uint32_t h = TokenResolve(ivars, token, MLX_T_CQ);
        if (!h || !RemoveOwned(ivars->fOwnedCq, h)) return kIOReturnNotPermitted;
        if (ivars->fOwnedQp && ivars->fRoce && ivars->fRoce->GetQP()) {
            for (uint32_t i = 0; i < ivars->fOwnedQp->getCount(); i++) {
                OSData *record = OSDynamicCast(OSData, ivars->fOwnedQp->getObject(i));
                if (!record || record->getLength() != sizeof(uint32_t)) continue;
                MlxQPContext *qp = ivars->fRoce->GetQP()->Lookup(
                    *(const uint32_t *)record->getBytesNoCopy());
                if (qp && (qp->sendCq == h || qp->recvCq == h)) {
                    AddOwned(ivars->fOwnedCq, h);
                    return kIOReturnBusy;
                }
            }
        }
        kern_return_t r = ivars->fRoce->DestroyCQ(h);
        if (r != kIOReturnSuccess) AddOwned(ivars->fOwnedCq, h);
        else {
            (void)TokenDrop(ivars, token, MLX_T_CQ, NULL);
            QuotaReleaseDb(ivars);
            QuotaRelease(ivars, &ivars->fQuotaCq);
        }
        return r;
    }
    case kMlxUCMethodRegMR: {
        const struct mlx_reg_mr_req *req =
            (const struct mlx_reg_mr_req *)in;
        struct mlx_reg_mr_req raw = *req;
        raw.pd = TokenResolve(ivars, req->pd, MLX_T_PD);
        if (!raw.pd || !Owns(ivars->fOwnedPd, raw.pd) || !req->startAddr ||
            !req->length || req->startAddr + req->length < req->startAddr)
            return kIOReturnBadArgument;
        MlxClientPinReservation pinBudget(ivars,
            mlxPinnedCharge(req->length, IOVMPageSize));
        if (!pinBudget.ok()) return kIOReturnNoResources;
        if (!QuotaReserve(ivars, &ivars->fQuotaMr, ClientMrLimit(ivars)))
            return kIOReturnNoResources;
        if (!QuotaReserveMkey(ivars)) {
            QuotaRelease(ivars, &ivars->fQuotaMr);
            return kIOReturnNoResources;
        }
        if (!TokenSlotAvailable(ivars, MLX_T_MR)) {
            QuotaReleaseMkey(ivars);
            QuotaRelease(ivars, &ivars->fQuotaMr);
            return kIOReturnNoResources;
        }
        IOAddressSegment ranges[32] = {};
        ranges[0].address = req->startAddr;
        ranges[0].length = req->length;
        IOMemoryDescriptor *clientMemory = NULL;
        kern_return_t r = CreateMemoryDescriptorFromClient(
            kIOMemoryDirectionOutIn | kIOMemoryDisableCopyOnWrite,
            1, ranges, &clientMemory);
        if (r != kIOReturnSuccess || !clientMemory) {
            QuotaReleaseMkey(ivars);
            QuotaRelease(ivars, &ivars->fQuotaMr);
            return r ? r : kIOReturnNoMemory;
        }
        struct mlx_reg_mr_resp *resp = (struct mlx_reg_mr_resp *)out;
        r = ivars->fRoce->RegMR(&raw, clientMemory, resp);
        clientMemory->release();
        if (r == kIOReturnSuccess) {
            uint32_t rawMr = resp->mrHandle;
            uint32_t token = TokenCreate(ivars, MLX_T_MR, rawMr);
            if (!token || !AddOwned(ivars->fOwnedMr, rawMr)) {
                if (ivars->fRoce->DeregMR(rawMr) != kIOReturnSuccess) {
                    ivars->fCore->EnterDmaQuarantine(0x4d52544fu);
                    pinBudget.commit();
                }
                QuotaReleaseMkey(ivars);
                QuotaRelease(ivars, &ivars->fQuotaMr);
                return kIOReturnNoMemory;
            }
            resp->mrHandle = token;
            pinBudget.commit();
            MlxPerfAdd(&ivars->fPerfMrRegisters);
            MlxPerfAdd(&ivars->fPerfMrBytes, req->length);
        } else {
            if (ivars->fCore->DmaQuarantined()) pinBudget.commit();
            QuotaReleaseMkey(ivars);
            QuotaRelease(ivars, &ivars->fQuotaMr);
        }
        return r;
    }
    case kMlxUCMethodRegMRIndirect: {
        const struct mlx_reg_mr_indirect_req *req =
            (const struct mlx_reg_mr_indirect_req *)in;
        struct mlx_reg_mr_indirect_req raw = *req;
        raw.pd = TokenResolve(ivars, req->pd, MLX_T_PD);
        if (!raw.pd || !Owns(ivars->fOwnedPd, raw.pd) || !req->startAddr ||
            !req->length || req->startAddr + req->length < req->startAddr ||
            !req->childCount ||
            req->childCount > MLX_UC_MAX_INDIRECT_CHILDREN)
            return kIOReturnBadArgument;
        for (uint32_t i = 0; i < req->childCount; i++) {
            raw.childHandles[i] = TokenResolve(ivars, req->childHandles[i], MLX_T_MR);
            if (!raw.childHandles[i] || !Owns(ivars->fOwnedMr, raw.childHandles[i]))
                return kIOReturnNotPermitted;
        }
        if (!QuotaReserve(ivars, &ivars->fQuotaMr, ClientMrLimit(ivars)))
            return kIOReturnNoResources;
        if (!QuotaReserveMkey(ivars)) {
            QuotaRelease(ivars, &ivars->fQuotaMr);
            return kIOReturnNoResources;
        }
        if (!TokenSlotAvailable(ivars, MLX_T_MR)) {
            QuotaReleaseMkey(ivars);
            QuotaRelease(ivars, &ivars->fQuotaMr);
            return kIOReturnNoResources;
        }
        struct mlx_reg_mr_resp *resp = (struct mlx_reg_mr_resp *)out;
        kern_return_t r = ivars->fRoce->RegMRIndirect(&raw, resp);
        if (r == kIOReturnSuccess) {
            uint32_t rawMr = resp->mrHandle;
            uint32_t token = TokenCreate(ivars, MLX_T_MR, rawMr);
            if (!token || !AddOwned(ivars->fOwnedMr, rawMr)) {
                ivars->fRoce->DeregMR(rawMr);
                QuotaReleaseMkey(ivars);
                QuotaRelease(ivars, &ivars->fQuotaMr);
                return kIOReturnNoMemory;
            }
            resp->mrHandle = token;
        } else {
            QuotaReleaseMkey(ivars);
            QuotaRelease(ivars, &ivars->fQuotaMr);
        }
        return r;
    }
    case kMlxUCMethodAllocMW: {
        const struct mlx_alloc_mw_req *req = (const struct mlx_alloc_mw_req *)in;
        uint32_t pd = TokenResolve(ivars, req->pd, MLX_T_PD);
        if (!pd || !Owns(ivars->fOwnedPd, pd) || req->type != 2)
            return kIOReturnNotPermitted;
        if (!QuotaReserve(ivars, &ivars->fQuotaMw, ClientMwLimit(ivars)))
            return kIOReturnNoResources;
        if (!QuotaReserveMkey(ivars)) {
            QuotaRelease(ivars, &ivars->fQuotaMw);
            return kIOReturnNoResources;
        }
        struct mlx_alloc_mw_resp *resp = (struct mlx_alloc_mw_resp *)out;
        uint32_t rawMw = 0, rkey = 0;
        kern_return_t r = ivars->fRoce->AllocMW(pd, req->type, &rawMw, &rkey);
        if (r == kIOReturnSuccess) {
            uint32_t token = TokenCreate(ivars, MLX_T_MW, rawMw);
            if (!token || !AddOwned(ivars->fOwnedMw, rawMw)) {
                ivars->fRoce->DeallocMW(rawMw);
                QuotaReleaseMkey(ivars);
                QuotaRelease(ivars, &ivars->fQuotaMw);
                return kIOReturnNoMemory;
            }
            resp->mwHandle = token;
            resp->rkey = rkey;
        } else {
            QuotaReleaseMkey(ivars);
            QuotaRelease(ivars, &ivars->fQuotaMw);
        }
        return r;
    }
    case kMlxUCMethodDeallocMW: {
        const struct mlx_dealloc_mw_req *req = (const struct mlx_dealloc_mw_req *)in;
        uint32_t rawMw = TokenResolve(ivars, req->mwHandle, MLX_T_MW);
        if (!rawMw || !RemoveOwned(ivars->fOwnedMw, rawMw))
            return kIOReturnNotPermitted;
        kern_return_t r = ivars->fRoce->DeallocMW(rawMw);
        if (r != kIOReturnSuccess) AddOwned(ivars->fOwnedMw, rawMw);
        else {
            (void)TokenDrop(ivars, req->mwHandle, MLX_T_MW, NULL);
            QuotaReleaseMkey(ivars);
            QuotaRelease(ivars, &ivars->fQuotaMw);
        }
        return r;
    }
    case kMlxUCMethodBindMW: {
        const struct mlx_bind_mw_req *req = (const struct mlx_bind_mw_req *)in;
        struct mlx_bind_mw_req raw = *req;
        raw.qpn = TokenResolve(ivars, req->qpn, MLX_T_QP);
        raw.mwHandle = TokenResolve(ivars, req->mwHandle, MLX_T_MW);
        raw.mrHandle = TokenResolve(ivars, req->mrHandle, MLX_T_MR);
        MlxMRContext *mw = ivars->fRoce->GetMR()->Lookup(raw.mwHandle);
        MlxMRContext *mr = ivars->fRoce->GetMR()->Lookup(raw.mrHandle);
        if (!raw.qpn || !mw || !mr || !mw->isWindow ||
            !Owns(ivars->fOwnedMw, raw.mwHandle) ||
            !Owns(ivars->fOwnedMr, raw.mrHandle) ||
            !Owns(ivars->fOwnedQp, raw.qpn))
            return kIOReturnNotPermitted;
        return MlxPerfDoorbell(ivars,
            ivars->fRoce->BindMW(&raw, (struct mlx_bind_mw_resp *)out));
    }
    case kMlxUCMethodDeregMR: {
        uint32_t token = *(const uint32_t *)in;
        uint32_t h = TokenResolve(ivars, token, MLX_T_MR);
        if (!h || !RemoveOwned(ivars->fOwnedMr, h))
            return kIOReturnNotPermitted;
        MlxMRContext *pinned = ivars->fRoce->GetMR()->Lookup(h);
        uint64_t charge = pinned ? pinned->dma.chargedBytes : 0;
        kern_return_t r = ivars->fRoce->DeregMR(h);
        if (r != kIOReturnSuccess) AddOwned(ivars->fOwnedMr, h);
        else {
            (void)TokenDrop(ivars, token, MLX_T_MR, NULL);
            MlxPerfAdd(&ivars->fPerfMrDeregisters);
            IOLockLock(ivars->fOwnedLock);
            ivars->fPinnedBytes -= charge;
            IOLockUnlock(ivars->fOwnedLock);
            QuotaReleaseMkey(ivars);
            QuotaRelease(ivars, &ivars->fQuotaMr);
        }
        return r;
    }
    case kMlxUCMethodCreateAH: {
        if (!QuotaReserve(ivars, &ivars->fQuotaAh, MLX_UC_MAX_AH_PER_CLIENT))
            return kIOReturnNoResources;
        struct mlx_create_ah_resp *resp = (struct mlx_create_ah_resp *)out;
        kern_return_t r = ivars->fRoce->CreateAH((const struct mlx_create_ah_req *)in, resp);
        if (r == kIOReturnSuccess && !AddOwned(ivars->fOwnedAh, resp->ahHandle)) {
            ivars->fRoce->DestroyAH(resp->ahHandle);
            QuotaRelease(ivars, &ivars->fQuotaAh);
            return kIOReturnNoMemory;
        }
        if (r != kIOReturnSuccess) QuotaRelease(ivars, &ivars->fQuotaAh);
        return r;
    }
    case kMlxUCMethodDestroyAH: {
        uint32_t h = *(const uint32_t *)in;
        if (!RemoveOwned(ivars->fOwnedAh, h)) return kIOReturnNotPermitted;
        kern_return_t r = ivars->fRoce->DestroyAH(h);
        if (r != kIOReturnSuccess) AddOwned(ivars->fOwnedAh, h);
        else QuotaRelease(ivars, &ivars->fQuotaAh);
        return r;
    }
    case kMlxUCMethodGetGidIndex: {
        if (!ivars->fRoce->GetGID()) return kIOReturnNoResources;
        if (!QuotaReserve(ivars, &ivars->fQuotaGid, MLX_UC_MAX_GID_PER_CLIENT))
            return kIOReturnNoResources;
        uint32_t index = ivars->fRoce->GetGID()->AllocGIDIndex();
        if (index == 0xFFFFFFFF) {
            QuotaRelease(ivars, &ivars->fQuotaGid);
            return kIOReturnNoResources;
        }
        if (!AddOwned(ivars->fOwnedGid, index)) {
            ivars->fRoce->GetGID()->FreeGIDIndex(index);
            QuotaRelease(ivars, &ivars->fQuotaGid);
            return kIOReturnNoMemory;
        }
        *(uint32_t *)out = index;
        return kIOReturnSuccess;
    }
    case kMlxUCMethodSetGid: {
        const struct mlx_set_gid_req *req =
            (const struct mlx_set_gid_req *)in;
        if (!Owns(ivars->fOwnedGid, req->index))
            return kIOReturnNotPermitted;
        if (req->roceVersion != MLX_ROCE_VERSION_2 || req->l3Type > 1 ||
            (req->vlanValid && req->vlanId > 4095))
            return kIOReturnBadArgument;
        kern_return_t r = ivars->fRoce->GetGID()->SetGID(
            req->index, req->gid, req->mac, req->roceVersion,
            req->l3Type, req->vlanValid != 0, req->vlanId);
        /* SetGID performs firmware readback. If that fails, release the
         * client reservation so a failed transient slot cannot poison every
         * subsequent connection. */
        if (r != kIOReturnSuccess) {
            /* SET may have reached firmware before readback failed. Clear the
             * firmware slot before dropping ownership; otherwise the caller's
             * subsequent DelGID is correctly denied and the slot leaks. */
            (void)ivars->fRoce->GetGID()->DelGID(req->index);
            (void)RemoveOwned(ivars->fOwnedGid, req->index);
            ivars->fRoce->GetGID()->FreeGIDIndex(req->index);
            QuotaRelease(ivars, &ivars->fQuotaGid);
        }
        return r;
    }
    case kMlxUCMethodDelGid: {
        uint32_t index = *(const uint32_t *)in;
        if (!RemoveOwned(ivars->fOwnedGid, index))
            return kIOReturnNotPermitted;
        kern_return_t r = ivars->fRoce->GetGID()->DelGID(index);
        if (r != kIOReturnSuccess) AddOwned(ivars->fOwnedGid, index);
        else QuotaRelease(ivars, &ivars->fQuotaGid);
        return r;
    }
    case kMlxUCMethodQueryGid: {
        uint32_t index = *(const uint32_t *)in;
        if (!Owns(ivars->fOwnedGid, index)) return kIOReturnNotPermitted;
        MlxGIDEntry entry = {};
        kern_return_t r = ivars->fRoce->GetGID()->QueryGID(index, &entry);
        if (r != kIOReturnSuccess) return r;
        struct mlx_query_gid_resp *resp = (struct mlx_query_gid_resp *)out;
        resp->index = entry.index;
        memcpy(resp->gid, entry.gid, sizeof(resp->gid));
        memcpy(resp->mac, entry.mac, sizeof(resp->mac));
        resp->roceVersion = entry.roceVersion;
        resp->l3Type = entry.l3Type;
        resp->vlanValid = entry.vlanEn ? 1 : 0;
        resp->vlanId = entry.vlanId;
        resp->gidType = entry.gidType ? entry.gidType : 2;
        resp->ifindex = 0;   /* no macOS netif behind the DEXT */
        return kIOReturnSuccess;
    }
    case kMlxUCMethodQueryGidTable:
        return ivars->fRoce->QueryGidTable(
            (const struct mlx_query_gid_table_req *)in,
            (struct mlx_query_gid_table_resp *)out);
    case kMlxUCMethodCCQuery:
        return ivars->fRoce->GetCC() ?
               ivars->fRoce->GetCC()->QueryParams((struct mlx_cc_params *)out) :
               kIOReturnNoResources;
    case kMlxUCMethodQueryQCounters:
        if (!in || !out) return kIOReturnBadArgument;
        if (!ivars->fCore) return kIOReturnNotAttached;
        return ivars->fCore->QueryQCounters(
            (const struct mlx_q_counters_req *)in,
            (struct mlx_q_counters_resp *)out);
    case kMlxUCMethodQueryHcaClock:
        if (!out) return kIOReturnBadArgument;
        if (!ivars->fCore) return kIOReturnNotAttached;
        return ivars->fCore->ReadHcaClock((struct mlx_hca_clock_resp *)out);
    case kMlxUCMethodQueryLinkState:
        if (!out) return kIOReturnBadArgument;
        return ivars->fRoce->QueryLinkState((struct mlx_link_state_resp *)out);
    case kMlxUCMethodQueryTemperature:
        if (!out) return kIOReturnBadArgument;
        return ivars->fRoce->QueryTemperature((struct mlx_temperature_resp *)out);
    case kMlxUCMethodCCStats:
        return ivars->fRoce->GetCC() ?
               ivars->fRoce->GetCC()->QueryStats(
                   (const struct mlx_cc_stats_req *)in,
                   (struct mlx_cc_stats_resp *)out) :
               kIOReturnNoResources;
    case kMlxUCMethodCCModify:
        return ivars->fRoce->GetCC() ?
               ivars->fRoce->GetCC()->ModifyParams((const struct mlx_cc_params *)in) :
               kIOReturnNoResources;
    case kMlxUCMethodQueryCqCompletions: {
        uint32_t token = *(const uint32_t *)in;
        uint32_t h = TokenResolve(ivars, token, MLX_T_CQ);
        if (!h || !Owns(ivars->fOwnedCq, h)) return kIOReturnNotPermitted;
        *(uint64_t *)out = ivars->fRoce->GetCQ()->GetCompletions(h);
        return kIOReturnSuccess;
    }
    case kMlxUCMethodWaitCqEvent: {
        const struct mlx_wait_cq_event_req *req =
            (const struct mlx_wait_cq_event_req *)in;
        struct mlx_wait_cq_event_resp *resp =
            (struct mlx_wait_cq_event_resp *)out;
        kern_return_t r = ivars->fCore->WaitCompletionEvent(
            req->generation, req->timeoutMs, &resp->generation);
        /* A timeout is not an error here. Returning non-success makes
         * DriverKit drop the output struct, and the client then loses its
         * generation snapshot and re-enters the wait with a stale value, so
         * every other wait becomes a wasted immediate return. The generation
         * itself carries the answer: unchanged means nothing happened. */
        return r == kIOReturnTimeout ? kIOReturnSuccess : r;
    }
    case kMlxUCMethodModifyCqModeration: {
        const struct mlx_modify_cq_moderation_req *req =
            (const struct mlx_modify_cq_moderation_req *)in;
        struct mlx_modify_cq_moderation_req raw = *req;
        raw.cqHandle = TokenResolve(ivars, req->cqHandle, MLX_T_CQ);
        if (!raw.cqHandle || !Owns(ivars->fOwnedCq, raw.cqHandle))
            return kIOReturnNotPermitted;
        if (req->cqPeriod > 0xfffu) return kIOReturnBadArgument;
        return ivars->fRoce->ModifyCqModeration(&raw);
    }
    case kMlxUCMethodArmCQ: {
        const struct mlx_arm_cq_req *req = (const struct mlx_arm_cq_req *)in;
        struct mlx_arm_cq_req raw = *req;
        raw.cqHandle = TokenResolve(ivars, req->cqHandle, MLX_T_CQ);
        if (!raw.cqHandle || !Owns(ivars->fOwnedCq, raw.cqHandle))
            return kIOReturnNotPermitted;
        return MlxPerfDoorbell(ivars, ivars->fRoce->ArmCQ(&raw));
    }
    case kMlxUCMethodSyncQpTails: {
        const struct mlx_sync_qp_tails_req *req =
            (const struct mlx_sync_qp_tails_req *)in;
        struct mlx_sync_qp_tails_req raw = *req;
        raw.qpn = TokenResolve(ivars, req->qpn, MLX_T_QP);
        if (!raw.qpn || !Owns(ivars->fOwnedQp, raw.qpn))
            return kIOReturnNotPermitted;
        return ivars->fRoce->GetQP()->SyncQpTails(raw.qpn, raw.sqTail, raw.rqTail);
    }
    case kMlxUCMethodGetAsyncEvent: {
        struct mlx_async_event *event = (struct mlx_async_event *)out;
        kern_return_t r = ivars->fRoce->GetAsyncEventMatching(
            event, AsyncEventBelongsToClient, ivars);
        if (r != kIOReturnSuccess) return r;
        /* DEXT events carry raw firmware handles. Publish only this client's
         * generation token; an unowned or stale object must never cross the
         * UserClient boundary as if it were a valid ibverbs object. */
        if (event->elementType == MLX_ASYNC_ELEMENT_CQ) {
            uint32_t token = TokenForRaw(ivars, MLX_T_CQ, event->elementHandle);
            if (!token) return kIOReturnNotPermitted;
            event->elementHandle = token;
        } else if (event->elementType == MLX_ASYNC_ELEMENT_QP) {
            uint32_t token = TokenForRaw(ivars, MLX_T_QP, event->elementHandle);
            if (!token) return kIOReturnNotPermitted;
            event->elementHandle = token;
        } else if (event->elementType == MLX_ASYNC_ELEMENT_SRQ) {
            uint32_t token = TokenForRaw(ivars, MLX_T_SRQ, event->elementHandle);
            if (!token) return kIOReturnNotPermitted;
            event->elementHandle = token;
        }
        return kIOReturnSuccess;
    }
    case kMlxUCMethodUpdateCqConsumer: {
        const struct mlx_update_cq_consumer_req *req =
            (const struct mlx_update_cq_consumer_req *)in;
        struct mlx_update_cq_consumer_req raw = *req;
        raw.cqHandle = TokenResolve(ivars, req->cqHandle, MLX_T_CQ);
        if (!raw.cqHandle || !Owns(ivars->fOwnedCq, raw.cqHandle))
            return kIOReturnNotPermitted;
        return ivars->fRoce->GetCQ()->UpdateCqConsumer(
            raw.cqHandle, raw.consumerIndex);
    }
    case kMlxUCMethodPollCQ: {
        const struct mlx_poll_cq_req *req =
            (const struct mlx_poll_cq_req *)in;
        struct mlx_poll_cq_req raw = *req;
        raw.cqHandle = TokenResolve(ivars, req->cqHandle, MLX_T_CQ);
        if (!raw.cqHandle || !Owns(ivars->fOwnedCq, raw.cqHandle))
            return kIOReturnNotPermitted;
        struct mlx_poll_cq_resp *resp = (struct mlx_poll_cq_resp *)out;
        kern_return_t r = ivars->fRoce->GetCQ()->PollCQ(&raw, resp);
        if (r == kIOReturnSuccess) {
            uint32_t errors = 0;
            for (uint32_t i = 0; i < resp->count; i++) {
                uint32_t t = TokenForRaw(ivars, MLX_T_QP, resp->wc[i].qpNum);
                if (t) resp->wc[i].qpNum = t;
                if (resp->wc[i].status != MLX_UC_WC_SUCCESS) errors++;
            }
            if (resp->count) MlxPerfAdd(&ivars->fPerfCqeConsumed, resp->count);
            if (errors) MlxPerfAdd(&ivars->fPerfCqeErrors, errors);
        }
        return r;
    }
    case kMlxUCMethodPostSend: {
        const struct mlx_post_send_req *req =
            (const struct mlx_post_send_req *)in;
        struct mlx_post_send_req raw = *req;
        raw.qpn = TokenResolve(ivars, req->qpn, MLX_T_QP);
        if (!raw.qpn || !Owns(ivars->fOwnedQp, raw.qpn))
            return kIOReturnNotPermitted;
        MlxMRContext *mr = ivars->fRoce->GetMR()->LookupByLkey(req->sge.lkey);
        if (!mr || !Owns(ivars->fOwnedMr, mr->mrHandle))
            return kIOReturnNotPermitted;
        return MlxPerfDoorbell(ivars, ivars->fRoce->GetQP()->PostSend(&raw));
    }
    case kMlxUCMethodPostRecv: {
        const struct mlx_post_recv_req *req =
            (const struct mlx_post_recv_req *)in;
        struct mlx_post_recv_req raw = *req;
        raw.qpn = TokenResolve(ivars, req->qpn, MLX_T_QP);
        if (!raw.qpn || !Owns(ivars->fOwnedQp, raw.qpn))
            return kIOReturnNotPermitted;
        MlxMRContext *mr = ivars->fRoce->GetMR()->LookupByLkey(req->sge.lkey);
        if (!mr || !Owns(ivars->fOwnedMr, mr->mrHandle))
            return kIOReturnNotPermitted;
        return ivars->fRoce->GetQP()->PostRecv(&raw);
    }
    case kMlxUCMethodPostSendBatch: {
        const struct mlx_post_send_batch_req *batch =
            (const struct mlx_post_send_batch_req *)in;
        if (!batch->count || batch->count > MLX_UC_MAX_POST_BATCH)
            return kIOReturnBadArgument;
        struct mlx_post_send_batch_req raw = *batch;
        uint32_t qpn = TokenResolve(ivars, batch->wr[0].qpn, MLX_T_QP);
        if (!qpn || !Owns(ivars->fOwnedQp, qpn))
            return kIOReturnNotPermitted;
        for (uint32_t i = 0; i < batch->count; i++) {
            if (batch->wr[i].qpn != batch->wr[0].qpn)
                return kIOReturnBadArgument;
            raw.wr[i].qpn = qpn;
            MlxMRContext *mr =
                ivars->fRoce->GetMR()->LookupByLkey(batch->wr[i].sge.lkey);
            if (!mr || !Owns(ivars->fOwnedMr, mr->mrHandle))
                return kIOReturnNotPermitted;
        }
        return MlxPerfDoorbell(ivars,
            ivars->fRoce->GetQP()->PostSendBatch(raw.wr, batch->count));
    }
    case kMlxUCMethodSyncRecvFastPath: {
        const struct mlx_sync_recv_fast_path_req *batch =
            (const struct mlx_sync_recv_fast_path_req *)in;
        if (!ivars->fFastBundle || !batch->count ||
            batch->count > MLX_UC_MAX_POST_BATCH)
            return kIOReturnNotPermitted;
        struct mlx_sync_recv_fast_path_req raw = *batch;
        uint32_t qpn = TokenResolve(ivars, batch->wr[0].qpn, MLX_T_QP);
        if (!qpn || !Owns(ivars->fOwnedQp, qpn))
            return kIOReturnNotPermitted;
        for (uint32_t i = 0; i < batch->count; i++) {
            if (batch->wr[i].qpn != batch->wr[0].qpn)
                return kIOReturnBadArgument;
            raw.wr[i].qpn = qpn;
            MlxMRContext *mr = ivars->fRoce->GetMR()->LookupByLkey(
                batch->wr[i].sge.lkey);
            if (!mr || !Owns(ivars->fOwnedMr, mr->mrHandle))
                return kIOReturnNotPermitted;
        }
        return ivars->fRoce->GetQP()->SyncRecvFastPath(raw.wr,
                                                         batch->count);
    }
    case kMlxUCMethodSyncFastPath: {
        const struct mlx_sync_fast_path_req *batch =
            (const struct mlx_sync_fast_path_req *)in;
        if (!ivars->fFastBundle || !batch->count ||
            batch->count > MLX_UC_MAX_POST_BATCH)
            return kIOReturnNotPermitted;
        struct mlx_sync_fast_path_req raw = *batch;
        uint32_t qpn = TokenResolve(ivars, batch->wr[0].qpn, MLX_T_QP);
        if (!qpn || !Owns(ivars->fOwnedQp, qpn))
            return kIOReturnNotPermitted;
        for (uint32_t i = 0; i < batch->count; i++) {
            if (batch->wr[i].qpn != batch->wr[0].qpn)
                return kIOReturnBadArgument;
            raw.wr[i].qpn = qpn;
            MlxMRContext *mr = ivars->fRoce->GetMR()->LookupByLkey(
                batch->wr[i].sge.lkey);
            if (!mr || !Owns(ivars->fOwnedMr, mr->mrHandle))
                return kIOReturnNotPermitted;
        }
        return ivars->fRoce->GetQP()->SyncFastPath(raw.wr,
                                                    batch->count);
    }
    case kMlxUCMethodSyncSendSge: {
        const struct mlx_sync_send_sge_req *req =
            (const struct mlx_sync_send_sge_req *)in;
        struct mlx_sync_send_sge_req raw = *req;
        raw.qpn = TokenResolve(ivars, req->qpn, MLX_T_QP);
        bool zeroWriteImm = req->opcode == MLX_UC_WR_RDMA_WRITE_IMM &&
                            req->numSge == 0;
        if (!ivars->fFastBundle || (!zeroWriteImm && !req->numSge) ||
            req->numSge > MLX_UC_MAX_SGE ||
            !raw.qpn || !Owns(ivars->fOwnedQp, raw.qpn))
            return kIOReturnNotPermitted;
        for (uint32_t i = 0; i < req->numSge; i++) {
            MlxMRContext *mr = ivars->fRoce->GetMR()->LookupByLkey(req->sge[i].lkey);
            if (!mr || !Owns(ivars->fOwnedMr, mr->mrHandle))
                return kIOReturnNotPermitted;
        }
        return ivars->fRoce->GetQP()->SyncSendSge(&raw);
    }
    case kMlxUCMethodSyncRecvSge: {
        const struct mlx_sync_recv_sge_req *req =
            (const struct mlx_sync_recv_sge_req *)in;
        struct mlx_sync_recv_sge_req raw = *req;
        raw.qpn = TokenResolve(ivars, req->qpn, MLX_T_QP);
        if (!ivars->fFastBundle || !req->numSge || req->numSge > MLX_UC_MAX_SGE ||
            !raw.qpn || !Owns(ivars->fOwnedQp, raw.qpn))
            return kIOReturnNotPermitted;
        for (uint32_t i = 0; i < req->numSge; i++) {
            MlxMRContext *mr = ivars->fRoce->GetMR()->LookupByLkey(req->sge[i].lkey);
            if (!mr || !Owns(ivars->fOwnedMr, mr->mrHandle))
                return kIOReturnNotPermitted;
        }
        return ivars->fRoce->GetQP()->SyncRecvSge(&raw);
    }
    case kMlxUCMethodPostSendSge: {
        const struct mlx_post_send_sge_req *req =
            (const struct mlx_post_send_sge_req *)in;
        struct mlx_post_send_sge_req raw = *req;
        raw.qpn = TokenResolve(ivars, req->qpn, MLX_T_QP);
        bool zeroWriteImm = req->opcode == MLX_UC_WR_RDMA_WRITE_IMM &&
                            req->numSge == 0;
        if ((!zeroWriteImm && !req->numSge) || req->numSge > MLX_UC_MAX_SGE ||
            !raw.qpn || !Owns(ivars->fOwnedQp, raw.qpn))
            return kIOReturnBadArgument;
        for (uint32_t i = 0; i < req->numSge; i++) {
            MlxMRContext *mr = ivars->fRoce->GetMR()->LookupByLkey(req->sge[i].lkey);
            if (!mr || !Owns(ivars->fOwnedMr, mr->mrHandle))
                return kIOReturnNotPermitted;
        }
        return MlxPerfDoorbell(ivars, ivars->fRoce->GetQP()->PostSendSge(&raw));
    }
    case kMlxUCMethodPostSendInline: {
        const struct mlx_post_send_inline_req *req =
            (const struct mlx_post_send_inline_req *)in;
        if (!req->inlineLen || req->inlineLen > MLX_UC_MAX_INLINE_DATA ||
            (req->opcode != MLX_UC_WR_SEND && req->opcode != MLX_UC_WR_SEND_IMM) ||
            (req->sendFlags & ~(MLX_UC_SEND_SIGNALED | MLX_UC_SEND_FENCE |
                                MLX_UC_SEND_SOLICITED | MLX_UC_SEND_INLINE)))
            return kIOReturnBadArgument;
        struct mlx_post_send_inline_req raw = *req;
        raw.qpn = TokenResolve(ivars, req->qpn, MLX_T_QP);
        if (!raw.qpn || !Owns(ivars->fOwnedQp, raw.qpn))
            return kIOReturnNotPermitted;
        return MlxPerfDoorbell(ivars, ivars->fRoce->PostSendInline(&raw));
    }
    case kMlxUCMethodPostSendAtomic: {
        const struct mlx_post_send_atomic_req *req =
            (const struct mlx_post_send_atomic_req *)in;
        if ((req->opcode != MLX_UC_WR_ATOMIC_CS &&
             req->opcode != MLX_UC_WR_ATOMIC_FA) ||
            (req->sendFlags & ~MLX_UC_SEND_SIGNALED) ||
            !req->remoteAddr || !req->rkey || (req->remoteAddr & 7))
            return kIOReturnBadArgument;
        struct mlx_post_send_atomic_req raw = *req;
        raw.qpn = TokenResolve(ivars, req->qpn, MLX_T_QP);
        if (!raw.qpn || !Owns(ivars->fOwnedQp, raw.qpn))
            return kIOReturnNotPermitted;
        return MlxPerfDoorbell(ivars, ivars->fRoce->PostSendAtomic(&raw));
    }
    case kMlxUCMethodPostLocalInv: {
        const struct mlx_post_local_inv_req *req =
            (const struct mlx_post_local_inv_req *)in;
        struct mlx_post_local_inv_req raw = *req;
        raw.qpn = TokenResolve(ivars, req->qpn, MLX_T_QP);
        MlxMRContext *mr = ivars->fRoce->GetMR()->LookupByRkey(req->invalidateRkey);
        if (!raw.qpn || !Owns(ivars->fOwnedQp, raw.qpn) || !mr ||
            !Owns(ivars->fOwnedMr, mr->mrHandle)) return kIOReturnNotPermitted;
        kern_return_t r = MlxPerfDoorbell(ivars,
            ivars->fRoce->GetQP()->PostLocalInv(&raw));
        if (r == kIOReturnSuccess)
            r = ivars->fRoce->GetMR()->InvalidateKey(req->invalidateRkey);
        return r;
    }
    case kMlxUCMethodPostRecvSge: {
        const struct mlx_post_recv_sge_req *req =
            (const struct mlx_post_recv_sge_req *)in;
        struct mlx_post_recv_sge_req raw = *req;
        raw.qpn = TokenResolve(ivars, req->qpn, MLX_T_QP);
        if (!req->numSge || req->numSge > MLX_UC_MAX_SGE ||
            !raw.qpn || !Owns(ivars->fOwnedQp, raw.qpn))
            return kIOReturnBadArgument;
        for (uint32_t i = 0; i < req->numSge; i++) {
            MlxMRContext *mr = ivars->fRoce->GetMR()->LookupByLkey(req->sge[i].lkey);
            if (!mr || !Owns(ivars->fOwnedMr, mr->mrHandle))
                return kIOReturnNotPermitted;
        }
        return ivars->fRoce->GetQP()->PostRecvSge(&raw);
    }
    case kMlxUCMethodPostUmrKlm: {
        const struct mlx_post_umr_klm_req *req =
            (const struct mlx_post_umr_klm_req *)in;
        if (!req->childCount ||
            req->childCount > MLX_UC_MAX_INDIRECT_CHILDREN)
            return kIOReturnNotPermitted;
        struct mlx_post_umr_klm_req raw = *req;
        raw.qpn = TokenResolve(ivars, req->qpn, MLX_T_QP);
        raw.mrHandle = TokenResolve(ivars, req->mrHandle, MLX_T_MR);
        if (!raw.qpn || !raw.mrHandle || !Owns(ivars->fOwnedQp, raw.qpn) ||
            !Owns(ivars->fOwnedMr, raw.mrHandle))
            return kIOReturnNotPermitted;
        for (uint32_t i = 0; i < req->childCount; i++) {
            raw.childHandles[i] = TokenResolve(ivars, req->childHandles[i], MLX_T_MR);
            if (!raw.childHandles[i] || !Owns(ivars->fOwnedMr, raw.childHandles[i]))
                return kIOReturnNotPermitted;
        }
        return MlxPerfDoorbell(ivars, ivars->fRoce->GetQP()->PostUmrKlm(
            raw.qpn, raw.mrHandle, raw.childHandles, raw.childCount,
            raw.wrId));
    }
    case kMlxUCMethodPostRecvBatch: {
        const struct mlx_post_recv_batch_req *batch =
            (const struct mlx_post_recv_batch_req *)in;
        if (!batch->count || batch->count > MLX_UC_MAX_POST_BATCH)
            return kIOReturnBadArgument;
        struct mlx_post_recv_batch_req raw = *batch;
        uint32_t qpn = TokenResolve(ivars, batch->wr[0].qpn, MLX_T_QP);
        if (!qpn || !Owns(ivars->fOwnedQp, qpn))
            return kIOReturnNotPermitted;
        for (uint32_t i = 0; i < batch->count; i++) {
            if (batch->wr[i].qpn != batch->wr[0].qpn)
                return kIOReturnBadArgument;
            raw.wr[i].qpn = qpn;
            MlxMRContext *mr =
                ivars->fRoce->GetMR()->LookupByLkey(batch->wr[i].sge.lkey);
            if (!mr || !Owns(ivars->fOwnedMr, mr->mrHandle))
                return kIOReturnNotPermitted;
        }
        return ivars->fRoce->GetQP()->PostRecvBatch(raw.wr, batch->count);
    }
    case kMlxUCMethodEnableFastPath: {
        if ((!ivars->fOwnedPd || !ivars->fOwnedPd->getCount()) || ivars->fFastBundle ||
            (ivars->fOwnedQp && ivars->fOwnedQp->getCount()) ||
            (ivars->fOwnedCq && ivars->fOwnedCq->getCount()))
            return kIOReturnBusy;
        MlxClientDoorbellBundle *bundle =
            IONewZero(MlxClientDoorbellBundle, 1);
        if (!bundle) return kIOReturnNoMemory;
        kern_return_t fastKr = ivars->fCore->GetUAR()->AllocClientBundle(bundle);
        if (fastKr != kIOReturnSuccess) {
            IODelete(bundle, MlxClientDoorbellBundle, 1);
            return fastKr;
        }
        ivars->fFastBundle = bundle;
        struct mlx_fast_path_resp *resp = (struct mlx_fast_path_resp *)out;
        resp->version = MLX_FAST_PATH_ABI_VERSION;
        /* The client maps exactly this much; it is the UAR geometry the
         * driver negotiated, not a constant. The DB record page is host
         * memory we allocate ourselves and stays 4 KiB. */
        resp->uarPageSize = ivars->fCore->GetUAR()->UarPageSize();
        resp->dbPageSize = 4096;
        resp->maxBatch = MLX_UC_MAX_POST_BATCH;
        return kIOReturnSuccess;
    }
    default:
        return kIOReturnUnsupported;
    }
}

/* ---- debug interface dispatch (mlx_probe, notes/35) ---- */

kern_return_t
MlxUserClient::DispatchDebugMethod(uint64_t selector,
                                    IOUserClientMethodArguments *args)
{
    if (!ivars->fCore) return kIOReturnNotAttached;

    const void *in = NULL;
    void *out = NULL;
    if (args && args->structureInput)
        in = args->structureInput->getBytesNoCopy();
    if (args && args->structureOutput)
        out = const_cast<void *>(args->structureOutput->getBytesNoCopy());

    switch (selector) {
    case kMlxUCMethodDbgFlr:
        if (!FwCmdAllowed(ivars)) return kIOReturnNoResources;
        return ivars->fCore->DbgPerformFlr();

    case kMlxUCMethodDbgExec: {
        if (!in || !out) return kIOReturnBadArgument;
        if (!FwCmdAllowed(ivars)) return kIOReturnNoResources;
        const struct mlx_dbg_exec_req *req = (const struct mlx_dbg_exec_req *)in;
        struct mlx_dbg_exec_resp *resp = (struct mlx_dbg_exec_resp *)out;
        if (req->inSize > sizeof(req->in)) return kIOReturnBadArgument;
        uint32_t outSize = req->outSize;
        if (outSize > sizeof(resp->out)) outSize = sizeof(resp->out);
        kern_return_t kr = ivars->fCore->Exec(req->opcode, req->in, req->inSize,
                                               resp->out, outSize, req->timeoutMs);
        resp->kr = kr;
        resp->outSize = (kr == kIOReturnSuccess) ? outSize : 0;
        return kIOReturnSuccess;
    }

    case kMlxUCMethodDbgQueryPages: {
        if (!in || !out) return kIOReturnBadArgument;
        if (!FwCmdAllowed(ivars)) return kIOReturnNoResources;
        const struct mlx_dbg_query_pages_req *req = (const struct mlx_dbg_query_pages_req *)in;
        struct mlx_dbg_query_pages_resp *resp = (struct mlx_dbg_query_pages_resp *)out;
        if (!ivars->fCore->GetPages()) return kIOReturnNotReady;
        uint32_t np = 0, fid = 0;
        kern_return_t kr = ivars->fCore->GetPages()->QueryStartupPagesFull(
            (uint16_t)req->mode, &np, &fid);
        resp->numPages = np;
        resp->functionId = fid;
        resp->kr = kr;
        return kIOReturnSuccess;
    }

    case kMlxUCMethodDbgProvidePages: {
        if (!in || !out) return kIOReturnBadArgument;
        if (!FwCmdAllowed(ivars)) return kIOReturnNoResources;
        const struct mlx_dbg_provide_pages_req *req = (const struct mlx_dbg_provide_pages_req *)in;
        struct mlx_dbg_provide_pages_resp *resp = (struct mlx_dbg_provide_pages_resp *)out;
        if (!ivars->fCore->GetPages()) return kIOReturnNotReady;
        uint32_t np = req->numPages;
        if (np > 16) np = 16;
        kern_return_t kr;
        if (req->mode == 1) {
            kr = ivars->fCore->GetPages()->ProvidePagesContig(np, (uint8_t)req->ownership);
        } else {
            kr = ivars->fCore->GetPages()->ProvidePages(np, (uint8_t)req->ownership);
        }
        resp->given = np;
        resp->kr = kr;
        /* Copy IOVAs for debugging. */
        for (uint32_t i = 0; i < np && i < 16; i++)
            resp->iova[i] = ivars->fCore->GetPages()->GetPageIOVA(i);
        return kIOReturnSuccess;
    }

    case kMlxUCMethodDbgDumpState: {
        if (!out) return kIOReturnBadArgument;
        struct mlx_dbg_state_resp *resp = (struct mlx_dbg_state_resp *)out;
        memset(resp, 0, sizeof(*resp));

        /* fw_rev and initializing from init-seg. */
        IOPCIDevice *pci = ivars->fCore->GetPCI();
        uint8_t bi = ivars->fCore->GetBar0Index();
        if (pci) {
            resp->fwRev = mlxMMIORead32BE(pci, bi, 0);
            resp->initializing = mlxMMIORead32BE(pci, bi,
                offsetof(struct MlxInitSeg, initializing));
        }

        /* cmdq state. */
        MlxCmd *cmd = ivars->fCore->GetCmd();
        if (cmd) {
            resp->cmdifRev = cmd->CmdifRev();
            resp->cmdqIOVA = cmd->CmdqIOVA();
            resp->cmdqLogSzStride = ((uint32_t)cmd->LogSz() << 4) | cmd->LogStride();
        }

        /* ISSI / HCA state. */
        resp->issi = ivars->fCore->GetIssi();
        resp->hcaEnabled = 1;  /* stub: core doesn't expose fHcaEnabled */

        /* Pages. */
        MlxFwPages *pages = ivars->fCore->GetPages();
        if (pages) {
            resp->pagesInUse = pages->GetPageCount();
            resp->chunkMode = pages->IsChunkMode() ? 1 : 0;
            resp->chunkIOVA = pages->GetChunkIOVA();
            for (uint32_t i = 0; i < 8; i++)
                resp->pageIOVA[i] = pages->GetPageIOVA(i);
        }
        return kIOReturnSuccess;
    }

    default:
        return kIOReturnUnsupported;
    }
}

kern_return_t
MlxUserClient::CopyClientMemoryForType_Impl(uint64_t type, uint64_t *options,
                                             IOMemoryDescriptor **memory)
{
    if (!memory || !ivars)
        return kIOReturnNotReady;
    MlxMethodLockGuard methodGuard(ivars->fMethodLock);
    if (!ivars->fFastBundle)
        return kIOReturnNotReady;
    if (options) *options = 0;

    /* Only the caller's own UAR and DB page are exportable. Queue and CQ
     * memory stays DEXT-owned until a separate mapping ABI exists. */
    uint32_t kind = MLX_UC_MEM_KIND(type);
    uint32_t handle = MLX_UC_MEM_HANDLE(type);

    IOMemoryDescriptor *desc = NULL;
    if (kind == kMlxUCMemKindUar) {
        /* The handle is the slot in this client's own UAR pool. Slots the
         * client has not been given are simply absent, so an out-of-range or
         * not-yet-allocated one returns nothing rather than a neighbour. */
        desc = ivars->fCore ? ivars->fCore->GetUAR()->ClientUarMemory(
            ivars->fFastBundle, handle) : NULL;
        if (!desc) return kIOReturnNotPermitted;
    } else if (kind == kMlxUCMemKindDbRecord) {
        desc = ivars->fCore ? ivars->fCore->GetUAR()->ClientDbMemory(
            ivars->fFastBundle, handle) : NULL;
        if (!desc) return kIOReturnNotPermitted;
    } else if (kind == kMlxUCMemKindCqe) {
        uint32_t raw = TokenResolve(ivars, handle, MLX_T_CQ);
        if (!raw || !Owns(ivars->fOwnedCq, raw))
            return kIOReturnNotPermitted;
        MlxCQContext *cq = ivars->fRoce && ivars->fRoce->GetCQ()
            ? ivars->fRoce->GetCQ()->Lookup(raw) : NULL;
        if (!cq || cq->clientBundle != ivars->fFastBundle)
            return kIOReturnNotPermitted;
        desc = ivars->fRoce->GetCQ()->GetCqMemDesc(raw);
    } else if (kind == kMlxUCMemKindSq || kind == kMlxUCMemKindRq) {
        uint32_t raw = TokenResolve(ivars, handle, MLX_T_QP);
        if (!raw || !Owns(ivars->fOwnedQp, raw))
            return kIOReturnNotPermitted;
        MlxQPContext *qp = ivars->fRoce && ivars->fRoce->GetQP()
            ? ivars->fRoce->GetQP()->Lookup(raw) : NULL;
        if (!qp || qp->clientBundle != ivars->fFastBundle)
            return kIOReturnNotPermitted;
        desc = kind == kMlxUCMemKindSq
            ? ivars->fRoce->GetQP()->GetSqMemDesc(raw)
            : ivars->fRoce->GetQP()->GetRqMemDesc(raw);
    } else {
        return kIOReturnUnsupported;
    }

    if (!desc) return kIOReturnNotReady;
    desc->retain();
    *memory = desc;
    return kIOReturnSuccess;
}
