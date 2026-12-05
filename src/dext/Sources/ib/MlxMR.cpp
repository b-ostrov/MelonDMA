/*
 * MlxMR.cpp — Memory Registration (DriverKit port).
 *
 * Reference: Linux drivers/infiniband/hw/mlx5/mr.c (reg_user_mr/dereg). The PBL
 * is built by splitting IOVA segments into 4 KiB HCA PAS via MlxDMA::Pin +
 * mlxAppendMttPages, then encoded with mlxEncodeCreateMkey (host-tested). The
 * lkey/rkey are composed as (mkey_index << 8) | key_variant.
 */
#include "MlxMR.hpp"
#include "MlxRoCE.hpp"
#include "MlxPCIDriver.h"
#include "MlxCmd.hpp"
#include "MlxDMA.hpp"
#include "MlxGID.hpp"
#include "MlxQP.hpp"
#include "MlxCQ.hpp"
#include "MlxDriverKitCompat.h"
#include "MlxSafety.hpp"
#include "MlxP0Encoding.hpp"
#include "MlxUCIO.h"

#include <DriverKit/IOLib.h>
#include <string.h>

#include "MlxLog.hpp"
#define MLX_LOG(fmt, ...)  IOLog("MlxPCIDriver: MlxMR: " fmt "\n", ##__VA_ARGS__)
#define MLX_DBG(fmt, ...)  MLX_DBGLOG("MlxPCIDriver: MlxMR: " fmt, ##__VA_ARGS__)
/* §3: table sized from firmware max_mkey at Init (capped; see Init). The
 * 512 here is only the fallback/floor, not a hard capability. */
#define MLX_MR_TABLE_MAX   4096
/* Protection domains that can hold a host-MTT UMR set at once. */
#define MLX_UMR_PD_SLOTS   4

/* O(1) lkey/rkey → slot index (audit P0.2) — see MlxKeyIndex.hpp. */
#include "MlxKeyIndex.hpp"

struct MlxMR::State {
    MlxRoCE      *roce;
    MlxPCIDriver *core;
    struct IOLock *lock;
    MlxMRContext  *table;
    bool          *used;
    uint32_t       tableCap;
    uint8_t        variant;
    uint32_t      *lkeyBuckets;
    int32_t       *lkeySlots;
    uint32_t      *rkeyBuckets;
    int32_t       *rkeySlots;
    uint32_t       hashMask;
    uint32_t       hashShift;

    /* Serialises the shared internal UMR QP/CQ: post + poll must be atomic
     * against another large-MR registration, or a CQE is consumed by the
     * wrong caller. */
    struct IOLock *umrLock;

    /* Internal UMR machinery (host-MTT large-MR path), created lazily — one
     * set per client protection domain, because a UMR may only modify an mkey
     * in the posting QP's own PD. Four is the bench's worth of simultaneous
     * clients; a fifth large registration is refused rather than served with
     * a key the card would reject. */
    struct UmrSlot {
        bool       ready;
        uint32_t   pd;
        uint32_t   cqHandle;        /* internal CQ token */
        uint32_t   qpn;             /* internal RC QP token */
        uint32_t   paIndex;         /* PA mkey raw index (for destroy) */
        uint32_t   paLkey;          /* local DMA lkey (PA mkey, composed) */
    };
    UmrSlot        umr[MLX_UMR_PD_SLOTS];
    bool           umrGidReady;
    uint32_t       umrGidIndex;
    uint8_t        umrDmac[6];
    uint8_t        umrDgid[16];
};

MlxMR::MlxMR() : s(NULL) {}
MlxMR::~MlxMR() { Free(); }

kern_return_t
MlxMR::Init(MlxRoCE *roce)
{
    if (!roce) return kIOReturnBadArgument;
    s = new State;
    if (!s) return kIOReturnNoMemory;
    memset(s, 0, sizeof(*s));
    s->roce = roce;
    s->core = roce->GetCore();
    uint32_t fwMax = (s->core->GetHCA() && s->core->GetHCA()->Caps().maxMr) ?
                     s->core->GetHCA()->Caps().maxMr : MLX_MR_TABLE_MAX;
    s->tableCap = fwMax < MLX_MR_TABLE_MAX ? fwMax : MLX_MR_TABLE_MAX;
    if (s->tableCap < 64) s->tableCap = 64;
    uint32_t hashCap = mlxKeyIndexCap(s->tableCap);
    s->hashMask = hashCap - 1u;
    s->hashShift = mlxKeyIndexShift(hashCap);
    s->table = IONewZero(MlxMRContext, s->tableCap);
    s->used = IONewZero(bool, s->tableCap);
    s->lkeyBuckets = IONewZero(uint32_t, hashCap);
    s->lkeySlots = IONewZero(int32_t, hashCap);
    s->rkeyBuckets = IONewZero(uint32_t, hashCap);
    s->rkeySlots = IONewZero(int32_t, hashCap);
    s->lock = IOLockAlloc();
    s->umrLock = IOLockAlloc();
    if (!s->table || !s->used || !s->lkeyBuckets || !s->lkeySlots ||
        !s->rkeyBuckets || !s->rkeySlots || !s->lock || !s->umrLock) {
        if (s->table) IODelete(s->table, MlxMRContext, s->tableCap);
        if (s->used) IODelete(s->used, bool, s->tableCap);
        if (s->lkeyBuckets) IODelete(s->lkeyBuckets, uint32_t, hashCap);
        if (s->lkeySlots) IODelete(s->lkeySlots, int32_t, hashCap);
        if (s->rkeyBuckets) IODelete(s->rkeyBuckets, uint32_t, hashCap);
        if (s->rkeySlots) IODelete(s->rkeySlots, int32_t, hashCap);
        if (s->lock) IOLockFree(s->lock);
        if (s->umrLock) IOLockFree(s->umrLock);
        delete s; s = NULL;
        return kIOReturnNoMemory;
    }
    s->variant = 1;
    return kIOReturnSuccess;
}

void
MlxMR::Free()
{
    if (!s) return;
    TeardownUmrState();
    bool unverified = s->core->DmaQuarantined();
    while (!unverified) {
        uint32_t handle = 0;
        for (int i = 0; i < s->tableCap; i++) {
            if (s->used[i]) { handle = s->table[i].mrHandle; break; }
        }
        if (!handle) break;
        if (DeregMR(handle) != kIOReturnSuccess) {
            MLX_LOG("MR[%u] destroy unverified; DMA retained", handle);
            unverified = true;
            break;
        }
    }
    if (unverified) {
        for (int i = 0; i < s->tableCap; i++) {
            if (!s->used[i]) continue;
            MlxMRContext *ctx = &s->table[i];
            s->core->RetainDmaUntilReset(ctx->fMemDesc, ctx->dma.dmaCmd,
                                         0x4d520000u | (ctx->mrHandle & 0xffffu));
            ctx->fMemDesc = NULL;
            ctx->dma.memDesc = NULL;
            ctx->dma.dmaCmd = NULL;
        }
    }
    if (s->lock) { IOLockFree(s->lock); s->lock = NULL; }
    if (s->umrLock) { IOLockFree(s->umrLock); s->umrLock = NULL; }
    if (s->table) IODelete(s->table, MlxMRContext, s->tableCap);
    if (s->used) IODelete(s->used, bool, s->tableCap);
    if (s->lkeyBuckets) IODelete(s->lkeyBuckets, uint32_t, s->hashMask + 1u);
    if (s->lkeySlots) IODelete(s->lkeySlots, int32_t, s->hashMask + 1u);
    if (s->rkeyBuckets) IODelete(s->rkeyBuckets, uint32_t, s->hashMask + 1u);
    if (s->rkeySlots) IODelete(s->rkeySlots, int32_t, s->hashMask + 1u);
    delete s; s = NULL;
}

/* Internal UMR machinery for the host-MTT large-MR path. Mirrors the loopback
 * datapath self-test (MlxLoopbackDatapathTest): a PA local-DMA mkey, a loopback
 * RoCEv2 GID, an internal CQ, and an RC QP raised to RTS with itself as peer.
 * The QP never sends on the wire — UMR is a local operation — so the loopback
 * path exists only to satisfy the RTS state machine. */
/* Where the large-MR path last gave up, for QueryRuntime.
 *
 * Every stage below ends in a kern_return that several other stages also use,
 * and a DEXT's log is not readable on every machine, so the code alone cannot
 * say which step failed. The driver keeps the last one: stage in the high
 * byte, the kern_return in the rest. */
enum {
    MLX_MRSTAGE_UMR_ROCE = 1, MLX_MRSTAGE_UMR_PA_ENCODE, MLX_MRSTAGE_UMR_PA_MKEY,
    MLX_MRSTAGE_UMR_GID, MLX_MRSTAGE_UMR_CQ, MLX_MRSTAGE_UMR_QP,
    MLX_MRSTAGE_UMR_RTS, MLX_MRSTAGE_MTT_OCTWORDS, MLX_MRSTAGE_UMR_STATE,
    MLX_MRSTAGE_MTT_BUFFER, MLX_MRSTAGE_MKEY_ENCODE, MLX_MRSTAGE_MKEY_EXEC,
    MLX_MRSTAGE_UMR_POST, MLX_MRSTAGE_UMR_CQE, MLX_MRSTAGE_UMR_TIMEOUT,
    MLX_MRSTAGE_UMR_VERIFY, MLX_MRSTAGE_UMR_SLOTS,
};

void
MlxMR::NoteStage(uint32_t stage, kern_return_t kr)
{
    if (s && s->core)
        s->core->NoteMrFailure((stage << 24) | (uint32_t)(kr & 0xffffffu));
}

/* The loopback RoCEv2 GID every UMR QP points at. It carries no client state,
 * so one serves every protection domain. */
kern_return_t
MlxMR::EnsureUmrGid()
{
    if (!s) return kIOReturnNotReady;
    if (s->umrGidReady) return kIOReturnSuccess;
    if (!s->roce || !s->roce->GetGID()) return kIOReturnNotReady;
    uint8_t dmac[6] = {0x02,0x00,0x00,0x00,0x00,0x01};
    uint8_t dgid[16] = {0xfe,0x80,0,0,0,0,0,0,
                        0x02,0x00,0x00,0xff,0xfe,0x00,0x00,0x01};
    uint32_t gidIdx = s->roce->GetGID()->AllocGIDIndex();
    if (gidIdx == 0xFFFFFFFF ||
        s->roce->GetGID()->SetGID(gidIdx, dgid, dmac, MLX_ROCE_VERSION_2, 1,
                                  false, 0) != kIOReturnSuccess) {
        MLX_LOG("UMR init FAIL: GID alloc/set (idx=0x%x)", gidIdx);
        NoteStage(MLX_MRSTAGE_UMR_GID, kIOReturnNoResources);
        return kIOReturnNoResources;
    }
    s->umrGidIndex = gidIdx;
    memcpy(s->umrDmac, dmac, 6);
    memcpy(s->umrDgid, dgid, 16);
    s->umrGidReady = true;
    return kIOReturnSuccess;
}

kern_return_t
MlxMR::EnsureUmrState(uint32_t pd, int *slotOut)
{
    if (!s || !slotOut) return kIOReturnBadArgument;
    *slotOut = -1;
    int free_slot = -1;
    for (int i = 0; i < MLX_UMR_PD_SLOTS; i++) {
        if (s->umr[i].ready && s->umr[i].pd == pd) { *slotOut = i; return kIOReturnSuccess; }
        if (!s->umr[i].ready && free_slot < 0) free_slot = i;
    }
    if (free_slot < 0) {
        /* Better an honest refusal than a key the card will not accept. */
        MLX_LOG("UMR init FAIL: no slot left for pd=%u", pd);
        NoteStage(MLX_MRSTAGE_UMR_SLOTS, kIOReturnNoResources);
        return kIOReturnNoResources;
    }
    MlxRoCE *roce = s->roce;
    if (!roce) { MLX_LOG("UMR init FAIL: no roce");
        NoteStage(MLX_MRSTAGE_UMR_ROCE, kIOReturnNotReady); return kIOReturnNotReady; }
    if (!roce->GetQP()) { MLX_LOG("UMR init FAIL: no QP mgr"); return kIOReturnNotReady; }
    if (!roce->GetCQ()) { MLX_LOG("UMR init FAIL: no CQ mgr"); return kIOReturnNotReady; }
    if (!roce->GetGID()) { MLX_LOG("UMR init FAIL: no GID mgr"); return kIOReturnNotReady; }
    kern_return_t gidKr = EnsureUmrGid();
    if (gidKr != kIOReturnSuccess) return gidKr;
    uint32_t gidIdx = s->umrGidIndex;
    const uint8_t *dmac = s->umrDmac;
    const uint8_t *dgid = s->umrDgid;

    /* 1. PA (local DMA) mkey, in the client's PD: the UMR QP reads the MTT
     *    buffer through it, which is an ordinary local access. */
    uint8_t in[MLX_CREATE_MKEY_FIXED_BYTES] = {};
    uint8_t out[16] = {};
    IOLockLock(s->lock);
    uint8_t variant = s->variant++;
    if (!s->variant) s->variant = 1;
    IOLockUnlock(s->lock);
    uint32_t inputSize = 0;
    if (!mlxEncodeCreateMkeyPa(in, sizeof(in),
                               MLX_MR_ACCESS_LOCAL_WRITE |
                                   MLX_MR_ACCESS_REMOTE_READ |
                                   MLX_MR_ACCESS_REMOTE_WRITE,
                               pd, variant, &inputSize)) {
        MLX_LOG("UMR init FAIL: PA encode");
        NoteStage(MLX_MRSTAGE_UMR_PA_ENCODE, kIOReturnBadArgument);
        return kIOReturnBadArgument;
    }
    mlxSetBits(in, 0x00, 16, MLX_CMD_OP_CREATE_MKEY);
    kern_return_t kr = s->core->Exec(MLX_CMD_OP_CREATE_MKEY, in, inputSize,
                                     out, sizeof(out), 5000);
    if (kr != kIOReturnSuccess) {
        MLX_LOG("UMR init FAIL: PA mkey Exec 0x%x", kr);
        NoteStage(MLX_MRSTAGE_UMR_PA_MKEY, kr);
        return kr;
    }
    uint32_t paIndex = (uint32_t)mlxGetBits(out, 0x48, 24);
    uint32_t paLkey = mlxComposeMkey(paIndex, variant);
    MLX_LOG("UMR init: PA mkey idx=%u lkey=0x%x", paIndex, paLkey);

    /* 2. Internal CQ + RC QP, also in the client's PD. */
    struct mlx_create_cq_resp cqResp = {};
    kern_return_t cqKr = roce->CreateCQ(256, &cqResp);
    if (cqKr != kIOReturnSuccess) {
        MLX_LOG("UMR init FAIL: CreateCQ 0x%x", cqKr);
        NoteStage(MLX_MRSTAGE_UMR_CQ, cqKr);
        uint8_t din[16] = {}, dout[16] = {};
        mlxSetBits(din, 0x00, 16, MLX_CMD_OP_DESTROY_MKEY);
        mlxSetBits(din, 0x48, 24, paIndex);
        s->core->Exec(MLX_CMD_OP_DESTROY_MKEY, din, sizeof(din), dout, sizeof(dout), 5000);
        return kIOReturnNoResources;
    }
    struct mlx_create_qp_req qpReq = {};
    qpReq.pd = pd;
    qpReq.sendCq = cqResp.cqHandle;
    qpReq.recvCq = cqResp.cqHandle;
    qpReq.qpType = 0;        /* RC */
    qpReq.sqSize = 256;
    qpReq.rqSize = 256;
    struct mlx_create_qp_resp qpResp = {};
    kern_return_t qpKr = roce->CreateQP(&qpReq, &qpResp);
    if (qpKr != kIOReturnSuccess) {
        MLX_LOG("UMR init FAIL: CreateQP 0x%x", qpKr);
        NoteStage(MLX_MRSTAGE_UMR_QP, qpKr);
        roce->DestroyCQ(cqResp.cqHandle);
        uint8_t din[16] = {}, dout[16] = {};
        mlxSetBits(din, 0x00, 16, MLX_CMD_OP_DESTROY_MKEY);
        mlxSetBits(din, 0x48, 24, paIndex);
        s->core->Exec(MLX_CMD_OP_DESTROY_MKEY, din, sizeof(din), dout, sizeof(dout), 5000);
        return kIOReturnNoResources;
    }

    /* 3. RST→INIT→RTR→RTS with self as peer (same as the loopback test). */
    uint32_t psn = 0x123456;
    bool rts = true;
    struct mlx_modify_qp_req mod = {};
    mod.qpn = qpResp.qpn;
    mod.curState = MLX_QP_STATE_RST;
    mod.newState = MLX_QP_STATE_INIT;
    mod.pkeyIndex = 0;
    mod.portNum = 1;
    kern_return_t m1 = roce->ModifyQP(&mod);
    rts = m1 == kIOReturnSuccess;

    memset(&mod, 0, sizeof(mod));
    mod.qpn = qpResp.qpn;
    mod.curState = MLX_QP_STATE_INIT;
    mod.newState = MLX_QP_STATE_RTR;
    mod.destQpn = qpResp.qpn;
    mod.pathMtu = 3;
    mod.rqPsn = psn;
    mod.pkeyIndex = 0;
    mod.portNum = 1;
    memcpy(mod.ahDmac, dmac, 6);
    memcpy(mod.ahDgid, dgid, 16);
    mod.ahSgidIndex = gidIdx;
    mod.ahHopLimit = 1;
    mod.ahUdpSport = 0;
    mod.minRnrTimer = 12;
    mod.maxDestRdAtomic = 1;
    kern_return_t m2 = roce->ModifyQP(&mod);
    rts = rts && m2 == kIOReturnSuccess;

    memset(&mod, 0, sizeof(mod));
    mod.qpn = qpResp.qpn;
    mod.curState = MLX_QP_STATE_RTR;
    mod.newState = MLX_QP_STATE_RTS;
    mod.sqPsn = psn;
    mod.maxRdAtomic = 1;
    mod.ackTimeout = 14;
    mod.retryCount = 7;
    mod.rnrRetry = 7;
    kern_return_t m3 = roce->ModifyQP(&mod);
    rts = rts && m3 == kIOReturnSuccess;
    if (!rts) {
        NoteStage(MLX_MRSTAGE_UMR_RTS, kIOReturnIOError);
        MLX_LOG("UMR init FAIL: ModifyQP RST->INIT=0x%x INIT->RTR=0x%x RTR->RTS=0x%x",
                m1, m2, m3);
        roce->DestroyQP(qpResp.qpn);
        roce->DestroyCQ(cqResp.cqHandle);
        uint8_t din[16] = {}, dout[16] = {};
        mlxSetBits(din, 0x00, 16, MLX_CMD_OP_DESTROY_MKEY);
        mlxSetBits(din, 0x48, 24, paIndex);
        s->core->Exec(MLX_CMD_OP_DESTROY_MKEY, din, sizeof(din), dout, sizeof(dout), 5000);
        return kIOReturnIOError;
    }

    s->umr[free_slot].pd = pd;
    s->umr[free_slot].cqHandle = cqResp.cqHandle;
    s->umr[free_slot].qpn = qpResp.qpn;
    s->umr[free_slot].paIndex = paIndex;
    s->umr[free_slot].paLkey = paLkey;
    s->umr[free_slot].ready = true;
    *slotOut = free_slot;
    MLX_LOG("UMR state ready: pd=%u pa_lkey=0x%x qpn=%u cq=%u gid=%u",
            pd, paLkey, qpResp.qpn, cqResp.cqHandle, gidIdx);
    return kIOReturnSuccess;
}

void
MlxMR::TeardownUmrState()
{
    if (!s) return;
    bool any = s->umrGidReady;
    for (int i = 0; i < MLX_UMR_PD_SLOTS && !any; i++) any = s->umr[i].ready;
    if (!any) return;
    /* On quarantine the mappings and contexts are reclaimed by FLR/reset,
     * and any command issued now would itself refuse. The UMR QP/CQ are
     * ordinary resources in the MlxQP/MlxCQ managers and are destroyed by
     * their own Free(); only the PA mkeys (raw, tableless) and the shared GID
     * need explicit release here. */
    bool quarantined = s->core->DmaQuarantined();
    for (int i = 0; i < MLX_UMR_PD_SLOTS; i++) {
        if (!s->umr[i].ready) continue;
        s->umr[i].ready = false;
        if (!quarantined && s->umr[i].paIndex) {
            uint8_t din[16] = {}, dout[16] = {};
            mlxSetBits(din, 0x00, 16, MLX_CMD_OP_DESTROY_MKEY);
            mlxSetBits(din, 0x48, 24, s->umr[i].paIndex);
            s->core->Exec(MLX_CMD_OP_DESTROY_MKEY, din, sizeof(din), dout,
                          sizeof(dout), 5000);
        }
        s->umr[i].pd = s->umr[i].cqHandle = s->umr[i].qpn = 0;
        s->umr[i].paIndex = s->umr[i].paLkey = 0;
    }
    if (!quarantined && s->umrGidReady && s->roce && s->roce->GetGID())
        s->roce->GetGID()->DelGID(s->umrGidIndex);
    s->umrGidReady = false;
    s->umrGidIndex = 0;
}

kern_return_t
MlxMR::UmrPostAndPoll(int slot, uint32_t mkey, uint32_t accessFlags, uint32_t pd,
                      uint64_t startAddr, uint64_t totalLen,
                      uint32_t mttOctwords, uint64_t mttIova)
{
    if (!s || !s->umrLock || slot < 0 || slot >= MLX_UMR_PD_SLOTS ||
        !s->umr[slot].ready)
        return kIOReturnNotReady;
    IOLockLock(s->umrLock);
    uint64_t wrId = 0x5a5a0000ULL | (mkey & 0xffffu);
    kern_return_t kr = s->roce->GetQP()->PostUmrMtt(
        s->umr[slot].qpn, mkey, accessFlags, pd, startAddr, totalLen,
        mttOctwords, s->umr[slot].paLkey, mttIova, wrId);
    if (kr != kIOReturnSuccess) { NoteStage(MLX_MRSTAGE_UMR_POST, kr); IOLockUnlock(s->umrLock); return kr; }

    struct mlx_poll_cq_req pollReq = {};
    pollReq.cqHandle = s->umr[slot].cqHandle;
    pollReq.maxEntries = MLX_UC_MAX_POLL_WC;
    struct mlx_poll_cq_resp pollResp = {};
    for (uint32_t i = 0; i < 2000; i++) {
        if (s->roce->GetCQ()->PollCQ(&pollReq, &pollResp) == kIOReturnSuccess) {
            for (uint32_t j = 0; j < pollResp.count; j++) {
                if (pollResp.wc[j].wrId != wrId) continue;
                IOLockUnlock(s->umrLock);
                if (pollResp.wc[j].status == MLX_UC_WC_SUCCESS)
                    return kIOReturnSuccess;
                /* The CQE's own status and vendor syndrome, not just "it
                 * failed": those two values name which check inside the card
                 * refused the UMR, and they are the only thing that does. */
                NoteStage(MLX_MRSTAGE_UMR_CQE,
                          (kern_return_t)(((uint32_t)pollResp.wc[j].status << 16) |
                                          (pollResp.wc[j].vendorError & 0xffffu)));
                MLX_LOG("UMR CQE error mkey=0x%x status=%u synd=%u",
                        mkey, pollResp.wc[j].status, pollResp.wc[j].vendorError);
                return kIOReturnIOError;
            }
        }
        IOSleep(1);
    }
    IOLockUnlock(s->umrLock);
    NoteStage(MLX_MRSTAGE_UMR_TIMEOUT, kIOReturnTimeout);
    MLX_LOG("UMR completion timeout mkey=0x%x", mkey);
    return kIOReturnTimeout;
}

kern_return_t
MlxMR::RegMR(const struct mlx_reg_mr_req *req, IOMemoryDescriptor *clientMemory,
             struct mlx_reg_mr_resp *resp)
{
    if (!s || !req || !resp || !clientMemory) return kIOReturnBadArgument;
    if (!req->startAddr || !req->length ||
        req->startAddr + req->length < req->startAddr)
        return kIOReturnBadArgument;

    MlxDMAReq dmaReq;
    kern_return_t kr = s->core->GetDMA()->Pin(clientMemory, &dmaReq);
    if (kr != kIOReturnSuccess) return kr;
    dmaReq.va = req->startAddr;
    dmaReq.len = req->length;
    if ((dmaReq.iovaBase & 4095u) != (req->startAddr & 4095u)) {
        s->core->GetDMA()->Unpin(&dmaReq);
        return kIOReturnBadArgument;
    }

    /* Small MRs (<= 480 x 4 KiB = 1.875 MiB) reuse dmaReq.pageDMA from the
     * 4 KiB split in Pin. Large MRs need a contiguous IOVA and carry the
     * full PAS list inline in a large command mailbox — the mlx5 reg_create
     * populate path: one IODMACommand + one CREATE_MKEY, no chunking/UMR. */
    uint32_t pageShift = MLX_MTT_PAGE_SHIFT;
    uint32_t pageCount = dmaReq.numPages;
    uint64_t *pas      = dmaReq.pageDMA;
    uint8_t  *in       = NULL;
    uint32_t capacity  = 0;
    bool     hostMtt   = false;
    uint8_t   smallIn[MLX_CMD_MAX_SIZE] = {};
    uint8_t   out[16] = {};

    if (req->length > (uint64_t)MLX_MAX_DMA_PAGES * 4096) {
        /* Large MRs use the host-MTT + UMR shape instead of an inline PAS
         * list: the IOMMU hands out only 4 KiB-aligned IOVAs, so a 240 MiB MR
         * is 61440 MTT entries, and putting that list inline in CREATE_MKEY
         * made the firmware assert once ~5 such mkeys were live (CMDT
         * quarantine). The MTT goes to a DEXT-owned DMA buffer referenced by
         * a UMR WQE instead. */
        const uint32_t maxShift = s->core->GetHCA() &&
                                  s->core->GetHCA()->Caps().maxMttLogPageSize
                                  ? s->core->GetHCA()->Caps().maxMttLogPageSize
                                  : MLX_MTT_MAX_PAGE_SHIFT;
        /* Coarse pages for a mapping that arrives in one piece; 4 KiB for one
         * that does not. The segment picker below is correct on paper and has
         * host tests, but on hardware a registration it described came back
         * from firmware with status 4 (bad resource) while the 4 KiB path had
         * been registering 240 MiB happily, and it never produced a coarse
         * page for a real buffer anyway (every successful registration logged
         * 4 KiB). It stays available, and unused, until something explains
         * that; the ceiling it was meant to lift is not worth a driver that
         * refuses 4 MiB. */
        pageShift = dmaReq.contiguous || dmaReq.segmentCount == 1
                    ? mlxPickMttPageShift(req->startAddr, dmaReq.iovaBase, maxShift)
                    : MLX_MTT_PAGE_SHIFT;
        pageCount = (uint32_t)mlxMttPageCountShift(req->startAddr, req->length,
                                                   pageShift);
        if (!pageShift || !pageCount) {
            s->core->GetDMA()->Unpin(&dmaReq);
            return kIOReturnNoSpace;
        }
        hostMtt = true;
        pas = IONewZero(uint64_t, pageCount);
        if (!pas) {
            s->core->GetDMA()->Unpin(&dmaReq);
            return kIOReturnNoMemory;
        }
        bool built = false;
        if (dmaReq.contiguous) {
            built = mlxBuildContiguousPas(dmaReq.iovaBase, req->startAddr, req->length,
                                          pageShift, pas, pageCount, &pageCount);
        } else {
            uint32_t produced = 0;
            built = mlxBuildSegmentPasShift(dmaReq.segments, dmaReq.segmentCount,
                req->startAddr, req->length, pageShift, pas, pageCount, &produced) &&
                produced == pageCount;   /* pageShift is 12 here unless one segment covers it all */
        }
        if (!built) {
            IODelete(pas, uint64_t, pageCount);
            s->core->GetDMA()->Unpin(&dmaReq);
            return kIOReturnNoSpace;
        }
    } else {
        in       = smallIn;
        capacity = sizeof(smallIn);
    }

    uint32_t inputSize = 0;
    IOLockLock(s->lock);
    uint8_t variant = s->variant++;
    if (!s->variant) s->variant = 1; /* zero is reserved; wrap deliberately */
    IOLockUnlock(s->lock);

    /* Host-MTT bookkeeping for the ctx tail below. */
    IOBufferMemoryDescriptor *mttMem = NULL;
    IODMACommand             *mttDma = NULL;
    uint64_t                  mttIova = 0;
    uint32_t                  mttBytes = 0;
    uint64_t                  pas0 = pas ? pas[0] : 0;
    uint32_t                  mkeyIndex = 0;
    uint32_t                  composedLkey = 0;

    if (hostMtt) {
        /* The card copies translations in 64-byte units, so the MTT it is
         * handed is a whole number of them: eight 8-byte entries, four
         * octwords. Linux does the same rounding in mlx5r_umr_get_xlt_octo
         * and pads with zeroes; the padding entries sit past the mkey's
         * length and are never translated. */
        uint32_t mttOctwords = (mlxMttOctwordCount(pageCount) + 3u) & ~3u;
        if (mttOctwords > 0xffffu) { /* single UMR xlt_octowords ceiling */
            NoteStage(MLX_MRSTAGE_MTT_OCTWORDS, kIOReturnNoSpace);
            IODelete(pas, uint64_t, pageCount);
            s->core->GetDMA()->Unpin(&dmaReq);
            return kIOReturnNoSpace;
        }
        int umrSlot = -1;
        kr = EnsureUmrState(req->pd, &umrSlot);
        if (kr != kIOReturnSuccess) {
            NoteStage(MLX_MRSTAGE_UMR_STATE, kr);
            IODelete(pas, uint64_t, pageCount);
            s->core->GetDMA()->Unpin(&dmaReq);
            return kr;
        }
        mttBytes = mttOctwords * 16;
        if (mlxAllocDmaBuffer(mttBytes, 4096, kIOMemoryDirectionOut, &mttMem) !=
                kIOReturnSuccess || !mttMem) {
            IODelete(pas, uint64_t, pageCount);
            s->core->GetDMA()->Unpin(&dmaReq);
            return kIOReturnNoMemory;
        }
        uint64_t cpuAddr = 0, cpuLen = 0;
        if (mttMem->Map(0, 0, 0, 0, &cpuAddr, &cpuLen) != kIOReturnSuccess ||
            !cpuAddr) {
            mttMem->release();
            IODelete(pas, uint64_t, pageCount);
            s->core->GetDMA()->Unpin(&dmaReq);
            return kIOReturnNoMemory;
        }
        uint64_t *mtt = (uint64_t *)(uintptr_t)cpuAddr;
        /* IOBufferMemoryDescriptor::Create does not promise zeroed pages, and
         * the rounding above leaves up to seven entries past pageCount that
         * the card still reads. They must be absent, not garbage. */
        memset(mtt, 0, mttBytes);
        /* Big-endian on the wire, like every other translation this driver
         * hands the card: struct mlx5_mtt is a __be64 ptag, and the inline
         * CREATE_MKEY path reaches the same layout through mlxSetBits. A
         * host-endian store here would have described a completely different
         * set of pages on this little-endian Mac. */
        for (uint32_t i = 0; i < pageCount; i++)
            mtt[i] = OSSwapHostToBigInt64(pas[i] | 0x3u);  /* IOVA | PRESENT */
        IODelete(pas, uint64_t, pageCount);
        pas = NULL;
        IOAddressSegment segs[32];
        uint32_t segCount = 32;
        kr = mlxPrepareDma(s->core->GetPCI(), mttMem, segs, &segCount, &mttDma);
        if (kr != kIOReturnSuccess || segCount != 1 || !segs[0].address) {
            if (mttDma) mlxCompleteDma(mttDma);
            mttMem->release();
            s->core->GetDMA()->Unpin(&dmaReq);
            return kr != kIOReturnSuccess ? kr : kIOReturnNoSpace;
        }
        mttIova = segs[0].address;

        /* Born in the client's own protection domain. A UMR may only modify an
         * mkey that shares the posting QP's PD, and this card ignores
         * MLX5_MKEY_MASK_PD — a UMR that sets it completes successfully and
         * leaves the field alone, which QUERY_MKEY caught. Linux gets away
         * with one UMR QP in a dedicated PD because its hardware honours that
         * bit; here the QP has to come to the client instead, which is what
         * EnsureUmrState(req->pd) arranges. */
        uint8_t freeIn[MLX_CREATE_MKEY_FIXED_BYTES] = {};
        if (!mlxEncodeCreateMkeyFreeMtt(freeIn, sizeof(freeIn), req->startAddr,
                                        req->length,
                                        req->accessFlags & MLX_MR_ACCESS_SUPPORTED,
                                        req->pd, variant, pageShift,
                                        mttOctwords, &inputSize)) {
            mlxCompleteDma(mttDma);
            mttMem->release();
            s->core->GetDMA()->Unpin(&dmaReq);
            return kIOReturnBadArgument;
        }
        mlxSetBits(freeIn, 0x00, 16, MLX_CMD_OP_CREATE_MKEY);
        kr = s->core->Exec(MLX_CMD_OP_CREATE_MKEY, freeIn, inputSize,
                           out, sizeof(out), 5000);
        if (kr != kIOReturnSuccess) {
            mlxCompleteDma(mttDma);
            mttMem->release();
            s->core->GetDMA()->Unpin(&dmaReq);
            return kr;
        }
        mkeyIndex = (uint32_t)mlxGetBits(out, 0x48, 24);
        composedLkey = mlxComposeMkey(mkeyIndex, variant);
        /* Read the key back from the card before trusting it. A UMR that
         * completes without error still leaves open whether every field
         * landed where this driver thinks it did, and the datapath's answer to
         * one that did not is a bare LOCAL_PROT_ERR with nothing attached to
         * it. QUERY_MKEY's MKC starts at bit 0x80 of the output:
         * mlx5_ifc_query_mkey_out_bits is status, syndrome, 0x40 reserved
         * bits, then memory_key_mkey_entry. Only a disagreement is recorded —
         * a quiet line means the card's own view matches this driver's. */
        kr = UmrPostAndPoll(umrSlot, composedLkey,
                            req->accessFlags & MLX_MR_ACCESS_SUPPORTED,
                            req->pd, req->startAddr, req->length,
                            mttOctwords, mttIova);
        if (kr == kIOReturnSuccess) {
            uint8_t qin[16] = {}, qout[96] = {};
            mlxSetBits(qin, 0x00, 16, MLX_CMD_OP_QUERY_MKEY);
            mlxSetBits(qin, 0x48, 24, mkeyIndex);
            uint32_t bad = 0;
            if (s->core->Exec(MLX_CMD_OP_QUERY_MKEY, qin, sizeof(qin),
                              qout, sizeof(qout), 5000) != kIOReturnSuccess) {
                bad = 0x80;
            } else {
                const uint8_t *rb = qout + 0x80 / 8;
                if (mlxGetBits(rb, 0x01, 1)) bad |= 0x01;   /* still free */
                if (mlxGetBits(rb, 0x68, 24) != req->pd) bad |= 0x02;
                if (!mlxGetBits(rb, 0x15, 1)) bad |= 0x04;  /* local read off */
                if (mlxGetBits(rb, 0x1da, 6) != pageShift) bad |= 0x08;
                if (mlxGetBits(rb, 0x80, 64) != req->startAddr) bad |= 0x10;
                if (mlxGetBits(rb, 0xc0, 64) != req->length) bad |= 0x20;
                if (mlxGetBits(rb, 0x1a0, 32) != mttOctwords) bad |= 0x40;
                /* Both domains, so the reader never has to guess whose the
                 * reported one is: the card's in bits 8-15, the one asked for
                 * in 16-23. Bench PDs are small; a number above 255 is
                 * reported as 255 rather than aliased into the other field. */
                if (bad) {
                    uint64_t cardPd = mlxGetBits(rb, 0x68, 24);
                    uint32_t a = cardPd > 255 ? 255u : (uint32_t)cardPd;
                    uint32_t b = req->pd > 255 ? 255u : req->pd;
                    bad |= (a << 8) | (b << 16);
                }
            }
            if (bad) NoteStage(MLX_MRSTAGE_UMR_VERIFY, (kern_return_t)bad);
        }
        if (kr != kIOReturnSuccess) {
            uint8_t din[16] = {}, dout[16] = {};
            mlxSetBits(din, 0x00, 16, MLX_CMD_OP_DESTROY_MKEY);
            mlxSetBits(din, 0x48, 24, mkeyIndex);
            s->core->Exec(MLX_CMD_OP_DESTROY_MKEY, din, sizeof(din), dout, sizeof(dout), 5000);
            mlxCompleteDma(mttDma);
            mttMem->release();
            s->core->GetDMA()->Unpin(&dmaReq);
            return kr;
        }
    } else {
        if (!mlxEncodeCreateMkey(in, capacity, pas, pageCount,
                                 req->startAddr, req->length,
                                 req->accessFlags & MLX_MR_ACCESS_SUPPORTED,
                                 req->pd, variant, pageShift, &inputSize)) {
            s->core->GetDMA()->Unpin(&dmaReq);
            return kIOReturnBadArgument;
        }
        mlxSetBits(in, 0x00, 16, MLX_CMD_OP_CREATE_MKEY);
        kr = s->core->Exec(MLX_CMD_OP_CREATE_MKEY, in, inputSize,
                           out, sizeof(out), 5000);
        if (kr != kIOReturnSuccess) {
            s->core->GetDMA()->Unpin(&dmaReq);
            return kr;
        }
        mkeyIndex = (uint32_t)mlxGetBits(out, 0x48, 24);
        composedLkey = mlxComposeMkey(mkeyIndex, variant);
    }
    IOLockLock(s->lock);
    int slot = -1;
    for (int i = 0; i < s->tableCap; i++)
        if (!s->used[i]) { slot = i; break; }
    if (slot < 0) {
        IOLockUnlock(s->lock);
        uint8_t din[16] = {}, dout[16] = {};
        mlxSetBits(din, 0x00, 16, MLX_CMD_OP_DESTROY_MKEY);
        mlxSetBits(din, 0x48, 24, mkeyIndex);
        if (s->core->Exec(MLX_CMD_OP_DESTROY_MKEY, din, sizeof(din),
                         dout, sizeof(dout), 5000) != kIOReturnSuccess)
            s->core->EnterDmaQuarantine(0x4d524655u);
        if (hostMtt) {
            if (mttDma) mlxCompleteDma(mttDma);
            if (mttMem) mttMem->release();
        }
        s->core->GetDMA()->Unpin(&dmaReq);
        return kIOReturnNoMemory;
    }
    MlxMRContext *ctx = &s->table[slot];
    memset(ctx, 0, sizeof(*ctx));
    ctx->mrHandle = mkeyIndex;
    ctx->pd = req->pd;
    ctx->lkey = composedLkey;
    ctx->rkey = composedLkey;   /* lkey==rkey for mlx5 (PRM Table 9) */
    /* The MR and WQE addresses remain client virtual addresses. PAS supplies
     * the independent IOMMU translation, matching the standard verbs model. */
    ctx->startAddr = req->startAddr;
    ctx->length = req->length;
    ctx->accessFlags = req->accessFlags;
    clientMemory->retain();
    ctx->fMemDesc = clientMemory;
    ctx->dma = dmaReq;
    ctx->mttMem = mttMem;
    ctx->mttDma = mttDma;
    ctx->mttIova = mttIova;
    ctx->mttBytes = mttBytes;
    ctx->hostMtt = hostMtt;
    s->used[slot] = true;
    mlxKeyIndexInsert(s->lkeyBuckets, s->lkeySlots, s->hashMask, s->hashShift, composedLkey, slot);
    mlxKeyIndexInsert(s->rkeyBuckets, s->rkeySlots, s->hashMask, s->hashShift, composedLkey, slot);
    IOLockUnlock(s->lock);

    resp->mrHandle = mkeyIndex;
    resp->lkey = composedLkey;
    resp->rkey = composedLkey;
    resp->iova = req->startAddr;
    resp->pageShift = pageShift;
    MLX_DBG("MR[%u] registered va=0x%llx len=%llu pages=%u shift=%u pas0=0x%llx lkey=0x%x",
            mkeyIndex, req->startAddr, req->length, pageCount, pageShift,
            pas0, composedLkey);
    return kIOReturnSuccess;
}

kern_return_t
MlxMR::RegMRIndirect(const struct mlx_reg_mr_indirect_req *req,
                     struct mlx_reg_mr_resp *resp)
{
    if (!s || !req || !resp) return kIOReturnBadArgument;
    if (!req->childCount || req->childCount > MLX_UC_MAX_INDIRECT_CHILDREN ||
        !req->length)
        return kIOReturnBadArgument;

    /* Children must already be registered (a prior RegMR) — this composes
     * existing direct MRs under one new mkey, it does not pin any new
     * client memory of its own. */
    struct MlxKlmEntry klms[MLX_UC_MAX_INDIRECT_CHILDREN];
    for (uint32_t i = 0; i < req->childCount; i++) {
        MlxMRContext *child = Lookup(req->childHandles[i]);
        if (!child) return kIOReturnNotFound;
        klms[i].address   = child->startAddr;
        klms[i].byteCount = child->length;
        klms[i].mkey      = child->lkey;
    }

    uint32_t inputSize = 0;
    uint8_t in[MLX_CREATE_MKEY_FIXED_BYTES +
               MLX_UC_MAX_INDIRECT_CHILDREN * MLX_KLM_ENTRY_BYTES] = {};
    uint8_t out[16] = {};
    IOLockLock(s->lock);
    uint8_t variant = s->variant++;
    if (!s->variant) s->variant = 1; /* zero is reserved; wrap deliberately */
    IOLockUnlock(s->lock);
    if (!mlxEncodeCreateMkeyIndirect(in, sizeof(in), klms, req->childCount,
                                     req->startAddr, req->length,
                                     req->accessFlags & MLX_MR_ACCESS_SUPPORTED, req->pd, variant,
                                     &inputSize))
        return kIOReturnBadArgument;
    mlxSetBits(in, 0x00, 16, MLX_CMD_OP_CREATE_MKEY);

    kern_return_t kr = s->core->Exec(MLX_CMD_OP_CREATE_MKEY, in, inputSize,
                                     out, sizeof(out), 5000);
    if (kr != kIOReturnSuccess) return kr;

    uint32_t mkeyIndex = (uint32_t)mlxGetBits(out, 0x48, 24);
    uint32_t composedLkey = mlxComposeMkey(mkeyIndex, variant);
    IOLockLock(s->lock);
    int slot = -1;
    for (int i = 0; i < s->tableCap; i++)
        if (!s->used[i]) { slot = i; break; }
    if (slot < 0) {
        IOLockUnlock(s->lock);
        uint8_t din[16] = {}, dout[16] = {};
        mlxSetBits(din, 0x00, 16, MLX_CMD_OP_DESTROY_MKEY);
        mlxSetBits(din, 0x48, 24, mkeyIndex);
        s->core->Exec(MLX_CMD_OP_DESTROY_MKEY, din, sizeof(din),
                      dout, sizeof(dout), 5000);
        return kIOReturnNoMemory;
    }
    MlxMRContext *ctx = &s->table[slot];
    memset(ctx, 0, sizeof(*ctx));
    /* fMemDesc/dma stay zeroed: an indirect mkey pins nothing of its own,
     * it only references its children's already-pinned memory. DeregMR's
     * existing cleanup (Unpin on a zeroed MlxDMAReq, NULL-checked release
     * on fMemDesc) is already safe against exactly this shape. */
    ctx->mrHandle = mkeyIndex;
    ctx->pd = req->pd;
    ctx->lkey = composedLkey;
    ctx->rkey = composedLkey;
    ctx->startAddr = req->startAddr;
    ctx->length = req->length;
    ctx->accessFlags = req->accessFlags;
    ctx->childCount = req->childCount;
    for (uint32_t i = 0; i < req->childCount; i++)
        ctx->childHandles[i] = req->childHandles[i];
    for (uint32_t i = 0; i < req->childCount; i++) {
        MlxMRContext *child = Lookup(req->childHandles[i]);
        if (child) child->dependentCount++;
    }
    s->used[slot] = true;
    mlxKeyIndexInsert(s->lkeyBuckets, s->lkeySlots, s->hashMask, s->hashShift, composedLkey, slot);
    mlxKeyIndexInsert(s->rkeyBuckets, s->rkeySlots, s->hashMask, s->hashShift, composedLkey, slot);
    IOLockUnlock(s->lock);

    resp->mrHandle = mkeyIndex;
    resp->lkey = composedLkey;
    resp->rkey = composedLkey;
    resp->iova = req->startAddr;
    resp->pageShift = 0;   /* composed from children, no page list of its own */
    MLX_DBG("MR[%u] indirect registered children=%u va=0x%llx len=%llu lkey=0x%x",
            mkeyIndex, req->childCount, req->startAddr, req->length, composedLkey);
    return kIOReturnSuccess;
}

kern_return_t
MlxMR::DeregMR(uint32_t mrHandle)
{
    if (!s) return kIOReturnBadArgument;
    if (s->core->DmaQuarantined()) return kIOReturnNotReady;
    IOLockLock(s->lock);
    MlxMRContext *target = Lookup(mrHandle);
    if (target && target->isWindow) {
        uint32_t oldRkey = target->rkey;
        int slot = (int)(target - s->table);
        mlxKeyIndexRemove(s->rkeyBuckets, s->rkeySlots, s->hashMask, s->hashShift, oldRkey);
        s->used[slot] = false;
        memset(target, 0, sizeof(*target));
        IOLockUnlock(s->lock);
        return kIOReturnSuccess;
    }
    if (!target) { IOLockUnlock(s->lock); return kIOReturnNotFound; }
    if (target->dependentCount) {
        IOLockUnlock(s->lock);
        return kIOReturnBusy;
    }
    IOLockUnlock(s->lock);
    uint8_t in[16] = {};
    uint8_t out[16] = {};
    mlxSetBits(in, 0x00, 16, MLX_CMD_OP_DESTROY_MKEY);
    mlxSetBits(in, 0x48, 24, mrHandle);
    kern_return_t kr = s->core->Exec(MLX_CMD_OP_DESTROY_MKEY, in, sizeof(in),
                                      out, sizeof(out), 5000);
    if (kr != kIOReturnSuccess) return kr;
    IOLockLock(s->lock);
    for (int i = 0; i < s->tableCap; i++) {
        if (s->used[i] && s->table[i].mrHandle == mrHandle) {
            for (uint32_t j = 0; j < s->table[i].childCount; j++) {
                MlxMRContext *child = Lookup(s->table[i].childHandles[j]);
                if (child && child->dependentCount) child->dependentCount--;
            }
            s->core->GetDMA()->Unpin(&s->table[i].dma);
            if (s->table[i].hostMtt) {
                if (s->table[i].mttDma) mlxCompleteDma(s->table[i].mttDma);
                if (s->table[i].mttMem) s->table[i].mttMem->release();
            }
            if (s->table[i].fMemDesc) {
                s->table[i].fMemDesc->release();
                s->table[i].fMemDesc = NULL;
            }
            if (s->table[i].lkey)
                mlxKeyIndexRemove(s->lkeyBuckets, s->lkeySlots,
                                  s->hashMask, s->hashShift,
                                  s->table[i].lkey);
            mlxKeyIndexRemove(s->rkeyBuckets, s->rkeySlots,
                              s->hashMask, s->hashShift,
                              s->table[i].rkey);
            s->used[i] = false;
            memset(&s->table[i], 0, sizeof(s->table[i]));
            break;
        }
    }
    IOLockUnlock(s->lock);
    MLX_DBG("MR[%u] deregistered", mrHandle);
    return kIOReturnSuccess;
}

MlxMRContext *
MlxMR::Lookup(uint32_t mrHandle)
{
    for (int i = 0; i < s->tableCap; i++)
        if (s->used[i] && s->table[i].mrHandle == mrHandle) return &s->table[i];
    return NULL;
}

MlxMRContext *
MlxMR::LookupByRkey(uint32_t rkey)
{
    if (!s || !rkey) return NULL;
    int slot = mlxKeyIndexFind(s->rkeyBuckets, s->rkeySlots, s->hashMask, s->hashShift, rkey);
    if (slot < 0) return NULL;
    return (s->used[slot] && s->table[slot].rkey == rkey) ? &s->table[slot] : NULL;
}

MlxMRContext *
MlxMR::LookupByLkey(uint32_t lkey)
{
    if (!s || !lkey) return NULL;
    int slot = mlxKeyIndexFind(s->lkeyBuckets, s->lkeySlots, s->hashMask, s->hashShift, lkey);
    if (slot < 0) return NULL;
    return (s->used[slot] && s->table[slot].lkey == lkey) ? &s->table[slot] : NULL;
}

kern_return_t
MlxMR::AllocMW(uint32_t pd, uint32_t type, uint32_t *handle, uint32_t *rkey)
{
    if (!s || !handle || !rkey || type != 2 || !pd) return kIOReturnBadArgument;
    IOLockLock(s->lock);
    int slot = -1;
    for (int i = 0; i < s->tableCap; i++) if (!s->used[i]) { slot = i; break; }
    if (slot < 0) { IOLockUnlock(s->lock); return kIOReturnNoMemory; }
    MlxMRContext *ctx = &s->table[slot];
    memset(ctx, 0, sizeof(*ctx));
    uint8_t variant = s->variant++;
    if (!s->variant) s->variant = 1;
    uint8_t in[MLX_CMD_MAX_SIZE] = {}, out[16] = {};
    uint32_t inputSize = 0;
    if (!mlxEncodeCreateMkeyWindow(in, sizeof(in), pd, variant, &inputSize)) {
        IOLockUnlock(s->lock); return kIOReturnBadArgument;
    }
    mlxSetBits(in, 0x00, 16, MLX_CMD_OP_CREATE_MKEY);
    IOLockUnlock(s->lock);
    kern_return_t kr = s->core->Exec(MLX_CMD_OP_CREATE_MKEY, in, inputSize,
                                     out, sizeof(out), 5000);
    if (kr != kIOReturnSuccess) return kr;
    uint32_t index = (uint32_t)mlxGetBits(out, 0x48, 24);
    if (!index) return kIOReturnIOError;
    IOLockLock(s->lock);
    for (int i = 0; i < s->tableCap; i++) if (!s->used[i]) { slot = i; break; }
    if (slot < 0) { IOLockUnlock(s->lock); return kIOReturnNoMemory; }
    ctx = &s->table[slot];
    memset(ctx, 0, sizeof(*ctx));
    ctx->mrHandle = index;
    ctx->pd = pd; ctx->isWindow = true; ctx->mwType = type;
    ctx->rkey = mlxComposeMkey(index, variant);
    s->used[slot] = true;
    mlxKeyIndexInsert(s->rkeyBuckets, s->rkeySlots, s->hashMask, s->hashShift, ctx->rkey, slot);
    *handle = ctx->mrHandle; *rkey = ctx->rkey;
    IOLockUnlock(s->lock);
    return kIOReturnSuccess;
}

kern_return_t
MlxMR::DeallocMW(uint32_t handle)
{
    if (!s || !handle) return kIOReturnBadArgument;
    if (s->core->DmaQuarantined()) return kIOReturnNotReady;
    IOLockLock(s->lock);
    MlxMRContext *ctx = Lookup(handle);
    if (!ctx || !ctx->isWindow) { IOLockUnlock(s->lock); return kIOReturnNotFound; }
    uint32_t boundMr = ctx->boundMrHandle;
    uint32_t mkey = mlxMkeyIndex(ctx->rkey);
    IOLockUnlock(s->lock);
    uint8_t in[16] = {}, out[16] = {};
    mlxSetBits(in, 0x00, 16, MLX_CMD_OP_DESTROY_MKEY);
    mlxSetBits(in, 0x48, 24, mkey);
    kern_return_t kr = s->core->Exec(MLX_CMD_OP_DESTROY_MKEY, in, sizeof(in),
                                     out, sizeof(out), 5000);
    if (kr != kIOReturnSuccess) return kr;
    IOLockLock(s->lock);
    ctx = Lookup(handle);
    if (!ctx || !ctx->isWindow) { IOLockUnlock(s->lock); return kIOReturnNotFound; }
    int slot = (int)(ctx - s->table);
    uint32_t oldRkey = ctx->rkey;
    if (boundMr) {
        MlxMRContext *parent = Lookup(boundMr);
        if (parent && parent->dependentCount) parent->dependentCount--;
    }
    mlxKeyIndexRemove(s->rkeyBuckets, s->rkeySlots, s->hashMask, s->hashShift, oldRkey);
    s->used[slot] = false;
    memset(ctx, 0, sizeof(*ctx));
    IOLockUnlock(s->lock);
    return kIOReturnSuccess;
}

kern_return_t
MlxMR::BindMW(uint32_t handle, uint32_t qpn, uint32_t mrHandle,
              uint32_t bindRkey, uint32_t accessFlags, uint64_t addr,
              uint64_t length, uint32_t *rkey)
{
    if (!s || !handle || !qpn || !mrHandle || !bindRkey || !length || !rkey ||
        (accessFlags & ~MLX_MR_ACCESS_SUPPORTED)) return kIOReturnBadArgument;
    IOLockLock(s->lock);
    MlxMRContext *mw = Lookup(handle), *mr = Lookup(mrHandle);
    if (!mw || !mw->isWindow || mw->rkey != bindRkey || !mr || mr->isWindow || mw->pd != mr->pd ||
        mr->invalidated || addr < mr->startAddr ||
        length > mr->length || addr > mr->startAddr + mr->length - length ||
        !(mr->accessFlags & (1u << 4))) { /* IBV_ACCESS_MW_BIND */
        IOLockUnlock(s->lock); return kIOReturnNotPermitted;
    }
    if ((accessFlags & (MLX_MR_ACCESS_REMOTE_WRITE | MLX_MR_ACCESS_REMOTE_ATOMIC)) &&
        !(mr->accessFlags & MLX_MR_ACCESS_LOCAL_WRITE)) {
        IOLockUnlock(s->lock); return kIOReturnNotPermitted;
    }
    if (mw->boundMrHandle && mw->boundMrHandle != mrHandle) {
        MlxMRContext *old = Lookup(mw->boundMrHandle);
        if (old && old->dependentCount) old->dependentCount--;
    }
    mw->startAddr = addr; mw->length = length; mw->accessFlags = accessFlags;
    mw->invalidated = false;
    if (mw->boundMrHandle != mrHandle) mr->dependentCount++;
    mw->boundMrHandle = mrHandle; mw->boundQpn = qpn;
    uint32_t oldRkey = mw->rkey;
    mw->rkey = mlxComposeMkey(mlxMkeyIndex(mw->rkey), s->variant++);
    if (!s->variant) s->variant = 1;
    mlxKeyIndexRemove(s->rkeyBuckets, s->rkeySlots, s->hashMask, s->hashShift, oldRkey);
    mlxKeyIndexInsert(s->rkeyBuckets, s->rkeySlots, s->hashMask, s->hashShift, mw->rkey, (int)(mw - s->table));
    *rkey = mw->rkey;
    IOLockUnlock(s->lock);
    return kIOReturnSuccess;
}

kern_return_t
MlxMR::InvalidateKey(uint32_t rkey)
{
    if (!s || !rkey) return kIOReturnBadArgument;
    IOLockLock(s->lock);
    MlxMRContext *ctx = LookupByRkey(rkey);
    if (!ctx) { IOLockUnlock(s->lock); return kIOReturnNotFound; }
    ctx->invalidated = true;
    ctx->boundMrHandle = 0;
    ctx->boundQpn = 0;
    IOLockUnlock(s->lock);
    return kIOReturnSuccess;
}

bool
MlxMR::ValidateRange(uint32_t lkey, uint32_t pd, uint64_t addr,
                     uint32_t length, bool deviceWrites)
{
    if (!length || addr + length < addr) return false;
    MlxMRContext *ctx = LookupByLkey(lkey);
    if (!ctx || ctx->invalidated || ctx->pd != pd || addr < ctx->startAddr ||
        addr + length > ctx->startAddr + ctx->length)
        return false;
    /* Device writes require LOCAL_WRITE on the registered MR. */
    return !deviceWrites || (ctx->accessFlags & 1u);
}
