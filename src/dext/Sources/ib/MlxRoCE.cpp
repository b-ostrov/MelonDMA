/*
 * MlxRoCE.cpp — verbs protocol layer entry point (DriverKit port).
 *
 * Reference: Linux drivers/infiniband/hw/mlx5/main.c.
 * DriverKit port: MlxRoCE is a plain C++ object owned by MlxPCIDriver (not an
 * IOService nub — the kext published it for IORDMAFamily registration, which
 * is unavailable on macOS, notes/22-*). The DEXT exposes verbs directly
 * through MlxUserClient::ExternalMethod → MlxRoCE methods.
 *
 * MlxEventNotifier: EQ events dispatched here, then forwarded to the right
 * verbs object (CQ completion, QP error, port state).
 */
#include "MlxRoCE.hpp"
#include "MlxQP.hpp"
#include "MlxCQ.hpp"
#include "MlxSRQ.hpp"
#include "MlxMR.hpp"
#include "MlxAH.hpp"
#include "MlxGID.hpp"
#include "MlxCC.hpp"
#include "MlxPCIDriver.h"
#include "MlxFwPages.hpp"
#include "MlxHealth.hpp"
#include "MlxHCA.hpp"
#include "MlxRegs.hpp"
#include "MlxIfcHelpers.hpp"   /* mlxGetBits for EQE parsing */
#include "MlxPortRegs.hpp"     /* PTYS/PFCC decode */

#include <DriverKit/IOLib.h>
#include <string.h>
#include <time.h>          /* clock_gettime_nsec_np for link history */

#include "MlxLog.hpp"
#define MLX_LOG(fmt, ...)  IOLog("MlxRoCE: " fmt "\n", ##__VA_ARGS__)
#define MLX_DBG(fmt, ...)  MLX_DBGLOG("MlxRoCE: " fmt, ##__VA_ARGS__)

struct MlxRoCE::State {
    MlxPCIDriver  *core;
    MlxHCA        *hca;
    MlxQP         *qp;
    MlxCQ         *cq;
    MlxSRQ        *srq;
    MlxMR         *mr;
    MlxAH         *ah;
    MlxGID        *gid;
    MlxCC         *cc;
    struct IOLock *resourceLock;
    struct IOLock *eventLock;
    struct mlx_async_event eventRing[16];
    uint32_t        eventHead;
    uint32_t        eventTail;

    /* Deferred runtime page requests (processed after EQ drain,
     * not inline from the EQ callback — otherwise GIVE inside the handler
     * spawns a nested Poll and reprocessing of the same EQE). */
    struct PendingPageReq {
        uint32_t functionId;
        int32_t  numPages;
    } pageReqQueue[8];
    uint32_t        pageRequestsSeen;   /* PAGE_REQUEST EQEs decoded, ever */
    uint32_t        pageReqHead;
    uint32_t        pageReqTail;
    bool            pageDrainActive;   /* reentrancy guard for drain */
    bool            pageReqInFlight;   /* a request is being processed (for coalescing) */
    uint32_t        pageActiveFuncId;  /* function_id of the active operation */
    int             pageActiveSign;    /* +1 GIVE / -1 TAKE */
    kern_return_t   pageLastError;     /* first handler error */
    bool            pageErrorLatched;  /* error that affects health */
    bool            probingCaps;      /* internal PCAM/MCAM/QCAM bootstrap */
    /* Link history, written by the EQ handler under eventLock. */
    struct mlx_link_state_resp link;
    /* Port MTU from PMTU, as an IB MTU enum (1=256 .. 5=4096) for RoCE
     * payloads; 0 until PMTU has been read. */
    uint8_t         activeIbMtu;
    uint8_t         maxIbMtu;
    /* Temperature: what bring-up configured, and TEMP_WARN history written by
     * the EQ handler under eventLock. */
    uint32_t        tempSensorCount;
    uint32_t        tempFlags;          /* MLX_TEMP_* */
    uint64_t        tempWarnEvents;
    uint64_t        tempLastWarnNs;
    uint64_t        tempWarnSensors;
};

MlxRoCE::MlxRoCE() : s(NULL) {}
MlxRoCE::~MlxRoCE() { Free(); }

kern_return_t
MlxRoCE::Init(MlxPCIDriver *core, MlxHCA *hca)
{
    if (!core || !hca) return kIOReturnBadArgument;
    s = new State;
    if (!s) return kIOReturnNoMemory;
    memset(s, 0, sizeof(*s));
    s->core = core;
    s->hca  = hca;
    s->resourceLock = IOLockAlloc();
    s->eventLock    = IOLockAlloc();
    if (!s->resourceLock || !s->eventLock) {
        if (s->resourceLock) IOLockFree(s->resourceLock);
        if (s->eventLock) IOLockFree(s->eventLock);
        delete s; s = NULL;
        return kIOReturnNoMemory;
    }

    s->qp = new MlxQP();
    s->cq = new MlxCQ();
    s->srq = new MlxSRQ();
    s->mr = new MlxMR();
    s->ah = new MlxAH();
    s->gid = new MlxGID();
    s->cc = new MlxCC();
    kern_return_t kr = s->qp->Init(this);
    if (kr != kIOReturnSuccess) { Free(); return kr; }
    kr = s->cq->Init(this);
    if (kr != kIOReturnSuccess) { Free(); return kr; }
    kr = s->srq->Init(this);
    if (kr != kIOReturnSuccess) { Free(); return kr; }
    kr = s->mr->Init(this);
    if (kr != kIOReturnSuccess) { Free(); return kr; }
    kr = s->ah->Init(this);
    if (kr != kIOReturnSuccess) { Free(); return kr; }
    uint32_t gidTableSize = hca->Caps().roceMaxGid;
    if (gidTableSize > 256) gidTableSize = 256; /* QPC src_addr_index is 8-bit */
    if (!gidTableSize) { Free(); return kIOReturnUnsupported; }
    kr = s->gid->Init(this, core, gidTableSize);
    if (kr != kIOReturnSuccess) { Free(); return kr; }
    kr = s->cc->Init(this, core);
    if (kr != kIOReturnSuccess) { Free(); return kr; }

    /* PCAM/MCAM/QCAM are read-only capability maps. Probe once after the
     * firmware and vport are ready; an older card may reject one, so this is
     * deliberately best-effort and never blocks RDMA bring-up. */
    if (s->hca) {
        MlxHcaCaps &caps = s->hca->MutableCaps();
        struct { uint16_t id; uint8_t *dst; bool *valid; const char *name; } maps[] = {
            { 0x507f, caps.pcam, &caps.pcamValid, "PCAM" },
            { 0x907f, caps.mcam, &caps.mcamValid, "MCAM" },
            { 0x4019, caps.qcam, &caps.qcamValid, "QCAM" },
        };
        for (auto &map : maps) {
            uint8_t payload[80] = {};
            s->probingCaps = true;
            kern_return_t mapKr = AccessReg(map.id, false, 0, NULL, 0,
                                             payload, sizeof(payload));
            s->probingCaps = false;
            if (mapKr == kIOReturnSuccess) {
                memcpy(map.dst, payload, sizeof(payload));
                *map.valid = true;
                MLX_LOG("%s capability map cached", map.name);
            } else {
                MLX_LOG("%s capability map unavailable", map.name);
            }
        }
    }

    ConfigurePortMtu();
    ConfigureTemperature();

    MLX_LOG("initialized");
    return kIOReturnSuccess;
}

void
MlxRoCE::QuiesceVerbsResources()
{
    if (!s) return;
    if (s->cc) { s->cc->Free(); delete s->cc; s->cc = NULL; }
    /* Destroy consumers before the firmware objects they reference. */
    if (s->qp)  { s->qp->Free(); delete s->qp; s->qp = NULL; }
    if (s->ah)  { s->ah->Free(); delete s->ah; s->ah = NULL; }
    if (s->mr)  { s->mr->Free(); delete s->mr; s->mr = NULL; }
    if (s->srq) { s->srq->Free(); delete s->srq; s->srq = NULL; }
    if (s->cq)  { s->cq->Free(); delete s->cq; s->cq = NULL; }
    if (s->gid) { s->gid->Free(); delete s->gid; s->gid = NULL; }
}

void
MlxRoCE::Free()
{
    if (!s) return;
    if (s->core && s->core->GetEQ())
        s->core->GetEQ()->RemoveNotifier(this);
    QuiesceVerbsResources();
    if (s->resourceLock) { IOLockFree(s->resourceLock); s->resourceLock = NULL; }
    if (s->eventLock) { IOLockFree(s->eventLock); s->eventLock = NULL; }
    delete s; s = NULL;
}

/* ---- verbs forwarding ---- */
kern_return_t MlxRoCE::CreateQP(const struct mlx_create_qp_req *req, struct mlx_create_qp_resp *resp, MlxClientDoorbellBundle *bundle) { return s && s->qp && !PageHealthFailed() ? s->qp->CreateQP(req, resp, bundle) : kIOReturnNotReady; }
kern_return_t MlxRoCE::ModifyQP(const struct mlx_modify_qp_req *req) { return s && s->qp && !PageHealthFailed() ? s->qp->ModifyQP(req) : kIOReturnNotReady; }
kern_return_t MlxRoCE::DestroyQP(uint32_t qpn) { return s && s->qp ? s->qp->DestroyQP(qpn) : kIOReturnNotReady; }
kern_return_t MlxRoCE::CreateCQ(uint32_t entries, struct mlx_create_cq_resp *resp, MlxClientDoorbellBundle *bundle) { return s && s->cq && !PageHealthFailed() ? s->cq->CreateCQ(entries, resp, bundle) : kIOReturnNotReady; }
kern_return_t MlxRoCE::DestroyCQ(uint32_t cqHandle) { return s && s->cq ? s->cq->DestroyCQ(cqHandle) : kIOReturnNotReady; }
kern_return_t MlxRoCE::RegMR(const struct mlx_reg_mr_req *req,
                             IOMemoryDescriptor *clientMemory,
                             struct mlx_reg_mr_resp *resp) { return s && s->mr && !PageHealthFailed() ? s->mr->RegMR(req, clientMemory, resp) : kIOReturnNotReady; }
kern_return_t MlxRoCE::RegMRIndirect(const struct mlx_reg_mr_indirect_req *req,
                                     struct mlx_reg_mr_resp *resp) { return s && s->mr && !PageHealthFailed() ? s->mr->RegMRIndirect(req, resp) : kIOReturnNotReady; }
kern_return_t MlxRoCE::DeregMR(uint32_t mrHandle) { return s && s->mr ? s->mr->DeregMR(mrHandle) : kIOReturnNotReady; }
kern_return_t MlxRoCE::AllocMW(uint32_t pd, uint32_t type, uint32_t *handle, uint32_t *rkey) { return s && s->mr ? s->mr->AllocMW(pd, type, handle, rkey) : kIOReturnNotReady; }
kern_return_t MlxRoCE::DeallocMW(uint32_t handle) { return s && s->mr ? s->mr->DeallocMW(handle) : kIOReturnNotReady; }
kern_return_t MlxRoCE::BindMW(const struct mlx_bind_mw_req *req, struct mlx_bind_mw_resp *resp) {
    if (resp) { resp->rkey = 0; resp->stage = MLX_BIND_MW_STAGE_NONE; resp->status = kIOReturnNotReady; }
    if (!s || !s->mr || !s->qp) return kIOReturnNotReady;
    MlxMRContext *mr = s->mr->Lookup(req->mrHandle);
    if (!mr) { if (resp) { resp->stage = MLX_BIND_MW_STAGE_VALIDATE; resp->status = kIOReturnNotFound; } return kIOReturnNotFound; }
    uint32_t next = 0;
    uint32_t original = req->bindRkey;
    kern_return_t kr = s->mr->BindMW(req->mwHandle, req->qpn, req->mrHandle, req->bindRkey,
        req->accessFlags, req->addr, req->length, &next);
    if (kr != kIOReturnSuccess) { if (resp) { resp->stage = MLX_BIND_MW_STAGE_VALIDATE; resp->status = kr; } return kr; }
    kr = s->qp->PostBindMW(req->qpn, req->mwHandle, original, next, mr->lkey,
                           req->accessFlags, req->addr, req->length, req->wrId);
    if (kr != kIOReturnSuccess) { if (resp) { resp->stage = MLX_BIND_MW_STAGE_POST_UMR; resp->status = kr; } return kr; }
    resp->rkey = next; resp->stage = MLX_BIND_MW_STAGE_DOORBELL; resp->status = kIOReturnSuccess;
    return kIOReturnSuccess;
}
kern_return_t MlxRoCE::CreateAH(const struct mlx_create_ah_req *req, struct mlx_create_ah_resp *resp) { return s && s->ah && !PageHealthFailed() ? s->ah->CreateAH(req, resp) : kIOReturnNotReady; }
kern_return_t MlxRoCE::DestroyAH(uint32_t ahHandle) { return s && s->ah ? s->ah->DestroyAH(ahHandle) : kIOReturnNotReady; }
kern_return_t MlxRoCE::PostSendInline(const struct mlx_post_send_inline_req *req) { return s && s->qp && !PageHealthFailed() ? s->qp->PostSendInline(req) : kIOReturnNotReady; }
kern_return_t MlxRoCE::PostSendAtomic(const struct mlx_post_send_atomic_req *req) { return s && s->qp && !PageHealthFailed() ? s->qp->PostSendAtomic(req) : kIOReturnNotReady; }
kern_return_t MlxRoCE::QueryGidTable(const struct mlx_query_gid_table_req *req, struct mlx_query_gid_table_resp *resp) { return s && s->gid ? s->gid->QueryAll(req, resp) : kIOReturnNotReady; }
kern_return_t MlxRoCE::ArmCQ(const struct mlx_arm_cq_req *req) { return s && s->cq && req ? s->cq->ArmCQ(req->cqHandle, req->solicitedOnly) : kIOReturnNotReady; }
kern_return_t MlxRoCE::ModifyCqModeration(const struct mlx_modify_cq_moderation_req *req) { return s && s->cq && req ? s->cq->ModifyModeration(req->cqHandle, req->cqPeriod, req->cqMaxCount) : kIOReturnNotReady; }

kern_return_t
MlxRoCE::QueryDevice(struct mlx_query_device_resp *resp)
{
    if (!s || !resp) return kIOReturnBadArgument;
    memset(resp, 0, sizeof(*resp));
    if (s->hca) {
        const MlxHcaCaps &c = s->hca->Caps();
        resp->fwVersion = c.fwRev;
        resp->deviceId = s->hca->Vendor().deviceId;
        resp->numPorts = c.numPorts;
        resp->maxQp = c.maxQp;
        resp->maxCq = c.maxCq;
        resp->maxMr = c.maxMr;
        resp->roceVersions = c.roceVersions;
        resp->maxGid = c.roceMaxGid;
        resp->maxMsgSize = c.logMaxMsg && c.logMaxMsg < 32
                         ? (1u << c.logMaxMsg) : 0;
        resp->maxInlineData = MLX_UC_MAX_INLINE_DATA;
        /* Honest requester/responder atomic depths. The mlx5 general caps
         * log_max_ra_req_qp/log_max_ra_res_qp would raise these once their
         * bit offsets are verified on hardware — until then the QP encoder
         * already bounds them (<=128, power of two). */
        resp->maxQpRdAtomic = 4;
        resp->maxQpInitRdAtomic = 4;
        /* Identity, read from the nic_vport_context at bring-up. Zero means
         * firmware supplied none, which is an answer rather than a gap. */
        resp->nodeGuid = s->core->NodeGuid();
        resp->portGuid = s->core->PortGuid();
        resp->sysImageGuid = s->core->SysImageGuid();
    }
    return kIOReturnSuccess;
}

/* ACCESS_REG (0x805): one firmware register in or out.
 * Command layout is header + payload on both sides: opcode/op_mod/register_id/
 * argument occupy the first 16 bytes, the register itself follows. op_mod is
 * the firmware's own encoding, 0 = write and 1 = read. */
kern_return_t
MlxRoCE::AccessReg(uint16_t registerId, bool write, uint32_t argument,
                   const void *dataIn, uint32_t dataInSize,
                   void *dataOut, uint32_t dataOutSize)
{
    if (!s || !s->core) return kIOReturnNotAttached;
    const MlxHcaCaps &caps = s->hca->Caps();
    const bool known = registerId == MLX_REG_ID_PMTU ||
                       registerId == MLX_REG_ID_MTCAP ||
                       registerId == MLX_REG_ID_MTMP ||
                       registerId == MLX_REG_ID_PPCNT ||
                       registerId == MLX_REG_ID_MPEIN ||
                       registerId == 0x9051 || /* MPCNT */
                       registerId == MLX_REG_ID_PTYS ||
                       registerId == MLX_REG_ID_PAOS ||
                       registerId == MLX_REG_ID_PFCC ||
                       registerId == 0x507f || registerId == 0x907f ||
                       registerId == 0x4019;
    const bool advertised = (registerId == 0x507f && caps.pcamValid) ||
                            (registerId == 0x907f && caps.mcamValid) ||
                            (registerId == 0x4019 && caps.qcamValid);
    if (!known) return kIOReturnUnsupported;
    if (!s->probingCaps &&
        (registerId == 0x507f || registerId == 0x907f || registerId == 0x4019) &&
        !advertised) return kIOReturnUnsupported;
    if (dataInSize > MLX_UC_ACCESS_REG_MAX_DATA ||
        dataOutSize > MLX_UC_ACCESS_REG_MAX_DATA) return kIOReturnBadArgument;
    if ((dataInSize && !dataIn) || (dataOutSize && !dataOut)) return kIOReturnBadArgument;

    const uint32_t inSize  = 16 + dataInSize;
    const uint32_t outSize = 16 + dataOutSize;
    uint8_t *in  = (uint8_t *)IOMallocZero(inSize);
    uint8_t *out = (uint8_t *)IOMallocZero(outSize);
    if (!in || !out) {
        if (in)  IOFree(in, inSize);
        if (out) IOFree(out, outSize);
        return kIOReturnNoMemory;
    }
    mlxSetBits(in, 0x00, 16, MLX_CMD_OP_ACCESS_REG);
    mlxSetBits(in, 0x30, 16, write ? 0 : 1);
    mlxSetBits(in, 0x50, 16, registerId);
    mlxSetBits(in, 0x60, 32, argument);
    if (dataInSize) memcpy(in + 16, dataIn, dataInSize);

    kern_return_t kr = s->core->Exec(MLX_CMD_OP_ACCESS_REG, in, inSize,
                                     out, outSize, 5000);
    if (kr == kIOReturnSuccess && dataOutSize)
        memcpy(dataOut, out + 16, dataOutSize);
    else if (kr != kIOReturnSuccess)
        MLX_LOG("ACCESS_REG 0x%x failed: 0x%x", registerId, kr);
    IOFree(in, inSize);
    IOFree(out, outSize);
    return kr;
}

/* ---- port MTU ----
 *
 * Nothing used to program the port MTU. Firmware comes out of reset with
 * PMTU admin = oper = 1522 (1500 plus 22 bytes of Ethernet header, VLAN tag
 * and FCS), while QueryPort said 4096. A RoCE frame carrying more than 1024
 * bytes does not fit in 1522, so every QP at path MTU 2048 or 4096 sent
 * nothing at all and failed with RETRY_EXC some 15 s later. MTU 4096 had
 * worked earlier only because a previous owner of the card left a larger
 * PMTU behind. */

/* Hardware MTU to aim for: a 9000-byte Ethernet MTU, which is what the
 * Spark's mac-rdma-bond runs, plus the 22 bytes mlx5e adds (MLX5E_SW2HW_MTU).
 * It is the frame size the peer has to accept too, so it is not raised to the
 * card's 10000 maximum. */
#define MLX_PORT_HW_MTU_TARGET 9022u
#define MLX_PORT_HW_MTU_OVERHEAD 22u

/* Largest IB MTU whose RoCE frame fits a port of `hwMtu`, as Linux's
 * iboe_get_mtu works it out: the software MTU less GRH 40, UDP 8, BTH 12,
 * XRC 4, AtomicETH 28 and ICRC 4 (include/rdma/ib_pack.h). */
static uint8_t
mlxRoceIbMtu(uint32_t hwMtu)
{
    if (hwMtu <= MLX_PORT_HW_MTU_OVERHEAD + 96u) return 0;
    const uint32_t payload = hwMtu - MLX_PORT_HW_MTU_OVERHEAD - 96u;
    return payload >= 4096 ? 5 : payload >= 2048 ? 4 : payload >= 1024 ? 3 :
           payload >= 512 ? 2 : payload >= 256 ? 1 : 0;
}

/* PMTU (0x5003): local_port@0x08, max_mtu@0x20, admin_mtu@0x40,
 * oper_mtu@0x60, 16 bits each (Spark mlx5_ifc_pmtu_reg_bits). */
kern_return_t
MlxRoCE::ReadPortMtu(uint16_t *maxMtu, uint16_t *adminMtu, uint16_t *operMtu)
{
    uint8_t reg[16] = {};
    mlxSetBits(reg, 0x08, 8, 1);
    kern_return_t kr = AccessReg(MLX_REG_ID_PMTU, false, 0, reg, sizeof(reg),
                                 reg, sizeof(reg));
    if (kr != kIOReturnSuccess) return kr;
    if (maxMtu) *maxMtu = (uint16_t)mlxGetBits(reg, 0x20, 16);
    if (adminMtu) *adminMtu = (uint16_t)mlxGetBits(reg, 0x40, 16);
    if (operMtu) *operMtu = (uint16_t)mlxGetBits(reg, 0x60, 16);
    return kIOReturnSuccess;
}

/* PAOS (0x5006): local_port@0x08, admin_status@0x14 (1 up, 2 down),
 * ase@0x20 so firmware applies the admin status (Spark mlx5_ifc_paos_reg_bits,
 * mlx5_set_port_admin_status). */
kern_return_t
MlxRoCE::SetPortAdminStatus(bool up)
{
    uint8_t reg[16] = {};
    mlxSetBits(reg, 0x08, 8, 1);
    mlxSetBits(reg, 0x14, 4, up ? 1 : 2);
    mlxSetBits(reg, 0x20, 1, 1);
    return AccessReg(MLX_REG_ID_PAOS, true, 0, reg, sizeof(reg), reg, sizeof(reg));
}

void
MlxRoCE::RefreshPortMtu(uint16_t maxMtu, uint16_t operMtu)
{
    uint8_t maxIb = mlxRoceIbMtu(maxMtu);
    __atomic_store_n(&s->maxIbMtu, maxIb ? maxIb : (uint8_t)5, __ATOMIC_RELAXED);
    __atomic_store_n(&s->activeIbMtu, mlxRoceIbMtu(operMtu), __ATOMIC_RELAXED);
}

/* Bring PMTU to MLX_PORT_HW_MTU_TARGET. Firmware normally applies a new
 * admin MTU at once; when oper_mtu stays behind, the port is cycled down and
 * up, which is how mlx5e has firmware pick it up on an open port. Runs at
 * bring-up, before any client exists, so the link flap costs no traffic.
 * A refusal is logged and bring-up goes on: the port then works at whatever
 * MTU it has, and QueryPort reports that one rather than 4096. */
void
MlxRoCE::ConfigurePortMtu()
{
    uint16_t maxMtu = 0, adminMtu = 0, operMtu = 0;
    if (ReadPortMtu(&maxMtu, &adminMtu, &operMtu) != kIOReturnSuccess) {
        MLX_LOG("PMTU unreadable; port MTU left as firmware has it");
        return;
    }
    uint16_t target = MLX_PORT_HW_MTU_TARGET;
    if (maxMtu && target > maxMtu) target = maxMtu;
    if (operMtu >= target && adminMtu >= target) {
        RefreshPortMtu(maxMtu, operMtu);
        MLX_LOG("PMTU max=%u admin=%u oper=%u: already at target, RoCE MTU %u",
                maxMtu, adminMtu, operMtu, 128u << s->activeIbMtu);
        return;
    }

    uint8_t reg[16] = {};
    mlxSetBits(reg, 0x08, 8, 1);
    mlxSetBits(reg, 0x40, 16, target);
    kern_return_t kr = AccessReg(MLX_REG_ID_PMTU, true, 0, reg, sizeof(reg),
                                 reg, sizeof(reg));
    if (kr != kIOReturnSuccess) {
        RefreshPortMtu(maxMtu, operMtu);
        MLX_LOG("PMTU write of %u refused (0x%x); staying at oper=%u, RoCE MTU %u",
                target, kr, operMtu, s->activeIbMtu ? 128u << s->activeIbMtu : 0u);
        return;
    }
    const uint16_t before = operMtu;
    (void)ReadPortMtu(&maxMtu, &adminMtu, &operMtu);
    bool cycled = false;
    if (operMtu != adminMtu) {
        MLX_LOG("PMTU admin=%u but oper=%u: cycling the port", adminMtu, operMtu);
        cycled = true;
        if (SetPortAdminStatus(false) == kIOReturnSuccess) {
            IOSleep(100);
            (void)SetPortAdminStatus(true);
        }
        for (int waited = 0; waited < 5000; waited += 50) {
            if (ReadPortMtu(&maxMtu, &adminMtu, &operMtu) == kIOReturnSuccess &&
                operMtu == adminMtu)
                break;
            IOSleep(50);
        }
    }
    RefreshPortMtu(maxMtu, operMtu);
    MLX_LOG("PMTU oper %u -> %u (admin %u, max %u%s): RoCE MTU %u",
            before, operMtu, adminMtu, maxMtu, cycled ? ", port cycled" : "",
            s->activeIbMtu ? 128u << s->activeIbMtu : 0u);
}

/* ---- temperature ----
 *
 * MTCAP (0x9009): sensor_count = low 7 bits of dword 0, sensor_map at byte 8.
 * MTMP (0x900A): sensor_index = low 12 bits of dword 0, temperature (s16) at
 * byte 6, mte@0x40 mtr@0x41 + max_temperature at byte 10, tee@0x60 (2 bits:
 * 1 = events) + temp_threshold_hi at byte 14, temp_threshold_lo at byte 18,
 * sensor_name at bytes 24..31 (Spark mlx5_ifc). Units are 0.125 C, as mlx5
 * hwmon converts them. On this ConnectX-4 Lx MTCAP lists one sensor, the ASIC;
 * a passive DAC module has no sensor at all. */
static int32_t
mlxTempMilliC(const uint8_t *reg, uint32_t byteOffset)
{
    return (int32_t)(int16_t)mlxGetBits(reg, byteOffset * 8, 16) * 125;
}

/* Turn on max tracking (and reset it) and ask for TEMP_WARN events, keeping
 * firmware's own thresholds. Read-modify-write, as mlx5 hwmon does: a write
 * carries the threshold fields too. A refusal is logged and leaves the sensor
 * readable as it was. */
void
MlxRoCE::ConfigureTemperature()
{
    uint8_t cap[16] = {};
    if (AccessReg(MLX_REG_ID_MTCAP, false, 0, cap, sizeof(cap), cap, sizeof(cap)) ==
        kIOReturnSuccess)
        s->tempSensorCount = (uint32_t)mlxGetBits(cap, 0x19, 7);
    uint8_t reg[32] = {};
    if (AccessReg(MLX_REG_ID_MTMP, false, 0, reg, sizeof(reg), reg, sizeof(reg)) !=
        kIOReturnSuccess) {
        MLX_LOG("MTMP unreadable; temperature not reported");
        return;
    }
    mlxSetBits(reg, 0x40, 1, 1);   /* mte: track the maximum */
    mlxSetBits(reg, 0x41, 1, 1);   /* mtr: and start it from now */
    mlxSetBits(reg, 0x60, 2, 1);   /* tee: generate TEMP_WARN events */
    uint8_t ack[32] = {};
    const bool wrote = AccessReg(MLX_REG_ID_MTMP, true, 0, reg, sizeof(reg),
                                 ack, sizeof(ack)) == kIOReturnSuccess;
    uint8_t now[32] = {};
    if (AccessReg(MLX_REG_ID_MTMP, false, 0, now, sizeof(now), now, sizeof(now)) !=
        kIOReturnSuccess)
        memcpy(now, reg, sizeof(now));
    uint32_t flags = 0;
    if (mlxGetBits(now, 0x40, 1)) flags |= MLX_TEMP_MAX_TRACKING;
    if (mlxGetBits(now, 0x60, 2) == 1) flags |= MLX_TEMP_EVENTS_ON;
    if (s->hca && s->hca->Caps().tempWarnEvent) flags |= MLX_TEMP_EVENT_SUBSCRIBED;
    s->tempFlags = flags;
    const int32_t t = mlxTempMilliC(now, 6), hi = mlxTempMilliC(now, 14),
                  lo = mlxTempMilliC(now, 18);
    MLX_LOG("temperature: ASIC %d.%d C, %u sensor(s), firmware thresholds %d/%d C, "
            "max tracking %s, TEMP_WARN %s%s", t / 1000, (t % 1000) / 100,
            s->tempSensorCount, lo / 1000, hi / 1000,
            (flags & MLX_TEMP_MAX_TRACKING) ? "on" : "off",
            (flags & MLX_TEMP_EVENTS_ON) ? "requested" : "off",
            (flags & MLX_TEMP_EVENT_SUBSCRIBED) ? " and subscribed" :
                                                  " (not advertised by the caps)");
    if (!wrote) MLX_LOG("MTMP write refused; sensor left as firmware set it");
}

kern_return_t
MlxRoCE::QueryTemperature(struct mlx_temperature_resp *resp)
{
    if (!resp) return kIOReturnBadArgument;
    if (!s || !s->eventLock) return kIOReturnNotReady;
    uint8_t reg[32] = {};
    kern_return_t kr = AccessReg(MLX_REG_ID_MTMP, false, 0, reg, sizeof(reg),
                                 reg, sizeof(reg));
    if (kr != kIOReturnSuccess) return kr;
    memset(resp, 0, sizeof(*resp));
    resp->sensorCount = s->tempSensorCount;
    resp->flags = s->tempFlags;
    resp->tempMilliC = mlxTempMilliC(reg, 6);
    resp->maxMilliC = mlxTempMilliC(reg, 10);
    resp->thresholdHiMilliC = mlxTempMilliC(reg, 14);
    resp->thresholdLoMilliC = mlxTempMilliC(reg, 18);
    for (int i = 0; i < 8; i++) {
        const char ch = (char)reg[24 + i];
        resp->name[i] = (ch >= 32 && ch < 127) ? ch : 0;
    }
    IOLockLock(s->eventLock);
    resp->warnEvents = s->tempWarnEvents;
    resp->lastWarnNs = s->tempLastWarnNs;
    resp->warnSensors = s->tempWarnSensors;
    IOLockUnlock(s->eventLock);
    return kIOReturnSuccess;
}

uint8_t
MlxRoCE::ActiveRoceMtu() const
{
    return s ? __atomic_load_n(&s->activeIbMtu, __ATOMIC_RELAXED) : 0;
}

/* PPCNT (0x5008) payload: swid[8] local_port[8] pnat[2] rsvd[8] grp[6],
 * then clr[1] rsvd[28] prio_tc[3], then a 256-byte counter set at byte 8.
 * Every counter in the sets used here is a 64-bit big-endian pair. */
static uint64_t
mlxPpcntCounter(const uint8_t *payload, uint32_t counterByte)
{
    return mlxGetBits(payload, (8 + counterByte) * 8, 64);
}

kern_return_t
MlxRoCE::PortStats(struct mlx_port_stats_resp *resp)
{
    if (!s || !resp) return kIOReturnBadArgument;
    memset(resp, 0, sizeof(*resp));
    resp->portNum = 1;

    uint8_t payload[264] = {};
    auto readGroup = [&](uint8_t group) -> kern_return_t {
        memset(payload, 0, sizeof(payload));
        mlxSetBits(payload, 0x08, 8, 1);        /* local_port */
        mlxSetBits(payload, 0x1a, 6, group);    /* grp */
        return AccessReg(MLX_REG_ID_PPCNT, false, 0, payload, sizeof(payload),
                         payload, sizeof(payload));
    };

    kern_return_t kr = readGroup(0);            /* IEEE 802.3 */
    if (kr != kIOReturnSuccess) return kr;
    resp->txPkts   = mlxPpcntCounter(payload, 0x00);
    resp->rxPkts   = mlxPpcntCounter(payload, 0x08);
    resp->rxErrors = mlxPpcntCounter(payload, 0x10) +   /* FCS errors */
                     mlxPpcntCounter(payload, 0x18) +   /* alignment */
                     mlxPpcntCounter(payload, 0x60);    /* frame too long */
    resp->txBytes  = mlxPpcntCounter(payload, 0x20);
    resp->rxBytes  = mlxPpcntCounter(payload, 0x28);
    resp->rxPause  = mlxPpcntCounter(payload, 0x88);
    resp->txPause  = mlxPpcntCounter(payload, 0x90);

    kr = readGroup(1);                          /* RFC 2863 */
    if (kr == kIOReturnSuccess) {
        resp->rxDrop   = mlxPpcntCounter(payload, 0x10);
        resp->txDrop   = mlxPpcntCounter(payload, 0x38);
        resp->txErrors = mlxPpcntCounter(payload, 0x40);
    }

    /* Link state and speed, same source as QueryPort. */
    uint8_t in[16] = {}, out[16] = {};
    mlxSetBits(in, 0x00, 16, MLX_CMD_OP_QUERY_VPORT_STATE);
    if (s->core->Exec(MLX_CMD_OP_QUERY_VPORT_STATE, in, sizeof(in),
                      out, sizeof(out), 5000) == kIOReturnSuccess) {
        resp->linkState = (uint8_t)(mlxGetBits(out, 0x7c, 4) ? 1 : 0);
        resp->linkSpeed = (uint32_t)mlxGetBits(out, 0x60, 16);
    }
    return kIOReturnSuccess;
}

kern_return_t
MlxRoCE::QueryPort(struct mlx_query_port_resp *resp)
{
    if (!s || !resp) return kIOReturnBadArgument;
    memset(resp, 0, sizeof(*resp));
    resp->portNum = 1;
    resp->linkLayer = MLX_LINK_LAYER_ETHERNET;
    resp->gidType = (s->hca && (s->hca->Caps().roceVersions & 0x2)) ? 2 : 0;
    resp->gidTblLen = s->gid ? (uint16_t)s->gid->TableSize() : 0;
    resp->pkeyTblLen = 1;

    /* QUERY_VPORT_STATE (0x750): real port state (0=DOWN 1=UP).
     * out: max_tx_speed@0x60, admin_state@0x78 (4b), state@0x7c (4b). */
    uint8_t in[16] = {};
    uint8_t out[16] = {};
    mlxSetBits(in, 0x00, 16, MLX_CMD_OP_QUERY_VPORT_STATE);
    mlxSetBits(in, 0x40, 1, 0);            /* other_vport = 0 */
    mlxSetBits(in, 0x50, 16, 0);           /* vport_number = 0 */
    kern_return_t kr = s->core->Exec(MLX_CMD_OP_QUERY_VPORT_STATE, in, sizeof(in),
                                     out, sizeof(out), 5000);
    if (kr != kIOReturnSuccess) {
        MLX_LOG("QUERY_VPORT_STATE failed: 0x%x", kr);
        return kr;
    }
    uint8_t state = (uint8_t)mlxGetBits(out, 0x7c, 4);
    uint8_t admin = (uint8_t)mlxGetBits(out, 0x78, 4);
    uint32_t speed = (uint32_t)mlxGetBits(out, 0x60, 16);
    resp->portState = (state == 1) ? 1 : 0;
    /* max_tx_speed in QUERY_VPORT_STATE is in units of 100 Mbps, not Gb/s.
     * The raw value here is 320, i.e. 32 Gbit/s, which matches the Gen3 x4
     * tunnel ceiling of 31.5 exactly; the old `* 1000` reported 320 Gbit/s. */
    resp->activeSpeed = speed * 100;       /* 100 Mbps units → Mbps */
    /* RoCE MTUs from PMTU, re-read here because it is one command and the
     * answer then cannot go stale. Firmware without a readable PMTU keeps the
     * old claim of 4096 and an active MTU of 0, which clients read as
     * "unknown". */
    resp->maxMtu = 5;
    uint16_t maxHw = 0, operHw = 0;
    if (ReadPortMtu(&maxHw, NULL, &operHw) == kIOReturnSuccess) {
        RefreshPortMtu(maxHw, operHw);
        resp->maxMtu = s->maxIbMtu;
        resp->activeMtu = s->activeIbMtu;
    }
    uint8_t  ptys[64] = {};
    /* local_port=1, proto_mask=MLX_PTYS_EN(4): the Ethernet protocol view.
     * proto_mask=MLX_PTYS_IB(1) returns the IB fields and zeroes eth. */
    mlxSetBits(ptys, 0x00, 32, 0x00010004u);
    if (AccessReg(0x5004, false, 0x100, ptys, sizeof(ptys),
                  ptys, sizeof(ptys)) == kIOReturnSuccess) {
        resp->linkSpeedMbps = mlxPtysSpeedMbps(
            (uint32_t)mlxGetBits(ptys, MLX_PTYS_ETH_PROTO_OPER, 32));
    }
    uint8_t pfcc[32] = {};
    mlxSetBits(pfcc, 0x08, 8, 1); /* local_port */
    if (AccessReg(0x5007, false, 0, pfcc, sizeof(pfcc),
                  pfcc, sizeof(pfcc)) == kIOReturnSuccess) {
        resp->pauseTx = (uint8_t)mlxGetBits(pfcc, MLX_PFCC_PPTX, 1);
        resp->pauseRx = (uint8_t)mlxGetBits(pfcc, MLX_PFCC_PPRX, 1);
        resp->pfcTxMask = (uint8_t)mlxGetBits(pfcc, MLX_PFCC_PFCTX, 8);
        resp->pfcRxMask = (uint8_t)mlxGetBits(pfcc, MLX_PFCC_PFCRX, 8);
        resp->pfcPrioMask = (uint8_t)(
            mlxGetBits(pfcc, MLX_PFCC_PRIO_MASK_TX, 8) |
            mlxGetBits(pfcc, MLX_PFCC_PRIO_MASK_RX, 8));
    }
    return kIOReturnSuccess;
}

/* ---- async event ring ---- */
kern_return_t
MlxRoCE::GetAsyncEvent(struct mlx_async_event *event)
{
    if (!s || !event) return kIOReturnBadArgument;
    IOLockLock(s->eventLock);
    if (s->eventHead == s->eventTail) { IOLockUnlock(s->eventLock); return kIOReturnNoResources; }
    *event = s->eventRing[s->eventTail];
    s->eventTail = (s->eventTail + 1) % 16;
    IOLockUnlock(s->eventLock);
    return kIOReturnSuccess;
}

kern_return_t
MlxRoCE::GetAsyncEventMatching(struct mlx_async_event *event,
                               MlxAsyncEventMatcher matcher,
                               void *matcherContext)
{
    if (!s || !event || !matcher) return kIOReturnBadArgument;
    IOLockLock(s->eventLock);
    /* The ring is device-wide because the hardware has one async EQ.  Scan
     * instead of blindly popping its head: otherwise client B can consume
     * client A's QP/CQ event, fail the token check later and silently lose it. */
    uint32_t pos = s->eventTail;
    while (pos != s->eventHead) {
        if (!matcher(matcherContext, &s->eventRing[pos])) {
            pos = (pos + 1) % 16;
            continue;
        }
        *event = s->eventRing[pos];
        /* Remove the matching element while retaining FIFO order for every
         * other client.  The ring holds at most 15 items, so this bounded
         * shift is preferable to exposing a second untrusted queue. */
        uint32_t cur = pos;
        uint32_t next = (cur + 1) % 16;
        while (next != s->eventHead) {
            s->eventRing[cur] = s->eventRing[next];
            cur = next;
            next = (next + 1) % 16;
        }
        s->eventHead = (s->eventHead + 15) % 16;
        IOLockUnlock(s->eventLock);
        return kIOReturnSuccess;
    }
    IOLockUnlock(s->eventLock);
    return kIOReturnNoResources;
}

void
MlxRoCE::QueueAsyncEvent(uint32_t eventType, uint32_t elementType, uint32_t elementHandle)
{
    IOLockLock(s->eventLock);
    uint32_t next = (s->eventHead + 1) % 16;
    if (next != s->eventTail) {
        s->eventRing[s->eventHead].eventType = eventType;
        s->eventRing[s->eventHead].elementType = elementType;
        s->eventRing[s->eventHead].elementHandle = elementHandle;
        s->eventHead = next;
    }
    IOLockUnlock(s->eventLock);
}

kern_return_t
MlxRoCE::QueryLinkState(struct mlx_link_state_resp *resp) const
{
    if (!resp) return kIOReturnBadArgument;
    if (!s || !s->eventLock) return kIOReturnNotReady;
    IOLockLock(s->eventLock);
    *resp = s->link;
    IOLockUnlock(s->eventLock);
    if (!resp->port) resp->port = 1;
    return kIOReturnSuccess;
}

uint32_t
MlxRoCE::PageRequestsSeen() const
{
    return s ? __atomic_load_n(&s->pageRequestsSeen, __ATOMIC_RELAXED) : 0;
}

kern_return_t
MlxRoCE::DrainPendingPageRequests()
{
    if (!s || !s->core->GetPages()) return kIOReturnNotReady;
    IOLockLock(s->eventLock);
    if (s->pageDrainActive) {
        IOLockUnlock(s->eventLock);
        return kIOReturnSuccess;   /* nested drain */
    }
    s->pageDrainActive = true;
    s->pageLastError = 0;
    IOLockUnlock(s->eventLock);
    while (true) {
        IOLockLock(s->eventLock);
        if (s->pageReqTail == s->pageReqHead) {
            s->pageDrainActive = false;
            kern_return_t result = s->pageLastError;
            if (result == kIOReturnSuccess && s->pageErrorLatched)
                result = kIOReturnIOError;
            IOLockUnlock(s->eventLock);
            return result;
        }
        uint32_t funcId   = s->pageReqQueue[s->pageReqTail].functionId;
        int32_t  numPages = s->pageReqQueue[s->pageReqTail].numPages;
        s->pageReqTail = (s->pageReqTail + 1) % 8;

        /* Mark the active operation (for coalescing when an EQE arrives). */
        s->pageReqInFlight = true;
        s->pageActiveFuncId = funcId;
        s->pageActiveSign = (numPages >= 0) ? 1 : -1;
        IOLockUnlock(s->eventLock);
        kern_return_t kr = s->core->GetPages()->HandleRuntimePageRequest(funcId, numPages);
        IOLockLock(s->eventLock);
        s->pageReqInFlight = false;
        s->pageActiveFuncId = 0;
        s->pageActiveSign = 0;
        if (kr != kIOReturnSuccess && !s->pageLastError) {
            s->pageLastError = kr;
            s->pageErrorLatched = true;
            MLX_LOG("PAGE_REQUEST: handler error func=%u n=%d -> 0x%x — latched",
                    funcId, numPages, kr);
        }
        IOLockUnlock(s->eventLock);
    }
}

bool
MlxRoCE::PageHealthFailed() const
{
    if (!s) return true;
    IOLockLock(s->eventLock);
    bool failed = s->pageErrorLatched;
    IOLockUnlock(s->eventLock);
    MlxFwPages *pages = s->core ? s->core->GetPages() : NULL;
    return failed || (pages && (pages->GetAmbiguousOwned() != 0 ||
                                !pages->ValidateAccounting()));
}

/* ---- EQ event dispatch ---- */
void
MlxRoCE::HandleEvent(uint32_t type, void *eqe)
{
    /* mlx5_ifc_eqe_bits: event_type@byte1, event_sub_type@byte3,
     * event_data@bit 0x100 (byte 32), owner@byte63 bit0. Event payload:
     *   completion (comp_event):  cq_number@0x1c8 (24b)
     *   page request (pages_req): function_id@0x110 (16b), num_pages@0x120 (32b)
     *   port state change:        port_num@0x140 (4b) */
    const uint8_t *e = (const uint8_t *)eqe;
    if (!e) return;
    switch (type) {
    case MLX_EVENT_TYPE_COMPLETION: {
        uint32_t cqn = (uint32_t)mlxGetBits(e, 0x1c8, 24);
        if (s->cq) s->cq->HandleCompletion(cqn);
        break;
    }
    case MLX_EVENT_TYPE_PAGE_REQUEST: {
        __atomic_fetch_add(&s->pageRequestsSeen, 1u, __ATOMIC_RELAXED);
        uint32_t funcId   = (uint32_t)mlxGetBits(e, 0x110, 16);
        int32_t  numPages = (int32_t)mlxGetBits(e, 0x120, 32);
        int sign = (numPages >= 0) ? 1 : -1;

        if (!numPages) {
            IOLockLock(s->eventLock);
            s->pageErrorLatched = true;
            IOLockUnlock(s->eventLock);
            MLX_LOG("PAGE_REQUEST: malformed zero request func=%u — health latched", funcId);
            break;
        }

        /* Coalescing at the EQE level: if a request for the same function_id
         * and the same sign is currently being processed — it's a remainder
         * update (3332→2820→...), it must not be enqueued in the FIFO or
         * reallocated. */
        IOLockLock(s->eventLock);
        if (s->pageReqInFlight && funcId == s->pageActiveFuncId && sign == s->pageActiveSign) {
            IOLockUnlock(s->eventLock);
            MLX_LOG("PAGE_REQUEST: func=%u outstanding=%d coalesced-active", funcId, numPages);
            break;
        }

        /* Otherwise — a new request: enqueue it (not inline from the EQ callback). */
        uint32_t next = (s->pageReqHead + 1) % 8;
        if (next != s->pageReqTail) {
            s->pageReqQueue[s->pageReqHead].functionId = funcId;
            s->pageReqQueue[s->pageReqHead].numPages   = numPages;
            s->pageReqHead = next;
            MLX_LOG("PAGE_REQUEST: func=%u num_pages=%d queued", funcId, numPages);
        } else {
            MLX_LOG("PAGE_REQUEST: queue overflow — dropped func=%u n=%d",
                    funcId, numPages);
            s->pageErrorLatched = true;
        }
        IOLockUnlock(s->eventLock);
        break;
    }
    case MLX_EVENT_TYPE_PORT_STATE_CHANGE: {
        /* event_sub_type is EQE byte 3 (mlx5_ifc_eqe_bits). Codes from the
         * Spark's linux/mlx5/device.h: DOWN 1, ACTIVE 4, INITIALIZED 5,
         * LID 6, PKEY 7, GUID 8, CLIENT_REREG 9. Every change used to be
         * published as PORT_ACTIVE, so a client could not tell a link that
         * dropped from one that came back.
         *
         * Down is recorded as in doubt and nothing else happens: no QP is
         * moved, no MR touched, no quarantine. The DMA boundary is unaffected
         * by the Ethernet side going away, and the objects are all valid when
         * it returns (arXiv 2603.03736: absence alone does not distinguish
         * delay from loss, and detection is not repair). */
        const uint32_t port = (uint32_t)mlxGetBits(e, 0x140, 4);
        const uint8_t subType = e[3];
        const uint64_t now = clock_gettime_nsec_np(CLOCK_UPTIME_RAW);
        if (subType == 1 || subType == 4) {
            const bool down = subType == 1;
            uint64_t outage = 0;
            IOLockLock(s->eventLock);
            struct mlx_link_state_resp *L = &s->link;
            L->port = port ? port : 1;
            L->lastChangeNs = now;
            if (down) {
                L->downEvents++;
                if (L->state != MLX_LINK_IN_DOUBT) L->downSinceNs = now;
                L->state = MLX_LINK_IN_DOUBT;
            } else {
                L->upEvents++;
                if (L->state == MLX_LINK_IN_DOUBT && L->downSinceNs) {
                    outage = now - L->downSinceNs;
                    L->lastOutageNs = outage;
                    if (outage > L->longestOutageNs) L->longestOutageNs = outage;
                }
                L->downSinceNs = 0;
                L->state = MLX_LINK_UP;
            }
            IOLockUnlock(s->eventLock);
            if (down)
                MLX_LOG("port %u down: LIVE -> IN-DOUBT, QPs and MRs left as they are",
                        port);
            else if (outage)
                MLX_LOG("port %u active: IN-DOUBT -> LIVE after %llu ms down",
                        port, outage / 1000000ull);
            else
                MLX_LOG("port %u active", port);
            QueueAsyncEvent(down ? MLX_EVENT_PORT_ERR : MLX_EVENT_PORT_ACTIVE,
                            MLX_ASYNC_ELEMENT_PORT, port ? port : 1);
        } else {
            MLX_LOG("port %u change sub_type %u (not a link transition)",
                    port, subType);
        }
        break;
    }
    /* mlx5_ifc_qp_events_bits places qpn_rqn_sqn at event-data bit 0xc8,
     * i.e. EQE bit 0x1c8.  These are standard verbs async notifications;
     * keep their object association through the tokenized UserClient ABI. */
    case MLX_EVENT_TYPE_PATH_MIG:
        QueueAsyncEvent(MLX_EVENT_PATH_MIG, MLX_ASYNC_ELEMENT_QP,
                        (uint32_t)mlxGetBits(e, 0x1c8, 24));
        break;
    case MLX_EVENT_TYPE_COMM_EST:
        QueueAsyncEvent(MLX_EVENT_COMM_EST, MLX_ASYNC_ELEMENT_QP,
                        (uint32_t)mlxGetBits(e, 0x1c8, 24));
        break;
    case MLX_EVENT_TYPE_SQ_DRAINED:
        QueueAsyncEvent(MLX_EVENT_SQ_DRAINED, MLX_ASYNC_ELEMENT_QP,
                        (uint32_t)mlxGetBits(e, 0x1c8, 24));
        break;
    case MLX_EVENT_TYPE_PATH_MIG_FAILED:
        QueueAsyncEvent(MLX_EVENT_PATH_MIG_ERR, MLX_ASYNC_ELEMENT_QP,
                        (uint32_t)mlxGetBits(e, 0x1c8, 24));
        break;
    case MLX_EVENT_TYPE_WQ_INVAL_REQ_ERROR:
        QueueAsyncEvent(MLX_EVENT_QP_REQ_ERR, MLX_ASYNC_ELEMENT_QP,
                        (uint32_t)mlxGetBits(e, 0x1c8, 24));
        break;
    case MLX_EVENT_TYPE_WQ_ACCESS_ERROR:
        QueueAsyncEvent(MLX_EVENT_QP_ACCESS_ERR, MLX_ASYNC_ELEMENT_QP,
                        (uint32_t)mlxGetBits(e, 0x1c8, 24));
        break;
    case MLX_EVENT_TYPE_DEVICE_FATAL:
        /* Fail-closed: fence DMA before publishing the event, so a client
         * polling async events can never race a still-live datapath. */
        if (s->core && s->core->GetHealth())
            s->core->GetHealth()->MarkFatal();
        QueueAsyncEvent(MLX_EVENT_DEVICE_FATAL, MLX_ASYNC_ELEMENT_DEVICE, 0);
        break;
    case MLX_EVENT_TYPE_CMD: {
        /* mlx5_eqe_cmd: a 32-bit bitmap of completed command slots at the
         * start of the event data. This event type has always been subscribed
         * on this EQ; before it was decoded the driver dropped thousands of
         * them and every command waited out its poll instead. */
        const uint32_t mask = (uint32_t)mlxGetBits(e, 0x100, 32);
        if (s->core) s->core->CommandEventArrived(mask);
        break;
    }
    case MLX_EVENT_TYPE_PORT_MODULE_EVENT: {
        /* mlx5_eqe_port_module: reserved, module, reserved, module_status,
         * reserved[2], error_type — starting at the event data at byte 32.
         * Apple reads the same byte (portModuleEvent tests EQE+0x23 low
         * nibble) and maps 1/2/3 to plugged/unplugged/error. A transceiver
         * that has been pulled or is failing is otherwise invisible: the port
         * simply goes down with no reason attached. */
        const uint8_t module = e[0x21];
        const uint8_t status = e[0x23] & 0x0f;
        const uint8_t errorType = e[0x26];
        switch (status) {
        case 1: MLX_LOG("module %u plugged", module); break;
        case 2: MLX_LOG("module %u unplugged", module); break;
        case 3: MLX_LOG("module %u error, type 0x%02x", module, errorType); break;
        default: MLX_LOG("module %u unknown status 0x%02x", module, status); break;
        }
        break;
    }
    case MLX_EVENT_TYPE_TEMP_WARN_EVENT: {
        /* mlx5_eqe_temp_warning: sensor_warning_msb, sensor_warning_lsb, two
         * big-endian 64-bit sensor bitmaps at the start of the event data.
         * Recorded only: reading MTMP here would put a firmware command inside
         * the EQ handler, which is what page requests are deferred to avoid.
         * QueryTemperature reads the value that crossed. */
        const uint64_t msb = mlxGetBits(e, 0x100, 64);
        const uint64_t lsb = mlxGetBits(e, 0x140, 64);
        uint64_t n = 0;
        IOLockLock(s->eventLock);
        n = ++s->tempWarnEvents;
        s->tempLastWarnNs = clock_gettime_nsec_np(CLOCK_UPTIME_RAW);
        s->tempWarnSensors = lsb;
        IOLockUnlock(s->eventLock);
        MLX_LOG("TEMPERATURE WARNING #%llu: sensors msb=0x%llx lsb=0x%llx over the "
                "firmware threshold", n, msb, lsb);
        break;
    }
    case MLX_EVENT_TYPE_SRQ_CATAS_ERROR: {
        /* mlx5_eqe_qp_srq puts the number in the same dword the completion
         * event uses for its CQ number, so the offset is shared. */
        const uint32_t srqn = (uint32_t)mlxGetBits(e, 0x1c8, 24);
        MLX_LOG("SRQ 0x%x catastrophic error", srqn);
        QueueAsyncEvent(MLX_EVENT_SRQ_ERR, MLX_ASYNC_ELEMENT_SRQ, srqn);
        break;
    }
    case MLX_EVENT_TYPE_SRQ_LAST_WQE:
        /* mlx5 reports this against the consuming QP, not the SRQ itself. */
        QueueAsyncEvent(MLX_EVENT_QP_LAST_WQE_REACHED, MLX_ASYNC_ELEMENT_QP,
                        (uint32_t)mlxGetBits(e, 0x1c8, 24));
        break;
    case MLX_EVENT_TYPE_SRQ_RQ_LIMIT:
        QueueAsyncEvent(MLX_EVENT_SRQ_LIMIT_REACHED, MLX_ASYNC_ELEMENT_SRQ,
                        (uint32_t)mlxGetBits(e, 0x1c8, 24));
        break;
    case MLX_EVENT_TYPE_CQ_ERROR: {
        /* mlx5_ifc_cq_error_bits: cqn@event-data+8, syndrome@event-data+0x58. */
        const uint32_t cqn = (uint32_t)mlxGetBits(e, 0x108, 24);
        MLX_LOG("CQ 0x%x error, syndrome 0x%02x", cqn, e[0x2b]);
        QueueAsyncEvent(MLX_EVENT_CQ_ERR, MLX_ASYNC_ELEMENT_CQ, cqn);
        break;
    }
    case MLX_EVENT_TYPE_WQ_CATAS_ERROR:
        QueueAsyncEvent(MLX_EVENT_QP_FATAL, MLX_ASYNC_ELEMENT_QP,
                        (uint32_t)mlxGetBits(e, 0x1c8, 24));
        break;
    default:
        /* The EQ subscribes to a fixed mask, so anything arriving here is a
         * type firmware sent unasked. Naming it beats dropping it: this is the
         * only place the driver would ever learn about one. */
        MLX_LOG("unhandled async event type 0x%02x sub_type 0x%02x",
                type, e[3]);
        break;
    }
}

/* accessors */
MlxPCIDriver *MlxRoCE::GetCore() { return s ? s->core : NULL; }
MlxHCA *      MlxRoCE::GetHCA() { return s ? s->hca : NULL; }
MlxGID *      MlxRoCE::GetGID() { return s ? s->gid : NULL; }
MlxCC *       MlxRoCE::GetCC()  { return s ? s->cc  : NULL; }
MlxCQ *       MlxRoCE::GetCQ()  { return s ? s->cq  : NULL; }
MlxSRQ *      MlxRoCE::GetSRQ() { return s ? s->srq : NULL; }
MlxAH *       MlxRoCE::GetAH()  { return s ? s->ah  : NULL; }
MlxQP *       MlxRoCE::GetQP()  { return s ? s->qp  : NULL; }
MlxMR *       MlxRoCE::GetMR()  { return s ? s->mr  : NULL; }

bool
MlxRoCE::StageCaps()
{
    /* QUERY_HCA_CAP (general/roce/ethernet/flow) wired in Phase 1. */
    return s && s->hca;
}

bool
MlxRoCE::StageGID()
{
    /* SET_ROCE_ADDRESS with the local GID (::ffff:192.168.200.1) wired in Phase 1. */
    return s && s->gid;
}
