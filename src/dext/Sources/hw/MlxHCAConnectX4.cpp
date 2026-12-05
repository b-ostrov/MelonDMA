/*
 * MlxHCAConnectX4.cpp — ConnectX-4 / ConnectX-4 Lx / ConnectX-5 HCA backend
 *
 * Mellanox ConnectX-4, ConnectX-4 Lx, and ConnectX-5 share the same mlx5
 * command interface (CMD_IF_REV=5), init segment, UAR/BF layout, and verbs
 * object encodings; runtime differences are driven by QUERY_HCA_CAP /
 * SET_HCA_CAP and ISSI negotiation rather than hardcoded per-generation tables.
 *
 * DriverKit port: MMIO reads/writes go through MlxPCIDriver's BAR0
 * (IOPCIDevice::MemoryRead32/Write32) via the MlxDriverKitCompat helpers, not
 * through an IOMemoryMap virtual address.
 */
#include "../hw/MlxHCA.hpp"
#include "../core/MlxDriverKitCompat.h"
#include "../hw/MlxRegs.hpp"
#include "../core/MlxCmd.hpp"

class MlxPCIDriver;

class MlxHCAConnectX4 : public MlxHCA {
public:
    explicit MlxHCAConnectX4(uint16_t deviceId = 0x1015) : fCore(NULL), fCaps{}, fVendor{} {
        fVendor.vendorId = 0x15b3;
        fVendor.deviceId = deviceId;
    }
    virtual ~MlxHCAConnectX4() {}

    virtual void AttachCore(MlxPCIDriver *core) { fCore = core; }

    virtual const MlxHcaCaps &Caps() const { return fCaps; }
    virtual const MlxVendorInfo &Vendor() const { return fVendor; }
    virtual MlxHcaCaps &MutableCaps() { return fCaps; }
    virtual MlxVendorInfo &MutableVendor() { return fVendor; }

    virtual kern_return_t Exec(uint32_t opcode, const void *in,
                               uint32_t inSize, void *out,
                               uint32_t outSize, uint32_t timeoutMs);

    virtual uint32_t ReadRegBE(uintptr_t offset);
    virtual void WriteRegBE(uintptr_t offset, uint32_t value);

    virtual void *GetUarVirtual() { return NULL; }
    virtual uint64_t GetUarPhysical() { return 0; }

    kern_return_t LoadCaps();

private:
    MlxPCIDriver  *fCore;
    MlxHcaCaps     fCaps;
    MlxVendorInfo  fVendor;
};

kern_return_t
MlxHCAConnectX4::Exec(uint32_t opcode, const void *in, uint32_t inSize,
                       void *out, uint32_t outSize, uint32_t timeoutMs)
{
    /* Deferred to MlxPCIDriver::Exec once the core pointer is wired up in
     * Start(). The prototype returns kIOReturnNotReady until then. */
    (void)opcode; (void)in; (void)inSize; (void)out; (void)outSize; (void)timeoutMs;
    return kIOReturnNotReady;
}

uint32_t
MlxHCAConnectX4::ReadRegBE(uintptr_t offset)
{
    /* MlxPCIDriver exposes the BAR0 memory index; the compat helper does the
     * big-endian swap. Implemented once MlxPCIDriver::Start wires fBar0Index. */
    (void)offset;
    return 0;
}

void
MlxHCAConnectX4::WriteRegBE(uintptr_t offset, uint32_t value)
{
    (void)offset; (void)value;
}

kern_return_t
MlxHCAConnectX4::LoadCaps()
{
    /* QUERY_HCA_CAP (general, RoCE, Ethernet, NIC flow-table) — filled in once
     * MlxCmd is alive. Skeleton preserves the matched PCI device ID. */
    fVendor.vendorId = 0x15b3;
    if (!fVendor.deviceId)
        fVendor.deviceId = 0x1015;
    fCaps.portType = MLX_PORT_TYPE_ETH;
    fCaps.numPorts = 1;
    return kIOReturnSuccess;
}

/* ---- Factory dispatch (ConnectX-4 / ConnectX-5 families) ---- */

MlxHCA *
MlxHCALoader::CreateCx4(uint16_t deviceId)
{
    /* ConnectX-4 PF 0x1013, VF 0x1014; ConnectX-4 Lx PF 0x1015, VF 0x1016. */
    switch (deviceId) {
    case 0x1013:
    case 0x1014:
    case 0x1015:    /* ConnectX-4 Lx PF */
    case 0x1016:
        return new MlxHCAConnectX4(deviceId);
    default:
        return NULL;
    }
}

MlxHCA *
MlxHCALoader::CreateCx5(uint16_t deviceId)
{
    /* ConnectX-5 PF 0x1017, VF 0x1018; ConnectX-5 Ex PF 0x1019, VF 0x101a.
     * Shares the mlx5 capability-driven backend with ConnectX-4/4 Lx. */
    switch (deviceId) {
    case 0x1017:    /* ConnectX-5 PF (MT27800) */
    case 0x1018:    /* ConnectX-5 VF */
    case 0x1019:    /* ConnectX-5 Ex PF (MT28800) */
    case 0x101a:    /* ConnectX-5 Ex VF */
        return new MlxHCAConnectX4(deviceId);
    default:
        return NULL;
    }
}

MlxHCA *
MlxHCALoader::Create(uint16_t deviceId)
{
    MlxHCA *hca = CreateCx4(deviceId);
    if (hca) return hca;
    hca = CreateCx5(deviceId);
    if (hca) return hca;
    hca = CreateCx6(deviceId);
    if (hca) return hca;
    hca = CreateCx7(deviceId);
    if (hca) return hca;
    return NULL;
}

/* Stubs for newer generations — return NULL until validated. */
MlxHCA *MlxHCALoader::CreateCx6(uint16_t) { return NULL; }
MlxHCA *MlxHCALoader::CreateCx7(uint16_t) { return NULL; }