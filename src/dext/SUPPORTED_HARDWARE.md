# Supported Hardware

## Supported

- **Mellanox/NVIDIA ConnectX-4 Lx PF** (`15b3:1015`)
  - Link: Ethernet RoCEv2, MTU 4096
  - Tested transport: PCIe Gen3 x4 over Thunderbolt on Apple Silicon
  - Tested peer: Linux NVIDIA ConnectX-7 RoCE endpoint (DGX Spark)
- **Mellanox/NVIDIA ConnectX-5 Ex PF** (`15b3:1019`, live-verified on dual-port MCX516A-CDAT)
  - Link: Ethernet RoCEv2, MTU 4096
  - Tested transport: USB4 40 Gb/s -> PCIe Gen4 x4 enclosure (ADTLINK UT4G, MRRS 4096) on Apple Silicon
  - Tested peer: Linux NVIDIA ConnectX-7 RoCE endpoint (DGX Spark)
- **Mellanox/NVIDIA ConnectX-5 PF** (`15b3:1017`, matched by DEXT personality and `CreateCx5()` backend; pending independent live hardware run)

Support means the exact PCI match, firmware bring-up, RC traffic, MR/CQ/QP
lifecycle, direct-UAR, and peer benchmarks have passed on the tested model.

## Not Supported or Not Claimed

- ConnectX-4 PF `15b3:1013`
- ConnectX-4 VF `15b3:1014`
- ConnectX-4 Lx VF `15b3:1016`
- ConnectX-5 VF `15b3:1018`
- ConnectX-5 Ex VF `15b3:101a`
- ConnectX-6, ConnectX-7, ConnectX-8
- InfiniBand link layer
- DC, XRC, multicast, raw Ethernet QPs
- Software RoCE
- GPUDirect or Metal `.private` memory

The published DEXT personality matches `0x101515b3`, `0x101715b3`, and
`0x101915b3`. No other device is a supported release target until it has a
dedicated backend/capability validation and its own live acceptance record.
