# MelonDMA

<p align="center">
  <img src="MelonDMA.png" width="640" alt="MelonDMA logo" />
</p>

A macOS **DriverKit (DEXT)** RDMA provider for **Mellanox/NVIDIA ConnectX** cards
over **RoCEv2**, with a **libibverbs-compatible userspace layer**.

MelonDMA brings a Linux-style verbs programming model to macOS. A userspace
process links against a compatibility library and drives real RDMA SEND/RECV,
RDMA WRITE, RDMA READ, RC atomics and QP/CQ/MR lifecycle operations; the actual
data path runs inside a PCI DriverKit extension that owns the ConnectX HCA.

```
        userspace                                   kernel / DriverKit
 ┌──────────────────────┐                    ┌──────────────────────────────┐
 │  libibverbs_compat   │  (verbs API)       │                              │
 │       +              │──────────────────▶│  MlxRDMA.dext (PCIDriverKit) │
 │    librdma_shim      │   IOUserClient     │   RoCEv2 data path on        │
 └──────────────────────┘                    │   ConnectX-4 Lx / 5 / 5 Ex   │
                                             └──────────────────────────────┘
```

---

## What it is

* **A DEXT (DriverKit system extension)**, `com.melondma.rdma.dext`, built with
  `PCIDriverKit`. It is a port of Apple's own `AppleEthernetMLX5` mlx5 driver
  concept to the PCI DriverKit surface. When active, it *replaces* Apple's
  `AppleEthernetMLX5` as the owner of the ConnectX card.
* **A verbs-compatible userspace stack**: `usermode/libibverbs_compat/` provides
  an `infiniband/verbs.h`-shaped API, and `usermode/librdma_shim/` is the
  IOUserClient bridge that talks to the DEXT.
* **A set of diagnostic tools** (`src/dext/tools/`) — device probe, perf counters,
  port counters, and latency/throughput benches — plus the
  `docs/inference-client-guide.md` for the client-side performance contract.

The driver implements the verbs primitives you expect: protection domains (PD),
memory regions (MR), queue pairs (QP) — reliable-connected (RC),
unreliable-connected (UC) and datagram (UD) — completion queues (CQ), shared
receive queues (SRQ), send/recv
work requests and work completions, GID resolution, RC atomics, MSI-X completion
delivery, and QoS/service-level. The userspace layer exports all 44 verbs
symbols real consumers need, including a real `ibv_qp_to_qp_ex`.

## Honest current status

* **Current tree (v0.8.0, DEXT 0.603)** — adds **ConnectX-5 (`15b3:1017`) and
  ConnectX-5 Ex (`15b3:1019`)** support (live-verified on a dual-port
  ConnectX-5 Ex `MCX516A-CDAT` over USB4 40 Gb/s / PCIe Gen4 x4: 27.6 Gbit/s
  unidirectional RDMA WRITE/READ, 34.79 Gbit/s full-duplex across 4 QPs,
  4.00 µs 64B inline WRITE, 4.96 µs 64B loopback RTT, 52+ GB verified with
  0 errors). Also brings host-MTT + per-client UMR QP registration (504 MiB
  single-MR ceiling), clean `Stop()` teardown with shim device fencing,
  honest port MTU programming & validation, ASIC temperature monitoring
  (`MTCAP`/`MTMP` + `TEMP_WARN` async events via `mlx_limits`), WR latency
  histograms / CQE timestamps, portable credit/chunk-resume headers, and
  multi-QP/multi-rail defaults. See `CHANGELOG.md` for the full record.
* **P0 / P1 / P2 / P3 production gates pass on the maintainer's hardware**
  (ConnectX-4 Lx over Thunderbolt PCIe Gen3 x4 and ConnectX-5 Ex over USB4
  PCIe Gen4 x4 ↔ NVIDIA DGX Spark peer over 40G/100G).
  This includes SEND/RECV, one-sided WRITE, one-sided READ, RC atomics,
  multi-QP scaling, and no-FLR stable-driver (`INIT_HCA`) re-init cycles.
* **Apple has not yet granted the PCI / UserClient entitlements.** A production,
  SIP-on install requires Apple to grant `com.apple.developer.driverkit.transport.pci`
  and `com.apple.developer.driverkit.userclient-access`. Until then, the driver is
  developed and exercised with **SIP disabled** (or `systemextensionsctl developer on`)
  and a locally signed driver.
* These two facts — passing hardware gates and the outstanding entitlement grant —
  are the real state of the project. See `docs/architecture.md` for the design,
  `docs/inference-client-guide.md` for the client API and the performance
  recommendations, and `CHANGELOG.md` for the full chronological record of what
  has been implemented, gated and measured.

---

## Repository layout

| Path | What it is |
|------|-----------|
| `src/dext/Sources/` | The DEXT itself (PCI driver, user client, hw/core/ib layers) |
| `src/dext/MlxRDMA.dext/` | DEXT bundle source: `Info.plist` + entitlements |
| `src/dext/usermode/libibverbs_compat/` | verbs-compatible API surface |
| `src/dext/usermode/librdma_shim/` | IOUserClient shim library |
| `src/dext/tools/` | Diagnostic tools (probe, perf, port counters, benches) |
| `src/dext/scripts/` | Dev-cycle, takeover, hot-update, production scripts |
| `src/dext/loader/` | The `MelonDMA.app` activation host |
| `docs/` | Architecture and the inference-client guide |

---

## Prerequisites

* **Apple Developer account** (paid program) for code signing and the
  entitlement request. A plain ad-hoc signature is **not** enough for the
  `com.apple.developer.*` entitlements the DEXT needs.
* **Xcode** with the **DriverKit SDK** (and the `iig` tool) installed.
* An **Apple silicon Mac** (the DEXT builds for `arm64e`).
* A **Mellanox/NVIDIA ConnectX card** (ConnectX-4 Lx `15b3:1015` and
  ConnectX-5 Ex `15b3:1019` live-tested; ConnectX-5 `15b3:1017` matched) on a
  Thunderbolt/USB4 PCIe adapter or PCIe slot. See `src/dext/SUPPORTED_HARDWARE.md`.
* A **peer Linux host** with `rdma-core` / `libibverbs` (`ibv_rc_pingpong`,
  `ibv_devinfo`) reachable over SSH — needed to exercise the data path end to end.
* For development bring-up today: **SIP disabled** (or
  `systemextensionsctl developer on`), plus the boot-args
  `dextrelaunch=1 daily_max_dext_crashes=1000` (see the scripts).

---

## Building

Everything is driven from `src/dext/Makefile`:

```sh
# 1. DEXT source check — generates IIG headers and syntax-checks every DEXT
#    source against the DriverKit SDK. No signing/loading.
make -C src/dext check-dext

# 2. Userspace libraries (macOS SDK, no DriverKit).
make -C src/dext shim          # librdma_shim.dylib
make -C src/dext verbs-compat  # libibverbs.dylib

# 3. Diagnostic tools (probe, perf, port counters, benches).
make -C src/dext utils

# 4. Full signed build — DEXT + activation app, release build (MLX_DEBUG=0).
make -C src/dext MLX_DEBUG=0 app
```

`MLX_DEBUG=1` keeps verbose debug logging compiled in (development builds);
`MLX_DEBUG=0` (the default) compiles it out for release.

Signing identity defaults to `Apple Development` and is overridable:

```sh
make -C src/dext app SIGN_ID="Apple Development: Your Name (TEAMID)"
```

The production packaging path (`./src/dext/scripts/mlx_production.sh package`) requires
`Developer ID Application` / `Developer ID Installer` identities and Apple's
granted provisioning profiles — see
`./src/dext/scripts/mlx_production.sh preflight` for the exact requirements.

---

## Installing & activating the DEXT

Be clear-eyed about this: **this is a kernel-level driver**, and until Apple
grants the PCI/UserClient entitlements it can only run with SIP relaxed.

**Why:** a DriverKit PCI driver must carry the
`com.apple.developer.driverkit.transport.pci` entitlement, which Apple grants
per-team through a request form rather than through normal Developer Program
membership. Without it the only way to load the DEXT is the developer path:
SIP disabled or `systemextensionsctl developer on`, plus a locally signed
driver and developer boot-args.

The supported bring-up flow is encoded in the scripts (see next section). In
short:

1. Sign with your Apple Development identity and install `MelonDMA.app`.
2. Activate the system extension (the loader requests activation; approve it in
   System Settings → Login Items & Extensions).
3. Reboot once so the kernel catalog knows the new PCI personality.
4. Take the card over from Apple's `AppleEthernetMLX5`.

A cold, clean install is one command away:

```sh
MLX_TEAM_ID=<your-10-char-TeamID> ./src/dext/scripts/mlx_cold_takeover.sh prepare
# …reboots…
./src/dext/scripts/mlx_cold_takeover.sh resume
```

> The `MLX_TEAM_ID` variable is the Apple Developer Team ID (10 characters).
> It was previously hardcoded in the script; it is now required via the
> environment.

---

## Driver takeover & safe-run guidance

The DEXT **replaces Apple's `AppleEthernetMLX5`** for the ConnectX card. The
scripts below encode the hard-won rules for doing that without bricking the
card or wedging the machine. Read them before running anything against real
hardware: `src/dext/scripts/mlx_dev.sh`, `src/dext/scripts/mlx_hot_update.sh`,
`src/dext/scripts/mlx_production.sh`, `src/dext/scripts/mlx_cold_takeover.sh`.

### (a) Build and activate

```sh
# builds + bumps version + installs app + activates + takes the card over
./src/dext/scripts/mlx_dev.sh release
```

If it is a fresh install (the kernel catalog does not yet know the PCI
personality), `release` will tell you a reboot is required before takeover:

```sh
sudo reboot
./src/dext/scripts/mlx_dev.sh takeover
```

### (b) Hot-update the running DEXT without a reboot

```sh
./src/dext/scripts/mlx_hot_update.sh
```

This replaces the running `MlxRDMA` system extension in place: it recovers any
stale swap state, then drives `mlx_dev.sh release` (which kills the old DEXT
process *before* activation so `REPLACE` completes without `willCompleteAfterReboot`),
and re-takes the card over — no reboot. Verify first with `./src/dext/scripts/mlx_hot_update.sh --check`.

### (c) Recover if the card / driver wedges (FLR / reboot)

* **Diagnose** first: `./src/dext/scripts/mlx_dev.sh doctor` and `./src/dext/scripts/mlx_dev.sh status`.
* **Stuck system-extension swap state** (the usual wedge): the only clean cure is
  `sudo systemextensionsctl reset` + `sudo reboot`, then re-activate and re-takeover.
* **Firmware-level recovery**: the DEXT recovers a wedged HCA firmware context
  through a verified FLR (`PerformFlr`), which resets the firmware to a clean
  state without a power cycle.
* **Card left with no owner** (PCI config `0xffff`, the "orphan" state): this is
  not recoverable by re-activation — you need a full **cold power cycle** of the
  card, then a single `./src/dext/scripts/mlx_dev.sh takeover`. The scripts print this
  explicitly when they detect it.

### (d) Control the takeover rounds

* **`MLX_MAX_ROUNDS`** (default `12`) — how many takeover rounds
  `mlx_dev.sh` will attempt when racing Apple's driver for the card
  (kill Apple → rematch → re-check owner, each round).

### (e) Return the card to Apple

* **Live handback (no reboot)** — `./src/dext/scripts/mlx_dev.sh driver-release`
  deactivates the system extension and waits until Apple's `AppleEthernetMLX5`
  takes the card back. It refuses if any RDMA client is still running — close
  QP/MR-holding processes first.
* **Cross-reboot ownership handoff** — `./src/dext/tools/run_ownership_handoff_gate.sh`
  verifies the Apple ↔ MelonDMA ownership transition across a normal restart:
  `start` deactivates MelonDMA and persists the stage, then after reboot `resume`
  confirms Apple owns the card, reactivates MelonDMA and checks MSI-X/UserClient.
  Cycle count via `OWNERSHIP_HANDOFF_CYCLES` (default `3`).

---

## Logging

The DEXT logs with `IOLog`, prefixed by component (`MlxPCIDriver:`,
`MlxCmd:`, `MlxQP:`, …). Collect it from the unified log:

```sh
log show --last 5m --predicate 'process == "MlxRDMA"' --info
log stream --predicate 'process == "MlxRDMA"'
```

The dev script ships a convenience tail that greps the kernel log:

```sh
./src/dext/scripts/mlx_dev.sh log 50
# equivalent: log show --last 2m --predicate 'process == "kernel"' --info \
#              | grep -E 'MlxPCIDriver|MlxCmd|DK: Mlx|server launched|server exit'
```

### When filing a bug, attach

1. The **kernel/DEXT log** for the window of the failure
   (`log show --start <time> --predicate 'process == "MlxRDMA"'`).
2. The OS version, boot session and source build tag (from `make check-plist`).
3. Any `MlxRDMA-*.ips` crash reports from
   `/Library/Logs/DiagnosticReports/`.

---

## Diagnostics

Build the tools with `make -C src/dext utils`, then:

```sh
./src/dext/build/mlx_probe        # device probe / status (the ibv_devinfo equivalent)
./src/dext/build/mlx_limits       # effective per-client limits, health syndrome, ASIC temperature
./src/dext/build/mlx_mrrs         # PCIe Max Read Request Size readback / override
./src/dext/build/mlx_lat          # two-machine WRITE/READ latency benchmark (Mac <-> Linux)
./src/dext/build/mlx_perf_test    # perf + interrupt counters, EQ timer period
./src/dext/build/mlx_port_counters --watch 5 --pcie   # port counters + PCIe link
./src/dext/build/mlx_rtt_bench    # direct-path latency (the ibv_rc_pingpong equivalent)
./src/dext/build/mlx_datapath_bench   # loopback per-message telemetry
./src/dext/build/mlx_blocking_rtt     # blocking completion-path latency
./src/dext/build/mlx_qp_scale         # QP scaling in ops/sec
./src/dext/build/mlx_gate_report      # unified port/PCIe/DCQCN report
./src/dext/build/mlx_irq_probe        # rebind the completion EQ to an interrupt index
```

Full client-side guidance (env vars, completion policy, KV transfer, Metal
zero-copy) is in `docs/inference-client-guide.md`.

---

## Security & safety notes

* **Do not run this on a machine you cannot afford to reboot.** It is an
  experimental kernel-level driver; a bad cycle can wedge the card (recoverable
  via FLR / cold power cycle / reboot, but still disruptive).
* **SIP-off development is a stopgap**, not a release posture. The production
  script (`./src/dext/scripts/mlx_production.sh preflight`) refuses to package while SIP,
  developer boot-args, or system-extension developer mode are present.
* The takeover scripts deliberately refuse to tear down a live RDMA client —
  close QP/MR-holding processes before deactivating the driver.

## License

Apache-2.0 — see [LICENSE](LICENSE).

---

## Support the Project

This is a one-person effort, tested against real hardware out of pocket. If
MelonDMA is useful to you and you'd like to help fund new network cards, better
test rigs, and continued development, donations are welcome:

| Currency | Address |
|----------|---------|
| BTC | `bc1q0grdsuh0a5hh360yksa5j07zqme2vgaxuwettl` |
| ETH | `0xC19ee0fE4e39A877Fa170fDa17B551b5e2815BA5` |
| USDT (ERC-20) | `0xC19ee0fE4e39A877Fa170fDa17B551b5e2815BA5` |
| USDC (ERC-20) | `0xC19ee0fE4e39A877Fa170fDa17B551b5e2815BA5` |

USDT/USDC addresses are on the **Ethereum network only** — do not send on
another chain.
