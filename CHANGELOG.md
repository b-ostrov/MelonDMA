# MelonDMA — Changelog

A chronological record of what was implemented, decided and measured. Numbers are measured on
live hardware benches: Mac Studio + ConnectX-4 Lx `15b3:1015` (Thunderbolt PCIe Gen3 x4) and
ConnectX-5 Ex `15b3:1019` (USB4 40 Gb/s / PCIe Gen4 x4) ⇄ NVIDIA DGX Spark (ConnectX-7,
rdma-core 50.0), RoCEv2, MTU 4096.

## 2026-12-05 — v0.8.0: ConnectX-5 / ConnectX-5 Ex support, dual-port takeover, multi-QP benchmarks

**ConnectX-5 (`15b3:1017`) and ConnectX-5 Ex (`15b3:1019`) bring-up (DEXT 0.602–0.603):**
- Implemented `MlxHCALoader::CreateCx5()` in `Sources/hw/MlxHCAConnectX4.cpp` (preserving the
  matched PCI device ID for `0x1017`/`0x1018`/`0x1019`/`0x101a`).
- Raised firmware page pool limits in `Sources/core/MlxFwPages.hpp` (`MLX_FW_MAX_PAGES`
  `16384 -> 32768`, `MLX_FW_MAX_RUNTIME_EXTENTS` `8 -> 16`) for ConnectX-5/5 Ex firmware page
  demand (8834 pages granted on ConnectX-5 Ex).
- Propagated `bootFuncId` / `initFuncId` into `ProvidePagesContig()` / `ProvidePages()` during
  `FwInit` in `Sources/MlxPCIDriver.cpp`.
- Extended `IOPCIMatch` in `Info.plist`, `MlxRDMA.entitlements`, `Makefile`, `mlx_production.sh`,
  and `mlx_developer_package.sh` to match `0x101515b3`, `0x101715b3`, and `0x101915b3`.
- Fixed dual-port `AppleEthernetMLX5` teardown in `mlx_dev.sh` and `mlx_cold_takeover.sh` (kill
  all matching `AppleEthernetMLX5` PIDs instead of only the first, and match `melondma|mlx` in
  `status`/`doctor`).

**Live verification on dual-port ConnectX-5 Ex (`15b3:1019`, MCX516A-CDAT) over USB4 40 Gb/s
(ADTLINK UT4G, PCIe Gen4 x4, MPS 128, MRRS 4096, MTU 4096, ASIC 62.0 C, 0 errors):**
- Mac → Spark RDMA WRITE: 26.50 Gbit/s (1 QP), 27.60 Gbit/s (2 QPs), 27.56 Gbit/s (4 QPs)
- Mac → Spark RDMA READ: 27.67 Gbit/s (1 QP)
- Spark → Mac RDMA WRITE: 27.67 Gbit/s
- 4-QP full-duplex: 26.95 Gbit/s IN + 7.84 Gbit/s OUT = 34.79 Gbit/s aggregate
- Latency: 4.00 µs (64B inline WRITE), 4.96 µs (64B loopback RTT)
- 52+ GB transferred with zero errors.

## 2026-10-21 (00:10) — temperature verified live on 0.594

pid 35157, binary carries the new strings. Bring-up log: `MlxRoCE: temperature: ASIC 57.0 C, 1 sensor(s), firmware
thresholds 95/105 C, max tracking on, TEMP_WARN requested and subscribed` — the CX-4 Lx advertises temp_warn_event and
CREATE_EQ took the extra event bit. `mlx_limits`: `temperature: ASIC 57.0 C (peak 57.0 C), firmware warns at 105.0 C,
re-arms below 95.0 C; 1 sensor(s), max tracking on, TEMP_WARN subscribed, warnings 0`. 22 s of 23.9 Gbit/s loopback
bulk did not move the reading off 57.0 C, so a peak above the current value has not been observed yet; mte reads back
set. No TEMP_WARN has fired (it needs 105 C).

## 2026-10-21 — ASIC temperature: selector, max tracking, TEMP_WARN

First read by hand through raw ACCESS_REG on 0.593: MTCAP lists one sensor (the ASIC); MTMP sensor 0 reads 57.0 C,
firmware thresholds 105 C high / 95 C low. The QSFP is a passive copper DAC (Modultech QSFPp-DAC-005-C, SFF-8636
device technology 0xa0), so MCIA returns no module temperature and none is reported. Layouts from the Spark's
mlx5_ifc.h: MTCAP 0x9009 (sensor_count @0x19), MTMP 0x900A (temperature s16 at byte 6, mte@0x40, mtr@0x41,
max at byte 10, tee@0x60, thresholds at bytes 14/18, name 24..31, 0.125 C units as mlx5 hwmon), general cap
`temp_warn_event` @0x1d0, mlx5_eqe_temp_warning = two big-endian 64-bit sensor bitmaps.

Source only (check-host passes, all 17 DEXT sources pass the DriverKit syntax check):
- Bring-up (`MlxRoCE::ConfigureTemperature`, after the port MTU): read-modify-write of MTMP sensor 0 turning on max
  tracking (mte, reset with mtr) and TEMP_WARN generation (tee=1), firmware thresholds kept; one log line with the
  reading, thresholds and what took.
- TEMP_WARN_EVENT is added to the async EQ mask only when the general caps advertise it (an unknown event type is a
  BAD_PARAM on CREATE_EQ, the EQ the whole driver needs). The handler logs `TEMPERATURE WARNING #n` with the sensor
  bitmaps and records count and time; it does not read MTMP itself, so no firmware command runs in the EQ handler.
- New selector `kMlxUCMethodQueryTemperature` (0x1076), not behind the diagnostic entitlement: current, peak and
  threshold temperatures in milli-C, sensor count, flags, warning count, last warning time. Shim
  `rdma_query_temperature`, printed by `mlx_limits`. MTCAP/MTMP join the AccessReg whitelist.

## 2026-10-20 (23:50) — MR registration is not slow; the 0.4-6.7 s was the command socket wait (correction)

Asked to make Metal-memory registration faster, the measurements say there is nothing to speed up in the driver:
- Microbenchmark (32 spans of 8 MiB, 64 MiB apart, four shifted rounds, `ibv_reg_mr`/`ibv_dereg_mr`): 65-79 ms per
  32, i.e. ~2.3 ms per 8 MiB (2048 x 4 KiB MTT entries), identical for plain `vm_allocate`, the same memory wrapped by
  `newBufferWithBytesNoCopy`, a buffer in a requested `MTLResidencySet` (what ggml-metal does), never-touched pages
  and `posix_memalign`. Dereg costs ~0: the verbs MR cache keeps the registration.
- In the live server, per-call timing added to the shim (`MELONDMA_MR_VERBOSE=1` now prints RegMR and DeregMR call
  times) showed 204 registrations totalling 317 ms in the driver (max 11.4 ms) and 61 ms of deregistration, against
  the 6.6 s the span path had reported. `sample` during the slow stream put 6396 of its samples in
  `rpc_command_queue::exclusive_socket()` waiting on a condition variable: the stream waits for the graph already
  queued on the connection, i.e. for the Spark to finish the next chunk, and the timer had started before that wait.
- Corrected span-path numbers: queue wait mean 2.6 s (not registration), registration 68 ms mean / 87 ms max per
  32-span stream, transfer 69 ms (26.5 Gbit/s). Re-run TTFT: spans 2K 2.80-2.89 s, 16K 22.96-23.31 s; old path 2K
  2.81-3.06 s, 16K 22.63-22.77 s (one 25.4 s outlier). The spans path stays opt-in.
- This also withdraws the "~5 Gbit/s" figure for the two-sided stream in the 23:10 entry: it was computed from
  `streamed ... in M ms`, which includes the same wait. Against the no-stream runs the two-sided stream is about 110 ms
  per 256 MiB (~19-20 Gbit/s), inferred, not measured directly; the span path saves ~30 ms of that and pays 68 ms of
  registration. At best (registration free) the whole stream at 16K would gain ~0.13 s of 22.7 s.

## 2026-10-20 (23:30) — split decode: layout costs 40%, crossings 5-7%; most of a crossing is the logits coming back

qwen3.8-27b Q4, single stream, 3 x 256 tokens, standalone llama-server on 8099 with cluster-daemon's rdma env:

| layout | tok/s | ms/token |
|---|---|---|
| Mac only (MTL0) | 26.2-26.5 | 37.9 |
| Spark only via RPC (RPC0) | 10.9-11.3 | 90.7 |
| layer split 55/45 (the `-split` preset) | 15.2-16.0 | 62.4-65.7 |
| split 55/45, `-ot output.weight=MTL0` | 13.7-14.6 | 68.6-72.7 |

- Solving the three layouts (layer cost proportional to the share, same crossings in split and RPC0): the Spark needs ~86
  ms per token for the whole model, 2.3x the Mac (decode is memory-bandwidth bound), and the crossings cost c ~ 3-5 ms
  per token, 5-7% of a split step. A model that fits on the Mac loses ~40% by being split: at batch 1 a layer split is
  sequential, so every layer moved to the Spark adds its slower time. Layout dwarfs transport here.
- Per decoded token the Mac sends ~35 KB (one SEND) and receives 1.52 MB (2.27 MB with everything on the Spark): the
  logits over the whole vocabulary, because the output head sits on the last device. They come back two-sided through
  the 256 KiB receive ring, the same ~5 Gbit/s path the KV stream used; ~2.4 ms of c. Receive wake (hw->poll) p50 41 us,
  mean 53 us, p99 246 us.
- Moving only `output.weight` to the Mac made it worse: the scheduler then bounces between devices (16 SENDs and 31
  RECVs per token instead of 1 and ~5). Not a one-flag fix.
- Transport levers left for split decode, each at most a few percent: return the logits one-sided (mailbox WRITE)
  instead of through the ring; a split point that hands back the hidden state (~20 KB) rather than logits; polling
  instead of event wake for decode responses.

## 2026-10-20 (23:10) — disaggregated TTFT is Spark compute; the KV stream is already hidden (feature 2 closed)

Real requests against a standalone `llama-server` (port 8099, cluster-daemon's rdma env, qwen3.8-27b Q4, prefill on
the Spark, decode on the Mac, mmproj off so disagg engages), fresh random prompts, n_predict 1:

| prompt | TTFT, stream on (today) | TTFT, stream off | final handoff, stream on / off |
|---|---|---|---|
| 2K | 2.80-2.85 s | 2.93-2.98 s | 48 ms / 170 ms + 8 ms |
| 8K | 11.07-11.24 s | 11.37-11.40 s | 47 ms / 280 ms + 19 ms |
| 16K | 22.71-22.81 s | 23.21-23.24 s | 48 ms / 470 ms + 34 ms |

- TTFT is the Spark's prefill rate (~715-735 tok/s). The per-chunk KV stream (`GGML_RPC_RDMA_KV_DEVICE=1`) already hides
  the transfer behind the next chunk's compute: switching it off costs only the end-of-prefill handoff. What transport
  still leaves on the critical path is ~0.05-0.15 s, under 1% at 16K. The plan's 7-15% (from 2026-09-05) predates the
  stream and does not hold any more.
- `streamed N MiB in M ms` in the disagg log is not transfer time: it includes waiting for the Spark to finish the chunk
  it is computing, which is why it swung from 0.85 s to 17 s across reps of identical TTFT.
- The stream did travel the slow path: its destinations are one position range of every layer's K and V, a layer
  apart in the decode KV buffer, so both one-sided arenas refused them and it fell to two-sided GET_TENSOR (the Mac
  received 21,389 RECVs of 256 KiB, ~5.6 GB, for ~5.0 GB streamed; trace RECV post->hw p50 1.7 ms). A new opt-in path in
  llama.cpp's ggml-rpc (`GGML_RPC_RDMA_KV_SPANS=1`) registers each dense span and sends one one-sided batch: 256 MiB in
  ~80 ms, 26.5 Gbit/s instead of ~5. But registering 32 Metal-backed spans per stream took 0.37-6.7 s, so TTFT got
  worse (16K 23.5-26.9 s); it stays off by default. Built only in `~/llama.cpp/build-rdma-trace`; the production
  `build-rdma-macos` and the router on 8090 were not touched.
- The Mac's own trace of that run: SEND 256 KiB post->hw p50 0.92 ms, RECV hw->poll p50 27 us / p99 197 us.

## 2026-10-20 (22:45) — features verified live on 0.593: credits, two-machine control QP, inline control; flap needs a cable

- **CQ credits (feature 3): `mlx_cq_credit_gate` PASS in both modes.** observe: one 128+64 QP attaches 192 of a
  256-entry CQ; a second is flagged (384 > 256) and still created; a burst of 100 signaled WRITEs reads
  outstanding 100 / high-water 100 and drains to 0; 40 posted receives count and a QP reset returns them; destroy gives
  the capacity back to 0. strict: the overcommitting QP is refused with ENOSPC (verbs used to turn every refusal into
  EIO; it now passes ENOSPC through) and the admitted one carries traffic with 0 stalls.
- **Control QP, two machines (feature 1).** `mlx_ctrl_isolation` is now portable: `-S` on the Spark (stock rdma-core,
  rocep1s0f1, GID 3) hosts three responder QPs, the Mac drives them over 192.168.100.2. 64 B control WRITE, 8 x 1 MiB
  bulk Mac->Spark at MTU 4096 (25.2 Gbit/s, payload verified on the Spark):

  | placement | p50 us | p99 us |
  |---|---|---|
  | idle | 6.25 | 13.75 |
  | shared QP | 2654 | 2661 |
  | own QP (shared or own CQ alike) | 24.2 | 46.1 |
  | idle, inline (`-I`) | 4.08 | 5.25 |
  | own QP, inline | 4.62 | 20.7 |

  The separate QP removes head-of-line blocking (58x, 128x with inline); its CQ does not matter. What is left is the
  control message's own DMA read queued behind the bulk reads: posting it inline (blue flame writes the WQE into the
  card, no DMA read at all) takes p50 under load to 1.13x idle. p99 stays 3.9x idle, so the plan's p99 criterion
  still fails; the tail is post->hw, in the card or on the wire. For llama.cpp's RPC layer: own QP and inline for
  control messages, both needed. Loopback numbers (6.4x) overstate it because loopback shares one PCIe link.
- **Link flap (feature 4) not proven yet.** `mlx_link_flap` (PAOS admin down, WRITE into the outage, IN-DOUBT, admin
  up, same QP and MR afterwards): firmware accepts `admin_status=down` but keeps `oper_status` up and the Spark sees
  nothing, most likely the card's KEEP_ETH_LINK_UP policy (not read back). The WRITE posted "into the outage"
  completed, as it should with the wire up. The tool now restores admin up and reports SKIP in that case; `-e` waits
  for an outage made outside (cable, or the Spark port set down, which needs sudo there).
- `sudo ip link set enp1s0f1np1 down/up` on the Spark does not drop the wire either: the Spark's carrier counters
  moved (carrier_down_count 21 -> 22, bond Link Failure Count 19 -> 20) but the Mac card's PHY counter (PPCNT group
  0x12, `link_down_events` at counter-set byte 0xC0) read 0 over the 945 s since its last clear, which covers the
  toggle, and no PORT_STATE_CHANGE arrived. Both cards keep the physical link up under an administrative down. Only a
  pulled cable (or a PTYS renegotiation) makes a real outage; feature 4 stays unproven until then.

## 2026-10-20 (22:30) — 0.593 live: port at 9022, MTU 4096 works, oversize path MTU refused at once

Verified on 0.593 (pid 27528, binary contains the PMTU strings; AppleEthernetMLX5 not running), loopback:
- Bring-up log: `PMTU oper 1522 -> 9022 (admin 9022, max 10000): RoCE MTU 4096`. Firmware applied the admin MTU
  immediately; no port cycle was needed. Raw PMTU read agrees: admin 9022, oper 9022.
- `mlx_limits`: `port mtu: max=4096 active=4096`.
- `mlx_chunk_resume` passes at path MTU 4096, 2048 and 1024 alike: 32 x 1 MiB, 17 proven, exactly 15 resent, bytes
  identical, 47% of an 11.3 ms clean transfer, QP reset 1.4-1.9 ms. Before this change 2048 and 4096 never completed.
- Refusal: PMTU lowered to 1522 through `rdma_access_reg` (now whitelisted), active MTU followed to 1024, and a QP at
  path MTU 4096 was refused at INIT->RTR in under a second (`MlxQP: QP[134] INIT2RTR refused: path_mtu 4096 B exceeds
  the port's 1024 B`; shim `-EMSGSIZE`, verbs `EINVAL`) instead of RETRY_EXC 15 s later; MTU 1024 still passed.
  PMTU restored to 9022, active 4096 again.
- Not yet run: Mac<->Spark at MTU 4096 on 0.593.

## 2026-10-20 (late) — the driver programs the port MTU, reports it honestly and refuses a path MTU it cannot carry

Source only; `check-host` passes, all 17 DEXT sources pass the DriverKit syntax check. Layouts from the Spark's
headers: PMTU local_port@0x08 max@0x20 admin@0x40 oper@0x60; PAOS local_port@0x08 admin_status@0x14 (1 up, 2 down)
ase@0x20; RoCE overhead 96 B (GRH 40 + UDP 8 + BTH 12 + XRC 4 + AtomicETH 28 + ICRC 4, `iboe_get_mtu`).

- **PMTU at bring-up.** `MlxRoCE::ConfigurePortMtu`, at the end of `Init`: target hardware MTU 9022 (the Spark's
  9000 plus mlx5e's 22), capped at `max_mtu`. Skipped when already there, so re-inits are idempotent. After the write
  `oper_mtu` is read back; if it lags, the port is cycled through PAOS down/up and polled for up to 5 s. A refused or
  unreadable PMTU is logged and bring-up continues at whatever MTU the port has. One log line states the result:
  `PMTU oper 1522 -> 9022 (...): RoCE MTU 4096`.
- **Honest active MTU.** `QueryPort` re-reads PMTU and returns `maxMtu` and the new `activeMtu` (largest IB MTU whose
  frame fits `oper_mtu - 22 - 96`; 1522 -> 1024, 9022 -> 4096) in what was the reserved byte after `gidType`, so the
  layout is unchanged and an older DEXT reads as 0 = unknown. Shim: `rdma_port_attr.active_mtu`; verbs:
  `ibv_query_port` takes `active_mtu` from it instead of copying `max_mtu`. `mlx_limits` prints both.
- **Refusal at INIT->RTR.** `MlxQP::ModifyQP` refuses a connected QP whose `path_mtu` exceeds the active MTU with
  `kIOReturnMessageTooLarge` and a log line naming both sizes; the shim maps it to `-EMSGSIZE` with its own message,
  verbs to `EINVAL` (rdma-core's answer for a bad attribute). Unknown port MTU skips the check.
- PMTU joins the `AccessReg` whitelist, so `rdma_access_reg(0x5003)` works under the diagnostic entitlement.

## 2026-10-20 (22:15) — first live run of the features on 0.592: resume passes, CQE timestamps exist, path MTU hangs

Running binary verified as 0.592 from `/Library/SystemExtensions/4C4AAD01…` (contains the IN-DOUBT strings). The
0.589 hot update had failed on a stale 0.586 "terminating for uninstall" record (sysextd: "unexpectedly found a second
extension with the same key blocking update"); reboot and takeover cleared it. All loopback, MTU 1024 unless noted.

- **CQE hardware timestamps are written on CX-4 Lx.** `MELONDMA_TRACE_WR=1 mlx_rtt_bench 64 20000`, unmodified
  binary: 21000 completions, `hw_timestamp_missing=0`, `clock_skew_clamped=0`. 64 B WRITE: post->hw 4.61 us,
  hw->poll 0.64 us p50. Trace cost about 0.1 us on p50 (5.46-5.58 off, 5.58-5.67 on); `MELONDMA_CQ_CREDITS=observe`
  5.62. Off is unchanged from before (0.547 was 5.96).
- **Chunk resume PASS.** `mlx_chunk_resume` (32 x 1 MiB, chunk 17 under a bad rkey): 17 proven, REM_ACCESS_ERR
  (vendor 0x8813) on 17, 14 flushed, QP RESET->RTS in 1.6 ms, exactly 15 resent, bytes identical, resend 47% of the
  11.4 ms clean transfer (ideal 47%). This is also the first live reuse of a QP after RESET, which the shim fix made
  possible.
- **Control isolation: a separate QP removes head-of-line blocking but not saturation queueing.** 64 B control WRITE
  under 8 x 1 MiB bulk at 23.6 Gbit/s: idle p99 7.5 us; on the bulk QP 2854 us p99, which is the 8 MiB queued ahead at
  line rate; own QP 48.4 us p99 (59x better), and its own CQ changes nothing (shared-cq 48.8). The plan's criterion
  (isolated p99 <= 2x idle) fails at 6.4x. The trace puts all of it in post->hw (~37 us), i.e. in the card/PCIe path.
  It is flat across bulk WR sizes from 16 KiB to 4 MiB, so the card does not arbitrate at WQE boundaries; it follows
  bulk throughput instead (10 us p50 at 14.7 Gbit/s, 23.5 at 22.2, 41.6 once saturated). On loopback both directions
  share one PCIe link, so the two-machine number is still owed before deciding anything about llama.cpp's RPC layer.
- **Path MTU above 1024 fails because the port MTU is firmware's default 1522, and the driver says 4096.** Raw
  ACCESS_REG through `rdma_dbg_exec`: PMTU `max_mtu=10000 admin_mtu=1522 oper_mtu=1522`. A RoCE frame with a 2048 B
  payload does not fit; 1024 + headers does. The driver never writes PMTU, `MlxRoCE::QueryPort` hard-codes
  `maxMtu = 5` and verbs_compat sets `active_mtu = max_mtu`, so every consumer is told 4096. Goodput at MTU 4096
  Mac<->Spark worked at 0.547, so PMTU was larger then; most likely inherited from AppleEthernetMLX5 before a takeover
  and lost to a reset since (not proven). The Spark side is at 9000 (`mac-rdma-bond`, rocep1s0f1 active_mtu 4096).
  `rdma_access_reg` returned EIO only because `MlxRoCE::AccessReg` whitelists registers and PMTU is not on the list;
  the shim maps that kIOReturnUnsupported to -EIO.
- **It is not a silent hang, it is a 15 s retry budget.** No frame reaches the responder (`rx_write` flat) while
  `local_ack_timeout` climbs ~1.8/s; RETRY_EXC (vendor 0x8115) arrives after 15.4 s at timeout 14 / retry 7. The
  firmware's ACK timer has a floor: timeout 10 and 14 give the same 15.4-15.6 s; retry 1 gives 2.7 s; timeout 18 with
  retry 1 gives 10.7 s. The earlier 12 s wait was simply too short. The QPC encoder matches the Spark's mlx5_ifc
  offsets bit for bit (ack_timeout 0x100, retry_count 0x38d, next_send_psn 0x3c8); raw QUERY_QP cannot confirm the
  live value because firmware wants the full output buffer (status 0x51) and DbgExec carries 128 bytes.
- Link state reads `unknown` (no port event since boot); the down/up path still needs a cable pull.
- The CQ overcommit warning fires on `mlx_qp_scale` (64-entry CQ, 64+64 queue): correct, but noisy for that tool.

## 2026-10-20 — features from the second paper pass: WR tracing, CQ credits, control QPs, chunk resume, link IN-DOUBT

Implements the in-tree parts of `docs/research/rdma-features-2-implementation.md`. Source only: `check-host` passes
(new `mlx_portable_tests` included), all DEXT sources pass the DriverKit syntax check, the new tools build and sign.
Nothing has run on the card yet. Feature 2 (pipelined KV) lives in llama.cpp / pd-bridge and is not touched.

Reading the code against the plan corrected three of its premises:
- `MlxQP.cpp` does not refuse a QP whose CQ is too small; it logs, per QP, and never sums the QPs sharing a CQ.
- The CQE has carried `timestamp_h/l` all along and the HCA clock is already calibrated (156250 kHz, 0.508).
  `cq_timestamp_format` only selects free-running vs real-time on newer parts; it is not needed to get a timestamp.
  Whether CX-4 Lx fills the field is still unmeasured: the trace counts zero timestamps as `hw_timestamp_missing`.
- Nothing quarantines on a missing CQE or a port flap. Quarantine comes from command timeouts, health and teardown.
  The real defect was smaller: every PORT_STATE_CHANGE, DOWN included, was published to clients as PORT_ACTIVE.

Shim (`librdma_shim`):
- **Per-WR trace** (SigmaTrace 2610.24328). Post stamps per ring slot (mach ticks, one read per post call), decoded
  CQEs split into post->poll, post->hw and hw->poll per operation class, log-linear histograms (12.5% resolution,
  `rdma_lat_hist.h`). The card clock is mapped to the host from `QueryHcaClock` samples every 200 ms on a utility
  queue, never on the poll path. `MELONDMA_TRACE_WR=1` traces every QP and prints summaries to stderr at QP destroy and
  device close, so unmodified consumers can be traced from the environment. API: `rdma_qp_trace_*`,
  `rdma_trace_set_sink`; verbs: `ibv_mlx5_qp_trace*`. Off costs one predicted branch per post and per CQE.
  Known bias: the driver samples the host clock after the low timer half returns, so the hw split is late by about
  one MMIO return trip; the sum is exact.
- **CQ credits** (dmaplane 2603.10030, `in_flight <= max_credits <= CQ depth`). Every CQ now knows the summed
  capacity of the queues completing into it and logs once when that exceeds its depth. `MELONDMA_CQ_CREDITS=observe`
  folds each QP's head/tail deltas into an outstanding count with a high-water mark (deltas, so a QP reset or a post
  outside the public entry points cannot drift it); `=strict` also refuses overcommitting QP creation and posts that
  would pass the depth. `rdma_cq_credit_query` / `ibv_mlx5_cq_credits`.
- **Control-class QPs** (2610.01380, CATS 2606.16924). `rdma_qp_set_control(qp, max_bytes)` refuses any WR with a
  larger payload (`EMSGSIZE`), so bulk data can never queue ahead of control messages on that QP.
- **QP reuse after RESET was broken on the direct path and is fixed.** 2RST makes the card and the driver count from
  zero; the shim kept its old heads, so the first post after recovery would ring the doorbell for N+1 WQEs over a
  zeroed ring. `rdma_modify_qp(... RESET)` now zeroes indices, per-slot metadata, trace stamps and both doorbell-record
  counters and republishes the shadow, as rdma-core's `mlx5_modify_qp` does. The existing recovery gate only ever
  went RTS->ERR->RESET and stopped, which is why this never showed.

Portable headers (`usermode/portable/`, C11, no verbs dependency, build on the Spark too):
- `melondma_credit.h`: dmaplane's window and watermark hysteresis, plus remote credit return as a running count the
  receiver RDMA-WRITEs into an 8-byte slot (16-bit epoch over 48-bit count, so a word from before a reconnect is
  ignored).
- `melondma_chunked.h`: a large WRITE as one WR per chunk with resume (SDR-RDMA 2505.05366, MRC 2606.18170). On one
  RC QP, success at posting position p proves 0..p, a real error at p proves 0..p-1, a flush proves nothing; after QP
  recovery only unproven chunks are posted again.

Driver:
- PORT_STATE_CHANGE decodes `event_sub_type` (EQE byte 3; codes read from the Spark's `linux/mlx5/device.h`: DOWN 1,
  ACTIVE 4, INITIALIZED 5, LID 6, PKEY 7, GUID 8, CLIENT_REREG 9). DOWN posts PORT_ERR and moves the link to IN-DOUBT;
  ACTIVE posts PORT_ACTIVE and logs `IN-DOUBT -> LIVE after N ms down`. No QP, MR or quarantine is touched either way.
  New selector `kMlxUCMethodQueryLinkState` (0x1075) returns the state and outage history; `rdma_query_link_state`,
  printed by `mlx_limits`. A separate selector rather than a longer runtime-status block, whose size check is strict.

Tools: `mlx_ctrl_isolation` (control 64 B WRITE latency idle / shared-qp / shared-cq / isolated under 1 MiB bulk,
criterion isolated p99 <= 2x idle p99, with the trace split when the control QP is separate) and `mlx_chunk_resume`
(32 x 1 MiB, chunk 17 posted under a bad rkey, QP recovered, expects exactly 15 resent and identical bytes).

## 2026-10-16 (18:52) — fourth live Stop on 0.585: no crash, FLR fallback works, Apple's driver races our Stop

Kernel log streamed to `~/Library/Logs/melondma-stop-test-4.log` so a panic could not erase it. Our DEXT did not
crash; clients detached; fence 1.4 ms. `QP[131] destroy refused with in-flight WQEs` twice: the reset-and-retry
ran, but a trusted QP's `DestroyQP` re-reads the client's shadow, which still showed the detached client's posts.
DMA quarantine followed, then the new fallback: `FLR before releasing the card` -> `PerformFlr: verified DMA
boundary` -> `card handed over clean` (120 ms). Cleanup then sent DESTROY_EQ (0x302) to the reset card, which
failed (fw_status 4) and re-entered quarantine.

AppleEthernetMLX5 was launched at 18:52:40.397, while our Stop still held the PCI device open (closed at .502),
and died on its own `Assertion failed: (!pciDev->Open(owner, 0)), function probe, AppleEthernetMLX5.cpp line 43`.
Nothing re-probed after our close; the card stayed orphan with no further kernel events.

Fixes in source (all 19 sources pass the DriverKit syntax check, not yet live):
- after a successful teardown `ResetQP`, `MlxQP::Free` clears `trustedFastPath` so `DestroyQP` stops reading the
  gone client's shadow;
- after the Stop FLR, EQs and the boot UAR are marked destroyed (`MarkDestroyedByTeardown`, as StableInitCycle
  does) and PD/XRCD/HCA state is cleared, so Cleanup only releases memory.
Open: a graceful Stop always outlasts Apple's probe, which asserts instead of retrying; the card has to be
re-probed (`mlx_rematch_probe probe`, root) after our close.

## 2026-10-16 (18:40) — kernel panic in AppleEthernetMLX5 after our Stop; teardown no longer quarantines on idle QPs

Third live Stop (`driver-release` 18:38:53 on 0.583): our DEXT did not crash this time (no report), the fence
fired in 1.3 ms, and AppleEthernetMLX5 was launched at 18:38:53.56. At 18:39:56 the Mac panicked: `Kernel data
abort`, far 0x0, panicked task `com.apple.DriverKit-AppleEthernetMLX5`. Symbolicated with atos against the
on-disk kernel (UUID matches) and the dext: `SetPowerState_Impl -> load -> startEQs -> AppleEthernetMLX5EQ ->
Cmd::exec -> CmdWorkEnt::waitFor (.cold.2)`, then a kernel call from that failure path faulted (kernel frames
stripped). Apple's first CREATE_EQ never completed.

Most likely cause, from the 17:57 Stop whose log survived: `fRoCE->Free() -> MlxQP::Free` asks `DestroyQP` to
destroy every QP, `DestroyQP` refuses a QP with posted-but-unconsumed WQEs ("destroy refused with in-flight
WQEs"; a receive queue nearly always has some), `Free` declared it unverified, the device entered DMA
quarantine (`QPS|0x83`, BME fenced) and Stop skipped TEARDOWN_HCA. The next owner then got a live, initialized HCA
whose firmware pages our exiting process released. The client cleanup that used to reset-and-retry such QPs no
longer runs since clients are detached, so this now hits every Stop with an idle receive QP. The kernel logs of
the panicked boot did not persist, so the 18:38 Stop's own path is inferred, not read.

Fixes (source, DriverKit syntax check passes for all 19 sources, not yet live):
- `MlxQP::Free`: on `kIOReturnBusy`, `ResetQP` (2RST flushes both queues) and retry `DestroyQP`.
- `Stop_Impl`: if teardown still ends in DMA quarantine with the BAR alive, `PerformFlr()` before releasing the
  card, then release the retained pages. Only a verified FLR ends firmware DMA ownership; handing the card over
  without it is what the next driver tripped on.

After the panic reboot our extension is gone (the deactivation completed at boot) and AppleEthernetMLX5 owns the
card cleanly; getting MelonDMA back is release -> reboot -> takeover.

## 2026-10-16 (late night) — 0.581 Stop: clients detach cleanly; the bundle must outlive fRoCE->Free()

Second live Stop (`driver-release` 18:06:23 on 0.581, ace-serve and `mlx_fence_probe --wait` attached): the log
shows `detached 2 user client(s) before verbs teardown`, the fence fired 1.3 ms after the last alive sample, and no
client Stop crashed. The driver itself then died in `fRoCE->Free() -> MlxQP::Free -> DestroyQP ->
RefreshFastPathStateLocked` (report 18:06:24): the detach had already returned each client's doorbell bundle,
and QP teardown reads the trusted QP's DB record and shadow out of that bundle's memory. A bug of the previous
change, not of Stop.

Fix: `DetachFromCore(void **bundleOut)` hands the bundle to the driver instead of freeing it; the driver keeps
them in `fDetachedBundles` and frees them with `MlxFreeDetachedBundles()` right after `fRoCE->Free()` in Stop and
in Cleanup, while the UAR pool still exists. All 19 DEXT sources (incl. regenerated iig impls) pass the DriverKit
syntax check. Not yet exercised live.

## 2026-10-16 (night) — verified on 0.579; Stop got further and exposed a client use-after-free

0.579 checks: `mlx_qp_scale` on the build libraries 1.87M op/s at 16 lanes (1.17-1.21M at 8); Mac->Spark 64 B
WRITE t_typical 5.79 us, one poll 22 ns; goodput 26.97 / 26.95. The fence fired for real twice: ace-serve logged
`driver gone, 1 UAR window(s) fenced` when the release killed 0.578, and `mlx_fence_probe --wait` saw a
`driver-release` 1.3 ms after its last alive sample.

That `driver-release` was the first live Stop since the `StopInterrupts` fix. It no longer aborts at the top:
`Stop — graceful teardown`, BAR accessible, then a DMA quarantine (reason 0x51505383, "unverified firmware
object", so TEARDOWN_HCA was skipped and 4471 pages retained). The process still died, now with SIGSEGV in
`MlxRoCE::DestroyQP` from `MlxUserClient::Stop -> Cleanup -> ReleaseOwnedResources` (report 17:57:31): each user
client cached a raw `fRoce` pointer, the driver's Stop deleted that object, and the client's own Stop arrived
afterwards on its own queue.

Fix: the driver keeps a registry of live user clients (`RegisterClient` from the client's Start,
`UnregisterClient` at the top of its Cleanup) and `DetachClients()` runs in Stop and Cleanup right after
`StopInterrupts`, before any verbs object is freed. `MlxUserClient::DetachFromCore` takes the client's method
lock, drains the data path, drops its ownership tables without issuing firmware commands (`fRoCE->Free()` issues
them), returns the doorbell bundle while the UAR pool still exists, and marks the client detached: every later
method returns `kIOReturnNotAttached`, and its Cleanup finds nothing left to free. Lock order is registry lock,
then client method lock; a client never holds its method lock while touching the registry. All 17 DEXT sources
pass the DriverKit syntax check with regenerated iig headers. Not yet exercised live.

Still open: `ReinitFw` / `StableInitCycle` / the phase-2 rebuild also replace `fRoCE` under other clients' feet.
They run inside a privileged client's own method, so detaching every client there would self-deadlock on that
client's lock; they need a variant that skips the caller. Diagnostic-only paths.

## 2026-10-16 (evening) — getenv was the multi-lane ceiling; Stop no longer aborts

**Poll path.** A `sample` profile of a busy-polling `mlx_lat` put 77% of `ibv_poll_cq` inside `getenv`:
`rdma_poll_cq` read `MELONDMA_DIRECT_CQ` on every call, and libc's `getenv` takes a process-wide environment lock
before scanning the environment. Every polling thread queued on that one lock. It is now read once per process,
together with the post-path switches (`MELONDMA_POST_BATCH`, `MELONDMA_DEBUG_WQE`, `MELONDMA_DEBUG_POST`) and
`MELONDMA_HW_CQ_EVENT` in `ibv_req_notify_cq`. One poll: 78 -> 21-23 ns. `mlx_qp_scale` 64 B, same card, A/B in
alternating rounds against the 0.578 build libraries:

| lanes | before (op/s) | after (op/s) |
|---:|---:|---:|
| 1 | 177-183k | 175-184k |
| 4 | 625-627k | 680-683k |
| 8 | 733-770k | 1.17-1.21M |
| 16 | 485-519k | 1.86-1.88M |

The 1/n fall past eight lanes recorded in DEEP-ANALYSIS §3 as "the benchmark measures the host" was this lock.
Single-lane Mac->Spark latency is unchanged (t_typical 5.92-6.00 us, post_p50 0.50-0.79 in both arms): one
thread never contended, and the wire dominates the wait.

**MR activation.** `ibv_post_send`/`ibv_post_recv` no longer take `mr_cache_lock` and walk the whole MR cache on
every post: a context generation counter is bumped when an indirect MR that needs activation enters the cache,
and a QP walks only when it is behind. The walk restarts from the head after dropping the lock instead of
following `entry->next` of an entry that may have been evicted meanwhile (use-after-free).

**Stop.** `StopInterrupts` called `WakeupWithOptions` on the completion and command wait queues directly from
`Stop_Impl`; DriverKit asserts that it runs on the owning queue and aborted the process before `TEARDOWN_HCA` and
the page reclaim. Both dext crash reports on record (2026-10-14 18:29, 2026-10-16 11:44) are that stack. The
wakeups now run inside `DispatchSync`, like every other wakeup in the driver. Not yet exercised by a live Stop.

**Errors.** verbs maps shim post results through one `post_errno()` and keeps `ENODEV` distinct.

## 2026-10-16 (later) — the shim fences a device whose driver is gone

Clients map UAR pages that are windows into the card's BAR, and nothing told them when the DEXT died or the
card moved. A late blue-flame store then hit a dead or reassigned PCIe window, which Apple silicon reports as a
kernel panic (the 2026-10-15 `LLC Bus error ... NCWR` from ace-serve), and twice today ace-serve was left holding
mappings from a previous driver instance after a restart.

librdma_shim now registers `kIOMessageServiceIsTerminated` interest on the driver service for every open device,
on a private dispatch queue (no run loop needed). On termination `rdma_device_fence()` marks the device dead and
swaps each UAR window for anonymous memory with `mmap(MAP_FIXED)`, only after `mach_vm_region` confirms the range
is still the IOKit mapping, so a store that already passed the check lands in RAM. Posts return `-ENODEV`, the two
MMIO writers skip the store, and verbs passes `ENODEV` up instead of `EIO`. Fenced slots are not unmapped by the
shim: the kernel deallocates the range itself when the connection closes (observed: the next client's window
lands on the same address). New API: `rdma_device_alive()`, `rdma_device_fence()`.

`build/mlx_fence_probe` (`make fence-probe`) checks it on live hardware without disturbing the driver: IOKit
mapping before, RAM after with stores reading back, `alive=0`, and a fresh client mapping normally afterwards —
PASS on 0.577. `--wait SECONDS` watches a mapped device across a real DEXT restart; that run, and consumers that
reopen on `ENODEV`, are still to do. The window between the driver dying and the notification arriving is not
measured yet.

## 2026-10-16 — USB4 enclosure: both directions at the Gen3 x4 wall, MRRS 4096 by default

The card moved from the Wavlink UTE02 (Thunderbolt 3, Alpine Ridge) to an ADTLINK UT4G (ASMedia ASM2464, USB4
40 Gb/s). Still Gen3 x4, still 128 B max payload on every bridge. MCDMA's 4 MiB QD1 MTU 4096 recipe, 3 rounds,
byte-checked: into the Mac 26.91 / 26.96 Gbit/s (was 23.0 / 23.1), out of the Mac 24.50 / 24.45 (was 21.2 / 21.2).

MPCNT write stalls dropped from 76-83% to 0%, so the tunnel no longer starves the card of credits. Into the Mac
the card still pauses the Spark because the link itself is full: Gen3 x4 with 128 B TLPs and 3DW headers carries
27.25 Gbit/s of payload before DLLPs, measured 26.96-27.06 at 1-4 QPs. Out of the Mac a single QP is held by the
card's per-QP read pipeline (2 QPs 26.16, 4-8 QPs 26.34), and here **MRRS now matters**, unlike on Thunderbolt 3:
512/1024/2048/4096 give 24.49/24.79/24.85/25.10 at 1 QP and 26.34/26.69/26.87/26.97 at 4 QPs. 4 KiB latency is
unchanged by MRRS, all four cells within 0.08 us. Both directions at once (two pairs, 4 QPs): 25.57 out + 25.82 in.

`Start` now installs MRRS 4096 as the override (`kMlxDefaultMrrsBytes`), after reading the Device Control value
IOPCIFamily programmed, so `mlx_mrrs restore` still returns to macOS's 512 and the override is re-applied after
every FLR as before.

## 2026-09-21 (verified) — the host-MTT path works, and the ceiling moved from 240 MiB to 504 MiB

All four arms of `mlx_umr_mr_probe` pass, byte-compared, and the `QUERY_MKEY` readback records nothing, so the
card holds the key exactly as the driver asked. The loopback write (first page of the MR into its last, so
both ends of the MTT are exercised) is correct at 4, 16, 64, 240, 256, 384 and 504 MiB. No quarantine, no
recorded failure, card healthy throughout, 864 MiB pinned at peak across one run.

The old 240 MiB ceiling is gone. The new one is exactly where the code says it should be: a single UMR's
`xlt_octowords` is 16 bits, so 65,535 octwords, 131,070 entries, 511.99 MiB. 504 MiB registers and passes the
byte check; 512 and 520 MiB are refused before anything is created, reported as `stage=mtt_octwords`
(`kIOReturnNoSpace`) and `errno 7` at the caller. That is an understood boundary rather than a discovered
one, and lifting it means chunking the MTT across several UMRs with `xlt_offset` /
`MLX5_UMR_TRANSLATION_OFFSET_EN`, which is what Linux's `_mlx5r_umr_update_mr_pas` does in its post-per-buffer
loop.

`RDMA_MAX_DIRECT_MR_BYTES` went from 192 to 384 MiB. It only sizes the children of the opt-in indirect
composition — a single `ibv_reg_mr` is tried directly first and reaches 504 MiB without it — but its comment
was reasoning from the CREATE_MKEY mailbox, which stopped being the constraint, and 240 children now describe
90 GiB instead of 45.

Summary of the three defects this path had, all in the same buffer and all fixed: the mkey was created in a
protection domain its publishing QP did not share (and this card will not move a PD by UMR, so the QP moved
instead); the MTT was written host-endian into a field the card reads big-endian; and the entry count was not
rounded to the 64-byte unit the card copies translations in.

## 2026-09-21 (last) — the card ignores MLX5_MKEY_MASK_PD, so the UMR QP moves to the client instead

`QUERY_MKEY` answered in one line: `stage=umr_verify card_pd=16 mismatch=pd`. One field, and it is the one
field the WQE explicitly asked to change. Everything else the mask claimed landed: the free bit cleared, and
`start_addr`, `len`, `log_page_size`, `translations_octword_size` and local read all read back as the driver
set them. So the mask is being honoured — at the offset the card expects, with the mkey context laid out the
way it expects — for every bit except `MLX5_MKEY_MASK_PD`, which this ConnectX-4 Lx silently drops. There is
no capability bit that advertises this (the ones that exist cover entity size, atomic and indirect mkeys), and
the UMR still completes with success, so nothing but a readback would have shown it.

That makes Linux's arrangement unavailable here. `mlx5_ib` runs one UMR QP in a dedicated `umrc.pd` and lets
the enable UMR carry each key into its user's domain; on this card that move never happens, and a key left in
the driver's domain is refused for every access by a client QP — which is exactly the pair of syndromes the
probe found, `LOCAL_PROT_ERR` as a source and `REMOTE_ACCESS_ERR` as a target.

So the QP comes to the client instead of the key coming to the driver. The internal UMR machinery is now one
set per protection domain — PA mkey, CQ and RC QP, all created in that client's PD, with the loopback RoCEv2
GID shared across them — held in four slots and built on first use. A large registration from a fifth
simultaneous domain is refused (`stage=umr_slots`) rather than served with a key the card would reject. The
free mkey goes back to being created in `req->pd`, and the UMR WQE still sets `MLX5_MKEY_MASK_PD` to the same
value it already holds: a no-op on this card, correct on one that honours it, and the readback now reports
`card_pd` and `asked_pd` side by side so the next reader never has to guess whose domain a number is.

`make check-dext` compiles clean. Unverified on hardware at the time of writing.

## 2026-09-21 (later still) — the PD fix cleared registration, and the key is still refused for every access

With the three fixes in, every size registers: 1, 4, 64 and 240 MiB, no failures recorded, no quarantine,
card healthy, `dma: peak=309 MiB`. That is as far as registration goes, and registration was never the
question.

`tools/mlx_umr_mr_probe` is the new discriminator. `mlx_large_mr_dma` uses one MR for both ends of a loopback
RDMA_WRITE, so a failure there cannot separate a key that will not be read locally from one that will not be
written remotely. The probe registers a small MR (below the large-MR boundary, so an inline-PAS key) and a
large one (host MTT published by a UMR) and runs the four combinations, each with its own completion status,
vendor syndrome and byte comparison. A failing arm puts the QP in ERR, so `MELONDMA_PROBE_ARM` runs one at a
time.

| arm | result |
|---|---|
| small -> small | ok (the control: the harness works) |
| large -> small | `LOCAL_PROT_ERR`, syndrome 0x04, vendor 0x52 |
| small -> large | `REMOTE_ACCESS_ERR`, syndrome 0x13, vendor 0x88 |
| large -> large | `LOCAL_PROT_ERR`, syndrome 0x04 |

Both sides refuse the key: the requester will not read through it and the responder will not write through it.
That is not a translation defect — a wrong MTT entry moves data to the wrong place or trips on one page, it
does not make a key invalid for every access from both directions. It is a blanket refusal, and the two
things that produce one are a protection domain the QP does not share and an mkey still in its `free` state.
`MELONDMA_MR_VERBOSE=1` shows both MRs described with 4 KiB pages (1024 and 256 entries), so the page-size
picker is not the variable either, and 1024 entries is already a multiple of eight.

The card's own view is the only thing that separates those two, so `RegMR` now reads the key back with
`QUERY_MKEY` straight after a successful UMR and compares what the card holds against what the driver asked
for: the free bit, the PD, local read, `log_page_size`, `start_addr`, `len` and
`translations_octword_size`. A disagreement is recorded through the existing stage channel as
`stage=umr_verify card_pd=<n> mismatch=<fields>`; agreement records nothing, so a quiet line means the card
and the driver hold the same key and the fault is somewhere else entirely. Offsets taken from
`mlx5_ifc_query_mkey_out_bits` (MKC at bit 0x80) and `mlx5_ifc_mkc_bits` in the Spark's own header.

Ruled out along the way: there is no firmware capability that forbids moving a PD by UMR — the caps that do
forbid things are `umr_modify_entity_size_disabled`, `umr_modify_atomic_disabled` and
`umr_indirect_mkey_disabled` — and the UMR control and mkey segments in this driver match Linux's
`mlx5_wqe_umr_ctrl_seg` and `mlx5_mkey_seg` field for field, so the `mkey_mask` is being read from the offset
the card expects.

## 2026-09-21 (latest) — what the card was actually refusing: the UMR's protection domain

The instrumented CQE named it in one line: `stage=umr_cqe wc_status=12 vendor_syndrome=0x7806`, which is
syndrome `0x06` and vendor syndrome `0x78`. Syndrome `0x06` is `MW_BIND_ERR` — not a bad translation, not a
length mismatch, not an access violation: a refusal to modify the key at all. That narrows the cause to the
handful of checks the card runs before it looks at the MTT, and one of them was failing by construction.

A UMR may only touch an mkey that shares the posting QP's protection domain. The free mkey was created in
the client's PD (`req->pd`) while the internal UMR QP lives in the driver's own (`s->core->GetPd()`), so
every UMR was asking to modify a key in a domain it had no business in. Linux has a whole dedicated PD for
this — `dev->umrc.pd`, which its UMR QP and all of its cache mkeys are created in — and its enable UMR is
what moves a key into the user's PD: `mlx5r_umr_final_update_xlt` always ORs `get_umr_update_pd_mask()` into
an enable's `mkey_mask`, and `mlx5r_umr_set_update_xlt_mkey_seg` writes the target `pd` into the mkey
segment. Read from `drivers/infiniband/hw/mlx5/umr.c` at v6.17, with the mask bits and the segment layout
checked against the Spark's own `include/linux/mlx5/device.h`, not from memory.

So the driver now does the same thing: `mlxEncodeCreateMkeyFreeMtt` is called with the driver's PD, and the
UMR WQE carries `MLX5_MKEY_MASK_PD` plus the client's PD in `flags_pd`. Because Linux couples the PD and
access groups in one mask (an enable updates both or neither), the WQE also claims `MLX5_MKEY_MASK_LR` and
sets local read unconditionally, as `mlx5r_umr_set_access_flags` does. `PAGE_SIZE` still stays out of the
mask: ConnectX-4 Lx refuses it (`umr_modify_entity_size_disabled`), which is what the first version of this
path learned the hard way.

Two further defects in the same buffer, found while reading it against the kernel and fixed in the same pass
— neither could have produced `MW_BIND_ERR`, and both would have been the next failure:

- **The MTT was written host-endian.** `struct mlx5_mtt` is a `__be64` ptag, and the inline CREATE_MKEY path
  reaches that layout through `mlxSetBits`; the host-MTT path stored `pas[i] | 3` natively, which on this
  little-endian Mac describes a completely different set of pages.
- **The entry count was not rounded to the card's copy unit.** UMR moves translations in 64-byte units
  (`MLX5_UMR_FLEX_ALIGNMENT`, applied by `mlx5r_umr_get_xlt_octo`'s `ALIGN`), so the octword count must be a
  multiple of four — eight 8-byte entries. `RegMR` now rounds up and zero-fills the tail (the padding sits
  past the mkey's length and is never translated), `mlxEncodeUmrMttWqe` refuses a misaligned count outright,
  and the MTT buffer is explicitly zeroed because `IOBufferMemoryDescriptor::Create` does not promise it.

Unverified on hardware at the time of writing: the host checks pass and the reasoning is the kernel's own,
but only a registration above 1.875 MiB on the bench settles it.

## 2026-09-21 — instrumenting the host-MTT + UMR path

The large-MR path in the tree is no longer the inline-PAS one these notes were arguing with: registrations
above 480 x 4 KiB now go through host MTT plus an internal UMR QP (`MlxMR::EnsureUmrState` builds a PA mkey,
a loopback RoCEv2 GID, its own CQ and an RC QP raised to RTS against itself). On the bench that path refuses
everything above the small-MR boundary: 1 MiB registers, 4 MiB comes back `IOError`, 64 and 240 MiB
`NotReady`, with no quarantine, the card healthy, firmware answering commands and never asking for pages.

Fifteen failure returns in that path share four kern_returns between them, so the code alone cannot say
which step gave up, and a DEXT's `IOLog` is not readable on this machine. `MlxMR::NoteStage` now records the
stage and the kern_return of the last failed large registration (stage in the high byte),
`MlxPCIDriver::NoteMrFailure` keeps it, `QueryRuntime` reports it (runtime ABI v4, 152 bytes), and
`mlx_limits` prints `last large-MR failure: stage=<name> kr=0x...`. The stages are the ones a reader of
`EnsureUmrState` would name: `umr_roce`, `umr_pa_encode`, `umr_pa_mkey`, `umr_gid`, `umr_cq`, `umr_qp`,
`umr_rts`, then `mtt_octwords`, `umr_state`, `mtt_buffer`, `mkey_encode`, `mkey_exec`, `umr_post`,
`umr_cqe`, `umr_timeout`.

## 2026-09-21 (later) — the instrument answered, and two of my own changes came back out

The post-mortem counters earned their keep on the first run: `page_requests_seen=0` through a stalled
command. Firmware never asked for ICM pages, so the page-starvation theory is dead, and with it the reason
for serving page requests from inside every command wait. That call is gone; all it did was put a second
command in flight beside the one being waited on. The one-shot drain after a command has already missed its
deadline stays, because it costs nothing until something is already wrong.

The same run showed the price of the other change. With the segment page-size picker live, the driver
refused a **4 MiB** registration — firmware status 4, bad resource — where the 4 KiB path had been
registering 240 MiB without complaint. The picker is correct on paper, has host tests, and never actually
produced a coarse page for a real buffer (every successful registration logged 4 KiB), so it is now unused:
`RegMR` asks for a coarse page when the mapping arrives in one piece and takes 4 KiB when it does not. The
helpers and their tests stay for whoever explains the firmware's answer.

What this leaves, measured rather than assumed: a single registration tops out near 240 MiB because one
CREATE_MKEY carries about 65,500 4 KiB addresses; about five of those can be held at once, some 1.2 GiB,
before `CreateMemoryDescriptorFromClient` refuses; the pinned-byte ceilings and their entitlement are no
longer what binds; and a device that stops serving now says why, which is how both of these were found.

## 2026-09-21 — the page theory did not survive its own test, so the driver now carries its post-mortem

Serving page requests from inside the command wait did not change the outcome: the sixth 240 MiB
registration still ended in `'CMDT'`, with five held (1,200 MiB) and the pin already charged, so it is the
CREATE_MKEY that stalls, not the pinning. Two rounds of that were enough — the missing piece was never a
theory but a measurement, and a quarantined DEXT cannot log on this machine.

`QueryRuntime` (ABI v3) therefore reports two more facts, and `mlx_limits` prints them as
`commands: last_timeout_opcode=0x... page_requests_seen=...`:

- **`pageRequestsSeen`** counts every PAGE_REQUEST event ever decoded. If it is zero when a command has
  stalled, firmware never asked for ICM pages and the page path is not the fault at all; if it is non-zero,
  the question becomes whether the answer arrived in time.
- **`lastCmdTimeoutOpcode`** names the command that gave up, so "something timed out" stops being a guess.

The two changes from the page theory stay, because both are correct regardless of what the next run says: a
command wait that polls the async EQ and drains page requests answers firmware in a window where nothing
else does, and a command that has not answered gets one page-served second chance before the device is
fenced for every client on it.

## 2026-09-20 (fourth hardware run) — the wedge had a name: firmware was waiting for pages

The quarantine reason added an hour earlier answered the question on its first use. Five 240 MiB
registrations held fine (1,200 MiB pinned, released cleanly); the sixth returned `EIO` and
`mlx_limits` then read `quarantine: ACTIVE reason=0x434d4454 'CMDT' retained=2 objects / 240 MiB
bme_fenced=1` — a **firmware command timeout**, not a memory or quota refusal.

That is the mlx5 trap: a CREATE_MKEY describing 240 MiB at 4 KiB needs 61,440 translation entries, and
firmware asks for the ICM pages to hold them through a PAGE_REQUEST event **while the command it is already
working on is outstanding**. Nothing answered during that window — `DrainPendingPageRequests` was only
called from bring-up, reset and the runtime-page gate — so firmware waited for pages, the driver waited for
firmware, and five seconds later the command timed out and quarantined the device. Every unexplained "the
card is healthy and refuses every new object" of the last two days was this.

The command wait now services page requests: `MlxPCIDriver::ServicePageRequests()` drains them, called
from the wait loop on every other slept millisecond and never for MANAGE_PAGES itself. It cannot deadlock
on the command it is waiting for, because MANAGE_PAGES has had its own command slot since the slot work of
2026-09-08, and the drain is already nested-safe.

Also: `Tests/test_abi_properties.c` now expects the runtime response at 136 bytes and ABI version 2, which
is what the release build's `check-host` caught before it would have shipped.

## 2026-09-20 (third hardware run) — what actually bounds a registration, and a device that can say why it stopped

Driver 0.554 measured the thing the earlier rounds could only argue about. `MELONDMA_MR_VERBOSE=1` prints
the page the driver described each registration with, and the answer is 4 KiB every time: **128 MiB
registers as 32,768 entries, 240 MiB as 61,440, and 256 MiB is refused**, because one CREATE_MKEY carries
about 65,500 addresses. Coarse pages never engage on this bench, and not because of the code added last
round: firmware needs the client address and the IOVA the IOMMU hands out to share their offset inside the
page, and a plain mapping on this machine is congruent only at 4 KiB. So the working single-MR ceiling here
is about 240 MiB, set by the command mailbox, not by anyone's pinned budget. Forcing the client address to
2 MiB made it worse, not better (128 MiB then failed too), which is the clearest evidence that the
constraint is congruence rather than alignment.

Holding several at once works: **five 240 MiB registrations, 1,200 MiB pinned together**, and the sixth was
refused by `CreateMemoryDescriptorFromClient` with `kIOReturnUnsupported` — as is any single range of
2 GiB. A consumer that wants a multi-gigabyte arena registered therefore registers it in pieces of about
240 MiB, and something near 1.2 GiB per user client is where this platform stops.

**The device can now say why it stopped serving.** Two of these runs ended with the card healthy by every
counter, answering queries, and refusing every new object with `kIOReturnNotReady` — a DMA quarantine, whose
reason only ever went to `IOLog`, which does not reach the unified log on this Mac. `EnterDmaQuarantine`
now records its four-character reason and the time, `QueryRuntime` reports both (runtime ABI v2), and
`mlx_limits` prints the pinned totals and `quarantine: ACTIVE reason=0x... 'MRTO' retained=...`. The next
wedge will name itself instead of being guessed at.

## 2026-09-20 (second hardware run) — a refusal must stay a refusal

With driver 0.553 (large pages for fragmented mappings, the token-slot guard) `mlx_pin_probe` still
registered 256 MiB and refused more, and the run ended with the card healthy by every counter but answering
`alloc_pd` with `kIOReturnNotReady` again. Three facts came out of it.

**A single registration above about 1 GiB is not ours to give.** `CreateMemoryDescriptorFromClient` answers
`kIOReturnUnsupported` for a 2 GiB range, so one MR over a 2 GiB arena cannot be built on this platform
however the driver describes it. Anything larger has to be several registrations.

**The fallback composition, not the refusal, is what took the device down.** An indirect (KLM) mkey is
unusable until a UMR on a live QP activates it, and `verbs_compat`'s fallback builds one from children while
holding no QP at all. A composition that fails half-built leaves MRs the client then cannot deregister, and
that path ends in `EnterDmaQuarantine`. It is now opt-in (`MELONDMA_INDIRECT_MR=1`): by default a
registration too large for one key is refused outright, and the caller registers in pieces. A refusal that
leaves the device working is worth more than a composition that sometimes does not.

**The driver now says how it described a registration.** `mlx_reg_mr_resp`'s reserved word carries the MTT
page shift (12 = 4 KiB, 21 = 2 MiB), the shim passes it on in `rdma_mr_attr_resp.page_shift`, and
`MELONDMA_MR_VERBOSE=1` prints it per registration. Whether coarse pages engaged for a given buffer is the
one thing these runs could not tell us, because a DEXT's `IOLog` does not reach the unified log on this
machine. `tools/mlx_pin_probe.c` also aligns its buffer to 2 MiB now, since a coarse page can only describe
a mapping whose segments share the client address's offset within that page.

## 2026-09-20 (after the first hardware run) — large pages for fragmented mappings, and never quarantine over a bookkeeping slot

The raised ceiling was not enough on its own: with 8 GiB allowed, `build/mlx_pin_probe` still registered
256 MiB and refused 1 GiB. Two things were in the way, and the second one took the card out of service.

**A fragmented mapping was always described at 4 KiB.** `RegMR` picked a coarse MTT page only when the
IOVA came back as one range; anything else fell back to `MLX_MTT_PAGE_SHIFT`, so 1 GiB needed 262,144 page
addresses and 2 GiB needed 524,288, while one CREATE_MKEY carries about 65,500 (`MLX_CMD_MAX_INPUT_SIZE`
is 524,304 bytes). Every large registration therefore failed with `kIOReturnNoSpace` (E2BIG to the client)
however much the client was allowed to pin. A DART mapping arrives as up to 32 segments, and a segmented
mapping can use a large page whenever each segment carries the same page offset as the client address it
maps and each segment but the last ends on a page boundary — the same rule MCDMA describes for its own
registrations. `mlxPickSegmentMttPageShift` and `mlxBuildSegmentPasShift` (both in `MlxSafety.hpp`, both
host-tested in `Tests/test_safety.cpp`) do that, and `RegMR` now asks for the largest page either kind of
mapping allows. At 2 MiB pages a 2 GiB buffer needs 1,024 entries instead of 524,288.

**A registration that could not be named took the whole device down.** A client has 512 token slots per
object type. `RegMR` created the MR first and asked for a token afterwards; when none was left it had to
undo the registration, and `DeregMR` failing there calls `EnterDmaQuarantine`, which fences bus mastering
and leaves the card serving nobody until a reset. That is what happened during the first run of this
work: the userspace fallback was still chunking a 1 GiB buffer into ~1.9 MiB children, ran past 512 MRs,
and the device went to quarantine — healthy by every counter (`health=0`, HCA clock exact), answering
queries, refusing every `alloc_pd` with `kIOReturnNotReady`. Both `RegMR` and `RegMRIndirect` now check for
a free slot before they create anything, so the client gets `kIOReturnNoResources` and the device keeps
working. The undo path stays as the backstop it was meant to be.

**The userspace fallback was also badly sized.** `RDMA_MAX_DIRECT_MR_BYTES` was 480 x 4 KiB, capping a
fragmented registration at about 450 MiB no matter what the pinned budget said; it is now 192 MiB, which is
what one CREATE_MKEY can describe with room to spare, and `verbs_compat` falls back to the chunked
composition on `ENOMEM` as well as `E2BIG` (both mean "too large in one piece"). With large pages in the
driver this path should now be rare rather than the rule.

## 2026-09-20 — pinned-memory ceiling for entitled clients, and what inline is worth

**Inline on a one-sided write is worth 2.4 us on this link, and it already worked.** The provider has
accepted `IBV_SEND_INLINE` on RDMA_WRITE and RDMA_WRITE_WITH_IMM for a while (`mlxEncodeRcInlineWqe`
encodes ctrl + raddr + inline segment), so the payload rides in the WQE and the card never DMA-reads it
through the Thunderbolt tunnel. Measured Mac -> Spark with `tools/mlx_lat`, 3,000 iterations, MTU 1024,
median of three runs: a 64-byte WRITE takes **4.04 us inline against 6.42-6.50 us**, an 8-byte WRITE
**3.88-3.96 against 6.38-6.50**; the post itself drops from 0.75 to 0.46-0.50 us and the completion wait
from 5.75 to 3.46. That is the tunnel's DMA read (about 2.2 us) removed, and it is why both split-inference
daemons should inline their 8-byte control words. Ash Hart's MCDMA implements inline for RDMA but has it
marked as not yet exercised on hardware; this is the number it is worth on a Thunderbolt path.

**An entitled client may now pin more than 512 MiB.** The per-client ceiling was a flat
`MLX_UC_PINNED_BYTES_PER_CLIENT` of 512 MiB and the device ceiling 1 GiB, and neither moved with
`com.melondma.rdma.entitlement`, which raises the QP/CQ/MR/MW counts. A consumer that registers its
destination arena once — so the card writes straight into it instead of into staging windows that are then
copied — pins that arena for its lifetime, and those arenas are of the order of gigabytes (the GLM-5.3
handoff daemon maps 2 GiB of shared memory; a KV transport's ring is comparable). So an entitled client now
gets `MLX_UC_PINNED_BYTES_PER_CLIENT_ENTITLED` (8 GiB), ordinary clients keep 512 MiB, and the device
ceiling rises to 16 GiB, which only bounds every client together. `QueryRuntime` reports the client's own
effective limit, so `ibv_query_device`'s `max_mr_size` and the MR cache follow it.

**The MR cache is now capped on its own.** It sized itself at three quarters of the client's pinned budget,
which with the new ceiling would have let deregistered regions hold 6 GiB wired. It is capped at 384 MiB
(`MELONDMA_MR_CACHE_MB` overrides), because a client trusted with a large budget wants it for the arena it
is registering, not for regions it has already released.

**`tools/mlx_pin_probe.c`** registers a list of sizes and prints the reported ceilings with the outcome of
each; `build/mlx_pin_probe` is signed with the entitlement, so running it unsigned is the ordinary-client
case and running it as built is the entitled one.

## 2026-09-19 — v0.7.0: device identity, rdma-core device attributes, MRRS control, mcdma-dsv41 backend

**QUERY_DEVICE reported part 0 and firmware 0; fixed.** `ibv_query_device` returned
`vendor_part_id=0` and `fw_ver=0`. The shim and `verbs_compat` copied what the DEXT sent, and the
DEXT sent zeros: `QueryHcaCaps()` cleared `MlxHcaCaps` with a `memset` and never set `fwRev`
again, and the vendor block was filled only by `MlxHCAConnectX4::LoadCaps()`, which nothing
calls. `QueryHcaCaps()` now reads the firmware version from the initialization segment (layout
checked against the Spark's `mlx5_init_seg`: `fw_rev` minor high / major low, subminor in
`cmdif_rev_fw_sub`), encodes it as mlx5_ib does (`major << 32 | minor << 16 | subminor`,
`MlxHcaCaps::fwRev` widened to 64 bits), and fills vendor `0x15b3`, the PCI device id and the
revision byte. After an FLR the same function re-reads them. One log line:
`QUERY_HCA_CAP: fw X.Y.Z device 0x1015 rev ..`. Readback on the live card: part `0x1015`,
firmware `14.22.1002`. The client that exposed it was MCDMA's `verbs_peer`, which refuses a
device whose part it does not recognise.

**`ibv_device_attr` now follows rdma-core — ABI change.** Names, types and order match
rdma-core 50.0 (checked on the Spark): `fw_ver` is the `char[64]` string `"14.22.1002"`, formatted
like rdma-core's mlx5 provider; `max_mr_size` is 64-bit and reports the client's pin limit
(512 MiB) instead of the max message size truncated to `int`; the missing fields exist and carry
what the driver can honour — `device_cap_flags` (SYS_IMAGE_GUID, RC_RNR_NAK_GEN, PORT_ACTIVE_EVENT
from the ABI, MEM_WINDOW when MWs exist: `0x21c00` live), `atomic_cap` (`IBV_ATOMIC_HCA` from the
ABI), `max_mw`/`max_ah` from the driver limits (128/8), `max_srq_wr` 4096 and `max_srq_sge` 3 from
MlxSRQ, `max_pkeys` 1, `local_ca_ack_delay` 16. `max_srq` has no separate count in the driver and
reports the QP limit as an upper bound. `max_sge_qp` and `max_inline_data` stay, after the
rdma-core fields. The struct changed size: every client that calls `ibv_query_device` must be
rebuilt with this `libibverbs.dylib` (muser's `melon_rdma_bulk.c`, MCDMA's `verbs_peer` and
`mcdma_bw`); llama.cpp does not call it. A client written for Linux that prints `fw_ver` or reads
`device_cap_flags` now compiles unchanged.

**PCIe Device Control readback and MRRS control.** New diagnostic UserClient method
`kMlxUCMethodPcieDevCtl` (0x10be, diagnostic entitlement only, since it changes the device for
every client) reads Device Capabilities/Control and sets the Max Read Request Size field (bits
14:12, 128-4096); payload size is never written. The override is re-applied after every FLR,
because `IOPCIDevice::Reset` restores the saved register; `restore` returns to the value found
at start. Tool: `build/mlx_mrrs [BYTES|restore]`. Live readback: `devctl=0x291f` — MRRS 512,
MPS 128 (512 supported), extended tags, relaxed-ordering enable set. No memory key requests
relaxed ordering, so the card's writes still land in order.

**MRRS is not the out-of-Mac limit — closed.** MCDMA's 4 MiB, QD1, MTU 4096 recipe, 3 rounds per
value, all trials byte-checked. Out of the Mac at MRRS 512/1024/2048/4096: Mac WRITE
21.17/21.20/21.07/21.32, Spark READ 21.21/21.24/21.11/21.36 Gbit/s; into the Mac 23.02 (Mac READ)
and 23.13 (Spark WRITE) at every value; 4 KiB latency unchanged. Non-monotonic and under 1%.
Both directions sit at what Thunderbolt 3 PCIe tunnels deliver; goodput on this bench has no
software lever left.

**MCDMA's own benchmarks on MelonDMA.** `peer/verbs_peer.c` and `benchmarks/mcdma_bw.c` from
ashhart/MCDMA, built against this `libibverbs` (the only source change: the owned-GID fallback
and, before the identity fix, the part check), run with MCDMA's recipe so the numbers sit next
to its published table. 4 KiB, QD1, path MTU 1024, pooled 3 x 1,000, median/p95 µs: Mac WRITE
8.417/9.125, Mac READ 6.834/7.125, Spark WRITE 3.904/4.048, Spark READ 6.608/6.736 (MCDMA 0.1.17
on TB5 + CX-5 Ex, with its GPU keepalive: 7.625/14.0, 6.042/10.708, 3.680/4.32, 5.536/6.304).
4 MiB sustained: 23.0/23.1 Gbit/s into the Mac, 21.2/21.2 out (MCDMA: 50.5/51.0 and 29.4/24.2 on
a Gen4 x4 tunnel). Spark-initiated cells and all bandwidth compare hardware; only Mac-initiated
latency reflects this driver, where the post path costs about 0.5 µs more than a Linux post.
MCDMA's Metal keepalive does nothing on this bench: Mac cells moved within run-to-run spread and
Spark READ got 0.4 µs slower with the GPU busy.

**mcdma-dsv41 runs on MelonDMA.** ashhart/mcdma-dsv41 (DeepSeek V4.1 split across a Mac and DGX
Sparks) moves every Mac-Spark byte through one daemon, `v41rpcd`; its Mac side now builds against
this driver (`make MELONDMA=... sign`, per-peer `ibv_mlx5_configure_roce`, owned-GID fallback).
On this bench: 64 B mailbox round trip 13-14 µs; decode-sized call (30 KiB / 20 KiB) 35 µs; a
prefill-chunk expert call (29.5 MB / 58.7 MB) 32.0 ms at the wire rate (21.4 / 23.1 Gbit/s);
real DeepSeek V4.1 layer-3 experts on the Spark answered 1,800 one- and six-token calls with
replies byte-identical to TCP (0.79 vs 1.55-2.07 ms per one-token call, of which the Spark's
kernels take 0.68). `scripts/mac.sh daemon/status/stop` with `V41_VERBS=melondma` pass.

Released as **v0.7.0** (DEXT 0.550).

## 2026-09-09 — UC QP, SEND_WITH_INV and repeatable rebuild gate

**UC QP implemented.** The stable UserClient ABI, `librdma_shim` and the
`libibverbs` compatibility layer now create a UC QP. Its QPC transitions use
the connected RoCE address path with RC-only retry/atomic/read permissions
cleared. SEND, SEND_WITH_IMM, RDMA_WRITE and RDMA_WRITE_WITH_IMM are accepted;
READ, atomics, LOCAL_INV, UMR and MW bind are rejected rather than being
silently given RC semantics.

**SEND_WITH_INV live peer PASS.** The provider emits mlx5 `SEND_INVAL`
(`0x01`), places the invalidated rkey in the control segment, and reports
receive CQEs as `WC_WITH_INV` with `invalidated_rkey`. The compatible public
surface is `IBV_WR_SEND_WITH_INV` with `ex.invalidate_rkey`. A stock
rdma-core peer bound a Type-2 MW; the Mac received a successful SEND CQE and
the peer observed `WITH_INV` with the exact bound rkey (`0x10790d`). The live
test exposed and fixed a public-shim-to-DEXT opcode translation mismatch, then
passed on DEXT 0.528.

**Gate tooling fixed and rerun.** `mlx_metal_dma_gate` had retained the old
`com.mlx5.rdma.dext` entitlement; rebuilding it with the current
`com.melondma.rdma.dext` entitlement restored UserClient access. DEXT 0.527:
hot update PASS, SRQ_GATE PASS and AFTER_REBUILD PASS (direct/reverse Metal
WRITE plus indirect 4 MiB MR).

**Ownership handoff gate is reboot-safe; final run pending.** The initial
live attempt established that this DriverKit deactivation returns
`willCompleteAfterReboot` (rawValue 1). That is the documented System
Extensions lifecycle, so `run_ownership_handoff_gate.sh` is now a persisted
cross-reboot state machine rather than an orphan-prone live loop: it records
the next stage, requires Apple ownership after a normal restart, then
reactivates MelonDMA and checks MSI-X/UserClient. It refuses reset, injection,
manual Apple termination and forced rematch. DEXT 0.528 recovered normally
after the exploratory run; hot-update check, UserClient preflight and live
SEND_WITH_INV peer gate all passed. The three ordinary reboot cycles still
need to be executed before this item can be marked PASS.

**No-FLR rebuild boundary measured precisely.** DEXT 0.534 exercised the full
same-firmware close/open: `TEARDOWN_HCA`, explicit `TAKE 4471/4471`,
`DISABLE/ENABLE`, ISSI, boot/init pages and `INIT_HCA` all completed with the
same command queue and software-owner ID. The CX-4 Lx nevertheless accepted
`MODIFY_NIC_VPORT_CONTEXT(roce_en=1)` while readback remained zero for the
bounded 200 ms; FLR immediately restored RoCE. This remains a firmware limit,
with verified FLR recovery retained. The live run also proves explicit page
reclaim, but firmware emitted no negative `PAGE_REQUEST` on teardown (`0/0/0`),
so that specific event path remains hardware-unobserved. After the update,
hot-update check, UserClient preflight and the Spark peer SEND_WITH_INV gate
passed again (`rkey=0x107910`).

**Port control path added without touching the live fabric.** DEXT 0.535
whitelists PAOS in the diagnostic ACCESS_REG path and `mlx_port_link` now
reads PAOS/PTYS/PFCC and provides Linux-compatible, explicitly guarded writes
for pause, PFC, Ethernet admin protocol mask and admin UP/DOWN. Every write
requires its operation plus `--apply`; the default is read-only. Live readback
passed: port admin/oper UP, 40 Gbit/s, pause RX/TX enabled and PFC disabled.
No port-setting write was issued on the direct production link; its functional
validation belongs to the future switched-fabric ECN/PFC test.

**ECN/PFC/DCQCN validation explicitly unavailable on this bench.** The
available topology is only the direct Mac⇄Spark pair; there is no managed
switch able to mark ECN or exercise priority flow control. Accordingly, no
PFCC/PAOS/PTYS write is run against the live link and no CNP/rate-reaction
claim is made. This is recorded as a hardware-dependent untested scenario,
not an unfinished driver implementation.

**QPEx SEND_INVALIDATE completed and deployed.** DEXT 0.537 adds the upstream
rdma-core-compatible `ibv_wr_send_inv(qp, invalidate_rkey)` hook. The QPEx
builder translates it to `IBV_WR_SEND_WITH_INV`; the ordinary provider path
then emits the mlx5 `SEND_INVAL` WQE. `WR_EX_GATE` passed on the live DEXT,
then the independent exact `WR_EX_SEND_INVALIDATE` gate called that QPEx API
on Mac and the Spark Type-2 MW peer confirmed `WITH_INV` with the same rkey
(`0x108413`). The production-readiness map now also records that command
completion is already event-driven through the async EQ; a duplicate
command-only MSI-X vector would add no missing functionality.

**Apple direct-memory audit and verbs async-EQ completion.** The useful technical
findings from `RDMA-BUFFER-PATH.md` and `REVERSE-ENGINEERING.md` were compared
with `PRODUCTION-DRIVER-ANALYSIS.md` and `DEEP-ANALYSIS.md`. Direct WQE/CQE/UAR
mapping, DB-record ordering, barriers, DS×16, shared BF toggle/rearm, kernel-owned
MR plus cache, command geometry and safe clock calibration were already present.
The one software-only residual was standard QP/SRQ/CQ async events: DEXT **0.538**
now subscribes to and decodes path migration, communication established, SQ drained,
QP request/access/fatal, QP last-WQE, SRQ error/limit and CQ error. CQ/QP/SRQ object
ids cross the UserClient only as owning-client generation tokens and land in the
matching standard `ibv_async_event` union member. The CQ-error IFC offset was corrected
to `cqn@0x108`, `syndrome@0x158`; ABI/host/DriverKit checks, hot update, active-driver
preflight and `WR_EX_GATE` all passed. Individual fault events are correctly marked
hardware-unobserved rather than claimed as live-tested.

The post-update attempt to rerun the independent Spark `WR_EX_SEND_INVALIDATE` peer gate
did not begin because the current SSH credential was rejected before the test was launched.
This is recorded as an environment-access interruption, not a PASS or a driver failure;
the exact live peer PASS remains the DEXT 0.537 result above.

**UD reply-address helper completed without a hardware dependency.** The public
`ibv_init_ah_from_wc` and `ibv_create_ah_from_wc` now construct a RoCEv2 reply AH
from a receive WC/GRH instead of returning `EOPNOTSUPP`. They validate IPv6+UDP GRH,
resolve the received destination GID to the correct local index, preserve flow label,
traffic class and hop limit, and retain the provider's explicit peer-MAC requirement.
This closes a real compatibility hole in the existing UD receive path without adding
unsafe ARP inference or changing the DEXT. Host compatibility tests PASS.

**Async events are now multi-client safe.** Completing the full verbs async-EQ route
revealed that a device-wide FIFO could let client B dequeue client A's CQ/QP/SRQ event,
then reject its foreign token and lose the event. DEXT **0.539** now scans the bounded
FIFO and removes only an event matching the requesting client's generation-token table;
events for another client keep their ordering and remain queued. Device and port events
retain their existing device-wide semantics. Host/DriverKit checks, hot update, preflight
and `WR_EX_GATE` passed; natural QP/CQ/SRQ fault delivery remains hardware-unobserved.

**FLR recovery reverified on DEXT 0.539.** A live `mlx_probe --reinit` completed successfully;
both the independent post-recovery preflight and WR-EX data-path gate passed. The framework
reset path confirmed its DMA boundary and restored/re-armed MSI-X, without a reboot.

**Ownership gate handles both macOS reboot boundaries.** The reverse Apple → MelonDMA
activation can also return `willCompleteAfterReboot` when `sysextd` has an old DEXT record
to replace. `run_ownership_handoff_gate.sh` now persists `await_melon_boot` and resumes by
verifying ownership, MSI-X and preflight after the normal reboot; it never substitutes
catalogue injection, process kill or forced rematch for that transition.

**Clean enable/disable ownership result is now measured, not assumed.** After the deferred
activation completed on reboot, `com.melondma.rdma.dext` 0.539 was installed and
`activated enabled`, its PCI personality was present (`IODEXTMatchCount=2`), but Apple still
owned the already-bound PCI nub. Thus ordinary System Extension enable plus reboot does not
perform Apple → MelonDMA rematch on this macOS installation. The three-cycle clean ownership
gate is recorded as a platform blocker; dev-only catalogue/cold-capture paths are deliberately
not counted as a solution.

**Targeted rematch trigger was rejected by macOS.** `mlx_rematch_probe` was run as root with
its iocatalog entitlements verified, but `IOServiceRequestProbe()` returned
`kIOReturnNotPrivileged` for the occupied ConnectX nub and `kIOReturnUnsupported` for its PCI
parent. It did not alter ownership: Apple remains owner and MelonDMA remains activated/enabled.
Taking the card by stopping Apple's driver would be a separate dev-only disruptive operation,
not a normal enable/disable implementation.

**Authorized dev takeover verified.** After stopping the live AppleEthernetMLX5 process, the
kernel selected `MlxPCIDriver` on the third restart. UserClient preflight and the complete
WR-EX data-path gate passed with MelonDMA as the active PCI owner. This proves the development
recovery path works; it intentionally does not change the clean ownership-gate verdict.

**Production delivery boundary audited.** The active development bundle carries both PCI and
scoped UserClient entitlements, but this host has SIP disabled and development boot arguments.
Developer ID signing, Apple provisioning profiles, notarization and a clean SIP-on install have
not yet been configured and verified through `mlx_production.sh`; this is a release-validation
blocker, not a missing data-path feature.

**Client integration guide refreshed.** `inference-client-guide.md` now describes the actual
provider contract for any verbs client: entitlement and ownership prerequisites, explicit RoCE
addressing, connection/authentication protocol, supported verbs/QPEx surface, MR/QP/CQ lifetime,
capability-driven direct path, Metal UMA rules, diagnostics and the remaining deployment limits.
Runner-specific GGML tuning is explicitly separated from the driver ABI.

**Live Apple handback helper repaired and verified.** `mlx_dev.sh driver-release` now accepts
the loader's asynchronous `rawValue: 1` result and waits for actual PCI ownership rather than
failing on the intermediate status. A live MelonDMA → Apple transition unloaded the DEXT and
returned the card to `DriverKit_AppleEthernetMLX5` without reboot. The command is explicitly
dev-only: it refuses active RDMA clients; the reverse direction still uses activation plus the
disruptive dev takeover and is not a production ownership solution.

## 2026-09-02 — bring-up, first benchmarks

**Automatic card takeover at cold boot (dev path).** `kernelmanagerd` guess-scans flat
`.dext` bundles in `/Library/DriverExtensions`; the DEXT wins the first match on IOProbeScore
**5000 vs 1000** (Apple). `install-to-libde.sh` flattens the `.systemextension` into a flat
bundle; `mlx_cold_takeover.sh` stages/refreshes it. Production verification (after
`installer -pkg` + reboot: `ioreg` shows `MlxPCIDriver` as owner + `IODEXTMatchCount >= 2`
without a manual takeover) was left for later.

**Full cluster benchmark (RDMA vs TCP-10G).** `bench_rdma_cluster.py`, models Qwen3.8-27B and
Qwen3.6-35B-A3B, 2 modes (disagg / split), contexts 512–65536. RDMA wins bulk: prefill
**+2–12 %** (grows with context), TTFT **up to −10.7 %** at 65K. The KV handoff is confirmed
byte-exact by NIC counters (`tx_vport_rdma_unicast_bytes` Δ ≈ 2×KV — it is transferred twice:
prefetch chunks + the final `get(net)`). The cost: **~45 % of a Mac core on busy-poll
`ibv_poll_cq`** in disagg; split decode is **−12 %** on RDMA (small activations).

**RDMA vs TCP-10G vs TCP-40G.** TCP-40G (AppleEthernetMLX5, MTU 2034) is **on par** with RDMA
on speed (Δ ≤ 1–2 %), but burns 3–8 % CPU vs 48 %. Conclusion: the disagg bottleneck is compute,
not transport; the cheapest +10 % is moving the RPC from 10GbE to 40GbE without RDMA at all.

## 2026-09-03 — blocking poll, direct path, shared-page fast path

**Track A: busy-poll → blocking poll.** llama.cpp `rdma_poll()` moved to a completion channel
(`ibv_req_notify_cq` → `poll(cc->fd)` → drain → re-arm). Driver side: the comp-channel worker
reads the mapped CQE ring directly (`rdma_cq_pending_local`, ~30 µs). **mac_cpu 48 → 8.5–10 %**;
the cost is TTFT +1–4 % and prefill −1–4 %.

**Direct path.** `MELONDMA_DIRECT_UAR=1` + `MELONDMA_DIRECT_CQ=1` recovered the TTFT
(65K: 137.5 → 137.0 → 139.5 s). After direct + one-sided + blocking poll: macCPU 48 → 9.1 %;
RDMA no longer loses to TCP-40G on speed/latency.

**Shared-page fast path (design).** QP shadow state (`sq_head/sq_tail/rq_head/rq_tail`, a
seqlock) in the already-shared DB-record page — so post/poll never cross into DriverKit.
Capability `MLX_UC_FEATURE_TRUSTED_FAST_PATH` + `MLX_UC_QP_TRUSTED` (`rsvd[0]` bit).

## 2026-09-04 — performance audit, GPUDirect reverse-engineering, Metal UMA

**Performance audit (applied).** Removed unconditional `IOLog` from the hot path (was 5×/CQE +
3×/SEND; now `MLX_DBGLOG` compiles to nothing at `MLX_DEBUG=0`). O(1) lkey→slot hash index (was
an O(512) scan per SGE; 27× on the host). Narrowed `fMethodLock` (data-path selectors under
`fOwnedLock`). Per-QP/per-CQ locks + O(1) QPN/CQN index. CQ-depth validation.
Capability-driven sizing of the QP/CQ/MR tables (`min(firmware caps, 4096)`),
`MLX_UC_MAX_SGE` 4→16.

**GPUDirect on Apple Silicon — reverse-engineering.** The GPU (AGX) uses unified memory; there
is no "separate VRAM behind BAR" and none is needed. DMA "NIC → MTLBuffer pages" is purely a
matter of DART registration through `IODMACommand` from the NIC's PCI function. Apple's TN3205
RDMA is send/recv-only, UC, TB5-only — not a competitor. A GPU-issued doorbell is impossible.
DEXT **0.359**: `MLX_UC_FEATURE_COHERENT_UMA_MR` on by default; `run_metal_dma_gate.sh` verified
GPU→Spark, Spark→GPU, and a 4 MiB indirect MR (MTU 4096, 0 mismatches). Indirect-MR children
32 → **240** (`MLX_UC_MAX_INDIRECT_CHILDREN`).

## 2026-09-05 — entitlements, direct-UAR gate, KV batch, TTFT analysis

**Security/entitlements.** `IOUserClient::CopyClientEntitlements`; diagnostic key
`com.mlx5.rdma.diagnostic` (`tools/diagnostic.entitlements`). Live DEXT authorization still
returns `0xe00002e2` until an Apple-approved path exists.

**Direct-UAR gate PASS** (`run_phase3_direct_uar_gate.sh`): direct SQ mapped,
`DIRECT_UAR_STATS`, non-zero `mapped_qps/direct_wrs/direct_doorbells/direct_recv_wrs`,
`fallback_send=0/fallback_recv=0`.

**Metal contract.** `MTLResourceStorageModeShared`, stable `MTLBuffer.contents`, `.untracked`
only with external NIC/GPU ordering; `.private` and a GPU UAR are closed.
`MlxRegisteredMetalBuffer` protects MR/PD + allocation generation + device epoch + slot leasing.

**Final-KV path.** `GGML_RPC_RDMA_WRITE_KV=1` + `GGML_RPC_RDMA_FINAL_DEST=metal`; marker
`GGML_RPC_FINAL_DEST_ACTIVE ... rdma_write=1 trailing_copy=0`. Live Metal acceptance:
32×1 MiB GPU→peer, 32×1 MiB reverse, 4 MiB indirect, 0 mismatches. Gates `PHASE3_WRITE_GATE`,
`PHASE3_REVERSE_WRITE_GATE`, `METAL_DMA_GATE` PASS.

**Hardware support policy** (`SUPPORTED_HARDWARE.md`): only CX-4 Lx PF `15b3:1015`
(match `0x101515b3`); CX4 PF/VF variants and CX5–CX8 are not claimed.

**TTFT 7–15 % target analysis.** Baseline TTFT (Qwen3.6-35B, disagg, 2048 ctx) **1.9120 s**;
targets −7 % = 1.7782 s, −15 % = 1.6252 s. Found: 80 sequential `submit_rpc_sync` instead of
one batch; Spark does `ggml_backend_tensor_get()` → temp → memcpy → TX slot; `rdma_write`
drains before returning (no overlap). KV ≈ 40 KiB/token; client quota 512 MiB.

**KV batch + Spark→Mac pipeline (llama.cpp, opt-in).** New `GET_TENSOR_RDMA_BATCH` (up to 256
descriptors): one request for 80 KV spans, one final `WRITE_WITH_IMM`. Spark reads backend data
**directly into registered TX slots** (temp vector removed), 2 generations × 8 WR overlap. The
key delivery fix: `MELONDMA_COMPLETION_POLICY=latency` removed the wait tail (Mac waited ~105 ms
with the batch ready in ~60 ms). Result: wait_ms **81.9 → 56.9 (−30.5 %)**, full get
**88.5 → 57.9 (−34.6 %)**, TTFT −28 ms (−1.77 %). DEXT in the run — **0.396**.

## 2026-09-06 — prefetch dedup, WRITE tuning, inbound ceiling, prod rollout

**Prefetch dedup.** In KV_BATCH mode the duplicate attention-KV download is skipped
(`GGML_RPC_RDMA_KV_PREFETCH=1` re-enables for A/B). The naive "drop the whole call" version was
rejected: TTFT −75 ms, but Mac CPU 11 % → **63 %** (blocking on RQ credits → SQ spin).

**WRITE tuning.** `GGML_RPC_RDMA_WRITE_CHUNK` (256/512/1024 KiB), `_WINDOW` (2/4), `_DEPTH`
(4/8), max 32 WR in flight (SQ 64), the last WR of a generation signaled + a final
`WRITE_WITH_IMM`. On this hardware the geometry **does not matter** — defaults.

**Mac inbound ceiling.** Spark→Mac **1.68 GB/s (13.4 Gbit/s)** vs Mac→Spark 2.62 GB/s
(21 Gbit/s); loopback through the card ~2.03 GB/s/direction (~4.06 GB/s total). More QPs do not
help (2 QPs share the same bandwidth); message size and MTU do not matter; no PAUSE/loss. MPEIN:
the line is **PCIe Gen3 x4**. The flip: the bottleneck is on the Spark side — `ib_write_bw`
loopback on Spark gives the same 12.6 Gbit/s (port-to-port 13.25).

**"One model over RDMA" — our mistake, not the driver.** The driver gives each client its own
GID slot (`GetGidIndex`/`SetGid`/`QueryGid` only to the owner). The transport always used
`GGML_RDMA_GID=0` (someone else's slot) → the second client failed. `transport.cpp` fix: without
an explicit index, take the client's own slot. Added `GGML_RDMA_GID_ADDR` (select GID by address,
survives reboots).

**`iommu.passthrough=1` on Spark.** SMMU translation was throttling the NIC's memory reads on
transmit. Spark loopback `ib_write_bw`: **12.6 → 100.8 Gbit/s**; port-to-port 13.25 → 103.8;
Spark→Mac 13.2 → **23.0**; Mac→Spark 21.0 (unchanged). TTFT at 16k: 5548.9 → 5385.9 ms (−2.9 %);
KV in the wild 62.84 MiB: 45.2 → 25.1 ms. Huge pages for the source: +7 % only on a large buffer
(zero on reused rings).

**Prod rollout (the production router).** `CLUSTER_KV_BATCH=1` (+ `KV_BATCH`, `FINAL_DEST=host`,
`DEST_ARENA_MAX=96`, `COMPLETION_POLICY=latency`, `KV_FENCE=0`), 5 RDMA env vars,
`GGML_RPC_RDMA_RX_DEPTH=160` (40 MiB receives). It surfaced that **the router had not been
working over RDMA at all** (it silently fell back to TCP; the cause was the auto-select looking
for a GID matching the TCP socket address 192.168.100.1 + missing IP/MAC). Result: prefill
**+8–10 %**, TTFT **−7–9 %** vs TCP40G, **−21–26 %** vs the old RDMA. Split decode: 55.2 vs
46.9 tok/s (35B, 512 ctx); the only loss is split TTFT at 32–65k (−0.6–1.7 %).
`GGML_RPC_REQUIRE_RDMA=1` is now honoured (it used to silently fall back to TCP).

**Driver: PortStats + AccessReg.** Both selectors were declared but not implemented.
`PortStats` — PPCNT group 0 (IEEE 802.3: packets/bytes/errors/pause) + group 1 (RFC 2863:
discards) + link state (QUERY_VPORT_STATE); `rxPause`/`txPause` fields. `AccessReg` — ACCESS_REG
passthrough (MPEIN for the PCIe link), payload 256 → 512 B. `tools/mlx_port_counters --watch
--pcie`. Inbound through the card's own counters is clean: 24 × 90.18 MB, 0 errors/0 discards/0
pause.

**Changelog updated (git-prod).** Added `PortStats`/`AccessReg`; added the re-measure of
Qwen3.6-35B: disagg TTFT 0.974→0.909 of TCP, prefill 1.03→1.10; TP-decode 55.2 vs 46.9 (512) and
22.1 vs 21.2 (65536). The remaining split TTFT at 32–65k is 0.6–1.7 % behind.

## 2026-09-07 — MSI-X delivery (resolved), SRQ, UD, compatibility, standard capture

**MSI-X is delivered — closed.** The earlier "platform limit" verdict was overturned; the defect
was ours. Root cause: exactly one place in IOPCIFamily writes the MSI-X table
(`IOPCIMessagedInterruptController::initDevice`, reachable from `allocateDeviceInterrupts` /
`restoreDeviceState`); `IOPCIDevice::Reset()` restores the table, but a **manual FLR-bit write is
invisible to the kernel** — the driver was wiping the table the kernel had just filled.
`PerformFlr()` now calls `Reset(kIOPCIDeviceResetTypeFunctionReset)` first, with a manual FLR as
the fallback. The second cause: the table was written with `data = 1834 + V` (the global AIC
number) instead of the index inside the controller's 32-vector map (1..9). Two vectors:
`MLX_SINGLE_MSIX_VECTOR=0`, async → host 0, completion → host 1 (`ConfigureInterrupts(2,9)`).
Verified: loopback 800 iterations — exactly 1 IRQ per iteration; two machines
`irq_eqes=20 timer_eqes=0 lost=0`; wakeup median **80 µs / p99 88**. Platform remainder:
rdar://118153788 (vectors are not reset on re-match; the vector count changes only via
re-enumeration).

**CQ moderation — closed negatively.** `events/iter = 1.00` for batches 1..32 and any
moderation: one event already covers the whole batch. The win is grouping signaled operations
(p50 per operation: 114 µs(1) → 5.95(8) → 2.20(32)).

**Blue-flame per QP — works.** 1.00×/2.01×/3.62×/4.63× (previously ~1.5×); the hardware limit
is `bf_regs_per_uar = 4`, from the 5th QP the registers are shared. WQE shapes: inline 3.79 µs,
1 SGE 6.04, 4 SGE 6.25, 16 SGE 9.58. Units bug: `max_tx_speed` is in ×100 Mbit/s, the driver
multiplied by 1000 (320 instead of 32.0 Gbit/s).

**Compatibility with external clients.** Method — `objdump -T` over `ib_write_bw`/`ib_send_lat`/
`rping`/`libuct_ib.so`: **44 symbols** needed, 28 present, 16 missing. All 44 are now exported.
Principle: never a missing symbol, never a lie; unimplemented things return `EOPNOTSUPP` with a
reason so the consumer falls back instead of crashing. `ibv_qp_to_qp_ex` is real
(`wr_start`/`wr_complete` — a chain in one call).

**SRQ — implemented and gated.** The modern `CREATE_SRQ` is the **RMP** object (the receive
queue is a linked list, not a ring). `MlxSRQ` (create/destroy/`post_srq_recv`/query/
`MODIFY_RMP`/WQE return), 5 selectors, QP binding `rq_type=1` + `srqn_rmpn_xrqn`@0x568,
6 shim functions, real `ibv_create_srq`/`ibv_destroy_srq`/`ibv_post_srq_recv`/`ibv_modify_srq`/
`ibv_query_srq`/`ibv_get_srq_num`. `mlx_srq_gate` PASS: 40 circular exchanges, depth 16, 48
receives, 52 completions. 5 defects found by measurement (queue lookup via CQE is a dead end —
`srqn_uidx=0`; the QPC cannot declare both an SRQ and its own ring; two decoders on one ring;
split wr_id ownership; the free list is a circular chain). Methodological takeaway: "check
whether the data path goes through the driver at all" (a repeat of the SRQ mistake).

**UD (datagram) — implemented and gated.** `mlx_ud_gate` PASS: all three transitions, AH, refuse
a receive without header space, the header flag in the CQE, and the payload after 40 bytes
verified byte-exact. 6 defects (the RST→INIT optional-parameter mask for datagram; the service
type hardcoded; `MlxWqeDatagramSeg` was an 8-byte stub instead of a 48-byte address vector; the
receive-length check only in the driver while receive runs direct in userspace; datagram post
went through the direct path without an address vector — now through the driver; CQE flags
translated one-by-one).

**Standard capture without injection.** `mlx_cold_takeover.sh resume-standard` three times in a
row — `STANDARD CAPTURE OK: MlxPCIDriver owns the card without injection` (no IOCatalogue
injection). This item was listed as requiring the Apple entitlement — it needs to be rewritten
per the evidence.

**Remaining (as of this date):** a registration cache keyed by "owner + generation"
(registration costs 1.18–1.75 ms — the largest item; the current "cache" looks up by VA *after*
registration), several UAR pages per client (lift the 4-QP ceiling), disabling the QP's own RQ
buffer under SRQ, SRQ/UD checks against a peer; DCQCN (needs a switched fabric), moving to
another card, re-validating the standard capture on a SIP-on machine.

## 2026-09-08 — Apple DEXT parity: cache line, board id, UAR geometry

Source: the decompiled `com.apple.DriverKit-AppleEthernetMLX5.dext` under
reference notes, cross-checked field by field against `mlx5_ifc.h` on the
Spark, then measured on the card at DEXT 0.482.

**`cache_line_128byte` is now set.** Apple propagates this cap from the max caps in
`handleHCACap` (`0x100010c4c`); Linux sets it whenever the host cache line is at least
128 bytes. MelonDMA read the bit and only logged it, so firmware was told to assume a
64-byte line on a host whose every core has a 128-byte one, and each CQE and EQE write
landed as a partial line.

**`QUERY_ADAPTER` (0x101) added**, mirroring Apple's `queryBoardId`: the 16-byte
`vsd_contd_psid` and the IEEE OUI, logged once after the capability read. `15b3:1015`
covers every ConnectX-4 Lx ever built, so this is the only thing that names the board.

**UAR page 4 KiB → 16 KiB.** Apple writes `log_uar_page_sz = 2` (`0x100010c44`) and
addresses UAR pages as `index << 14`; MelonDMA wrote 0 and additionally set `uar_4k`,
which makes firmware hand out indices in 4 KiB units. The pair now matches Apple.
Consequences:

- Blue-flame registers per client stay at 4, and the first attempt to claim
  otherwise was wrong. A UAR page larger than 4 KiB is padding, not four
  register blocks: with the striding version in place, `mlx_qp_scale` at 8
  lanes built all eight QPs, handed four of them registers at 0x1800-0x1e00,
  and left exactly those four spinning in `ibv_poll_cq` forever — the posts
  are accepted and never complete. `mlxBfRegOffset`/`mlxBfRegIndex` now
  confine registers to the UAR's first adapter page, with a host test naming
  the measurement. More registers per client have to come from allocating
  more UAR indices.
- A client's UAR sub-range is now exactly one host page. A 4 KiB sub-range mapped into
  a 16 KiB-page process necessarily covered three neighbouring UARs.
- `MlxHcaCaps::logUarPageSize` was never assigned and every consumer computed
  `uar4k ? 4096 : (1 << logUarPageSize)`, a one-byte stride the moment `uar_4k` went
  clear. Replaced by one `uarPageSize` in bytes, derived in `QueryHcaCaps` from the
  post-INIT_HCA readback — so a firmware refusal degrades to the old geometry instead
  of producing wrong doorbell addresses.
- `MLX_FAST_PATH_ABI_VERSION` 2 → 3; the shim no longer demands a 4 KiB UAR page.

Measured at 0.482. Firmware accepted the geometry: the driver reports
`uar_page=16384` with `regs_per_uar=4`, both derived from the post-INIT_HCA readback.
`P3_DIRECT_UAR PASS` against the Spark with `fallback_send=0 fallback_recv=0`.
`mlx_qp_scale "1 2 4 8" 64 5000`, four runs across 0.482 and 0.483:
1.93-1.97 / 3.41-3.68 / 4.10-4.97, against the recorded 1.95 / 3.58 / 4.19 — no
regression. `mlx_rtt_bench 64 20000`, five runs: p50 5.96-6.25 us, post 0.42-0.71,
blue flame on every post. P0.2 isolation, P0.3 lifetime, P1.1 quota, P2.2 ABI fuzz and
the runtime gate all PASS, re-run after the ABI growth.

The driver's log channel returns nothing for the DEXT process, so
`cache_line_128byte`, the board id and the raw `log_uar_page_sz` were not observable
at all. `mlx_query_limits_resp` now carries them (80 -> 104 bytes, ABI property
updated), the shim's `rdma_limits` mirrors them, and `mlx_limits` prints the firmware
readback. Confirmed at 0.483:

```
uar_page=16384 log_uar_page_sz=2 cache_line_128=1 board_id=MT_2430110027
```

so firmware accepted both the 16 KiB UAR geometry and the 128-byte cache line, and
QUERY_ADAPTER returns a real psid. The QueryLimits output size is checked exactly, so
a binary built against the 80-byte form now fails loudly instead of silently.

The Makefile did not list `Sources/userclient/MlxUCIO.h` as a prerequisite of
`mlx_isolation_gate` or `mlx_lifetime_gate`, so the ABI bump left both binaries stale
and the isolation gate reported a false `FAIL: resource creation` until it was
rebuilt. Both rules now carry the dependency.

## 2026-09-08 (later) — per-client UAR and doorbell pools

Two measured ceilings, both from a client owning exactly one UAR page and one
doorbell page. Blue-flame registers ran out at four QPs, and the 32 doorbell records
on that single page were shared by QPs and CQs, so 16 QPs plus 16 CQs exhausted a
client while the driver advertised 32 of each. Apple's DEXT grows its doorbell pages
from a linked directory (`allocDBPgDir`/`allocDB`, 64-bit occupancy word per page) and
treats a UAR as an ordinary allocated object (`allocUAR`/`allocMapUAR`); this is the
same idea with fixed bounds.

- `MlxClientDoorbellBundle` is now two pools: up to `MLX_CLIENT_MAX_UAR` (4) UAR pages
  and up to `MLX_CLIENT_MAX_DB_PAGES` (8) doorbell pages, each grown only when the
  current ones are full. A client that creates two QPs still costs exactly what it did.
- Blue-flame selection counts load across every UAR page the client holds, grows the
  pool by one page when every register is taken, and shares the least-loaded register
  only once the pool is full. Sixteen QPs now get sixteen private registers.
  Selection moved ahead of `CREATE_QP`, because the QPC names one `uar_page` and a
  register belonging to a different UAR is simply the wrong doorbell.
- Doorbell records: 32 per client shared by QPs and CQs becomes 256. `DbRecordLimit`
  follows the pool instead of the one device-global page, which was silently pinning
  a fast-path client's QP and CQ ceilings at 32.
- Offsets that cross the ABI (`bfOffset`, `dbRecordOffset`) are now flat across the
  pool: page index times page size plus the offset inside it. `mlxFlatOffset` /
  `mlxFlatPage` / `mlxFlatWithin` in `MlxUCIO.h` are shared by both sides so the
  arithmetic cannot drift, with host tests walking every slot and register.
  `MLX_FAST_PATH_ABI_VERSION` 3 -> 4; a v3 shim would read a flat offset as an in-page
  one and write a doorbell into the wrong page, so the version gate is the guard.
- `CopyClientMemoryForType` serves a UAR slot or doorbell page by index, and only ones
  the requesting client actually owns.
- The shim maps pool pages lazily and resolves each QP's blue-flame register and
  doorbell record once at creation, so the post path now dereferences one stored
  pointer instead of recomputing base plus offset.

Measured at 0.484. The pool does what it was built to do and does not move this
benchmark. `mlx_qp_scale` at 16 lanes gives every QP a private register: four UAR pages
(firmware indices 5, 6, 7, 8), four registers each, sixteen distinct flat offsets
0x800 / 0x4800 / 0x8800 / 0xc800 — exactly slot * 16384 + 0x800. Growth is visible
mid-run: the fifth QP of an eight-lane level lands on a freshly allocated second page.

Throughput does not follow. Aggregate operations per second peak at eight lanes and
fall monotonically after: 747k at 8, 602k at 10, 555k at 12, 542k at 14, 509k at 16,
with per-lane rate dropping roughly as 1/n and no cliff anywhere. Every lane busy-polls
its own CQ on its own thread, so past eight lanes this benchmark measures the host, not
the doorbell path — the blue-flame register count was not the binding constraint at
these lane counts. The 1/2/4/8 points are unchanged against the recorded baseline
(1.95 / 3.63 / 4.58 against 1.95 / 3.58 / 4.19).

`mlx_limits` still prints `db=32` because it never enables the fast path, so it has no
bundle and reads the device-global page; the pooled ceiling applies only to a client
that has one. `mlx_client_scale` builds 16 clients and refuses the 17th, identically
across repeated runs, so the pool releases everything it takes — that ceiling is a
pre-existing device resource limit, not a leak. `run_phase3_direct_uar_gate.sh` PASS
against the Spark, `mlx_rtt_bench` p50 6.04-6.12 us unchanged, and P0.2 isolation,
P0.3 lifetime, P1.1 quota, P2.2 ABI fuzz and the runtime gate all PASS.

## 2026-09-08 (later still) — command slots and a mailbox pool

The command plane ran every firmware command on slot 0 under one lock, so a
memory registration costing 1.3 to 31 ms stood in front of every QP transition,
GID write and CQ creation in the driver. It also built and tore down its mailbox
chain per command: an IODMACommand create, PrepareForDMA and Map, twice over, on top
of the firmware round trip. Apple's DEXT does neither — `AppleEthernetMLX5Cmd` keeps a
32-entry slot bitmap completed from the command EQ, and `allocCmdMsg` reuses a cached
message whenever its block count already covers the request.

- **Slot ring.** Commands take any free regular slot from a busy bitmap, up to
  `MLX_CMD_REG_SLOTS` (4). MANAGE_PAGES keeps the dedicated last hardware slot it has
  always needed, because firmware refuses it anywhere else with delivery status 6.
  This is the same model Linux runs (`max_reg_cmds` concurrent, last slot for pages),
  so the hardware side is not new ground. A queue with a single descriptor collapses
  to one shared slot, which is exactly the old behaviour.
- **Mailbox pool.** Each slot keeps its chain and reuses it whenever the next command
  needs no more blocks, so the DMA setup happens once per size class instead of once
  per command. A chain above `MLX_CMD_CACHE_MAX_BLOCKS` (64) is released on the slot's
  next smaller command rather than pinning 2.4 MiB for the life of the driver.
  Reused blocks are zeroed where a short reply or a short input tail could otherwise
  expose the previous command's bytes.
- Completion stays polled. Apple completes from a command EQ, which would need a third
  interrupt vector; this nub was granted two and keeps its first configuration for life
  (rdar://118153788), so that part is not portable here.
- A timed-out slot is never released, so nothing reuses a descriptor firmware may still
  own. The device is quarantined by then, which stops new commands at the door.
- `mlx_perf_resp` gains `fwCommandSlotWaits` (152 -> 160 bytes): how many commands
  found every regular slot busy. Zero on a serial workload; a rising count is the
  signal to raise the slot count. `mlx_rtt_bench --reg` prints it beside the sleep
  ratio.

Measured at 0.485. Bring-up itself is the deepest test the command plane has:
SET_HCA_CAP and QUERY_HCA_CAP move 4112 bytes through eight mailbox blocks, and the
card comes up, so slots and the pooled chain carry the large-command path.

Two `mlx_rtt_bench --reg 8` processes run concurrently both complete with no timeout
and no quarantine, and both report **0 slot waits** — the two clients each took their
own slot instead of serialising, which is what the ring is for. Registration cost about
doubles under that concurrency (4 KiB 265 -> 534 us, 96 MiB 19 -> 37 ms), as expected
when two clients share one card's firmware. Single-stream registration p50 is 265 us at
4 KiB, inside the 400 us spin window, so small commands no longer sleep at all.

`mlx_qp_scale` 1.92 / 3.65 / 4.32 and `mlx_client_scale` to 16 clients are unchanged
within their own run-to-run spread; the control path is not the bottleneck in either.
`run_phase3_direct_uar_gate.sh` PASS against the Spark, and P0.2 isolation, P0.3
lifetime, P1.1 quota, P2.2 ABI fuzz and the runtime gate all PASS.

Two things the measurement corrected:

- **The recorded deregistration figures are stale.** `verbs_compat` holds a userspace
  MR cache: `ibv_dereg_mr` drops a lease and the native registration lives until the
  context closes. Deregistration therefore costs 0.1 us and issues no firmware command,
  and a benchmark registering many distinct buffers exhausts the per-client mkey quota
  instead of recycling. The 1.18-1.75 ms dereg numbers in the 2026-09-07 note predate
  that cache and no longer describe this code.
- **`mlx_rtt_bench` was printing the sleep counter as a percentage of commands.** It
  counts every 1 ms IOSleep, so a 30 ms registration contributes 30, and the line read
  "144.3%" once large registrations entered the mix. It now prints milliseconds slept
  per command, and says both counters are device-wide.

## 2026-09-08 (last) — health buffer, async event decode, DCQCN counters

Three observability gaps, all of them things the driver already had the data for
and threw away.

**Health.** `MarkFatal` read two bytes of the init-segment health buffer and logged
them. It now decodes the whole thing — six assert words, the assert exit and
call-return pointers, timestamp, firmware version, hardware id, rfr_severity and
irisc_index — from mlx5's own `struct health_buffer` at BAR0 0x200, taken from the
kernel header rather than recalled. A syndrome number alone says an assert happened;
the assert words and the firmware version that produced them are what a report can be
matched against, and they are gone after the next reset. `mlx_health_resp` carries
them (32 -> 88 bytes) because this machine's kernel log channel is dead, and
`mlx_limits` prints them whenever any of them is set.

`Check` also learned Apple's device-removed test (`pollHealth`): a health counter
reading all-ones is confirmed against fw_rev, and when both are all-ones the card has
fallen off the bus. That is latched and reported. What was **not** taken from Apple is
the rest of `pollHealth`: it terminates the driver after three identical counter reads,
and on ConnectX-4 Lx that counter is a stable snapshot rather than a heartbeat, so the
same logic would kill a healthy card. The comment now says so.

**Async events.** `HandleEvent` decoded five types and dropped everything else with a
bare `default: break`. It now handles PORT_MODULE_EVENT with Apple's sub-type mapping
(`portModuleEvent` reads the same EQE byte and maps 1/2/3 to plugged/unplugged/error),
SRQ_CATAS_ERROR and CQ_ERROR, and logs the type and sub-type of anything else instead
of discarding it. The EQ subscribes to the three new types. A pulled or failing
transceiver used to appear only as a port going down with no reason attached.

**DCQCN.** `QUERY_CONG_STATUS` (0x822) and `QUERY_CONG_STATISTICS` (0x826) are wired
behind one new selector, layouts from `mlx5_ifc.h` on the Spark. Status says whether
firmware's loop is enabled for a priority; the counters are the reaction point
(cnp_handled, cnp_ignored, cur_flows, sum_flows), the notification point
(ecn_marked_roce_packets, cnp_sent) and the timestamp and accumulator period that let
two samples become a rate. The high/low halves are joined into one 64-bit counter each
rather than reported as halves nobody can add up. `mlx_cong_ctl stats [priority]
[clear]` prints them, and says explicitly when every counter is zero because nothing on
a directly attached pair marks ECN — which is the expected reading here, not a fault.

Measured at 0.487.

Health decodes to plausible firmware state on a healthy card:
`hw_id=0x0000020b` (ConnectX-4 Lx), `fw_ver=0xe01603ea`, `assert_exit=0x0085c020`
`callra=0x0085bfe4`, `irisc=4`, syndrome and rfr_severity zero. Correction to the note
above: the assert words stay zero until firmware asserts, but fw_ver, hw_id and the
assert pointers are populated all the time, so the detail block prints on a healthy
card as well — which is what makes it usable as a baseline.

DCQCN answers: priority 0 and priority 3 both report `enable=1`, so firmware's loop is
switched on, with `accumulators_period=1000000` and a timestamp that advanced between
two reads (1323461222 -> 1442391754) — the block is live firmware data, not a stale
copy, which is the check that the bit offsets are right. Every counter is zero, correct
for a directly attached pair where nothing marks ECN.

The extended event mask did not disturb the EQ: `mlx_irq_probe` reports both vectors
MSI-X, `async_irq` climbing, `setup_stage=0`, so CREATE_EQ accepted the three added
event types. `mlx_rtt_bench` p50 6.12 us and `mlx_qp_scale` 1.95 / 3.73 / 4.42 are
unchanged, `run_phase3_direct_uar_gate.sh` PASS against the Spark, and P0.2, P0.3,
P1.1, P2.2 and the runtime gate all PASS.

One defect in the tooling, found by it not printing: the health block was spliced into
`mlx_limits`'s error branch instead of its success path, so it only ever ran when the
limits query had already failed. Moved.

## 2026-09-08 (closing) — the Apple comparison is finished

`docs/DEEP-ANALYSIS.md` and `docs/MSI-X-ANALYSIS.md` were both assembled from a
changelog that was already a day stale, and stated as open several things that had been
closed: MSI-X delivery, the 73 us latency, blue flame. Both are rewritten.

DEEP-ANALYSIS is now a closed/open ledger rather than a plan. Everything Apple's DEXT
has that an RDMA driver can use has been read out of the decompilation, checked against
the kernel headers on the Spark, and either ported or rejected with a reason:

- **Ported:** `QUERY_ADAPTER` board id, `cache_line_128byte`, the 16 KiB UAR geometry,
  the growable doorbell-page directory, multiple UAR pages per client, the command slot
  ring, mailbox pooling, the health buffer decode with the device-removed check, async
  event sub-types, and `QUERY_CONG_STATUS` / `QUERY_CONG_STATISTICS`.
- **Rejected with a reason:** more blue-flame registers from a larger UAR page (measured
  false on this card); Apple's terminate-on-static-health-counter rule (that counter is
  a snapshot on CX-4 Lx and the rule would kill a healthy card); event-driven command
  completion (needs a third interrupt vector this nub cannot be given).
- **Deliberately unported:** the Ethernet flow-steering tree, which a verbs driver has
  no use for.

MSI-X-ANALYSIS keeps its SDK model, Apple reference and forum sections, and its
diagnosis section is marked superseded: the silence was not environmental, it was a
manual FLR bit write wiping the table `IOPCIMessagedInterruptController::initDevice` had
just filled, plus a wrong data value and both vectors landing on one handler.

The remaining work is no longer Apple-derived. The largest item is that the userspace MR
cache never evicts: `ibv_dereg_mr` drops a lease and the native registration lives until
the context closes, so a client registering many distinct buffers exhausts the
per-client mkey quota and starts refusing registrations. That is visible today in
`mlx_rtt_bench --reg`, which fails at its largest size every run.

## 2026-09-08 (after the review) — a leaked mkey on every repeat registration

Reading the code the rewritten DEEP-ANALYSIS pointed at turned up a defect worse than
the missing eviction it was written to describe. `ibv_reg_mr` **registered first and
consulted the cache afterwards**: on a hit it bumped the lease, returned the cached
lkey/rkey, and dropped the registration it had just made without deregistering it. One
leaked mkey per repeat registration of the same buffer, until the per-client quota
refused the next one with `0xe00002be`. The race path a few lines below already
released its redundant registration; the early path simply never did.

Fixed by looking the region up before registering it, which is also what makes the
cache a cache. The post-registration lookup is still there for the case where another
thread won the race, and now releases what this thread registered.

Measured with `mlx_rtt_bench --reg 8`, 48 registrations across six sizes:

| | before | after |
|---|---|---|
| firmware commands | 62 | 6 |
| 149 MiB region | refused every run | registers |

`mlx_rtt_bench --reg` also stopped being a registration benchmark once the cache
started working — every repetition after the first is a lease. It now prints the first
repetition beside the median, so the column means what its heading says: 340 us at
4 KiB, 1.8 ms at 1 MiB, 20.6 ms at 96 MiB, 32.9 ms at 149 MiB, against 0.0-0.2 us for a
cache hit.

Still open, and now the clearest next item: the cache has **no eviction**. Entries live
until `ibv_close_device`, so a client that registers many *distinct* buffers still walks
into the mkey and pinned-byte quotas. A lease count that reaches zero is the natural
trigger; the quota headroom the driver already reports is the natural budget.

## 2026-09-08 (after that) — the MR cache evicts

The other half of the same defect. Cached registrations lived until
`ibv_close_device`, so a client walking through *distinct* buffers still accumulated
mkeys and pinned bytes until the driver refused the next registration.

Entries with no leases are now kept for reuse and released when a new registration
needs the room, least recently used first. A hit moves its entry to the front, which is
what makes the order mean anything. Both ceilings come from the driver rather than
being invented in the shim: the mkey count from `QueryLimits` and the pinned-byte quota
from the runtime status, each taken at three quarters so the client keeps headroom for
the registration it is about to make. Deregistration of an evicted entry happens after
the cache lock is dropped, because it is a firmware command and holding a mutex across
it would serialise every other registration on the context.

Measured with a probe registering genuinely distinct buffers — the first version of it
was wrong, because `malloc` after `free` returns the same address and the cache keys on
the address, so it measured cache hits:

| workload | total | result |
|---|---|---|
| 80 x 16 MiB, byte budget | 1280 MiB against a 512 MiB quota | 80/80, mean 3.09 ms |
| 300 x 1 MiB, entry budget | 300 mkeys against a 128 limit | 300/300, mean 0.54 ms |

The mean costs are real registration costs, so nothing was served from cache; without
eviction both runs would have stopped at the quota. Reuse is unaffected:
`mlx_rtt_bench --reg 8` still issues 6 firmware commands for 48 registrations, with a
repeat costing 0.1-0.5 us against a first registration of 477 us at 4 KiB and 44 ms at
149 MiB. P0.2, P0.3, P1.1, P2.2 and the runtime gate all PASS.

This is a userspace change only; the driver does not need redeploying, but the rebuilt
`libibverbs.dylib` and `librdma_shim.dylib` do need to be in place.

## 2026-09-08 (rename) — com.mlx5.rdma.dext becomes com.melondma.rdma.dext

46 replacements across the Info.plist, the entitlements, the service-match header, the
loader, the packaging and takeover scripts and the tools, plus the documentation. The
loader app id and the two private entitlement keys moved with it
(`com.melondma.rdma.loader`, `com.melondma.rdma.entitlement`,
`com.melondma.rdma.diagnostic`).

Nothing external pinned the old name. There is no provisioning profile in the tree or
on this machine, so `com.apple.developer.driverkit.userclient-access` is granted by
plain codesign against whatever identifier the entitlement file names, and both sides
move together. The DEXT's own entitlements carry only the PCI match, no identifier.

**Two things this breaks until the driver is deployed**, both by design rather than by
accident:

1. `MLX_SERVICE_BUNDLE_ID` is an `IOPropertyMatch` on `CFBundleIdentifier`, so a
   rebuilt tool looks for the new identifier and will not find a driver still declaring
   the old one. Verified: `mlx_limits` rebuilt against the new name reports
   `no MlxPCIDriver service found` against the running 0.488. Tools and driver ship
   together from here.
2. The installed extension still carries the old identifier and matches the same card
   at the same probe score, so it has to be removed by name. `mlx_activate` now takes
   the identifier as an argument for exactly that, since a deactivation request must
   name what is actually installed and that is no longer this bundle's own id:
   `mlx_activate --deactivate com.mlx5.rdma.dext`. If sysextd refuses it because the
   installing app's identifier changed too, `systemextensionsctl uninstall <TEAM_ID>
   com.mlx5.rdma.dext` is the fallback.

`make dext`, `make check-host` and the Swift loader all build; the stale
`build/MlxRDMA.app` and developer packages were removed so the old
`.systemextension` directory name cannot ship alongside the new one.

## 2026-09-08 (correction) — the kernel log channel was never dead

Several entries above justify moving values into query selectors with "the DEXT's log
channel is dead on this machine". That is wrong, and the mistake was mine. A DriverKit
DEXT's `IOLog` output is relayed by the **kernel** process, so the predicate is
`process == "kernel"` and the lines carry a
`(com.melondma.rdma.dext.systemextension)` prefix — which is exactly what
`mlx_dev.sh do_log` has always used. My queries filtered on the dext process and its
image path and therefore matched nothing. Worse, they ran bare `log`, which this shell
shadows with a function: `log show` there answers "too many arguments" and prints
nothing at all. `/usr/bin/log` works.

Read straight out of the driver's own log at 0.489, all three of the things that were
called unobservable:

```
MlxCmd: ready (rev=5, log_sz=5, stride=6, iova=0x80000000, reg_slots=4, pages_slot=31)
QUERY_HCA_CAP: ... uar4k=0 logUarPageSz=2 uarPageSize=16384 cacheLine128=1 ...
QUERY_ADAPTER: board id 'MT_2430110027' ieeeVendorId=0x0002c9
```

The command ring reports 32 hardware slots with 4 regular and slot 31 reserved for
MANAGE_PAGES, and `0x0002c9` is Mellanox's IEEE OUI.

The selector work stands on its own merits — a value in `mlx_limits` needs no log
parsing, no time window and no root — but it was argued for on a false premise, and the
premise is corrected here rather than quietly dropped.

**Use `/usr/bin/log show --last 10m --predicate 'process == "kernel"' --info | grep
MlxPCIDriver`.**

## 2026-09-08 (measured) — nine MSI-X vectors, of which the driver binds two

Asked whether this signed build can get vectors for MSI-X, and the answer overturns
something written into these documents several times.

`ConfigureInterrupts(kIOInterruptTypePCIMessagedX, 2, 9, 0)` asks for nine. Nine
indices probe as MSI-X (`probed=9/9`), and the kernel has programmed MSI-X table
entries 0 through 8 with the platform doorbell `0xfffff000` and controller-local data
values 1 through 9. Entry 9 and above are untouched.

The `vectors=2` this driver reports is `fIrqVectors = MLX_SINGLE_MSIX_VECTOR ? 1 : 2`,
a constant describing how many dispatch sources it chooses to create — async on host
index 0, completion on index 1 — with a comment in `MlxPCIDriver.cpp` saying exactly
that. It was read here as a platform grant and used to justify calling two Apple
mechanisms unportable:

- event-driven command completion (`compHandler`), and
- multiple completion EQs (`allocCompEQs`, vector base 3, depth 1024).

Neither is blocked. Seven allocated vectors are unused. What is not yet established is
whether `IOInterruptDispatchSource::Create` binds on index 2 and above — the table
entry is programmed and the index probes as MSI-X, which is all that is visible from
outside, but that is not proof. One dispatch source and a counter settle it, and that
experiment decides whether both items become doable.

Also added to `DEEP-ANALYSIS.md`: implementation plans for the four Apple facilities
still unported — per-vport queue counters (`out_of_buffer` and the RC error set), the
node/port/system-image GUIDs, the PCAM/MCAM/QCAM capability registers, and port and
link management including PFC. Offsets and register ids in the plans come from
`mlx5_ifc.h` and `driver.h` on the Spark.

## 2026-09-08 (probe) — does a spare MSI-X index actually bind?

Nine vectors are allocated and the kernel programmed nine table entries, but neither
fact says `IOInterruptDispatchSource::Create` will succeed on an index the driver does
not already use — and that is what decides whether Apple's event-driven command
completion and its set of completion EQs are available here at all.

`ProbeSpareInterruptSources()` runs once, after the two real sources are enabled. For
every probed index that reports MSI-X and is not the async or completion index, it
creates a dispatch source, records the `kern_return_t`, and cancels it again straight
away — release rides in the cancel completion block, because Cancel is asynchronous and
releasing immediately is a use-after-free, the same rule the health timer follows.
Nothing is left holding a vector.

The result is per index in `mlx_interrupts_resp.indexBind` (288 -> 352 bytes) and
`mlx_irq_probe` prints it as a `bind` column: `BINDS` for zero, the error code
otherwise, `-` for the two indices in use. The driver also logs one summary line,
`spare interrupt indices: N bound, M refused (of 9 probed)`.

Measured at 0.490: **7 bound, 0 refused of 9 probed.** Every spare index —
2 through 8 — yields a dispatch source, and the driver's own line says so:

```
spare interrupt indices: 7 bound, 0 refused (of 9 probed)
  idx 2..8   MSI-X   0x30000   BINDS
```

So both Apple mechanisms written off earlier as unportable are available:
event-driven command completion (`compHandler`) can have its own vector, and the set of
completion EQs (`allocCompEQs` on vector base 3) can have theirs. Nothing about the two
vectors this driver binds was ever a platform limit.

The probe leaves no residue: P0.2, P0.3, P1.1, P2.2 and the runtime gate all PASS after
it, `mlx_rtt_bench` p50 6.04 us and `mlx_qp_scale` 3.68 / 4.63 are unchanged.

## 2026-09-08 (answered) — a vector above 1 delivers

The unknown left by the bind probe is settled. Binding a dispatch source is not
delivery, and nothing had shown that firmware would raise a vector above 1 or that a
source on index 2 would fire when it did.

`ProbeCompletionVector` was the right instrument but had two faults. Its bound was
`intr > 1`, a leftover from believing two vectors were all the platform gave. Worse, it
rebound the firmware EQ and left the dispatch source on its old index — so the
interrupt would have arrived where nothing was listening, and the symptom is silence,
which is the very thing this diagnostic exists to explain. It would have answered its
own question wrongly. It now moves the source with the EQ, releasing the old one from
the cancel completion block, and its bound is what probed as messaged.

Measured at 0.491 with `mlx_blocking_rtt`, the only tool that arms a CQ and therefore
the only one that proves anything about interrupts:

| vector | completion_irq over 200 iterations | events/iter |
|---|---|---|
| 1 (control) | 0 -> 200 | 1.00 |
| 2 | 200 -> 400 | 1.00 |

Firmware accepted `CREATE_EQ` with `intr=2` and the source on host index 2 fired once
per iteration, exactly as vector 1 does. Blocking RTT p50 over three runs each: vector
2 gives 114.50 / 105.21 / 104.62 us, vector 1 gives 105.08 / 105.50 / 107.50 — the same
within the warm-up spread of the first run in each series, so a higher vector costs
nothing.

Both Apple mechanisms are therefore reachable in practice, not just in principle:
event-driven command completion on its own vector, and a set of completion EQs on
vectors 2 and up. The rebind returns cleanly to vector 1 and P0.2, P0.3, P1.1 and the
runtime gate all pass afterwards.

## 2026-09-08 (implementation) — multiple completion queues

Apple's `allocCompEQs` builds one completion EQ per vector from base 3 and spreads
completions across them. This is the same idea, kept **additive**: the primary EQ and
its dispatch source stay exactly where they were, so every teardown, quarantine, FLR
and re-init path that already handles them is untouched, and up to three extra vectors
are carried alongside. Rewriting the primary into an array would have meant editing
around seventy call sites in the two most failure-sensitive paths in the driver for no
behavioural gain.

- `BringUpExtraCompletionEqs()` runs after the primary is up — without it there is
  nothing to spread and the platform is not delivering at all. For each spare index
  that probed as MSI-X it creates a dispatch source, an action, an EQ with the matching
  `intr`, then publishes before enabling so an interrupt arriving immediately finds
  both. Every step may fail without consequence: an extra that does not come up is not
  counted and the driver runs on what it got, down to just the primary.
- One handler serves every completion vector and identifies its queue by the OSAction
  it was called with, so the primary's creation path is unchanged.
- The EQ timer drains and re-arms the extras too. An EQ nobody drains stops delivering
  once its ring fills, and the timer is the insurance against a missed interrupt on any
  of them.
- `TeardownExtraCompletionEqs(destroyFirmware)` is called at all five sites where the
  primary is released; the flag is false where the card is quarantined or gone and
  DESTROY_EQ must not be issued.
- `MlxCQ::CreateCQ` binds a new CQ round-robin across the queues.
- `mlx_interrupts_resp` gains `completionEqCount` and `completionIrqByEq[4]`
  (352 -> 392 bytes), and `mlx_irq_probe` prints a `COMP_EQ` line with the per-queue
  counts. `completionInterrupts` stays the sum: it answers "did an interrupt arrive",
  which is not the same question as "did the work spread", and the spreading is the
  entire point.

Measured at 0.492, and the first measurement found a defect in this very change.

All three extra queues came up — EQ 18, 19 and 20 on firmware vectors 2, 3 and 4 — and
`COMP_EQ` reported four queues. But the interrupts did not spread: a hundred-iteration
blocking run added **one** interrupt to its queue instead of a hundred, while blocking
RTT stayed a normal 114 us and `events/iter` stayed 1.00. Work was completing promptly
with almost no completion interrupts, which is the signature of a client that has
quietly stopped using the interrupt path.

Cause: the extra queues are created before `MlxRoCE` exists, so their `AddNotifier` at
bring-up is a no-op, and the late attach was wired into only one of the two places
where the primary gets its notifier. An EQ with no notifier still takes its interrupt
and still drains, but hands the completion to nobody — the CQ is never told, the driver
never re-arms it, and the client falls back to reading its own CQE ring, fast enough
that nothing looks broken. Fixed by attaching the extras wherever the primary is
attached.

This is exactly the failure the per-queue counters were added for: the sum said
"interrupts arrive" and would have been believed.

**Re-measured at 0.493 and the spread is exact.** One client of 100 iterations puts
exactly 100 interrupts on the one queue its CQ was routed to. Four sequential clients
rotate cleanly across queues 3, 0, 1, 2, a hundred each. Four concurrent clients of 200
gain 204 / 200 / 200 / 200 — one interrupt per completion on every queue, evenly
divided.

No regression: P0.2, P0.3, P1.1, P2.2 and the runtime gate all PASS, `mlx_rtt_bench`
p50 6.00 us, `mlx_qp_scale` 3.67 / 5.02.

## 2026-09-08 (implementation) — command completions were arriving all along

Step three turned out to be far smaller than planned, and the reason is a finding
rather than a design: **`MLX_EVENT_TYPE_CMD` has always been subscribed on the async
EQ.** Firmware has been reporting every command completion as an event since the EQ
existed. Nothing decoded it, so `HandleEvent` fell through to its default case — and
only because that case learned to log unknown types a few hours ago was it visible at
all: **4477 dropped command completions in twenty minutes.**

So no command EQ and no extra vector are needed. What was added:

- `MlxRoCE::HandleEvent` decodes `MLX_EVENT_TYPE_CMD`. The EQE carries
  `mlx5_eqe_cmd`, a 32-bit bitmap of completed command slots at the start of the event
  data — the same thing Apple's `compHandler` consumes.
- `MlxCmd::CompleteFromEvent(mask)` sets a per-slot done flag. The descriptor's
  ownership bit stays the authority for reading a result: the event says "finished",
  not "the outbox is yours".
- `WaitCommandEvent` sleeps on a reentrant dispatch queue and the handler wakes it,
  following the completion path's proven `DispatchSync` + `Sleep` shape rather than
  inventing one. The sleep keeps its one-millisecond timeout, so the command timeout
  still counts whole milliseconds and its meaning is unchanged; what changes is that a
  command finishing at 1.2 ms is seen at 1.2 rather than at 2.
- Polling stays the fallback and is taken whenever there is no event path — which is
  all of Start, before the queue and the EQ exist. Every command issued then behaves
  exactly as before.
- `StopInterrupts` wakes command sleepers, so none is left behind when the interrupt
  path goes away.

**It broke bring-up on the first deploy, and the cause was the timeout accounting.**
`QUERY_VPORT_STATE` timed out on slot 0 at 0.494, the device went into DMA quarantine,
and every call after it returned `kIOReturnNotReady` — the card came up owned but with
no usable port.

The wait loop counted its timeout in **iterations**, on the assumption that each pass
slept a millisecond. That held while the only wait was `IOSleep(1)`. The event wait
returns immediately whenever the completion generation has already moved, which another
command's completion does routinely, so the loop spun, charged itself a millisecond per
pass, and declared a five-second command timed out in under a second. Nothing about
firmware was wrong; the driver simply stopped waiting.

Fixed by measuring the timeout against the clock, which cannot be fooled by how — or
whether — the wait actually sleeps. `waited` survives only as the sleep statistic. The
done flag is also consumed rather than polled: an event names its slot slightly before
the descriptor's ownership bit is visible, and a flag left set would spin on that gap
for the whole timeout.

The lesson is narrow and worth keeping: a loop that counts iterations as time is
correct only for as long as every iteration takes that time, and adding a faster wait
is exactly the change that breaks it silently.

Verified at 0.495. Bring-up reaches `PHASE2_PREFLIGHT PASS`, the card is held, and the
unhandled-event line for type 0x0a is **gone** — command completions are decoded rather
than dropped. P0.2, P0.3, P1.1, P2.2 and the runtime gate pass, `P3_DIRECT_UAR PASS`
against the Spark, `mlx_rtt_bench` p50 5.96 us with post 0.38, `mlx_qp_scale` 3.69 /
4.82, and the completion spread still lands 200 interrupts on one queue for 200
iterations.

**No latency benefit is demonstrated, and the counter that would have shown one had to
be relabelled first.** `fw_command_sleeps` counts passes past the spin window; a pass
now waits *at most* a millisecond because it ends early on the event. It was
milliseconds while the only wait was `IOSleep(1)`, and reporting it as milliseconds
after the event wait landed would have been the same mistake as the timeout, twice in
one change. It now reads "waits past the spin window, each up to 1 ms" — 4.17 per
command over a registration benchmark. Whether the event wake shortens those waits in
practice needs a measurement this counter cannot make.

What the change is worth on its own terms: firmware's own report of which command
finished is no longer discarded, and the wait ends on that report instead of on a
timer tick.

## 2026-09-08 (Apple parity) — queue counters and identity GUIDs

Two of the four facilities still unimplemented relative to Apple's DEXT, both read-only, both in
one pass because they touch the same files.

**Per-vport queue counters** (`vPortQueryQCounter`). Cheaper than the plan said: the
plan assumed `ALLOC_Q_COUNTER` plus writing a counter id into every QPC. Reading the
headers instead of the plan, `query_q_counter_in` carries `counter_set_id` at bit 0xf8
and a QP's `counter_set_id` in its QPC is zero unless something writes it — nothing
here does — so set 0 is already where this driver's traffic lands. One command, no
allocation, no change to QP creation. Sixteen counters are exposed, led by
**`out_of_buffer`**: packets dropped because nothing was posted to receive them, the
one number that names a starved receiver while every port counter stays clean. The rest
are the RC error set — out of sequence, packet sequence errors, RNR NAK retries, retries
exceeded, local ack timeouts, and the local and CQE error pairs.

**Identity GUIDs** (`queryNicVPortNodeGuid` and friends). No new command at all: the
driver already issues `QUERY_NIC_VPORT_CONTEXT` with a 272-byte reply to read
`roce_en`, and `system_image_guid`, `port_guid` and `node_guid` sit in that same reply
at bits 0x140, 0x180 and 0x1c0 of the context. They now reach `mlx_query_device_resp`
(48 -> 72 bytes), the shim, and `ibv_device_attr` as `node_guid` and `sys_image_guid` —
byte-swapped there, because rdma-core keeps them big-endian and a consumer comparing a
GUID against one read on Linux must get the same bytes. Before this, a consumer that
keys a connection on `node_guid` got nothing.

`mlx_limits` prints both. Verified at 0.496: the GUIDs read
`0x98039b0300806a94`, derived from the card's MAC and identical across node, port and
system image.

**The counter shortcut was wrong and firmware said so.** Reading counter set 0 answers
`fw_status=3` (BAD_PARAM), syndrome `0x1507c` — the opcode exists, the parameter does
not. Set 0 is not readable without allocating one, which is what the plan said before I
talked myself out of it on the strength of the QPC field defaulting to zero. Corrected
to the plan's shape: `ALLOC_Q_COUNTER` once at bring-up, the returned id written into
every QPC at `CreateQP` so traffic accumulates there, and the query aimed at that set.
A request for set 0 now means "the device's own set". Allocation failing is not fatal —
the counters are simply unavailable.

A second, smaller fault the same run exposed: the shim mapped both
`kIOReturnUnsupported` and `kIOReturnBadArgument` to `-ENOTSUP`, so a firmware
BAD_PARAM printed as "not supported by this DEXT" and pointed the search at the wrong
thing for a deploy. Only an absent selector is ENOTSUP now.

**And a third, which was the actual cause.** `ALLOC_Q_COUNTER` had been succeeding all
along; the driver read its answer at the wrong offset. `counter_set_id` sits at bit
0x58 of `alloc_q_counter_out`, after a 24-bit reserved field — the code read 0x40, the
top of that reserved field, and got a guaranteed zero. Zero was then taken to mean "no
counter set", so the query was refused before it was ever sent. Read at 0x58 now, and
allocation success is tracked in its own flag rather than inferred from a non-zero id:
a validly allocated set may legitimately be numbered zero, and inferring otherwise is
what hid the wrong offset for a deploy.

**Fourth attempt — and it broke the card.** With the set allocated
(id 1) and the query answering, every counter still read zero through 5000 loopback
RDMA writes and a peer exchange. `counter_set_id` is an **optional parameter of the QP
state transition** — `MLX5_QP_OPTPAR_COUNTER_SET_ID`, bit 25 in mlx5's `qp.h` — not a
plain QPC field. Written at `CREATE_QP` alone, firmware ignores it. Written into the RST2INIT
transition with that bit set, **firmware refused the transition outright**: every QP
failed RST->INIT, the card came up unable to create a working pair, and P0.2, P0.3,
P1.1, the runtime gate and the peer gate all failed at once. Reverted — RST->INIT
declares no optional parameters, which is what it did before and what works.

The bit is real; RST->INIT is not the transition that accepts it, and which one does has
not been established from anything better than a guess, which is exactly how the
previous three attempts went.

**Status of this feature, stated plainly: the queue counters do not work.**
`ALLOC_Q_COUNTER` returns set 1, `QUERY_Q_COUNTER` answers without error, and every
counter reads zero through 5000 loopback RDMA writes. Four hypotheses, four wrong. The
plumbing was verified end to end each time and still produced nothing, which is the
shape this failure keeps taking — every call succeeding is not evidence that the
feature works. What is still unchecked: whether a QP's QPC actually holds the counter
set after its transitions, which needs a `QUERY_QP` readback no tool can issue today,
and whether these vport counters register loopback traffic at all. The peer write gate
that would settle the second question fails at its RoCE-address readback before any
traffic runs, and that failure is its own question.

The GUIDs from the same pass are correct and verified: `0x98039b0300806a94`.

Recovery confirmed at 0.500: P0.2, P0.3, P1.1, P2.2 and the runtime gate all PASS,
`P3_DIRECT_UAR PASS` against the Spark, `mlx_rtt_bench` p50 6.00 us with post 0.42,
`mlx_qp_scale` 3.68 / 4.34, and the completion queues still take one interrupt per
completion. The only thing left behind by the four attempts is a counter set that is
allocated and readable and counts nothing.

Remaining from Apple: the PCAM/MCAM/QCAM capability registers and port and link
management including PFC. Neither fits one pass — the first is only worth doing if the
ACCESS_REG selector is gated on it, which risks refusing a register that works and can
only be checked by trying them all, and the second is mostly a write path that needs a
switched fabric this bench does not have.

## 2026-09-08 (Apple parity) — queue counters actually count

**`counter_set_id` belongs in the RST->INIT QPC body, not in the optpar mask.** The
queue counters had been allocated, bound and queried without a single failed command,
and read zero through every kind of traffic. `mlxEncodeRst2InitQpc` now writes the
counter set at bit 0x60 of the QPC with an empty optional-parameter mask.

Five attempts, four wrong. Set 0 is not readable without allocating; firmware answers
BAD_PARAM. The allocated id is at bit 0x58 of the reply, not 0x40. Writing the field at
CREATE_QP alone does not survive. Naming it in `MLX5_QP_OPTPAR_COUNTER_SET_ID` on
RST->INIT made firmware refuse the transition outright, and every QP on the card failed
to be created until that was reverted.

That refusal was the answer rather than a dead end. For this transition the field is not
optional, so it belongs in the QPC like p_key and port. And because the CREATE_QP value
did not survive, firmware applies the whole transition-relevant field set from the
supplied QPC, so a zero there overwrote what creation had chosen. The optpar bit is for
rebinding a live QP's counter from RTS, a different operation.

**The diagnostic that ended it.** `MlxQP::QueryQP` logs `counter_set_id` next to
`uar_page`. The neighbouring field is the point: a sane `uar_page` proves the QPC parse
is aligned, so a zero counter set beside it is the real value and not a misread. Live
QPs now log `state=1/2/3 counter_set_id=1 uar_page=4` across all three transitions. Four
rounds were spent guessing because every call kept succeeding, and a working call chain
was read as a working feature.

**Verified.** Four loopback RDMA writes and two loopback RDMA reads, one counter tick
each.

| After | Value |
|---|---|
| `rx_write_requests` | 4 |
| `rx_read_requests` | 2 |
| every error counter | 0 |

**How to read this set, proved on the wire.** Every counter in it belongs to the
receiving side. The phase-3 write gate then sent 1024 one-sided writes from the Mac to
the Spark at 19.77 Gbit/s. The Mac's `rx_write_requests` did not move, and the Spark's
climbed by exactly 1024. So a requester reading zero is correct behaviour, not a fault,
and both sides count the same events. Measuring the Mac's own set needs loopback on the
Mac, or a peer that writes into it.

| Counter | Before | After 1024 Mac to Spark writes |
|---|---|---|
| Mac `rx_write_requests` | 4 | 4 |
| Spark `rx_write_requests` | 344050 | 345074 |

Command layouts were re-checked against the Spark's own `mlx5_ifc.h` and all offsets
match: `counter_set_id` at 0x58 in the alloc reply and 0xf8 in the query request,
`clear` at 0xc0, `rx_write_requests` at 0x80, `out_of_buffer` at 0x180, and
`counter_set_id` at bit 0x60 of the QPC.

Of the four Apple facilities left unported, two now remain: the capability registers
PCAM/MCAM/QCAM, and port and link management including PFC.

## 2026-09-08 (Apple parity) — the userspace provider read against the code

Second reference: analysis of Apple's `libmlx5.dylib` data path.
Its five actionable points had been copied
into the analysis as open items. Checking them against the source closes three and
opens two, plus two facilities the reference names in passing that MelonDMA does not have.

**Closed, because they were already done.** The SQ doorbell record is published before
the doorbell on both paths, in Apple's order and at Apple's offset: the shim stores the
byte-swapped producer index to `db[1]` between two write barriers, and the DEXT does the
same at every post site. MelonDMA carries one barrier more than Apple. The inline length
unit matches too, `ds` being the low byte of `qpn_ds` in units of 16 bytes on both sides.
The MR cache, which the reference calls a MelonDMA advantage rather than a parity gap,
landed earlier the same day.

**Open, and both are correctness rather than performance.**

Nothing serialises two threads posting on one QP. Apple's receive path has an explicit
single-batch guard; MelonDMA's direct send and receive paths advance `sq_head`/`rq_head`
with no lock and no atomic, so two threads compute the same ring index and write the same
WQE slot. rdma-core's mlx5 takes a per-queue spinlock unless the QP is created
single-threaded, and MelonDMA ships a libibverbs compatibility layer presenting
rdma-core semantics.

Shared blue-flame registers are detected and then ignored. The allocator's own policy
ends "if the pool is full, share the least-loaded", it returns `MLX_QP_BF_SHARED`, and
the shim logs that concurrent posts serialise on the register. Nothing serialises on it;
the flag is set at creation and never read again. Two consequences: the toggle is
per-QP where it belongs to the register, so two sharers can write the same half twice in
a row and a write-combining mapping may merge the second doorbell away; and the 64-byte
blue-flame copy is unlocked, so interleaved posts hand the card a torn control segment.
Sharing begins at the seventeenth QP of one client, four UAR pages at four registers
each. `mlx_qp_scale` has only been run to eight, so this is an unguarded path rather
than a measured failure.

**Two unported facilities.** The HCA core clock page, which Apple maps alongside the UAR
and the rings: MelonDMA declares `timestamp_h`/`timestamp_l` in the CQE and discards
them, and does not read `device_frequency_khz` into `MlxHcaCaps` at all. Mapping it turns
a completion timestamp into a real time and gives one-way latency instead of a halved
round trip. And scatter to CQE, `cs_req`/`cs_res` in the QPC, which Apple's provider
supports and MelonDMA does not; it is the only item here that could move latency rather
than diagnostics, and also the least certain on a ConnectX-4 Lx.

## 2026-09-08 (implementation) — post-path serialisation and the HCA clock

Three of the four gaps the userspace-provider reference turned up are closed. The fourth is
deliberately left alone.

**Posts on one queue pair are serialised.** Every public posting entry point now
forwards to its body under the QP's own lock: batch and single send, multi-SGE send,
inline, atomic, local invalidate, and both receive paths. `rdma_post_send` and
`rdma_post_recv` are deliberately left unwrapped because they delegate to other entry
points, so a post takes the lock exactly once. On by default, matching rdma-core's mlx5
provider and the contract the libibverbs layer here advertises;
`MELONDMA_SERIALIZE_POST=0` opts out.

**Shared blue-flame registers carry the register's toggle under the register's lock.**
The shim keeps a per-device table of blue-flame registers, each with its own toggle and
its own lock. A QP the driver reported as sharing binds to that record; every other QP
keeps its private toggle and a null lock, so the private path costs one predicted branch
and its numbers are untouched. Sharing only happens between QPs of one client and a
client is one process, so the table needs no ABI change. This closes both halves of the
defect: a per-QP toggle that let two sharers write the same half twice in a row, which a
write-combining mapping may merge into one lost doorbell, and an unlocked 64-byte
blue-flame copy that could hand the card a torn control segment.

**The HCA internal timer is readable, with its frequency.** `device_frequency_khz` at
capability bit 0x4e0 now reaches `MlxHcaCaps`, which carried no notion of the card's tick
rate before. A new selector returns the 64-bit timer from init-segment offset 0x1000
together with the host clock sampled between the halves, retrying when the high half
moves because the two halves are separate registers and the low one can wrap. The CQE
already declared `timestamp_h` and `timestamp_l` and discarded them; they now have a
unit.

Read as a command, not as a mapped page, unlike Apple. On a 16 KiB host page the
smallest window containing the timer also contains the command doorbell and the
command-queue address, and exporting that to an untrusted client to save a syscall buys
nothing: correlating the two clocks is an occasional calibration, after which converting
a timestamp is arithmetic with no device access.

The offset came from compiling `offsetof` against the Spark's own `device.h` rather than
counting the struct by hand, which was worth doing: the health buffer is 64 bytes, not
the 76 a hand count gives.

`mlx_limits` takes two clock samples a known interval apart and checks the measured tick
rate against the rate firmware reports. A printed tick count would prove nothing.

**Measured on the card, DEXT 0.508.** The clock verifies itself: two samples a known
interval apart give a tick rate that matches the rate firmware reports, so this register
really is the clock behind the CQE timestamps.

| Reading | Value |
|---|---|
| Firmware `device_frequency_khz` | 156250 |
| Measured from two host-timed samples | 156249 |

The posting lock costs about 2% of round-trip time and nothing measurable on the post
itself. Three runs each of the blue-flame path, which fires on every post in this bench.

| | post p50 | RTT p50 |
|---|---|---|
| Lock on, the default | 0.42-0.46 us | 5.96-6.04 us |
| `MELONDMA_SERIALIZE_POST=0` | 0.42 us | 5.83-5.88 us |

One earlier reading needs correcting rather than explaining away. The bench has two
modes and they are not comparable: its default drives the blue-flame path and reports
post p50 near 0.42 us, while `--post` sweeps SGE counts without blue flame and reports
0.62-0.67. A 0.42 against a 0.67 from those two modes is not a regression, and the first
hypothesis here, that the shared-toggle indirection had cost 0.25 us, was wrong. The
private doorbell path was restructured anyway to hold no indirection and no lock at all,
which is the better shape regardless of what it measures.

Gates after the change: P3_LOCAL, P3_DIRECT_UAR, PHASE3_WRITE at 19.77 Gbit/s, loopback
write and read, and the queue counters still counting.

**Scatter to CQE, not attempted.** `cs_req` and `cs_res` exist in the QPC, but what to
write into them is internal to the kernel driver and to rdma-core's provider source,
neither of which is on this bench; the installed `mlx5dv.h` does not carry the values and
the Apple reference mentions the feature only in prose. Four rounds have already been lost in
this project to values recalled instead of read, so no remembered constant is going into
a QPC. The value is lower than it looks in any case: it is a responder-side optimisation,
and the headline path here is one-sided RDMA WRITE, which produces no responder
completion at all.

---

## 2026-09-09 — cross-machine UD and SRQ peer tests PASS (Spark)

Both §2.5 peer gates now run over the wire, not just loopback. Connection made through
`ssh spark` (the Spark's RoCE port is `rocep1s0f1`, GID
`192.168.200.2` on `mac-rdma-bond`). The standard rdma-core `ud_pingpong`/`srq_pingpong`
were built against the compat layer with the macOS patches now kept in
`tools/macos_endian_shim.h` and `tools/mlx_pingpong_roce_shim.c`.

Two real findings, both test-plumbing rather than driver:
- the Mac GID is per-client (not set at bring-up), so the client needs
  `ibv_mlx5_configure_roce` first; and `peer_mac` must be the Spark's real RoCE MAC
  (`4c:bb:47:7d:a1:a5`), not loopback — with loopback the RDMA frames went nowhere and the
  client hung with zero Spark `port_rcv_packets`.
- the pingpong handshake port is firewalled on the Spark, so the TCP exchange runs
  through an SSH `-L` tunnel.

Results: UD 1000 iterations ~88 us/iter both directions; SRQ (16 QPs on one SRQ) 1000
iterations, 29.8 us/iter Mac / 38.2 us/iter Spark; Spark `port_rcv_packets` advances,
confirming real wire traffic, and the stamped payload is byte-checked each round.




## 2026-09-08 (health) — syndrome names

A syndrome is now named as well as numbered. `MlxHealthSyndrome.hpp` transcribes the
table from `mlx5_ifc.h` (`MLX5_INITIAL_SEG_HEALTH_SYNDROME_*`) and `health.c`
(`hsynd_str`, Linux v5.9) — ground truth, not recall, per the rule that cost this
project several rounds elsewhere. `MlxHealth::MarkFatal` logs the name beside the
number, `mlx_limits` prints it, and host tests pin the table including the healthy
`0x0 = "none"` case that `hsynd_str` itself omits (it is only called on a nonzero
syndrome).

## 2026-09-08 (Apple parity) — PTYS/PFCC semantic decode

PTYS and PFCC are now decoded to semantic link/flow-control state, with ground truth
from `mlx5_ifc.h` and the legacy protocol table in `port.h` (Linux v5.9) — the same
headers the rest of the driver is checked against, not recall. `MlxPortRegs.hpp` holds
the field offsets and `mlxPtysSpeedMbps`, pinned by host tests against the live payloads.

**A proto-mask bug hid the whole decode.** The first PTYS read sent `proto_mask=1`
(`MLX5_PTYS_IB`) and came back with `eth_proto_*` all zero and `ib_proto_*` populated —
which read as an empty register until the mlx5_ifc.h layout and Apple's own
`queryPortProtoCap`/`updateCarrier` offsets were checked. The Ethernet view needs
`proto_mask=4` (`MLX5_PTYS_EN`). Fixed.

**Live result.** `eth_proto_oper = 0x40` = **40GBASE_CR4**: the network port is a 40
Gbit/s link, so the ~25–28 Gbit/s ceiling this bench measures is the PCIe Gen3 x4 tunnel,
not the network side. PFCC reads `pptx=pprx=1` (802.3x global pause on, both directions,
auto-negotiated) and `pfctx=pfcrx=0` (per-priority PFC off) — the fact that makes a
DCQCN measurement interpretable: ECN/DCQCN is the only congestion mechanism in play.

`mlx_query_port_resp` carries `linkSpeedMbps`, `pauseTx`, `pauseRx`, `pfcTxMask`,
`pfcRxMask` and `pfcPrioMask`; the shim mirrors them in `rdma_port_attr`, and
`mlx_port_link` prints the decode. `activeSpeed` stays the `QUERY_VPORT_STATE` value.
PFCC writes and PAOS/protocol changes remain deferred behind a switched-fabric test.

## 2026-09-08 (closing) — capability maps and UD teardown

The remaining read-only Apple parity work now has a stable surface and live verification.

**PCAM/MCAM/QCAM.** `MlxRoCE` reads PCAM `0x507f`, MCAM `0x907f` and QCAM `0x4019`
once during initialization with 80-byte payloads. Successful maps are cached in
`MlxHcaCaps`; a best-effort failure does not block RDMA bring-up. `QueryCapRegs` returns
version 1, a valid mask and all three raw maps. The shim exposes `rdma_query_cap_regs` and
`mlx_cap_regs`. Raw `ACCESS_REG` is now whitelisted: PPCNT, MPEIN and MPCNT remain valid;
PCAM/MCAM/QCAM are valid only after a successful bootstrap read; unknown IDs return
`kIOReturnUnsupported` before reaching firmware. Live result: `valid_mask=0x7`.

The maps are kept raw. Their semantic per-bit group names are not guessed without a
generation-specific IFC definition.

**UD teardown.** UD loopback now passes repeatedly on the active DEXT with no
`destroy_qp`, `destroy_cq` or `dealloc_pd` errors. The root cause was a trusted fast-path
shadow left inconsistent after the kernel-owned CQ consumed the UD receive: the DEXT
advanced the tails past the client snapshot, so `RefreshFastPathStateLocked` failed.
`DestroyQP` now flushes only that invalid-shadow case via `2RST_QP` and still refuses a
valid shadow with genuine in-flight WQEs (`kIOReturnBusy`), which is what `P0.3_LIFETIME`
checks. The speculative firmware `2ERR_QP`/retry fallback was removed — firmware never
refused `DESTROY_QP`; the `busy` was the driver's own shadow guard.

Live baseline: DEXT `0.515`, UAR 16 KiB, blue flame enabled, link up at 320, zero port
errors/discards/pause, and `UD_GATE PASS`. PFCC writes, PAOS and protocol changes remain
deferred because they need a switched-fabric test and can disrupt the only network path.



| Metric | Value |
|---|---|
| Kernel-mediated RTT (synchronous ping-pong) | ~73 µs / ~13,700 msg/s (latency-bound) |
| Direct UAR+CQ RTT (mlx_rtt_bench, 64 B) | p50 **8.67 µs**, p99 12.08 (kernel fallback p50 53.92) |
| Single-QP RDMA WRITE, 1 MiB | 20.1–20.7 Gbit/s |
| 8-QP aggregate | 21.16 Gbit/s |
| Pipelined all-gather 4/16 MiB | 23.15 Gbit/s |
| Mac → Spark transmit | 21.0 Gbit/s |
| Mac ← Spark receive (before `iommu.passthrough=1`) | 13.4 Gbit/s |
| Mac ← Spark receive (after `iommu.passthrough=1`) | **23.0 Gbit/s** |
| MSI-X wakeup (two machines) | median 80 µs / p99 88 µs |
| Practical host-link ceiling | ~25–28 Gbit/s (theory ~31.5) |

Production gates P0/P1/P2/P3 (live-verified): P0.1 1M SEND/RECV + recreate + READ/WRITE +
RNR/retry + reconnect; P0.2 multi-client isolation; P0.3 lifetime/stale-handle; P1.1 quotas;
P2.1 QueryStats; P2.2 ABI-fuzz 24/24; P2.3 authentication (HMAC-SHA256); P3 inline (512 B) +
atomics + SL=3 + solicited_only + GID-table + DCQCN roundtrip — all PASS.

External blockers: Apple entitlements (`com.apple.developer.driverkit.transport.pci` +
`...userclient-access`) — pending; no-FLR re-init does not pass on this firmware (FLR recovery
is the working fallback); `MlxHealth` is a skeleton.
