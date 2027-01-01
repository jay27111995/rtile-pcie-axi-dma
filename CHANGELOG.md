# Changelog

## v8.0 - unreleased (engine pipelining: H2C 15.9 GB/s, C2H 19.1 GB/s)

**Both engines stream with read-ahead; the bridge takes completions in
every TX state and queues host writes. Build 0x63 (64 host reads, 512-bit,
timing met): H2C to DDR4 15939 MB/s (the RX path's 16 GB/s), C2H from DDR4
19101 MB/s (the DDR4 read rate) at 4 GB - 1, Gen4 x16, NUMA-pinned (v7:
10105 / 3139).**

- H2C streaming: the write side is a planner (pops the chunk, sends its
  local AW at once, computes the lane shift and per-lane selects) and a
  streamer (each R beat becomes a W beat; one held beat for a lane shift,
  at most one tail beat per chunk). No chunk buffer; B responses are
  counted, the next chunk does not wait for them (MAS 3.2.4).
- Bridge: R beats leave one per cycle (the R queue counts the pop of the
  same cycle); up to v7 one every other cycle.
- Bridge TX arbiter: while `dma_block_r` holds `rx_st_ready` low, TX_IDLE
  no longer acts on the (untaken) RX beat when the DMA work stopped being
  sendable; before, the BAR request could run twice (latent, found in the
  timing path of build 0x50).
- `tb_rtile` test 34: H2C streaming rate (4 KB, cycles to the MSI-X); the
  v7 engine fails it. 4 KB H2C at 512 bits: 167 cycles (v7: 232), at the
  RX path's 32 B per cycle. 36/36 checks at all widths and 1-64 reads.
- Hardware (Gen4 x16, 16 MB x 10, NUMA-pinned): H2C to DDR4 13210 MB/s
  with 32 reads (0x58), 14018 MB/s with 64 reads (0x57, Extended Tag);
  v7: 10062. C2H unchanged at 3150 MB/s. 4 KB H2C 2148 MB/s (9.4.14).
- 64 reads in flight timing (0x52-0x56): per-slot `s_next` / `s_done`
  adds with one-hot enables, R output and skid registers instead of the
  2-entry R queue, BAR write response registered, H2C `wvalid` and
  last-R-beat flag registered, W queue next values computed before
  `wready` (appendix A).
- C2H read-ahead and streaming: the engine sends local reads for up to 4
  chunks ahead and streams their R beats into host W beats (the H2C
  streamer with the sides swapped, no chunk buffer); `ddr_axi` takes the
  next read burst once the previous one's lines are queued (up to 4
  waiting, 16 lines in flight); the bridge has a fill and a TX buffer for
  host writes, so the next MWr fills while TX sends one. Simulation, C2H
  64 KB from DDR4 at 512 bits: 66.7 -> 14.8 cycles per 512 B; 4 KB from
  the local RAM 279 -> 127 cycles.
- `tb_rtile` test 35: C2H rate from DDR4 (64 KB, byte-exact, rate bound;
  the v7 engine fails it). 37/37 checks at all widths and 1-64 reads.
- Hardware (16 MB x 10, NUMA-pinned): C2H from DDR4 3150 -> 11732 MB/s
  (0x5B, 64 host reads; 0x5C, 32 reads: 11748), H2C 14061 MB/s. A 32-line
  response FIFO in registers failed timing (0x59 / 0x5A); 16 lines met.
- Bridge: the BAR read "CplD ends here" compare is a register
  (`bar_rd_cpl`, timing 0x5A).
- C2H: the `ddr_axi` read response FIFO is a block RAM
  (`ddr_async_bfifo`, 64 deep, register output buffer; reads only crossed
  entries), 32 lines in flight. Simulation, test 35: 14.8 -> 13.8 cycles
  per 512 B.
- H2C: the bridge takes CplD and data beats in every TX state; only
  requests wait for `TX_IDLE`. `rx_seg_fifo` stores a per-segment
  "request header" bit (`out_req` -> `top` / bridge `rx_st_req`), so
  `rx_st_ready` stays a function of registers. Simulation, 4 KB H2C at
  512 bits (test 34): 167 -> 153 cycles. The testbenches hold an RX beat
  until it is taken.
- Bridge R queue: 3 entries, room checked from registers only, `rvalid`
  from a flop (0x5E failed by 0.012 ns with the same-cycle pop counted).
- Hardware (16 MB x 10, NUMA-pinned): 0x5F (64 reads) H2C 15760 MB/s
  (15941 at 4 GB - 1, the RX path's 16 GB/s), C2H 15937 MB/s (16376 at
  4 GB - 1); 0x60 (32 reads) H2C 13491 / 14553, C2H 14716 / 16343.
- DMA performance counters (registers 0x40-0x70, MAS 3.2.2.5): busy
  cycles, source wait / held, destination W / AW stalls, reads in flight
  at their limit, DDR4 port out of line credits; per transfer, printed by
  `dma_test ddr` with `DMA_TEST_PERF=1` and by `tb_rtile` test 35.
- Bridge AW queue (2 entries): the next write's geometry is loaded when the
  fill buffer is copied out, so its W beats follow without the AW gap.
  Simulation, C2H 64 KB: 13.8 -> 12.9 cycles per 512 B (the simulated DDR4
  line rate). C2H reads ahead 8 chunks (`LRD`), `ddr_axi` keeps 8 bursts
  pending (`RPD`).
- Bridge BAR path: AR / AW / W state moves on the dropped valid
  (registers), the MWr payload shift done at the fill -> TX copy (timing,
  0x61).
- Hardware (NUMA-pinned): 0x63 (64 reads) C2H 19101 MB/s at 4 GB - 1, the
  DDR4 read rate (0x5F: 16376), H2C 15939; 0x64 (32 reads) C2H 19104, H2C
  14558. Perf counters, 256 MB: C2H 13.4 cycles per 512 B (DDR4 bound),
  H2C 16.0 (RX path bound).
- AXI master sniffer: 254 entries (256 left entries 254-255 outside the
  8 KB window); `axi_sniffer` rejects a `DEPTH` that does not fit.
- Bridge BAR completions return the request's full 10-bit tag (T9 / T8 in
  DW0), TC and Attr (PCIe 6.0 2.2.6.2, 2.2.9). Up to 0x63 only tag bits
  7:0 went back and TC / Attr were 0: on a host whose root port sends
  10-bit tags (dut19) the completion did not match, the read timed out
  and the error, handled firmware-first, hung the host. `tb_rtile` test
  36 (the old bridge fails it).
- Bridge BAR completions report Byte Count and Lower Address from the
  request's byte enables (PCIe 6.0 2.3.1.1); up to 0x65 whole DWs were
  reported, which a checking host may treat as Malformed. `tb_rtile` test
  37 (the old bridge fails it).
- dut19 (Gen5 x16, 10-bit tags, firmware-first errors): 0x65 passes every
  hardware check, H2C 15957 / C2H 19105 MB/s at 4 GB - 1 (the BERT record
  of the earlier hang showed one of our BAR CplDs as the fatal error).
- `fpga/axi_bridge_hw.sv`: `` `timescale `` and `` `default_nettype `` on
  separate lines again (a formatter had joined them; Quartus accepted it,
  the Verilator build of `sim_server` did not).
- Build 0x4F: v7 RTL with the generated register decode, hardware-checked
  (same as 0x4D).
- Register map as a single source: `regs/bar0.rdl` (SystemRDL) ->
  `regs/gen_regs.py` -> `host/lib/bar0_regs.h` (host tools),
  `rtl/bar0_regs_pkg.sv` (BAR decode in `top`, register decode of the DMA
  engine, DDR4 block and PCIe status page) and the register tables in the
  docs; `--check` for stale outputs. No register changes: the RTL decodes
  the same addresses.
- Interface waveforms from simulation (`docs/wave`, docs 6.9): CplD to R
  beats, H2C chunk sequence, DDR4 AFI write / read. `tb_rtile`:
  `TB_VCD_TEST=<n>` dumps one test, AFI edges are dumped too.
- Found with them: the bridge returns R beats every other cycle (16 GB/s
  at 512 bits, MAS 2.2.4.4), and AXI master sniffer entries 254-255 lie
  outside the BAR window (8.6.1; the host tools now read 254 entries).
- Docs: design versions v6 / v7 named (chapter 9, appendix A,
  CHANGELOG), 4 KB per version for v6 / v7 measured (9.4.13), v7 limits
  table (9.6), roadmap phase 5 (9.7.5).

## v7.0 - unreleased (host reads in flight: H2C 10 GB/s)

**H2C keeps up to `MAX_RD` host reads in flight (in-order read-ahead).
Build 0x4D (32 reads, 512-bit, timing met): H2C to DDR4 10062 MB/s at 16
MB, 10105 MB/s at 4 GB - 1 (630 MB/s with one read, 0x41). See [9.4.12](docs/9-performance.md#9412-design-v7-host-reads-in-flight-builds-0x41-0x4d).**

- Bridge: `MAX_RD` read slots in a ring, MRd tag = slot, CplDs of any tag
  in any order into a banked read buffer, R beats in request order
  ([2.2.4](docs/2-pcie-bridge/mas.md#224-host-read-path-mrd)). CplD beats
  now count only when taken (`rx_st_ready`): with reads in flight a CplD
  can be in progress while TX sends the next MRd.
- DMA H2C: read issuer (chunk planning, up to `MAX_RD` ahead) and write
  side linked by a chunk FIFO
  ([3.2.4](docs/3-dma-engine/mas.md#324-h2c-engine)).
- `DMA_MAX_RD` in `top` / `axi_bridge_hw`, `build_fpga.sh <rev> [width]
  [max_reads]` (SOF `-rd<n>`), `DMA_RD=<n>` for `run.sh` /
  `build_sim_server.sh`.
- PCIe status page at BAR0 0xA000: TX credit registers moved there from
  DMA 0x40 / 0x48, CAPS (`MAX_RD`) at 0xA010; `dma_test credits` prints
  it. Unmapped space is 0xB000-0xFFFF.
- `tb_rtile`: host read model with latency, jitter and reordered CplDs
  (`TB_CPL_LAT`, `TB_CPL_JIT`, `TB_CPL_REORDER`), tag reuse check; test 33
  (reads in flight). 35/35 checks at 1-64 reads and all widths.
- Builds 0x3F / 0x40 failed setup (new R-side and chunk FIFO paths);
  0x41 (1 read) +0.009 ns, 0x42 (8 reads) 0.000 ns.
- 16 / 32 reads (0x43-0x4E): CplD beats registered before the slot
  lookup, one-hot tag, MRd pending and header fields in registers, slot
  state without reset and in registers, own reset chain for `ddr_test`.
- `rx_seg_fifo`: drains one segment per cycle (was one every 2 cycles, 8
  GB/s) and absorbs 128 cycles after `rx_ready` drops (was 33). With 32
  reads in flight the old FIFO overflowed and lost CplDs (H2C hang on
  0x49 / 0x4A); new `run_rx_fifo.sh` drain-rate test.
- Debug registers 0xA018-0xA038 (slot pointers, `s_sent`, CplD / MRd
  counters, RX FIFO overflow, H2C state), printed by `dma_test` on a
  timeout and by `dma_test <dev> rddbg`.
- `ddr_axi`: own read-request strobe (timing).
- Removed the stale `tb_dma.cpp` / `run_dma.sh` (covered by
  `run_dma_burst_test.sh`, which takes `DMA_RD=<n>`); shell scripts
  formatted with `shfmt`.

## v6.0 - unreleased (DDR4: own controller, DMA to / from DDR4)

**On-board DDR4 channel 0 (8 GB) through the EMIF hard PHY in PHY-only
mode with our own controller (build 0x3C: 19.1 GB/s pattern test on the
FPGA, C2H from DDR4 3135 MB/s); DMA to / from DDR4 up to 4 GB - 1
byte-exact (0x3E). See [DDR4](docs/4-ddr4/spec.md) and
[9.4.11](docs/9-performance.md#9411-design-v6-ddr4-controller-build-0x3c).**

### DDR4 controller (builds 0x39-0x3C)
- `rtl/ddr4_ctrl.sv` (afi_clk): in-order 64 B line requests, open-page
  policy per bank (16), one command per afi cycle, a down-counter per
  timing rule (tRCD, tRP, tRAS, tRC, tRTP, write recovery, tRRD_S/L,
  tCCD_S/L, tWTR_S/L, tRTW, tFAW, tRFC), up to 24 reads in flight,
  refresh every 7.5 us with priority.
- `ddr_test`: the bring-up sequencer replaced by a job engine and a
  request mux (BAR job first, DMA port otherwise).
- `tb/ddr4_model.h`: tRRD / tFAW / tCCD / tWTR / tRTW checks, mutation-
  tested; `run_ctrl.sh`: controller random traffic at afi_wlat 1 / 2 / 3.
- Build 0x3C: ddr test 8 GB x 3 seeds 0 errors at 19100 / 19150 MB/s
  (was 753 / 565); C2H from DDR4 3135 MB/s (was 512), H2C to DDR4 628
  MB/s (one host read outstanding).
- Kernel 7.0 hosts: root port `power/control` on before the remove step
  (8.4).

### Sniffer fixes, large DMA (builds 0x3D-0x3E)
- Sniffers: event queues, capture on the handshake, PCIe depth 124; each
  TLP and each AXI AW / W / B recorded once, `lost` counted.
- `bw_test` re-enabled: 1 M back-to-back BAR writes and reads without a
  hang. Timing: `axi_ram` write port registered, sniffer queue enables
  from registers only, TX adapter `not_full` register (0x3E met).
- `dma_test ddr`: buffer B at IOVA 0x4_0000_0000, DDR offset + size past
  8 GB refused. Hardware (0x3E): 256 MB, 1 GB, 4 GB - 1 at DDR 0 and
  ending at the top of the 8 GB byte-exact; H2C 655-658 MB/s, C2H 3139
  MB/s at every size.
- Docs: numbered chapters with spec + MAS per block, Mermaid diagrams,
  throughput charts from a CSV, `AGENTS.md` / `CLAUDE.md`.

### DDR4 bring-up (builds 0x32-0x37)

**On-board DDR4 channel 0 (8 GB) reached through the EMIF hard PHY in
PHY-only mode; calibration and all 8 GB hardware-verified on build 0x32
(512-bit, timing met).**

- `rtl/ddr_test.sv`: BAR0 0x9000 test block. Fixed command sequence per
  64 B burst (ACT, RD / WR, PRE) on the AFI, refresh every 7.5 us,
  single-burst write / read, pattern test with error count, first failing
  burst, cycles and afi_clk frequency. BAR requests registered first
  (timing: the block sits by the EMIF).
- EMIF PHY-only + calibration IP (`fpga/ip/ddr/`, from the board preset,
  read DBI off) in `axi_bridge_hw`, `ddr4` pins exported from the system,
  pins from the board example, clock-crossing cuts in `fpga/ddr_test.sdc`.
- `dump_debug <dev> ddr status | rw | read | sweep | test`.
- `tb_ddr`: AFI PHY + DDR4 device model with timing checks (28 checks;
  mutations caught). `tb_rtile` test 18 uses 0xA000 as unmapped.
- Build 0x32: setup +2 ps (core) / +474 ps (afi_clk). Hardware: existing
  checks pass, calibration OK, `ddr sweep` (16 row bits, as the preset),
  8 GB x 3 seeds with 0 errors.
  - **SOF:** `pcie-bridge-revid-0x32-w512-git-v1.0-79-g037d86b-dirty-md5-66e66e187ed7004abb2f4db132bd8cef.sof`
- DMA to / from DDR4: local address 34 bits, local bit 33 selects the
  DDR4 (8 GB at 0x2_0000_0000); `ddr_axi` (AXI bursts of any DMA width
  to 64 B lines with byte masks, two dual-clock FIFOs) feeds the bring-up
  sequencer, partial writes through the DDR4 data mask. Both FIFO sides
  reset together (vfio resets the core on every open, not the EMIF).
  `dma_test <dev> ddr [size] [iters]` (host -> DDR -> host round trip).
  Shared PHY + DDR4 model (`tb/ddr4_model.h`): `tb_ddr` 37 checks,
  `tb_rtile` test 32. Builds 0x33-0x36: implicit nets, timing and the
  reset bug (see [DDR4](docs/4-ddr4/spec.md)). Build 0x37: all checks pass,
  45/45 small and 64 KB - 64 MB round trips byte-exact; H2C 620 MB/s,
  C2H 512 MB/s (bring-up sequencer).
  - **SOF:** `pcie-bridge-revid-0x37-w512-git-v1.0-79-g037d86b-dirty-md5-b4d52abad30b374d5bf0e4f67063a142.sof`

## v5.0 - unreleased (512 B TLPs, TX credit checks, configurable DMA width)

**512 B TLPs and TX credit checks hardware-verified on build 0x21.
Configurable DMA datapath width: simulation-verified at 64-1024 bits; timing
met at 500 MHz for 64, 256 and 512 bits (0x2E, 512-bit: banked, lane-aligned
buffers, see
[DMA Datapath Width](docs/appendix/a-build-history.md#a2-dma-datapath-width-builds-0x22-0x30)).
Hardware-verified at 64 (0x2F), 256 (0x30) and 512 bits (0x2E), same RTL;
512-bit vs 64-bit: C2H 4 KB 2.39x (3.1 GB/s), H2C 4 KB 1.36x (see
Performance).**

### Configurable DMA datapath width (after 0x21)
See [3.1.2.1](docs/3-dma-engine/spec.md#3121-dw-datapath-width) and [3.2.6](docs/3-dma-engine/mas.md#326-datapath).
- `DMA_DATA_W` (64 / 128 / 256 / 512 / 1024, default 512) sets the AXI data
  width of the DMA engine's local and host ports, the bridge's host port
  and the local RAM. BAR access stays 64-bit (lane adapter in `top`).
  Register map, `burst_len` (QWs of 8 B, 1-64) and host tools unchanged.
- Each side's burst starts at its own address; the DMA engine and the
  bridge fill and read their QW buffers with a fixed lane rotation per
  burst, so host and local addresses may sit in different lanes. The exact
  QW count of each host request goes on `aruser` / `awuser`, so TLPs are
  the same as with 64-bit AXI. Write-back record on the lane of `wb_addr`.
- `build_fpga.sh <rev> [width]` (VERILOG_MACRO, width in the SOF name);
  `DMA_W=<width>` for `run.sh` and `build_sim_server.sh`.
- `tb_rtile` test 31: host lane x local lane combinations and write-back
  record lanes. 31/31 at widths 64, 128, 256, 512 and 1024; co-sim clean at
  64 and 512 (TLP counts identical).
- Timing work (0x22-0x2E): beat counts and chunk limits in their own
  states (`CALC_MIN`, `CALC_BEATS`, 3 cycles per chunk), wide data
  registers without reset, `rx_st_ready` from registers only, registered
  gather / scatter indices, parallel CplD counts, unconditional CplD stage
  loads.
- Builds 0x2B (64-bit, setup +67 ps) and 0x2C (256-bit, setup 0.000 ns):
  n-1 checks, 120/120 polled transfers, MSI-X and write-back, 264/264
  byte-exact transfers on each, no AER errors. 0x2B matches 0x21.
  - **SOF (64):** `pcie-bridge-revid-0x2B-w64-git-v1.0-79-g037d86b-dirty-md5-c2a6e4e51945605376ced58f9c5fa3a6.sof`
  - **SOF (256):** `pcie-bridge-revid-0x2C-w256-git-v1.0-79-g037d86b-dirty-md5-88557170e037df71d35c2157bb27b122.sof`
- 512-bit timing (0x2D, 0x2E): the per-entry lane muxes caused routing
  congestion (0x2A). The DMA engine buffers are now banked in source-lane
  order (one bank per lane, one row per beat; the gather reads each bank
  at its own row and rotates lanes once per chunk), and the bridge MRd
  buffer is kept in host-lane order (CplD QWs written straight into
  banks, an R beat is one row). The bank row register `brow` has no
  reset: Quartus folds it into the block RAM read address (0x2D failed
  recovery on 976 RAM ports).
- Build 0x2E (512-bit, setup +11 ps, recovery +496 ps): self-test, 98/98
  polled size x lane-offset transfers, MSI-X and write-back 14/14 (100
  each direction), 216/216 byte-exact transfers (32 / 128 / 512 B TLPs,
  align64 off / on), no AER errors.
  - **SOF (512):** `pcie-bridge-revid-0x2E-w512-git-v1.0-79-g037d86b-dirty-md5-8360c4e4c407287d288157c852a292f2.sof`
- Builds 0x2F (64-bit, setup +138 ps) and 0x30 (256-bit, setup +110 ps)
  from the 0x2E RTL: the same checks pass on both. Final measurements on
  0x2F / 0x30 / 0x2E with CPU 24 at the `performance` governor
  (512 B TLPs, write-back): C2H 4 KB 3.13 / 1.56 / 1.31 us (1309 / 2626 /
  3127 MB/s), H2C 4 KB 9.12 / 6.81 / 6.70 us (449 / 601 / 611 MB/s).
  0x2F equals 0x2B.
  - **SOF (64):** `pcie-bridge-revid-0x2F-w64-git-v1.0-79-g037d86b-dirty-md5-ce1f7fa90cdd2115b0fde1ce29e670ef.sof`
  - **SOF (256):** `pcie-bridge-revid-0x30-w256-git-v1.0-79-g037d86b-dirty-md5-0612f35b4bc00b96dd18f34ac454ef13.sof`


### Changes
See [Variable-Length TLPs, v5](docs/appendix/b-design-history.md#b2-512-b-tlps-and-tx-credits-v5-build-0x21).
- DMA TLPs up to 512 B (the R-Tile and host MPS): `burst_len` 1-64,
  default 64 (was 16). MRd/MWr buffers of 64 beats in the DMA engine and
  bridge.
- TX: a TLP is 1-4 beats of 1024 bits (multi-cycle on the R-Tile).
  `tx_rl_adapter` is a store-and-forward beat FIFO (8 beats): a TLP starts
  on the link only when all its beats are buffered. A host MWr buffer is
  released only after its last beat.
- TX credits (UG-20316 4.3.1.2): `rtile_crdt` tracks P / NP / CPL header
  and data credits from the R-Tile (init with packed counts, infinite,
  returns, re-init). The TX arbiter only picks a source whose type has the
  credits. Up to v4 TX credits were not checked. TLPs before credit init
  are allowed and counted.
- DMA registers `0x40` (TX credits per type) and `0x48` (TLPs before
  credit init); `dma_test credits`.
- Co-sim: `rtile::TxCredits` (R-Tile side TX credit model), sim_server
  `-txcrdt H D`, `-txcrdt_delay N`; TLP checker limit 512 B.
- Tests: `run_rtile_model.sh` 44, `run_crdt.sh` 13 (TX credit tests
  rewritten), `tb_rtile` 30 (28: 512 B TLPs and `burst_len`, 29: TX
  backpressure inside multi-beat TLPs, 30: finite credits with re-init).
- Timing closure (0x1E -0.576 ns, 0x1F -0.205, 0x20 -0.006, 0x21 0.000 ns):
  registered credit checks (worst-case need, 2-cycle settle after each
  use), a write stage for CplD data into the read buffer with a write-enable
  mask precomputed from the write pointer, TX adapter flags in registers.
  Lint found the lane select of that stage computed at 32 bits (out of
  range for some entries in Quartus, Verilator happened to wrap it); fixed,
  and test 26 now starts H2C transfers 11 / 27 / 43 B into a 64 B block.
- Build 0x21: timing met (setup 0.000 ns, hold +12 ps). Hardware: n-1 with
  32 B and 128 B TLPs on both IOMMU backends, 528/528 byte-exact transfers,
  512 B TLPs on the link, MSI-X and write-back, no AER errors. The root port
  grants finite P and NP credits. 512 B vs 128 B TLPs: H2C 4 KB 2.5x, C2H
  4 KB 1.13x (see Performance).

- **Commit:** -
- **SOF:** `pcie-bridge-revid-0x21-git-v1.0-76-g75692d7-dirty-md5-901c94832f121755ff58c94ed1c7186e.sof`
  (built from the working tree on top of `75692d7`)
- **Tag:** -

## v4.0 - unreleased (variable-length TLPs up to 128 B, byte-exact DMA)

**Hardware-verified on build 0x1D.**

### Changes
See [Variable-Length TLPs](docs/2-pcie-bridge/tlp-rules.md) for rules and decisions.
- DMA: byte-exact lengths 1 B - 4 KB with AXI strobes and MWr First/Last
  DW byte enables (no rounding up to 8 B). Chunks of up to `burst_len`
  beats, default 16 = 128 B (was 4 = 32 B), never crossing a 4 KB host
  boundary. Optional `ctrl[4]` = `align64`. `host_addr[2:0]` must equal
  `local_addr[2:0]`, otherwise the start is refused: `status[2]` error,
  done, error bit in the write-back record `{seq, 29'b0, error, dir, done}`.
- TX: one TLP of up to 128 B per cycle across st0..st3 (`tx_rl_adapter`,
  wrapper); MRd/MWr use the 3DW header below 4 GB.
- RX: `rx_seg_fifo` passes data-only continuation segments as beats; the
  bridge takes CplDs of any length up to 128 B in any RCB-legal split.
- BAR read completions split at the 64 B RCB (one CplD for a read inside a
  64 B block), fixing the RCB violation for reads over 32 B.
- Co-sim: R-Tile segment model (`tb/rtile_model.h`): RX TLPs start on any
  segment and wrap across cycles, TX TLPs reassembled from four segments
  with the UG-20316 rules; shared TLP rule checker (MPS, MRRS, 4 KB, byte
  enables); byte-enable memory writes; host completion splitting at every
  RCB multiple, random or whole (`-cplsplit`). Unit test
  `run_rtile_model.sh` (35 checks).
- Tests: `tb_rtile` host model with the same checker and split policies,
  tests 22-27 (byte-exact lengths and offsets, 4 KB split, misaligned
  refusal, completion split policies, align64); `run_rx_fifo.sh` adds
  multi-segment TLPs. `tb_rtile` writes its VCD only with `TB_VCD=1`.
- `dma_test h2c/c2h` check byte-exact (sentinel past the end), any size;
  `DMA_TEST_OFFSET`, `DMA_TEST_BURST_LEN`, `DMA_TEST_ALIGN64`.
- Build 0x1D: timing met (setup +12 ps, hold +7 ps). Hardware: n-1 checks
  with 32 B TLPs (`DMA_TEST_BURST_LEN=4`) on both IOMMU backends, 360/360
  byte-exact transfers (odd sizes, offsets, align64), no AER errors;
  128 B TLPs seen on the link. 128 B vs 32 B TLPs on the same bitstream:
  H2C 4 KB 3.4x, C2H 4 KB 1.6x faster (see Performance).

- **Commit:** -
- **SOF:** `pcie-bridge-revid-0x1D-git-v1.0-73-g0df0dbe-dirty-md5-3256d98bcbda6bc2b55b7d6fb8605f8d.sof`
  (built from the working tree on top of `0df0dbe`)
- **Tag:** -

## v3.0 - unreleased (MSI-X DMA completion, completion write-back)

**DMA completion by MSI-X interrupt, hardware-verified on build 0x1B.
Completion write-back hardware-verified on build 0x1C.**

### Completion write-back (after 0x1B)
- DMA `ctrl[3]` = `wb_en`, `0x30 wb_addr`, `0x38 wb_seq` (read-only). After
  the data, an 8-byte record `{seq, dir, done}` is written to host memory
  behind the C2H data MWrs, then `status.done`, then MSI-X (`irq_en`).
  `busy` covers the record write. With `wb_en` clear behaviour is unchanged.
- Host library refactor: `pcie::Device` interface (`Bar`, `DmaBuffer`,
  `Msix`) with hardware and simulation backends; IOMMU via iommufd
  (default) or the legacy VFIO container (`PCIE_IOMMU=container`); DMA
  buffers pre-faulted `MAP_SHARED` and unmapped on release; errors as
  exceptions. Replaces `pcie-util`. Verified on 0x1B with both backends.
- `dma_test h2c_wb | c2h_wb | wb` and `compare` (poll vs. MSI-X vs.
  write-back); co-sim `SIM_CMD_MEM_WAIT`.
- Integration tests 19-21 (record after data, before MSI-X, disabled).
- Build 0x1C: timing met (setup +128 ps, hold +4 ps). Hardware: n-1
  checks, polled DMA 8 B - 4 KB, write-back 1000/1000 and the
  poll / MSI-X / write-back comparison pass (see Performance). Measurements
  are pinned to the FPGA's NUMA node; unpinned runs differ by 1.5-2 us per
  PCIe round trip.
- NUMA placement study on 0x1C (see Performance): CPU node x buffer node,
  cache-coherence cause of the H2C 4 KB spread (87.8 to 125.6 us), MSI-X
  interrupt placement (same-core delivery: C2H 64 B 1.67 us vs 4.16 us).
  `DmaBuffer::flush()`, `DMA_TEST_FLUSH`, `DMA_TEST_WAIT_FILE` test hooks.
- `sim_server` built with `-fno-strict-aliasing` (GCC 8.5 -O2 miscompiled
  the Verilator model).

- **Commit:** `fec3be3`
- **SOF:** `pcie-bridge-revid-0x1B-git-v1.0-68-g78b4a70-md5-404f8a147be4135523f73910da84a468.sof`
  (built from `fec3be3`; `78b4a70` only changes docs)
- **Tag:** -

Build 0x1A (`fe64b94`): timing met (setup +17 ps, hold +16 ps, Fmax 504 MHz),
but the MSI-X Table/PBA offsets were set in bytes; the IP takes QWORDs, so
the capability pointed at BAR0 0x40000/0x44000 (aliases the DMA registers).
MSI-X not enabled on 0x1A. Everything else verified on 0x1A hardware:
dump_debug status/test/latency, dma_test regs, polled h2c/c2h 8 B - 4 KB,
1-DW BAR write/read at +0/+4, 0x8000 no longer aliasing DMA, unmapped
0x9000 reads 0, no AER errors.

### Changes
- New `msix_table.sv`: MSI-X Table (4 vectors) + PBA at BAR0 0x8000 / 0x8800,
  per-vector mask (reset masked), pending bits, lowest vector first. Vector 0 =
  DMA done when `ctrl.irq_en` is set. Replaces the hard-coded MSI-X at
  0xFEE00000 / data 0.
- R-Tile IP: PF0 MSI-X capability enabled (table size 4, BIR 0, table offset
  0x8000, PBA offset 0x8800).
- Address decode extended to bits [15:12]: 0x8000+ no longer aliases the DMA
  registers; 0x9000-0xFFFF is unmapped (reads 0, writes ignored).
- Bridge fixes (all found while making Linux `writel`/`readl` of the MSI-X
  table work; host tools only used 64-bit accesses before):
  - MSI-X MWr: Last BE was F for a 1-DW TLP (malformed) and the 4DW header
    was used for a < 4 GB address. Now Last BE = 0, 3DW header below 4 GB.
  - 1-DW BAR read returned a 2-DW CplD (Length must match the request).
  - 1-DW BAR write/read at offset +4 hit the lower DW.
  - Lower Address of the 2nd and later CplDs of a multi-CplD read did not
    advance after an 8-DW CplD (64 B read: second CplD had LA 0x00, not 0x20).
    Likely cause of the host hang seen with a 64 B (AVX-512) BAR read on 0x0D.
- R-Tile IP MSI-X offsets in QWORD units (4096/4352), fixed after 0x1A.
- Host: `enableMsix()` checks the MSI-X capability layout (Table BAR0+0x8000,
  PBA BAR0+0x8800) from config space and refuses to enable otherwise.
- Host: `dma_test h2c_irq | c2h_irq | irq [size] [iters]` (vfio MSI-X eventfd,
  timed start write -> interrupt, C2H data checked at interrupt time);
  `dma_test irq_trace` (FPGA time from the sniffer vs. host time);
  `dump_debug msix`; trace decoder shows the correct 3DW address and BEs.
- Co-sim: 32-bit MMIO issues real 1-DW TLPs; MSI window (0xFEExxxxx) delivered
  as interrupts (`SIM_CMD_IRQ_WAIT`); TLP rule checker (BE rules, 3DW/4DW,
  CplD Length / Byte Count / Lower Address / RCB).
- New tests: integration 14-18, Test 10 rewritten, `run_msix_table.sh`.

### Test Results
| Test | Result |
|------|--------|
| Simulation integration (tb/run.sh) | 21/21 PASS (18 at 0x1B) |
| Simulation regression (tb/run_tests.sh) | 7/7 PASS |
| MSI-X table unit test | 9/9 PASS |
| DMA burst / rx_seg_fifo / rtile_crdt / bridge / sniffer unit tests | 13/13, 4/4, 8/8, 5/5, 6/6 PASS |
| Co-sim `dma_test sim irq` 8 B - 4 KB, both directions | PASS, 0 TLP rule / completion / RCB violations |
| Co-sim with 30 % TX backpressure | PASS |
| FPGA 0x1B: `lspci` MSI-X Count=4, Table BAR0+0x8000, PBA BAR0+0x8800 | PASS |
| FPGA 0x1B: dump_debug test, dma_test regs, polled h2c/c2h 8 B - 4 KB | PASS |
| FPGA 0x1B: dma_test irq 8 B - 4 KB x100, both directions | 1000/1000 PASS |
| FPGA 0x1B: dma_test irq_trace 64 / 256 B | PASS |

### Performance
See [Performance](docs/9-performance.md) for hardware and simulation measurements of this version.

### Known Issues
- MSI-X Enable / Function Mask are not observed (no R-Tile configuration
  output interface); per-vector mask and address check are used instead.
- CplDs are at most 32 B, so BAR reads > 32 B are split off the 64 B RCB.
- PCIe link trains at 16 GT/s (Gen4); `bw_test` not re-tested.

---

## v2.0 - 2026-12-14 (R-Tile Protocol Fixes, 500 MHz Timing)

**DMA working at all sizes (8 B - 4 KB) on hardware, 500 MHz timing met.**

- **Commit:** `17977b9`
- **SOF:** `pcie-bridge-revid-0x19-git-v1.0-58-g17977b9-md5-29d5f00faafd8837f64d8beb5e0e435d.sof`
- **Tag:** -

### Changes
- Lossless R-Tile RX segment FIFO (all 4 segments, readyLatency 27)
- TX readyLatency 3 adapter
- R-Tile RX credit init per Intel example design (init/ack, infinite credits)
- DMA fixes: H2C burst addressing, C2H 16-beat bursts, BAR polling no longer starves DMA
- Local RAM in M20K (synchronous read), PCIe sniffer trace RAM in M20K
- Hardware-faithful co-simulation (`sim_server` drives the bitstream top through an R-Tile model)
- New unit tests: `rx_seg_fifo`, `rtile_crdt`; H2C DMA tests check data
- `dump_debug`: trace Delta is time since the previous entry

### Test Results
| Test | Result |
|------|--------|
| Simulation integration (tb/run.sh) | 13/13 PASS |
| Simulation regression (tb/run_tests.sh) | 7/7 PASS |
| DMA burst unit test | 13/13 PASS |
| rx_seg_fifo / rtile_crdt / bridge / sniffer unit tests | 4/4, 8/8, 5/5, 6/6 PASS |
| HW-faithful co-sim + stress | PASS |
| FPGA: dump_debug status / test / test_rw | PASS |
| FPGA: dma_test regs | PASS |
| FPGA: dma_test h2c / c2h 8 - 4096 B | PASS |
| FPGA: dma_test h2c 64 x10, c2h 256 x10 | 20/20 PASS |

### Performance
See [Performance](docs/9-performance.md) for hardware and simulation measurements of this version.

### Known Issues
- PCIe link trains at 16 GT/s (Gen4) instead of 32 GT/s
- Thin timing margin (+43 ps setup, +12 ps hold)
- `bw_test` not yet re-tested on hardware

---

## v1.0 - 2026-12-12 (Stable Baseline)

**Last known good working version before capability/completion acceptance changes.**

- **Commit:** `432f1a4`
- **SOF:** `pcie-bridge-revid-0x0D-git-9e183aa-md5-f4290770c65c02c11177c606e465796e.sof`
- **Tag:** `v1.0`

### Features
- PCIe Gen5 x16 via Intel R-Tile hard IP
- Bidirectional DMA (H2C and C2H)
- Variable-length BAR reads up to 4KB with multi-CplD splitting
- Three debug sniffers (PCIe, AXI Slave, AXI Master)
- Co-simulation framework with Verilator

### Test Results
| Test | Result |
|------|--------|
| Simulation integration (tb/run.sh) | 13/13 PASS |
| Simulation regression (tb/run_tests.sh) | 7/7 PASS |
| FPGA: dump_debug test | PASS |
| FPGA: dump_debug latency | PASS |
| FPGA: dma_test all | PASS |
| FPGA: dma_test latency | PASS |

### Performance
See [Performance](docs/9-performance.md) for hardware and simulation measurements of this version.

### Known Issues
- `bw_test` disabled - rapid BAR accesses cause PCIe link hang (needs RTL flow control fix)
- AXI sniffer doesn't capture reliably in tight loops

---

## Pre-v1.0 Development

Initial development of PCIe-AXI bridge with R-Tile integration.
