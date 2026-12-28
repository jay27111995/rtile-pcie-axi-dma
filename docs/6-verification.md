# 6. Verification

How the design is tested before it goes to hardware, and which test covers
which feature. Verilator is installed on the FPGA machine (`fpga`), not on
the dev host.

## 6.1 Levels

| Level | What | Where |
|-------|------|-------|
| 1. Unit | one module or model against its own testbench | `tb/run_*.sh` (6.2) |
| 2. Integration | `top` with the R-Tile and DDR4 models, 33 tests, every DMA width | `tb/run.sh` (6.3) |
| 3. Co-simulation | the real host tools against `top` over a socket | `tb/sim_server` (6.5) |
| 4. Regression | everything plus benchmarks | `tb/run_tests.sh` |
| 5. Hardware | n-1 checks, then the new feature, on the board | [8.5](8-build-and-bringup.md#85-hardware-checks) |

Order for an RTL change: format, unit test, integration at 512 and the
other widths, co-sim when a register map or trace format changed, lint at
64 / 512 / 1024, then build.

```bash
cd tb
./run.sh && for w in 64 128 256 1024; do DMA_W=$w ./run.sh; done
./run_ddr.sh && ./run_ctrl.sh
./run_tests.sh
verilator --lint-only -Wall --unroll-count 256 --top-module top -GDMA_DATA_W=512 \
    -I../rtl ../rtl/rtile_pkg.sv $(ls ../rtl/*.sv | grep -v rtile_pkg)
```

## 6.2 Unit tests

| Script | Unit | Checks |
|--------|------|--------|
| `run_ctrl.sh` | `ddr4_ctrl` alone against the DDR4 model, afi_wlat 1 / 2 / 3: open-row streams, one bank group, 40 000 random requests in 4 rows x 16 banks x 8 columns (row misses, turnarounds, partial masks), read timeout, refresh under load; read data against a shadow memory in order | 10 |
| `run_ddr.sh` | `ddr_test` + `ddr_axi` + `ddr4_ctrl`: calibration handover, single bursts at corner addresses, pattern test with refresh, error reporting (corrupted burst, wrong seed, read timeout), AFIFREQ, DMA port (partial strobes, more lines than the FIFO, read after write), core reset during DMA-port traffic, every command against the DDR4 rules | 37 |
| `run_msix_table.sh` | `msix_table`: reset state, DW-granular programming, mask / PBA, unprogrammed vector, backpressure, priority, coalescing, read-only PBA | 9 |
| `run_crdt.sh` | `rtile_crdt`: RX init, TX credits (init, finite / infinite, consume / return, before init, re-init) | 13 |
| `run_rx_fifo.sh` | `rx_seg_fifo`: worst-case readyLatency source, single- and multi-segment TLPs, drain rate | 7 |
| `run_rtile_model.sh` | `tb/rtile_model.h` itself (g++ only, see below) | 44 |
| `run_dma_burst_test.sh` | `dma_engine` with simulated host and local memory, burst lengths 1 / 4 / 8 / 16; `DMA_RD=<n>` sets the host reads in flight | 13 |
| `run_burst_test.sh` | `axi_ram` bursts of 1-32 beats (`tb_axi_ram_burst.cpp`) | 8 |

R-Tile model unit test, details:

```bash
./run_rtile_model.sh      # g++ only, no Verilator, no RTL
```

Tests `tb/rtile_model.h`, the segment model and TLP checker that `sim_server`
uses (rules and sources in [2.3 TLP Rules](2-pcie-bridge/tlp-rules.md)). 44 checks:
- TX packing round trip for every length 1..128 DW, SOP only on st0/st2, EOP
  on the segment the length dictates
- RX packing of random mixes: TLPs start on every segment, wrap into the next
  cycle, at most 3 SOPs per cycle, rebuilt in order
- violations caught: TLP starting on st1, early EOP, valid dropped inside a
  TLP while ready (legal while not ready), data without SOP, hvalid without
  SOP, SOP inside a TLP
- TLP checker: MPS, read request size, 4 KB crossing, byte-enable rules,
  3DW/4DW format
- byte-enable aware host memory writes
- host completion splitting (PCIe 6.0 2.3.1.1) for RCB 64/128, MPS
  128/256/512 and all three policies
- TX credits, IP side: init protocol (packed counts, at most 3 / 15 per
  cycle, init drops 2 cycles after the last update), infinite = one update
  of 0, a 512 B MWr takes 32 data credits, NP / CPL counted separately,
  returned credits, TLP before init flagged

## 6.3 Integration tests (`tb_rtile`)

```bash
cd tb
./run.sh                 # DMA_W=512
DMA_W=64 ./run.sh        # 64, 128, 256, 512, 1024
```

Runs 33 tests (35 checks: 11 and 13 have two) (`DMA_W=64|128|256|512|1024 ./run.sh`, default 512, sets the
DMA datapath width, see [3.1.2.1](3-dma-engine/spec.md#3121-dw-datapath-width)):
1. RAM write/read
2. RAM multiple addresses
3. Debug register read
4. DMA C2H
5. DMA H2C
6. Multi-DW BAR read
7. BAR read of 64 bytes (one CplD, inside one 64 B RCB block)
8. BAR read of 256 bytes (CplDs split at 64 B RCB boundaries)
9. Odd-length read (10 DW)
10. DMA with MSI-X
11. PCIe Sniffer control
12. AXI Slave Sniffer
13. AXI Master Sniffer
14. 32-bit BAR access (1-DW MWr/MRd, as `writel`/`readl`)
15. CplD Length / Byte Count / Lower Address (multi-CplD, odd length)
16. MSI-X mask and Pending Bit Array
17. irq_en gating and 64-bit MSI-X address (4DW header)
18. Address decode (MSI-X region, PCIe status page, unmapped space)
19. C2H completion write-back (record after all data MWrs, wb_seq)
20. H2C write-back + MSI-X ordering (data, record, interrupt)
21. Write-back disabled (no record, n-1 behaviour)
22. H2C byte-exact lengths and offsets (1, 3, 4, 8, 70, 72, 128, 130, 255,
    4096 B; RAM strobes exact, guard bytes untouched)
23. C2H byte-exact lengths and offsets (same cases; MWr First/Last BE exact,
    guard bytes in host memory untouched)
24. 4 KB host boundary split (no TLP crosses 4 KB, both directions)
25. Misaligned offsets (host and local address differ in bits [2:0]) refused:
    `status[2]` error, done, error bit in the write-back record, no TLPs
26. H2C with random RCB-multiple and whole-request host completions
27. `align64` (`ctrl[4]`): first TLP ends on a 64 B boundary
28. 512 B TLPs (4 KB = 8 TLPs of 512 B, multi-beat MWr) and `burst_len`
    4 / 16 / 33 / 64 / 100 (clamped to 64)
29. TX backpressure: `tx_st_ready` low 40 % of cycles inside multi-beat TLPs
30. Finite TX credits after a credit re-init (P: 2 headers / 40 data, one
    512 B MWr at a time; NP 1; CPL 2 / 8), status register 0xA000, back to
    infinite
31. Host and local addresses in different lanes of a wide beat (host lane
    0-7 x local lane 0-7, byte offsets 0 / 3, 1 B - 1000 B, both
    directions) and the write-back record in all 8 lanes
32. DMA to and from DDR4 (local bit 33): H2C and C2H, 1 B - 64 KB, host
    and local lanes differ, 16 guard bytes, no DDR4 timing violation
33. H2C with reads in flight: host latency 400 + up to 200 cycles,
    completions reordered between tags, 4096 B and 3000 B (unaligned)
    byte-exact; at most min(`MAX_RD`, reads) in flight, `MAX_RD` from CAPS
    (0xA010)

Host read model: `TB_CPL_LAT=<cycles>`, `TB_CPL_JIT=<cycles>` and
`TB_CPL_REORDER=1` delay every host read and let the host send the CplDs
of different tags in random order (one tag's CplDs stay in address order);
a tag reused while its read is open is a TLP rule violation. Default 0:
completions at once, in order. Run the whole suite with them and with
`DMA_RD=<n>` (reads in flight, [3.1.2.3](3-dma-engine/spec.md#3123-max_rd-host-reads-in-flight)):

```bash
for rd in 1 8 32; do
  DMA_RD=$rd ./run.sh
  DMA_RD=$rd TB_CPL_LAT=400 TB_CPL_JIT=200 TB_CPL_REORDER=1 ./obj_dir/tb_rtile
done
```

Every TLP the design sends goes through the checker in `tb/rtile_model.h`
(MPS, 512 B limit, read request size, 4 KB, byte enables, 3DW/4DW format)
and against the TX credits the R-Tile side model (`rtile::TxCredits`)
granted.
Host completions are split at every RCB multiple by default; test 26 uses the
other policies. The VCD is written only with `TB_VCD=1 ./run.sh` (it reaches
hundreds of MB).

Test 10 programs MSI-X vector 0 with 32-bit writes like Linux, runs a C2H DMA
and checks the message (3DW header, Length 1, BE F/0, address/data) arrives
after every data MWr.

## 6.4 Models and mutation testing

| Model | File | Checks every |
|-------|------|--------------|
| R-Tile segments, TLP rules, host memory, completion splitting, TX credits | `tb/rtile_model.h` | TLP the design sends (MPS, 512 B, read request size, 4 KB, byte enables, 3DW / 4DW, CplD fields, RCB, credits) |
| EMIF PHY (AFI, quarter rate) + DDR4 device | `tb/ddr4_model.h` | AFI command (bank state, tRCD, tRP, tRAS, tRC, tRRD_S/L, tFAW, tCCD_S/L, tWTR_S/L, tRTW, tRTP, write recovery, tRFC, refresh interval, slot 0, write data at afi_wlat with preamble and ODT, read data with `afi_rdata_valid`) |

A check that never fires proves nothing, so the timing checks are
**mutation-tested**: each controller timing parameter is set to 1 in a
copy of `rtl/ddr4_ctrl.sv` and `run_ctrl.sh` must fail with the matching
violation. All are caught except tRC, tRRD_L and tFAW, which the in-order
controller cannot violate (ACTs are at least tRCD plus one column apart);
they gate commands once the controller looks ahead. Earlier mutations
(tRCD 3, write recovery 1, tRP 2, tREFI 2700 on the bring-up sequencer,
the TX credit check removed, H2C local writes rotated by the host lane at
512 bits) are caught by their tests.

Model fidelity: the DDR4 model returns the line as it was at the RD
command (a WR to the same line issued after tRTW lands before the read
data returns but must not change it; found while writing `tb_ctrl`).

## 6.5 Co-simulation

The sim_server allows host tools to interact with the RTL simulation over a Unix socket.

```mermaid
flowchart LR
    subgraph Host
        TOOL[Host Tool<br/>dump_debug / dma_test]
    end
    
    subgraph Simulation
        SIM[sim_server<br/>Verilator]
        RTL[RTL Design<br/>top.sv]
    end
    
    TOOL <-->|Unix Socket<br/>/tmp/pcie_sim.sock| SIM
    SIM <--> RTL
```

### 6.5.1 Running

Terminal 1 - Start server:
```bash
cd tb
./build_sim_server.sh
./sim_server
```

Terminal 2 - Run host tools:
```bash
cd host
./dump_debug sim test
./dma_test sim h2c 64
./dma_test sim irq 256 5     # DMA completion by MSI-X
./dump_debug sim dma 10
./dump_debug sim msix
```

### 6.5.2 Segment model and options

`sim_server` models the R-Tile Avalon-ST segments (UG-20316 4.3.1):
- RX (host to FPGA): TLPs start on any of the four 256-bit segments, up to 3
  per cycle, and continue into the next cycle
- TX (FPGA to host): reassembled from all four segments and checked: start
  only on st0/st2, EOP on the segment the length dictates, valid held from
  SOP to EOP while the IP is ready
- every TLP the design sends goes through the rule checker (MPS, read request
  size, 4 KB crossing, byte enables, header format); violations are counted
  and printed (`TLP RULE VIOLATIONS`)
- memory writes honour First/Last byte enables

| Option | Meaning |
|--------|---------|
| `-segs N` | max RX TLP starts per cycle (default 3, the R-Tile limit) |
| `-cplsplit N` | host read completions: 0 split at every RCB multiple (default), 1 random RCB multiples, 2 whole request (up to MPS) |
| `-rcb N`, `-mps N`, `-mrrs N` | RCB (default 64), max payload and max read request (512 B) |
| `-seed N` | random seed (backpressure, split choice) |
| `-txcrdt H D` | TX credits the R-Tile grants per type: H headers, D data (16 B); default infinite. Every TLP is checked against them (`TX CREDIT VIOLATIONS`) |
| `-txcrdt_delay N` | cycles until a TLP's credits are returned (default 200) |
| `-txbp PCT` | `tx_st_ready` low in PCT % of cycles |

### 6.5.3 Protocol

Defined in `lib/sim_protocol.h`:

| Command         | Description                    |
|-----------------|--------------------------------|
| SIM_CMD_READ    | Read 64 bits from BAR offset   |
| SIM_CMD_WRITE   | Write 64 bits to BAR offset    |
| SIM_CMD_DMA_MAP | Map DMA region                 |
| SIM_CMD_DMA_READ| Read from simulated host memory|
| SIM_CMD_DMA_WRITE| Write to simulated host memory|
| SIM_CMD_READ32 / WRITE32 | 1-DW MRd/MWr, exactly as a CPU `readl`/`writel` |
| SIM_CMD_IRQ_WAIT | Wait for an MSI/MSI-X message (MWr to 0xFEExxxxx) |
| SIM_CMD_MEM_WAIT | Wait until a host-memory QW changes (completion record), returns the cycle |

The server checks every TLP the design sends: Byte Enable rules, 3DW header
for addresses below 4 GB, CplD Length / Byte Count / Lower Address and RCB.
Violations are printed and counted in the stats (`TLP RULE VIOLATIONS`,
`BAD COMPLETIONS`, `RCB VIOLATIONS`).

## 6.6 Verification plan

Feature to test. Details per block in the MAS chapters (2.2.11, 3.2.9,
4.2.7, 5.2.5).

| Feature | Unit | Integration | Co-sim | Hardware |
|---------|------|-------------|--------|----------|
| BAR read / write, CplD fields, RCB | - | 1, 2, 6-9, 14, 15 | `dump_debug sim test` | `dump_debug test` |
| Address decode | - | 18 | - | - |
| R-Tile RX segments, readyLatency 27 | `run_rx_fifo.sh`, `run_rtile_model.sh` | all | `-segs` | all |
| TX credits | `run_crdt.sh` | 30 | `-txcrdt` | `dma_test credits` |
| TX backpressure, multi-beat TLPs | `run_rtile_model.sh` | 28, 29 | `-txbp` | - |
| DMA H2C / C2H, byte-exact, 4 KB, align64, burst_len | `run_dma_burst_test.sh` | 4, 5, 22-28 | `dma_test sim` | `dma_test all` |
| Misaligned start refused | - | 25 | - | - |
| Host completion splitting | `run_rtile_model.sh` | 26 | `-cplsplit` | - |
| MSI-X | `run_msix_table.sh` | 10, 16, 17, 20 | `dma_test sim irq` | `dma_test irq` |
| Completion record | - | 19-21 | `dma_test sim wb` | `dma_test wb` |
| Datapath width, lanes | - | 31 (all widths) | `DMA_W` | 64 / 256 / 512 builds |
| Sniffers | - | 3, 11-13 | `dump_debug sim` | `dump_debug test` |
| DDR4 controller and timing | `run_ctrl.sh`, mutations | - | - | `ddr test` 8 GB |
| DDR4 registers, pattern test, port | `run_ddr.sh` | - | - | `ddr status / rw / sweep` |
| DMA to / from DDR4 | `run_ddr.sh` 9, 10 | 32 | - | `dma_test ddr` |
| Not covered | misaligned refusal and the 64 B AVX-512 BAR read on hardware | | | |

## 6.7 Directory structure

```
tb/
├── run.sh                  # Integration test runner
├── run_dma_burst_test.sh   # DMA burst tests
├── run_tests.sh            # Regression + benchmarks
├── build_sim_server.sh     # Build co-sim server
├── tb_rtile.cpp            # Integration testbench
├── tb_dma_burst.cpp        # DMA burst testbench
├── sim_server.cpp          # Co-simulation server
├── test_regression.cpp     # Regression tests
└── test_benchmark.cpp      # Benchmarks
```

## 6.8 Debugging

### 6.8.1 Waveform dump

Testbenches generate VCD files when tracing is enabled (`tb_rtile`: only with
`TB_VCD=1`):
```bash
TB_VCD=1 ./run.sh
gtkwave pcie_axi_tb.vcd
```

### 6.8.2 Verbose mode

```bash
./sim_server -v   # Verbose output
```

### 6.8.3 Common issues

| Issue | Cause | Fix |
|-------|-------|-----|
| Simulation hangs | DMA waiting for CplD | Check credit flow in rtile_crdt.sv |
| Wrong data | Endianness mismatch | Check TLP data byte order |
| Socket connection refused | sim_server not running | Start sim_server first |
