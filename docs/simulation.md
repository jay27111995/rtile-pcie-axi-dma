# Simulation

## Overview

The project uses Verilator for RTL simulation with two modes:
- **Standalone tests**: Direct testbench execution (tb_rtile.cpp)
- **Co-simulation**: Host tools connect to sim_server over Unix socket

## Running Tests

### Integration Tests

```bash
cd tb
module load verilator/5.024  # If using modules
./run.sh
```

Runs 31 tests (`DMA_W=64|128|256|512|1024 ./run.sh`, default 512, sets the
DMA datapath width, see [DMA Datapath Width](axi-width.md)):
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
18. Address decode (MSI-X region, unmapped space)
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
    512 B MWr at a time; NP 1; CPL 2 / 8), status register 0x40, back to
    infinite
31. Host and local addresses in different lanes of a wide beat (host lane
    0-7 x local lane 0-7, byte offsets 0 / 3, 1 B - 1000 B, both
    directions) and the write-back record in all 8 lanes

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

### DDR4 Test Unit Test

```bash
./run_ddr.sh
```

28 checks against an AFI-level model of the EMIF PHY and a DDR4 device
(`tb_ddr.cpp`): calibration handover, single bursts at corner addresses,
pattern test with refresh, error reporting (corrupted burst, wrong seed,
read timeout), the afi_clk frequency register, and every command against
the DDR4 timing rules (tRCD, tRP, tRAS, tRC, tRRD, tRTP, write recovery,
tRFC, refresh interval) and the AFI write / read timing. Core 2 ns and
afi 3 ns clocks.

### MSI-X Table Unit Test

```bash
./run_msix_table.sh
```

9 checks: reset state, DW-granular programming, mask/PBA, unprogrammed
vector, backpressure (stable message until accepted), vector priority,
coalescing, read-only PBA.

### R-Tile Model Unit Test

```bash
./run_rtile_model.sh      # g++ only, no Verilator, no RTL
```

Tests `tb/rtile_model.h`, the segment model and TLP checker that `sim_server`
uses (rules and sources in [Variable-Length TLPs](variable-tlp.md)). 44 checks:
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

### DMA Burst Tests

```bash
./run_dma_burst_test.sh
```

13 tests with varying burst lengths (1, 4, 8, 16 beats).

### Regression Suite

```bash
./run_tests.sh regress   # 7 regression tests
./run_tests.sh bench     # Performance benchmarks
./run_tests.sh           # Both
```

## Co-Simulation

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

### Running Co-Simulation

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

### Segment model and options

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

### Protocol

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

## Directory Structure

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

## Debugging

### Waveform Dump

Testbenches generate VCD files when tracing is enabled (`tb_rtile`: only with
`TB_VCD=1`):
```bash
TB_VCD=1 ./run.sh
gtkwave pcie_axi_tb.vcd
```

### Verbose Mode

```bash
./sim_server -v   # Verbose output
```

### Common Issues

| Issue | Cause | Fix |
|-------|-------|-----|
| Simulation hangs | DMA waiting for CplD | Check credit flow in rtile_crdt.sv |
| Wrong data | Endianness mismatch | Check TLP data byte order |
| Socket connection refused | sim_server not running | Start sim_server first |
