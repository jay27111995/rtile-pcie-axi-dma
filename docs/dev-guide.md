# Development Guide

This guide covers the development and testing workflow for rtile-pcie-axi-dma
(PCIe-to-AXI bridge with DMA on the Agilex 7 R-Tile).

## Code Formatting (RTL)

Format all RTL files with Verible before committing:

```bash
module load verible/0.0-3752-g8b64887e
verible-verilog-format --inplace rtl/*.sv
```

Lint check (optional but recommended):
```bash
verible-verilog-lint rtl/*.sv
```

## Development Flow

When making changes to the RTL, **always follow this sequence**:

```
1. Modify RTL code
2. Format with Verible
3. Update unit testbench (if applicable)
4. Run unit tests
5. Update integration testbench (if needed)
6. Run integration tests
7. Update host tools (if interface/format changed)
8. Run co-simulation tests (host tools + sim_server)
9. Run all regression tests
10. Commit and push
```

## Test Hierarchy

### Level 1: Unit Tests (Module-Specific)

Test individual modules in isolation with dedicated testbenches.

| Test | Command | Description |
|------|---------|-------------|
| AXI RAM | `./run_burst_test.sh` | Tests axi_ram.sv burst operations |
| DMA Engine | `./run_dma_burst_test.sh` | Tests DMA H2C/C2H with various burst lengths |
| MSI-X Table | `./run_msix_table.sh` | Tests msix_table.sv (mask, PBA, priority) |
| R-Tile model | `./run_rtile_model.sh` | Segment model and TLP checker used by sim_server (no RTL) |
| Credit manager | `./run_crdt.sh` | rtile_crdt.sv: RX init, TX credits (init, finite/infinite, consume/return, before init, re-init) (13 checks) |
| RX segment FIFO | `./run_rx_fifo.sh` | rx_seg_fifo.sv: worst-case readyLatency source, single- and multi-segment TLPs (6 tests) |

**When to update:**
- When changing module interface (ports, signals)
- When adding new functionality to the module
- When fixing module-specific bugs

### Level 2: Integration Tests (Full System)

Test the complete system with PCIe TLP simulation.

| Test | Command | Description |
|------|---------|-------------|
| Integration | `./run.sh` | 31 end-to-end tests via tb_rtile.cpp (`DMA_W=64..1024`, default 512; run 64 and 512) |

**Tests included:**
1. RAM write/read
2. RAM multiple addresses
3. Debug register read (sniffer)
4. DMA C2H (RAM → Host)
5. DMA H2C (Host → RAM)
6. Multi-DW BAR read (4 DW)
7. Multi-CplD BAR read (64 bytes)
8. Large multi-CplD BAR read (256 bytes)
9. Odd-length BAR read (10 DW)
10. DMA with MSI-X interrupt (ordering after data, TLP format)
11. PCIe Sniffer control
12. AXI Slave Sniffer
13. AXI Master Sniffer (with burst fields)
14. 32-bit BAR access (1-DW MWr/MRd)
15. CplD Length / Byte Count / Lower Address
16. MSI-X mask and Pending Bit Array
17. irq_en gating and 64-bit MSI-X address
18. Address decode (MSI-X region, unmapped space)
19. C2H completion write-back (record after all data MWrs, wb_seq)
20. H2C write-back + MSI-X ordering (data, record, interrupt)
21. Write-back disabled (no record, n-1 behaviour)
22. H2C byte-exact lengths and offsets (RAM strobes, guard bytes)
23. C2H byte-exact lengths and offsets (MWr byte enables, guard bytes)
24. 4 KB host boundary split
25. Misaligned offsets refused (status error, write-back error bit)
26. H2C with random and whole-request host completions
27. align64 chunking
28. 512 B TLPs and burst_len
29. TX backpressure inside multi-beat TLPs
30. Finite TX credits (re-init), credit status register
31. Host / local lanes of wide DMA beats, write-back record lanes

**When to update:**
- When changing signal encoding or trace formats
- When adding new features visible to host
- When changing memory map or register layout

### Level 3: Co-Simulation Tests (Host Tools + RTL)

Test host tools against simulated RTL via socket connection.

| Test | Command | Description |
|------|---------|-------------|
| Co-sim | `./sim_server` + `./dump_debug sim test` | Full host-to-RTL validation |

**How to run:**
```bash
# Terminal 1: Start sim_server
cd tb && ./sim_server -v

# Terminal 2: Run host tools against simulation
cd host && ./dump_debug sim test
cd host && ./dump_debug sim axi_mst   # Check AXI master sniffer
cd host && ./dma_test sim h2c 64      # Test DMA
```

**When to update:**
- When changing register maps or memory layouts
- When changing trace/sniffer output formats
- When adding new host tool commands

### Level 4: Regression + Benchmarks

Full regression suite with performance measurements.

| Test | Command | Description |
|------|---------|-------------|
| Regression | `./run_tests.sh` | Builds and runs all tests + benchmarks |

## Test Commands Summary

```bash
cd tb/

# Unit tests
./run_burst_test.sh       # AXI RAM burst tests
./run_dma_burst_test.sh   # DMA engine burst tests
./run_rx_fifo.sh          # RX segment FIFO
./run_rtile_model.sh      # R-Tile model / TLP checker

# Integration tests  
DMA_W=64 ./run.sh && ./run.sh   # Full system tests (31 tests), DMA width 64 and 512

# Full regression
./run_tests.sh            # Everything + benchmarks
```

## Example: Modifying a Module

### Example: Adding a new signal to axi_sniffer.sv

1. **Modify RTL:**
   ```bash
   vim rtl/axi_sniffer.sv
   # Add new input ports, capture logic, trace fields
   ```

2. **Update top.sv connections:**
   ```bash
   vim rtl/top.sv
   # Connect new signals to sniffer instances
   ```

3. **Update unit testbench (if exists):**
   ```bash
   vim tb/tb_axi_sniffer.cpp  # If it exists
   ```

4. **Run unit tests:**
   ```bash
   cd tb && ./run_burst_test.sh
   ```

5. **Update integration testbench:**
   ```bash
   vim tb/tb_rtile.cpp
   # Update Test 12/13 to verify new trace fields
   ```

6. **Run integration tests:**
   ```bash
   ./run.sh
   ```

7. **Run full regression:**
   ```bash
   ./run_tests.sh
   ```

8. **Commit:**
   ```bash
   git add -A && git commit -m "Description of changes" && git push
   ```

## Testbench Files

| File | Tests | Description |
|------|-------|-------------|
| `tb_rtile.cpp` | Integration | Full PCIe-AXI system with TLP simulation |
| `tb_dma_burst.cpp` | DMA | DMA engine with simulated host/local memory |
| `tb_dma_top.sv` | DMA | Test harness connecting DMA to RAM and host model |
| `tb_axi_ram_burst.cpp` | RAM | AXI RAM burst operations |

## Trace Entry Format (AXI Sniffer)

When debugging or adding features to the sniffer, understand the trace format:

```
QW0 [63:0]:    {24'b0, len[7:0], addr[31:0]}
QW1 [127:64]:  data[63:0]
QW2 [191:128]: {beat_num[15:0], timestamp[31:0], 16'b0}
QW3 [255:192]: {48'b0, last, channel, phase[1:0], strb_resp[7:0]}
```

| Field | Location | Description |
|-------|----------|-------------|
| addr | QW0[31:0] | Transaction address |
| len | QW0[39:32] | Burst length - 1 (awlen/arlen) |
| data | QW1 | Write/read data |
| timestamp | QW2[47:16] | Global timestamp (cycles) |
| beat_num | QW2[63:48] | Beat number within burst |
| strb/resp | QW3[7:0] | Write strobe or response |
| phase | QW3[9:8] | 0=addr, 1=data, 2=resp |
| channel | QW3[10] | 0=Write, 1=Read |
| last | QW3[11] | wlast/rlast flag |

## Common Issues

### "Undefined reference" in Verilator build
- Check that all RTL files are listed in the build script
- Ensure module names match between files and instantiations

### DMA test timeout
- Check that AW+W are asserted together (bridge requirement)
- Verify rlast/wlast handling in state machine
- Increase timeout in testbench if needed

### Sniffer not capturing
- Verify sniffer is started (`write 0x1 to control reg`)
- Check that signals are properly connected in top.sv
- Ensure capture_ok condition (running && !full)

## Hardware Testing

After simulation passes, build and program the FPGA following
[FPGA Build](fpga-build.md) (build, then the Programming steps 1-5; check the
`lspci -vv` MSI-X lines before using MSI-X). Then test:

```bash
# Build host tools
cd host && ./build.sh

# Run self-test
sudo ./dump_debug 0000:b1:00.0 test

# Measure latencies  
sudo ./dump_debug 0000:b1:00.0 latency

# Test DMA transfers
sudo ./dma_test 0000:b1:00.0 h2c 64
sudo ./dma_test 0000:b1:00.0 c2h 64
```

## CI/Automation (Future)

For automated testing, run:
```bash
cd tb && ./run.sh && ./run_dma_burst_test.sh && ./run_tests.sh
```

Expected output: All tests pass with 0 failures.

## Known Issues / TODO

### High Priority

- [ ] **Fix bw_test PCIe hang** - Rapid BAR accesses cause link freeze. Likely RTL flow control or credit handling issue in pcie_axi_bridge.sv
- [ ] **AXI sniffer in tight loops** - Sniffer doesn't capture reliably during rapid operations (works in test_rw, fails in latency loop)

### Medium Priority

- [ ] **DMA interrupt support** - MSI-X implemented in v3 (simulation verified); hardware test pending
- [x] **CplD RCB splitting** - BAR read completions split at the 64 B RCB (simulation verified; hardware pending, build 0x1D)
- [ ] **run_burst_test.sh does not build** - `tb_axi_ram.cpp` writes a VCD but the script has no `--trace`; with `--trace` added 10 of 11 tests fail (stale against axi_ram.sv, also at the v3 HEAD)
- [x] **Larger DMA transfers** - DMA to / from the on-board DDR4 (8 GB at local 0x2_0000_0000), hardware-verified 1 B - 64 MB on build 0x37 ([DDR4](ddr.md))
- [ ] **DDR4 controller** - DMA to DDR runs through the bring-up sequencer (one row open / access / close per 64 B line, one line at a time): H2C 620 MB/s, C2H 512 MB/s against 21.3 GB/s peak. Next: keep rows open, back-to-back bursts across bank groups, pipelined commands ([DDR4](ddr.md#design))
- [ ] **DDR4 channel 1** - second on-board 8 GB channel (comp1), same IP and test block

### Performance Improvements (see [Performance](performance.md))

1. **Larger TLPs** - 128 B variable-length TLPs (v4), 512 B multi-beat TLPs with TX credit checks (v5) ([Variable-Length TLPs](variable-tlp.md)); 512 B is the R-Tile and host limit
2. **Multiple outstanding transactions** - Issue multiple MRd requests with tag tracking
3. **Wider datapath** - done in v5: configurable DMA datapath width, 512 bits meets timing at 500 MHz ([DMA Datapath Width](axi-width.md))
4. **Scatter-gather DMA** - Descriptor-based transfers for zero-copy I/O
5. **DDR4 controller** - see the TODO above; the DMA path to DDR is limited to ~0.5-0.6 GB/s by the bring-up sequencer
