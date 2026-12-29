# rtile-pcie-axi-dma

PCIe-to-AXI bridge with bidirectional DMA, MSI-X and debug sniffers for the
Intel Agilex 7 R-Tile (PCIe Gen5 x16).

## Features

- **PCIe Gen5 x16** via Intel R-Tile hard IP
- **Bidirectional DMA** between host memory and FPGA local memory (4 KB
  on-chip RAM or 8 GB DDR4), byte-exact lengths (1 B - 4 GB - 1) in
  variable-length TLPs of up to 512 B, with R-Tile TX credit checks
- **Host reads in flight** (H2C read-ahead, 1-64, build parameter): with 32,
  H2C to DDR4 runs at 10.1 GB/s (0.63 GB/s with one); C2H 3.15 GB/s
- **Own DDR4 controller** (DDR4-2666 x64, 8 GB): 19.1 GB/s on the FPGA
- **Configurable DMA datapath width** (64-1024 bits, default 512; 512 meets
  timing at 500 MHz)
- **MSI-X interrupt** or **completion write-back** on DMA completion
- **BAR reads** up to 4KB, completions split at the 64 B RCB
- **Three debug sniffers** with shared timestamp for trace correlation
- **Co-simulation framework** for RTL verification with host tools

## Quick Start

### Simulation

```bash
cd tb && ./run.sh           # Run all 33 integration tests (DMA_W=64..1024, default 512; DMA_RD=1..64)
cd tb && ./run_tests.sh     # Run regression + benchmarks
```

### Hardware

Build the bitstream with `./build_fpga.sh <revid>` and program it with the
step-by-step procedure in [8.4](docs/8-build-and-bringup.md#84-loading-a-sof)
(book, remove device, disable link, JTAG program, re-enable link, rescan,
bind vfio-pci, verify).

```bash
# Build host tools
cd host && ./build.sh

# Run self-test (after FPGA programming)
sudo ./dump_debug $PCIE_EP test

# Test DMA
sudo ./dma_test $PCIE_EP h2c 64
```

## Documentation

Start at [docs/README.md](docs/README.md): numbered chapters with a
specification and a micro-architecture per block.

| Chapter | Content |
|---------|---------|
| [1. Overview](docs/1-overview.md) | system, hierarchy, memory map, clocks and resets |
| [2. PCIe Bridge](docs/2-pcie-bridge/spec.md) | BAR access, host memory access, MSI-X, TX credits, TLP rules |
| [3. DMA Engine](docs/3-dma-engine/spec.md) | registers, chunking, completion, datapath width |
| [4. DDR4](docs/4-ddr4/spec.md) | own controller on the EMIF hard PHY, DMA port, pattern test |
| [5. Debug](docs/5-debug/spec.md) | sniffers and trace formats |
| [6. Verification](docs/6-verification.md) | tests, models, co-simulation, verification plan |
| [7. Host Tools](docs/7-host-tools.md) | `dump_debug`, `dma_test`, host library |
| [8. Build and Bring-up](docs/8-build-and-bringup.md) | Quartus build, loading a SOF, hardware checks, known issues |
| [9. Performance](docs/9-performance.md) | measurements and roadmap |
| [Appendix](docs/README.md) | build history, design history |

AI agents: see [AGENTS.md](AGENTS.md).

## Project Structure

```
├── rtl/                    # RTL source files
├── tb/                     # Testbenches and co-simulation
├── host/                   # Host tools (dump_debug, dma_test, etc.)
├── fpga/                   # Quartus project files
└── docs/                   # Documentation
```

## Memory Map (BAR0)

| Address       | Region            | Description                      |
|---------------|-------------------|----------------------------------|
| 0x0000-0x0FFF | DMA Engine        | Control, status, descriptors     |
| 0x1000-0x1FFF | Local RAM         | 4KB buffer (host + DMA access)   |
| 0x2000-0x3FFF | PCIe Sniffer      | 124-entry TLP trace              |
| 0x4000-0x5FFF | AXI Slave Sniffer | 128-entry BAR access trace       |
| 0x6000-0x7FFF | AXI Master Sniffer| 256-entry DMA trace              |
| 0x8000-0x8FFF | MSI-X             | Table (0x8000) + PBA (0x8800)    |
| 0x9000-0x9FFF | DDR4 test         | DDR4 controller status and pattern test ([4.1](docs/4-ddr4/spec.md)) |
| 0xA000-0xAFFF | PCIe status       | TX credit state (read-only)      |

## Test Status

| Test Suite | Result |
|------------|--------|
| Integration tests | 37/37 checks PASS (35 tests, DMA width 64, 128, 256, 512, 1024; 1-64 reads in flight) |
| DDR4 test block and DMA port | 37/37 PASS |
| DDR4 controller (random traffic, afi_wlat 1-3) | 10/10 PASS |
| DMA burst tests | 13/13 PASS |
| AXI RAM burst tests | 8/8 PASS |
| Regression tests | 7/7 PASS |
| MSI-X table unit tests | 9/9 PASS |
| RX segment FIFO (incl. drain rate) | 7/7 PASS |

See [9. Performance](docs/9-performance.md) for detailed measurements and benchmarks.

## TODO: documentation cleanup

To bring the docs closer to common industry practice (design work goes
on in [8.6](docs/8-build-and-bringup.md#86-known-issues)):

- [x] **Register map as a single source** (SystemRDL, `regs/bar0.rdl`):
      `regs/gen_regs.py` generates the C header for the host tools
      (`host/lib/bar0_regs.h`), the SystemVerilog package with the block
      bases and register offsets (`rtl/bar0_regs_pkg.sv`, used by the BAR
      decode in `top` and the register decode of the DMA engine, the DDR4
      block and the PCIe status page) and the register tables in the docs;
      `--check` fails when an output is out of date. The register logic
      (start pulses, read-to-clear, trace RAM windows) stays hand-written;
      the sniffers and `msix_table` still decode with their own constants.
- [x] **Specification and micro-architecture per block** (chapters 2-5):
      state machines, buffers, clock domains and reset.
- [x] **Interface waveforms** (WaveDrom, from simulation VCDs,
      [6.9](docs/6-verification.md#69-interface-waveforms)): CplD to R
      beats in the bridge, the DMA chunk sequence, the DDR4 AFI write /
      read timing.
- [x] **Verification plan**: features mapped to the tests
      ([6.6](docs/6-verification.md#66-verification-plan)).

## License

MIT

## Acknowledgments

This project was developed with assistance from AI (Claude/Kiro). The code, architecture, and documentation were created through human-AI collaboration.
