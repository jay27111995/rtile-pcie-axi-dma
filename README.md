# rtile-pcie-axi-dma

PCIe-to-AXI bridge with bidirectional DMA, MSI-X and debug sniffers for the
Intel Agilex 7 R-Tile (PCIe Gen5 x16).

## Features

- **PCIe Gen5 x16** via Intel R-Tile hard IP
- **Bidirectional DMA** between host memory and FPGA local RAM, byte-exact
  lengths (1 B - 4 KB) in variable-length TLPs of up to 512 B, with R-Tile
  TX credit checks
- **Configurable DMA datapath width** (64-1024 bits, default 512; 512 meets
  timing at 500 MHz): C2H 4 KB in 1.31 us (3.1 GB/s), 2.39x the 64-bit
  datapath
- **MSI-X interrupt** or **completion write-back** on DMA completion
- **BAR reads** up to 4KB, completions split at the 64 B RCB
- **Three debug sniffers** with shared timestamp for trace correlation
- **Co-simulation framework** for RTL verification with host tools

## Quick Start

### Simulation

```bash
cd tb && ./run.sh           # Run all 31 integration tests (DMA_W=64..1024, default 512)
cd tb && ./run_tests.sh     # Run regression + benchmarks
```

### Hardware

Build the bitstream with `./build_fpga.sh <revid>` and program it with the
step-by-step procedure in [FPGA Build](docs/fpga-build.md#programming)
(remove device, disable link, JTAG program, re-enable link, rescan, bind
vfio-pci, verify).

```bash
# Build host tools
cd host && ./build.sh

# Run self-test (after FPGA programming)
sudo ./dump_debug 0000:b1:00.0 test

# Test DMA
sudo ./dma_test 0000:b1:00.0 h2c 64
```

## Documentation

| Document | Description |
|----------|-------------|
| [Architecture](docs/architecture.md) | System overview, data flow, memory map |
| [RTL Modules](docs/rtl-modules.md) | Detailed RTL module descriptions |
| [Host Tools](docs/host-tools.md) | Host tool usage and commands |
| [Simulation](docs/simulation.md) | Verilator testbench and co-simulation |
| [FPGA Build](docs/fpga-build.md) | Building and programming the FPGA |
| [Performance](docs/performance.md) | Measurements, analysis, optimization roadmap |
| [DMA Engine Spec](docs/dma-engine-spec.md) | DMA engine as seen from outside: interfaces, registers, operation, completion |
| [DMA Engine Micro-architecture](docs/dma-engine-mas.md) | How the DMA engine is built (in progress) |
| [DMA Datapath Width](docs/axi-width.md) | Configurable AXI width of the DMA datapath (64-1024 bits) |
| [Variable-Length TLPs](docs/variable-tlp.md) | TLP sizing rules (PCIe 6.0, R-Tile), design notes and status |
| [DDR4](docs/ddr.md) | On-board DDR4: own controller on the EMIF hard PHY (19.1 GB/s pattern test, DMA to / from DDR) |
| [Dev Guide](docs/dev-guide.md) | Development workflow and known issues |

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
| 0x2000-0x3FFF | PCIe Sniffer      | 128-entry TLP trace              |
| 0x4000-0x5FFF | AXI Slave Sniffer | 128-entry BAR access trace       |
| 0x6000-0x7FFF | AXI Master Sniffer| 256-entry DMA trace              |
| 0x8000-0x8FFF | MSI-X             | Table (0x8000) + PBA (0x8800)    |
| 0x9000-0x9FFF | DDR4 test         | DDR4 controller status and pattern test ([DDR4](docs/ddr.md)) |

## Test Status

| Test Suite | Result |
|------------|--------|
| Integration tests | 32/32 PASS (DMA width 64, 128, 256, 512, 1024) |
| DDR4 test block and DMA port | 37/37 PASS |
| DDR4 controller (random traffic, afi_wlat 1-3) | 10/10 PASS |
| DMA burst tests | 13/13 PASS |
| Regression tests | 7/7 PASS |
| MSI-X table unit tests | 9/9 PASS |

See [Performance](docs/performance.md) for detailed measurements and benchmarks.

## TODO: documentation cleanup

To bring the docs closer to common industry practice (design work goes
on in [Dev Guide](docs/dev-guide.md#known-issues--todo)):

- [ ] **Register map as a single source** (SystemRDL or IP-XACT): generate the
      RTL register blocks, the C header for the host tools and the docs table
      from one description. Today the map is written by hand in the RTL
      headers, `host/tools/*.cpp` and the docs.
- [ ] **Micro-architecture doc per module**: state machines, buffers, clock
      domains and reset, starting with `dma_engine` (H2C / C2H states,
      chunking, banked buffers).
- [ ] **Interface waveforms** (e.g. WaveDrom) for the non-obvious handshakes:
      CplD to R beats in the bridge, the DMA chunk sequence, the DDR4 AFI
      write / read timing.
- [ ] **Verification plan**: features to test, mapped to the existing tests
      (`tb_rtile`, `tb_ddr`, unit tests, co-sim, hardware checks).

## License

MIT

## Acknowledgments

This project was developed with assistance from AI (Claude/Kiro). The code, architecture, and documentation were created through human-AI collaboration.
