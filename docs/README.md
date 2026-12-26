# Documentation

Chapters are numbered. Each block has a **specification** (what it does,
as seen from outside: interfaces, registers, behavior) and a
**micro-architecture** (MAS: how it is built: structure, state machines,
timing decisions, verification).

| Chapter | Page | Content |
|---------|------|---------|
| **1. Overview** | [1-overview.md](1-overview.md) | system, hierarchy, BAR0 memory map, clocks and resets, data flow |
| **2. PCIe Bridge** | [2.1 Specification](2-pcie-bridge/spec.md) | BAR access, host memory access, MSI-X, TX credits, arbitration |
| | [2.2 Micro-architecture](2-pcie-bridge/mas.md) | RX segment FIFO, BAR path, MRd / MWr buffers, TX arbiter, readyLatency adapter, credit manager |
| | [2.3 TLP Rules](2-pcie-bridge/tlp-rules.md) | PCIe 6.0 and R-Tile rules with sources: byte enables, RCB, 4 KB, MPS, segments, credits |
| **3. DMA Engine** | [3.1 Specification](3-dma-engine/spec.md) | registers, operation, chunking, completion (poll, MSI-X, record), errors |
| | [3.2 Micro-architecture](3-dma-engine/mas.md) | H2C / C2H state machines, chunk planning, banked buffer, scatter / gather, strobes |
| | [3.3 Datapath Width](3-dma-engine/datapath-width.md) | configurable `DMA_DATA_W` (64-1024 bits): lanes, buffers, tests |
| **4. DDR4** | [4.1 Specification](4-ddr4/spec.md) | DMA port, line address map, BAR registers, pattern test, performance |
| | [4.2 Micro-architecture](4-ddr4/mas.md) | job engine, `ddr4_ctrl` scheduler and timing counters, `ddr_axi`, clock crossings |
| | [4.3 EMIF PHY and AFI](4-ddr4/emif.md) | memory hardware, why our own controller, AFI signals and rules, IP settings |
| **5. Debug** | [5.1 Specification](5-debug/spec.md) | PCIe and AXI sniffers: registers, trace entry formats, timestamp |
| | [5.2 Micro-architecture](5-debug/mas.md) | capture, readout pipeline, known issues |
| **6. Verification** | [6-verification.md](6-verification.md) | test levels, unit and integration tests, models, mutation testing, co-sim, verification plan |
| **7. Host Tools** | [7-host-tools.md](7-host-tools.md) | `dump_debug`, `dma_test`, host library, vfio, IOMMU backends |
| **8. Build and Bring-up** | [8-build-and-bringup.md](8-build-and-bringup.md) | Quartus build, timing checks, loading a SOF, hardware checks, known issues, workflow |
| **9. Performance** | [9-performance.md](9-performance.md) | measurements per design version, NUMA study, DDR4, roadmap |
| **Appendix** | [A. Build History](appendix/a-build-history.md) | every build: timing result and the fix that followed |
| | [B. Design History: TLP Sizes and Credits](appendix/b-design-history.md) | v4 / v5 decisions, plans and status |
| | [C. DDR4 Bring-up History](appendix/c-ddr4-history.md) | plan, bring-up test, DMA through the sequencer, controller builds |

Release notes per version: [CHANGELOG](../CHANGELOG.md).

Conventions:
- Headings carry the chapter number (`## 3.1.4`), so references like
  "spec 3.1.5.2" or "see 4.2.3.4" name a section.
- Throughput in MB/s (decimal), with size, iterations and NUMA pinning.
- Build IDs (`0x3C`) are the PCIe Revision ID of the bitstream.
