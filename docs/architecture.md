# Architecture

## Overview

This design implements a PCIe-to-AXI bridge on an Intel Agilex 7 FPGA using the R-Tile hard IP for PCIe Gen5 x16. The host CPU can access FPGA peripherals via BAR0 memory-mapped I/O, and the FPGA can read/write host memory via DMA.

The bridge converts PCIe TLPs to AXI4 transactions and routes them to the appropriate peripheral based on address. Three debug sniffers capture transactions at different points in the datapath for trace analysis.

```mermaid
flowchart LR
    subgraph Host
        CPU[Host CPU]
        MEM[Host Memory]
    end

    subgraph FPGA[Agilex 7 FPGA]
        RTILE[R-Tile<br/>PCIe Gen5 x16]
        BRIDGE[pcie_axi_bridge]
        
        subgraph Peripherals
            DMA[DMA Engine]
            RAM[4KB RAM]
        end
        
        S1([PCIe Sniffer])
        S2([AXI Slave Sniffer])
        S3([AXI Master Sniffer])
    end

    CPU <-->|BAR Access| RTILE
    MEM <-->|DMA| RTILE
    RTILE <--> BRIDGE
    BRIDGE <--> DMA
    BRIDGE <--> RAM
    DMA <--> RAM
    
    RTILE -.-> S1
    BRIDGE -.-> S2
    DMA -.-> S3
```

**Sniffer tap points:**
- **PCIe Sniffer**: TLPs at R-Tile interface (host ↔ FPGA)
- **AXI Slave Sniffer**: BAR access transactions (bridge → peripherals)
- **AXI Master Sniffer**: DMA transactions (DMA engine → host memory)

## Memory Map (BAR0)

| Address         | Region            | Description                      |
|-----------------|-------------------|----------------------------------|
| 0x0000 - 0x0FFF | DMA Engine        | Control, status, descriptors     |
| 0x1000 - 0x1FFF | Local RAM         | 4KB SRAM                         |
| 0x2000 - 0x3FFF | PCIe Sniffer      | 128-entry TLP trace              |
| 0x4000 - 0x5FFF | AXI Slave Sniffer | 128-entry BAR access trace       |
| 0x6000 - 0x7FFF | AXI Master Sniffer| 256-entry DMA trace              |
| 0x8000 - 0x8FFF | MSI-X             | Table 0x8000 (4 x 16 B), PBA 0x8800 |
| 0x9000 - 0x9FFF | DDR4 test         | DDR4 bring-up test ([DDR4](ddr.md)) |
| 0xA000 - 0xFFFF | Unmapped          | Reads 0, writes ignored          |

Decode uses address bits [15:12]; the 4 MB BAR repeats every 64 KB.

## Key Specs

| Parameter | Value |
|-----------|-------|
| PCIe | Gen5 x16 (64 GT/s) |
| FPGA Clock | 500 MHz |
| AXI Data Width | 64-bit |
| AXI Burst Support | Up to 256 beats |

## Data Flow

**BAR Access (Host → FPGA):**
1. Host issues MMIO read/write to BAR0 address
2. R-Tile receives TLP, passes to bridge
3. Bridge converts to AXI transaction, routes by address
4. Peripheral responds, bridge sends CplD (for reads)

**DMA (FPGA ↔ Host Memory):**
1. Host writes DMA descriptor (source, dest, length)
2. Host writes start command
3. DMA engine issues MRd/MWr to host memory via bridge
4. DMA sets completion status when done
5. If `ctrl.irq_en` is set, MSI-X vector 0 is sent after the last data TLP
   (posted ordering: for C2H the data is in host memory when the interrupt
   arrives)
