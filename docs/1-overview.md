# 1. Overview

## 1.1 System

The design is a PCIe endpoint on the Intel Agilex 7 R-Tile (PCIe hard IP)
with:

- a **PCIe bridge** that turns host BAR accesses into AXI transactions and
  lets FPGA masters read and write host memory ([2. PCIe Bridge](2-pcie-bridge/spec.md))
- a **DMA engine** that copies between host memory and local memory
  ([3. DMA Engine](3-dma-engine/spec.md))
- **local memory**: a 4 KB on-chip RAM and an 8 GB on-board DDR4 channel
  with our own controller ([4. DDR4](4-ddr4/spec.md))
- **MSI-X** (4 vectors) and a completion record for DMA completion
- three **sniffers** that trace TLPs, BAR accesses and DMA bursts with a
  shared timestamp ([5. Debug](5-debug/spec.md))

```mermaid
flowchart LR
    subgraph Host
        CPU[Host CPU]
        MEM[Host Memory]
    end

    subgraph FPGA[Agilex 7 FPGA]
        RTILE[R-Tile<br/>PCIe hard IP]
        BRIDGE[pcie_axi_bridge]
        DMA[dma_engine]
        RAM[axi_ram 4 KB]
        DDR[ddr_test + ddr4_ctrl<br/>EMIF PHY]
        MSIX[msix_table]
        S1([PCIe sniffer])
        S2([AXI slave sniffer])
        S3([AXI master sniffer])
    end

    DIMM[(DDR4 8 GB)]

    CPU <-->|BAR0 MMIO| RTILE
    MEM <-->|MRd / MWr / CplD| RTILE
    RTILE <--> BRIDGE
    BRIDGE -->|BAR AXI| DMA
    BRIDGE -->|BAR AXI| RAM
    BRIDGE -->|BAR AXI| DDR
    BRIDGE -->|BAR AXI| MSIX
    DMA <-->|host AXI| BRIDGE
    DMA <-->|local AXI| RAM
    DMA <-->|local AXI| DDR
    MSIX -->|message| BRIDGE
    DDR <--> DIMM

    RTILE -.-> S1
    BRIDGE -.-> S2
    DMA -.-> S3
```

Sniffer tap points: the PCIe sniffer sees RX and TX TLPs at the core side
of the R-Tile adapters, the AXI slave sniffer the BAR accesses, the AXI
master sniffer the DMA engine's host port.

| Item | Value |
|------|-------|
| Board | Agilex 7 I-Series dev kit DK-DEV-AGI027-RA, part `AGIB027R29A1E1VB` |
| PCIe | R-Tile Gen5 x16 endpoint; trains at **Gen4 x16** (16 GT/s per lane, ~31.5 GB/s per direction) because the host root port (Ice Lake) is Gen4 |
| Core clock | 500 MHz (R-Tile `coreclkout`) |
| DMA datapath | `DMA_DATA_W` = 64..1024 bits, default 512 ([3.1.2.1](3-dma-engine/spec.md#3121-dw-datapath-width)) |
| BAR access | 64-bit AXI, one QW per access |
| TLP size | up to 512 B (MPS of the IP and the host) |
| DDR4 | DDR4-2666 x64 (8 GB, channel comp0), afi_clk 333 MHz, 21.3 GB/s peak |

## 1.2 Hierarchy

```
axi_bridge_hw (fpga/axi_bridge_hw.sv, Quartus only)
├── R-Tile IP (Platform Designer, fpga/pcie_bridge.tcl)
├── rx_seg_fifo        R-Tile RX: 4 segments in, one segment beat out
├── tx_rl_adapter      R-Tile TX: readyLatency 3, one TLP across st0..st3
├── emif_phy, emif_cal EMIF hard PHY (PHY-only) and calibration IP
└── top (rtl/top.sv)   everything below runs in Verilator too
    ├── pcie_axi_bridge
    │   └── rtile_crdt credit manager
    ├── dma_engine
    │   ├── dma_h2c, dma_c2h, dma_chunk
    ├── axi_ram        4 KB local RAM
    ├── ddr_test       DDR4 registers, job engine
    │   ├── ddr_axi    DMA port: AXI -> 64 B lines, clock crossing
    │   └── ddr4_ctrl  DDR4 command scheduler (afi_clk)
    ├── msix_table
    ├── pcie_status    TX credit status page
    ├── pcie_sniffer
    └── axi_sniffer x2 (slave: BAR, master: DMA host port)
```

`rtile_pkg.sv` holds TLP type encodings, header field functions and AXI
response codes.

## 1.3 Memory map (BAR0)

BAR0 is 4 MB; `top` decodes address bits [15:12], so the map repeats every
64 KB.

| Address | Region | Content |
|---------|--------|---------|
| `0x0000-0x0FFF` | DMA engine | registers ([3.1.4](3-dma-engine/spec.md#314-register-map)) |
| `0x1000-0x1FFF` | Local RAM | 4 KB, one QW per BAR access |
| `0x2000-0x3FFF` | PCIe sniffer | registers and 124-entry TLP trace ([5.1](5-debug/spec.md)) |
| `0x4000-0x5FFF` | AXI slave sniffer | 128-entry BAR access trace |
| `0x6000-0x7FFF` | AXI master sniffer | 256-entry DMA host-port trace |
| `0x8000-0x8FFF` | MSI-X | table at `0x8000` (4 x 16 B), PBA at `0x8800` ([2.1.6](2-pcie-bridge/spec.md#216-msi-x)) |
| `0x9000-0x9FFF` | DDR4 | status, single bursts, pattern test ([4.1.4](4-ddr4/spec.md#414-registers-bar0-0x9000)) |
| `0xA000-0xAFFF` | PCIe status | TX credit state of the bridge, read-only ([2.1.7](2-pcie-bridge/spec.md#217-tx-credits)) |
| `0xB000-0xFFFF` | unmapped | reads 0, writes ignored |

DMA local address space (34 bits, [3.1.3.2](3-dma-engine/spec.md#3132-local-master)):

| Local address | Target |
|---------------|--------|
| bit 33 = 0 | 4 KB local RAM (bits 11:0; other addresses alias) |
| bit 33 = 1 | DDR4, byte = address - `0x2_0000_0000` (8 GB) |

## 1.4 Clocks and resets

| Clock | Frequency | Domain |
|-------|-----------|--------|
| `coreclkout` (R-Tile) | 500 MHz | everything in `top` except the DDR4 controller side |
| `afi_clk` (EMIF) | 333.3 MHz (1333.33 MHz memory clock / 4) | `ddr4_ctrl`, the job engine in `ddr_test`, one side of the `ddr_axi` FIFOs |

Crossings exist only inside `ddr_test` / `ddr_axi` (dual-clock FIFOs,
2-flop synchronizers, registers stable while read); they are cut by name
in `fpga/ddr_test.sdc` ([4.2.5](4-ddr4/mas.md#425-clock-crossings)).

Resets:
- The R-Tile reset (asserted on link reset, for example on every vfio
  device open) drives `rst_n`. `top` gives each block its own
  async-assert / sync-release chain (`rst_sync`, 3 stages) placed next to
  its logic: one reset tree from the R-Tile failed recovery timing.
- The EMIF has its own `afi_reset_n`. The DDR4 side keeps running across
  a core reset; `ddr_axi` resets both FIFO sides when either reset
  asserts ([4.2.5](4-ddr4/mas.md#425-clock-crossings)).
- Wide data registers have no reset (timing); control state does.

## 1.5 Data flow

**BAR access (host to FPGA):**
1. The host issues an MMIO read or write to BAR0.
2. The R-Tile delivers the MRd / MWr; `rx_seg_fifo` hands it to the bridge.
3. The bridge turns it into one AXI access (writes: one QW; reads: one QW
   at a time, up to 4 KB) and `top` routes it by address.
4. For reads the bridge returns CplDs, split at the 64 B Read Completion
   Boundary.

**DMA (FPGA to and from host memory):**
1. Software writes the DMA registers (host address, local address,
   length) and `ctrl.start`.
2. The engine splits the transfer into chunks of up to 512 B, never
   crossing a 4 KB host boundary.
3. Per chunk: H2C reads host memory (one MRd, CplDs back) and writes local
   memory; C2H reads local memory and writes host memory (one MWr).
4. Completion: optional record in host memory, `status.done`, optional
   MSI-X vector 0, in that order (posted ordering: C2H data is in host
   memory before the record and the interrupt).
