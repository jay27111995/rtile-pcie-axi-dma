# RTL Modules

## Overview

```
rtl/
├── top.sv              # System top-level with address decoder
├── pcie_axi_bridge.sv  # PCIe TLP ↔ AXI conversion
├── dma_engine.sv       # Bidirectional DMA controller
├── axi_ram.sv          # 4KB SRAM (M20K inference)
├── pcie_sniffer.sv     # PCIe TLP trace capture (128 entries)
├── axi_sniffer.sv      # AXI transaction trace capture (128/256 entries)
├── msix_table.sv       # MSI-X table and PBA
├── ddr_test.sv         # DDR4 bring-up test on the EMIF PHY (AFI)
├── rx_seg_fifo.sv      # R-Tile RX: 4 segments in, one segment beat out
├── tx_rl_adapter.sv    # R-Tile TX: readyLatency, one TLP across st0..st3
├── rtile_crdt.sv       # R-Tile credit manager (RX grant, TX credit check)
└── rtile_pkg.sv        # Types and constants
```

## top.sv - System Top

Instantiates all modules and implements address decoding.

**Address Decoder:**
| Address Range   | Target             |
|-----------------|--------------------|
| 0x0000 - 0x0FFF | DMA Engine         |
| 0x1000 - 0x1FFF | Local RAM          |
| 0x2000 - 0x3FFF | PCIe Sniffer       |
| 0x4000 - 0x5FFF | AXI Slave Sniffer  |
| 0x6000 - 0x7FFF | AXI Master Sniffer |
| 0x8000 - 0x8FFF | MSI-X Table / PBA  |
| 0x9000 - 0x9FFF | DDR4 bring-up test |
| 0xA000 - 0xFFFF | Unmapped (reads 0) |

**Global Timestamp:**
- 32-bit counter, increments every clock cycle
- Shared by all three sniffers for trace correlation

## pcie_axi_bridge.sv - PCIe-AXI Bridge

Converts PCIe TLPs to/from AXI transactions.

**Features:**
- TLP header parsing (MRd, MWr, CplD)
- BAR read completions split at the 64 B Read Completion Boundary (PCIe 6.0
  2.3.1.1): a read inside one 64 B block gets one CplD (up to 16 DW), a
  longer read gets CplDs that end on 64 B multiples; reads up to 4 KB
- CplD Length / Byte Count / Lower Address per request (1-DW `readl` gets a
  1-DW CplD; each CplD's Lower Address = its first byte)
- 1-DW writes/reads at offset +4 use the upper half of the 64-bit AXI word
  (`wdata[63:32]`, `wstrb[7:4]`)
- Auto Completer ID capture from first enumeration TLP
- Multi-beat AXI burst support
- MSI-X message: 1-DW MWr, Last BE = 0, 3DW header below 4 GB
- DMA host requests of up to 64 beats (512 B): MRd, and MWr whose First/Last
  DW byte enables come from the first/last beat AXI strobes (byte-exact
  lengths). 3DW header below 4 GB, 4DW above.
- CplD for DMA reads arrive as several segment beats (header beat plus
  data-only continuation beats from `rx_seg_fifo`) and in any RCB-legal
  split; the bridge counts QWs per CplD and per request.
- TX: one 1024-bit beat (the four R-Tile segments) per handshake. A TLP of
  up to 512 B is 1-4 beats: the first with header, `hvalid` and SOP, the
  last with EOP. A host MWr buffer is released (AXI B) only after its last
  beat.
- TX credits: a source (MRd, MWr, MSI-X, BAR CplD) is only picked when
  `rtile_crdt` reports a header credit and ceil(len / 16 B) data credits of
  its type; the TLP takes them when it is handed to `tx_rl_adapter`.

Variable-length TLP rules and decisions: [Variable-Length TLPs](variable-tlp.md).

## rx_seg_fifo.sv - RX Segment FIFO

Accepts every valid R-Tile RX segment (header or data, readyLatency 27) and
hands segments to the core one per cycle, in order. A TLP that spans several
segments, or continues into the next cycle, comes out as consecutive beats:
the first with `hvalid`/`sop`, data-only continuation beats with
`hvalid = 0`, the last with `eop`.

## tx_rl_adapter.sv - TX readyLatency Adapter

Turns the core's valid/ready handshake into R-Tile TX beats that obey
readyLatency 3. Store-and-forward FIFO of 8 beats (two 512 B TLPs): one
1024-bit beat per handshake in; a TLP is only started on the link once all
its beats are buffered, then one beat per cycle whenever readyLatency
allows (so valid only drops inside a TLP when `tx_st_ready` was low). Header,
SOP and `hvalid` on st0 of the first beat; `dvalid` per segment and EOP on
the segment that holds the last DW, from the header's Length.

## msix_table.sv - MSI-X Table and PBA

MSI-X Table + Pending Bit Array per PCIe Base Spec 6.8.2, 4 vectors.

| Offset (from 0x8000) | Content                                      |
|----------------------|----------------------------------------------|
| 0x000 + 16*n         | DW0 Message Address, DW1 Upper Address       |
| 0x008 + 16*n         | DW2 Message Data, DW3 Vector Control [0]=Mask |
| 0x800                | PBA, bit n = vector n pending (read-only)    |

- Reset: every vector masked, address/data 0.
- Vector 0 = DMA done (when `ctrl.irq_en` is set); vectors 1-3 reserved.
- A masked or unprogrammed (address 0) vector keeps its pending bit and fires
  once it becomes sendable; requests while pending coalesce.
- MSI-X Enable / Function Mask (config space) are not observed: the R-Tile
  configuration output interface is not enabled in this IP configuration.
  Linux masks every vector before disabling MSI-X, so this is safe with
  vfio-pci.
- Must match the R-Tile IP: `core16_pf0_pci_msix_table_size_hwtcl = 3`
  (4 vectors, encoded N-1), BIR 0, `..._table_offset_hwtcl = 4096` and
  `..._pba_offset_hwtcl = 4352`. The offsets are in QWORD (8-byte) units:
  4096 = 0x8000, 4352 = 0x8800 (byte values put them at 0x40000/0x44000).
  Check with `lspci -vv`: `Vector table: BAR=0 offset=00008000`,
  `PBA: BAR=0 offset=00008800`. `dma_test` refuses to enable MSI-X otherwise.

## ddr_test.sv - DDR4 Bring-up Test

Test block for the on-board DDR4 channel 0 through the EMIF hard PHY in
PHY-only mode (AFI, quarter rate, 333 MHz; [DDR4](ddr.md)). Registers on
the core clock, sequencer on `afi_clk`: one 64 B burst at a time (ACT,
RD / WR, PRE), refresh every 7.5 us, single-burst write / read and a
pattern test over any range of the 8 GB. Register map in the file header.
The EMIF and calibration IP are instantiated in `fpga/axi_bridge_hw.sv`
(not in Verilator: the AFI inputs read 0).

## dma_engine.sv - DMA Controller

The local and host AXI ports are `DMA_DATA_W` wide (parameter `DW`; design
in [DMA Datapath Width](axi-width.md)): chunks stay in QWs, each side's
burst starts at its own address, the chunk buffer is banked in source-lane
order (one bank per lane, one row per beat; block RAM at 512 bits) and the
gather rotates lanes once per chunk, and the exact QW count of each host
request goes to the bridge on `aruser` / `awuser`.

Bidirectional DMA between local RAM and host memory.

**Registers (offset from 0x0000):**
| Offset | Name       | Description                                       |
|--------|------------|---------------------------------------------------|
| 0x00   | ctrl       | [0] start, [1] dir (0=H2C, 1=C2H), [2] irq_en, [3] wb_en, [4] align64 |
| 0x08   | status     | [0] busy, [1] done (latched), [2] error (last start refused) |
| 0x10   | host_addr  | Host memory physical address (64-bit)             |
| 0x18   | local_addr | Local RAM address (32-bit)                        |
| 0x20   | length     | Transfer size in bytes (1-4096, byte-exact)       |
| 0x28   | burst_len  | Max beats (8 B) per chunk, 1-64, default 64 = 512 B |
| 0x30   | wb_addr    | Host address of the completion record (64-bit)    |
| 0x38   | wb_seq     | Completed transfers (read-only, wraps)            |
| 0x40   | tx_crdt    | TX credits (read-only), per type t (P=0, NP=1, CPL=2) at bits [t*20 +: 20]: {init done hdr, init done data, infinite hdr, infinite data, header credits (6 bits, saturated), data credits (10 bits, saturated)} |
| 0x48   | tx_early   | [15:0] TLPs sent before TX credit init finished (read-only) |

**Completion:** after the data, in this order:
1. `wb_en`: an 8-byte record `{seq[31:0], 29'b0, error, dir, 1}` is written to
   `wb_addr` through the host write port (seq = `wb_seq` after this
   transfer), so it follows the C2H data MWrs (posted ordering).
2. `status.done` is set.
3. `irq_en`: MSI-X vector 0 (after the record).

`busy` stays set until the record is handed to the bridge. With `wb_en`
clear, done/irq timing is unchanged. The host can poll the record in its
own memory instead of reading `status` over BAR0 (~0.8 us per read) or
waiting for an interrupt.

**Transfer Flow:**
- **H2C** (Host→Card): DMA issues MRd → receives CplD → writes to local RAM
- **C2H** (Card→Host): DMA reads local RAM → issues MWr to host memory

**Chunking:** each chunk is one host TLP (MRd or MWr) and one local AXI burst
of `min(burst_len, beats left, beats to the next 4 KB host boundary,
align64 ? beats to the next 64 B boundary : -)` beats. No TLP crosses a 4 KB
boundary (PCIe 6.0 2.2.7; the R-Tile IP flags it as malformed). `align64` is
optional: the first chunk ends on a 64 B boundary so later chunks cover whole
cache lines.

**Byte-exact lengths:** partial first/last beats are written with AXI strobes,
so bytes outside `[addr, addr + length)` are not touched (in local RAM for
H2C, in host memory through the MWr byte enables for C2H). `host_addr[2:0]`
must equal `local_addr[2:0]`; otherwise the start is refused: no TLPs,
`status.error` and `done` are set, the write-back record has the error bit
and the interrupt fires as for a normal completion.

## axi_ram.sv - Local SRAM

4KB synchronous RAM using M20K block RAM, `DMA_DATA_W` wide (default 512:
64 entries of 64 B; 64-bit: 512 x 8 B). BAR access is one QW: `top`
replicates the write data on all lanes, shifts the strobes to the QW lane
of the address and takes read data from that lane.

**Features:**
- `DMA_DATA_W` data width (64-1024), depth 4096 / (`DMA_DATA_W` / 8)
- AXI4 burst support
- Infers to M20K blocks on Agilex

## pcie_sniffer.sv - PCIe Trace

Captures TLPs at the R-Tile interface. 128 entries.

**Registers (offset from 0x2000):**
| Offset | Name        | Description                            |
|--------|-------------|----------------------------------------|
| 0x00   | status      | [0] running, [16] triggered, [17] full |
| 0x04   | control     | [0] start, [1] stop, [2] clear         |
| 0x10   | write_ptr   | Current write position                 |
| 0x14   | entry_count | Entries captured                       |
| 0x18   | rx_count    | Total RX TLPs seen                     |
| 0x1C   | tx_count    | Total TX TLPs seen                     |
| 0x40   | last_rx_*   | Last received TLP (header + data)      |
| 0x80   | last_tx_*   | Last transmitted TLP                   |
| 0x100+ | trace[]     | Trace buffer                           |

## axi_sniffer.sv - AXI Trace

Captures AXI transactions with burst support. Uses M20K block RAM for storage.

Used for both:
- **AXI Slave Sniffer** (128 entries): BAR access transactions
- **AXI Master Sniffer** (256 entries): DMA transactions

**Trace Entry Format (32 bytes = 4 QWs):**
```
QW0: {24'b0, len[7:0], addr[31:0]}      - Address and burst length
QW1: data[63:0]                          - Write/read data
QW2: {beat_num[15:0], timestamp[31:0], 16'b0}
QW3: {48'b0, last, channel, phase[1:0], strb_resp[7:0]}
```

**Channel/Phase Encoding:**
| Channel | Phase | Meaning          |
|---------|-------|------------------|
| 0 (W)   | 0     | AW (write addr)  |
| 0 (W)   | 1     | W (write data)   |
| 0 (W)   | 2     | B (write resp)   |
| 1 (R)   | 0     | AR (read addr)   |
| 1 (R)   | 1     | R (read data)    |

## rtile_crdt.sv - Credit Manager

R-Tile credit interfaces (UG-20316 4.3.1.2), per type P / NP / CPL:
- **RX** (design -> IP): init/ack handshake, advertises 0 = infinite; flow
  control by `rx_st_ready` (Intel example design).
- **TX** (IP -> design): acks init; counts the header and data credits
  granted during init (packed counts) and returned later; one update of 0
  during init = infinite. Outputs per type `tx_h_ok`, `tx_d_inf`,
  `tx_d_avail` for the TX arbiter; `tx_use` / `tx_use_type` / `tx_use_d`
  take credits. Before a type's init has finished its TLPs are allowed and
  counted (`tx_status`, DMA register 0x48). Init high again after it
  finished restarts that type (re-init).

## rtile_pkg.sv - Package

Defines TLP type encodings, header field positions, and AXI response codes.
