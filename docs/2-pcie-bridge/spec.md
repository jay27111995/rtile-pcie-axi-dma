# 2.1 PCIe Bridge: Specification

What the PCIe bridge (`rtl/pcie_axi_bridge.sv`, with `rx_seg_fifo`,
`tx_rl_adapter`, `rtile_crdt` and `msix_table`) does as seen from outside:
the host, the R-Tile IP and the FPGA blocks on its AXI ports. How it is
built is in the [micro-architecture](mas.md); the PCIe and R-Tile rules it
follows, with sources, are in [2.3 TLP Rules](tlp-rules.md).

## 2.1.1 Overview

### 2.1.1.1 Purpose and features

- **BAR access:** host MRd / MWr to BAR0 become 64-bit AXI accesses on the
  slave port; reads of up to 4 KB are answered with CplDs split at the
  64 B Read Completion Boundary (RCB)
- **Host memory access:** an AXI master (the DMA engine) reads and writes
  host memory; one AXI burst of up to 512 B is one MRd or one MWr with
  exact length and byte enables
- **MSI-X:** 4 vectors, table and PBA in BAR0, messages sent as MWr
- **TX credits:** no TLP is started without the link partner's header and
  data credits of its type
- **Fairness:** BAR polling cannot starve DMA TLPs

### 2.1.1.2 Block diagram

```mermaid
flowchart LR
    RXIP["R-Tile RX<br/>4 segments<br/>readyLatency 27"]
    RXF[rx_seg_fifo]
    subgraph BR[pcie_axi_bridge]
        DEC[RX decode]
        BAR[BAR path]
        MRD[host MRd buffer]
        MWR[host MWr buffer]
        CRD[rtile_crdt]
        ARB[TX arbiter]
    end
    TXA[tx_rl_adapter]
    TXIP["R-Tile TX<br/>4 segments<br/>readyLatency 3"]
    TOP["BAR slaves in top<br/>DMA regs, RAM,<br/>sniffers, DDR4"]
    DMA["dma_engine<br/>host port"]
    MSIX["msix_table<br/>BAR 0x8000"]

    RXIP --> RXF
    RXF -->|"256-bit<br/>segment beat"| DEC
    DEC -->|"BAR MRd / MWr"| BAR
    DEC -->|CplD| MRD
    BAR -->|CplD| ARB
    MRD -->|MRd| ARB
    MWR -->|MWr| ARB
    CRD -->|credits| ARB
    MSIX -->|message| ARB
    ARB -->|"1024-bit<br/>beat"| TXA
    TXA --> TXIP
    BAR <-->|"BAR AXI<br/>64-bit"| TOP
    DMA <-->|"AR / R"| MRD
    DMA <-->|"AW / W / B"| MWR
```

### 2.1.1.3 Not supported

| Item | Behavior |
|------|----------|
| BARs other than BAR0 | TLPs ignored (no completion for a read) |
| BAR writes over 8 bytes | only the first QW is written; the rest of the payload is dropped |
| TLP types other than MRd, MWr, CplD | ignored by the bridge (configuration and messages are handled in the IP) |
| More than one host MRd / MWr outstanding | one of each at a time (tag counts up per MRd) |
| Unsupported Request / Completer Abort for unmapped BAR addresses | reads return 0 with Successful Completion, writes are dropped |
| MSI-X Enable / Function Mask in config space | not observed (the IP's config output is not enabled); per-vector masks work |

## 2.1.2 Parameters

| Parameter | Default | Meaning |
|-----------|---------|---------|
| `AXI_ADDR_W` | 32 | BAR slave port address width |
| `AXI_DATA_W` | 64 | BAR slave port data width |
| `M_DATA_W` | 64 (`top`: `DMA_DATA_W`, 512) | host master port data width, 64..1024 |

R-Tile IP settings that must match ([2.3](tlp-rules.md)): MPS 512 B,
MSI-X table size 4 (encoded 3), table at BAR0 QW offset 4096 (`0x8000`),
PBA at 4352 (`0x8800`).

## 2.1.3 Interfaces

### 2.1.3.1 R-Tile side

| Group | Signals | Notes |
|-------|---------|-------|
| RX | `rx_st_hdr[127:0]`, `rx_st_data[255:0]`, `sop`, `eop`, `hvalid`, `dvalid`, `bar[2:0]`, `rx_st_ready` | one segment beat per cycle out of `rx_seg_fifo`; a TLP longer than one segment is a header beat followed by data-only beats |
| TX | `tx_st_hdr[127:0]`, `tx_st_data[1023:0]`, `sop`, `eop`, `hvalid`, `dvalid`, `tx_st_ready` | one 1024-bit beat per handshake into `tx_rl_adapter`; a TLP is 1..4 beats |
| Credits | `rx_*crdt_*`, `tx_*crdt_*` | R-Tile credit interfaces (UG-20316 4.3.1.2), handled by `rtile_crdt` |
| Status | `link_up`, `ltssm_state` | completer ID is re-captured after a link down |

`rx_seg_fifo` and `tx_rl_adapter` sit in `fpga/axi_bridge_hw.sv` between
the IP's 4-segment interface and `top`.

### 2.1.3.2 BAR slave port (to `top`)

AXI4-Lite style master port of the bridge, 32-bit address, 64-bit data,
one access at a time.

| Access | AXI |
|--------|-----|
| BAR write | AW and W together, one beat, strobes from First / Last DW BE; a 1-DW write at address +4 uses `wdata[63:32]` / `wstrb[7:4]` |
| BAR read | one AR per QW, `araddr` 8-byte aligned, as many as the request needs |

### 2.1.3.3 Host master port (from the DMA engine)

AXI4 slave port of the bridge, `M_DATA_W` bits, 64-bit address.

| Field | Use |
|-------|-----|
| `awaddr` / `araddr` | host byte address, 8-byte aligned |
| `awlen` / `arlen` | beats - 1 |
| `awuser` / `aruser` (7 bits) | exact QW count of the request, 1..64; 0 = full beats (`(len + 1) * M_DATA_W / 64`, at most 64) |
| `awsize`, `awburst`, `wlast` (and the read equivalents) | ignored (full beats, INCR) |
| `wstrb` | selects bytes; enabled bytes must be contiguous over the burst |
| `bresp` / `rresp` | always OKAY |

A burst must not cross a 4 KB host boundary and must not exceed 512 B
(the DMA engine guarantees both). Lane j of beat k carries request QW
`k * Q + j - off` (Q = QWs per beat, off = QW address mod Q).

### 2.1.3.4 MSI-X port

`msix_valid` / `msix_ready` with `msix_addr[63:0]`, `msix_data[31:0]`
from `msix_table`: one MWr per handshake.

### 2.1.3.5 Status out

`tx_crdt_status[127:0]`: credit state for the DMA registers `0x40` /
`0x48` ([2.1.7](#217-tx-credits)).

## 2.1.4 BAR access

### 2.1.4.1 Writes

- One MWr to BAR0 becomes one AXI write; the bridge waits for B before it
  accepts the next RX TLP.
- Strobes: `{Last DW BE, First DW BE}`. A 1-DW write to the upper DW of a
  QW (Linux `writel` at +4) is moved to lanes [7:4].
- Payload beyond 8 bytes is ignored.

### 2.1.4.2 Reads and completions

- Requests of 1 DW to 4 KB (Length 0 = 1024 DW).
- The bridge reads one QW at a time and collects up to 16 DW per CplD.
- **RCB split** (PCIe 6.0 2.3.1.1, RCB 64 B): a read inside one 64 B block
  gets one CplD; a longer read gets CplDs that end on 64 B boundaries,
  the last one at the end of the request.
- Per CplD: Length = DWs it carries (a 1-DW `readl` gets a 1-DW CplD),
  Byte Count = bytes still owed including this CplD (4096 encodes as 0),
  Lower Address = its first byte (bits 6:0).
- Status: Successful Completion, or Unsupported Request if the slave
  returned a non-OKAY `rresp` (the slaves in `top` always return OKAY).
- Byte Count counts whole DWs (First / Last DW BE are not subtracted).

### 2.1.4.3 Completer ID

Captured from the first TLP after `link_up`: bus = requester bus + 1,
device and function 0. Re-captured after a link down.

## 2.1.5 Host memory access

### 2.1.5.1 Reads (AR -> MRd -> CplD -> R)

- One AR is one MRd of `aruser` QWs (Length = 2 x QWs DW, First / Last BE
  `F` / `F`), tag counting up by one per MRd.
- 3DW header below 4 GB, 4DW above.
- CplDs may arrive split at any RCB-legal point and in several segment
  beats; R beats leave in order once all QWs of a beat have arrived.
- One read outstanding; the next AR is accepted after the last R beat.

### 2.1.5.2 Writes (AW + W -> MWr -> B)

- One AW and its W beats are one MWr. The payload runs from the first DW
  with an enabled byte to the last; First / Last DW BE come from the
  strobes of the first and last QW (contiguous by construction).
- 3DW header below 4 GB, 4DW above; up to 128 DW (4 TX beats).
- B is returned once the last TX beat has been handed to the adapter
  (posted: no completion from the host).

## 2.1.6 MSI-X

`msix_table` (BAR0 `0x8000`), per PCIe 6.0 6.8.2, 4 vectors.

| Offset from `0x8000` | Content |
|----------------------|---------|
| `0x000 + 16n` | DW0 Message Address, DW1 Message Upper Address |
| `0x008 + 16n` | DW2 Message Data, DW3 Vector Control (bit 0 = mask) |
| `0x800` | PBA: bit n = vector n pending (read-only) |

- Reset: every vector masked, address and data 0.
- Vector 0 = DMA done (when the DMA `ctrl.irq_en` is set); 1-3 unused.
- A request on a masked or unprogrammed (address 0) vector sets its
  pending bit; the message is sent when the vector becomes sendable.
  Requests while pending coalesce into one message.
- Message: 1-DW MWr, First BE `F`, Last BE `0`, 3DW header below 4 GB,
  4DW above.
- Ordering: the message is a posted TLP behind earlier posted TLPs, so
  C2H data is in host memory when the interrupt arrives.
- Check on hardware with `lspci -vv`: `Vector table: BAR=0
  offset=00008000`, `PBA: BAR=0 offset=00008800` (`dma_test` refuses to
  enable MSI-X otherwise).

## 2.1.7 TX credits

Each TLP needs one header credit and ceil(payload / 16 B) data credits of
its type: P (MWr, MSI-X), NP (MRd), CPL (CplD).

- A source is only chosen when its type has the credits; a P TLP waiting
  for credits does not block an MRd.
- Until the IP has finished TX credit init for a type, its TLPs are
  allowed and counted (else BAR read completions could block for good).
- Init raised again after it finished restarts that type (re-init).
- RX: the bridge advertises infinite credits and flow-controls with
  `rx_st_ready`; `rx_seg_fifo` takes the 27-cycle readyLatency.

Status, read through the DMA engine's registers:

| Register | Bits | Content |
|----------|------|---------|
| `0x40` | per type t (P = 0, NP = 1, CPL = 2) at `[t*20 +: 20]` | {init done hdr, init done data, infinite hdr, infinite data, header credits (6 bits, saturated), data credits (10 bits, saturated)} |
| `0x48` | `[15:0]` | TLPs sent before TX credit init finished |

Hardware (0x21 and later): the root port grants finite P and NP credits
and infinite CPL credits (`dma_test credits`).

## 2.1.8 Arbitration and ordering

- Priority in the TX arbiter: BAR request, host MRd, host MWr, MSI-X.
- After a BAR request is served while DMA TLPs are waiting, the next slot
  goes to DMA (`rx_st_ready` is held low for that cycle), so back-to-back
  BAR polling cannot starve DMA.
- One TLP at a time leaves the bridge, in the order chosen; the IP keeps
  that order for posted TLPs, which gives data -> record -> MSI-X.

## 2.1.9 Performance

| Item | Value |
|------|-------|
| BAR read, 8 B, round trip | about 0.8 us host wall clock ([9](../9-performance.md)) |
| Host read (512 B MRd) completion latency | about 0.8 us: the H2C limit with one read outstanding |
| TX | one TLP of up to 512 B per 1-4 core cycles |
