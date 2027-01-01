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
  exact length and byte enables; up to `MAX_RD` reads in flight, read
  data returned in request order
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
| More than `MAX_RD` host MRd outstanding; more than two AWs ahead of the MWr being filled | further ARs / AWs wait (`arready` / `awready` low); MWrs leave one at a time, in AW order |
| Out-of-order read data (AXI IDs) | R beats return in request order; `rid` is constant |
| Unsupported Request / Completer Abort for unmapped BAR addresses | reads return 0 with Successful Completion, writes are dropped |
| MSI-X Enable / Function Mask in config space | not observed (the IP's config output is not enabled); per-vector masks work |

## 2.1.2 Parameters

| Parameter | Default | Meaning |
|-----------|---------|---------|
| `AXI_ADDR_W` | 32 | BAR slave port address width |
| `AXI_DATA_W` | 64 | BAR slave port data width |
| `M_DATA_W` | 64 (`top`: `DMA_DATA_W`, 512) | host master port data width, 64..1024 |
| `MAX_RD` | 1 (`top`: `DMA_MAX_RD`) | host reads in flight, power of 2 from 1 to 64; shown in CAPS (2.1.7) |

R-Tile IP settings that must match ([2.3](tlp-rules.md)): MPS 512 B,
MSI-X table size 4 (encoded 3), table at BAR0 QW offset 4096 (`0x8000`),
PBA at 4352 (`0x8800`).

## 2.1.3 Interfaces

### 2.1.3.1 R-Tile side

| Group | Signals | Notes |
|-------|---------|-------|
| RX | `rx_st_hdr[127:0]`, `rx_st_data[255:0]`, `sop`, `eop`, `hvalid`, `dvalid`, `bar[2:0]`, `rx_st_req`, `rx_st_ready` | one segment beat per cycle out of `rx_seg_fifo`; a TLP longer than one segment is a header beat followed by data-only beats; `rx_st_req`: the beat is a header other than a CplD with data (v8) |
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

`tx_crdt_status[127:0]`: credit state, shown by `pcie_status` at BAR0
`0xA000` ([2.1.7](#217-tx-credits)).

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
  Byte Count = enabled bytes still owed including this CplD (4096 encodes
  as 0), Lower Address = its first byte (bits 6:0); in the first CplD
  bits 1:0 point at the first enabled byte. Bytes disabled by the First /
  Last DW BE are not counted (PCIe 6.0 2.3.1.1, Tables 2-39 / 2-40; a
  1-DW read with BE `0000` counts 1 byte). Up to 0x65 whole DWs were
  reported.
- Tag, TC and Attr: every CplD returns the request's full **10-bit tag**
  (T9 in DW0 bit 23, T8 in bit 19, bits 7:0 in DW2), its Traffic Class
  and its Attr bits (PCIe 6.0 2.2.6.2, 2.2.9). The R-Tile advertises
  10-Bit Tag Completer Supported, so a host whose root port has 10-Bit Tag
  Requester enabled may use tags 256-1023. Up to build 0x63 only tag bits
  7:0 were returned and TC / Attr were 0; such a host could not match the
  completion (dut19, 8.6.1).
- Status: Successful Completion, or Unsupported Request if the slave
  returned a non-OKAY `rresp` (the slaves in `top` always return OKAY).

### 2.1.4.3 Completer ID

Captured from the first TLP after `link_up`: bus = requester bus + 1,
device and function 0. Re-captured after a link down.

## 2.1.5 Host memory access

### 2.1.5.1 Reads (AR -> MRd -> CplD -> R)

- One AR is one MRd of `aruser` QWs (Length = 2 x QWs DW, First / Last BE
  `F` / `F`). The tag is the read slot (0 .. `MAX_RD` - 1); a tag is
  reused only after the last R beat of its read.
- 3DW header below 4 GB, 4DW above.
- Up to `MAX_RD` reads in flight; the next AR waits (`arready` low) while
  all slots are taken.
- CplDs may arrive split at any RCB-legal point, in several segment beats,
  and interleaved between tags (one tag's CplDs stay in address order,
  PCIe 6.0 2.3.1.1).
- R beats leave in request order: a beat leaves once all its QWs have
  arrived and all beats of earlier reads have left.

### 2.1.5.2 Writes (AW + W -> MWr -> B)

- One AW and its W beats are one MWr. The payload runs from the first DW
  with an enabled byte to the last; First / Last DW BE come from the
  strobes of the first and last QW (contiguous by construction).
- 3DW header below 4 GB, 4DW above; up to 128 DW (4 TX beats).
- B is returned once the last TX beat has been handed to the adapter
  (posted: no completion from the host).
- Writes in the bridge (v8): one being sent, one being filled, and up to
  two more AWs taken ahead; the next write's W beats are taken once the
  previous write has moved to the TX buffer, while it is sent.
  W beats must follow their AW (a W beat before its AW is registered is
  not taken). B responses come in AW order.

## 2.1.6 MSI-X

`msix_table` (BAR0 `0x8000`), per PCIe 6.0 6.8.2, 4 vectors.

<!-- regs:msix -->
<!-- Generated by regs/gen_regs.py from regs/bar0.rdl. Do not edit. -->

| Offset | Register | Access | Reset | Fields |
|--------|----------|--------|-------|--------|
| `0x000 + 0x10 n` (n < 4) | `vector.addr` | RW | 0x0 | [63:0] `addr`: DW0 Message Address, DW1 Message Upper Address |
| `0x008 + 0x10 n` (n < 4) | `vector.ctrl` | RW | 0x100000000 | [31:0] `data`: DW2 Message Data; [32] `mask`: DW3 Vector Control bit 0: mask (reset: masked) |
| `0x800` | `pba` | RO | 0x0 | [3:0] `pending`: bit n = vector n pending |

<!-- /regs:msix -->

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

Status registers: the PCIe status page (`rtl/pcie_status.sv`, BAR0
`0xA000-0xAFFF`, read-only; writes are ignored, other offsets read 0).
Up to build 0x3E the same registers were DMA engine offsets `0x40` /
`0x48`.

<!-- regs:pstat -->
<!-- Generated by regs/gen_regs.py from regs/bar0.rdl. Do not edit. -->

| Offset | Register | Access | Reset | Fields |
|--------|----------|--------|-------|--------|
| `0x000` | `TX_CRDT` | RO | 0x0 | [59:0] `v`: per type t (P 0, NP 1, CPL 2) at [t*20 +: 20]: {init done hdr, init done data, infinite hdr, infinite data, header credits (6), data credits (10)} |
| `0x008` | `TX_EARLY` | RO | 0x0 | [15:0] `count`: TLPs sent before TX credit init finished |
| `0x010` | `CAPS` | RO | 0x0 | [6:0] `max_rd`: MAX_RD: host reads the bridge keeps in flight (build parameter) |
| `0x018` | `RD_SLOTS` | RO | 0x0 | [0] `arready`; [1] `mrd_pending`; [2] `cpl_active`; [4:3] `rq_cnt`; [6:5] `head_fresh`; [7] `head_sent`; [14:8] `need`: QWs the head beat needs; [22:16] `head_qws`: head slot QWs; [30:24] `head_done`: head slot QWs written; [39:32] `rk`: head beat; [47:40] `ret_ptr`; [55:48] `send_ptr`; [63:56] `alloc_ptr` |
| `0x020` | `RD_SENT` | RO | 0x0 | [63:0] `sent`: s_sent: slots whose MRd is out |
| `0x028` | `RD_CPL` | RO | 0x0 | [15:0] `nodata`: completions without data; [31:16] `dropped`: CplD headers dropped (tag not in flight); [63:32] `cpld`: CplD headers taken |
| `0x030` | `RD_MRD` | RO | 0x0 | [0] `rx_ovf`: rx_seg_fifo overflow (sticky); [31:16] `badst`: completions with status other than SC; [63:32] `mrd`: MRds sent |
| `0x038` | `H2C_DBG` | RO | 0x0 | [18:9] `handshakes`: host AR / R and local AW / W / B valid / ready; [26:19] `wbeat`: W beat; [34:27] `rbeat`: R beat; [41:35] `cf_rp`: chunk FIFO read pointer; [48:42] `cf_wp`: chunk FIFO write pointer; [55:49] `inflight`: reads in flight; [59:56] `state`: write side state; [63:60] `istate`: read issuer state |

<!-- /regs:pstat -->

The debug words (0x4A and later) are for a hang: `dma_test` prints them on
an H2C timeout before it closes the device (the next open resets the
design), and `dma_test <dev> rddbg` prints them at any time.

`dma_test <dev> credits` decodes 0xA000-0xA010.

Hardware (0x21 and later): the root port grants finite P and NP credits
and infinite CPL credits (`dma_test credits`).

## 2.1.8 Arbitration and ordering

- Priority in the TX arbiter: BAR request, host MRd, host MWr, MSI-X.
- After a BAR request is served while DMA TLPs are waiting, the next slot
  goes to DMA (`rx_st_ready` is held low for that cycle), so back-to-back
  BAR polling cannot starve DMA.
- While the TX side sends a TLP, requests (`rx_st_req`) wait in
  `rx_seg_fifo`; CplD and data beats are taken in every state (v8; up to
  0x5D they waited too).
- One TLP at a time leaves the bridge, in the order chosen; the IP keeps
  that order for posted TLPs, which gives data -> record -> MSI-X.

## 2.1.9 Performance

| Item | Value |
|------|-------|
| BAR read, 8 B, round trip | about 0.8 us host wall clock ([9](../9-performance.md)) |
| Host read (512 B MRd) completion latency | about 0.8 us: the H2C limit with one read in flight (`MAX_RD` = 1, about 630 MB/s); 32 reads in flight: 10062 MB/s at 16 MB (0x4D); v8 streaming: 13210 / 14018 MB/s with 32 / 64 reads (0x58 / 0x57) |
| RX | one 256-bit segment per cycle (16 GB/s): H2C 15941 MB/s at 4 GB - 1 with 64 reads (0x5F). Up to 0x5D CplD beats were taken only while TX idled: about 2 cycles per MRd sent, the H2C limit at 64 reads (14.1 GB/s, [9.4.14](../9-performance.md#9414-design-v8-h2c-streaming-builds-0x51-0x58)) |
| TX | one TLP of up to 512 B per 1-4 core cycles |
| Host writes (C2H) | MWr fill and TX buffer plus a 2-entry AW queue (v8); C2H from DDR4 11732 MB/s at 16 MB (0x5B), 15937 MB/s (0x5F), 19101 MB/s at 4 GB - 1 (0x63, the DDR4 read rate) |
