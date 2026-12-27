# 2.2 PCIe Bridge: Micro-architecture

How the bridge is built. External behavior is in the
[specification](spec.md) ("spec 2.1.x" below).

## 2.2.1 Structure

| Module | File | Clock | Role |
|--------|------|-------|------|
| `rx_seg_fifo` | `rtl/rx_seg_fifo.sv` | core | R-Tile RX: accept up to 4 segments per cycle, hand out one per cycle |
| `pcie_axi_bridge` | `rtl/pcie_axi_bridge.sv` | core | RX decode, BAR path, host MRd / MWr buffers, TX arbiter |
| `rtile_crdt` | `rtl/rtile_crdt.sv` | core | RX credit init (infinite), TX credit counts |
| `tx_rl_adapter` | `rtl/tx_rl_adapter.sv` | core | store-and-forward TX FIFO, readyLatency 3, segment mapping |
| `msix_table` | `rtl/msix_table.sv` | core | table, PBA, pending / coalescing, message source |

`rx_seg_fifo` and `tx_rl_adapter` are instantiated in
`fpga/axi_bridge_hw.sv` (they adapt the IP's 4-segment interface); the
rest is in `top`. In simulation the R-Tile model (`tb/rtile_model.h`)
drives the core side of both adapters' unit tests and `top`.

## 2.2.2 RX path

### 2.2.2.1 `rx_seg_fifo`

The R-Tile RX interface has 4 segments and readyLatency 27: it may present
up to 4 TLPs per cycle and keeps presenting for 27 cycles after
`rx_st_ready` drops, so the sink must accept everything.

```mermaid
flowchart LR
    IN["RX segments st0..st3"] --> S0[stage0 regs]
    S0 --> PK[pack into 4 lanes]
    PK --> LF["lane FIFOs (M20K)"]
    LF -->|read in order| OR[out reg]
    OR -->|"one segment per cycle (out_ready)"| CORE[pcie_axi_bridge]
```

- Every valid segment (`hvalid` or `dvalid`) is packed into the next free
  lane FIFO, in segment order st0..st3.
- Output: one segment per cycle in order. A TLP spanning segments comes
  out as a header beat (`hvalid`, `sop`) and data-only beats up to `eop`.
- `rx_ready` from occupancy, leaving room for 27 cycles x 4 segments plus
  pipeline margin.

### 2.2.2.2 Decode

The header beat is decoded combinationally (`rx_is_mrd`, `rx_is_mwr`,
`rx_is_cpld`, address, length, tag, byte enables). BAR MRd / MWr are
consumed by the TX state machine in `TX_IDLE` (so the bridge takes a new
BAR request only when idle: `rx_st_ready = (tx_state == TX_IDLE) &&
!dma_block_r`). CplDs go to the host read path.

## 2.2.3 BAR path

The BAR path is part of the TX state machine (one BAR request at a time):

```mermaid
stateDiagram-v2
    [*] --> TX_IDLE
    TX_IDLE --> TX_BAR_WR_ADDR: BAR MWr
    TX_BAR_WR_ADDR --> TX_BAR_WR_RESP: AW and W accepted
    TX_BAR_WR_RESP --> TX_IDLE: B
    TX_IDLE --> TX_BAR_RD_ADDR: BAR MRd
    TX_BAR_RD_ADDR --> TX_BAR_RD_DATA: AR accepted
    TX_BAR_RD_DATA --> TX_BAR_RD_ADDR: next QW
    TX_BAR_RD_DATA --> TX_BAR_CPL: end of 64 B block or of the request
    TX_BAR_CPL --> TX_SEND_CPL: CPL credits
    TX_SEND_CPL --> TX_BAR_RD_ADDR: more bytes
    TX_SEND_CPL --> TX_IDLE: done
```

| State | Action |
|-------|--------|
| `TX_BAR_WR_ADDR` | AW + W (one beat, strobes from the BEs) until both accepted |
| `TX_BAR_WR_RESP` | wait for B |
| `TX_BAR_RD_ADDR` | AR for the next QW |
| `TX_BAR_RD_DATA` | R into `bar_cpl_buffer` (512 bits, 16 DW); CplD when the QW ends a 64 B block or the request |
| `TX_BAR_CPL` | wait for CPL credits; build the CplD header (Length, Byte Count, Lower Address) |
| `TX_SEND_CPL` | hand the beat to the adapter; update bytes left and Lower Address |

A BAR read costs one AXI round trip per QW; it is a debug and control
path, not a data path.

## 2.2.4 Host read path (MRd)

### 2.2.4.1 Request

The AR handshake is registered (`ar_*_r`) and loads the request:
`host_mrd_qws` (from `aruser`, or full beats), the start lane `off`, a new
tag, `host_mrd_pending`. The arbiter sends the MRd (`TX_HOST_MRD`); the
request becomes `inflight` until the last R beat.

### 2.2.4.2 Read buffer

`host_mrd_buf`: up to 64 QWs kept in **host-lane order**: entry q =
request QW + `off`, so R beat k is row k (entries `k*MQ .. k*MQ+MQ-1`),
`MAXB / MQ + 1` rows. The R side then needs no lane rotation.

### 2.2.4.3 CplD write stage

A CplD beat carries up to 4 QWs (256 bits). Stage 1 (decode cycle)
allocates entries (`host_mrd_buf_wr_ptr`, `host_mrd_q`) and computes the
QW count; stage 2 writes the buffer:

- `MQ >= 4`: each bank takes at most one QW of a beat; its source lane,
  row and valid bit (`cplw_bsel`, `cplw_brow`, `cplw_bv`) are computed in
  stage 1, so stage 2 is one 4:1 select per bank.
- `MQ < 4`: a per-entry write mask (`cplw_we`) and lane select.

QWs per CplD: Length / 2 on the header beat (`cplf_*`), then the rest on
continuation beats (`cpl_cleft`, `cpl_cbeat`), both computed in parallel;
the tag compare only selects (timing). CplDs may be split at any RCB
multiple and arrive in address order, so a running pointer is enough.

### 2.2.4.4 R beats

A beat leaves when `host_mrd_buf_wr_done` (QWs written) reaches the QWs
the beat needs (`host_mrd_need`, from registered values). `m_axi_rdata`
is loaded from the row in the same condition, without reset.

## 2.2.5 Host write path (MWr)

- AW and W handshakes are registered (`aw_*_r`, `w_*_r`).
- W beats are scattered into `host_mwr_buf` (64 QWs, 512 B) with a fixed
  lane per entry; the first and last QW strobes are kept.
- When the last beat is in, `host_mwr_pending` asks the arbiter.
- `TX_HOST_MWR` builds the MWr: length from the first to the last DW with
  an enabled byte (`mwr_len_dw`), First / Last DW BE from the kept strobes,
  payload shifted down one DW when the first DW is empty (`mwr_pay`).
- 1..4 TX beats; the buffer is released and B returned after the last.

## 2.2.6 TX arbiter

### 2.2.6.1 Sources and priority

In `TX_IDLE`: BAR request (RX), host MRd (`mrd_go`), host MWr (`mwr_go`),
MSI-X (`msix_go`). `*_go` = request pending and its credit check passed.

### 2.2.6.2 Fairness (`dma_turn`)

When a BAR request is taken while DMA work is pending, `dma_turn` is set;
the registered `dma_block_r` holds `rx_st_ready` low for one `TX_IDLE`
cycle and that slot goes to DMA. Registered so that `rx_st_ready` and the
`TX_IDLE` decision use only flops; both see the same stale value, so an
RX beat is never accepted and then dropped.

### 2.2.6.3 Credit gating

- Checks are registered (`mrd_ok_r`, `mwr_ok_r`, `msix_ok_r`,
  `cpl_ok_r`) from a worst-case need of stable values (MWr: ceil(beats /
  2) data credits with all DWs enabled; CplD: 4, the 64 B maximum).
- The exact need is consumed on `tx_use_d` when the TLP is handed to the
  adapter.
- `crd_settle`: no new source in the two cycles after a `tx_use`, until
  the counters have taken it.
- Build 0x1E failed setup by 0.576 ns with the combinational check
  (MWr geometry -> credits -> source select -> `rx_st_ready` -> read
  buffer enables); the registered form closed timing on 0x21.

### 2.2.6.4 TX beats

`tx_hdr_r` / `tx_data_r` (one 1024-bit beat) are presented in `TX_SEND`
until `tx_st_ready`; a multi-beat MWr continues with the next 1024 bits of
`mwr_pay` (`tx_beat`, `tx_nbeats`).

## 2.2.7 `tx_rl_adapter`

```mermaid
flowchart LR
    CORE["pcie_axi_bridge<br/>valid / ready"] -->|one 1024-bit beat| F["8-beat FIFO<br/>store and forward"]
    F -->|"st0..st3, readyLatency 3"| IP[R-Tile TX]
```

- Store and forward: a TLP starts on the link only when all its beats are
  in the FIFO (8 beats = two 512 B TLPs), so valid drops between SOP and
  EOP only when readyLatency forbids a beat (UG-20316 4.3.1.4.1 allows
  that).
- A beat is presented in cycle k only if `tx_st_ready` was high in k - 3.
- `core_ready` is a register (`not_full`, updated with the count); the
  free slot at the write pointer is written every cycle there is one, so
  the 1157-bit write enable is one flop (build 0x3D: count -> FIFO memory
  failed by 0.010 ns).
- Segment mapping: header, SOP and `hvalid` on st0 of the first beat;
  `dvalid` per segment and EOP on the segment holding the last DW, from
  the header's Length. Every TLP starts on st0.

Rejected: building the whole TLP in one 4096-bit transfer (width), and
streaming beats as AXI data arrives (valid would drop while the IP is
ready).

## 2.2.8 `rtile_crdt`

- **RX** (design -> IP), per type: assert init, wait for the ack,
  advertise 0 (= infinite) with packed counts, drop init. Flow control is
  `rx_st_ready`. History: an earlier version sent unpacked counts without
  the ack; the IP saw a finite grant of about 96 and the 97th host read
  after a reset never completed (build 0x18).
- **TX** (IP -> design), per type: ack init, add the packed counts of each
  update (header 2 bits, data 4 bits per type), one update of 0 during
  init = infinite, later updates return credits. Outputs `tx_h_ok`,
  `tx_d_inf`, `tx_d_avail`; `tx_use` / `tx_use_type` / `tx_use_d`
  consume. `tx_status` feeds DMA registers `0x40` / `0x48`.

## 2.2.9 `msix_table`

- Table in registers (4 x 4 DW), PBA bits, DW-granular writes.
- `irq_req` from the DMA engine sets the vector's pending bit.
- A pending, unmasked vector with a non-zero address is presented on
  `msix_valid` with stable address and data until `msix_ready`; the
  lowest vector first; the pending bit clears on the handshake.

## 2.2.10 Timing decisions

| Decision | Reason (build) |
|----------|----------------|
| AR / AW / W handshakes registered before use | 500 MHz, wide buses |
| Credit checks registered, worst-case need | 0x1E -0.576 ns |
| `rx_st_ready` from registers only (`dma_block_r`) | 0x25 path groups |
| Read buffer in host-lane order, CplD write stage with per-bank select computed a cycle ahead | 0x2A routing congestion at 512 bits |
| CplD stage data / pointer / mask loaded every cycle, only `cplw_valid` qualified | 0x28 -0.071 ns |
| Wide data registers without reset | 0x23 recovery -0.072 ns |
| TX adapter `not_full` register, free slot written every cycle | 0x3D -0.010 ns |

Full history: [A. Build History](../appendix/a-build-history.md).

## 2.2.11 Verification

| Feature | Test |
|---------|------|
| BAR writes / reads, 1-DW at +4, multi-DW, odd length | `tb_rtile` 1, 2, 6, 9, 14 |
| CplD RCB split, Length / Byte Count / Lower Address | `tb_rtile` 7, 8, 15 |
| Address decode | `tb_rtile` 18 |
| Host MRd with random / whole completions | `tb_rtile` 26, co-sim `-cplsplit 0/1/2` |
| MWr byte enables, 512 B TLPs, 4 KB | `tb_rtile` 23, 24, 28 |
| TX backpressure inside multi-beat TLPs | `tb_rtile` 29, co-sim `-txbp` |
| Finite TX credits, re-init | `tb_rtile` 30, `run_crdt.sh` (13) |
| RX segments: starts on any segment, wrap, 3 SOPs per cycle | `run_rx_fifo.sh` (6), `run_rtile_model.sh` (44) |
| MSI-X table, mask, PBA, coalescing | `run_msix_table.sh` (9), `tb_rtile` 10, 16, 17 |
| Every TLP against the PCIe and R-Tile rules | checker in `tb/rtile_model.h` (all tests, co-sim) |
