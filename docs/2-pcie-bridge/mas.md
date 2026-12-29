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
| `pcie_status` | `rtl/pcie_status.sv` | core | read-only status page (TX credits) at BAR0 `0xA000` |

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
    LF -->|read in order| OR["out register<br/>+ skid register"]
    OR -->|"one segment per cycle (out_ready)"| CORE[pcie_axi_bridge]
```

- Every valid segment (`hvalid` or `dvalid`) is packed into the next free
  lane FIFO, in segment order st0..st3.
- Output: one segment per cycle in order: up to 2 lane reads in flight
  into the out register and a skid register (the core reads the out
  register directly; a 2-entry queue became an MLAB and failed timing on
  0x4B). A TLP spanning segments comes out as a
  header beat (`hvalid`, `sop`) and data-only beats up to `eop`. Up to
  build 0x4A one read was in flight, one segment every 2 cycles (8 GB/s).
- Lane FIFOs 256 entries deep (1024 segments); `rx_ready` drops at half
  full, so 128 cycles x 4 segments may still arrive after it. 0x4A (64
  entries, ready down at 124 of 256) overflowed with 32 host reads in
  flight and lost CplDs; a lane is 10 M20Ks up to 512 entries, so the
  depth costs no M20K.
- `overflow` (sticky) is visible in the debug registers (spec 2.1.7).
- `out_req` (v8): the output beat is a header other than a CplD with
  data. Decoded per segment from the stage 0 registers and stored in the
  entry (392 bits), so it is a register at the output.

### 2.2.2.2 Decode

The header beat is decoded combinationally (`rx_is_mrd`, `rx_is_mwr`,
`rx_is_cpld`, address, length, tag, byte enables). BAR MRd / MWr are
consumed by the TX state machine in `TX_IDLE`; CplDs go to the host read
path, which does not need the TX machine:

```systemverilog
rx_st_ready = ((tx_state == TX_IDLE) && !dma_block_r) || !rx_st_req;
```

`rx_st_req` is `out_req` of `rx_seg_fifo` (a register), so `rx_st_ready`
stays a function of registers. A request waits in the FIFO until TX
idles; CplD and data-only beats are taken in every state. Data-only beats
of a request TLP (a BAR MWr longer than one segment) are taken and
ignored, as before. Up to 0x5D every beat waited for `TX_IDLE`: each MRd
sent stopped the CplD stream for about 2 cycles of 18 per 512 B (H2C 14.1
GB/s). Simulation, 4 KB H2C at 512 bits (`tb_rtile` test 34): 167 -> 153
cycles, the RX path's minimum being 128.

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
| `TX_BAR_WR_RESP` | wait for B; `bready` drops on `bvalid`, the state moves on the registered handshake `bar_b_done` (timing, 0x52) |
| `TX_BAR_RD_ADDR` | AR for the next QW |
| `TX_BAR_RD_DATA` | R into `bar_cpl_buffer` (512 bits, 16 DW); CplD when the QW ends a 64 B block or the request |
| `TX_BAR_CPL` | wait for CPL credits; build the CplD header (Length, Byte Count, Lower Address) |
| `TX_SEND_CPL` | hand the beat to the adapter; update bytes left and Lower Address |

A BAR read costs one AXI round trip per QW; it is a debug and control
path, not a data path.

## 2.2.4 Host read path (MRd)

```mermaid
flowchart LR
    AR["AR (registered)"] -->|"slot alloc_ptr"| SL["slot state<br/>addr, QWs, lane, beats"]
    SL -->|"slot send_ptr"| TX["TX_HOST_MRD<br/>tag = slot"]
    CPL["CplD beat"] --> R0["stage R<br/>beat registered"]
    R0 -->|"tag -> slot"| A["stage A<br/>slot, entry"]
    A --> B["stage B<br/>bank lane, row"]
    B --> C["stage C<br/>RAM write, s_done"]
    C --> RB["read buffer<br/>NB banks"]
    RB -->|"slot ret_ptr"| RQ["R out + skid<br/>registers"]
    RQ --> R["AXI R"]
```

### 2.2.4.1 Slots and request

`MAX_RD` slots form a ring with three pointers:

- `alloc_ptr`: the registered AR handshake (`ar_*_r`) loads the slot's
  address, QWs (from `aruser`, or full beats), start lane `s_off` and beat
  count; `s_next` is set to the start lane, `s_done` cleared.
- `send_ptr`: `host_mrd_pending` while it trails `alloc_ptr` (a register
  holding the exact next state); the arbiter sends the MRd of slot
  `send_ptr` (`TX_HOST_MRD`) with tag = slot number, and `s_sent` marks
  the slot as expecting CplDs. Address and QWs of that slot are copied
  into registers every cycle; they are current before `TX_HOST_MRD` can
  run again (timing, 0x44).
- `ret_ptr`: R beats leave from this slot; after its last beat the slot
  is free.

`arready` is registered: low when the slots in use, plus the handshake of
this cycle and the one being registered, would reach `MAX_RD`.

### 2.2.4.2 Read buffer

`rbuf`: NB = max(MQ, 4) banks of 64-bit QWs (block RAM), depth `MAX_RD` x
NRS rows, NRS = ceil((64 + MQ) / NB). Entries are in **host-lane order**:
entry q of a slot = request QW + `s_off` is bank q mod NB, row q / NB, at
address {slot, row}. NB >= 4 puts the up to 4 QWs of a CplD beat in
different banks; NB >= MQ does the same for the MQ QWs of an R beat, so
the R side needs no lane rotation.

### 2.2.4.3 CplD write pipeline

A CplD beat carries up to 4 QWs (256 bits) and counts only when taken
(`rx_st_ready`; since v8 CplD beats are taken in every TX state, 2.2.2.2).

- Stage R: every taken beat that may belong to a CplD is registered (tag
  as one-hot `cr_oh`, EOP, data, and the QW counts from Length: header
  beat, next beat, rest, total), so the slot lookup starts from a register
  (timing, build 0x43 with 32 slots).
- Stage A: the one-hot tag selects the slot (`rx_tag_ok`: tag < `MAX_RD`
  and `s_sent`) with an AND-OR mux. The entry of the beat's first QW is
  `s_next` of the slot on the header beat (lane offset + QWs of earlier
  CplDs), `cpl_qb` + `cpl_qn` (last beat's entry and QWs, added on use)
  on continuation beats. On the header beat `s_next` moves to the end of
  the whole CplD, so the next CplD of the same tag starts after it. Each
  slot adds to its own `s_next`, enabled by its `cr_oh` and `s_sent` bits:
  no slot mux, decode or `MAX_RD`-wide OR in the write path (timing, 0x44
  and 0x52 with 64 slots).
- Stage B: per bank the source lane, row and enable (`cplw_bsel`,
  `cplw_brow`, `cplw_bv`), and the slot one-hot `cplw_oh`.
- Stage C: the RAM write; `s_done` (QWs written) advances in the same
  cycle, each slot adding to its own count (`cplw_oh`; 0x52 failed on the
  read-add-write through a 64-way mux).

QWs per CplD: Length / 2 on the header beat (`cr_f*`, computed in stage
R), then the rest on continuation beats (`cpl_cleft`, `cpl_cbeat`); the
tag only selects (timing). CplDs of different tags may interleave;
those of one tag arrive in address order, so a running count per slot is
enough.

### 2.2.4.4 R beats

Beat `rk` of slot `ret_ptr` is fetched from the RAM once `s_done` reaches
the QWs it needs (`r_need_r`) and the 3-entry R queue has room (counting
the fetch whose data arrives this cycle). The head slot's `s_sent`,
`s_done`, QWs, lane and last beat are copied into registers (`h_*`) every
cycle and `r_need_r` is registered for the next beat, so the fetch
decision uses no slot mux (timing, build 0x40). After the head moves,
`h_fresh` blocks the fetch for 2 cycles until the copies and `r_need_r`
belong to the new head; a copy one cycle old is safe because `s_done` only
grows while a slot is the head. The RAM output goes one cycle later into
the R queue, a 3-entry shift register (`rq_d`, `rq_l`); `m_axi_rdata` /
`rlast` come straight from its head and `rvalid` from a flop (`rq_v`).
The room check uses registers only (queued + arriving < 3), so the DMA
engine's `rready` does not reach the fetch decision; with 3 entries one
beat per cycle still leaves. History: 0x52 replaced a 2-entry queue with
a read mux (into the DMA W queue, -0.054 ns) by output + skid registers
and counted the same cycle's pop; 0x5E failed by 0.012 ns on that pop
(`rvalid && rready` -> fetch -> `ret_ptr`). `rid` is constant: the order
of R beats is the order of ARs.

- **R rate:** the fetch counts the beat popped in the same cycle as free
  room, so one beat leaves per cycle once its data is in (v8). Up to v7 it
  did not, and beats left every other cycle (64 B per 2 cycles, 16 GB/s at
  512 bits). In the waveform below the CplDs set the pace: a 64 B R beat
  needs two 32 B CplD beats from the RX path.

![Bridge: CplD beats to AXI R beats](../wave/bridge_cpld_r.svg)

## 2.2.5 Host write path (MWr)

- AW and W handshakes are registered (`aw_*_r`, `w_*_r`).
- W beats are scattered into the **fill buffer** `f_buf` (64 QWs, 512 B)
  with a fixed lane per entry; the first and last QW strobes are kept.
- When the last beat is in (`mwr_fill_done`), `f_full` is set. Once the
  **TX buffer** (`host_mwr_buf`) is free, the fill buffer, address, QWs and
  strobes are copied into it in one cycle (`mwr_copy`), `wready` returns
  and the next write fills while TX sends this one (v8; up to v7 the next
  AW waited for this write's B). `host_mwr_pending` rises 2 cycles after
  the copy, when `mwr_ok_r` (registered from the new QW count) belongs to
  the new write.
- **AW queue** (v8, from 0x62): AWs are taken ahead into a 2-entry queue of
  their geometry (address, QWs, first lane, last beat and lane), with
  `awready` while it has room. The fill buffer loads the next write's
  geometry in the cycle it is copied out (`mwr_copy`), or as soon as an AW
  arrives when it is free (directly from the registered AW when the queue
  is empty), so the next write's W beats follow without waiting for their
  AW to be registered. Up to 0x61 the next AW was taken only after the
  copy: about 14 cycles per 512 B, C2H 16.4 GB/s on 0x5F; simulation
  (test 35) showed the engine's AW stalled 76 % of the time.
- `TX_HOST_MWR` builds the MWr from the TX buffer: length from the first
  to the last DW with an enabled byte (`mwr_len_dw`), First / Last DW BE
  from the kept strobes, payload shifted down one DW when the first DW is
  empty (`mwr_pay`).
- 1..4 TX beats; the TX buffer is released after the last one and a B is
  owed (`b_pend`, up to 2); `bvalid` while one is owed, in order.
- A W beat counts only after its AW is registered (`host_mwr_aw_rcvd`):
  the master sends W after AW (the DMA engine pushes its descriptor with
  the AW handshake).

## 2.2.6 TX arbiter

### 2.2.6.1 Sources and priority

In `TX_IDLE`: BAR request (RX), host MRd (`mrd_go`), host MWr (`mwr_go`),
MSI-X (`msix_go`). `*_go` = request pending and its credit check passed.

### 2.2.6.2 Fairness (`dma_turn`)

When a BAR request is taken while DMA work is pending, `dma_turn` is set;
the registered `dma_block_r` holds `rx_st_ready` low for one `TX_IDLE`
cycle and that slot goes to DMA. Registered so that `rx_st_ready` and the
`TX_IDLE` decision use only flops; both see the same stale value, so an
RX beat is never accepted and then dropped. While `dma_block_r` is set,
`TX_IDLE` acts on no request (it is not taken; CplD beats still flow): it sends the DMA TLP, or
idles if the DMA work is no longer sendable (credits). Up to build 0x50 it
fell through to the BAR branches then, and the beat would have run twice.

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
  consume. `tx_status` goes to `pcie_status` (BAR0 `0xA000`).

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
| `rx_st_ready` from registers only (`dma_block_r`, `rx_st_req` from `rx_seg_fifo`) | 0x25 path groups |
| Read buffer in host-lane order, CplD write stage with per-bank select computed a cycle ahead | 0x2A routing congestion at 512 bits |
| CplD stage data / pointer / mask loaded every cycle, only `cplw_valid` qualified | 0x28 -0.071 ns |
| Wide data registers without reset | 0x23 recovery -0.072 ns |
| TX adapter `not_full` register, free slot written every cycle | 0x3D -0.010 ns |
| R fetch from head-slot copies, `r_need` registered; R queue in registers | 0x40 -0.342 ns, 0x3F -0.080 ns |
| Per-slot `s_next` / `s_done` adds (one-hot enables), `cpl_q` add on use, R output + skid registers, BAR B handshake registered | 0x52 (64 slots) -0.081 ns |
| R queue of 3 entries, room from registers (no same-cycle pop), `rvalid` from a flop | 0x5E -0.012 ns |

Full history: [A. Build History](../appendix/a-build-history.md).

## 2.2.11 Verification

| Feature | Test |
|---------|------|
| BAR writes / reads, 1-DW at +4, multi-DW, odd length | `tb_rtile` 1, 2, 6, 9, 14 |
| CplD RCB split, Length / Byte Count / Lower Address | `tb_rtile` 7, 8, 15 |
| Address decode | `tb_rtile` 18 |
| Host MRd with random / whole completions | `tb_rtile` 26, co-sim `-cplsplit 0/1/2` |
| Reads in flight (`MAX_RD`), CplDs interleaved between tags, tag reuse | `tb_rtile` 33; whole suite with `DMA_RD=N` and `TB_CPL_LAT` / `TB_CPL_JIT` / `TB_CPL_REORDER` ([6](../6-verification.md)) |
| MWr byte enables, 512 B TLPs, 4 KB | `tb_rtile` 23, 24, 28 |
| TX backpressure inside multi-beat TLPs | `tb_rtile` 29, co-sim `-txbp` |
| Finite TX credits, re-init | `tb_rtile` 30, `run_crdt.sh` (13) |
| RX segments: starts on any segment, wrap, 3 SOPs per cycle, drain rate one segment per cycle | `run_rx_fifo.sh` (7), `run_rtile_model.sh` (44) |
| MSI-X table, mask, PBA, coalescing | `run_msix_table.sh` (9), `tb_rtile` 10, 16, 17 |
| Every TLP against the PCIe and R-Tile rules | checker in `tb/rtile_model.h` (all tests, co-sim) |
