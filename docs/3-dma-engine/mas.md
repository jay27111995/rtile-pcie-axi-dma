# 3.2 DMA Engine: Micro-architecture

> Walkthrough (step-by-step explanation with the user): paused after
> 3.2.6.1; next was 3.2.6.2 (banked buffer), history since v8: both
> engines now stream.

How `rtl/dma_engine.sv` is built. The external behaviour is in the
[specification](spec.md); chapter references like "spec 3.1.4.2"
point there.

## 3.2.1 Structure

| Lines | Module | Role |
|-------|--------|------|
| 40-466 | `dma_engine` | registers, start, completion (record, interrupt), host-port sharing, the two engines |
| 481-499 | `dma_chunk` | chunk size limits (combinational) |
| 529-1031 | `dma_h2c` | host to local engine |
| 1042-1519 | `dma_c2h` | local to host engine |

`dma_engine` holds no data. Each engine has its own read issuer, planner
and streamer (no chunk buffer since v8); only one runs at a time (`go`
starts the one selected by `dir`).

## 3.2.2 Top module

### 3.2.2.1 Register block

One write and one read at a time: AW and W are accepted together, ready
drops, B is raised, ready returns after the B handshake (same on the read
side). `burst_len` is clamped on write. Unknown offsets read `0xDEAD_DEAD`.

### 3.2.2.2 Start and busy logic

```systemverilog
wire go   = start && (length_reg != 0) && !busy;
wire busy = h2c_busy | c2h_busy | (cpl_state != CPL_IDLE);
if (start && !busy) ctrl_reg[0] <= 0;   // start clears itself
```

- `go` is a one-cycle pulse: `start` is cleared the cycle after it is seen
  while not busy. A `start` written while busy waits.
- The engines start on `go && !misaligned`; a misaligned start produces
  `err_done` instead (spec 3.1.7.1).
- `done` = engine done (without record) or record handed over (with
  record); `done_latch` holds it until `status` is read.

### 3.2.2.3 Completion

- **Record:** state machine `CPL_IDLE` -> `CPL_AW` -> `CPL_W` -> `CPL_B`.
  On engine done with `wb_en`, the record
  `{wb_seq + 1, 29'b0, err_latch, dir, 1}` is written to `wb_addr` as one
  QW: replicated on all lanes, strobes on the lane of `wb_addr`.
- **Sequence:** `wb_seq` counts up on every engine done, before the
  record is sent, so the register is never behind a visible record.
- **Interrupt:** `irq_req <= done && !done_r && irq_en`: one pulse on the
  rising edge of `done`.

### 3.2.2.4 Host-port sharing

The host write port is shared by the C2H engine and the record:
`wb_sel = (cpl_state != CPL_IDLE)` selects the record (`awlen` 0,
`awuser` 1 QW). The record only starts after the engine is done, so the
two never overlap. The host read port belongs to H2C only.

### 3.2.2.5 Performance counters

Registers 0x40-0x70 (spec 3.1.4): cycles of the last transfer, cleared by
`go`, counted while an engine runs (`h2c_busy | c2h_busy`). Each condition
is registered first (`pc`), then added into a 48-bit counter, so the
counters stay off the handshake paths. Source and destination follow the
direction latched at `go`:

| Counter | H2C | C2H |
|---------|-----|-----|
| `perf_src_wait` | host R: `rready && !rvalid` | local R |
| `perf_src_held` | host R: `rvalid && !rready` (W queue full) | local R |
| `perf_dst_w` | local W: `wvalid && !wready` | host W |
| `perf_dst_aw` | local AW: `awvalid && !awready` | host AW |
| `perf_rd_limit` | read issuer has a chunk, `inflight` = `MAX_RD` | `inflight` = `LRD`, or waits for the local target to change |
| `perf_ddr_lines` | `ddr_axi` has lines to request but none allowed (`RD_MAX` or request FIFO full) | same |

`dma_test <dev> ddr` prints them with `DMA_TEST_PERF=1`; `tb_rtile` test
35 prints them and checks each is at most the busy count.

## 3.2.3 Chunking (`dma_chunk`)

### 3.2.3.1 The limits

Counted in QWs, computed from the current host address and the QWs left:

```systemverilog
lim_len  = min(burst_len (clamped 1..64), beats_left)
lim_addr = min(QWs to the next 4 KB boundary, 64)
           (align64, start inside a 64 B block: also <= QWs to the block end)
chunk    = min(lim_len, lim_addr)
```

`lim_len` is the limit from the length, `lim_addr` the limit from the
address. They are registered in `CALC_BURST` (H2C: `I_CALC_BURST`) and
combined in `CALC_MIN` (`I_CALC_MIN`) (timing at 500 MHz, see 3.2.4.2).

### 3.2.3.2 4 KB and align64 math

```systemverilog
to4k = 10'd512 - {1'b0, cur_host[11:3]};   // a 4 KB page is 512 QWs
to64 = 4'd8 - {1'b0, cur_host[5:3]};       // a 64 B block is 8 QWs
```

`cur_host[11:3]` is the QW inside the page (0..511), `cur_host[5:3]` the
QW inside the 64-byte block (0..7). The leading 0 makes the operand as
wide as the constant (512 needs 10 bits).

Transfer length in QWs, counted from the QW-aligned start:

```systemverilog
wire [32:0] span = {30'b0, host_addr[2:0]} + {1'b0, length} + 33'd7;
beats_left <= span[32:3];          // ceil((offset + length) / 8)
```

33 bits keep the carry for lengths near 4 GB.

## 3.2.4 H2C engine

### 3.2.4.1 State machines

H2C has a **read issuer** and a **write side**. The issuer plans the
chunks and sends one host read per chunk, up to `MAX_RD` ahead. The
write side (v8) is a **planner** and a **streamer**: the planner takes
the chunks in the same order, sends each chunk's local write request
(AW) at once and hands a descriptor to the streamer; the streamer turns
every R beat into a W beat as it arrives. The bridge returns read data in
request order (bridge spec 2.1.5.1), so a FIFO of chunk descriptors `cf`
({QWs, host lane, host beats - 1, last}, depth `MAX_RD`) links the
issuer to the planner, and a 2-entry descriptor queue `df` links the
planner to the streamer.

```mermaid
stateDiagram-v2
    state "Read issuer" as RI {
        [*] --> I_IDLE
        I_IDLE --> I_CALC_BURST: go
        I_CALC_BURST --> I_CALC_MIN
        I_CALC_MIN --> I_CALC_BEATS
        I_CALC_BEATS --> I_ADDR: inflight < MAX_RD
        I_ADDR --> I_CALC_BURST: ar accepted, more chunks
        I_ADDR --> I_WAIT: ar accepted, last chunk
        I_WAIT --> I_IDLE: write side done
    }
```

```mermaid
stateDiagram-v2
    state "Planner" as PL {
        [*] --> P_IDLE
        P_IDLE --> P_POP: go
        P_POP --> P_PLAN: cf not empty, df has room
        P_PLAN --> P_AW: descriptor pushed
        P_AW --> P_POP: aw accepted, more chunks
        P_AW --> P_END: aw accepted, last chunk
        P_END --> P_IDLE: all W written, all B back
    }
```

| State | Action | Next |
|-------|--------|------|
| `I_IDLE` | on `go`: host address (QW-aligned), QWs to request (`rd_left`) | `I_CALC_BURST` |
| `I_CALC_BURST` | register `lim_len`, `lim_addr` | `I_CALC_MIN` |
| `I_CALC_MIN` | chunk = min of the limits; host lane | `I_CALC_BEATS` |
| `I_CALC_BEATS` | wait until `inflight` < `MAX_RD`; AR address, `arlen`, `aruser` | `I_ADDR` |
| `I_ADDR` | AR held until `arready`; then the chunk goes into `cf`, host address and `rd_left` advance | `I_CALC_BURST`, or `I_WAIT` after the last chunk |
| `I_WAIT` | all reads issued | `I_IDLE` with the write side's `DONE_STATE` |
| `P_IDLE` | on `go`: local address, first / last byte strobes | `P_POP` |
| `P_POP` | take the next chunk from `cf` (when `df` has room); local lane | `P_PLAN` |
| `P_PLAN` | descriptor: local beats - 1 (`nb_l`), lane shift, lag, tail, per-lane selects; pushed into `df`; AW (`cur_local`, `nb_l`) raised; the local address advances | `P_AW` |
| `P_AW` | AW held until `awready` | `P_POP`, or `P_END` after the last chunk |
| `P_END` | wait until the streamer, `df` and the W queue are empty and every B is back | `P_IDLE`; the transfer state goes `RUN` -> `DONE_STATE` (`done` pulse) |

The streamer has no state machine: `s_act` (a descriptor is loaded),
`s_tail` (the chunk's R beats are in, one W beat is still to come) and the
beat counters `rcnt` / `wcnt`. A descriptor is loaded when the previous
chunk ends (its last R beat, or its tail beat), in the same cycle, so the
R beats of consecutive chunks follow without a gap.

**Lane shift.** With `d` = host lane - local lane of the chunk start,
local beat w lane j holds host position `w*Q + j + d`: lane `(j + e) mod
Q` of either the R beat just received (B) or the one before it (A, a
register), with `e = d` for d > 0 and `e = d + Q` otherwise. For d > 0 the
W beat lags one R beat (the first R beat writes nothing); d <= 0 writes
one W beat per R beat. A chunk needs at most one more W beat than R beats
or one fewer; the extra one (**tail**) is written after the last R beat
with B = 0. The selects (`selb`, `idx` per lane) are computed by the
planner, so the streamer's data path is one register-select per lane.
Strobes come from the per-lane chunk position `gp[j]` as before (3.2.4.4).

**Flow.** `rready` = a chunk streams, no tail pending and the 4-entry W
queue has room for one more beat (registers only: `rready` reaches the
bridge's R fetch). The W queue is a shift register, so `wdata` / `wstrb`
/ `wlast` come straight from its head register and `wvalid` from a flop
(`wq_v`, timing 0x56); each entry's next value
with and without a pop is computed from registers and `wready` only picks
between them (timing, 0x54). `bready` is 1; `bcnt`
counts AWs whose B is still outstanding, so the next chunk never waits
for a B.

`inflight` counts reads issued whose R beats the write side has not all
taken; it is bumped on the AR handshake and dropped on the last R beat of
a chunk. The bridge holds the data of reads that wait.

With `MAX_RD` = 1 the next read starts only after the R beats of the
previous one: with about 0.8 us per host read this limits H2C to about
620 MB/s (spec 3.1.8.2). With N reads in flight the host latency of N
reads overlaps.

Up to v7 the write side took one chunk at a time: R beats into a chunk
buffer, then AW, W beats and B, then the next chunk (about 26 cycles per
512 B, 10.06 GB/s on 0x4D). v8 streams (waveform: 8 reads in flight,
local RAM): 4 KB H2C in 167 cycles at 512 bits in `tb_rtile` test 34
against 232 for v7, at the 32 B per cycle of the bridge's RX path.

![DMA H2C: streaming](../wave/dma_h2c_chunk.svg)

### 3.2.4.2 Chunk planning (`I_CALC_*`, `P_PLAN`)

Three cycles per chunk in the issuer, split for 500 MHz timing (builds
0x22-0x26), and one in the planner:

| Cycle | Computes |
|-------|----------|
| `I_CALC_BURST` | the two limits from `dma_chunk`, registered |
| `I_CALC_MIN` | `chunk` = min of the limits; host lane `off_h` of the start |
| `I_CALC_BEATS` | host beats - 1 = `ceil((off_h + chunk) / Q) - 1`; last chunk = `rd_left == chunk` |
| `P_PLAN` | local lane `off_l` (from `P_POP`), `nb_l` = `ceil((off_l + chunk) / Q) - 1`, lane shift, lag, tail, per-lane selects |

A chunk starting inside a beat needs one beat more: 64 QWs from lane 0 is
8 beats at 512 bits, from lane 3 it is 9. Host and local may start in
different lanes, so each side has its own count. The planner needs 3-4
cycles per chunk (`P_POP`, `P_PLAN`, `P_AW`), the streamer at least 8 at
512 bits for a 512 B chunk, so the planner runs ahead by up to two
descriptors.

### 3.2.4.3 Host read

- `I_ADDR`: `araddr` = host address (QW-aligned), `arlen` = host beats -
  1, `aruser` = `chunk` (exact QWs, so the MRd reads no host bytes outside
  the transfer). Held until `arready`.
- The streamer takes the chunk's R beats while `rready` (3.2.4.1); the
  chunk ends after `nb_h` + 1 beats (`rcnt`), `rlast` is not used.
- The bridge returns R beats only when all their QWs have arrived from the
  host, so the engine needs no data check of its own.

### 3.2.4.4 Local write and strobes

- AW: `awaddr` = `cur_local`, `awlen` = `nb_l`, raised in `P_PLAN`, before
  the chunk's data. The local slaves (`axi_ram`, `ddr_axi`) take one burst
  at a time (AW, W beats, B), so the W beats of the next chunk wait in the
  W queue until its AW is taken.
- W: one beat per `wready` from the W queue head; `wlast` on beat
  `nb_l`.
- Strobes per lane j, from the chunk QW `p = gp[j]` (`gp[j] = j - off_l`
  at the chunk start, + Q per W beat):
  - `p` outside `0 .. chunk-1`: `0x00` (lanes before the start or after
    the end of the chunk)
  - else `dma_beat_strb()`: `0xFF`, ANDed with `first_strb` for chunk QW 0
    of the first chunk and with `last_strb` for the last QW of the last
    chunk
  - `first_strb = 0xFF << host_addr[2:0]`, `last_strb` from
    `(host_addr[2:0] + length) mod 8`: bytes outside the transfer keep
    their value in local memory
- B: counted (`bcnt`), `bready` = 1.

## 3.2.5 C2H engine

### 3.2.5.1 State machines

The mirror of H2C (3.2.4.1) with the sides swapped: the **read issuer**
sends one local read (AR) per chunk, up to `LRD` = 8 ahead (4 up to 0x61); the
**planner** takes the chunks in the same order and sends each chunk's
host write request (AW, one MWr); the **streamer** turns the chunk's
local R beats into host W beats as they arrive. Up to v7 (and build
0x58) the engine read a chunk into a buffer, then wrote it, then waited
for B before the next chunk (about 82 cycles per 512 B from DDR4, 3.15
GB/s).

```mermaid
stateDiagram-v2
    state "Read issuer" as RI {
        [*] --> I_IDLE
        I_IDLE --> I_CALC_BURST: go
        I_CALC_BURST --> I_CALC_MIN
        I_CALC_MIN --> I_CALC_BEATS
        I_CALC_BEATS --> I_ADDR: inflight < LRD, same target
        I_ADDR --> I_CALC_BURST: ar accepted, more chunks
        I_ADDR --> I_WAIT: ar accepted, last chunk
        I_WAIT --> I_IDLE: write side done
    }
```

```mermaid
stateDiagram-v2
    state "Planner" as PL {
        [*] --> P_IDLE
        P_IDLE --> P_POP: go
        P_POP --> P_PLAN: cf not empty, df has room
        P_PLAN --> P_AW: host AW raised
        P_AW --> P_POP: aw accepted, descriptor pushed, more chunks
        P_AW --> P_END: aw accepted, last chunk
        P_END --> P_IDLE: all W written, all B back
    }
```

| State | Action | Next |
|-------|--------|------|
| `I_IDLE` | on `go`: host and local address (QW-aligned), QWs to request | `I_CALC_BURST` |
| `I_CALC_BURST`, `I_CALC_MIN` | chunk limits from the host address (`dma_chunk`), chunk; local lane | `I_CALC_BEATS` |
| `I_CALC_BEATS` | wait until `inflight` < `LRD` and, with reads in flight, the same target (local address bit 33) as the last AR; AR address, `arlen` | `I_ADDR` |
| `I_ADDR` | AR held until `arready`; the chunk goes into `cf` ({QWs, local lane, local beats - 1, last}); both addresses advance | `I_CALC_BURST`, or `I_WAIT` |
| `P_POP` | next chunk from `cf` (when `df` has room); host lane | `P_PLAN` |
| `P_PLAN` | host AW (`cur_host`, host beats - 1, `awuser` = QWs) raised; descriptor computed | `P_AW` |
| `P_AW` | AW held until `awready`; with the handshake the descriptor goes into `df` and the host address advances | `P_POP`, or `P_END` |
| `P_END` | streamer, `df`, W queue empty and every B back | `P_IDLE`; `RUN` -> `DONE_STATE` |

- **Descriptor after AW:** the bridge drops W beats that arrive before
  their AW is registered (2.2.5), so the planner pushes the descriptor
  only with the AW handshake; the first W beat follows at least 3 cycles
  later.
- **Streamer:** the H2C streamer (3.2.4.1) with source = local, destination
  = host: d = local lane - host lane, `rcnt` counts against the local
  beats (`nb_l`), `wcnt` against the host beats (`nb_h`), `gp[j]` starts at
  `j - off_h`, strobes as in 3.2.4.4 on the host side. `rready` from
  registers, W queue as a shift register, `wvalid` from a flop.
- **One target at a time:** `top` routes the local R channel by bit 33 of
  the last accepted AR (local RAM or DDR4), so a read to the other target
  waits until no read is in flight.
- **B counted:** `bready` = 1, `bcnt` counts AWs without B.

### 3.2.5.2 Local read

- One AR per chunk (`arlen` = local beats - 1), up to `LRD` = 8 in flight
  (`inflight`: + AR handshake, - the chunk's last R beat).
- The local RAM takes the next AR after the previous burst's last R beat.
- The DDR4 port (`ddr_axi`) takes the next AR once all lines of the
  previous one are requested, up to 8 bursts pending, 32 lines in flight
  ([4.2](../4-ddr4/mas.md)): the DDR4 read latency overlaps between chunks.

### 3.2.5.3 Host write

- One AW per chunk, then its W beats; the bridge turns the first and last
  QW strobes into the MWr's First / Last DW BE
  ([2.1.5.2](../2-pcie-bridge/spec.md#2152-writes-aw--w---mwr---b)).
- The bridge has a fill and a TX buffer and takes AWs ahead (2.2.5): the
  next write's W beats follow the previous one's while TX sends the
  previous MWr.
- Simulation, 64 KB from DDR4 (`tb_rtile` test 35): 12.9 cycles per 512 B
  at 512 bits, the simulated DDR4 line rate (v7: 66.7; 14.8 with 16 lines
  in flight, 0x5B; 13.8 without the bridge's AW queue, 0x61). The DMA perf
  counters (3.2.2.5) show the steps: before the AW queue the engine's AW
  waited 76 % of the transfer, after it the engine waits for DDR4 data
  (36 %) and `ddr_axi` for line credits. 4 KB from the local RAM (test
  34): 127 cycles (v7: 279).

## 3.2.6 Datapath

### 3.2.6.1 Lanes and beats

Why the width is configurable: up to v7 each 512 B chunk was copied twice
inside the FPGA (local memory -> chunk buffer -> bridge for C2H, the
reverse for H2C; since v8 once, the engines stream). At 64 bits and 500 MHz that is 2 x 64 beats = 256 ns per chunk,
about 2 us of a 4 KB C2H transfer; at 512 bits 2 x 8 beats = 32 ns
(measured C2H 4 KB: 1309 MB/s at 64 bits, 3127 MB/s at 512 bits,
[9.4.8](../9-performance.md#948-design-v5-configurable-dma-width-builds-0x2f--0x30--0x2e)).

A beat of `DW` bits carries `Q = DW / 64` QWs side by side; each position
is a lane (0..Q-1, at 512 bits 0..7). The lane of an address is
`(addr >> 3) mod Q` (`lane_of()`), at 512 bits `addr[5:3]`:

| Address | Lane (512 bits) |
|---------|-----------------|
| `0x1000` | 0 |
| `0x1018` | 3 |
| `0x1038` | 7 |
| `0x1040` | 0 (next beat) |

Host and local addresses only need the same byte offset (spec 3.1.5.2), not
the same lane. Example, 4 QWs from host `0x1018` (lane 3) to local
`0x2008` (lane 1): the host beat carries them in lanes 3..6, the local
beat needs them in lanes 1..4, so every QW moves 2 lanes between read
and write:

```
host beat:   [ .  .  .  A  B  C  D  . ]     lanes 3..6
local beat:  [ .  A  B  C  D  .  .  . ]     lanes 1..4
```

The streamers do this shift with one register-select per lane: each
destination lane takes lane `(j + e) mod Q` of the newest source beat or
of the one before it (3.2.4.1); up to 0x58 C2H used a chunk buffer
(3.2.6.2).

### 3.2.6.2 Banked buffer

History: up to build 0x58 the C2H engine kept each chunk in a banked,
source-aligned buffer (`bmem[Q][NR]`, bank = lane of the source beat, row
= beat), written whole rows from the local R beats and read through a
per-lane bank select (`rsel`) and a per-bank row offset (`bofs`). It
replaced a 64-entry QW buffer with per-entry lane selects that caused
routing congestion at 512 bits (0x2A). Both engines now stream (3.2.4.1,
3.2.5.1): the lane shift is one register-select per lane.

### 3.2.6.3 Scatter (read beats to buffer)

History (C2H up to 0x58): lane j of R beat `rbeat` went into bank j, row
`rbeat`.

### 3.2.6.4 Gather (buffer to write beats) and strobes

History (C2H up to 0x58): host lane j read bank `(j + d) mod Q` at row
`beat + bofs`, d = local lane - host lane; the bank row address had no
reset (976 recovery endpoints on 0x2D with one). Strobes from `gp[j]` as
now.

### 3.2.6.5 Width outside the engine

- **Local RAM:** `axi_ram` with `DATA_W = DMA_DATA_W`, depth 4096 / (W/8),
  always 4 KB. BAR access stays one QW: `top` replicates the write data on
  all lanes, shifts the strobes to the QW lane of the address and takes
  the read data from that lane.
- **Bridge host port:** read buffer in host-lane order, CplD write stage
  per bank, W beats scattered into the MWr buffer
  ([2.2.4](../2-pcie-bridge/mas.md#224-host-read-path-mrd), [2.2.5](../2-pcie-bridge/mas.md#225-host-write-path-mwr)).
- **Exact length:** the QW count of each request on `aruser` / `awuser`
  (spec 3.1.3.3).
- **Completion record:** one QW, replicated on all lanes, strobes on the
  lane of `wb_addr` (3.2.2.3).
- **AXI master sniffer:** records the lowest 64-bit lane of each beat.
- With 64 bits (Q = 1, every offset 0) all of this reduces to the
  single-lane design of v5.

## 3.2.7 Timing decisions

All at 500 MHz; the build numbers are in
[A. Build History](../appendix/a-build-history.md).

| Decision | Reason |
|----------|--------|
| Chunk planning in three states (`CALC_BURST`, `CALC_MIN`, `CALC_BEATS`), limits registered in halves | chunk limits and beat counts in one cycle failed by 0.05-0.3 ns (0x22, 0x26) |
| `last_chunk` registered | same path; removal on that register (0x26) |
| Per-lane gather position `gp` and scatter row / lane in registers | 0x25 path groups |
| Banked, source-aligned buffer (3.2.6.2) instead of per-entry lane muxes | routing congestion at 512 bits (0x2A) |
| `brow` without reset | the async clear reached every block RAM port (0x2D recovery) |
| Wide data registers (W / R beats, buffers) without reset | the core reset reached thousands of wide registers (0x23 recovery) |
| Local RAM write port registered in `axi_ram` (B still after the write lands) | DMA H2C write data -> RAM M20K, 0x3D -0.036 ns |
| H2C chunk FIFO `cf` in registers (`ramstyle "logic"`) | as an inferred RAM its output register drove the whole write-side plan, 0x40 -0.313 ns |
| H2C streaming (v8): per-lane selects computed by the planner, `rready` from registers only, W queue as a shift register (`wdata` from its head register) | keeps the R beat -> W queue path to one select per lane; the v7 buffer -> `wdata` path was at -0.04 ns on 0x3F |
| C2H (v8): the same streamer, `wvalid` / last-R-beat flag in registers, W queue next values before `wready` | the H2C fixes of 0x54 / 0x56 |

Cost: 3 cycles of planning per chunk (6 ns per 512 B), small next to the
host read latency (about 800 ns) or the local copy.

## 3.2.8 Clock and reset

One clock (the 500 MHz core clock), asynchronous active-low reset
`rst_n`. Control state is reset; wide data registers are not (timing).

## 3.2.9 Verification mapping

| Feature | Simulation | Hardware |
|---------|------------|----------|
| H2C / C2H basic | `tb_rtile` 4, 5; `run_dma_burst_test.sh` (13) | `dma_test all` |
| Byte-exact lengths and offsets, guard bytes | `tb_rtile` 22, 23 | `dma_test` 1-4096 B, `DMA_TEST_OFFSET` |
| 4 KB host boundary split | `tb_rtile` 24 | `dma_test` across 4 KB |
| Misaligned start refused | `tb_rtile` 25 | simulation only |
| `align64` | `tb_rtile` 27 | `DMA_TEST_ALIGN64=1` |
| `burst_len` 4 / 16 / 33 / 64 / 100 (clamped) | `tb_rtile` 28 | `DMA_TEST_BURST_LEN` |
| MSI-X after data | `tb_rtile` 10, 20 | `dma_test irq`, `irq_trace` |
| Write-back record, `wb_seq`, order | `tb_rtile` 19, 20, 21 | `dma_test wb`, `compare` |
| Lanes: host lane x local lane, record in every lane | `tb_rtile` 31 at 512 (mutation caught) | builds 0x2E / 0x2F / 0x30 |
| Widths 64-1024 | `DMA_W=<w> ./run.sh` (all tests) | 64, 256, 512 hardware-verified |
| Read-ahead: `MAX_RD` reads in flight, byte-exact with reordered completions | `tb_rtile` 33; `DMA_RD=<n> ./run.sh` with `TB_CPL_LAT` / `TB_CPL_JIT` / `TB_CPL_REORDER` (all tests) | 0x42 (8), 0x47 (16), 0x4D (32 reads): `dma_test all`, offsets 1-7, `ddr` 4 KB - 4 GB - 1; 0x4D 16 KB - 16 MB x 10 each |
| H2C streaming (v8): R beats to W beats, lane shift, tail beat, B counted | `tb_rtile` 22-33 byte-exact at all lane shifts, 34 (rate; the v7 engine fails it) | 0x51 / 0x58 (32 reads), 0x53 / 0x57 (64 reads): `dma_test all`, H2C / C2H offsets 1-7, `ddr` 16 KB - 16 MB 5 / 5 each, 4 KB - 4 GB - 1 |
| C2H read-ahead and streaming (v8): local reads ahead, R beats to W beats, one target at a time, B counted | `tb_rtile` 22-33 byte-exact, 34 (4 KB local RAM, printed), 35 (64 KB from DDR4, rate bound, perf counters; the v7 engine fails it) | 0x5B / 0x5F / 0x63 (64 reads), 0x5C / 0x60 / 0x64 (32 reads): `dma_test all`, C2H offsets 1-7, `ddr` 16 KB - 16 MB 5 / 5 each, 4 KB - 4 GB - 1, also at offset 1 to the top of the 8 GB |
| DDR4 local port (bit 33) | `tb_rtile` 32, 35 | `dma_test ddr` 1 B - 64 MB |
