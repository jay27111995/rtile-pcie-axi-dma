# 3.2 DMA Engine: Micro-architecture

> Walkthrough (step-by-step explanation with the user): paused after
> 3.2.6.1; next is 3.2.6.2 (banked buffer).

How `rtl/dma_engine.sv` is built. The external behaviour is in the
[specification](spec.md); chapter references like "spec 3.1.4.2"
point there.

## 3.2.1 Structure

| Lines | Module | Role |
|-------|--------|------|
| 40-465 | `dma_engine` | registers, start, completion (record, interrupt), host-port sharing, the two engines |
| 480-498 | `dma_chunk` | chunk size limits (combinational) |
| 526-848 | `dma_h2c` | host to local engine |
| 855-1179 | `dma_c2h` | local to host engine |

`dma_engine` holds no data. Each engine has its own chunk buffer and state
machine; only one runs at a time (`go` starts the one selected by `dir`).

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

H2C has two state machines. The **read issuer** plans the chunks and
sends one host read per chunk, up to `MAX_RD` ahead. The **write side**
takes the chunks in the same order, receives the R beats of each into
the chunk buffer and writes them to local memory. The bridge returns read
data in request order (bridge spec 2.1.5.1), so a FIFO of chunk
descriptors `cf` ({QWs, host lane, host beats - 1, last}, depth
`MAX_RD`) is all that links the two.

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
    state "Write side" as WS {
        [*] --> IDLE
        IDLE --> W_POP: go
        W_POP --> W_PLAN: chunk FIFO not empty
        W_PLAN --> RD_DATA
        RD_DATA --> WR_ADDR: last R beat
        WR_ADDR --> WR_DATA: local aw accepted
        WR_DATA --> WR_RESP: last W beat
        WR_RESP --> W_POP: more chunks
        WR_RESP --> DONE_STATE: last chunk
        DONE_STATE --> IDLE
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
| `IDLE` | on `go`: local address, first / last byte strobes | `W_POP` |
| `W_POP` | take the next chunk from `cf`; local lane | `W_PLAN` |
| `W_PLAN` | local beats - 1 (`nb_l`), lane mapping for the gather | `RD_DATA` |
| `RD_DATA` | host R beats into the chunk buffer | `WR_ADDR` after the last beat |
| `WR_ADDR` | local write request | `WR_DATA` when accepted |
| `WR_DATA` | buffer to local W beats with strobes | `WR_RESP` after the last beat |
| `WR_RESP` | wait for B; advance the local address by the chunk | `W_POP`, or `DONE_STATE` after the last chunk |
| `DONE_STATE` | `done` pulse | `IDLE` |

`inflight` counts reads issued whose R beats the write side has not all
taken; it is bumped on the AR handshake and dropped on the last R beat of
a chunk. The bridge holds the data of reads that wait, so the engine
needs one chunk buffer whatever `MAX_RD` is.

With `MAX_RD` = 1 the next read starts only after the R beats of the
previous one: with about 0.8 us per host read this limits H2C to about
620 MB/s (spec 3.1.8.2). With N reads in flight the host latency of N
reads overlaps.

### 3.2.4.2 Chunk planning (`I_CALC_*`, `W_PLAN`)

Three cycles per chunk in the issuer, split for 500 MHz timing (builds
0x22-0x26), and one in the write side:

| Cycle | Computes |
|-------|----------|
| `I_CALC_BURST` | the two limits from `dma_chunk`, registered |
| `I_CALC_MIN` | `chunk` = min of the limits; host lane `off_h` of the start |
| `I_CALC_BEATS` | host beats - 1 = `ceil((off_h + chunk) / Q) - 1`; last chunk = `rd_left == chunk` |
| `W_PLAN` | local lane `off_l`, `nb_l` = `ceil((off_l + chunk) / Q) - 1`, gather tables |

A chunk starting inside a beat needs one beat more: 64 QWs from lane 0 is
8 beats at 512 bits, from lane 3 it is 9. Host and local may start in
different lanes, so each side has its own count.

### 3.2.4.3 Host read

- `I_ADDR`: `araddr` = host address (QW-aligned), `arlen` = host beats -
  1, `aruser` = `chunk` (exact QWs, so the MRd reads no host bytes outside
  the transfer). Held until `arready`.
- `RD_DATA`: `rready` high; each R beat is written whole into row `rbeat`
  of the buffer (scatter, 3.2.6.3). The burst ends on `rlast` or
  `rbeat == nb_h`.
- At the end: the gather positions `gp` are set for the local side
  (`gp[j] = j - off_l`) and `brow` is loaded (3.2.6.4).
- The bridge returns R beats only when all their QWs have arrived from the
  host, so the engine needs no data check of its own.

### 3.2.4.4 Local write and strobes

- `WR_ADDR`: `awaddr` = `cur_local`, `awlen` = `nb_l`. On `awready` the
  first W beat is loaded from the gather (`g_data`, `g_strb`).
- `WR_DATA`: one beat per `wready`; `gp` += Q and `brow` += 1 per beat;
  `wlast` on beat `nb_l`.
- Strobes per lane j (`g_strb`), from the chunk QW `p = gp[j]`:
  - `p` outside `0 .. chunk-1`: `0x00` (lanes before the start or after
    the end of the chunk)
  - else `dma_beat_strb()`: `0xFF`, ANDed with `first_strb` for chunk QW 0
    of the first chunk (`first_pending`) and with `last_strb` for the last
    QW of the last chunk
  - `first_strb = 0xFF << host_addr[2:0]`, `last_strb` from
    `(host_addr[2:0] + length) mod 8`: bytes outside the transfer keep
    their value in local memory
- `WR_RESP`: wait for B; `cur_local` += chunk x 8; next chunk or
  `DONE_STATE`.

## 3.2.5 C2H engine

### 3.2.5.1 State machine

The mirror of H2C: the source is the local port, the destination the host
port.

```mermaid
stateDiagram-v2
    [*] --> IDLE
    IDLE --> CALC_BURST: go
    CALC_BURST --> CALC_MIN
    CALC_MIN --> CALC_BEATS
    CALC_BEATS --> RD_ADDR
    RD_ADDR --> RD_DATA: local ar accepted
    RD_DATA --> WR_ADDR: last R beat
    WR_ADDR --> WR_DATA_BURST: host aw sent
    WR_DATA_BURST --> WR_RESP: last W beat
    WR_RESP --> CALC_BURST: more chunks
    WR_RESP --> DONE_STATE: last chunk
    DONE_STATE --> IDLE
```

`CALC_*` are the same as in H2C (3.2.4.2) with the lane offsets swapped
in the gather tables (source = local, destination = host).

### 3.2.5.2 Local read

- `RD_ADDR`: `araddr` = `cur_local`, `arlen` = `nb_l`.
- `RD_DATA`: each R beat into row `rbeat` (scatter); ends on `rlast` or
  `rbeat == nb_l`; `gp[j] = j - off_h` for the host side.
- The local RAM answers in a few cycles; the DDR4 port returns one 64 B
  line per afi cycle once the controller has the row open
  ([4.2](../4-ddr4/mas.md)).

### 3.2.5.3 Host write

- `WR_ADDR`: `awaddr` = `cur_host`, `awlen` = `nb_h`, `awuser` = `chunk`.
- `WR_DATA_BURST`: AW first, then the W beats (the bridge registers AW
  before W); the first beat is loaded once AW is accepted or not pending.
  Strobes as in 3.2.4.4; the bridge turns the first and last QW strobes
  into the MWr's First / Last DW BE ([2.1.5.2](../2-pcie-bridge/spec.md#2152-writes-aw--w---mwr---b)).
- `WR_RESP`: B arrives once the bridge has handed the MWr's last beat to
  the R-Tile adapter (posted). Then both addresses advance.
- A chunk costs the local read, the copy into the MWr buffer and the TX
  of up to 4 beats; the next chunk starts after B. At 512 bits this gives
  3127 MB/s for 4 KB from the local RAM (spec 3.1.8.1).

## 3.2.6 Datapath

### 3.2.6.1 Lanes and beats

Why the width is configurable: each 512 B chunk is copied twice inside the
FPGA (local memory -> chunk buffer -> bridge for C2H, the reverse for
H2C). At 64 bits and 500 MHz that is 2 x 64 beats = 256 ns per chunk,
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

The chunk buffer (3.2.6.2) and the lane mapping `rsel` set in `CALC_BEATS`
do this shift.

### 3.2.6.2 Banked buffer

```systemverilog
localparam int NR = (Q == 1) ? 64 : 64 / Q + 1;   // rows
logic [63:0] bmem[Q][NR];                         // bank = lane, row = beat
```

The chunk is stored **source-aligned**: QW `q` = chunk QW + source lane
offset sits in bank `q mod Q`, row `q / Q`. A source beat is exactly one
row, so the scatter needs no lane select. `NR` has one extra row because a
chunk of 64 QWs that starts inside a beat touches 64 / Q + 1 beats.

At 512 bits: 8 banks x 9 rows x 64 bits per engine; Quartus maps each
bank to block RAM. The earlier design (one 64-entry QW buffer with an 8:1
lane select per entry and a 64:1 select per lane) caused routing
congestion and failed timing at 512 bits (build 0x2A); the banked form
met timing (0x2D, 0x2E).

### 3.2.6.3 Scatter (read beats to buffer)

```systemverilog
if (state == RD_DATA && rvalid && rready)
  for (int j = 0; j < Q; j++) bmem[j][rbeat] <= rdata[j*64 +: 64];
```

Lane j of beat `rbeat` goes into bank j, row `rbeat`. Lanes before the
chunk start or after its end are written too; the gather never reads them.

### 3.2.6.4 Gather (buffer to write beats) and strobes

With `d = off_src - off_dst` (the lane shift, example in 3.2.6.1):

- destination lane j reads bank `rsel[j] = (j + d) mod Q`
- bank b is read at row `brow[b] = beat + bofs[b]`, `bofs[b]` in -1..1:
  when `j + d` falls outside `0 .. Q-1`, the source QW of destination
  lane j sits in the previous or the next source row
- `rsel` and `bofs` are computed once per chunk in `CALC_BEATS`; `brow`
  is loaded at the end of the read (`brow_load`) and counts up by one per
  write beat (`brow_inc`)

```systemverilog
for (int b = 0; b < Q; b++) bank_out[b] = bmem[b][brow[b]];
for (int j = 0; j < Q; j++) g_data[j*64 +: 64] = bank_out[rsel[j]];
```

`brow` has **no reset**: it is the block RAM read address, and with an
async clear Quartus fanned the DMA reset out to every RAM port (976
recovery endpoints on 0x2D). It is always loaded before the first gather.

Strobes use the per-lane chunk position `gp[j]` (registers, + Q per
beat): lanes outside the chunk get `0x00`, the transfer's first and last
QW get the byte strobes (3.2.4.4).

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
| Read-ahead: `MAX_RD` reads in flight, byte-exact with reordered completions | `tb_rtile` 33; `DMA_RD=<n> ./run.sh` with `TB_CPL_LAT` / `TB_CPL_JIT` / `TB_CPL_REORDER` (all tests) | 0x42 (8 reads): `dma_test all`, offsets 1-7, `ddr` 4 KB - 4 GB - 1 |
| DDR4 local port (bit 33) | `tb_rtile` 32 | `dma_test ddr` 1 B - 64 MB |
