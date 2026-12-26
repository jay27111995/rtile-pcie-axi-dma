# DMA Engine: Micro-architecture

> Walkthrough progress: chapters 1-4.2 and 6.1 written; next is 6.2
> (banked buffer), then 6.3 / 6.4, 4.3 / 4.4 and chapter 5 (C2H).

How `rtl/dma_engine.sv` is built. The external behaviour is in the
[specification](dma-engine-spec.md); chapter references like "spec 4.2"
point there.

## 1. Structure

| Lines | Module | Role |
|-------|--------|------|
| 40-465 | `dma_engine` | registers, start, completion (record, interrupt), host-port sharing, the two engines |
| 480-498 | `dma_chunk` | chunk size limits (combinational) |
| 526-848 | `dma_h2c` | host to local engine |
| 855-1179 | `dma_c2h` | local to host engine |

`dma_engine` holds no data. Each engine has its own chunk buffer and state
machine; only one runs at a time (`go` starts the one selected by `dir`).

## 2. Top module

### 2.1 Register block

One write and one read at a time: AW and W are accepted together, ready
drops, B is raised, ready returns after the B handshake (same on the read
side). `burst_len` is clamped on write. Unknown offsets read `0xDEAD_DEAD`.

### 2.2 Start and busy logic

```systemverilog
wire go   = start && (length_reg != 0) && !busy;
wire busy = h2c_busy | c2h_busy | (cpl_state != CPL_IDLE);
if (start && !busy) ctrl_reg[0] <= 0;   // start clears itself
```

- `go` is a one-cycle pulse: `start` is cleared the cycle after it is seen
  while not busy. A `start` written while busy waits.
- The engines start on `go && !misaligned`; a misaligned start produces
  `err_done` instead (spec 7.1).
- `done` = engine done (without record) or record handed over (with
  record); `done_latch` holds it until `status` is read.

### 2.3 Completion

- **Record:** state machine `CPL_IDLE` -> `CPL_AW` -> `CPL_W` -> `CPL_B`.
  On engine done with `wb_en`, the record
  `{wb_seq + 1, 29'b0, err_latch, dir, 1}` is written to `wb_addr` as one
  QW: replicated on all lanes, strobes on the lane of `wb_addr`.
- **Sequence:** `wb_seq` counts up on every engine done, before the
  record is sent, so the register is never behind a visible record.
- **Interrupt:** `irq_req <= done && !done_r && irq_en`: one pulse on the
  rising edge of `done`.

### 2.4 Host-port sharing

The host write port is shared by the C2H engine and the record:
`wb_sel = (cpl_state != CPL_IDLE)` selects the record (`awlen` 0,
`awuser` 1 QW). The record only starts after the engine is done, so the
two never overlap. The host read port belongs to H2C only.

## 3. Chunking (`dma_chunk`)

### 3.1 The limits

Counted in QWs, computed from the current host address and the QWs left:

```systemverilog
lim_len  = min(burst_len (clamped 1..64), beats_left)
lim_addr = min(QWs to the next 4 KB boundary, 64)
           (align64, start inside a 64 B block: also <= QWs to the block end)
chunk    = min(lim_len, lim_addr)
```

`lim_len` is the limit from the length, `lim_addr` the limit from the
address. They are registered in `CALC_BURST` and combined in `CALC_MIN`
(timing at 500 MHz, see 4.2).

### 3.2 4 KB and align64 math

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

## 4. H2C engine

### 4.1 State machine

```
IDLE ─go─► CALC_BURST ─► CALC_MIN ─► CALC_BEATS ─► RD_ADDR ─► RD_DATA
                ▲                                               │
                │ more chunks                                   ▼
              WR_RESP ◄──────── WR_DATA ◄──────────────────── WR_ADDR
                │ last chunk
                ▼
            DONE_STATE ─► IDLE
```

| State | Action | Next |
|-------|--------|------|
| `IDLE` | on `go`: copy addresses (QW-aligned), `beats_left`, first / last byte strobes | `CALC_BURST` |
| `CALC_BURST` | register `lim_len`, `lim_addr` | `CALC_MIN` |
| `CALC_MIN` | `chunk`; start lanes `off_h`, `off_l` | `CALC_BEATS` |
| `CALC_BEATS` | beats - 1 per side (`nb_h`, `nb_l`), `last_chunk`, lane mapping for the gather | `RD_ADDR` |
| `RD_ADDR` | host read request (one MRd) | `RD_DATA` when accepted |
| `RD_DATA` | host R beats into the chunk buffer | `WR_ADDR` after the last beat |
| `WR_ADDR` | local write request | `WR_DATA` when accepted |
| `WR_DATA` | buffer to local W beats with strobes | `WR_RESP` after the last beat |
| `WR_RESP` | wait for B; advance both addresses by `chunk` | `CALC_BURST`, or `DONE_STATE` after the last chunk |
| `DONE_STATE` | `done` pulse | `IDLE` |

The engine does one chunk at a time: the host read of the next chunk
starts only after the local write of the previous one. With about 0.8 us
per host read this limits H2C to about 620 MB/s (spec 8.2).

### 4.2 Chunk planning (`CALC_*`)

Three cycles per chunk, split for 500 MHz timing (builds 0x22-0x26):

| Cycle | Computes |
|-------|----------|
| `CALC_BURST` | the two limits from `dma_chunk`, registered |
| `CALC_MIN` | `chunk` = min of the limits; `off_h` / `off_l` = QW lane of the start on each side |
| `CALC_BEATS` | `nb_h` / `nb_l` = `ceil((off + chunk) / Q) - 1`; `last_chunk` |

A chunk starting inside a beat needs one beat more: 64 QWs from lane 0 is
8 beats at 512 bits, from lane 3 it is 9. Host and local may start in
different lanes, so each side has its own count.

### 4.3 Host read

To be written.

### 4.4 Local write and strobes

To be written.

## 5. C2H engine

### 5.1 State machine

To be written.

### 5.2 Local read

To be written.

### 5.3 Host write

To be written.

## 6. Datapath

### 6.1 Lanes and beats

A beat of `DW` bits carries `Q = DW / 64` QWs side by side; each position
is a lane (0..Q-1, at 512 bits 0..7). The lane of an address is
`(addr >> 3) mod Q` (`lane_of()`), at 512 bits `addr[5:3]`:

| Address | Lane (512 bits) |
|---------|-----------------|
| `0x1000` | 0 |
| `0x1018` | 3 |
| `0x1038` | 7 |
| `0x1040` | 0 (next beat) |

Host and local addresses only need the same byte offset (spec 5.2), not
the same lane. Example, 4 QWs from host `0x1018` (lane 3) to local
`0x2008` (lane 1): the host beat carries them in lanes 3..6, the local
beat needs them in lanes 1..4, so every QW moves 2 lanes between read
and write:

```
host beat:   [ .  .  .  A  B  C  D  . ]     lanes 3..6
local beat:  [ .  A  B  C  D  .  .  . ]     lanes 1..4
```

The chunk buffer (6.2) and the lane mapping `rsel` set in `CALC_BEATS`
do this shift.

### 6.2 Banked buffer

To be written.

### 6.3 Scatter (read beats to buffer)

To be written.

### 6.4 Gather (buffer to write beats) and strobes

To be written.

## 7. Timing decisions

To be written. Known so far: chunk planning in three states (4.2); wide
data registers without reset; banked buffers instead of per-entry lane
muxes (build 0x2D); `brow` without reset, as it is the block RAM read
address (0x2E). History in [DMA Datapath Width](axi-width.md#timing-at-500-mhz).

## 8. Clock and reset

One clock (the 500 MHz core clock), asynchronous active-low reset
`rst_n`. Control state is reset; wide data registers are not (timing).

## 9. Verification mapping

To be written: each feature against the test that covers it (`tb_rtile`,
`tb_dma_burst`, co-sim, hardware checks).
