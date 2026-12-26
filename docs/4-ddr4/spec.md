# 4.1 DDR4: Specification

What the DDR4 block (`rtl/ddr_test.sv` with `ddr_axi` and `ddr4_ctrl`)
does as seen from outside: the DMA engine on its AXI port and host
software on its BAR registers. How it is built is in the
[micro-architecture](mas.md); the memory hardware and the PHY interface
are in [4.3 EMIF PHY and AFI](emif.md).

## 4.1.1 Overview

### 4.1.1.1 Purpose and features

- 8 GB of on-board DDR4 (channel comp0, DDR4-2666, 64 data bits) as DMA
  local memory, at local address `0x2_0000_0000`
- **Own DDR4 controller** on Intel's EMIF hard PHY (PHY-only mode, AFI):
  open-page policy, one 64 B burst per afi cycle across bank groups, up to
  24 reads in flight, refresh every 7.5 us
- **AXI slave port** for the DMA engine (any DMA width 64-1024 bits),
  partial writes through the DDR4 data mask
- **BAR registers** (`0x9000`): status, calibration, single 64 B bursts,
  and a pattern test over any range of the 8 GB with error reporting
- Sustained 19.1 GB/s in the pattern test (90 % of the 21.3 GB/s peak)

### 4.1.1.2 Block diagram

```
 DMA local port (bit 33 = 1)        BAR0 0x9000 (64-bit)
        │ AXI, DMA_DATA_W                │
 ┌──────▼─────────┐   core clock  ┌──────▼──────────────────┐
 │ ddr_axi        │               │ registers (p_*, q_*)     │
 │ AXI -> 64 B    │               └──────┬──────────────────┘
 │ lines, FIFOs   │      ──── clock crossing (500 / 333 MHz) ────
 └──────┬─────────┘               ┌──────▼──────────────────┐
        │ line requests / data    │ job engine (pattern,     │
        └──────────► request mux ◄┤ single bursts, checker)  │
                         │        └─────────────────────────┘
                 ┌───────▼────────┐    afi_clk
                 │ ddr4_ctrl      │
                 └───────┬────────┘
                         │ AFI (quarter rate)
                 EMIF hard PHY (emif_phy + emif_cal) ─► DDR4 8 GB
```

### 4.1.1.3 Not supported

| Item | Note |
|------|------|
| ECC | the 9th byte lane is written as 0 and not checked |
| Channel comp1, RDIMM sockets | not connected |
| Direct BAR access to DDR4 bytes | only 64 B bursts through registers (debug) or DMA |
| Several DMA transactions in flight on the port | one at a time (the DMA engine never overlaps them) |
| Row address bit 16 | not decoded on this channel: 16 row bits, 8 GB (measured, `ddr sweep`) |

## 4.1.2 Parameters

| Parameter | Default | Meaning |
|-----------|---------|---------|
| `DW` | 512 (`DMA_DATA_W`) | DMA port data width, 64..1024 |
| `RD_TIMEOUT` | 255 | afi cycles a read may wait for data before it is answered with all ones and a timeout flag |
| `WIN_LOG2` | 20 | core-cycle window of the afi_clk frequency counter |

Timing parameters of the controller (afi cycles, DDR4-2666 preset):
[4.2.3.4](mas.md#4234-timing-rules).

## 4.1.3 Interfaces

### 4.1.3.1 DMA port (AXI slave, core clock)

| Field | Use |
|-------|-----|
| `awaddr` / `araddr` [33:0] | local address; bits 32:0 are the byte in the 8 GB (`top` routes bit 33 = 1 here) |
| `awlen` / `arlen` | beats - 1, INCR, full beats of `DW / 8` bytes |
| `wstrb` | any pattern; a partial 64 B line is written with the data mask |
| `bresp` / `rresp` | always OKAY |

- **Writes:** W beats are merged into 64 B lines; B is returned once the
  last line is queued (posted). A later read is queued behind the writes,
  so it sees their data.
- **Reads:** the burst is split into lines, at most 16 in flight; data
  returns in order.
- **Reset:** a core reset (vfio open) while the DDR4 side runs leaves no
  stale lines: both FIFO sides reset when either reset asserts; reads in
  flight across the reset are dropped.

### 4.1.3.2 Line address map

A 64 B line (byte address / 64) maps to the DDR4 address as

| Line bits | DDR4 |
|-----------|------|
| [1:0] | bank group |
| [8:2] | column [9:3] |
| [10:9] | bank |
| [26:11] | row |

so consecutive lines rotate bank groups (back-to-back bursts at tCCD_S)
and stay in one row for 512 lines (32 KB).

### 4.1.3.3 BAR slave (core clock)

64-bit AXI-Lite style, one access at a time, BAR0 `0x9000-0x9FFF`.

### 4.1.3.4 EMIF / AFI

Status inputs (`pll_locked`, `local_reset_done`, `local_cal_success` /
`fail`, asynchronous) and the AFI of the PHY on `afi_clk`
([4.3.3](emif.md#433-afi-interface-generated-quarter-rate)).

## 4.1.4 Registers (BAR0 `0x9000`)

### 4.1.4.1 Summary

| Offset | Register | Access | Content |
|--------|----------|--------|---------|
| `0x000` | `STATUS` | RO | see 4.1.4.2 |
| `0x008` | `CMD` | RW | write: 1 burst write, 2 burst read, 3 pattern test (write then read), 4 pattern write, 5 pattern read / check; ignored while busy; reads the last command |
| `0x010` | `ADDR` | RW | burst address: [6:0] column[9:3], [8:7] bank group, [10:9] bank, [27:11] row |
| `0x018` | `COUNT` | RW | pattern: bursts |
| `0x020` | `START` | RW | pattern: first burst (line index, 4.1.3.2) |
| `0x028` | `SEED` | RW | pattern seed |
| `0x030` | `ERRCNT` | RO | failing bursts of the last job |
| `0x038` | `ERRIDX` | RO | first failing burst |
| `0x040` | `WRCYC` | RO | afi cycles of the write phase |
| `0x048` | `RDCYC` | RO | afi cycles of the read phase |
| `0x050` | `AFIFREQ` | RO | afi_clk cycles per 2^`WIN_LOG2` core cycles |
| `0x058` | `REFCNT` | RO | refreshes since calibration |
| `0x060` | `PORTWR` | RO | 64 B lines written for the DMA port |
| `0x068` | `PORTRD` | RO | 64 B lines read for the DMA port |
| `0x100` | `WBUF` | RW | 8 QWs written by `CMD` 1 |
| `0x140` | `RBUF` | RO | 8 QWs read by `CMD` 2, or the read data of the first failing burst |
| `0x180` | `EBUF` | RO | expected data of the first failing burst |

Parameter writes (`ADDR`, `COUNT`, `START`, `SEED`, `WBUF`) are ignored
while busy.

### 4.1.4.2 `STATUS` (0x000)

| Bits | Field |
|------|-------|
| 0 | `pll_locked` |
| 1 | `local_reset_done` |
| 2 | `local_cal_success` |
| 3 | `local_cal_fail` |
| 4 | `afi_cal_success` |
| 5 | `afi_cal_fail` |
| 6 | `ready`: calibrated and all banks precharged; jobs start only then |
| 8 | `busy`: a job runs |
| 9 | `error`: errors or a read timeout in the last job |
| 10 | `read timeout` |
| 21:16 | `afi_wlat` (write latency from calibration, 2 on hardware) |

## 4.1.5 Operation

### 4.1.5.1 Jobs

1. Wait for `STATUS.ready`.
2. Write the parameters, then `CMD`.
3. Poll `STATUS.busy` until 0, then read the results.

| `CMD` | Job |
|-------|-----|
| 1 | write `WBUF` to the burst at `ADDR` |
| 2 | read the burst at `ADDR` into `RBUF` |
| 3 | write `COUNT` pattern bursts from `START`, then read and check them |
| 4 / 5 | the write or the read / check phase alone (data survives across jobs) |

Pattern QW j of burst i: a mix of i, j and `SEED`, so a burst read from a
wrong address or lane differs in many bits. A BAR job has priority: the
DMA port waits while a job runs.

### 4.1.5.2 Refresh

Every 7.5 us (tREFI 7.8 us) the controller precharges all banks and
issues a refresh, with priority over requests. `REFCNT` counts them.

## 4.1.6 Performance

Build 0x3C, afi_clk 334.1 MHz (MB/s, NUMA-pinned host tool):

| Path | Throughput |
|------|------------|
| Pattern test write / read + check, 1 MB - 8 GB | 19100 / 19150 (90 % of 21.3 GB/s) |
| C2H from DDR4, 1 MB / 16 MB | 3135 / 3152 (equal to C2H from the local RAM) |
| H2C to DDR4, 1 MB / 16 MB | 628 / 625 (limited by one host read outstanding) |

A row miss costs tRP + tRCD (about 27 ns) because requests are served in
order; sequential traffic misses once per 32 KB.
