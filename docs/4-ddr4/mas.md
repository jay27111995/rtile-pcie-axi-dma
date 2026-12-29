# 4.2 DDR4: Micro-architecture

How the DDR4 block is built. External behavior is in the
[specification](spec.md) ("spec 4.1.x" below), the PHY interface in
[4.3](emif.md).

## 4.2.1 Structure

| Module | File | Clock | Role |
|--------|------|-------|------|
| `ddr_test` | `rtl/ddr_test.sv` | core + afi | BAR registers, job engine, request mux, result registers |
| `ddr_axi` | `rtl/ddr_axi.sv` | core + afi | DMA AXI port to 64 B line requests; request and response FIFOs |
| `ddr_async_fifo` | `rtl/ddr_axi.sv` | both | dual-clock FIFO, gray pointers, register storage |
| `ddr_async_bfifo` | `rtl/ddr_axi.sv` | both | dual-clock FIFO, gray pointers, block RAM storage with a register output buffer (read response, v8) |
| `ddr4_ctrl` | `rtl/ddr4_ctrl.sv` | afi | DDR4 command scheduler on the AFI |

```mermaid
flowchart LR
    subgraph CORE[core clock, 500 MHz]
        direction TB
        REGS["BAR registers<br/>p_* in, q_* out"]
        AXI["ddr_axi<br/>AXI to 64 B lines"]
    end
    subgraph AFI[afi_clk, 333 MHz]
        direction TB
        JOB["job engine<br/>requests jr_*, checker"]
        MUX["request mux<br/>job first, then port"]
        CTRL[ddr4_ctrl]
    end
    PHY[EMIF PHY]
    REGS <-->|"p_* to j_*, results to q_*"| JOB
    AXI <-->|"request FIFO, response FIFO"| MUX
    JOB <-->|"requests, job read data"| MUX
    MUX <-->|"requests, read data in order"| CTRL
    CTRL <-->|AFI| PHY
```

## 4.2.2 `ddr_test`

### 4.2.2.1 Registers (core clock)

- BAR writes and reads are registered first and applied a cycle later
  (timing: the block sits by the EMIF, far from the bridge; build 0x31).
- `p_*` parameters and `req_t` (a toggle per command) cross to the afi
  domain; `p_*` are stable while busy, copied into `j_*` on accept.
- `q_*` results are written in the afi domain while busy and read by the
  core only when idle (`busy = req_t != done_sync`).
- Status bits cross through 2-flop synchronizers (`*_meta`, `*_sync`).
- `AFIFREQ`: an afi-domain counter crosses in gray code; the core takes
  the difference over 2^`WIN_LOG2` core cycles.

### 4.2.2.2 Job engine (afi_clk)

```mermaid
stateDiagram-v2
    [*] --> JS_IDLE
    JS_IDLE --> JS_START: new command and ready
    JS_START --> JS_RUN
    JS_RUN --> JS_DRAIN: all bursts requested
    JS_DRAIN --> JS_RUN: CMD 3, read phase
    JS_DRAIN --> JS_IDLE: done (q_done_t)
```

| State | Action |
|-------|--------|
| `JS_IDLE` | on a new `req_t` and `q_ready`: copy `p_*` to `j_*`, clear results |
| `JS_START` | phase (write unless `CMD` 2 / 5), first index, counts |
| `JS_RUN` | one request per cycle into the job request register `jr_*` (pattern data `pat_burst(idx, seed)` or `WBUF`), as fast as the controller takes them |
| `JS_DRAIN` | wait until the controller is idle and every read has returned; `CMD` 3 then runs the read phase |

Read data of the job is checked as it returns (in order): the expected
burst is `pat_burst(ridx, seed)`; the first failing burst is kept in
`RBUF` / `EBUF` / `ERRIDX`.

### 4.2.2.3 Request mux

- The job request register has priority; the DMA port is served only
  while no job runs (`port_ok = !job && port_valid && port_rst_n`).
- `req_port` tags each request: read data with the tag set goes to the
  `ddr_axi` response FIFO, the rest to the checker.
- `port_pop` = the controller took a port request; `PORTWR` / `PORTRD`
  count them.

## 4.2.3 `ddr4_ctrl`

### 4.2.3.1 Requests and the head register

- Requests (`{bg, ba, row, col, write, data, mask, port}`) enter a
  4-entry FIFO in registers (`ramstyle = "logic"`).
- The oldest request is loaded into the **head register** `h`; only the
  head issues commands (in-order service).
- `h_match` = the head's bank has the head's row open, compared when the
  head loads. It stays exact because a bank's row only changes through
  the head's own ACT, which sets `h_match`. The decision then needs no
  17-bit row compare (build 0x39 failed afi_clk timing by 0.329 ns with
  the FIFO in RAM and the compare in the decision).

### 4.2.3.2 Bank state

16 banks (`{bg, ba}`): `b_open`, `b_row`. Open-page policy: a row stays
open until a request needs another row in that bank, or a refresh.

### 4.2.3.3 Command decision (one per afi cycle, slot 0)

For the head, in this order of conditions:

| Command | When |
|---------|------|
| RD / WR | hit (`b_open && h_match`), tRCD passed, tCCD_S / tCCD_L passed; RD: tWTR_S / tWTR_L passed and fewer than 24 reads in flight; WR: tRTW passed and room in the write-data ring |
| PRE | bank open with another row, tRAS / tRTP / write recovery passed |
| ACT | bank closed, tRP / tRC / tRFC passed, tRRD_S / tRRD_L passed, tFAW (the 4th last ACT is old enough) |

A column command pops the head. Refresh has priority: when due, no new
request commands; PREA once every open bank's PRE conditions hold, then
REF once all ACT counters are 0.

All commands use slot 0 of the 4 AFI slots: RD needs it for
`afi_rdata_en_full`, and one BL8 burst fills one afi cycle of data, so
one column command per cycle is the data-bus limit anyway.

### 4.2.3.4 Timing rules

Each rule is a down-counter in afi cycles (4 memory clocks), set when the
command that starts it issues, checked against 0:

| Counter | Scope | Set by | Parameter (afi cycles) | DDR4-2666 (memory clocks) |
|---------|-------|--------|------------------------|---------------------------|
| `c_col` | bank | ACT | `TRCD` 5 | tRCD 18 |
| `c_pre` | bank | ACT / RD / WR | `TRAS` 11, `TRTP` 3, `WR2PRE` 11 | tRAS 43, tRTP 10, CWL + 4 + tWR = 40 |
| `c_act` | bank | PRE / ACT / REF | `TRP` 5, `TRC` 16, `TRFC` 120 | tRP 18, tRC 61, tRFC 467 |
| `c_rrd_l`, `c_rrd_s` | bank group / all | ACT | `TRRD_L` 2, `TRRD_S` 1 | 6, 4 |
| `c_faw[4]` | all | ACT (ring) | `TFAW` 10 | 40 (x16 part) |
| `c_ccd_l`, `c_ccd_s` | bank group / all | RD, WR | `TCCD_L` 2, `TCCD_S` 1 | 6, 4 |
| `c_wtr_l`, `c_wtr_s` | bank group / all | WR | `WR2RD_L` 9, `WR2RD_S` 7 | CWL + 4 + tWTR_L / tWTR_S = 29 / 23 |
| `c_rtw` | all | RD | `RD2WR` 4 | CL + 4 + 2 - CWL = 11 |

Values are rounded up, most with one cycle of margin. `mx()` keeps the
larger of the running and the new value where several commands set one
counter.

### 4.2.3.5 Write data

- WR pushes data, mask and the cycle (`tick`) into an 8-entry ring.
- The entry leaves `afi_wlat` cycles later (`w_due`) with
  `afi_wdata_valid` and `afi_dqs_burst`; the DQS preamble
  (`afi_dqs_burst = 4'b1000`) goes one cycle before the first beat of a
  run; ODT is on while writes are pending.
- Needs `afi_wlat >= 1` (hardware: 2). `afi_dm_n` bit b*9+k = byte k of
  beat b (1 = written).

### 4.2.3.6 Reads

- RD sets `afi_rdata_en_full` and pushes the request's port tag.
- Data comes back in order with `afi_rdata_valid` (PHY-only mode has no
  `afi_rlat`); each beat pops a tag and leaves as `rsp_*` the next cycle.
- If the oldest read gets no data for `RD_TIMEOUT` cycles it is answered
  with all ones and `rsp_timeout`.

### 4.2.3.7 Initialization and refresh

- After `afi_cal_success`: capture `afi_wlat`, precharge all, `ready`
  after tRP (calibration has already initialized the memory and the mode
  registers).
- Refresh timer every `TREFI` = 2500 afi cycles (7.5 us) once ready.

## 4.2.4 `ddr_axi`

- **Writes:** W beats (any width) merged into 64 B lines with a byte mask;
  a line is queued when the burst leaves it or ends; B after the last line
  is queued.
- **Reads:** the lines covering the burst are queued (at most `RD_MAX` =
  32 in flight, the response FIFO depth); returned lines are sliced into R
  beats (`DW` <= 512) or collected (`DW` = 1024).
- **Reads ahead (v8):** the request side (`rq_line` / `rq_end` /
  `rq_done`) takes the next AR once all lines of the newest burst are
  queued; up to `RPD` = 8 bursts (4 up to 0x61) wait in a queue (`rp_ra`, `rp_beats`)
  for the response side (`ra`, `rbeats`), which loads the next one as soon
  as all beats of the current burst are taken. Back to `A_IDLE` (writes
  accepted again) after the last beat of the last burst. Up to v7 each
  burst waited for the previous one's last R beat, so every 512 B chunk
  paid the full read latency (C2H 3.15 GB/s). Simulation, C2H 64 KB at
  512 bits (`tb_rtile` test 35): one pending burst gave 22 cycles per
  512 B (the DMA port had a request 64 % of the afi cycles), 4 pending
  with 16 lines in flight 14.8, with 32 13.8 (48: no further gain, the
  controller keeps 24 reads in flight). 32 lines in a register FIFO failed
  core timing (0x59), so the response FIFO is a block RAM since 0x5D.
- Request FIFO entries: `{write, line[26:0], data[511:0], mask[63:0]}`,
  depth 16 (registers, `ddr_async_fifo`).
- Response FIFO (`ddr_async_bfifo`): 512-bit lines, 64 deep in M20K, plus
  a 2-entry register buffer. The RAM is read with a registered address
  only for entries whose write pointer has already crossed (2 core
  flops), so a read never meets an entry being written (build 0x35: a
  block RAM read at the write position returned stale lines, which is why
  the FIFOs were registers). The RAM output goes into the register buffer;
  `rdata` / `empty` come from it. No flow control on the write side: the
  lines in flight (at most `RD_MAX`) fit.
- The request FIFO write is registered (the FIFO sits by the EMIF);
  `afull` (fewer than 4 entries free) is registered from the next write
  pointer and leaves room for the registered write, the one decided now
  and the one decided with the one-cycle-old flag (build 0x3B: the
  combinational form failed core timing by 0.186 ns).

## 4.2.5 Clock crossings

| Crossing | Method | SDC (`fpga/ddr_test.sdc`) |
|----------|--------|---------------------------|
| status bits, `req_t`, `q_done_t`, gray counter | 2-flop synchronizers (`*_meta`) | false path to `*_meta*` |
| `p_*` -> `j_*` | stable while a job is accepted | false path `p_*` -> `j_*` |
| `q_*`, `u_ctrl` `wlat_r` / `refcnt` -> BAR read data | stable while the core reads them (idle) | false path to `s_axi_rdata*` |
| FIFO storage | read only after the write pointer has crossed (gray) | false path from `*xmem*` |
| FIFO resets | async assert from the other domain | false path to `crs_n` / `ars_n` |

**Reset:** the core reset (PCIe link reset, for example every vfio open)
and `afi_reset_n` are independent. `ddr_axi` resets both FIFO sides and
its core-side state when either asserts (each synchronized into the other
clock); `port_rst_n` tells the request mux to ignore the port and drop its
responses during the reset. Without this, the two pointers of a FIFO
disagreed after a core reset and stale lines came out (builds 0x35 /
0x36; `tb_ddr` test 10 catches it).

## 4.2.6 Timing decisions

| Decision | Reason (build) |
|----------|----------------|
| BAR request registered in `ddr_test` before decode | 0x31: 50 core endpoints on the BAR read path |
| Signals declared before use | 0x33: Quartus made forward-referenced nets implicit 1-bit wires (warning 16746) |
| FIFO storage in registers, registered FIFO write | 0x34 -5 ps (512-bit data into M20K), 0x36 |
| Head register, FIFO in registers, `h_match` | 0x39 afi_clk -0.329 ns |
| R slice skid entry in `top` loads while empty | 0x3A core -0.006 ns |
| `afull` registered, threshold one lower | 0x3B core -0.186 ns |

0x3C: setup 0.000 ns core, +0.155 ns afi_clk, all summaries pass.

## 4.2.7 Verification

| Feature | Test |
|---------|------|
| Every AFI command against DDR4 timing (tRCD, tRP, tRAS, tRC, tRRD_S/L, tFAW, tCCD_S/L, tWTR_S/L, tRTW, tRTP, write recovery, tRFC, refresh interval), slot 0, AFI write / read timing | `tb/ddr4_model.h`, in all DDR tests |
| Controller alone: open-row streams, one bank group, 40 000 random requests (row misses, turnarounds, partial masks), read timeout, refresh under load, afi_wlat 1 / 2 / 3 | `run_ctrl.sh` (10 checks) |
| Each timing parameter set to 1 is caught (tRC, tRRD_L, tFAW cannot be violated in order) | mutation runs, [6.4](../6-verification.md) |
| Registers, single bursts, pattern test, errors, timeout, AFIFREQ | `run_ddr.sh` (37 checks) |
| DMA port: partial strobes, more lines than the FIFO, read after write, core reset during traffic | `run_ddr.sh` tests 9, 10 |
| DMA to and from DDR through the whole design, 1 B - 64 KB, all widths | `tb_rtile` test 32 |
| Hardware | `ddr status / rw / sweep / test`, `dma_test ddr` ([8.5](../8-build-and-bringup.md#85-hardware-checks)) |
