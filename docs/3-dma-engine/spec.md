# 3.1 DMA Engine: Specification

What the DMA engine (`rtl/dma_engine.sv`) does as seen from outside: host
software and the integrating design. How it is built inside is in the
[micro-architecture](mas.md).

## 3.1.1 Overview

### 3.1.1.1 Purpose and features

The engine copies bytes between host memory (through the PCIe bridge) and
local memory on the FPGA (the 4 KB on-chip RAM or the 8 GB DDR4).

- Two directions: **H2C** (host to card) and **C2H** (card to host)
- Byte-exact lengths, 1 byte up to 2^32 - 1 bytes (local RAM: up to 4 KB);
  4 GB - 1 to and from DDR4 hardware-verified (0x3E)
- Transfers split into chunks of up to 512 bytes, one PCIe request each,
  never crossing a 4 KB host address boundary
- H2C keeps up to `MAX_RD` host reads in flight (read-ahead)
- Completion by polling, MSI-X interrupt, or a record written to host memory
- Configurable datapath width (64 to 1024 bits)

### 3.1.1.2 Block diagram

```mermaid
flowchart TB
    REGS["BAR0 0x0000<br/>registers"]
    subgraph E[dma_engine]
        CTL[registers, start, completion]
        H2C[dma_h2c]
        C2H[dma_c2h]
    end
    BR["host port<br/>to the bridge: MRd / MWr TLPs"]
    LOC["local port<br/>local RAM or DDR4: AXI bursts"]
    REGS --> CTL
    CTL --> H2C
    CTL --> C2H
    H2C <--> BR
    C2H <--> BR
    H2C <--> LOC
    C2H <--> LOC
```

### 3.1.1.3 Not supported

- **More than one transfer at a time:** one transfer runs; there is no
  queue of jobs (see 3.1.7.2).
- **Scatter-gather:** each transfer is one contiguous host range and one
  contiguous local range.
- **Different byte offsets:** host and local address must have the same
  offset inside 8 bytes (see 3.1.5.2).
- **Error responses:** AXI `bresp` / `rresp` are not checked.

## 3.1.2 Parameters

### 3.1.2.1 `DW`: datapath width

Data width of the local and host ports in bits: 64, 128, 256, 512 or 1024
(set by `DMA_DATA_W` in `top`, default 512). A beat carries `DW / 64`
QWs (8-byte words). The register interface stays 64-bit.

| Where | How |
|-------|-----|
| Quartus build | `./build_fpga.sh <rev_id> [width]`, default 512; adds `VERILOG_MACRO "DMA_DATA_W=<width>"` to the build's qsf; the SOF name includes `-w<width>` |
| `fpga/axi_bridge_hw.sv` | `` `DMA_DATA_W `` (default 512) -> parameter `DMA_DATA_W` of `top` |
| `top` | passes it to the DMA engine (`DW`), the bridge's host port (`M_DATA_W`) and the local RAM (`DATA_W`) |
| Simulation | `DMA_W=<width> ./run.sh`, `DMA_W=<width> ./build_sim_server.sh` |

Software does not change with the width: register map, `burst_len` and
the host tools are the same. 64, 256 and 512 bits are hardware-verified
(builds 0x2F, 0x30, 0x2E); 1024 runs in simulation only.

### 3.1.2.2 `DEFAULT_BURST_LEN`

Chunk size after reset in QWs: 64 (512 bytes).

### 3.1.2.3 `MAX_RD`: host reads in flight

H2C host reads issued ahead of the local writes: a power of 2 from 1 to
64 (set by `DMA_MAX_RD` in `top`, default 1; the same value sizes the
bridge's read slots, bridge spec 2.1.5.1). Read back in the PCIe status
page `CAPS` (`0xA010`, bridge spec 2.1.7).

| Where | How |
|-------|-----|
| Quartus build | `./build_fpga.sh <rev_id> [width] [max_reads]`, default 1; adds `VERILOG_MACRO "DMA_MAX_RD=<n>"`; the SOF name includes `-rd<n>` |
| `fpga/axi_bridge_hw.sv` | `` `DMA_MAX_RD `` (default 1) -> parameter `DMA_MAX_RD` of `top` |
| Simulation | `DMA_RD=<n> ./run.sh`, `DMA_RD=<n> ./build_sim_server.sh` |

Software does not change: a transfer behaves the same, only faster.

## 3.1.3 Interfaces

### 3.1.3.1 Register slave

AXI-Lite style, 64-bit data, one access at a time, BAR0 offsets
`0x00`-`0x38` (see 3.1.4). Unknown offsets read `0xDEAD_DEAD`; writes to them
are ignored.

### 3.1.3.2 Local master

AXI4 master, `DW` bits, 34-bit address, to the local memories.

| Local address | Target |
|---------------|--------|
| bit 33 = 0 | 4 KB local RAM; only bits 11:0 are used, so other addresses alias into the 4 KB |
| bit 33 = 1 | DDR4 channel 0, byte = address - `0x2_0000_0000` (8 GB) |

### 3.1.3.3 Host master

AXI4 master, `DW` bits, 64-bit address, to the PCIe bridge. One AXI burst
becomes one PCIe request (MRd for reads, MWr for writes). `aruser` /
`awuser` (7 bits) carry the exact number of QWs of the request (1-64),
since a beat can be partly used.

### 3.1.3.4 Interrupt request

`irq_req`: one-cycle pulse to the MSI-X block, vector 0 (see 3.1.6.2).

### 3.1.3.5 AXI features used

| Feature | Use |
|---------|-----|
| Burst type | INCR only |
| Burst size | always the full beat (`DW / 8` bytes) |
| Burst length | up to `512 / (DW / 8)` beats, plus one when the chunk starts inside a beat (`DW` > 64): at most 64 beats at 64 bits, 9 at 512 bits |
| Outstanding transactions | one per port |
| Write order | address (AW) before data (W) on the host port |
| Write strobes | used for the first and last bytes of a transfer, and for unused lanes |
| Responses | waited for, but `bresp` / `rresp` not checked |

## 3.1.4 Register map

### 3.1.4.1 Summary

<!-- regs:dma -->
<!-- Generated by regs/gen_regs.py from regs/bar0.rdl. Do not edit. -->

| Offset | Register | Access | Reset | Fields |
|--------|----------|--------|-------|--------|
| `0x000` | `ctrl` | RW; `start` cleared by hardware | 0x0 | [0] `start`: 1 starts a transfer; cleared by hardware when it starts. Written while busy: stays 1 and starts when the engine is free; [1] `dir`: 0 = H2C, 1 = C2H; sampled at start; [2] `irq_en`: 1 = MSI-X vector 0 on completion; [3] `wb_en`: 1 = completion record to wb_addr; [4] `align64`: 1 = the first chunk ends on a 64-byte host boundary |
| `0x008` | `status` | RO; `done` read clears | 0x0 | [0] `busy`: a transfer, or its completion record, is in progress; [1] `done`: a transfer has finished since the last read of status; reading clears it; [2] `error`: the last start was refused (spec 3.1.7.1); cleared by the next accepted start |
| `0x010` | `host_addr` | RW | 0x0 | [63:0] `addr`: host byte address, sampled at start |
| `0x018` | `local_addr` | RW | 0x0 | [33:0] `addr`: local byte address; bit 33 selects the DDR4 (spec 3.1.3.2) |
| `0x020` | `length` | RW | 0x0 | [31:0] `bytes`: transfer length in bytes, 1 to 2^32 - 1 |
| `0x028` | `burst_len` | RW | 0x40 | [7:0] `qws`: maximum chunk size in QWs, clamped to 1..64 |
| `0x030` | `wb_addr` | RW | 0x0 | [63:0] `addr`: host address of the 8-byte completion record |
| `0x038` | `wb_seq` | RO | 0x0 | [31:0] `count`: finished transfers (refused starts included), wraps after 2^32 |
| `0x040` | `perf_busy` | RO | 0x0 | [47:0] `cycles`: cycles an engine ran |
| `0x048` | `perf_src_wait` | RO | 0x0 | [47:0] `cycles`: the engine waits for source data (rready, no rvalid) |
| `0x050` | `perf_src_held` | RO | 0x0 | [47:0] `cycles`: the engine holds source data back (rvalid, no rready: W queue full) |
| `0x058` | `perf_dst_w` | RO | 0x0 | [47:0] `cycles`: destination W stalled (wvalid, no wready) |
| `0x060` | `perf_dst_aw` | RO | 0x0 | [47:0] `cycles`: destination AW stalled (awvalid, no awready) |
| `0x068` | `perf_rd_limit` | RO | 0x0 | [47:0] `cycles`: the read issuer has a chunk ready but its reads in flight are at the limit (H2C MAX_RD, C2H LRD) or wait for the local target to change |
| `0x070` | `perf_ddr_lines` | RO | 0x0 | [47:0] `cycles`: the DDR4 port (ddr_axi) has lines to request but its lines in flight are at RD_MAX or the request FIFO is full |

<!-- /regs:dma -->

### 3.1.4.2 `ctrl` (0x00)

| Bits | Field | Access | Description | Sampled |
|------|-------|--------|-------------|---------|
| 0 | `start` | RW, self-clearing | 1 starts a transfer. Cleared by hardware when it starts. Written while busy: stays 1 and the transfer starts when the engine is free | - |
| 1 | `dir` | RW | 0 = H2C, 1 = C2H | at start |
| 2 | `irq_en` | RW | 1 = MSI-X vector 0 on completion | at completion |
| 3 | `wb_en` | RW | 1 = completion record to `wb_addr` | at completion |
| 4 | `align64` | RW | 1 = the first chunk ends on a 64-byte host boundary | per chunk |
| 31:5 | - | RO | reserved, write 0 | - |

### 3.1.4.3 `status` (0x08)

| Bits | Field | Description |
|------|-------|-------------|
| 0 | `busy` | a transfer, or its completion record, is in progress |
| 1 | `done` | a transfer has finished since the last read of `status`; reading `status` clears it |
| 2 | `error` | the last start was refused (see 3.1.7.1); cleared by the next accepted start |

### 3.1.4.4 `host_addr`, `local_addr`, `length` (0x10, 0x18, 0x20)

Host byte address (64 bits), local byte address (34 bits, see 3.1.3.2) and
length in bytes (32 bits). Sampled at start.

### 3.1.4.5 `burst_len` (0x28)

Maximum chunk size in QWs. Written values are clamped: 0 becomes 1,
values above 64 become 64.

| Value | Chunk |
|-------|-------|
| 64 | 512 bytes (default) |
| 16 | 128 bytes |
| 4 | 32 bytes |

### 3.1.4.6 `wb_addr`, `wb_seq` (0x30, 0x38)

`wb_addr`: host address of the 8-byte completion record (see 3.1.6.3).
`wb_seq`: number of finished transfers (refused starts included); counts
up by one per transfer and wraps after 2^32.

The TX credit status registers that used to sit at `0x40` / `0x48` (up
to build 0x3E) belong to the PCIe bridge and are now at BAR0 `0xA000`
([2.1.7](../2-pcie-bridge/spec.md#217-tx-credits)).

## 3.1.5 Operation

### 3.1.5.1 Starting a transfer

1. Wait until the previous transfer has finished (see 3.1.6).
2. Write `host_addr`, `local_addr` and `length`.
3. Optionally write `wb_addr` and `burst_len`.
4. Write `ctrl` with `start` = 1 and the wanted `dir`, `irq_en`, `wb_en`,
   `align64`.

### 3.1.5.2 Rules

| Rule | If broken |
|------|-----------|
| `host_addr[2:0]` = `local_addr[2:0]` | start refused (see 3.1.7.1) |
| `length` > 0 | `start` is cleared, nothing happens, no completion |
| previous transfer finished | see 3.1.7.2 |
| local RAM: `local_addr[11:0] + length` <= 4096 | not supported: addresses past 4 KB alias into the RAM |

### 3.1.5.3 Chunks on PCIe

A transfer is split into chunks; each chunk is one PCIe request (MRd for
H2C, MWr for C2H) and one AXI burst on the local port. The chunk size is
the smallest of:

1. `burst_len` QWs
2. the QWs left in the transfer
3. the QWs to the next 4 KB host boundary (PCIe Base Spec 6.0 2.2.7)
4. with `align64`, for a chunk starting inside a 64-byte block: the QWs
   to the end of that block

Example: 2000 bytes at host `0x1F00`: 256 + 512 + 512 + 512 + 208 bytes.

## 3.1.6 Completion

A transfer is complete when its data has been moved and, with `wb_en`,
its record has been written. Then `status.done` is set and, with
`irq_en`, the interrupt is sent.

### 3.1.6.1 Polling

Read `status` until `done` = 1. Reading `status` clears `done`, so read it
once before starting to clear an old `done`.

### 3.1.6.2 Interrupt

With `irq_en`: one MSI-X message on vector 0 per transfer, sent after
`done` is set.

### 3.1.6.3 Completion record

With `wb_en`: one 8-byte write to `wb_addr` after the data.

| Bits | Field |
|------|-------|
| 63:32 | `wb_seq` after this transfer |
| 31:3 | 0 |
| 2 | error (start refused) |
| 1 | `dir` |
| 0 | 1 |

To recognize the new record: read `wb_seq` before the start (value N),
clear the record, and wait for a record with sequence N + 1.

### 3.1.6.4 Order of events

1. Data moved: C2H data written to the host (posted), or H2C data
   written to local memory (write response received)
2. With `wb_en`: record handed to the bridge; for C2H it follows the data
   writes on the link (posted ordering)
3. `status.done` set, `busy` cleared
4. With `irq_en`: MSI-X message

## 3.1.7 Errors and undefined behaviour

### 3.1.7.1 Refused start

If `host_addr[2:0]` != `local_addr[2:0]` at start, no data is moved.
The transfer completes at once with `status.error` = 1, with the
interrupt and record as requested (record bit 2 = 1).

### 3.1.7.2 Register writes while busy

Writes are always accepted.

| Written while busy | Effect on the running transfer |
|--------------------|--------------------------------|
| `host_addr`, `local_addr`, `length`, `ctrl.dir` | none (sampled at start) |
| `ctrl.irq_en`, `ctrl.wb_en`, `wb_addr` | used for the running transfer's completion |
| `ctrl.align64`, `burst_len` | used for its remaining chunks |
| `ctrl.start` = 1 | the next transfer starts when this one finishes, with the register values at that moment |

Software should wait for completion before writing any register.

## 3.1.8 Performance

### 3.1.8.1 Measured

512-bit datapath, 512-byte chunks, NUMA-pinned host tool, CPU at the
`performance` governor ([9. Performance](../9-performance.md)).

| Transfer | Build | Time | Throughput |
|----------|-------|------|------------|
| C2H 4 KB, local RAM to host | 0x2E | 1.31 us | 3127 MB/s |
| H2C 4 KB, host to local RAM | 0x2E | 6.70 us | 611 MB/s |
| C2H 1-16 MB, DDR4 to host | 0x3C | 0.33 ms per MB | 3135-3152 MB/s |
| H2C 1-16 MB, host to DDR4 | 0x3C | 1.67 ms per MB | 625-628 MB/s |
| H2C 1 MB - 4 GB, host to DDR4, 8 reads in flight | 0x42 | 0.25-0.26 ms per MB | 3801-4173 MB/s |
| H2C 1 MB - 4 GB, host to DDR4, 32 reads in flight | 0x4D | 0.099-0.104 ms per MB | 9651-10105 MB/s |
| H2C 1 MB - 4 GB, host to DDR4, streaming (v8), 32 reads in flight | 0x58 | 0.074-0.094 ms per MB | 10649-13497 MB/s |
| H2C 1 MB - 4 GB, host to DDR4, streaming (v8), 64 reads in flight | 0x57 | 0.071-0.084 ms per MB | 11974-14100 MB/s |
| H2C 4 KB, host to local RAM, streaming (v8), 64 reads | 0x57 | 1.91 us | 2148 MB/s |
| C2H 1 MB - 4 GB, DDR4 to host, read-ahead (v8) | 0x5B | 0.085-0.090 ms per MB | 11163-11759 MB/s |
| C2H 4 KB, local RAM to host, read-ahead (v8) | 0x5B | 1.29 us | 3168 MB/s |
| H2C 1 MB - 4 GB, host to DDR4, CplDs in every TX state (v8), 64 reads | 0x5F | 0.063-0.082 ms per MB | 12251-15941 MB/s |
| C2H 1 MB - 4 GB, DDR4 to host, 32 DDR4 lines in flight (v8) | 0x5F | 0.061-0.085 ms per MB | 11775-16376 MB/s |
| C2H 1 MB - 4 GB, DDR4 to host, bridge AW queue (v8) | 0x63 | 0.052-0.084 ms per MB | 11925-19101 MB/s |

Completion latency, 4 KB H2C (0x2E): polling 6.79 us, record 6.70 us,
interrupt 10.08 us.

### 3.1.8.2 Limits

| Limit | Cause |
|-------|-------|
| H2C | `MAX_RD` = 1: one host read outstanding, each 512-byte chunk waits about 0.8 us for the host's completions (about 630 MB/s). 8 / 16 / 32 reads in flight: 3801 / 6993 / 10062 MB/s at 16 MB (0x42 / 0x47 / 0x4D, [9.4.12](../9-performance.md#9412-design-v7-host-reads-in-flight-builds-0x41-0x4d)); at 32 the one chunk buffer, which serialised R beats and local writes, was the limit. v8 streams: 13210 / 14018 MB/s with 32 / 64 reads (0x58 / 0x57, [9.4.14](../9-performance.md#9414-design-v8-h2c-streaming-builds-0x51-0x58)); at 64 the bridge's RX path, which takes beats only while TX idles, is the likely limit |
| DDR4 paths | the controller sustains 19.1 GB/s ([4.1](../4-ddr4/spec.md)); C2H from DDR4 with read-ahead 11732 MB/s on 0x5B (16 lines in flight), 16376 MB/s at 4 GB - 1 on 0x5F (32 lines, [9.4.16](../9-performance.md#9416-design-v8-rx-in-every-tx-state-ddr4-reads-in-block-ram-builds-0x5d-0x60)); with the bridge AW queue 19101 MB/s on 0x63, the DDR4 read rate ([9.4.17](../9-performance.md#9417-design-v8-c2h-at-the-ddr4-read-rate-builds-0x61-0x64)) |
| H2C, 64 reads (0x5F) | the bridge's RX path, one 256-bit segment per cycle (16 GB/s): 15941 MB/s at 4 GB - 1 |
| C2H 4 KB | fixed start and completion cost of about 1 us per transfer |
| Link | PCIe Gen4 x16 (host limit), ~31.5 GB/s per direction before TLP overhead |
