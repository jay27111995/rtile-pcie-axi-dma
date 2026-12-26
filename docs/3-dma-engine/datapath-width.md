# 3.3 DMA Datapath Width

The DMA datapath (DMA engine local and host ports, the bridge's host-side
AXI port, the local RAM) has a configurable data width, `DMA_DATA_W`:
64, 128, 256, 512 or 1024 bits, default 512. BAR access (host to the
registers and the RAM) stays 64-bit. Measurements are in
[9. Performance](../9-performance.md); this page holds the design.

## 3.3.1 Why

With 64-bit AXI at 500 MHz each 512 B chunk is copied twice at 8 B per
cycle (local RAM -> DMA buffer -> bridge for C2H, the reverse for H2C):
2 x 64 beats = 256 ns per chunk, about 2 us of a 4 KB C2H transfer
(3.27 us on build 0x21). At 512 bits the copies take 2 x 8 beats = 32 ns.

## 3.3.2 Setting the width

| Where | How |
|-------|-----|
| Quartus build | `./build_fpga.sh <rev_id> [width]`, default 512; adds `VERILOG_MACRO "DMA_DATA_W=<width>"` to the build's qsf. The SOF name includes `-w<width>` |
| `fpga/axi_bridge_hw.sv` | `` `DMA_DATA_W `` (default 512) -> parameter `DMA_DATA_W` of `top` |
| Simulation | `DMA_W=<width> ./run.sh`, `DMA_W=<width> ./build_sim_server.sh` (default 512) |

Software does not change: register map, `burst_len` and the host tools are
the same for every width.

## 3.3.3 Design

- **Units:** chunks and `burst_len` stay in QWs (8 B), 1-64 (512 B), for any
  width. A beat holds Q = `DMA_DATA_W` / 64 QWs.
- **Lanes:** an AXI burst starts at its own address; lane j of beat k holds
  chunk QW `k*Q + j - off`, `off` = (QW address) mod Q of that side. Host
  and local addresses only need the same byte offset in 8 bytes (as before),
  so they can sit in different lanes. The DMA engine keeps the chunk in a
  banked buffer in source-lane order, `bmem[Q][NR]`: one bank per lane,
  one row per beat, NR = 64 / Q + 1 rows (64 when Q = 1):
  - scatter (AXI R beat -> buffer): beat k is written as row k, lane j into
    bank j; no lane select
  - gather (buffer -> AXI W beat): with d = source lane offset - destination
    lane offset, lane j reads bank `rsel[j] = (j + d) mod Q`; bank b is read
    at row `brow[b]` = beat + `bofs[b]` (`bofs` in -1..1). `rsel` and `bofs`
    are set once per chunk (`CALC_BEATS`), `brow` counts up by one per beat
  - lanes outside the chunk get strobe 0 (per-lane chunk position `gp`)
  - the first / last byte strobes of the transfer apply to chunk QW 0 /
    n-1, whatever lane they are in
  - Quartus maps the banks to block RAM; `brow` is the RAM read address and
    has no reset (see 0x2D below)
- **Exact length:** the DMA engine puts the chunk's QW count on `aruser` /
  `awuser` (7 bits). The bridge uses it for the MRd / MWr length, so TLPs
  are the same as with 64-bit AXI and no host bytes outside the transfer
  are read. A master that leaves `*user` at 0 gets full beats
  (`(len + 1) * Q` QWs, at most 64).
- **Bridge:** the MRd buffer is kept in host-lane order: entry
  q = request QW + `off`, so R beat k is row k (entries k*Q .. k*Q+Q-1),
  `MAXB / Q + 1` rows. A beat is sent once all its QWs that belong to the
  request are written. A CplD beat (up to 4 QWs) is written straight into
  banks: for Q >= 4 each bank takes at most one QW of a beat, and its
  lane, row and valid bit are computed one stage ahead; for Q < 4 a
  per-entry write mask is used. W beats are scattered into the MWr buffer
  with a fixed lane per entry; First/Last DW BE come from the strobes of
  the first and last QW.
- **Write-back record:** one QW, replicated on all lanes, strobes on the
  lane of `wb_addr`.
- **Local RAM:** `axi_ram` with `DATA_W = DMA_DATA_W`, depth 4096 / (W/8),
  still 4 KB. BAR access: write data replicated, strobes shifted to the
  QW lane of the address; read data taken from the lane captured with the
  read address.
- **AXI master sniffer:** logs the lowest 64-bit lane of the DMA host port
  and the burst length in beats of the configured width.
- **With 64 bits** (Q = 1, off = 0) the logic reduces to v5.

## 3.3.4 Timing at 500 MHz

The first 512-bit builds failed by about 0.2 ns in many places. Pipelining
fixed 64 and 256 bits; 512 bits needed banked buffers (0x2D) and a
reset-free RAM read address (0x2E). Builds 0x2E (512), 0x2F (64) and 0x30
(256) meet timing with the same RTL. Build by build:
[A.2](../appendix/a-build-history.md#a2-dma-datapath-width-builds-0x22-0x30).

## 3.3.5 Tests

| Test | Coverage |
|------|----------|
| `DMA_W=<w> ./run.sh` | the 31 integration tests at any width; 64 and 512 in the regular runs, 128 / 256 / 1024 checked once |
| tb_rtile test 31 | host lane 0-7 x local lane 0-7, byte offsets 0 / 3, 1 B - 1000 B, both directions; write-back record in all 8 lanes. A mutation (H2C local writes rotated by the host lane) fails at 512 and passes at 64, as expected |
| Lint | full design at 64, 128, 256, 512, 1024 (`--unroll-count 256`: the RAM byte loop at 1024 bits has 128 iterations) |
