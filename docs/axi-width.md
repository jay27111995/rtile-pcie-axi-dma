# Configurable DMA Datapath Width (v5, after build 0x21)

The DMA datapath (DMA engine local and host ports, the bridge's host-side
AXI port, the local RAM) has a configurable data width, `DMA_DATA_W`:
64, 128, 256, 512 or 1024 bits, default 512. BAR access (host to the
registers and the RAM) stays 64-bit. Measurements are in
[Performance](performance.md); this page holds the design.

## Why

With 64-bit AXI at 500 MHz each 512 B chunk is copied twice at 8 B per
cycle (local RAM -> DMA buffer -> bridge for C2H, the reverse for H2C):
2 x 64 beats = 256 ns per chunk, about 2 us of a 4 KB C2H transfer
(3.27 us on build 0x21). At 512 bits the copies take 2 x 8 beats = 32 ns.

## Setting the width

| Where | How |
|-------|-----|
| Quartus build | `./build_fpga.sh <rev_id> [width]`, default 512; adds `VERILOG_MACRO "DMA_DATA_W=<width>"` to the build's qsf. The SOF name includes `-w<width>` |
| `fpga/axi_bridge_hw.sv` | `` `DMA_DATA_W `` (default 512) -> parameter `DMA_DATA_W` of `top` |
| Simulation | `DMA_W=<width> ./run.sh`, `DMA_W=<width> ./build_sim_server.sh` (default 512) |

Software does not change: register map, `burst_len` and the host tools are
the same for every width.

## Design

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

## Timing at 500 MHz

The first 512-bit builds failed by about 0.2 ns in many places. Pipelining
fixed 64 and 256 bits; 512 bits needed banked buffers (0x2D) and a
reset-free RAM read address (0x2E). All fixes keep the function:

| Build | Width | Setup | Recovery | Fix that followed |
|-------|-------|-------|----------|-------------------|
| 0x22 | 64 | -0.076 ns | +0.361 | chunk limits and beat count in one cycle -> `CALC_BEATS` state (one cycle per chunk) |
| 0x23 | 512 | -0.309 ns | -0.072 ns | as 0x22; recovery: the core reset reached thousands of new wide data registers -> data-only registers (R / W beats, CplD stage, BAR CplD buffer) without reset |
| 0x24 | 64 | +0.003 ns | +0.417 | met |
| 0x25 | 512 | -0.230 ns | +0.210 | ~40 path groups at -0.17 .. -0.23 ns (grouped with `quartus_sta`): `rx_st_ready` from registers only (`dma_block_r`); R beat gather with per-lane index registers and a registered "QWs needed"; DMA scatter row / lane per entry and gather positions per lane in registers; CplD counts for the header and continuation beats computed in parallel, the tag compare only selects |
| 0x26 | 512 | -0.054 ns | +0.232 | chunk limits: two registered halves combined a cycle later (`CALC_MIN`), `last_chunk` registered (removal -0.013 ns on the same register) |
| 0x28 | 512 | -0.071 ns | +0.295 | CplD stage registers (data, pointer, count, mask) load every cycle, only `cplw_valid` is qualified |
| 0x2A | 512 | -0.119 ns | +0.245 | 1127 paths in 194 groups at -0.07 .. -0.12 ns, including Intel IP internals and RX FIFO RAM outputs: routing congestion from the wide lane muxes (each of the four 64-entry QW buffers has an 8:1 lane select per entry and a 64:1 select per lane). Not fixed by more stages |
| 0x2B | 64 | +0.067 ns | +0.532 | met (hold +0.001 ns), same RTL as 0x2A |
| 0x2C | 256 | 0.000 ns | +0.273 | met (hold +0.005 ns), same RTL. The widest width that closes with the per-entry lane muxes -> banked, lane-aligned buffers (DMA engine and bridge MRd buffer, see Design) |
| 0x2D | 512 | +0.027 ns | -0.031 ns | setup met, congestion gone. Recovery: 976 endpoints, all from the DMA reset synchronizer to the `bmem` block RAMs. Quartus folds the read-address register `brow` into the RAM and keeps its async clear, so one reset reaches every RAM port -> `brow` in its own block without reset (loaded at the end of each read, before the first gather) |
| **0x2E** | **512** | **+0.011 ns** | +0.496 | **met** (hold +0.018 ns, removal +0.164 ns) |
| **0x2F** | **64** | **+0.138 ns** | +0.410 | **met** (hold +0.017 ns, removal +0.194 ns), same RTL as 0x2E (0x2B: +0.067 ns) |
| **0x30** | **256** | **+0.110 ns** | +0.370 | **met** (hold +0.013 ns, removal +0.163 ns), same RTL as 0x2E (0x2C: 0.000 ns) |

## Tests

| Test | Coverage |
|------|----------|
| `DMA_W=<w> ./run.sh` | the 31 integration tests at any width; 64 and 512 in the regular runs, 128 / 256 / 1024 checked once |
| tb_rtile test 31 | host lane 0-7 x local lane 0-7, byte offsets 0 / 3, 1 B - 1000 B, both directions; write-back record in all 8 lanes. A mutation (H2C local writes rotated by the host lane) fails at 512 and passes at 64, as expected |
| Lint | full design at 64, 128, 256, 512, 1024 (`--unroll-count 256`: the RAM byte loop at 1024 bits has 128 iterations) |
