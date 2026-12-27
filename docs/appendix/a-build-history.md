# A. Build History

Every Quartus build with its timing result and the fix that followed. The
build ID is the PCIe Revision ID (`lspci ... (rev 3c)`). Hardware results
are in [9. Performance](../9-performance.md); the reasons behind each fix
are summarized in the MAS timing sections (2.2.10, 3.2.7, 4.2.6).

## A.1 Core builds (0x0D-0x30)

| Build | Revision | Setup Slack | Notes |
|-------|----------|-------------|-------|
| 0x0D | 9e183aa | - | Baseline |
| 0x0E | b6a816b | -1.621 ns | Expanded sniffers caused timing failure |
| 0x0F | b2bf013 | TBD | Block RAM fix |
| 0x12 | 5692d3c | -1.353 ns | Fails: PCIe sniffer trace RAM in FFs, BAR read return path, reset recovery |
| 0x13 | 907435e | -0.654 ns | Sniffer M20K, registered read return, local reset sync (recovery fixed) |
| 0x14 | 907435e+ | -0.878 ns | axi_ram registered write (did not help: RAM was not inferred as M20K) |
| 0x15 | 907435e+ | +0.083 ns | axi_ram synchronous read -> M20K. First build to close 500 MHz |
| 0x17 | 662ae0a | +0.036 ns | + DMA/bridge bug fixes, write staging removed |
| 0x18 | 662ae0a+ | +0.050 ns | + RX segment FIFO, TX readyLatency adapter |
| 0x19 | 17977b9 | +0.043 ns | + R-Tile credit init fix. **Design v2**, hardware-verified (see above) |
| 0x1A | fe64b94 | +0.017 ns | + MSI-X table, bridge 1-DW/CplD fixes. MSI-X offsets wrong (bytes, IP takes QWORDs) |
| 0x1B | fec3be3 | +0.017 ns | + MSI-X offsets fixed. **Design v3**, hardware-verified (see above) |
| 0x1C | working tree | +0.128 ns | + completion write-back (hold +0.004 ns) |
| 0x1D | 0df0dbe+ | +0.012 ns | + 128 B variable-length TLPs, byte-exact DMA (hold +0.007 ns). **Design v4**, hardware-verified (see above) |
| 0x1E | 75692d7+ | -0.576 ns | + 512 B TLPs, TX credit checks. Fails: combinational credit compare into the TX arbiter and `rx_st_ready` (6165 endpoints) |
| 0x1F | 75692d7+ | -0.205 ns | Credit checks registered. Fails: CplD write into the 64-entry read buffer, TX adapter flags read from RAM (4968 endpoints) |
| 0x20 | 75692d7+ | -0.006 ns | CplD write stage, adapter flags in registers. Fails: read buffer write-enable decode (3 endpoints) |
| 0x21 | 75692d7+ | 0.000 ns | Write-enable mask precomputed from the write pointer (hold +0.012 ns). **Design v5**, hardware-verified (see above). No margin |
| 0x22 | 037d86b+ | -0.076 ns | v5 configurable width, DMA datapath 64-bit. Fails: chunk limits and beat count in one cycle |
| 0x23 | 037d86b+ | -0.309 ns | v5 configurable width, 512-bit. Fails setup (as 0x22) and recovery -0.072 ns (reset fan-out to wide data registers) |
| 0x24 | 037d86b+ | +0.003 ns | v5 configurable width, 64-bit, beat count in its own state. Met (hold +0.009 ns) |
| 0x25 | 037d86b+ | -0.230 ns | v5 configurable width, 512-bit, data registers without reset (recovery +0.210 ns). Fails: wide gather / scatter and RX paths ([details](#a2-dma-datapath-width-builds-0x22-0x30)) |
| 0x26-0x2A | 037d86b+ | -0.054 .. -0.119 ns | v5 configurable width, 512-bit: further fixes move the worst path around; 0x2A shows congestion (194 path groups, IP internals included) |
| 0x2B | 037d86b+ | +0.067 ns | v5 configurable width, 64-bit, final RTL (hold +0.001 ns) |
| 0x2C | 037d86b+ | 0.000 ns | v5 configurable width, **256-bit**, same RTL (hold +0.005 ns). No margin |
| 0x2D | 037d86b+ | +0.027 ns | v5 configurable width, 512-bit, banked lane-aligned buffers: setup met. Fails recovery -0.031 ns (reset into the `bmem` block RAM read address, 976 endpoints) |
| 0x2E | 037d86b+ | +0.011 ns | v5 configurable width, **512-bit**, `brow` without reset. Met (hold +0.018 ns, recovery +0.496 ns) |
| 0x2F | 037d86b+ | +0.138 ns | v5 configurable width, 64-bit, same RTL as 0x2E. Met (hold +0.017 ns) |
| 0x30 | 037d86b+ | +0.110 ns | v5 configurable width, 256-bit, same RTL as 0x2E. Met (hold +0.013 ns) |

## A.2 DMA datapath width (builds 0x22-0x30)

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

## A.3 DDR4 (builds 0x31-0x3C)

| Build | Setup (core / afi_clk) | Result and fix |
|-------|------------------------|----------------|
| 0x31 | -0.090 / +0.623 ns | 50 core endpoints on the BAR read path: `ddr_test` (placed by the EMIF) decoded the bridge's address in the same cycle -> BAR request registered in `ddr_test` first |
| 0x32 | +0.002 / +0.474 ns | met; bring-up test hardware-verified (8 GB, 3 seeds, 0 errors) |
| 0x33 | - | DMA to DDR went to the local RAM: forward-referenced split signals became implicit 1-bit nets (Quartus warning 16746) -> declared before use, builds check for 16746 |
| 0x34 | -0.005 ns core | local read data mux into the DMA buffer RAM, 512-bit write data into the request FIFO RAM -> R-channel register slice in `top`, registered FIFO write |
| 0x35 / 0x36 | - | multi-line reads wrong after a vfio open: core reset without afi reset left the FIFO pointers out of step -> both FIFO sides reset on either reset; FIFO storage in registers |
| 0x37 | 0.000 / +0.481 ns | all pass: DMA to DDR 1 B - 64 MB |
| 0x38 | 0.000 / +0.481 ns | 0x37 rebuilt from committed source |
| 0x39 | - / -0.329 ns | DDR4 controller: request FIFO in RAM, row compare in the command decision -> head register, FIFO in registers, `h_match` |
| 0x3A | -0.006 / +0.165 ns | afi met; core: `ddr_axi` rvalid -> R slice skid enable (unchanged logic) -> skid entry loads while empty. Hardware-verified (19.1 GB/s) |
| 0x3B | -0.186 / +0.172 ns | core: `ddr_axi` request FIFO almost-full (synchronized pointer -> decode -> compare -> read-line counter) -> `afull` registered, threshold one lower |
| **0x3C** | **0.000 / +0.155 ns** | **met on all clocks**, no 16746 warnings; hardware-verified |

Details: [C. DDR4 Bring-up History](c-ddr4-history.md).

## A.4 Sniffer fixes (builds 0x3D-)

| Build | Setup (core / afi_clk) | Result and fix |
|-------|------------------------|----------------|
| 0x3D | -0.036 / +0.192 ns | sniffer fixes (event queues, handshake capture, PCIe depth 124). 43 endpoints: DMA H2C local write data -> local RAM M20K (-0.036, unchanged logic), PCIe sniffer `full` -> event queue data enables (-0.013, new), `tx_rl_adapter` count -> FIFO memory enables (-0.010, unchanged logic) -> RAM write port registered in `axi_ram`; sniffer queue enables from registers only (room before the pop); TX adapter `not_full` register, free slot written every cycle |
| **0x3E** | **0.000 / +0.212 ns** | **met on all clocks**, no 16746 warnings. Hardware: existing checks pass (DMA 32 / 32 byte-exact cases, MSI-X, DDR4 8 GB 19100 / 19150 MB/s, DMA to DDR, no AER); sniffer traces exact (every BAR write AW / W / B, the 8 B C2H AW / W / B, each TLP once, `lost` 0); `bw_test` 1 M back-to-back BAR writes and reads without a hang |
