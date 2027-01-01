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

## A.3 Design v6: DDR4 (builds 0x31-0x3C)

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

## A.4 Design v6: sniffer fixes (builds 0x3D-0x3E)

| Build | Setup (core / afi_clk) | Result and fix |
|-------|------------------------|----------------|
| 0x3D | -0.036 / +0.192 ns | sniffer fixes (event queues, handshake capture, PCIe depth 124). 43 endpoints: DMA H2C local write data -> local RAM M20K (-0.036, unchanged logic), PCIe sniffer `full` -> event queue data enables (-0.013, new), `tx_rl_adapter` count -> FIFO memory enables (-0.010, unchanged logic) -> RAM write port registered in `axi_ram`; sniffer queue enables from registers only (room before the pop); TX adapter `not_full` register, free slot written every cycle |
| **0x3E** | **0.000 / +0.212 ns** | **met on all clocks**, no 16746 warnings. Hardware: existing checks pass (DMA 32 / 32 byte-exact cases, MSI-X, DDR4 8 GB 19100 / 19150 MB/s, DMA to DDR, no AER); sniffer traces exact (every BAR write AW / W / B, the 8 B C2H AW / W / B, each TLP once, `lost` 0); `bw_test` 1 M back-to-back BAR writes and reads without a hang |

## A.5 Design v7: host reads in flight (builds 0x3F-0x4E)

All 512-bit; the third `build_fpga.sh` argument is `MAX_RD`. Also in these
builds: TX credit registers on the PCIe status page (`0xA000`, CAPS at
`0xA010`).

| Build | `MAX_RD` | Setup (core / afi_clk) | Result and fix |
|-------|----------|------------------------|----------------|
| 0x3F | 1 | -0.080 / +0.220 ns | the bridge's 2-entry R queue was inferred as a RAM; its output -> DMA H2C buffer (-0.080); old DMA buffer -> W data paths at -0.04 -> R queue forced to registers (`ramstyle "logic"`) |
| 0x40 | 8 | -0.342 / +0.166 ns | 939 endpoints: R fetch decision, `ret_ptr` -> head slot mux -> `s_done >= need` -> `ret_ptr` / `rk` (-0.342); DMA chunk FIFO `cf` inferred as a RAM, its output register drove the whole write-side plan (-0.313) -> head slot state copied into registers, `r_need` registered (2 cycles more per read), `cf` forced to registers |
| **0x41** | 1 | **+0.009 / +0.102 ns** | **met**, no 16746 warnings. Hardware: existing checks pass, CAPS 1, DDR4 8 GB 19101 / 19150 MB/s, DMA to DDR 16 MB H2C 630 / C2H 3153 MB/s, no AER |
| **0x42** | 8 | **0.000 / +0.259 ns** | **met** (hold +0.002), no 16746 warnings. Hardware: existing checks pass, CAPS 8, H2C byte offsets 1-7, H2C to DDR 3801 MB/s at 16 MB, 4173 MB/s at 4 GB - 1 (byte-exact), no AER |
| 0x43 | 32 | -0.433 / +0.101 ns | 3644 endpoints, recovery -0.076: `rx_seg_fifo` output -> tag -> 32-way `s_recv` mux -> add -> `s_recv` (-0.433); BAR write data from the same output (-0.39, unchanged logic); core reset -> `tx_data_r` enable (-0.387, unchanged logic) -> stage R: CplD beats registered before the slot lookup |
| 0x44 | 32 | -0.255 / +0.103 ns | 2190 endpoints, recovery -0.079: `cr_tag` -> mux -> add -> `s_recv` write decode (-0.255); `send_ptr` -> pending compare / header mux -> TX_IDLE (-0.219); core reset -> `ddr_test` registers by the EMIF (recovery) -> one-hot tag, `s_next` (no add before the mux), `host_mrd_pending` and the MRd fields in registers, own reset chain for `ddr_test` |
| 0x45 | 16 | 0.000 / +0.277 ns | setup met; recovery -0.055 (core reset -> `ddr_test`, as 0x44) |
| 0x46 | 32 | +0.003 / +0.243 ns | setup met; recovery -0.108: core reset -> ~2000 bridge slot registers (`s_addr` etc.) -> slot state without reset (set on allocation, `s_sent` marks valid) |
| **0x47** | 16 | **+0.024 / +0.153 ns** | **met** (hold +0.006, recovery +0.317), no 16746 warnings. Hardware: existing checks pass, CAPS 16, H2C byte offsets 1-7, H2C to DDR 6993 MB/s at 16 MB, 7257 MB/s at 4 GB - 1 (byte-exact), no AER |
| 0x48 | 32 | -0.049 / +0.209 ns | recovery met (+0.325); 81 endpoints: without a reset `s_addr` became a RAM, its output -> MRd header (-0.049); DMA buffer -> W data at -0.01 (as before) -> slot arrays forced to registers (`ramstyle "logic"`) |
| 0x49 | 32 | +0.008 / +0.227 ns | met (hold +0.012, recovery +0.425). Hardware: existing checks pass, CAPS 32; H2C to DDR hangs (DMA busy, status 0x1) for transfers of more than 32 reads: 33 reads 5 / 5 pass, 36 reads 4 / 5, 40 and more fail. Not seen in simulation (slots reused up to 64 in flight) -> debug registers 0xA018-0xA038 |
| 0x4A | 32 | +0.014 / +0.242 ns | met. Debug registers after each hang: `rx_seg_fifo` overflow set, one CplD header fewer than MRds sent, the head slot without data (the host sends each 512 B read as one CplD) -> `rx_seg_fifo`: 2 reads in flight and a 2-entry output queue (it drained one segment every 2 cycles, 8 GB/s), lanes 256 deep with `rx_ready` down at half full (room for 128 cycles after it) |
| 0x4B / 0x4C | 32 / 16 | -0.191 / -0.192 ns | 752 / 777 endpoints: the 2-entry output queue became an MLAB, its output -> bridge RX decode (-0.171); `ddr_axi` `s_axi_wready` -> `rq_done` through the shared request strobe (-0.192, unchanged logic) -> output register + skid register; own read-request strobe in `ddr_axi` |
| **0x4D** | 32 | **+0.012 / +0.233 ns** | **met** (hold +0.003, recovery +0.365), no 16746 warnings. Hardware: existing checks pass, CAPS 32, H2C byte offsets 1-7; 16 KB - 16 MB x 10 each: 50 / 50 pass, RX FIFO overflow 0; H2C to DDR 10062 MB/s at 16 MB, 10105 MB/s at 4 GB - 1 (byte-exact, also at offset 1 to the top of the 8 GB), no AER |
| 0x4E | 16 | +0.054 / +0.238 ns | met (as 0x4D, 16 reads); built as a fallback, not loaded |
| 0x4F | 32 | +0.012 / +0.233 ns | v7 RTL with the generated register decode (`bar0_regs_pkg`, v8 docs tooling): same slacks as 0x4D. Hardware: existing checks pass, sizes 16 KB - 16 MB 25 / 25, H2C to DDR 10033 MB/s at 16 MB, 10105 MB/s at 4 GB - 1, RX FIFO overflow 0, no AER |
| 0x50 | 32 | -0.004 / +0.183 ns | v8 H2C streaming, bridge R one beat per cycle. 2 endpoints: `host_mrd_pending` -> TX_IDLE decision -> `s_axi_awaddr` enable. Reading the decision found a latent bug: with `dma_block_r` set and `dma_tx_pending` dropped, TX_IDLE fell through to the BAR branches and acted on an RX beat that `rx_st_ready` (low) had not taken, so it would run again -> while `dma_block_r` is set, TX_IDLE only sends DMA or idles |
| **0x51** | 32 | **+0.001 / +0.149 ns** | **met** (hold +0.003, recovery +0.380), no 16746 warnings. v8 on hardware: existing checks pass, H2C / C2H byte offsets 1-7, sizes 16 KB - 16 MB 25 / 25, RX FIFO overflow 0, no AER; H2C to DDR 11651 MB/s at 16 MB (0x4F: 10033), 13501 MB/s at 4 GB - 1; C2H 3154 MB/s |
| 0x52 | 64 | -0.081 ns | 0x51 RTL with 64 reads in flight (host shows `ExtTag+`). 146 endpoints: `s_done` read-add-write through a 64-way slot mux (-0.081), `cr_oh` -> `rx_tag_ok` (64-wide OR) -> `s_next` enables (-0.061), the R queue read mux -> DMA W queue (-0.054), `ddr_test` `bvalid` -> top B OR -> `tx_state` (-0.051), `s_next` -> `rt_next` mux -> `cpl_q` add (-0.028) -> per-slot `s_next` / `s_done` adds with one-hot enables, `cpl_q` add on use, R output + skid registers, BAR B handshake registered |
| **0x53** | 64 | **+0.007 / +0.085 ns** | **met** (hold +0.009), no 16746 warnings. Hardware: existing checks pass, H2C / C2H byte offsets 1-7, sizes 16 KB - 16 MB 25 / 25, 8 GB DDR4 test, RX FIFO overflow 0, no AER; H2C to DDR 14054 MB/s at 16 MB (0x51, 32 reads: 11651), 14100 MB/s at 4 GB - 1; C2H 3149 MB/s |
| 0x54 | 32 | -0.002 ns | 0x53 RTL with 32 reads. 2 endpoints: local RAM arbiter `arb_owner` -> `wready` -> H2C W queue `wq_d` select -> the next value with and without a pop computed from registers, `wfire` picks |
| 0x55 | 64 | 0.000 / +0.049 ns | met with no margin (hold +0.021, recovery +0.392); not loaded, the RTL moved on with 0x56 |
| 0x56 | 32 | -0.030 ns | 0x55 RTL with 32 reads. 3 endpoints: bridge `r_out_v` (`rvalid`) -> `rcnt` compare -> `s_load` -> H2C `s` (-0.030), H2C `wq_cnt` -> `wvalid` -> `ddr_axi` `w_fire` -> its state (-0.028) -> `r_lastb` (next R beat is the chunk's last) and `wvalid` registered |
| **0x57** | 64 | **+0.032 / +0.250 ns** | **met** (hold +0.007, recovery +0.313), no 16746 warnings. Hardware: existing checks pass, H2C / C2H byte offsets 1-7, sizes 16 KB - 16 MB 25 / 25, 8 GB DDR4 test, RX FIFO overflow 0, no AER; H2C to DDR 14018 MB/s at 16 MB, 14100 MB/s at 4 GB - 1; C2H 3150 MB/s; 4 KB H2C / C2H 2148 / 3087 MB/s |
| **0x58** | 32 | **0.000 / +0.198 ns** | **met** (hold 0.000, recovery +0.333), no 16746 warnings, same RTL as 0x57. Hardware: same checks pass; H2C to DDR 13210 MB/s at 16 MB, 13497 MB/s at 4 GB - 1; C2H 3146 MB/s |
| 0x59 | 64 | -0.159 ns | v8 C2H read-ahead (engine streaming, `ddr_axi` 4 pending bursts and 32 lines in flight, bridge fill + TX buffer). 855 endpoints, led by the 32 x 512-bit `ddr_axi` response FIFO: `rbin` -> `rgray` / `rbin` / 32:1 read mux -> `s_axi_rdata` (-0.159 to -0.120); paths that met on 0x57 failed too (H2C W queue, bridge `tx_data_r`, -0.12), placement pressure from the added registers -> response FIFO back to 16 lines (simulation 14.8 instead of 13.8 cycles per 512 B) |
| 0x5A | 32 | -0.012 ns | same RTL with 32 reads. 4 endpoints: `ddr_axi` `rgray` -> `rbeats` (-0.012), top `brg_rvalid_mux` -> BAR read CplD compare -> `tx_state` (-0.009) -> the compare registered (`bar_rd_cpl`) |
| **0x5B** | 64 | **+0.007 / +0.124 ns** | **met** (hold +0.007, recovery +0.329), no 16746 warnings. v8 C2H read-ahead with a 16-line `ddr_axi` response FIFO. Hardware: existing checks pass, H2C / C2H byte offsets 1-7, sizes 16 KB - 16 MB 25 / 25, 8 GB DDR4 test, RX FIFO overflow 0, no AER; C2H from DDR 11732 MB/s at 16 MB (0x57: 3150), 11759 MB/s at 4 GB - 1; H2C 14061 MB/s; 4 KB H2C / C2H 2156 / 3168 MB/s |
| **0x5C** | 32 | **+0.044 / +0.167 ns** | **met** (hold 0.000, recovery +0.260), no 16746 warnings, same RTL as 0x5B. Hardware: same checks pass; C2H 11748 MB/s at 16 MB, H2C 13322 MB/s |
| **0x5D** | 64 | **+0.001 / +0.313 ns** | **met** (hold +0.009, recovery +0.349), no 16746 warnings. `ddr_axi` response FIFO in block RAM (`ddr_async_bfifo`, 13 M20Ks, dual clock), 32 lines in flight. Hardware: existing checks pass, H2C / C2H byte offsets 1-7, sizes 16 KB - 16 MB 25 / 25, 8 GB DDR4 test, RX FIFO overflow 0, no AER; C2H from DDR 16340 MB/s at 16 MB (0x5B: 11732), 16373 MB/s at 4 GB - 1; H2C 14063 MB/s |
| 0x5E | 64 | -0.012 ns | 0x5D + CplD beats taken in every TX state (`rx_st_req`). 12 endpoints: `r_out_v` (`rvalid`) && the DMA engine's `rready` -> R fetch room (same-cycle pop counted) -> `ret_ptr` -> 3-entry R queue, room from registers, `rvalid` from a flop |
| **0x5F** | 64 | **0.000 / +0.258 ns** | **met** (hold +0.001, recovery +0.289), no 16746 warnings. 0x5D + CplD beats in every TX state (`rx_st_req`), 3-entry R queue. Hardware: existing checks pass, H2C / C2H byte offsets 1-7, sizes 16 KB - 16 MB 25 / 25, 8 GB DDR4 test, RX FIFO overflow 0, no AER; H2C 15760 MB/s at 16 MB (0x5D: 14063), 15941 MB/s at 4 GB - 1; C2H 15937 / 16376 MB/s; 4 KB H2C / C2H 2156 / 3151 MB/s |
| **0x60** | 32 | **+0.006 / +0.312 ns** | **met** (hold +0.009, recovery +0.352), no 16746 warnings, same RTL as 0x5F. Hardware: same checks pass; H2C 13491 MB/s at 16 MB, 14553 MB/s at 4 GB - 1 (reads in flight); C2H 14716 / 16343 MB/s |
| 0x61 | 64 | -0.048 ns | 0x5F + DMA perf counters + AXI master sniffer 254 entries. 43 endpoints on paths that met on 0x5F (placement): `TX_HOST_MWR` -> MWr payload shift mux -> `tx_data_r` (-0.048), `arb_owner` -> top's BAR `arready` mux -> `TX_BAR_RD_ADDR` -> `tx_state` (-0.028) -> payload shifted at the fill -> TX copy, BAR AR / AW / W state moves on the dropped valid (registers). Not loaded |
| **0x62** | 64 | **+0.001 / +0.205 ns** | **met**, no 16746 warnings. 0x61 RTL + bridge AW queue, C2H `LRD` 8, `ddr_axi` `RPD` 8 (without the 0x61 timing fixes). Hardware: existing checks pass, offsets 1-7, sizes 16 KB - 16 MB 25 / 25, 8 GB DDR4 test, RX FIFO overflow 0, no AER; C2H 19100 MB/s at 256 MB (the DDR4 read rate; 0x5F: 16368), 19103 MB/s at 4 GB - 1; H2C 15937 MB/s. Perf counters, 256 MB: C2H 13.4 cycles per 512 B, source wait 40 %, DDR4 port out of line credits 33 %; H2C 16.0 cycles, reads at the 64 limit 75 % |
| **0x63** | 64 | **+0.053 / +0.237 ns** | **met** (hold 0.000, recovery +0.356), no 16746 warnings. 0x62 + the 0x61 timing fixes. Hardware: existing checks pass, offsets 1-7, sizes 16 KB - 16 MB 25 / 25, 8 GB DDR4 test, RX FIFO overflow 0, no AER; C2H 19093 MB/s at 256 MB, 19101 MB/s at 4 GB - 1; H2C 15939 MB/s at 4 GB - 1; 4 KB H2C / C2H 2148 / 3127 MB/s |
| **0x64** | 32 | **+0.002 / +0.312 ns** | **met** (hold +0.001, recovery +0.291), no 16746 warnings, same RTL as 0x63. Hardware: same checks pass; C2H 19104 MB/s at 4 GB - 1, H2C 14558 MB/s (reads in flight) |
| **0x65** | 64 | **+0.009 / +0.203 ns** | **met** (hold +0.003), no 16746 warnings. BAR CplDs return the 10-bit tag, TC and Attr. Hardware: all checks pass on the Gen4 host (H2C 15941, C2H 19104 MB/s at 4 GB - 1) and, for the first time without a hang, on the Gen5 host dut19 (H2C 15957, C2H 19105 MB/s) |
| **0x66** | 64 | **+0.023 / +0.283 ns** | **met** (hold +0.029), no 16746 warnings. 0x65 + BAR CplD Byte Count / Lower Address from the byte enables. Hardware: all checks pass on both hosts, no AER; Gen4: H2C 15941, C2H 19103 MB/s; Gen5 (dut19): H2C 15957, C2H 19105 MB/s at 4 GB - 1 |
