# DDR4 Memory (plan)

Status: bring-up test block hardware-verified on build 0x32 (512-bit):
calibration passes, all 8 GB written and read back without errors. DMA
between host and DDR4 hardware-verified on build 0x37 (byte-exact, 1 B -
64 MB across the 8 GB; 620 / 512 MB/s through the bring-up sequencer).
DDR4 controller (`rtl/ddr4_ctrl.sv`) hardware-verified on builds 0x3A and 0x3C: pattern test 19.1 GB/s, C2H from DDR 3.1 GB/s. Goal: DMA between host
memory and the board's on-board DDR4, for transfers far larger than the
4 KB local RAM, with our own DDR4 controller on Intel's hard PHY.

| Build | Setup (core / afi_clk) | Note |
|-------|------------------------|------|
| 0x31 | -0.090 / +0.623 ns | 50 core endpoints on the BAR read path: ddr_test (placed by the EMIF) decoded the bridge's address in the same cycle -> BAR request registered in ddr_test first |
| 0x32 | +0.002 / +0.474 ns | met on all clocks (hold, recovery, removal too); EMIF clocks and crossings clean |

## Bring-up test (implemented)

A small block that proves pins, clocks, calibration and data before the
controller exists. The existing design is unchanged apart from one BAR
page and the EMIF pins.

| Part | File |
|------|------|
| Test block: BAR registers (core clock), fixed command sequence and pattern checker (afi_clk) | `rtl/ddr_test.sv` (register map in its header) |
| BAR0 0x9000-0x9FFF decode, AFI ports through `top` | `rtl/top.sv` |
| EMIF PHY-only (`emif_phy`) + calibration IP (`emif_cal`), stubbed in Verilator | `fpga/axi_bridge_hw.sv`, `fpga/ip/ddr/*.ip` |
| `ddr4` conduit (pins) exported from the system | `fpga/bridge_hw.tcl`, `fpga/pcie_bridge.tcl` |
| Pins (from the board example), IP files, clock-crossing cuts | `fpga/pcie_bridge.qsf`, `fpga/ddr_test.sdc` |
| IP generation | `build_fpga.sh` |
| Host commands | `dump_debug <dev> ddr status / write / read / rw / sweep / test` |
| AFI PHY + DDR4 device model, 28 checks | `tb/tb_ddr.cpp`, `tb/run_ddr.sh` |

- One 64 B burst at a time: ACT, wait tRCD, WR or RD, wait, PRE, wait
  tRP; refresh every 2500 afi cycles (7.5 us). Roughly 1 GB/s: enough to
  test all 8 GB in seconds, not a throughput figure.
- Commands in slot 0 only; write data `afi_wlat` cycles after WR with a
  one-clock DQS preamble and ODT during the write; `afi_rdata_en_full` with
  RD, read data taken at `afi_rdata_valid` (timeout 255 cycles).
- IP changes from the board preset: Hard PHY Only; read DBI off (the PHY
  may not undo the inversion without the hard controller; Intel recommends
  read DBI at 1200 MHz and above, to revisit if margins are low).
- `ddr sweep` writes unique data at every bank group / bank and at rows
  with bit 16 set, then reads all back: an address bit that does not reach
  the memory shows up as data of another address (the x8 / x16 question
  above).
- Testbench: the model checks every command against tRCD, tRP, tRAS, tRC,
  tRRD, tRTP, write recovery, tRFC, refresh interval and the AFI write /
  read timing; mutations (tRCD 3, write recovery 1, tRP 2, tREFI 2700)
  are caught.

### Hardware results (build 0x32, 2026-12-21)

| Step | Result |
|------|--------|
| 1. Existing checks (`dump_debug test`, regs, credits, polled 98, MSI-X / write-back 14, byte-exact 216) | all pass, no AER |
| 2. `ddr status` | PLL locked, `cal_success` 1 / `cal_fail` 0 (local and AFI), ready, `afi_wlat` 2, afi_clk 334.1 MHz (measured against the core clock; nominal 333.3) |
| 3. `ddr rw` at 6 addresses (first / last row, bank-group and bank corners, row bit 16) | all 8 QWs correct |
| 3. `ddr sweep` (192 bursts, unique data) | only row bit 16 aliases (16 row bits), 0 other errors |
| 4. `ddr test` 1 MB | 0 errors; write 753 MB/s, read + check 565 MB/s |
| 4. `ddr test` 8 GB (134217728 bursts), seeds 0x0123456789ABCDEF, 0xFFFFFFFF00000000, 0x5555AAAA3333CCCC | 0 errors each, 27 s per run |
| After all runs | no AER; refresh counter 40 M (one per 7.5 us since power-up) |

Throughput is that of the test sequence (open, access, close one row per
64 B burst), not of the memory: DDR4-2666 x64 peaks at 21.3 GB/s.

## DMA to DDR4 (step 1: through the bring-up sequencer)

The DMA engine's local port reaches the DDR4 for local addresses with bit
33 set: the 8 GB at local `0x2_0000_0000` (DDR byte = local - 0x2_0000_0000).
Below 4 KB it is the local RAM as before. Lengths above 4 KB work for DDR
(the length register is 32-bit).

| Part | Change |
|------|--------|
| `rtl/dma_engine.sv` | local address 32 -> 34 bits (register 0x18) |
| `rtl/top.sv` | local-port split on address bit 33; W / B and R target kept from the address handshake until B / the last R beat |
| `rtl/ddr_axi.sv` (new) | core-clock AXI slave (any DMA width 64-1024): W beats merged into 64 B lines with a byte mask, read bursts split into lines (at most 16 in flight); two dual-clock FIFOs (request core -> afi, read data afi -> core) |
| `rtl/ddr_test.sv` | the sequencer serves the line requests between BAR jobs (same line map as the pattern test); partial writes through the DDR4 data mask (`afi_dm_n`); line counters PORTWR / PORTRD at 0x060 / 0x068 |
| `fpga/ddr_test.sdc` | FIFO storage (`xmem`) cut |
| `dma_test <dev> ddr [size] [iters]` | round trip host A -> DDR -> host B, byte-exact, sentinel around B, MB/s per direction |

- B is returned once the lines are queued (posted); a following read is
  queued behind them, so it sees the data.
- Throughput is that of the bring-up sequencer (one row open / access /
  close per 64 B line); the controller (below) comes next.

### Hardware bring-up of the DMA port (builds 0x33-0x37)

| Build | Result | Cause and fix |
|-------|--------|---------------|
| 0x33 | DMA to DDR went to the local RAM (DDR line counters 0) | `aw_ddr` / `ar_ddr` / `w_ddr` / `r_ddr` used in the `ddr_test` instance before their declaration: Quartus made them implicit 1-bit nets and ignored the later `wire ... =` (warning 16746; Verilator resolves forward references). Declared before use; builds now list 16746 warnings after synthesis |
| 0x34 | setup -5 ps (3 endpoints) | local read data mux into the DMA engine's buffer RAM, 512-bit write data into the request FIFO RAM: R-channel register slice in `top`, registered FIFO write in `ddr_axi` |
| 0x35 / 0x36 | writes correct, multi-line reads wrong (stale data, 48 of 64 lines read for 4 KB, timeouts) | every device open (vfio) resets the core through the PCIe link reset; the EMIF afi domain keeps running, so the two pointers of each `ddr_axi` FIFO disagreed afterwards. Both FIFO sides now reset when either reset asserts (each synchronized into the other clock); the sequencer ignores the port while it is in reset. `tb_ddr` test 10 (core-only reset during DMA-port traffic) fails without the fix. 0x36 also moved the FIFO storage from M20K to registers (`ramstyle = "logic"`, show-ahead read) |
| **0x37** | **all pass** | |

0x37 (setup 0.000 ns core / +0.481 ns afi_clk), 2026-12-22:

| Test | Result |
|------|--------|
| Existing checks (self-test, polled 98, MSI-X / write-back 14, byte-exact 216) | pass, no AER |
| H2C, then BAR read of every DDR line, then C2H (8 B - 4 KB, offsets 0 / 8 / 37) | write and read path byte-exact, all lines requested |
| `dma_test ddr` round trip, sizes 1 B - 4 KB x offsets 0, 3, 8, 37, 60 (3 each) | 45 / 45 |
| `dma_test ddr` 64 KB - 64 MB, DDR offsets 0 - 0x1FC000000 (end of the 8 GB), byte offsets 0 / 3 / 5 | all pass |
| `ddr test` 8 GB pattern after the DMA runs | 0 errors |

Throughput (512 B TLPs, polled, 3 runs, NUMA pinned): H2C to DDR 620 MB/s
(1 MB: 1.69 ms; 16 MB: 27 ms), C2H from DDR 512 MB/s (1 MB: 2.05 ms).
This is the bring-up sequencer (one row open / access / close per 64 B
line, one line at a time): 64 B / 512 MB/s = 125 ns per line, about 42
afi cycles. The DDR4 itself peaks at 21.3 GB/s; the controller is next.

Loading a SOF (no scripts; the board is shared, booked with
`/var/lock/BOOKED`):

| Step | Command |
|------|---------|
| Book | `[ -e /var/lock/BOOKED ] \|\| echo $USER > /var/lock/BOOKED` (and check the owner) |
| Remove the endpoint | `echo 1 \| sudo tee /sys/bus/pci/devices/0000:b1:00.0/remove` |
| Link disable (root port) | `sudo setpci -s 0000:b0:02.0 CAP_EXP+0x10.B=0x50` |
| Program | `quartus_pgm -c 1 -m jtag -o "p;<sof>@1"` |
| Link enable | `sudo setpci -s 0000:b0:02.0 CAP_EXP+0x10.B=0x40` |
| Rescan | `echo 1 \| sudo tee /sys/bus/pci/rescan` (`lspci -s b1:00.0`: rev = build) |
| Bind | `modprobe vfio-pci`; `echo vfio-pci > .../0000:b1:00.0/driver_override`; `echo 0000:b1:00.0 > /sys/bus/pci/drivers/vfio-pci/bind` |
| Unbook | `rm /var/lock/BOOKED` (own booking only) |

Kernel 7.0: first `echo on | sudo tee /sys/bus/pci/devices/0000:b0:02.0/power/control`
(see the controller results below), else the rescan restores Link Disable.

Simulation: `tb/ddr4_model.h` (PHY + DDR4 model, shared) runs in `tb_ddr`
(34 checks, incl. AXI bursts with partial strobes, more lines than the FIFO,
read after write) and in `tb_rtile` (test 32: H2C and C2H to DDR, 1 B -
64 KB, host and local lanes differ, 16 guard bytes, no DDR4 timing
violation; 32/32 at widths 64, 128, 256, 512, 1024).

## DDR4 controller (step 2: `rtl/ddr4_ctrl.sv`)

Replaces the bring-up sequencer inside `ddr_test`. The BAR register map,
the line address map and the `ddr_axi` port are unchanged; `ddr_test` now
holds the registers, a job engine (one request per afi cycle, read data
checked as it returns) and the request mux (a BAR job has priority, the
DMA port waits while it runs).

| Part | Behavior |
|------|----------|
| Requests | 64 B line, `{bg, ba, row, col, write, data, mask}`, valid / ready into a 4-entry FIFO, served in order |
| Bank state | open row per bank (16), open-page policy: a row stays open until a request needs another row in that bank or a refresh |
| Commands | one per afi cycle, all in slot 0; head of the FIFO: RD / WR on a hit, PRE on a miss, ACT on a closed bank |
| Timing | one down-counter per rule in afi cycles: per bank tRCD, tRP / tRC / tRFC (next ACT), tRAS / tRTP / write recovery (next PRE); per bank group tRRD_L, tCCD_L, tWTR_L; global tRRD_S, tCCD_S, tWTR_S, tRTW, tFAW (ring of the last 4 ACTs) |
| Write data | 8-entry ring, leaves `afi_wlat` cycles after its WR; DQS preamble one cycle before, ODT while writes are pending (needs `afi_wlat` >= 1, hardware 2) |
| Reads | up to 24 in flight, tags in order, one response per `afi_rdata_valid`; a read without data for 255 cycles answers all ones with a timeout flag |
| Refresh | every 2500 afi cycles (7.5 us): new commands stop, precharge all once tRAS / tRTP / write recovery have passed, REF, tRFC |

Not yet (step 3): look-ahead past the head (ACT / PRE for the next
requests while the head waits), so a row miss costs tRP + tRCD only once
per bank instead of per request in order. tRRD_L, tFAW and tRC can not be
violated in order (ACTs are at least tRCD + one column apart); they gate
commands once the look-ahead exists.

Simulation:
- `tb/tb_ctrl.cpp` (`run_ctrl.sh`, afi_wlat 1 / 2 / 3): the controller
  alone, streams in an open row, one bank group, 40 000 random requests
  in 4 rows x 16 banks x 8 columns (row misses, turnarounds, partial
  masks), read timeout, refresh under load; read data against a shadow
  memory in order; 10 checks. Mutations (each timing parameter set to 1)
  of tRCD, tRP, tRAS, tRTP, write recovery, tCCD_L, tWTR_S, tWTR_L, tRTW,
  tRFC and the read depth are caught.
- `tb/ddr4_model.h`: added tRRD_S/L, tCCD_S/L, tWTR_S/L, tRTW, tFAW and
  column commands in slot 0. Read data is now the line at the RD command
  (before: at data return, so a WR to the same line issued after tRTW
  changed the data of an earlier read).
- `tb_ddr` 37 / 37, `tb_rtile` 32 / 32 at widths 64 - 1024.
- Pattern test in `tb_ddr`: 1.11 (write) / 1.13 (read + check) afi
  cycles per 64 B burst, from about 42: about 19 GB/s at 333 MHz.

| Build | Setup (core / afi_clk) | Note |
|-------|------------------------|------|
| 0x39 | - / -0.329 ns | request FIFO in RAM: RAM clock-to-out (1.19 ns) + read mux + bank decode + row compare + timing gates in one afi cycle. Head request in registers, FIFO in registers, row hit compared when the head loads (`h_match`) |
| 0x3A | -0.006 / +0.165 ns | afi_clk met (353 MHz); core: `ddr_axi` rvalid -> R slice skid enable in `top` (unchanged logic, 0x38 met with 0.000). Skid entry now loads while empty |
| 0x3B | -0.186 / +0.172 ns | core: `ddr_axi` request FIFO almost-full (synchronized read pointer -> gray decode -> compare -> read-line counter), unchanged logic. `afull` now registered from the next write pointer, threshold one entry lower |
| **0x3C** | **0.000 / +0.155 ns** | met on all clocks (hold, recovery, removal, DDR too); no implicit nets (16746) |

### Hardware results (build 0x3A, 2026-12-25)

| Test | Result |
|------|--------|
| Existing checks (`dump_debug test`, `dma_test all`, MSI-X 10 / 10) | pass, no AER |
| `ddr status` / `ddr rw` / `ddr sweep` | calibrated, afi_wlat 2, 334.1 MHz; all correct, only row bit 16 aliases |
| `ddr test` 1 MB | 0 errors, write 19201 MB/s, read + check 18994 MB/s |
| `ddr test` 8 GB, seeds 0x0123456789ABCDEF, 0xFFFFFFFF00000000, 0x5555AAAA3333CCCC, 0x0F0F0F0F12345678 (the last after the DMA runs) | 0 errors each, write 19100 MB/s, read + check 19150 MB/s |
| `dma_test ddr` 1 B - 4 KB x offsets 0 / 3 / 37, 64 KB - 64 MB, 64 MB at the end of the 8 GB | all byte-exact |

Throughput (MB/s, 3 runs, NUMA pinned to node 1):

| Path | 0x37 (sequencer) | 0x3A (controller) |
|------|------------------|-------------------|
| `ddr test` write / read + check | 753 / 565 | 19100 / 19150 (90 % of 21.3 GB/s) |
| C2H from DDR, 1 MB / 16 MB | 512 | 3132 / 3144 (same as C2H from the local RAM, 3127) |
| H2C to DDR, 1 MB / 16 MB | 620 | 629 / 698 (host read latency: one 512 B read at a time) |

0x3C (timing met) repeats it: existing checks, sweep, 8 GB pattern x 3 seeds
(19100 / 19150 MB/s, 0 errors), `dma_test ddr` small sizes x offsets 12 / 12,
1 - 64 MB and the end of the 8 GB byte-exact; H2C / C2H 628 / 3135 MB/s
(1 MB), 625 / 3152 (16 MB); no AER.

C2H is now limited by the PCIe write side, not the DDR. H2C needs several
host reads in flight (next step for the DMA engine).

Loading a SOF on kernel 7.0 (fpga machine since 2026-12-25): after the
endpoint is removed the root port runtime-suspends and saves `LnkCtl`
with Link Disable set; the rescan resumes it and restores the disable, so
the endpoint never appears (link up at 16 GT/s in between, then 2.5 GT/s,
`DLActive-`). Keep the port awake before the load sequence (until reboot):
`echo on | sudo tee /sys/bus/pci/devices/0000:b0:02.0/power/control`.

## Hardware

| Item | Value | Source |
|------|-------|--------|
| Memory | 2 on-board channels (comp0, comp1), 8 GB each, 64 data + 8 ECC bits; plus RDIMM sockets | board BOM: Micron `MT40A1G16KNR-075:E` (16 Gb x16) |
| Speed | DDR4-2666, memory clock 1333.33 MHz | board example `examples/memory/comp0` (preset `emif_iseries_fpga_dev_kit_comp0`) |
| Geometry (preset) | row 16, column 10, bank 2, bank group 2 bits, 1 rank, BL8 | same |
| Timing (preset) | CL 21, CWL 16, tRCD 13.5 ns, tRP 13.5 ns, tRAS 32 ns, tWR 15 ns, tRFC 350 ns, tREFI 7.8 us, tFAW 21 ns, tRRD_S/L 4/6 ck, tCCD_S/L 4/6 ck, tWTR_S/L 3/9 ck, tMRD 8 ck | same |
| Pins (comp0) | `ddr4_comp_ch0_*` (A[16:0], BA, BG, ACT_n, CS_n, CKE, ODT, PAR, ALERT_n, RESET_n, CK, DQ[71:0], DQS[8:0], DBI_n[8:0]), RZQ `PIN_AV63`, ref clock `clk_ddr4_ch0_p/n` | example `ddr4.qsf` |

The kit's board examples are under
`/opt/common/docs/altera/agilex-agib027r29a1e1vb/agilex-agib027r29a1e1vb-fpga-revc-v24.3.1b89-v1.0/examples/memory/`.

Geometry (measured, `ddr sweep` on 0x32): 16 row bits, 2 bank-group bits,
2 bank bits, as the IP preset. Row address bit 16 is not decoded (row
0x10000 reads back as row 0x00000); all 4 bank groups and 4 banks are
distinct. The x16 part in the BOM is not the one on this channel.

## Why our own controller

The Agilex 7 F/I hard memory controller only has an Avalon-MM (or
Avalon-ST) user port; AXI is offered only for DDR-T. Writing the controller
ourselves keeps AXI inside the design and covers the DRAM protocol:
command scheduling, bank state, timing rules, refresh. The PHY (I/O at
2666 MT/s, read/write leveling, DQS gating, deskew, Vref training) stays
Intel's: the EMIF IP in **Hard PHY Only** mode (`PHY_DDR4_CONFIG_ENUM =
CONFIG_PHY_ONLY`, supported for DDR4 on `FAMILY_AGILEX` in the installed
IP, `ip/altera/emif/util/enum_defs_family_traits_and_features.tcl`), with
the separate calibration IP (`emif_cal`) on its `calbus`.

Reference: *External Memory Interfaces Agilex 7 F-Series and I-Series FPGA
IP User Guide* (UG-20218, `~/kiro_play/docs/ext_mem.pdf`): 3.7 Using a
Custom Controller with the Hard PHY, 4.2 AFI Signals, 4.3 AFI 4.0 Timing
Diagrams.

## AFI interface (generated, quarter rate)

From the PHY-only IP generated from the comp0 preset
(`qsys-generate`, part `AGIB027R29A1E1VB`). `afi_clk` = 1333.33 / 4 =
333.3 MHz; every AFI bus is 4 command slots (T3..T0) per `afi_clk`, slot 0
first on the memory bus.

| Signal | Dir (to PHY) | Width | Use |
|--------|--------------|-------|-----|
| `afi_clk`, `afi_reset_n` | out | 1 | controller clock domain |
| `afi_cal_success` / `afi_cal_fail` | out | 1 | controller may start after success |
| `afi_cal_req` | in | 1 | request recalibration |
| `afi_wlat` | out | 6 | write data delay after the write command, afi_clk cycles (set by calibration) |
| `afi_rlat` | out | 6 | not supported in PHY-only mode (UG Table 60 note): use `afi_rdata_valid` |
| `afi_addr` | in | 68 | A[16:0] x 4 slots (A16/A15/A14 = RAS_n/CAS_n/WE_n when ACT_n = 1, A10 = auto-precharge) |
| `afi_ba`, `afi_bg` | in | 8, 8 | 2 + 2 bits x 4 slots |
| `afi_cs_n`, `afi_act_n`, `afi_cke`, `afi_odt`, `afi_rst_n` | in | 4 each | per slot |
| `afi_wdata` | in | 576 | 72 bits x 8 beats = one BL8 burst (64 B data + 8 B ECC lane) |
| `afi_dm_n` | in | 72 | 9 bytes x 8 beats (DM/DBI pin) |
| `afi_wdata_valid`, `afi_dqs_burst` | in | 4 each | per slot; `afi_dqs_burst` starts early for the write preamble |
| `afi_rdata_en_full` | in | 4 | high for the whole read burst |
| `afi_rdata` | out | 576 | read burst |
| `afi_rdata_valid` | out | 4 | read data valid |

Rules from UG 4.3:
- Write data must keep the same slot offset as its write command
  ("aligned" if the command is in slot 0) and come `afi_wlat` cycles later,
  with `afi_dqs_burst` asserted one or two memory clocks before
  `afi_wdata_valid`.
- One BL8 burst fills one `afi_clk` of data, so at most one read or one
  write per `afi_clk` on the data bus; tCCD_S = 4 ck = one `afi_clk`
  allows back-to-back bursts to different bank groups.
- Calibration (run by Intel's sequencer) initializes the memory, including
  the mode registers, before `afi_cal_success`. To confirm on the generated
  simulation model: whether the controller must issue anything (e.g. ZQ)
  after handover.
- The DQS tracking handshake (`afi_seq_busy`, `afi_ctl_refresh_done`) is
  not exposed on the generated ports, so the controller has nothing to do
  for it.

DDR4 commands (ACT_n, A16 RAS_n, A15 CAS_n, A14 WE_n): ACT = ACT_n 0;
MRS 000, REF 001, PRE 010 (A10 = all banks), WR 100, RD 101, ZQC 110,
NOP/DES 111 (or CS_n = 1).

## Design

```
DMA local AXI (512-bit, 500 MHz)
  ├── local 0x0_0000_0000-0x0_0000_0FFF → axi_ram (4 KB, unchanged)
  └── DDR window                         → async FIFOs (500 -> 333 MHz)
                                          → ddr4_ctrl (ours, 333 MHz)
                                          → AFI → emif_fm PHY-only + emif_cal
                                          → DDR4 comp0
```

- **Clock crossing:** AXI to the controller as two async FIFOs (commands
  with write data in, read data out). The controller's front end is a
  simple command interface (address, read/write, 64 B data + byte mask),
  not full AXI on the 333 MHz side.
- **ddr4_ctrl (first version):**
  - one 64 B burst per request (BL8), address map (high to low) row |
    bank | column[9:3] | bank group | 64 B offset, so consecutive 64 B
    blocks rotate bank groups (tCCD_S = 4 ck instead of tCCD_L = 6 ck,
    back-to-back bursts) and stay in open rows
  - per-bank state (idle / open row) with an open-page policy; a request
    to another row precharges first
  - a timing checker per rule (counters for tRCD, tRP, tRAS, tWR, tWTR,
    tRTP, tRRD, tFAW, tCCD, tRFC) that gates each command
  - refresh every tREFI (precharge all, REF, wait tRFC), with priority
    over requests once due
  - one command per `afi_clk` in slot 0 at first (aligned access), more
    slots later if needed
  - write data delayed by `afi_wlat`; read data matched in order by
    `afi_rdata_valid`
  - ECC off (the 9th byte lane written with mask, unused)
- **Registers (BAR0, DMA block):** DDR status (`cal_success`, `cal_fail`,
  controller state), counters (refreshes, reads, writes), and a small BAR
  window for single 8-byte accesses to DDR (debug).
- **DMA:** local address 32 -> 34 bits, length beyond 4 KB (target 1 MB),
  host buffers larger than 4 KB in the host tools.

## Simulation

Verilator cannot run Intel's encrypted PHY model, so the testbench gets:
- an AFI-level PHY model: applies `afi_wlat`, returns read data after a
  fixed latency with `afi_rdata_valid`, reports `afi_cal_success` after a
  delay
- a DDR4 device model behind it: bank / row state, data storage, and a
  check of every timing rule above; any violation fails the test
- tests: single reads / writes, all banks, row conflicts, refresh under
  load, back-to-back reads and writes, DMA to DDR at 64 B - 1 MB

## Hardware steps (n-1)

1. PHY-only EMIF and calibration only: pins, clocks, `cal_success` in the
   status register.
2. Controller: single 8-byte accesses through the BAR window, all banks,
   patterns.
3. DMA to / from DDR up to 4 KB (existing tests with the local address in
   the DDR window).
4. Large transfers (up to 1 MB).
5. Throughput.

## Defaults (to confirm)

- ECC off; channel 0 only; host access through DMA plus a small BAR
  window; largest transfer 1 MB.
