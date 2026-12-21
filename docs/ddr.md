# DDR4 Memory (plan)

Status: bring-up test block hardware-verified on build 0x32 (512-bit):
calibration passes, all 8 GB written and read back without errors. The
memory controller is still a plan. Goal: DMA between host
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
