# 4.3 DDR4: EMIF PHY and AFI

The memory hardware, why the design has its own controller, and the AFI
interface of Intel's EMIF hard PHY that the controller drives. Behavior of
the DDR4 block is in the [specification](spec.md), the controller in the
[micro-architecture](mas.md).

## 4.3.1 Hardware

| Item | Value | Source |
|------|-------|--------|
| Memory | 2 on-board channels (comp0, comp1), 8 GB each, 64 data + 8 ECC bits; plus RDIMM sockets | board BOM: Micron `MT40A1G16KNR-075:E` (16 Gb x16) |
| Speed | DDR4-2666, memory clock 1333.33 MHz | board example `examples/memory/comp0` (preset `emif_iseries_fpga_dev_kit_comp0`) |
| Geometry (preset) | row 16, column 10, bank 2, bank group 2 bits, 1 rank, BL8 | same |
| Timing (preset) | CL 21, CWL 16, tRCD 13.5 ns, tRP 13.5 ns, tRAS 32 ns, tWR 15 ns, tRFC 350 ns, tREFI 7.8 us, tFAW 21 ns, tRRD_S/L 4/6 ck, tCCD_S/L 4/6 ck, tWTR_S/L 3/9 ck, tMRD 8 ck | same |
| Pins (comp0) | `ddr4_comp_ch0_*` (A[16:0], BA, BG, ACT_n, CS_n, CKE, ODT, PAR, ALERT_n, RESET_n, CK, DQ[71:0], DQS[8:0], DBI_n[8:0]), RZQ `PIN_AV63`, ref clock `clk_ddr4_ch0_p/n` | example `ddr4.qsf` |

The pin assignments and the IP preset come from the memory board example
(`examples/memory/comp0`) in the dev kit's design package.

Geometry (measured, `ddr sweep` on 0x32): 16 row bits, 2 bank-group bits,
2 bank bits, as the IP preset. Row address bit 16 is not decoded (row
0x10000 reads back as row 0x00000); all 4 bank groups and 4 banks are
distinct. The x16 part in the BOM is not the one on this channel.

## 4.3.2 Why our own controller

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
IP User Guide* (UG-20218): 3.7 Using a
Custom Controller with the Hard PHY, 4.2 AFI Signals, 4.3 AFI 4.0 Timing
Diagrams.

## 4.3.3 AFI interface (generated, quarter rate)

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

Our controller on these rules, from simulation (`tb_rtile` test 32 with
the DDR4 model, [6.9](../6-verification.md#69-interface-waveforms); the
command row decodes slot 0, `bg.ba`): a write opens the row (ACT), WR
follows tRCD later, the data `afi_wlat` cycles after WR with
`afi_dqs_burst` one cycle ahead (slot 3 first, the preamble); a read
raises `afi_rdata_en_full` with the RD, the PHY returns
`afi_rdata_valid` some cycles later (no `afi_rlat` in PHY-only mode).

![DDR4 AFI: writes](../wave/ddr4_afi_write.svg)

![DDR4 AFI: reads](../wave/ddr4_afi_read.svg)

The model's `afi_wlat` (3) and read delay are simulation values;
calibration sets `afi_wlat` on the board (`dump_debug ddr status`: 2).

## 4.3.4 IP settings

- **Hard PHY Only** (`PHY_DDR4_CONFIG_ENUM = CONFIG_PHY_ONLY`) with the
  separate calibration IP `emif_cal` on its `calbus`; both generated by
  `build_fpga.sh` from `fpga/ip/ddr/*.ip`, instantiated in
  `fpga/axi_bridge_hw.sv` (not in Verilator: the AFI inputs read 0).
- Read DBI off (the PHY may not undo the inversion without the hard
  controller; Intel recommends read DBI at 1200 MHz and above, to revisit
  if margins are low).
- ECC lane (9th byte) present on the pins, written as 0, not checked.
- Channel 0 (comp0) only; comp1 and the RDIMM sockets are unused.
