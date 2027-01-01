# 8. Build and Bring-up

Building the bitstream, loading it on the shared board, the hardware
checks, and the development workflow around them.

## 8.1 Prerequisites

- Intel Quartus Prime Pro 25.3.1 (Agilex 7 R-Tile) on the machine with
  the board
- JTAG cable to the board (cable 1)
- Verilator for the simulations (also on the FPGA machine)

Load the Quartus 25.3.1 environment (`quartus_sh`, `quartus_pgm`,
`qsys-generate` in the `PATH`) before building or programming.

## 8.2 Building

From the repository root, with an 8-bit revision ID (the next free one;
it becomes the PCIe Revision ID, `lspci ... (rev 3c)`):

```bash
./build_fpga.sh 0x3C          # DMA datapath width 512 (default)
./build_fpga.sh 0x3C 64       # 64-bit DMA datapath
./build_fpga.sh 0x3C 512 8    # 512 bits, 8 host reads in flight
```

The optional second argument sets the DMA datapath width (64, 128, 256,
512, 1024; [3.1.2.1](3-dma-engine/spec.md#3121-dw-datapath-width)). It is added to the
build's qsf as `VERILOG_MACRO "DMA_DATA_W=<width>"` and appears in the SOF
name. The optional third sets the host reads in flight (1..64, power of
2, default 1; [3.1.2.3](3-dma-engine/spec.md#3123-max_rd-host-reads-in-flight)),
`VERILOG_MACRO "DMA_MAX_RD=<n>"`, SOF name `-rd<n>`.

A build takes about 55 minutes. To keep it running after logout:

```bash
setsid nohup ./build_fpga.sh 0x3C > build_0x3C.log 2>&1 < /dev/null &
```

The script:
1. copies `rtl/*.sv` and `fpga/*` into `build/` (deleted on every build)
2. generates the Platform Designer system (`pcie_bridge.tcl`, IP
   parameters) and its Verilog
3. generates the EMIF PHY and calibration IP (`fpga/ip/ddr/*.ip`)
4. runs synthesis, fit and timing

Output: `pcie-bridge-revid-<rev>-w<width>-rd<reads>-git-<describe>-md5-<md5>.sof`
in the repository root (copy of `build/output_files/pcie_bridge.sof`;
`git-unknown` when built outside a git checkout). SOFs are ignored by
git, except one: the SOF of the latest build verified on hardware
(timing met, the checks of 8.5 passed), force-added in place of the
previous one. Now: 0x66 (64 host reads, verified on a Gen4 and a Gen5
host, chapter 9.4.18).

## 8.3 Timing and build checks

Check before loading a new SOF:

```bash
cd build/output_files
grep -E "^;     (Setup|Hold|Recovery|Removal|Double Data Rate).*Summary" pcie_bridge.sta.rpt
grep -A12 "Multicorner Timing Analysis Summary" pcie_bridge.sta.rpt
grep -c "(16746)" pcie_bridge.syn.rpt        # must be 0
```

- All summaries `Pass`. Key clocks: `dut|dut_pld_clkout` (500 MHz core:
  the margin is tens of ps), `emif_fm_0_core_afi_clk` (333 MHz).
- Warning 16746: Quartus turns a signal used before its declaration into
  an implicit 1-bit net (build 0x33 sent every DMA to the wrong memory).
  Declare signals before use.
- On a failure, list the worst paths and fix them in RTL (register the
  path, precompute a cycle ahead); seeds only move the problem:

```tcl
# quartus_sta -t paths.tcl, from build/
project_open pcie_bridge
create_timing_netlist -model slow
read_sdc
update_timing_netlist
report_timing -setup -npaths 30 -detail summary -file paths.txt
```

History of every build: [A. Build History](appendix/a-build-history.md).

## 8.4 Loading a SOF

Programming drops the PCIe link, so the endpoint is removed and the link
disabled first (else the host sees a surprise link-down). Run the commands
one by one.

```bash
export PCIE_EP=0000:xx:00.0   # FPGA endpoint: lspci -D -d 1234:cafe
export PCIE_RP=0000:yy:zz.0   # root port above it: lspci -t, or
                              # basename $(readlink -f /sys/bus/pci/devices/$PCIE_EP/..)
```

| Step | Command |
|------|---------|
| 1. Book | if the board is shared, book it with the lab's convention |
| 2. Keep the root port awake (kernel 7.0) | `echo on \| sudo tee /sys/bus/pci/devices/${PCIE_RP}/power/control` |
| 3. Remove the endpoint | `echo 1 \| sudo tee /sys/bus/pci/devices/${PCIE_EP}/remove` |
| 4. Disable the link | `sudo setpci -s ${PCIE_RP} CAP_EXP+0x10.B=0x50` |
| 5. Program | `quartus_pgm -c 1 -m jtag -o "p;<sof>@1"` |
| 6. Enable the link | `sudo setpci -s ${PCIE_RP} CAP_EXP+0x10.B=0x40` |
| 7. Rescan | `echo 1 \| sudo tee /sys/bus/pci/rescan`; `lspci -s ${PCIE_EP}` shows `1234:cafe (rev <revid>)` |
| 8. Bind vfio-pci | `sudo modprobe vfio-pci`; `echo vfio-pci \| sudo tee /sys/bus/pci/devices/${PCIE_EP}/driver_override`; `echo ${PCIE_EP} \| sudo tee /sys/bus/pci/drivers/vfio-pci/bind` |
| 9. Check | `sudo lspci -vv -s ${PCIE_EP} \| grep -E "LnkSta:\|MSI-X\|Vector table\|PBA\|Kernel driver"` |
| 10. Unbook | release the booking |

Step 2: on kernel 7.0 (the FPGA machine since 2026-12-25) the root port
runtime-suspends once its only device is removed and saves `LnkCtl` with
Link Disable set; the rescan resumes it and restores the disable, so the
endpoint never appears (link up at 16 GT/s, then 2.5 GT/s with
`DLActive-`). `power/control = on` lasts until the next reboot.

Expected in step 9:

```
LnkSta:  Speed 16GT/s (downgraded), Width x16
Capabilities: [b0] MSI-X: Enable- Count=4 Masked-
        Vector table: BAR=0 offset=00008000
        PBA: BAR=0 offset=00008800
Kernel driver in use: vfio-pci
```

If the Vector table / PBA offsets differ, do not enable MSI-X (the kernel
would program the table into another register block); `dma_test` refuses
in that case.

A JTAG-loaded image is volatile: after a power cycle the FPGA comes up
with the image in flash.

vfio-pci runtime-suspends an idle endpoint to D3hot, where BAR reads
return all-ones. The host tools wake it by opening the VFIO device; for
raw access through `/sys/bus/pci/devices/${PCIE_EP}/resource0` keep it in
D0 with `echo on | sudo tee /sys/bus/pci/devices/${PCIE_EP}/power/control`.

## 8.5 Hardware checks

Step by step (n-1): first the existing checks on the new build, then the
new feature, smallest case first. From `host/` after `./build.sh`:

```bash
NODE=$(cat /sys/bus/pci/devices/$PCIE_EP/numa_node)   # for pinned runs
sudo ./dump_debug $PCIE_EP test                  # BAR, RAM, sniffers
sudo ./dma_test $PCIE_EP all                     # H2C / C2H, byte-exact
sudo ./dma_test $PCIE_EP irq                     # MSI-X
sudo ./dump_debug $PCIE_EP ddr status            # calibration, afi_wlat, afi_clk
sudo ./dump_debug $PCIE_EP ddr rw                # single bursts
sudo ./dump_debug $PCIE_EP ddr sweep             # bank / row aliasing
sudo ./dump_debug $PCIE_EP ddr test 0 134217728 0x0123456789ABCDEF   # 8 GB
DMA_TEST_OFFSET=3 sudo -E ./dma_test $PCIE_EP ddr 4096 3
sudo numactl -N $NODE -m $NODE ./dma_test $PCIE_EP ddr 16777216 3            # MB/s
sudo dmesg | grep -i aer                             # none expected
```

Report throughput in MB/s with size, iterations and NUMA pinning to the
endpoint's node ([9.4.5](9-performance.md#945-numa-placement-study-build-0x1c)).

## 8.6 Known issues

### 8.6.1 Open

- [ ] **64 B AVX-512 BAR read** not retried on hardware since the RCB fix
      (v4); misaligned DMA refusal verified in simulation only
- [x] **AXI master sniffer entries 254-255 unreadable**: `DEPTH` 256, but
      entry n sits at `0x040 + 32 n` in an 8 KB window (13 address bits),
      so only entries 0-253 could be read (found writing the register map,
      `regs/bar0.rdl`). Fixed in v8 (from 0x61): `DEPTH` 254, and
      `axi_sniffer` rejects more at elaboration, as `pcie_sniffer` does

### 8.6.2 Next steps

1. **Engine pipelining (v8)**: H2C streaming, C2H read-ahead, CplDs in
   every TX state, the block RAM DDR4 read FIFO and the bridge AW queue
   are done (0x63: H2C 15939, C2H 19101 MB/s at 4 GB - 1). Next:
   bidirectional traffic (both engines at once), a wider RX path (H2C)
   ([9.7.5](9-performance.md#975-phase-5-engine-pipelining-v8)). The
   limits of v7 and v8 are in [9.6](9-performance.md#96-efficiency-analysis)
2. **DDR4 look-ahead**: ACT / PRE for later requests while the head waits
   (only helps random access; sequential traffic runs at 90 % of peak)
3. **DDR4 channel 1** (comp1), same IP and blocks
4. **Scatter-gather DMA**: descriptor-based transfers

### 8.6.3 Done

- [x] **Host hang on a Gen5 host with 10-bit tags** (dut19, every design
      up to 0x63): the root port there has 10-Bit Tag Requester enabled
      and the endpoint advertises 10-Bit Tag Completer Supported, so BAR
      reads may carry tags 256-1023. The bridge returned only tag bits 7:0
      (and TC / Attr 0); the host could not match the CplD and raised a
      fatal error, handled firmware-first (APEI), with nothing in the
      kernel log. The next boot's BERT record showed one of our BAR CplDs
      as the cause. Fixed in 0x65 (spec 2.1.4.2, `tb_rtile` test 36);
      dut19 then passed every check at Gen5 x16. 0x66 also reports Byte
      Count / Lower Address from the byte enables (test 37)
- [x] Engine pipelining (v8, 0x51-0x64): H2C and C2H stream with
      read-ahead (no chunk buffers), 64 host reads in flight, CplDs taken
      in every TX state, DDR4 read FIFO in block RAM, bridge AW queue; H2C
      15939 MB/s (RX path), C2H 19101 MB/s (DDR4 read rate) at 4 GB - 1 on
      0x63; DMA perf counters; AXI master sniffer 254 entries
- [x] Host reads in flight (v7, 0x4D): 32 in-order MRds, H2C to DDR4
      10062 MB/s at 16 MB; RX FIFO drains one segment per cycle and no
      longer overflows; debug registers 0xA018-0xA038
- [x] MSI-X (v3), completion write-back (v3), 512 B TLPs and TX credits
      (v5), configurable datapath width (v5), BAR CplD RCB split (v4)
- [x] DMA to / from DDR4 (0x37), DDR4 controller (0x3C); single
      transfers up to 4 GB - 1 byte-exact on 0x3E
- [x] Sniffers (0x3D): AXI sniffers record same-cycle events (the W of
      every BAR write was lost) and write entry n at RAM address n (entry 0
      was empty, the last event unreadable); PCIe sniffer records a TLP once
      on its handshake (a held TLP filled the trace) and has 124 entries,
      all inside the 8 KB window; `lost` counter at `0x030`
- [x] `run_burst_test.sh` builds and runs `tb_axi_ram_burst.cpp` (8/8);
      the stale `run_axi_ram.sh` / `tb_axi_ram.cpp` removed
- [x] `bw_test` re-enabled (0x3E): 1,000,000 back-to-back BAR writes and
      reads (0.32 / 0.66 us each), read-back exact, link stays at 16 GT/s,
      no AER. The early hang predates the lossless RX FIFO (0x18) and the
      RX credit fix (0x19)

## 8.7 Development workflow

### 8.7.1 Formatting

| Files | Command |
|-------|---------|
| SystemVerilog | `verible-verilog-format --inplace <file>` |
| C / C++ | `clang-format -i <file>` |
| Shell | `shfmt -w <file>` |

### 8.7.2 Flow for an RTL change

1. Modify the RTL; declare signals before use.
2. Format.
3. Update and run the unit test of the module ([6.2](6-verification.md#62-unit-tests)).
4. Update and run the integration tests at 512 and the other widths.
5. Update the host tools if a register map or trace format changed; run
   co-sim.
6. Lint at 64 / 512 / 1024.
7. Update the docs: register tables in the spec, test counts in the
   README, the build table in the appendix.
8. Build, check timing (8.3), load (8.4), hardware checks (8.5).
9. Commit and push only when asked.

A new RTL file goes into `tb/run.sh`, `tb/run_tests.sh`,
`tb/build_sim_server.sh`, the unit test scripts that need it and
`fpga/bridge_hw.tcl`.

### 8.7.3 Common issues

| Issue | Check |
|-------|-------|
| "Undefined reference" in a Verilator build | the RTL file is in the build script; module names match |
| DMA test timeout | AW and W asserted together on the BAR port; `rlast` / `wlast` handling; testbench timeout |
| Sniffer not capturing | sniffer started (`0x1` to control); signals connected in `top.sv`; not full |
| Device not enumerated after loading | root port `power/control` (8.4 step 2); `setpci -s ${PCIE_RP} CAP_EXP+0x10.B` reads `40`; `dmesg`; power cycle and load again |

## 8.8 Project structure

```
build_fpga.sh           # build script (run from the repo root)
fpga/
├── pcie_bridge.tcl     # Platform Designer system + R-Tile IP parameters
├── bridge_hw.tcl       # component definition (RTL file list)
├── axi_bridge_hw.sv    # R-Tile 4-segment wrapper, EMIF, around rtl/top.sv
├── ip/ddr/*.ip         # EMIF PHY-only and calibration IP
├── pcie_bridge.qsf     # settings and pin assignments
├── pcie_bridge.sdc     # timing constraints
└── ddr_test.sdc        # DDR4 clock-crossing cuts
build/                  # generated (rm -rf on every build)
└── output_files/
    ├── pcie_bridge.sof
    └── pcie_bridge.sta.rpt
```
