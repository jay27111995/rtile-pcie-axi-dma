# AGENTS.md

Rules and context for AI agents (Kiro, Claude, others) working on this
repo. This is the only agent file; tools that look for another name
(e.g. `CLAUDE.md`) should be pointed here.

**If `AGENTS.local.md` exists, read it too.** It holds the details of the
local machines (hosts, paths, device addresses, lab conventions, quirks)
and is not in git. This file stays generic.

## Project

PCIe-to-AXI bridge with a DMA engine, MSI-X, a completion write-back
record, debug sniffers and an own DDR4 controller, for the Intel Agilex 7
R-Tile dev kit (DK-DEV-AGI027-RA, part `AGIB027R29A1E1VB`). Start with
[docs/README.md](docs/README.md).

| Dir | Content |
|-----|---------|
| `rtl/` | SystemVerilog (core clock 500 MHz; DDR4 side on afi_clk 333 MHz) |
| `tb/` | Verilator testbenches, R-Tile and DDR4 models, `sim_server` for co-sim |
| `host/` | host tools (`dump_debug`, `dma_test`, `bw_test`), vfio-pci |
| `fpga/` | Quartus / Platform Designer project, SDC, IP |
| `docs/` | numbered chapters, spec + MAS per block |

## Working rules

- **Never commit, amend or push without asking**, every time.
- **Push only to the project's own remote** (named in `AGENTS.local.md`);
  never change git config without asking.
- **Format every changed file** before saying you are done:
  - SV: `verible-verilog-format --inplace <file>`
  - C/C++: `clang-format -i <file>`
  - shell: `shfmt -i 4 -w <file>` (`build_fpga.sh`: `shfmt -i 2 -ci -w`),
    the indent each script already uses
- **Throughput in MB/s** (decimal), with size, iterations and NUMA pinning.
- **Hardware step by step (n-1)**: first the existing checks still pass,
  then the new feature, smallest case first.
- Explanations to the user: short, one step at a time.
- No unrequested refactors; follow the existing style (comments explain
  why, name the build that showed a problem).

## Simulation (before any build)

```bash
cd tb
./run.sh                                   # integration, 35 tests (37 checks), DMA_W=512, DMA_RD=1
for w in 64 128 256 1024; do DMA_W=$w ./run.sh; done
for rd in 8 32; do DMA_RD=$rd ./run.sh; DMA_RD=$rd TB_CPL_LAT=400 TB_CPL_JIT=200 TB_CPL_REORDER=1 ./obj_dir/tb_rtile; done
./run_ddr.sh                               # ddr_test + ddr_axi + ddr4_ctrl, 37 checks
./run_ctrl.sh                              # ddr4_ctrl random traffic, afi_wlat 1/2/3
./run_tests.sh                             # regression + benchmarks
verilator --lint-only -Wall --unroll-count 256 --top-module top -GDMA_DATA_W=512 \
    -I../rtl ../rtl/rtile_pkg.sv ../rtl/bar0_regs_pkg.sv $(ls ../rtl/*.sv | grep -v _pkg)
```

A new RTL file goes into `tb/run.sh`, `tb/run_tests.sh`,
`tb/build_sim_server.sh`, the unit test scripts that need it and
`fpga/bridge_hw.tcl`. Packages (`rtile_pkg.sv`, `bar0_regs_pkg.sv`) come
first in every list.

Timing checks that guard the DDR4 model (`tb/ddr4_model.h`) must stay
mutation-tested: setting a controller timing parameter too short has to
fail a test.

## Build

- `./build_fpga.sh <revid> [width] [reads]` with the Quartus 25.3.1
  environment loaded (about 55 min; revid = next free hex, shown as the
  PCI revision). The SOF lands in the repo root. Git keeps only the SOF
  of the latest hardware-verified build (force-added, replacing the
  previous one; docs 8.2); ask before swapping it.
- After every build check, before loading:
  - `build/output_files/pcie_bridge.sta.rpt`: Setup, Hold, Recovery,
    Removal and DDR summaries all `Pass` (core 500 MHz is tight; fix the
    path in RTL, do not rely on seeds)
  - `grep -c "(16746)" build/output_files/pcie_bridge.syn.rpt` = 0:
    Quartus turns a signal used before its declaration into an implicit
    1-bit net (build 0x33). Declare before use.

## Loading a SOF and hardware checks

`PCIE_EP` = the FPGA endpoint (`lspci -D -d 1234:cafe`), `PCIE_RP` = its
root port. Raw commands, one by one (docs 8.4):

1. Book the board if it is shared (lab convention in `AGENTS.local.md`).
2. `echo on | sudo tee /sys/bus/pci/devices/$PCIE_RP/power/control`
   (kernels that runtime-suspend an empty root port would restore Link
   Disable on the rescan; the endpoint never appears).
3. `echo 1 | sudo tee /sys/bus/pci/devices/$PCIE_EP/remove`
4. `sudo setpci -s $PCIE_RP CAP_EXP+0x10.B=0x50` (link disable)
5. `quartus_pgm -c 1 -m jtag -o "p;<sof>@1"`
6. `sudo setpci -s $PCIE_RP CAP_EXP+0x10.B=0x40` (link enable)
7. `echo 1 | sudo tee /sys/bus/pci/rescan`; `lspci -s $PCIE_EP` shows
   `rev <revid>`
8. `sudo modprobe vfio-pci`; `echo vfio-pci | sudo tee
   /sys/bus/pci/devices/$PCIE_EP/driver_override`; `echo $PCIE_EP | sudo
   tee /sys/bus/pci/drivers/vfio-pci/bind`
9. Release the booking when done.

Hardware checks (`host/`, after `./build.sh`), pinned to the endpoint's
NUMA node for throughput:

```bash
sudo ./dump_debug $PCIE_EP test
sudo ./dma_test $PCIE_EP all
sudo ./dma_test $PCIE_EP irq
sudo ./dump_debug $PCIE_EP ddr status | rw | sweep
sudo ./dump_debug $PCIE_EP ddr test 0 134217728 <seed>   # 8 GB
sudo ./dma_test $PCIE_EP ddr <size> <iters>               # DMA_TEST_OFFSET, DMA_TEST_DDR, DMA_TEST_PERF=1
sudo dmesg | grep -i aer                                  # none expected
```

## Docs

- No local paths, host names, user names or device addresses in
  anything tracked by git (docs, README, this file): write the generic
  step and keep the specifics in `AGENTS.local.md`.
- `docs/README.md` is the table of contents. Chapters are numbered;
  every block (PCIe bridge, DMA engine, DDR4, debug) has a folder with
  `spec.md` (what it does, as seen from outside: interfaces, registers,
  behavior) and `mas.md` (how it is built: structure, state machines,
  timing, verification).
- Headings carry the chapter number. Single-page chapters: `# 6.
  Verification`, `## 6.2`, `### 6.2.1`. Block folders: each page is a
  subchapter, `# 3.1 DMA Engine: Specification`, `## 3.1.4`, `### 3.1.4.2`.
  Refer to sections by number ("spec 3.1.5.2").
- Links: relative, with GitHub anchors of the numbered headings
  (`spec.md#314-register-map`); check that every link resolves after
  moving or renaming a heading.
- Build history (which build failed, why) goes to `docs/appendix/`, not
  into the spec.
- Update the register tables in the spec when a register changes, and the
  test counts in `README.md` when tests change.
- Charts: `docs/perf/throughput.csv` -> `docs/perf/plot.py` -> SVG (needs
  matplotlib). Update the CSV with the tables in chapter 9 and regenerate.
- Waveforms: `docs/wave/*.cfg.json` -> `docs/wave/gen.sh` (simulation,
  needs Verilator) -> `docs/wave/render.sh` (WaveDrom CLI) -> SVG. Taken
  from `tb_rtile` VCDs, not drawn; regenerate after an RTL change to the
  blocks they show (docs 6.9).
- Registers: `regs/bar0.rdl` (SystemRDL) is the source of the BAR0 map.
  After a change run `python3 regs/gen_regs.py` (needs
  `systemrdl-compiler`): it rewrites `host/lib/bar0_regs.h`,
  `rtl/bar0_regs_pkg.sv` and the tables between `<!-- regs:... -->`
  markers in the docs; `--check` must pass before done. Never edit the
  generated files or tables by hand.
- Diagrams: Mermaid only, no ASCII art (directory trees are fine).
