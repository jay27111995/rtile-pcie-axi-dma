# AGENTS.md

Rules and context for AI agents (Kiro, Claude, others) working on this
repo. `CLAUDE.md` points here; keep one source.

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
- **Push to GitHub**: `git@github.com:jay27111995/rtile-pcie-axi-dma.git`.
  The local `origin` may point at an unrelated Gerrit repo; do not push
  there and do not change git config without asking.
- **Format every changed file** before saying you are done:
  - SV: `verible-verilog-format --inplace <file>` (`module load
    verible/0.0-3752-g8b64887e`, or `~/bin/verible-verilog-format` on the
    fpga machine)
  - C/C++: `clang-format -i <file>`
  - shell: `shfmt -w <file>` (where installed)
- **Throughput in MB/s** (decimal), with size, iterations and NUMA pinning.
- **Hardware step by step (n-1)**: first the existing checks still pass,
  then the new feature, smallest case first.
- Explanations to the user: short, one step at a time.
- No unrequested refactors; follow the existing style (comments explain
  why, name the build that showed a problem).

## Simulation (before any build)

```bash
cd tb
./run.sh                                   # integration, 32 tests (34 checks), DMA_W=512
for w in 64 128 256 1024; do DMA_W=$w ./run.sh; done
./run_ddr.sh                               # ddr_test + ddr_axi + ddr4_ctrl, 37 checks
./run_ctrl.sh                              # ddr4_ctrl random traffic, afi_wlat 1/2/3
./run_tests.sh                             # regression + benchmarks
verilator --lint-only -Wall --top-module top -GDMA_DATA_W=512 -I../rtl ../rtl/*.sv
```

A new RTL file goes into `tb/run.sh`, `tb/run_tests.sh`,
`tb/build_sim_server.sh`, the unit test scripts that need it and
`fpga/bridge_hw.tcl`. Verilator is on the fpga machine, not the dev host.

Timing checks that guard the DDR4 model (`tb/ddr4_model.h`) must stay
mutation-tested: setting a controller timing parameter too short has to
fail a test.

## FPGA machine

- ssh alias `fpga`; repo at `~/rtile-pcie-axi-dma`. Sync with `git pull`
  (stash local changes first), not rsync.
- Quartus: after a reboot `sudo mount -t nfs 10.255.2.11:/opt/ALTERA
  /opt/ALTERA`, then `source /opt/common/bin/quartus25.3.1_init.sh`.
- Build: `./build_fpga.sh <revid> [width]` (about 55 min; revid = next
  free hex, shown as the PCI revision). The SOF lands in the repo root.
- After every build check, before loading:
  - `build/output_files/pcie_bridge.sta.rpt`: Setup, Hold, Recovery,
    Removal and DDR summaries all `Pass` (core 500 MHz is tight; fix the
    path in RTL, do not rely on seeds)
  - `grep -c "(16746)" build/output_files/pcie_bridge.syn.rpt` = 0:
    Quartus turns a signal used before its declaration into an implicit
    1-bit net (build 0x33). Declare before use.

### Loading a SOF (raw commands, one by one, no scripts)

The board is shared:
1. Book: `[ -e /var/lock/BOOKED ] || echo $USER > /var/lock/BOOKED`, check
   the owner is you.
2. Kernel 7.0: `echo on | sudo tee /sys/bus/pci/devices/0000:b0:02.0/power/control`
   (else the root port runtime-suspends and the rescan restores Link
   Disable; the endpoint never appears).
3. `echo 1 | sudo tee /sys/bus/pci/devices/0000:b1:00.0/remove`
4. `sudo setpci -s 0000:b0:02.0 CAP_EXP+0x10.B=0x50` (link disable)
5. `quartus_pgm -c 1 -m jtag -o "p;<sof>@1"`
6. `sudo setpci -s 0000:b0:02.0 CAP_EXP+0x10.B=0x40` (link enable)
7. `echo 1 | sudo tee /sys/bus/pci/rescan`; `lspci -s b1:00.0` shows
   `rev <revid>`
8. `sudo modprobe vfio-pci`; `echo vfio-pci | sudo tee
   /sys/bus/pci/devices/0000:b1:00.0/driver_override`; `echo 0000:b1:00.0
   | sudo tee /sys/bus/pci/drivers/vfio-pci/bind`
9. When done: `rm /var/lock/BOOKED` (own booking only).

The link trains at Gen4 x16 (16 GT/s, host Ice Lake root port
`0000:b0:02.0`). Pin benchmarks to NUMA node 1 (`numactl -N 1 -m 1`).

### Hardware checks (host/, after `./build.sh`)

```bash
sudo ./dump_debug 0000:b1:00.0 test
sudo ./dma_test 0000:b1:00.0 all
sudo ./dma_test 0000:b1:00.0 irq
sudo ./dump_debug 0000:b1:00.0 ddr status | rw | sweep
sudo ./dump_debug 0000:b1:00.0 ddr test 0 134217728 <seed>   # 8 GB
sudo ./dma_test 0000:b1:00.0 ddr <size> <iters>               # DMA_TEST_OFFSET, DMA_TEST_DDR
sudo dmesg | grep -i aer                                      # none expected
```

## Docs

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
- Charts: `docs/perf/throughput.csv` -> `docs/perf/plot.py` -> SVG
  (`module load python/3.11.5 python/3.11-addons-matplotlib-3.9.0`).
  Update the CSV with the tables in chapter 9 and regenerate.
- Diagrams: Mermaid only, no ASCII art (directory trees are fine).
