# FPGA Build

## Prerequisites

- Intel Quartus Prime Pro 25.3.1 (Agilex 7 R-Tile)
- JTAG programmer connected to the FPGA board

On the FPGA host Quartus lives on an NFS share that is not mounted after a
reboot:

```bash
sudo mount -t nfs 10.255.2.11:/opt/ALTERA /opt/ALTERA
source /opt/common/bin/quartus25.3.1_init.sh
```

## Building

From the repository root, with an 8-bit revision ID (it becomes the PCIe
Revision ID, `lspci ... (rev 1b)`):

```bash
./build_fpga.sh 0x1B          # DMA datapath width 512 (default)
./build_fpga.sh 0x1B 64       # 64-bit DMA datapath (v5 behaviour)
```

The optional second argument sets the DMA datapath width (64, 128, 256,
512, 1024; see [DMA Datapath Width](axi-width.md)). It is added to the
build's qsf as `VERILOG_MACRO "DMA_DATA_W=<width>"` and appears in the SOF
name (`...-revid-0x1B-w512-...`).

A build takes about 25 minutes. To keep it running after logout:

```bash
setsid nohup ./build_fpga.sh 0x1B > build_0x1B.log 2>&1 < /dev/null &
```

The script:
1. Copies `rtl/*.sv` and `fpga/*` into `build/`
2. Generates the Platform Designer system (`pcie_bridge.tcl`, IP parameters)
3. Generates the IP Verilog
4. Runs the Quartus flow (synthesis, fit, timing)

Output: `pcie-bridge-revid-<rev>-git-<describe>-md5-<md5>.sof` in the
repository root (versioned copy of `build/output_files/pcie_bridge.sof`).

## Programming

Programming the FPGA drops the PCIe link, so remove the device from Linux and
disable the link first, otherwise the host sees a surprise link-down.

```bash
export PCIE_EP=0000:b1:00.0   # FPGA endpoint
export PCIE_RP=0000:b0:02.0   # root port above it
export SOF=pcie-bridge-revid-0x1B-...sof
```

### 1. Remove the endpoint and disable the link

```bash
echo 1 | sudo tee /sys/bus/pci/devices/${PCIE_EP}/remove 2>/dev/null || true
sudo setpci -s ${PCIE_RP} CAP_EXP+0x10.B=0x50   # Link Control: Link Disable
sudo setpci -s ${PCIE_RP} CAP_EXP+0x10.B        # should read 50
```

### 2. Program over JTAG

```bash
quartus_pgm -c 1 -m JTAG -o "p;${SOF}"
```

(or the Quartus Programmer GUI with the same `.sof`). A JTAG-loaded image is
volatile: after a power cycle the FPGA comes up with whatever is in flash, so
program again.

### 3. Re-enable the link and rescan

```bash
sudo setpci -s ${PCIE_RP} CAP_EXP+0x10.B=0x40   # clear Link Disable
sleep 3
echo 1 | sudo tee /sys/bus/pci/rescan
```

### 4. Bind to vfio-pci

The host tools use VFIO:

```bash
echo ${PCIE_EP} | sudo tee /sys/bus/pci/devices/${PCIE_EP}/driver/unbind 2>/dev/null || true
echo vfio-pci | sudo tee /sys/bus/pci/devices/${PCIE_EP}/driver_override
echo ${PCIE_EP} | sudo tee /sys/bus/pci/drivers/vfio-pci/bind
```

### 5. Verify

```bash
lspci -s ${PCIE_EP}                        # 1234:cafe (rev <revid>)
sudo lspci -vv -s ${PCIE_EP} | grep -E "LnkSta:|MSI-X|Vector table|PBA|Kernel driver"
sudo ./host/dump_debug ${PCIE_EP} test
```

Expected for v3 (MSI-X):

```
LnkSta:  Speed 16GT/s (downgraded), Width x16
Capabilities: [b0] MSI-X: Enable- Count=4 Masked-
        Vector table: BAR=0 offset=00008000
        PBA: BAR=0 offset=00008800
Kernel driver in use: vfio-pci
```

If the Vector table / PBA offsets differ, do not enable MSI-X (the kernel
would program the table into another register block); `dma_test` refuses in
that case.

vfio-pci runtime-suspends an idle device to D3hot, where BAR reads return
all-ones. The host tools wake it by opening the VFIO device. For raw access
through `/sys/bus/pci/devices/${PCIE_EP}/resource0` keep it in D0:
`echo on | sudo tee /sys/bus/pci/devices/${PCIE_EP}/power/control`.

## Timing Analysis

After a build:

```bash
awk '/^; Setup Summary/,/^Delay/' build/output_files/pcie_bridge.sta.rpt
awk '/^; Hold Summary/,/^Delay/'  build/output_files/pcie_bridge.sta.rpt
```

Key clocks:
- `dut|dut_pld_clkout`: 500 MHz core clock (must meet timing; margin is
  only tens of ps)
- `dut|dut_pld_clkout_slow`: 125 MHz (passes easily)

## Troubleshooting

### Device Not Enumerated

1. Check JTAG programming succeeded
2. Verify the link is enabled: `sudo setpci -s ${PCIE_RP} CAP_EXP+0x10.B` = 40
3. Check `dmesg | tail -20`
4. Power cycle (then program again)

### Timing Failure

If setup slack is negative:
1. Check which paths fail in `build/output_files/pcie_bridge.sta.rpt`
2. Common fixes: pipeline registers, reduce combinational depth
3. Consider reducing sniffer depths if sniffers cause timing issues

## Project Structure

```
build_fpga.sh           # Build script (run from repo root)
fpga/
├── pcie_bridge.tcl     # Platform Designer system + R-Tile IP parameters
├── bridge_hw.tcl       # Component definition (RTL file list)
├── axi_bridge_hw.sv    # R-Tile 4-segment wrapper around rtl/top.sv
├── pcie_bridge.qsf     # Settings and pin assignments
└── pcie_bridge.sdc     # Timing constraints
build/                  # Generated (rm -rf on every build)
└── output_files/
    ├── pcie_bridge.sof
    └── pcie_bridge.sta.rpt
```
