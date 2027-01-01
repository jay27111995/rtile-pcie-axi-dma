# 7. Host Tools

## 7.1 Overview

All tools support both hardware and simulation modes:
- **Hardware**: `sudo ./tool <pcie_device>`: the endpoint's PCI address (`$PCIE_EP` below, from `lspci -d 1234:cafe`)
- **Simulation**: `./tool sim` (connects to sim_server)

## 7.2 Building

```bash
cd host
./build.sh
```

Produces: `dump_debug`, `dma_test`, `bw_test`, `test_bridge`

## 7.3 dump_debug - Debug and Trace Tool

The primary debugging tool with sniffer control and trace display.

### 7.3.1 Commands

| Command   | Description                              |
|-----------|------------------------------------------|
| `status`  | Show status of all sniffers (default)    |
| `start`   | Start all sniffers                       |
| `stop`    | Stop all sniffers                        |
| `clear`   | Clear all sniffers                       |
| `pcie N`  | Dump N PCIe trace entries                |
| `axi N`   | Dump N AXI slave trace entries           |
| `dma N`   | Dump N AXI master (DMA) trace entries    |
| `last`    | Show last RX/TX TLP headers              |
| `test`    | Self-test with trace capture             |
| `latency` | Measure read/write latencies             |
| `msix`    | Show MSI-X table and PBA (read-only)     |
| `ddr status` | DDR4: PLL, calibration, afi_clk frequency ([4.1](4-ddr4/spec.md)) |
| `ddr rw A [v]` / `ddr read A` | DDR4: one 64 B burst at register address A |
| `ddr sweep` | DDR4: unique data per bank group / bank / row (aliasing) |
| `ddr test [start] [count] [seed]` | DDR4: pattern write + read-back, up to 8 GB |

### 7.3.2 Examples

```bash
# Self-test
sudo ./dump_debug $PCIE_EP test

# Capture DMA trace
sudo ./dump_debug $PCIE_EP start
sudo ./dma_test $PCIE_EP c2h 64
sudo ./dump_debug $PCIE_EP dma 10

# Simulation mode
./dump_debug sim test
```

### 7.3.3 Trace Output

**PCIe Trace:**
```
  #  | Dir | Time (ns) |  Delta | Type | Len | Details
-----+-----+-----------+--------+------+-----+----------------------------------
   0 | RX  |      1328 |     +0 | MRd  |   2 | addr=0x00001000 tag=0x00
   1 | TX  |      1338 |    +10 | CplD |   2 | tag=0x00 bc=8
     |     |           |        |      |     | data: 00000000cafebabe
```

**AXI Master Trace (DMA):**
```
  #  | Ch  | Phase | Time (ns) |  Delta |   Address  | Len | Beat | Data               | Last
-----+-----+-------+-----------+--------+------------+-----+------+--------------------+------
   0 | AW/W |  AW  |       368 |     +0 | 0x00000000 |   4 |    0 | 0x0000000000000000 | -
   1 | AW/W |  W   |       370 |     +2 | 0x00000000 |   4 |    0 | 0xddccbbaa00000000 | -
   2 | AW/W |  W   |       372 |     +4 | 0x00000008 |   4 |    1 | 0xddccbbaa00000008 | -
   3 | AW/W |  W   |       374 |     +6 | 0x00000010 |   4 |    2 | 0xddccbbaa00000010 | -
   4 | AW/W |  W   |       376 |     +8 | 0x00000018 |   4 |    3 | 0xddccbbaa00000018 | Y
```

## 7.4 dma_test - DMA Validation

Tests DMA transfers between host memory and FPGA.

### 7.4.1 Usage

```bash
sudo ./dma_test <device> <command> [size] [iterations]
```

| Command               | Description                                       |
|-----------------------|---------------------------------------------------|
| `credits`             | TX credits the R-Tile granted per type (P / NP / CPL): init done, infinite or the header / data credits held, TLPs sent before credit init, host reads in flight of the build (CAPS) (PCIe status page, BAR0 0xA000 / 0xA008 / 0xA010) |
| `rddbg`               | Host read path and H2C debug registers (BAR0 0xA018-0xA038, [2.1.7](2-pcie-bridge/spec.md#217-tx-credits)): slot pointers, `s_sent`, CplD / MRd counters, RX FIFO overflow, H2C state. Also printed by every DMA timeout, before the device is closed (the next open resets the design) |
| `h2c`, `c2h`, `all`   | Polled transfer (done bit), byte-exact: any size 1-4096, every byte in the range checked and the bytes up to one QW past it must stay untouched |
| `h2c_irq`, `c2h_irq`  | Transfer completed by MSI-X vector 0, timed       |
| `irq`                 | Both directions with MSI-X                        |
| `irq_trace`           | One MSI-X transfer per direction: FPGA time (sniffer) vs. host wall clock (sizes up to 256 B fit the trace) |
| `h2c_wb`, `c2h_wb`, `wb` | Transfer completed by the write-back record (`ctrl.wb_en`), CPU polls host memory, timed |
| `compare`             | Same transfer with poll done bit / MSI-X / write-back, both directions, min/avg/max |
| `latency`             | Host memory read latency from the PCIe sniffer    |
| `regs`                | DMA register access only                          |
| `ddr [size] [iters]` | Round trip host A -> DDR4 -> host B through the DMA engine (local `0x2_0000_0000 + DMA_TEST_DDR`), byte-exact with sentinels, MB/s per direction; sizes up to 4 GB - 1 (buffers at IOVA `0x2_0000_0000` and `0x4_0000_0000`, pinned) |

The `*_irq` commands time from the start write to the MSI-X arriving at the
tool (busy-polled eventfd), report min/avg/max over the iterations, and check
that C2H data is already in host memory when the interrupt arrives, that the
done bit is set, and that no extra message is sent. On hardware vfio-pci
programs the MSI-X table; this needs a v3 bitstream (MSI-X capability).

### 7.4.2 Examples

```bash
sudo ./dma_test $PCIE_EP h2c 64    # Host to FPGA
sudo ./dma_test $PCIE_EP c2h 256   # FPGA to host
sudo ./dma_test $PCIE_EP irq 4096 100  # MSI-X completion, 100 runs
./dma_test sim h2c 64                   # Simulation
./dma_test sim irq 256 5                # Simulation, MSI-X
```

## 7.5 bw_test - Bandwidth Measurement

DMA bandwidth to and from the 4 KB local RAM, BAR MMIO rate and data
checks, on hardware or against `sim_server`.

```bash
sudo ./bw_test $PCIE_EP all           # bar, verify 4 KB, h2c, c2h, latency
sudo ./bw_test $PCIE_EP bar 100000    # back-to-back BAR writes, reads, read-back
sudo ./bw_test $PCIE_EP verify 4096   # H2C and C2H data check
sudo ./bw_test $PCIE_EP h2c 4096 1000
./bw_test sim all
```

Times are host wall clock from the start write to the done bit, polled
with BAR reads (about 0.7 us each), so they are higher than the
write-back numbers of `dma_test compare` (0x3E, 4 KB x 1000, NUMA-pinned:
H2C 478 MB/s, C2H 1571 MB/s). It was disabled after rapid BAR accesses
hung the link on an early build (before the lossless RX FIFO and the RX
credit fix); on 0x3E it runs 1,000,000 back-to-back BAR writes and reads
without a hang ([8.6](8-build-and-bringup.md#86-known-issues)).

## 7.6 VFIO Setup (Hardware)

Before running hardware tests:

```bash
# Unbind from kernel driver
echo $PCIE_EP | sudo tee /sys/bus/pci/devices/$PCIE_EP/driver/unbind

# Bind to VFIO
sudo modprobe vfio-pci
echo vfio-pci | sudo tee /sys/bus/pci/devices/$PCIE_EP/driver_override
echo $PCIE_EP | sudo tee /sys/bus/pci/drivers/vfio-pci/bind
```

**Test hooks (environment variables)**

Pass them through `sudo` with `sudo env VAR=value ./dma_test ...`.
`VAR=value sudo -E ./dma_test ...` works with classic sudo, but sudo-rs
(the default on newer Ubuntu) ignores `-E`, and the tool then runs with
the defaults without saying so.

| Variable | Effect |
|----------|--------|
| `PCIE_IOMMU=auto\|iommufd\|container` | IOMMU backend (hardware) |
| `DMA_TEST_PERF=1` | `dma_test ddr`: after each transfer print the DMA perf counters (busy cycles, cycles per 512 B, each stall as a share; v8 builds from 0x61, older ones read `0xDEADDEAD`) |
| `DMA_TEST_DDR=N` | `dma_test ddr`: byte offset in the 8 GB DDR4 (default 0); offset + size beyond 8 GB is refused. Host and DDR start must have the same byte offset in 8 B (`DMA_TEST_OFFSET` adds to both), else the engine refuses the start |
| `DMA_TEST_OFFSET=N` | `dma_test h2c/c2h`: start N bytes into the buffer and the RAM (same offset on both sides, as the engine requires) |
| `DMA_TEST_BURST_LEN=N` | `dma_test`: DMA `burst_len` (max 8 B beats per TLP, 1-64, default 64 = 512 B). `4` gives the 32 B TLPs of v3 (up to 0x1C), `16` the 128 B TLPs of v4 (0x1D) |
| `DMA_TEST_ALIGN64=1` | `dma_test`: set `ctrl.align64` (first TLP ends on a 64 B boundary) |
| `DMA_TEST_FLUSH=1` | `dma_test`: `clflush` the DMA buffers before each timed transfer (NUMA / coherence experiments) |
| `DMA_TEST_WAIT_FILE=<path>` | `dma_test`: after enabling MSI-X, wait until the file exists (lets a script move the interrupt with `/proc/irq/<n>/smp_affinity_list`) |
| `PCIE_SIM_SOCKET=<path>` | Simulation socket |

On a multi-socket host pin the tool and its memory to the FPGA's node:
`numactl --physcpubind=<cpu> --membind=<node> sudo ./dma_test ...` (node:
`cat /sys/bus/pci/devices/<bdf>/numa_node`). See
[9.4.5](9-performance.md#945-numa-placement-study-build-0x1c).

## 7.7 Host Library (`host/lib`)

All tools use one interface, `pcie::Device` (`pcie_device.h`), so the same
code runs on hardware and against the co-simulation.

```cpp
auto dev = pcie::Device::open(getenv("PCIE_EP")); // a BDF or "sim"
pcie::Bar &bar = dev->bar(0);                    // read32/64, write32/64
auto buf = dev->allocDma(4096, 0x100000000);     // DMA buffer at a fixed IOVA
buf->write64(0, pattern);                        // CPU access (HW and sim)

pcie::MsixLayout l = dev->msix().layout();       // from config space
dev->msix().enable(1);                           // vfio programs the table
bar.write64(DMA_CTRL, start | irq_en);
uint64_t n = dev->msix().wait(0, 100000);        // vector 0, 100 ms, spin
```

| Class | Hardware | Simulation |
|-------|----------|------------|
| `Device` | vfio-pci device; enables Memory Space + Bus Master | `sim_server` socket |
| `Bar` | mmap of the BAR region | `SIM_CMD_READ32/64`, `WRITE32/64` |
| `DmaBuffer` | `MAP_SHARED` anonymous memory, pre-faulted, IOMMU-mapped; unmapped on destruction | simulated host memory |
| `Msix` | `VFIO_DEVICE_SET_IRQS`, one eventfd per vector | programs the MSI-X table like the kernel, `SIM_CMD_IRQ_WAIT` |

Errors are reported as `pcie::Error` exceptions (operation and errno); the
tools print them and exit with status 1.

**IOMMU backends** (hardware), selected with `PCIE_IOMMU`:

| `PCIE_IOMMU` | Backend | Interface |
|--------------|---------|-----------|
| `auto` (default) | iommufd, else container | |
| `iommufd` | iommufd | `/dev/vfio/devices/vfioN` bound to `/dev/iommu`, one IOAS (`IOMMU_IOAS_MAP`) |
| `container` | legacy VFIO | `/dev/vfio/vfio` + `/dev/vfio/<group>`, type1v2 (`VFIO_IOMMU_MAP_DMA`) |

The backend in use is printed (`DMA buffer: ... (iommufd)`). iommufd needs
kernel headers with the iommufd UAPI at build time (Linux 6.6+) and
`CONFIG_IOMMUFD` + `CONFIG_VFIO_DEVICE_CDEV` at run time; otherwise only the
container backend is built or used. With `sudo`, pass the variable through:
`PCIE_IOMMU=container sudo -E ./dma_test ...`. Both backends give the same
DMA and MSI-X results (see [9. Performance](9-performance.md)).

## 7.8 Directory Structure

```
host/
├── build.sh              # Build script
├── lib/
│   ├── pcie_device.h     # Device / Bar / DmaBuffer / Msix interface
│   ├── pcie_device.cpp   # Device::open (hardware or "sim")
│   ├── vfio_device.cpp   # vfio-pci, iommufd + container backends, MSI-X
│   ├── sim_device.cpp    # sim_server backend
│   └── sim_protocol.h    # Co-sim protocol
└── tools/
    ├── dump_debug.cpp    # Debug/trace tool
    ├── dma_test.cpp      # DMA test (polled, MSI-X, traces)
    ├── main.cpp          # test_bridge: basic register test
    └── bw_test.cpp       # Bandwidth and BAR MMIO test
```
