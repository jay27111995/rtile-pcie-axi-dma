# 9. Performance

Performance measurements, analysis, and optimization roadmap for the PCIe-AXI bridge.

![DMA 4 KB throughput per design version](perf/dma4k.svg)

![DDR4 path: bring-up sequencer vs. controller](perf/ddr.svg)

![H2C and C2H to DDR4, 16 MB: 1 to 64 host reads in flight, v7 and v8](perf/maxrd.svg)

The charts are generated from [perf/throughput.csv](perf/throughput.csv)
by [perf/plot.py](perf/plot.py) (sources: 9.4.8.2 / 9.4.13, 9.4.11 and
9.4.12, 9.4.14-9.4.17). When a number in those tables changes, update the CSV and run
the script.

Current state (v8, build 0x63, 64 host reads in flight, Gen4 x16): H2C
to DDR4 15939 MB/s, C2H 19101 MB/s (4 GB - 1; 15746 / 18310 MB/s at 16
MB), 4 KB H2C / C2H 2148 / 3127 MB/s. H2C runs at the RX path's 16 GB/s,
C2H at the DDR4 channel's read rate; the limits and the next steps are in
9.6 and 9.7.

## 9.1 Current Configuration

| Parameter | Value |
|-----------|-------|
| PCIe Generation | Gen5 x16 endpoint (R-Tile); the link trains at Gen4 x16 (host Ice Lake root port, max 16 GT/s) |
| Link Speed | 16 GT/s per lane x16 (Gen4): ~31.5 GB/s per direction after 128b/130b encoding, before TLP overhead (Gen5 would be 32 GT/s, ~63 GB/s) |
| Clock Frequency | 500 MHz (2 ns/cycle) |
| AXI Data Width | DMA datapath `DMA_DATA_W`, default 512-bit (64 / 256 / 512 hardware-verified, [3.1.2.1](3-dma-engine/spec.md#3121-dw-datapath-width)); BAR access 64-bit |
| Max Payload Size | 512 bytes (128 DW), DMA `burst_len` 64 (v5 and later; 128 B in v4, 32 B up to v3) |
| Max Read Request Size | 512 bytes (128 DW) (v5 and later; 128 B in v4, 32 B up to v3) |
| Host reads in flight | `MAX_RD` (build parameter): 64 in v8 (0x57 - 0x63, Extended Tag), 32 in v7 (0x4D), 1 up to v6 |
| Host writes (MWr) in flight | in the bridge: one sent, one filled, two AWs queued (v8, 0x62); one up to v7. C2H local reads ahead: 8 chunks (4 on 0x5B - 0x61) |
| Local memory | 4 KB on-chip RAM, 8 GB DDR4 (v6 and later, local bit 33) |

## 9.2 Test Platform

All hardware measurements below use the same setup unless a version says
otherwise.

| | |
|---|---|
| FPGA | Intel Agilex 7, R-Tile PCIe hard IP, core clock 500 MHz |
| Host CPU | Intel Xeon Gold 6336Y @ 2.40 GHz, 4 TB RAM |
| Root port | Ice Lake PCIe root port, Gen4 x16 |
| OS / access | Linux, vfio-pci (IOMMU enabled) |
| Link | `LnkCap 32GT/s x16`, `LnkSta 16GT/s (downgraded) x16`: trains at Gen4, not Gen5 |
| Root complex limits | MaxPayload 512 B, MaxReadReq 512 B, RCB 64 B (the design uses up to 32 B TLPs to v3, 128 B from v4, 512 B from v5). The host answers each 512 B MRd with one 512 B CplD (v7 debug counters: CplD headers = MRds) |
| NUMA | 2 sockets, 96 threads, FPGA on node 1 (CPUs 24-47, 72-95). Build 0x1C measurements are pinned to CPU 24; see [NUMA placement study](#945-numa-placement-study-build-0x1c) |

**Reference:** Intel R-Tile Performance Design Example achieves ~59 GB/s read/write on Gen5 x16.

## 9.3 Measurement Methodology

### 9.3.1 Throughput (GB/s)
Standard PCIe throughput measurement:
1. Configure transfer size and outstanding transaction count
2. Start timer, initiate N transfers
3. Wait for all completions
4. Calculate: `throughput = (N × transfer_size) / elapsed_time`

Measure separately for:
- **Write throughput**: Posted MWr transactions (no completion)
- **Read throughput**: MRd + CplD round-trip
- **Bidirectional**: Simultaneous read + write

### 9.3.2 Latency
- **Host-side**: `clock_gettime(CLOCK_MONOTONIC)` before/after MMIO access, averaged over 1000+ iterations
- **FPGA-side**: Sniffer timestamp delta between RX TLP and TX response (2 ns resolution at 500 MHz)

### 9.3.3 DMA Transfer Time
Polling the done bit is not a usable completion time (each poll is a ~0.8 us
BAR read, and C2H "done" only means the writes were issued). From v3 the
transfer is completed by MSI-X vector 0 (`dma_test h2c_irq | c2h_irq | irq`):
- **Host wall clock**: `CLOCK_MONOTONIC` from the start write to the MSI-X
  eventfd firing (busy-polled). Includes the start write reaching the device
  and the interrupt reaching userspace (interrupt remapping, kernel vfio
  handler, eventfd).
- **FPGA-side** (`dma_test irq_trace`): PCIe sniffer, start MWr RX ->
  MSI-X MWr TX, in the same process (vfio resets the function on open,
  which clears the sniffer).
- For C2H the MSI-X follows the data MWrs (posted ordering); the tool checks
  that the data is in host memory when the interrupt arrives.

## 9.4 Hardware Measurements

### 9.4.1 Design v1 (Build 0x0D, commit 9e183aa)

**Design characteristics:**
- Single-beat TLPs (8 bytes per TLP)
- 1 outstanding transaction
- 32/64 entry sniffers

#### 9.4.1.1 Latency

| Metric | Access Size | Value | Method | Description |
|--------|-------------|-------|--------|-------------|
| BAR MMIO read | 8 bytes | ~850-900 ns | Host wall clock | Host issues MRd (2 DW), waits for CplD |
| FPGA bridge latency | 8 bytes | 10 ns (5 cycles) | Sniffer timestamps | RX MRd from host → TX CplD to host |
| AXI slave write | 8 bytes | ~2 ns (1 cycle) | Sniffer timestamps | Bridge → RAM: W handshake → B response |
| AXI slave read | 8 bytes | ~4 ns (2 cycles) | Sniffer timestamps | Bridge → RAM: AR handshake → R data |

#### 9.4.1.2 Host Memory Fetch

| Metric | Access Size | Value | Method | Description |
|--------|-------------|-------|--------|-------------|
| Host memory fetch | 8B | ~3-4 μs | Sniffer timestamps | FPGA TX MRd → RX CplD (memory read latency) |

- The first fetch likely includes an IOMMU IOTLB miss (page-table walk for the freshly mapped DMA buffer), so it is slower than later fetches.

### 9.4.2 Design v2 (Build 0x19, commit 17977b9)

**Design characteristics:**
- Multi-beat TLPs (32 bytes per TLP), DMA burst engine (1-16 beats, default 8)
- 1 outstanding transaction
- Lossless 4-segment RX FIFO, TX readyLatency adapter, R-Tile credit init per Intel example
- Local RAM in M20K with synchronous read
- 128/128/256 entry sniffers (M20K)
- Timing: setup +0.043 ns, hold +0.012 ns, Fmax 511 MHz (500 MHz target)

**Measured:** 2026-12-14, 0 PCIe completion timeouts during all runs

#### 9.4.2.1 Latency

| Metric | Access Size | Value | Method |
|--------|-------------|-------|--------|
| BAR MMIO read | 8 bytes | ~722-755 ns | `dump_debug latency`, host wall clock, steady state |
| FPGA bridge latency | 8 bytes | 12 ns (6 cycles) | Sniffer: RX MRd → TX CplD |
| AXI slave write | 8 bytes | 2 ns (1 cycle) | Sniffer: W → B |
| AXI slave read | 8 bytes | 6 ns (3 cycles) | Sniffer: AR → R |
| Host memory fetch, first | 32 bytes | ~2.3 us | Sniffer: TX MRd → RX CplD (`dma_test latency`) |
| Host memory fetch, next | 32 bytes | ~0.63 us | Same trace, following MRd → CplD |

#### 9.4.2.2 DMA Functional Results

| Transfer | Size | Result |
|----------|------|--------|
| H2C | 8 / 64 / 256 / 1024 / 4096 B | PASS (data verified) |
| C2H | 8 / 64 / 256 / 1024 / 4096 B | PASS (data verified) |
| H2C 64 B x10, C2H 256 B x10 | repeated | 20/20 PASS |

Whole-transfer times are intentionally not reported: host wall clock includes status-polling
overhead (~0.7 us per poll), and C2H "done" only means the posted writes were issued.
See the host memory fetch latency above for the DMA read path.

#### 9.4.2.3 Throughput (derived)

| Direction | Size | Throughput | Limit |
|-----------|------|------------|-------|
| H2C | 4 KB | ~50 MB/s (estimate) | 1 outstanding 32 B read, ~0.63 us round trip (sniffer) |

#### 9.4.2.4 Notes
- The first BAR read after each tool start takes ~6.4 us (one-time; excluded above).
- The first host memory fetch likely includes an IOMMU IOTLB miss (page-table walk for the freshly mapped DMA buffer); later fetches hit the IOTLB.
- All DMA runs verify the data.

### 9.4.3 Design v3 (Build 0x1B, commit fec3be3)

Same datapath as v2 plus MSI-X (vector 0 = DMA done), so only the DMA
completion measurements are new; everything else is as in v2.

**Measured:** 2026-12-16

#### 9.4.3.1 DMA with MSI-X completion (host wall clock)

100 transfers per size and direction, all PASS, C2H data in host memory at
interrupt time, no extra messages.

| Size | H2C min / avg / max (us) | C2H min / avg / max (us) |
|------|--------------------------|--------------------------|
| 8 B | 4.16 / 4.90 / 23.89 | 3.74 / 4.77 / 78.71 |
| 64 B | 4.92 / 5.23 / 13.36 | 3.77 / 3.81 / 4.22 |
| 256 B | 10.60 / 11.64 / 27.53 | 5.83 / 6.01 / 13.88 |
| 1 KB | 25.36 / 25.74 / 29.58 | 4.94 / 5.00 / 5.40 |
| 4 KB | 90.08 / 91.49 / 102.83 | 6.53 / 6.87 / 10.43 |

> These MSI-X tables (and `irq_trace` below) were taken unpinned, with the
> MSI-X interrupt on its default core. Placement changes the results
> considerably, see the [NUMA placement study](#945-numa-placement-study-build-0x1c).

#### 9.4.3.2 FPGA time vs. time outside the FPGA (`dma_test irq_trace`)

Single traced transfer after a warm-up, from the PCIe sniffer:

| Transfer | FPGA: start MWr RX -> MSI-X TX | Host wall clock | Outside the FPGA |
|----------|-------------------------------|-----------------|------------------|
| H2C 64 B (2 MRd) | 1.76 us | 5.58 us | 3.82 us |
| H2C 256 B (8 MRd) | 5.49 us | 9.08 us | 3.59 us |
| C2H 64 B (2 MWr) | 0.086 us | 4.25 us | 4.17 us |
| C2H 256 B (8 MWr) | 0.290 us | 4.10 us | 3.81 us |

- About 3.6-4.2 us of every completion is outside the FPGA: the posted start
  write travelling to the device plus interrupt delivery to userspace. For C2H
  this is >90 % of the measured time; the FPGA sends the MSI-X 14 ns after the
  last data MWr.
- H2C is bounded by host memory reads: one 32 B MRd outstanding at a time,
  ~0.68 us per round trip (8 in 5.4 us), so 4 KB (128 reads) takes ~90 us.
- C2H data path: 8 x 32 B MWr in 226 ns (~1.1 GB/s at the TLP level).
- The host overhead varies between runs of the tool, not within one: the
  same `c2h_irq 256 100` gave min 3.83 us in one run and 5.21 us in the next,
  while the FPGA part is ~0.3 us. Likely interrupt CPU placement / idle
  states (not verified; check with IRQ affinity and CPU pinning).

### 9.4.4 Design v3 with completion write-back (Build 0x1C)

Adds `ctrl.wb_en`: the DMA writes an 8-byte record to host memory after the
data (and before the MSI-X), and the CPU polls that memory. Timing: setup
+0.128 ns, hold +0.004 ns. n-1 behaviour unchanged (polled DMA 8 B - 4 KB,
`dump_debug test`, `dma_test regs`, 0x1B-equal times when pinned).

**Measured:** 2026-12-18, `taskset -c 24`, 100 iterations per method, every
transfer data-checked (C2H data already in host memory when the completion is
seen), host wall clock from the start write to completion seen, us:

| Size | H2C poll | H2C MSI-X | H2C write-back | C2H poll | C2H MSI-X | C2H write-back |
|------|----------|-----------|----------------|----------|-----------|----------------|
| 8 B | 1.97 | 4.94 | 1.83 | 1.06 | 4.03 | 1.18 |
| 64 B | 2.41 | 5.50 | 2.67 | 1.12 | 4.03 | 1.14 |
| 256 B | 6.87 | 9.91 | 6.79 | 1.97 | 4.19 | 1.37 |
| 1 KB | 23.98 | 26.24 | 23.55 | 2.73 | 5.06 | 2.12 |
| 4 KB | 89.74 | 91.11 | 87.70 | 5.59 | 7.80 | 5.28 |

Averages; min/max in the tool output. `poll` reads `status.done` over BAR0
(~0.8 us per read), `MSI-X` waits on the eventfd, `write-back` polls the
record in host memory.

- MSI-X costs 2.2-3.5 us more than the other two on every transfer
  (interrupt delivery + eventfd wake), and has the largest spread.
- Write-back vs. polling the done bit: no difference for the smallest
  transfers (both are about one PCIe round trip, ~1.1 us), then write-back
  wins by the granularity of the polled BAR read: C2H 256 B 1.37 vs 1.97 us,
  1 KB 2.12 vs 2.73 us, 4 KB 5.28 vs 5.59 us. Its spread is also the
  smallest (C2H 256 B: 1.34-1.41 us).
- Write-back also frees the CPU from hammering BAR0 while the DMA runs.
- H2C is bounded by the 32 B host reads (one outstanding), so the completion
  method matters little there (<3 us of ~90 us at 4 KB).

### 9.4.5 NUMA placement study (Build 0x1C)

Where the tool, its buffers and the interrupt run changes the results by up
to 44 %. All numbers: bitstream 0x1C, host wall clock, averages, iommufd
backend.

#### 9.4.5.1 Topology

| | |
|---|---|
| CPU | 2 x Intel Xeon Gold 6336Y (24 cores, 2 threads each), 96 CPUs |
| NUMA node 0 | CPUs 0-23, 48-71 (socket 0) |
| NUMA node 1 | CPUs 24-47, 72-95 (socket 1), **the FPGA is attached here** (`numa_node` = 1) |
| SMT pairs | CPU *n* and *n*+48 share a core (24/72 near, 0/48 far) |
| Node distance | 10 local, 20 remote (one UPI hop) |
| Frequency | `schedutil`; idle cores sit at 800 MHz, max 2401 MHz. Busy-poll loops ramp the core up, short runs include some ramp |
| Memory | 2 TB per node |
| MSI-X vector 0 | observed default delivery to CPU 37 (near socket, a different core than the tool on CPU 24) |

"Near" means node 1 (same socket as the FPGA's root port), "far" node 0.
Placement was done with `numactl --physcpubind=<cpu> --membind=<node>`;
`/proc/<pid>/numa_maps` confirmed the DMA buffer pages land on the requested
node. Short runs (100 iterations of a 90 us transfer = 9 ms) were not stable;
the tables below use 100 iterations for latencies of a few us and 2000
iterations (3 rounds, spread < 1 %) for the 4 KB H2C study.

#### 9.4.5.2 CPU placement alone: BAR read latency

`dump_debug latency`, RAM read at 0x1100, no DMA buffer involved (3 runs):

| Tool runs on | BAR read |
|--------------|----------|
| CPU 24 (near) | 755 ns |
| CPU 72 (near, SMT sibling of 24) | 684-754 ns |
| CPU 36 (near, other core) | 712-777 ns |
| CPU 0 (far) | 830 ns |
| CPU 48 (far, SMT sibling of 0) | 818-833 ns |
| CPU 12 (far, other core) | 855 ns |

A far core costs about 80-100 ns per BAR read (one socket hop). SMT sibling
vs. other core makes no measurable difference.

#### 9.4.5.3 CPU node x buffer node, three completion methods

Same transfer, 100 iterations per cell, us (avg). `poll` = done bit over
BAR0, `MSI-X` = interrupt on its default core, `wb` = write-back record.

| CPU / buffer | 64 B H2C poll / MSI-X / wb | 64 B C2H poll / MSI-X / wb | 4 KB H2C poll / MSI-X / wb | 4 KB C2H poll / MSI-X / wb |
|---|---|---|---|---|
| near / near | 2.41 / 5.54 / 2.57 | 1.11 / 4.12 / 1.12 | 90.4 / 91.2 / 87.7 | 5.60 / 7.86 / 5.30 |
| near / far | 2.41 / 6.59 / 2.53 | 1.10 / 5.62 / 1.14 | 90.3 / 92.4 / 87.8 | 5.56 / 9.11 / 5.34 |
| far / near | 3.69 / 7.25 / 3.34 | 1.38 / 5.93 / 1.56 | 126.3 / 130.0 / 125.9 | 5.55 / 9.73 / 5.56 |
| far / far | 2.90 / 7.34 / 3.20 | 1.36 / 5.87 / 1.57 | 109.1 / 112.7 / 108.2 | 5.56 / 9.70 / 5.65 |

- C2H is flat across placements except for MSI-X: the FPGA's writes are
  posted and the completion is one round trip.
- H2C 4 KB varies by 44 % (87.7 to 125.9 us), by CPU node first, buffer
  node second.
- MSI-X is slower whenever anything is far. With the buffer bound to the
  far node (`--membind`) the tool's own and the kernel's allocations (eventfd
  etc.) move there too, which probably explains the near-CPU/far-buffer MSI-X
  increase (not isolated).

#### 9.4.5.4 Why: cache coherence of the source buffer (H2C 4 KB, write-back)

The tool writes the 4 KB source buffer just before each H2C transfer, so its
lines sit (modified) in that CPU's cache. The FPGA's 128 sequential 32 B
reads then hit that cache, or have to snoop it across the socket link. With
`DMA_TEST_FLUSH=1` the tool flushes the lines (`clflush`) before the transfer
so the data is only in DRAM. us per transfer, 2000 iterations, 3 rounds:

| CPU / buffer node | no flush (data in the CPU's cache) | flush (data in DRAM) |
|---|---|---|
| near / near | **87.8** | 95.6 |
| near / far | **87.8** | 112.1 |
| far / near | **125.6** | 95.6 |
| far / far | **108.6** | 112.3 |

Per 32 B read (transfer time / 128):

| Where the FPGA's read is served from | us per read |
|---|---|
| Cache of the near socket | 0.686 |
| DRAM on the near node | 0.747 (+0.06) |
| Cache of the far socket, buffer's home on the far node | 0.848 (+0.16) |
| DRAM on the far node | 0.877 (+0.19) |
| Cache of the far socket, buffer's home on the near node | 0.981 (+0.30) |

- After a flush the result depends only on where the DRAM is (95.6 us near,
  112.2 us far), not on which CPU touched it. That confirms the cause.
- Without a flush a near CPU is best (87.8 us, the reads are cache hits on
  the FPGA's socket, 8 us better than from DRAM), and a far CPU is worst when
  the buffer's home node is the near one (125.6 us): each read goes to the
  near home agent and then has to snoop the far socket's cache, two hops.
- A far buffer costs the FPGA about 0.13 us per read (+16.6 us per 4 KB)
  when the data comes from DRAM.

#### 9.4.5.5 Interrupt placement (MSI-X, tool on CPU 24, buffer on node 1)

The MSI-X vector's IRQ (`/proc/irq/<n>/smp_affinity_list`) was moved while
the tool waited (`DMA_TEST_WAIT_FILE`), 2000 transfers per cell, busy-polling
eventfd read. us:

| MSI-X delivered to | H2C 64 B | C2H 64 B |
|--------------------|----------|----------|
| CPU 24, the tool's own core | **2.85** | **1.67** |
| CPU 72, SMT sibling of the tool's core | 5.40 | 4.56 |
| CPU 37, near socket, other core (default) | 5.57 | 4.16 |
| CPU 0, far socket | 6.75 | 5.62 |
| CPU 12, far socket, other core | 7.20 | 5.77 |

- Handling the interrupt on the same core that waits for it removes about
  2.7 us for H2C and 2.5 us for C2H, to within 0.4-0.6 us of polling the
  done bit (2.41 / 1.12 us). This suggests the interrupt itself is cheap and
  the cost in the other rows is notifying a different core (not isolated).
- An SMT sibling is as bad as another core here; a far core adds a further
  1.2-1.6 us.
- Caveat: this tool busy-polls the eventfd. A tool that sleeps in `poll()`
  would add scheduler wake-up latency; not measured.

#### 9.4.5.6 Practical settings for measurements

1. Pin the tool to a core on the FPGA's node (`numactl --physcpubind=24`).
2. Allocate the DMA buffers on that node (`--membind=1`, or first-touch
   from the pinned core).
3. For MSI-X latency, steer the vector to the waiting core; otherwise
   expect +2.5 us.
4. Keep the producing CPU on the near node, or flush the source buffer
   (`DMA_TEST_FLUSH=1`) to avoid cross-socket snoops on H2C.
5. Report the placement with every number. Unpinned runs land on either
   socket: this produced the 88-90 us vs. 111-112 us H2C 4 KB results seen
   before 0x1C.
6. Fix the CPU frequency of the measuring core while measuring
   (`echo performance | sudo tee
   /sys/devices/system/cpu/cpu24/cpufreq/scaling_governor`, back to
   `schedutil` afterwards). With `schedutil` the same bitstream gave two
   levels about 10 % apart between rounds (0x2B H2C 4 KB: 10.14 / 9.14 /
   9.15 us; 0x2F: 10.13 / 10.17 / 10.15 us); with `performance` rounds
   agree within 1 % (found while measuring 0x2F, see Design v5 below).

Open question: DDIO behaviour (whether the FPGA's writes land in the near
socket's L3) was not measured directly.

### 9.4.6 Design v4 (Build 0x1D): variable-length TLPs up to 128 B

DMA TLPs of 1 B to 128 B with byte-exact lengths (design notes in
[2.3 TLP Rules](2-pcie-bridge/tlp-rules.md)). Timing: setup +0.012 ns, hold
+0.007 ns. Measured 2026-12-18, tool pinned to one CPU of the endpoint's NUMA node,
iommufd backend, every transfer data-checked.

#### 9.4.6.1 Hardware checks

| Check | Result |
|-------|--------|
| n-1 with `DMA_TEST_BURST_LEN=4` (32 B TLPs as on 0x1C): `dump_debug test`, `dma_test regs`, polled h2c/c2h 8 B - 4 KB on iommufd and container, MSI-X and write-back 64 B / 4 KB (100 each) | PASS |
| Byte-exact: sizes 1, 3, 4, 13, 70, 72, 129, 255, 1000, 4000 B x offsets 0, 1, 5, 7, 8, 60 x h2c/c2h, with default, `align64` and `burst_len` 4; bytes up to one QW past the range checked untouched | 360/360 PASS |
| AER on endpoint and root port after all runs | none |
| TLPs on the link (`dma_test irq_trace 512`) | C2H: 4 MWr of 128 B. H2C: 4 MRd of 128 B, completed by the root complex as 8 CplDs of 64 B (split at its 64 B RCB) |

Not tested on hardware: misaligned start refusal (`dma_test` uses the same
offset on both sides; covered in simulation) and BAR reads over 32 B (the
64 B read hung the host on 0x0D; not retried).

#### 9.4.6.2 32 B vs. 128 B TLPs, same bitstream

`dma_test compare <size> 1000`, `burst_len` 4 (32 B TLPs, the v3 behaviour)
and 16 (128 B, the v4 default) alternating, 3 rounds; average of the round
averages, us (spread of the round averages in brackets). Throughput is size
/ time with write-back completion.

| Size | Dir | poll 32 B | poll 128 B | write-back 32 B | write-back 128 B | Speedup (wb) | GB/s (wb) 32 B -> 128 B |
|------|-----|-----------|------------|-----------------|------------------|--------------|-------------------------|
| 64 B | H2C | 2.20 | 1.52 | 2.06 | 1.42 | 1.45x | 0.031 -> 0.045 |
| 256 B | H2C | 5.92 | 2.42 | 5.59 | 2.15 | 2.61x | 0.046 -> 0.119 |
| 1 KB | H2C | 19.84 | 6.50 | 19.77 | 6.22 | 3.18x | 0.052 -> 0.165 |
| 4 KB | H2C | 74.76 | 22.49 | 76.94 (76.84-77.05) | 22.55 (22.46-22.60) | 3.41x | 0.053 -> 0.182 |
| 64 B | C2H | 0.85 | 0.82 | 0.87 | 0.84 | 1.03x | 0.074 -> 0.076 |
| 256 B | C2H | 1.36 | 1.40 | 1.02 | 0.90 | 1.14x | 0.250 -> 0.286 |
| 1 KB | C2H | 1.91 | 1.43 | 1.93 | 1.42 | 1.36x | 0.531 -> 0.723 |
| 4 KB | C2H | 5.61 | 3.87 | 5.62 (5.59-5.67) | 3.51 (3.51-3.51) | 1.60x | 0.729 -> 1.167 |

MSI-X completion (same runs): H2C 4 KB 80.45 -> 26.09 us, C2H 4 KB 9.11 ->
7.04 us; MSI-X adds 2-5 us as on v3 and is not repeated here.

- **H2C is round-trip bound.** With one read outstanding a 4 KB transfer is
  32 reads of 128 B instead of 128 of 32 B: 22.5 us / 32 = 0.70 us per
  128 B read vs. 76.9 / 128 = 0.60 us per 32 B read. A read costs about the
  same whatever its size, so the gain follows the TLP count (3.4x of the 4x
  possible). The sniffer puts one 128 B read round trip at about 0.66 us
  (512 B: last CplD 2624 ns after the start, 4 reads).
- **C2H** writes are posted, so the time is mostly the fixed start and
  completion cost (~0.8 us) plus the data on the link: 4 KB 3.51 us is
  1.17 GB/s. Small transfers gain nothing (one TLP either way).
- **No longer comparable with 0x1C tables:** on this day the host was
  faster (BAR read ~590 ns after the first sample vs. 755 ns on 0x1C; with
  32 B TLPs H2C 4 KB took 76.9 us vs. 87.7 us on 0x1C) with the same 32 B
  traffic. Hence the A/B on one bitstream; the governor is still
  `schedutil`.

#### 9.4.6.3 align64

Transfer starting 8 B past a 64 B boundary (`DMA_TEST_OFFSET=8`, 4088 B),
polled `dma_test h2c/c2h`, 100 runs each with `align64` off and on
alternating, one process per run, us (median, p10-p90):

| | align64 off | align64 on |
|---|---|---|
| H2C | 25.42 (23.53-26.37) | 25.71 (23.99-26.56) |
| C2H | 4.27 (3.93-4.87) | 4.17 (3.92-4.70) |

No measurable difference: the differences are well inside the spread.
With align64 the first TLP is 56 B and the transfer takes 33 TLPs instead
of 32. It stays off by default.

### 9.4.7 Design v5 (Build 0x21): 512 B TLPs, TX credit checks

DMA TLPs up to 512 B (the R-Tile and host MPS), multi-beat TX, TX credits
checked ([design notes](appendix/b-design-history.md#b2-512-b-tlps-and-tx-credits-v5-build-0x21)).
Timing: setup 0.000 ns (met, no margin), hold +0.012 ns. Measured
2026-12-18, tool pinned to one CPU of the endpoint's NUMA node, iommufd backend,
every transfer data-checked.

#### 9.4.7.1 Hardware checks

| Check | Result |
|-------|--------|
| n-1: `dump_debug test`, `dma_test regs`, polled h2c/c2h 8 B - 4 KB on iommufd and container, with 32 B (`burst_len` 4, v3) and 128 B (16, v4) TLPs | 80/80 PASS |
| n-1: MSI-X and write-back 64 B / 4 KB, 100 transfers each, 32 B and 128 B TLPs | PASS |
| Byte-exact: sizes 1 - 4000 B (11 sizes) x offsets 0, 1, 5, 7, 8, 60 x h2c/c2h x align64 off/on, with 128 B and 512 B TLPs | 528/528 PASS |
| 512 B TLPs: MSI-X and write-back 64 B / 512 B / 4 KB | PASS |
| TX credits granted by the root port (`dma_test credits`) | P: >= 63 headers (field saturates), 959 data credits (~15 KB); NP: >= 63 headers; CPL: infinite. No TLP sent before credit init |
| TLPs on the link (`dma_test irq_trace 512`) | C2H: one 512 B MWr. H2C: one 512 B MRd, completed by the root complex as 2 CplDs (last one 864 ns after the start; v4: 2624 ns for the same 512 B as 4 reads) |
| AER on endpoint and root port after all runs | none |

The root port grants finite P and NP credits, so the v5 credit check is
active on this host (CPL is infinite, as for most root complexes).

#### 9.4.7.2 32 B vs. 128 B vs. 512 B TLPs, same bitstream

`dma_test compare <size> 1000` with `burst_len` 4 / 16 / 64 alternating, 3
rounds; average of the round averages, us. Throughput = size / time with
write-back completion. Spread of the three round averages for 512 B in
brackets.

| Size | Dir | wb 32 B | wb 128 B | wb 512 B | 512 vs 128 B | MB/s 32 / 128 / 512 B |
|------|-----|---------|----------|----------|--------------|------------------------|
| 64 B | H2C | 2.35 | 1.75 | 1.62 (1.51-1.84) | 1.08x | 27 / 37 / 39 |
| 256 B | H2C | 6.25 | 2.45 | 1.83 (1.63-1.93) | 1.34x | 41 / 104 / 140 |
| 1 KB | H2C | 21.84 | 6.89 | 3.12 (2.84-3.27) | 2.21x | 47 / 149 / 329 |
| 4 KB | H2C | 84.74 | 24.78 | 9.78 (9.14-10.14) | **2.53x** | 48 / 165 / **419** |
| 64 B | C2H | 1.02 | 1.07 | 0.98 (0.91-1.11) | 1.09x | 63 / 60 / 65 |
| 256 B | C2H | 1.19 | 1.05 | 1.09 (0.96-1.15) | 0.97x | 215 / 243 / 236 |
| 1 KB | C2H | 2.12 | 1.59 | 1.54 (1.39-1.62) | 1.03x | 482 / 645 / 663 |
| 4 KB | C2H | 5.98 | 3.70 | 3.27 (3.12-3.35) | **1.13x** | 685 / 1107 / **1254** |

MSI-X completion, 4 KB, 32 / 128 / 512 B TLPs: H2C 88.39 / 28.38 / 13.36 us,
C2H 9.62 / 7.42 / 6.26 us.

- **H2C 4 KB: 8.7x faster than 32 B TLPs, 2.5x faster than 128 B.** With
  one read outstanding the time follows the number of reads: 128 reads of
  32 B (0.66 us each), 32 of 128 B (0.77 us), 8 of 512 B (1.22 us). A 512 B
  read costs more than a 128 B one (the data takes longer on the link and
  arrives in several CplDs), but only 1.6x for 4x the data.
- **C2H gains little** (4 KB 1.13x): writes are posted, and the time is
  mostly the fixed start and completion cost (~0.8 us) plus moving 4 KB
  through the 64-bit local AXI path (512 beats at 500 MHz = 1.0 us).
- Small transfers fit one TLP in every case and do not change.
- Absolute times differ from the v4 day by up to 10 % for the same 32 B
  traffic (H2C 4 KB 84.7 vs 76.9 us), so compare within a table, not across
  days.

### 9.4.8 Design v5, configurable DMA width (Builds 0x2F / 0x30 / 0x2E)

DMA datapath width as a parameter ([3.1.2.1](3-dma-engine/spec.md#3121-dw-datapath-width), [3.2.6](3-dma-engine/mas.md#326-datapath)), the same RTL
built at three widths: 0x2F 64-bit, 0x30 256-bit, 0x2E 512-bit, all
meeting timing at 500 MHz ([timing](appendix/a-build-history.md#a2-dma-datapath-width-builds-0x22-0x30)).
Measured 2026-12-19, tool pinned to one CPU of the endpoint's NUMA node, that CPU at the
`performance` governor (2.4 GHz) during the runs, iommufd backend, every
transfer data-checked; same method as the Design v5 table
(`dma_test compare <size> 1000`, `burst_len` 4 / 16 / 64, 3 rounds; rounds
agree within 1 %).

#### 9.4.8.1 Hardware checks (each build)

| Check | 0x2F (64) | 0x30 (256) | 0x2E (512) |
|-------|-----------|------------|------------|
| `dump_debug test`, `dma_test regs`, `dma_test credits` (P 63 / 959, NP 63, CPL infinite) | PASS | PASS | PASS |
| Polled h2c/c2h, sizes 1 B - 4 KB x offsets 0, 7, 8, 24, 56, 60 (all 8 lanes of a 64 B beat), 10 each | 98/98 | 98/98 | 98/98 |
| MSI-X and write-back, 8 B - 4 KB (multiples of 8 B), 100 each direction | 14/14 | 14/14 | 14/14 |
| Byte-exact sizes 1 - 4000 B x offsets 1, 3, 37 x 32 / 128 / 512 B TLPs x align64 off/on | 216/216 | 216/216 | 216/216 |
| AER after all runs | none | none | none |

The MSI-X and write-back modes of `dma_test` compare whole QWs, so they
take sizes in multiples of 8 B (at 65 B they report a mismatch on the
bytes after the transfer; the DMA writes only the 65th byte, as the polled
byte-exact test confirms).

0x2F against 0x2B (64-bit, buffers before banking): equal (H2C 4 KB
9.12 vs. 9.14 / 9.15 us in the 0x2B rounds at the higher CPU clock, C2H
3.13 vs. 3.13 us). Banking costs nothing at 64 bits.

#### 9.4.8.2 64-bit vs. 256-bit vs. 512-bit DMA datapath

Write-back completion, us (average of the round averages); throughput =
size / time at 512 B TLPs.

| Size | Dir | 64-bit 32 / 128 / 512 B TLPs | 256-bit | 512-bit | 512 B TLPs: MB/s 64 / 256 / 512-bit |
|------|-----|------------------------------|---------|---------|-------------------------------------|
| 64 B | H2C | 1.92 / 1.35 / 1.36 | 2.03 / 1.42 / 1.33 | 2.02 / 1.43 / 1.42 | 47 / 48 / 45 |
| 256 B | H2C | 5.54 / 2.10 / 1.53 | 5.39 / 1.97 / 1.39 | 5.76 / 2.11 / 1.50 | 167 / 184 / 171 |
| 1 KB | H2C | 19.95 / 6.24 / 2.83 | 19.40 / 5.69 / 2.24 | 19.41 / 5.64 / 2.22 | 362 / 457 / 461 |
| 4 KB | H2C | 77.66 / 22.76 / 9.12 | 75.33 / 20.46 / 6.81 | 75.38 / 20.31 / 6.70 | 449 / 601 / **611** (1.36x) |
| 64 B | C2H | 0.77 / 0.78 / 0.78 | 0.84 / 0.83 / 0.77 | 0.84 / 0.83 / 0.82 | 82 / 83 / 78 |
| 256 B | C2H | 1.03 / 0.90 / 0.91 | 0.95 / 0.79 / 0.82 | 1.04 / 0.87 / 0.88 | 281 / 312 / 291 |
| 1 KB | C2H | 2.09 / 1.44 / 1.38 | 1.72 / 1.06 / 0.97 | 1.72 / 1.01 / 0.93 | 742 / 1056 / 1101 |
| 4 KB | C2H | 6.32 / 3.66 / 3.13 | 4.79 / 2.12 / 1.56 | 4.80 / 1.86 / 1.31 | 1309 / 2626 / **3127** (2.39x) |

![DMA 4 KB throughput per design version](perf/dma4k.svg)

4 KB, 512 B TLPs, poll / MSI-X: H2C 9.12 / 12.07 (64) -> 6.84 / 10.23
(256) -> 6.79 / 10.08 us (512); C2H 3.12 / 6.59 -> 1.59 / 5.00 -> 1.43 /
4.73 us.

- **C2H 4 KB 2.39x** (3.13 -> 1.31 us, 3.1 GB/s). Each 512 B chunk is
  copied twice inside the FPGA (local RAM -> DMA buffer -> bridge), at Q
  QWs per cycle: 2 x 64 beats = 256 ns at 64 bits, 2 x 16 = 64 ns at 256,
  2 x 8 = 32 ns at 512. Over 8 chunks that predicts 1.54 us saved from 64
  to 256 bits (measured 1.57 us) and 0.26 us from 256 to 512 bits
  (measured 0.25 us). The 1.31 us left is the fixed start and completion
  cost plus the 8 MWr TLPs on the link.
- **H2C 4 KB 1.36x** (9.12 -> 6.70 us): the same copy saving, then each
  chunk waits for the host's completions (one read outstanding,
  ~0.8 us per 512 B chunk at 512 bits). 256 -> 512 bits gains only 2 %.
  The next step for H2C is more than one read outstanding, not width.
- Transfers up to 256 B are within 0.15 us at all widths: a 64 B or 256 B
  chunk is 1-4 beats at 256 / 512 bits, so the copy saving is a few ns and
  the extra chunk-setup cycles cancel it.
- 32 B TLPs (128 chunks per 4 KB) gain little from width: per-chunk setup
  and the host round trip dominate.

### 9.4.9 v1 vs v2 Comparison

| Metric | v1 (0x0D) | v2 (0x19) | Note |
|--------|-----------|-----------|------|
| BAR MMIO read | ~850-900 ns | ~722-755 ns | |
| FPGA bridge latency | 10 ns (5 cycles) | 12 ns (6 cycles) | +1 cycle, synchronous RAM read |
| AXI slave read | ~4 ns (2 cycles) | 6 ns (3 cycles) | +1 cycle, synchronous RAM read |
| AXI slave write | ~2 ns (1 cycle) | 2 ns (1 cycle) | |
| Host memory fetch | ~3-4 us | ~2.3 us first / ~0.63 us next | v1 did not separate first/next |
| DMA 1024 B / 4096 B | not measured | PASS / PASS | 0x17 (same R-Tile interface as v1): mismatch / host hang |
| Bytes per TLP | 8 | 32 | |

### 9.4.10 Throughput

Single-transfer DMA throughput for 32 B and 128 B TLPs is in
[Design v4](#946-design-v4-build-0x1d-variable-length-tlps-up-to-128-b):
H2C 4 KB 0.053 -> 0.182 GB/s, C2H 4 KB 0.73 -> 1.17 GB/s. 512 B TLPs in
[Design v5](#947-design-v5-build-0x21-512-b-tlps-tx-credit-checks): H2C 4 KB
419 MB/s, C2H 4 KB 1254 MB/s. Sustained rates to and from DDR4 (1 MB - 4
GB): [9.4.11](#9411-design-v6-ddr4-controller-build-0x3c) and, with host reads in
flight, [9.4.12](#9412-design-v7-host-reads-in-flight-builds-0x41-0x4d):
H2C 10062 MB/s, C2H 3153 MB/s at 16 MB (0x4D); with H2C streaming
([9.4.14](#9414-design-v8-h2c-streaming-builds-0x51-0x58)) H2C 14018 MB/s (0x57), with C2H
read-ahead ([9.4.15](#9415-design-v8-c2h-read-ahead-builds-0x59-0x5c)) C2H 11732 MB/s (0x5B), with
the RX and DDR4 read fixes ([9.4.16](#9416-design-v8-rx-in-every-tx-state-ddr4-reads-in-block-ram-builds-0x5d-0x60))
H2C 15760 / C2H 15937 MB/s (0x5F), with the bridge AW queue
([9.4.17](#9417-design-v8-c2h-at-the-ddr4-read-rate-builds-0x61-0x64)) C2H 19101 MB/s (0x63).

Still to do: bidirectional traffic (both engines at once), a wider RX
path (H2C beyond 16 GB/s).

### 9.4.11 Design v6: DDR4 controller (Build 0x3C)

512-bit DMA, 512 B TLPs, polled, 3 runs, NUMA-pinned (`numactl -N 1 -m
1`), afi_clk 334.1 MHz. The DMA paths use the DDR4 window (local bit 33).

| Path | 0x37 (bring-up sequencer) | 0x3C (controller) |
|------|---------------------------|-------------------|
| `ddr test` write / read + check, 1 MB - 8 GB | 753 / 565 MB/s | 19100 / 19150 MB/s (90 % of 21.3 GB/s) |
| C2H from DDR4, 1 MB / 16 MB | 512 MB/s | 3135 / 3152 MB/s |
| H2C to DDR4, 1 MB / 16 MB | 620 MB/s | 628 / 625 MB/s |

![DDR4 path: bring-up sequencer vs. controller](perf/ddr.svg)

Large transfers (0x3E, 2026-12-27, one round trip each, byte-exact with
sentinels, NUMA-pinned; the transfer limit is the 32-bit `length`, 4 GB -
1 byte):

| Size | Host / DDR offset | H2C | C2H | Result |
|------|-------------------|-----|-----|--------|
| 256 MB | 0 / 0 | 0.408 s, 658 MB/s | 0.086 s, 3139 MB/s | PASS |
| 1 GB | 0 / 0 | 1.636 s, 656 MB/s | 0.342 s, 3139 MB/s | PASS |
| 1 GB | 3 / 3 | 1.636 s, 656 MB/s | 0.342 s, 3139 MB/s | PASS |
| 4 GB - 1 | 0 / 0 | 6.553 s, 655 MB/s | 1.368 s, 3139 MB/s | PASS |
| 4 GB - 1 | 1 / `0x1_0000_0001` (ends at the top of the 8 GB) | 6.551 s, 656 MB/s | 1.368 s, 3139 MB/s | PASS |

The rates do not drop with size: H2C stays at the one-read-outstanding
limit, C2H at the local-RAM C2H rate. Link at 16 GT/s and no AER after
the runs; the 8 GB pattern test still passes.

- C2H from DDR4 now equals C2H from the local RAM (3127 MB/s for 4 KB on
  0x2E): the DDR4 is no longer the limit; the C2H path is (one 512 B MWr
  per chunk, chunk after chunk).
- H2C is unchanged: one 512 B host read outstanding, about 0.8 us each.
- The sequencer opened, accessed and closed a row per 64 B line (about 42
  afi cycles); the controller needs 1.11 / 1.13 afi cycles per line for
  the pattern test ([4.2](4-ddr4/mas.md)).

### 9.4.12 Design v7: host reads in flight (Builds 0x41-0x4D)

In-order read-ahead (`MAX_RD`, [3.1.2.3](3-dma-engine/spec.md#3123-max_rd-host-reads-in-flight)):
0x41 keeps one host read in flight (as before), 0x42 eight, 0x47 sixteen,
0x4D thirty-two. All 512-bit, 512 B TLPs (0x47 has the timing fixes of
0x43-0x46; 0x4D also the `rx_seg_fifo` fix of 0x4A-0x4C).
`dma_test <dev> ddr <size> <iters>` (host A -> DDR4 -> host B,
byte-exact, polled), NUMA-pinned (`numactl -N $NODE -m $NODE`), Gen4 x16,
2026-12-28.

| Size, iterations | H2C, 8 reads (0x42) | H2C, 16 reads (0x47) | H2C, 32 reads (0x4D) | C2H (0x4D) |
|------------------|---------------------|----------------------|----------------------|------------|
| 4 KB, 10 | 4.0 us, 1033 MB/s | 3.9 us, 1055 MB/s | 3.5 us, 1182 MB/s | 2.6 us, 1558 MB/s |
| 64 KB, 10 | 17.6 us, 3716 MB/s | 14.5 us, 4518 MB/s | 12.5 us, 5228 MB/s | 22.3 us, 2939 MB/s |
| 1 MB, 10 | 264 us, 3973 MB/s | 149 us, 7018 MB/s | 109 us, 9651 MB/s | 335 us, 3131 MB/s |
| 16 MB, 10 | 4.41 ms, 3801 MB/s | 2.40 ms, 6993 MB/s | 1.67 ms, 10062 MB/s | 5.32 ms, 3153 MB/s |
| 256 MB, 3 | 69.9 ms, 3840 MB/s | 41.9 ms, 6403 MB/s | 26.7 ms, 10049 MB/s | 85.2 ms, 3149 MB/s |
| 4 GB - 1, 1 | 1.029 s, 4173 MB/s | 0.592 s, 7257 MB/s | 0.425 s, 10105 MB/s | 1.368 s, 3139 MB/s |

One read in flight (0x41), 16 MB x 10: H2C 26.6 ms, 630 MB/s; C2H 5.32
ms, 3153 MB/s (as 0x3C / 0x3E). C2H is the same on all builds. 0x4D also
passes 4 GB - 1 at host offset 1 to the top of the 8 GB (10105 MB/s).

![H2C and C2H to DDR4, 16 MB: 1 to 64 host reads in flight, v7 and v8](perf/maxrd.svg)

- H2C grows with the reads in flight: 630 -> 3801 -> 6993 -> 10062 MB/s
  at 16 MB (1 / 8 / 16 / 32 reads), 16x in all. Up to 16 reads, bytes in
  flight / host read latency set the rate (16 x 512 B in about 1.2 us).
- At 32 reads the rate grows 1.44x, not 2x: the DMA engine has one chunk
  buffer (each chunk's local write follows its R beats), which is the
  next limit (9.7.2). The RX path now drains one segment per cycle (16
  GB/s); up to 0x4A it drained one every 2 cycles (8 GB/s), close to the
  16-read rate.
- 32 reads lost completions until 0x4D: the RX FIFO overflowed (appendix
  A.5, builds 0x49-0x4A). 0x4D: 50 / 50 runs of 16 KB - 16 MB pass,
  overflow flag 0.
- Checks on all builds: `dump_debug test`, `dma_test all` / `irq`,
  `credits` (CAPS 1 / 8 / 16 / 32), DDR4 `rw` / `sweep` / 8 GB pattern
  (19100 / 19150 MB/s), H2C byte offsets 1 / 3 / 5 / 7, no AER.

### 9.4.13 4 KB DMA per version, v5 - v8 (Builds 0x2E / 0x3E / 0x4D / 0x57)

Same method as 9.4.8.2 (local RAM, write-back completion, `dma_test
compare 4096 1000`, 3 rounds, rounds within 3 %), tool pinned to one CPU
of the endpoint's NUMA node at the `performance` governor, 512-bit, 512 B
TLPs. v6 / v7 measured 2026-12-28, v8 2026-12-29.

| Build | Version | H2C 4 KB | C2H 4 KB |
|-------|---------|----------|----------|
| 0x2E | v5 | 6.70 us, 611 MB/s | 1.31 us, 3127 MB/s |
| 0x3E | v6 (DDR4) | 6.71 us, 610 MB/s | 1.33 us, 3080 MB/s |
| 0x4D | v7 (32 reads in flight) | 1.94 us, 2111 MB/s | 1.32 us, 3103 MB/s |
| 0x57 | v8 (H2C streaming, 64 reads) | 1.91 us, 2148 MB/s | 1.33 us, 3087 MB/s |
| 0x5B | v8 (and C2H read-ahead) | 1.90 us, 2156 MB/s | 1.29 us, 3168 MB/s |
| 0x5F | v8 (and the RX and DDR4 read fixes) | 1.90 us, 2156 MB/s | 1.30 us, 3151 MB/s |
| 0x63 | v8 (and the bridge AW queue) | 1.91 us, 2148 MB/s | 1.31 us, 3127 MB/s |

- v6 does not change the local RAM path: equal to v5 within 2 %.
- v7: a 4 KB H2C is 8 reads of 512 B; they now overlap instead of waiting
  about 0.8 us each (3.5x). The rest is the fixed start and completion
  cost (about 1.3 us, the same as C2H) and the one-chunk-at-a-time engine.
- v8: 4 KB is 8 reads, all in flight on v7 already; streaming saves the
  chunk-buffer wait (2 %). The fixed cost dominates at this size.
- C2H is unchanged: it does not use host reads.
- Sustained rates (DDR4, 1 MB and more) are in 9.4.11 and 9.4.12.

### 9.4.14 Design v8: H2C streaming (Builds 0x51-0x58)

H2C streams R beats into local W beats (no chunk buffer, B counted,
[MAS 3.2.4.1](3-dma-engine/mas.md#3241-state-machines)); the bridge returns one R beat per
cycle. 0x58 has 32 host reads in flight, 0x57 64 (Extended Tag; same
RTL). Same method as 9.4.12 (`dma_test <dev> ddr <size> <iters>`,
polled, `numactl -N $NODE -m $NODE`, Gen4 x16), 2026-12-29.

| Size, iterations | H2C, 32 reads (0x58) | H2C, 64 reads (0x57) | C2H (0x57) |
|------------------|----------------------|----------------------|------------|
| 4 KB, 10 | 3.4 us, 1218 MB/s | 3.5 us, 1163 MB/s | 3.4 us, 1198 MB/s |
| 64 KB, 10 | 11.7 us, 5592 MB/s | 13.4 us, 4892 MB/s | 22.9 us, 2867 MB/s |
| 1 MB, 10 | 98.5 us, 10649 MB/s | 87.6 us, 11974 MB/s | 335 us, 3133 MB/s |
| 16 MB, 10 | 1.27 ms, 13210 MB/s | 1.20 ms, 14018 MB/s | 5.33 ms, 3150 MB/s |
| 256 MB, 3 | 19.9 ms, 13497 MB/s | 19.1 ms, 14062 MB/s | 85.5 ms, 3140 MB/s |
| 4 GB - 1, 1 | 0.318 s, 13497 MB/s | 0.305 s, 14100 MB/s | 1.368 s, 3139 MB/s |

4 KB per version (9.4.13 method, 0x57): H2C 1.91 us, 2148 MB/s; C2H 1.33
us, 3087 MB/s.

- 32 reads: 10062 -> 13210 MB/s at 16 MB over v7 (0x4D), 1.31x. Now the
  reads in flight set the rate: 32 x 512 B = 16 KB per host round trip of
  about 1.2 us is 13.6 GB/s. The first v8 build (0x51, before the timing
  fixes of 0x52-0x56) gave 11651 MB/s at 16 MB, 13501 MB/s at 4 GB - 1.
- 64 reads add only 4 % (14100 MB/s): the ceiling from reads in flight
  doubles to about 27 GB/s, so another limit is reached. Estimate (not
  yet measured with a counter): the bridge takes RX beats only in
  `TX_IDLE`; each 512 B MRd takes the TX machine out of `TX_IDLE` for about
  2 cycles, against 16 cycles of CplD data, so 16 / 18 x 16 GB/s = 14.2
  GB/s.
- Small transfers do not gain from 64 reads (64 KB is 128 reads; the
  start and completion cost dominates).
- C2H is unchanged (3.15 GB/s): its engine still takes one chunk at a
  time (9.6).
- Checks on both builds: `dump_debug test`, `dma_test all` / `irq` /
  `credits` (CAPS 32 / 64), DDR4 `rw` / `sweep` / 8 GB pattern (19100 /
  19150 MB/s), H2C and C2H byte offsets 1 / 3 / 5 / 7, `ddr` 16 KB - 16 MB
  5 / 5 each, 4 GB - 1 also at offset 1 to the top of the 8 GB, RX FIFO
  overflow 0, no AER.

### 9.4.15 Design v8: C2H read-ahead (Builds 0x59-0x5C)

C2H reads the local side ahead and streams
([MAS 3.2.5](3-dma-engine/mas.md#325-c2h-engine)): local reads for up to
4 chunks in flight, R beats straight into host W beats; `ddr_axi` takes
the next read burst while the previous one's data still leaves (up to 4
waiting, 16 lines in flight); the bridge fills the next MWr while it sends
one. 0x5C has 32 host reads in flight, 0x5B 64 (same RTL). Same method as
9.4.12, 2026-12-29.

| Size, iterations | C2H, 0x5C | C2H, 0x5B | H2C, 0x5B |
|------------------|-----------|-----------|-----------|
| 4 KB, 10 | 3.0 us, 1385 MB/s | 3.0 us, 1385 MB/s | 3.6 us, 1141 MB/s |
| 64 KB, 10 | 9.3 us, 7027 MB/s | 9.8 us, 6675 MB/s | 13.6 us, 4818 MB/s |
| 1 MB, 10 | 96.2 us, 10902 MB/s | 93.9 us, 11163 MB/s | 86.3 us, 12149 MB/s |
| 16 MB, 10 | 1.43 ms, 11748 MB/s | 1.43 ms, 11732 MB/s | 1.19 ms, 14061 MB/s |
| 256 MB, 3 | 22.8 ms, 11770 MB/s | 22.8 ms, 11758 MB/s | 19.1 ms, 14057 MB/s |
| 4 GB - 1, 1 | 0.365 s, 11772 MB/s | 0.365 s, 11759 MB/s | 0.305 s, 14099 MB/s |

4 KB per version (9.4.13 method, 0x5B): H2C 1.90 us, 2156 MB/s; C2H 1.29
us, 3168 MB/s.

- C2H to the host from DDR4: 3150 -> 11732 MB/s at 16 MB (3.7x); 64 KB
  2867 -> 6675-7027 MB/s. H2C is unchanged (14061 MB/s with 64 reads,
  13322 with 32).
- 11.7 GB/s is 21.8 core cycles per 512 B; simulation gives 14.8 (test
  35, shorter DDR4 model latency). Estimate (not yet measured with a
  counter): 16 lines in flight (1 KB) over a DDR4 round trip of about 88
  ns seen from the core side; 32 lines gave 13.8 cycles in simulation but
  failed timing as registers (0x59), so the next step is a block RAM
  response FIFO.
- 4 KB C2H changes little (3087 -> 3168 MB/s): 8 chunks, the fixed start
  and completion cost dominates.
- Builds: 0x59 / 0x5A (32-line response FIFO) failed timing, 0x5B / 0x5C
  met (appendix A).
- Checks on both builds: `dump_debug test`, `dma_test all` / `irq` /
  `credits` (CAPS 32 / 64), DDR4 `rw` / `sweep` / 8 GB pattern (19100 /
  19150 MB/s), H2C and C2H byte offsets 1 / 3 / 5 / 7, `ddr` 16 KB - 16 MB
  5 / 5 each, 4 GB - 1 also at offset 1 to the top of the 8 GB, RX FIFO
  overflow 0, no AER.

### 9.4.16 Design v8: RX in every TX state, DDR4 reads in block RAM (Builds 0x5D-0x60)

Two changes, each against one limit of 9.4.14 / 9.4.15:

- **C2H:** the `ddr_axi` read response FIFO is a block RAM, 32 lines in
  flight instead of 16 ([MAS 4.2.4](4-ddr4/mas.md#424-ddr_axi)); 0x5D has
  only this change.
- **H2C:** the bridge takes CplD and data beats in every TX state; only
  requests wait for `TX_IDLE` ([MAS 2.2.2.2](2-pcie-bridge/mas.md#2222-decode)).
  With it the R queue has 3 entries (timing, 0x5E).

0x5F has 64 host reads in flight, 0x60 32 (same RTL). Same method as
9.4.12, 2026-12-29 (0x5D measured while another build ran on the host;
sizes of 64 KB and less are not used from it).

| Size, iterations | H2C, 0x60 | C2H, 0x60 | H2C, 0x5F | C2H, 0x5F |
|------------------|-----------|-----------|-----------|-----------|
| 4 KB, 10 | 4.6 us, 899 MB/s | 4.5 us, 917 MB/s | 3.7 us, 1122 MB/s | 3.0 us, 1353 MB/s |
| 64 KB, 10 | 14.3 us, 4583 MB/s | 10.3 us, 6387 MB/s | 13.4 us, 4886 MB/s | 10.1 us, 6518 MB/s |
| 1 MB, 10 | 103 us, 10162 MB/s | 91.3 us, 11487 MB/s | 85.6 us, 12251 MB/s | 89.0 us, 11775 MB/s |
| 16 MB, 10 | 1.24 ms, 13491 MB/s | 1.14 ms, 14716 MB/s | 1.06 ms, 15760 MB/s | 1.05 ms, 15937 MB/s |
| 256 MB, 3 | 18.5 ms, 14542 MB/s | 16.4 ms, 16340 MB/s | 17.1 ms, 15687 MB/s | 16.4 ms, 16368 MB/s |
| 4 GB - 1, 1 | 0.295 s, 14553 MB/s | 0.263 s, 16343 MB/s | 0.269 s, 15941 MB/s | 0.262 s, 16376 MB/s |

0x5D (block RAM FIFO only, 64 reads), 16 MB x 10: C2H 16340 MB/s, H2C
14063 MB/s. 4 KB per version (9.4.13 method, 0x5F): H2C 1.90 us, 2156
MB/s; C2H 1.30 us, 3151 MB/s.

- C2H: 11732 -> 16340 MB/s at 16 MB with 32 lines in flight (0x5D), 16376
  MB/s at 4 GB - 1 on 0x5F. 5.2x v7.
- H2C with 64 reads: 14061 -> 15760 MB/s at 16 MB, 15941 MB/s at 4 GB - 1,
  99.6 % of the 16 GB/s the RX path takes (one 256-bit segment per
  cycle). The CplD stream no longer stops while TX sends an MRd. With 32
  reads (0x60) H2C stays at about 14.5 GB/s: the reads in flight are the
  limit there (9.4.14).
- The 16 MB x 10 runs vary by up to 10 % between runs (0x60 C2H 14716 at
  16 MB, 16340 at 256 MB); the longer transfers are steadier.
- Checks on 0x5D, 0x5F and 0x60: `dump_debug test`, `dma_test all` /
  `irq` / `credits`, DDR4 `rw` / `sweep` / 8 GB pattern (19100 / 19150
  MB/s), H2C and C2H byte offsets 1 / 3 / 5 / 7, `ddr` 16 KB - 16 MB 5 / 5
  each, 4 GB - 1 also at offset 1 to the top of the 8 GB, RX FIFO overflow
  0, no AER.

### 9.4.17 Design v8: C2H at the DDR4 read rate (Builds 0x61-0x64)

The DMA performance counters ([MAS 3.2.2.5](3-dma-engine/mas.md#3225-performance-counters))
found the C2H limit of 0x5F: in simulation the engine's host AW waited 76
% of the transfer, because the bridge took the next AW only after the
previous write had moved to its TX buffer. The fix is a 2-entry AW queue
in the bridge ([MAS 2.2.5](2-pcie-bridge/mas.md#225-host-write-path-mwr)); the C2H engine also reads 8
chunks ahead (`LRD`) and `ddr_axi` keeps 8 bursts pending (`RPD`). 0x63
has 64 host reads in flight, 0x64 32 (same RTL; 0x62 had the same
function without two timing fixes). Same method as 9.4.12, 2026-12-29.

| Size, iterations | H2C, 0x64 | C2H, 0x64 | H2C, 0x63 | C2H, 0x63 |
|------------------|-----------|-----------|-----------|-----------|
| 4 KB, 10 | 3.7 us, 1093 MB/s | 3.3 us, 1235 MB/s | 3.9 us, 1056 MB/s | 3.6 us, 1123 MB/s |
| 64 KB, 10 | 13.4 us, 4890 MB/s | 9.4 us, 6939 MB/s | 12.5 us, 5243 MB/s | 9.3 us, 7072 MB/s |
| 1 MB, 10 | 99.7 us, 10514 MB/s | 88.3 us, 11880 MB/s | 85.4 us, 12282 MB/s | 87.9 us, 11925 MB/s |
| 16 MB, 10 | 1.22 ms, 13763 MB/s | 1.01 ms, 16581 MB/s | 1.07 ms, 15746 MB/s | 0.92 ms, 18310 MB/s |
| 256 MB, 3 | 21.5 ms, 12458 MB/s | 14.1 ms, 19090 MB/s | 17.1 ms, 15663 MB/s | 14.1 ms, 19093 MB/s |
| 4 GB - 1, 1 | 0.295 s, 14558 MB/s | 0.225 s, 19104 MB/s | 0.269 s, 15939 MB/s | 0.225 s, 19101 MB/s |

Perf counters on 0x63, 256 MB (`DMA_TEST_PERF=1`), share of the busy
cycles:

| Direction | Cycles per 512 B | Source wait | Source held | Dest. W stall | Dest. AW stall | Reads at limit | DDR4 port out of lines |
|-----------|------------------|-------------|-------------|---------------|----------------|----------------|------------------------|
| H2C | 16.0 | 39.4 % | 10.6 % | 13.1 % | 81.3 % | 75.0 % | 0 |
| C2H | 13.4 | 40.0 % | 0.1 % | 7.5 % | 7.7 % | 0 | 32.7 % |

- C2H: 16376 -> 19101 MB/s at 4 GB - 1 (0x5F -> 0x63), the DDR4 channel's
  read rate (the 8 GB pattern test reads at 19150 MB/s). 13.4 cycles per
  512 B; the engine waits for DDR4 data and the DDR4 port for line
  credits. 6.1x v7.
- H2C: unchanged, 16.0 cycles per 512 B = one 32 B RX segment per cycle.
  The local AW stall (81 %) is the planner raising each chunk's AW early;
  the local W side is not the limit.
- C2H no longer depends on the host reads in flight: 0x64 (32 reads)
  gives the same 19104 MB/s.
- Checks on 0x62, 0x63 and 0x64: as 9.4.16, all pass, no AER.

### 9.4.18 Gen5 host (Build 0x66)

The same build on a Gen5 x16 host (Xeon 6, root port with 10-Bit Tag
Requester, PCIe errors firmware-first). Every design up to 0x63 hung
that host during the first BAR accesses: our BAR completions returned
only 8 tag bits (8.6.3). 0x65 / 0x66 fix that. Same method as 9.4.12,
endpoint NUMA node, 2026-12-31.

| Size, iterations | H2C, Gen5 | C2H, Gen5 | H2C, Gen4 (0x66) | C2H, Gen4 (0x66) |
|------------------|-----------|-----------|------------------|------------------|
| 4 KB, 10 | 3.2 us, 1300 MB/s | 2.3 us, 1745 MB/s | 3.6 us, 1127 MB/s | 3.1 us, 1332 MB/s |
| 64 KB, 10 | 11.1 us, 5917 MB/s | 9.9 us, 6641 MB/s | 12.7 us, 5154 MB/s | 9.6 us, 6833 MB/s |
| 1 MB, 10 | 106 us, 9860 MB/s | 97.9 us, 10714 MB/s | 85.1 us, 12317 MB/s | 88.0 us, 11915 MB/s |
| 16 MB, 10 | 1.05 ms, 15921 MB/s | 0.88 ms, 19064 MB/s | 1.06 ms, 15773 MB/s | 0.91 ms, 18375 MB/s |
| 256 MB, 3 | 16.8 ms, 15954 MB/s | 14.1 ms, 19103 MB/s | 17.1 ms, 15679 MB/s | 14.1 ms, 19091 MB/s |
| 4 GB - 1, 1 | 0.269 s, 15957 MB/s | 0.225 s, 19105 MB/s | 0.269 s, 15941 MB/s | 0.225 s, 19103 MB/s |

- The link speed does not change the large transfers: both stay at the
  design's limits, H2C the RX path (16.0 cycles per 512 B on both hosts),
  C2H the DDR4 read rate (13.4 cycles). The perf counters read the same.
- Smaller transfers vary between the hosts by up to 20 % either way
  (host latency, one run of 10).
- All checks pass, no AER, no kernel errors (log kept over a second
  connection during the runs).

## 9.5 Simulation Benchmarks

Verilator, 500 MHz, from `tb/run_tests.sh bench` (`test_benchmark.cpp`):
idealised testbench, no host or link latency.

| Metric | v1 (0x0D) | v2 (0x19) | v3 (0x1A/0x1B) | v4 (0x1D) |
|--------|-----------|-----------|----------------|-----------|
| Read latency | 10 ns (5 cycles) | 12 ns (6 cycles) | 12 ns (6 cycles) | 12 ns (6 cycles) |
| Write latency | 24 ns (12 cycles) | 26 ns (13 cycles) | 26 ns (13 cycles) | 26 ns (13 cycles) |
| Read bandwidth | ~0.67 GB/s | ~0.57 GB/s | ~0.57 GB/s | ~0.57 GB/s |
| Write bandwidth | ~1.11 GB/s | ~0.88 GB/s | ~0.88 GB/s | ~0.88 GB/s |

v2 adds one cycle of read latency (synchronous M20K RAM read). These
benchmarks exercise BAR accesses of 8 B, which v4 does not change.

## 9.6 Efficiency Analysis

**TLP efficiency with 32-byte payloads (up to v3):**
```
TLP overhead: ~20 bytes (header + DLLP + framing)
Payload: 32 bytes
Efficiency: 32 / (32 + 20) = 61.5%
```

**Bottlenecks (v4):**
1. Single outstanding transaction (waiting for each completion): H2C 4 KB
   is 32 round trips of ~0.7 us
2. Payload size: 512 B since v5, the R-Tile and host maximum
3. 64-bit AXI vs 512-bit AVST native interface (4 GB/s at 500 MHz)

**Bottlenecks (v7, build 0x4D):** Gen4 x16 is 31.5 GB/s per direction; with
512 B TLPs (about 5 % header overhead) about 25-28 GB/s at the link.

| Limit | Ceiling | Where |
|-------|---------|-------|
| H2C engine: one chunk at a time (R beats into the buffer, then the local write burst, then B) | ~10.5 GB/s (about 25 cycles per 512 B); measured 10.06 | MAS 3.2.4 |
| C2H engine: local read of a chunk, then its MWr, then the next chunk; one MWr buffered in the bridge | ~3.2 GB/s (about 82 cycles per 512 B from DDR4); measured 3.15 | MAS 3.2.5, 2.2.5 |
| RX path: one 256-bit segment per cycle out of `rx_seg_fifo` into the bridge | 16 GB/s | MAS 2.2.2.1 |
| Host reads in flight: 32 (5-bit tags, Extended Tag needed for more) x 512 B / ~1.2 us | ~13 GB/s | spec 2.1.5.1 |
| DDR4 channel 0 | 19.1 GB/s measured (21.3 GB/s peak) | 4.1 |

**Bottlenecks (v8, builds 0x57 / 0x58, C2H from 0x5B):** the chunk
buffers are gone (streaming); the table above still holds for DDR4. The
RX-in-`TX_IDLE` and 16-line limits were removed in 0x5F (next table).

| Limit | Ceiling | Where |
|-------|---------|-------|
| Host reads in flight: 32 x 512 B / ~1.2 us | ~13.6 GB/s; measured 13.5 (0x58) | spec 2.1.5.1 |
| RX path: beats taken only in `TX_IDLE`; each MRd sent blocks about 2 of every 18 cycles | ~14.2 GB/s (estimate); measured 14.1 with 64 reads (0x57) | MAS 2.2.6 |
| RX path: one 256-bit segment per cycle | 16 GB/s | MAS 2.2.2.1 |
| C2H (0x5B): `ddr_axi` 16 lines (1 KB) in flight over the DDR4 round trip | ~11.7 GB/s (estimate: ~88 ns round trip); measured 11.7 | MAS 4.2.4 |
| C2H: bridge takes the next AW about 6 cycles after a write's last W beat (8 + 6 cycles per 512 B at 512 bits) | ~18 GB/s | MAS 2.2.5 |

**Bottlenecks (v8, build 0x5F; C2H line updated for 0x63):**

| Limit | Ceiling | Where |
|-------|---------|-------|
| H2C: RX path, one 256-bit segment per cycle out of `rx_seg_fifo` | 16 GB/s; measured 15.9 | MAS 2.2.2.1 |
| H2C with 32 reads: reads in flight x 512 B / ~1.2 us | ~14 GB/s; measured 14.5 (0x60) | spec 2.1.5.1 |
| C2H up to 0x61: the bridge's MWr intake, the next AW taken only after the previous write was copied out (about 14 cycles per 512 B); found with the DMA perf counters (MAS 3.2.2.5), removed with the AW queue (0x62) | ~18 GB/s; measured 16.4 | MAS 2.2.5 |
| C2H from 0x62: DDR4 channel 0 reads | 19.1 GB/s; measured 19.1 | 4.1 |
| DDR4 channel 0 | 19.1 GB/s measured | 4.1 |

## 9.7 Optimization Roadmap

### 9.7.1 Phase 1: Larger Payloads (Easy)
Increase Max Payload Size from 32B to 128B or 256B. **128 B done in v4, 512 B in v5** (H2C 4 KB 2.5x over 128 B)
(H2C 4 KB 3.4x, C2H 4 KB 1.6x faster; the link-efficiency column below
matters less than the round-trip count while one read is outstanding).

| Payload | Beats | Efficiency | Expected Gain |
|---------|-------|------------|---------------|
| 32B | 4 | 61.5% | Baseline |
| 64B | 8 | 76.2% | ~1.2x |
| 128B | 16 | 86.5% | ~1.4x |
| 256B | 32 | 92.7% | ~1.5x |

### 9.7.2 Phase 2: Multiple Outstanding (Medium)
Issue multiple MRd requests before waiting for completions. **In-order
version done** (`MAX_RD`, builds 0x41 / 0x42 / 0x47 / 0x4D, 9.4.12): 32
reads in flight lift H2C to DDR4 from 630 to 10062 MB/s (16 MB). The
engine pipelining that followed (streaming, C2H read-ahead) is 9.7.5;
out-of-order return with AXI IDs adds little on top.

**Expected gain:** 2-4x throughput by hiding memory latency (measured:
16x with 32 reads)

### 9.7.3 Phase 3: Wider Datapath (Hard)
Use native 512-bit AVST interface instead of 64-bit AXI. **Done in v5**
(configurable `DMA_DATA_W`, 512 bits at 500 MHz, [3.1.2.1](3-dma-engine/spec.md#3121-dw-datapath-width)).

**Expected gain:** Up to 8x by matching R-Tile native width

### 9.7.4 Phase 4: Scatter-Gather DMA (Medium)
Descriptor-based transfers for zero-copy I/O.

### 9.7.5 Phase 5: Engine Pipelining (v8)
H2C streaming writes: each R beat goes out as a W beat (one register for
a lane shift between host and local side), the local AW is sent when the
chunk is planned, and the next chunk starts without waiting for B (B
counted). **Done** (0x57 / 0x58, 9.4.14): H2C to DDR4 13210 / 14018 MB/s
at 16 MB with 32 / 64 reads (v7: 10062). Next, in this order:

1. RX beats taken while TX sends (CplD handling does not need the TX
   machine): H2C up to the 16 GB/s RX path. **Done** (0x5F, 9.4.16): H2C
   15760 MB/s at 16 MB, 15941 at 4 GB - 1. Beyond 16 GB/s the RX path
   needs more than one segment per cycle.
2. C2H: local reads ahead, more than one MWr buffered in the bridge.
   **Done** (0x5B / 0x5C, 9.4.15): C2H 3150 -> 11732 MB/s; with the block
   RAM response FIFO in `ddr_axi` (0x5D, 9.4.16) 16340 MB/s; with the
   bridge AW queue (0x63, 9.4.17) 19101 MB/s, the DDR4 read rate. More
   needs the second DDR4 channel (comp1, not connected on this board) or
   C2H from host-side sources.

## 9.8 Timing Analysis History

Moved to [A. Build History](appendix/a-build-history.md): every build
with its setup slack and the fix that followed.

## 9.9 Test Commands

```bash
# NODE: the endpoint's NUMA node, CPU: one CPU of that node
NODE=$(cat /sys/bus/pci/devices/$PCIE_EP/numa_node)
CPU=$(cut -d- -f1 /sys/devices/system/node/node$NODE/cpulist | cut -d, -f1)

# Latency test (BAR read wall clock + FPGA-internal MRd->CplD)
sudo ./dump_debug $PCIE_EP latency

# Host memory fetch latency as seen by the FPGA (prints the first MRd->CplD pair)
sudo ./dma_test $PCIE_EP latency

# Repeated DMA timing
for i in $(seq 10); do sudo ./dma_test $PCIE_EP h2c 64 | tail -1; done

# DMA transfer test
sudo ./dma_test $PCIE_EP h2c 256
sudo ./dma_test $PCIE_EP c2h 256

# NUMA-aware runs (FPGA on node 1): pin the tool and its memory
numactl --physcpubind=$CPU --membind=$NODE sudo ./dma_test $PCIE_EP compare 4096 2000
DMA_TEST_FLUSH=1 numactl --physcpubind=$CPU --membind=$NODE sudo -E ./dma_test $PCIE_EP h2c_wb 4096 2000

# DMA completed by MSI-X (v3), 100 runs, host wall clock
sudo ./dma_test $PCIE_EP irq 4096 100

# v4: 32 B TLPs (v3 behaviour) vs. 128 B, byte-exact sizes and offsets
DMA_TEST_BURST_LEN=4 sudo -E numactl --physcpubind=$CPU --membind=$NODE ./dma_test $PCIE_EP compare 4096 1000
DMA_TEST_OFFSET=5 sudo -E ./dma_test $PCIE_EP c2h 13
DMA_TEST_ALIGN64=1 DMA_TEST_OFFSET=8 sudo -E ./dma_test $PCIE_EP h2c 4088

# FPGA time vs. time outside the FPGA for one MSI-X transfer (<= 512 B)
sudo ./dma_test $PCIE_EP irq_trace 256

# Capture sniffer traces
sudo ./dump_debug $PCIE_EP start
sudo ./dma_test $PCIE_EP c2h 64
sudo ./dump_debug $PCIE_EP dma 20

# v6 / v7: sustained DMA to / from DDR4 (host -> DDR4 -> host, byte-exact)
sudo numactl -N $NODE -m $NODE ./dma_test $PCIE_EP ddr 16777216 10
DMA_TEST_OFFSET=1 DMA_TEST_DDR=0x100000000 sudo -E numactl -N $NODE -m $NODE ./dma_test $PCIE_EP ddr 4294967295 1

# v8: perf counters per transfer (where the engine waits, 9.4.17)
DMA_TEST_PERF=1 sudo -E numactl -N $NODE -m $NODE ./dma_test $PCIE_EP ddr 268435456 2

# v7: host reads in flight of the loaded build (CAPS), read path state
sudo ./dma_test $PCIE_EP credits
sudo ./dma_test $PCIE_EP rddbg
```
