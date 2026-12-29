//=============================================================================
// PCIe Bandwidth Test Tool
// Measures DMA throughput between host memory and the FPGA's local RAM, the
// BAR MMIO rate, and checks data. Runs on hardware and against sim_server
// (all host-memory access through pcie::DmaBuffer).
//
// History: disabled after an early build where rapid BAR accesses hung the
// link (before the lossless RX segment FIFO, 0x18, and the RX credit init
// fix, 0x19). Re-enabled once co-sim and hardware runs pass.
//=============================================================================
#include "bar0_regs.h" // generated: regs/gen_regs.py
#include "pcie_device.h"
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <string>

// DMA registers
#define DMA_CTRL BAR0_DMA_CTRL // [0]=start, [1]=dir (0=H2C, 1=C2H), [2]=irq_en
#define DMA_STATUS BAR0_DMA_STATUS         // [0]=busy, [1]=done (read clears)
#define DMA_HOST_ADDR BAR0_DMA_HOST_ADDR   // 64-bit host address
#define DMA_LOCAL_ADDR BAR0_DMA_LOCAL_ADDR // local address (RAM below 4 KB)
#define DMA_LENGTH BAR0_DMA_LENGTH         // Transfer length in bytes

// Memory map
#define RAM_BASE BAR0_RAM_BASE
#define RAM_SIZE 4096

static const uint64_t IOVA = 0x100000000ULL;

//=============================================================================
// Wait for DMA to complete, return polls needed (-1: timeout)
//=============================================================================
static int wait_dma_done(pcie::Bar &bar, int max_polls = 1000000) {
  for (int polls = 0; polls < max_polls; polls++)
    if (bar.read64(DMA_STATUS) & 2)
      return polls;
  return -1;
}

//=============================================================================
// Run one DMA transfer, return its time in us (-1: timeout)
//=============================================================================
static double run_dma_transfer(pcie::Bar &bar, uint64_t host_addr,
                               uint32_t local_addr, uint32_t length, bool h2c) {
  bar.read64(DMA_STATUS); // clear an old done
  bar.write64(DMA_HOST_ADDR, host_addr);
  bar.write64(DMA_LOCAL_ADDR, local_addr);
  bar.write64(DMA_LENGTH, length);

  auto start = std::chrono::high_resolution_clock::now();
  bar.write64(DMA_CTRL, 1 | (h2c ? 0 : 2));
  int result = wait_dma_done(bar);
  auto end = std::chrono::high_resolution_clock::now();

  if (result < 0) {
    printf("  DMA timeout!\n");
    return -1.0;
  }
  std::chrono::duration<double, std::micro> elapsed = end - start;
  return elapsed.count();
}

//=============================================================================
// Bandwidth test: multiple iterations, report statistics
//=============================================================================
static bool bandwidth_test(pcie::Bar &bar, pcie::DmaBuffer &buf, uint32_t size,
                           int iterations, bool h2c) {
  printf("\n=== %s Bandwidth Test ===\n",
         h2c ? "H2C (Host -> FPGA)" : "C2H (FPGA -> Host)");
  printf("Transfer size: %u bytes, Iterations: %d\n\n", size, iterations);

  if (h2c)
    buf.fill(0xABABABABABABABABULL);
  else
    for (uint32_t i = 0; i < size; i += 8)
      bar.write64(RAM_BASE + i, 0xDEADBEEF00000000ULL | i);

  double total = 0, tmin = 1e9, tmax = 0;
  for (int i = 0; i < iterations; i++) {
    double t = run_dma_transfer(bar, buf.iova(), RAM_BASE, size, h2c);
    if (t < 0) {
      printf("Transfer %d failed!\n", i);
      return false;
    }
    total += t;
    tmin = t < tmin ? t : tmin;
    tmax = t > tmax ? t : tmax;
    if (iterations <= 10)
      printf("  [%d] Time: %.2f us, BW: %.2f MB/s\n", i, t, size / t);
  }

  double avg = total / iterations;
  printf("\nResults (host wall clock, start write to done seen):\n");
  printf("  Avg time:  %.2f us\n", avg);
  printf("  Min time:  %.2f us (best)\n", tmin);
  printf("  Max time:  %.2f us (worst)\n", tmax);
  printf("  Avg BW:    %.2f MB/s\n", size / avg);
  printf("  Peak BW:   %.2f MB/s\n", size / tmin);
  printf("  Min BW:    %.2f MB/s\n", size / tmax);
  printf("\n  (Link: PCIe Gen4 x16, ~31.5 GB/s per direction; one transfer "
         "of at most 4 KB is dominated by fixed costs)\n");
  return true;
}

//=============================================================================
// Latency test: 8-byte H2C transfers
//=============================================================================
static bool latency_test(pcie::Bar &bar, pcie::DmaBuffer &buf, int iterations) {
  printf("\n=== Latency Test (8-byte transfers) ===\n");
  printf("Iterations: %d\n\n", iterations);
  double total = 0, tmin = 1e9, tmax = 0;
  for (int i = 0; i < iterations; i++) {
    double t = run_dma_transfer(bar, buf.iova(), RAM_BASE, 8, true);
    if (t < 0)
      return false;
    total += t;
    tmin = t < tmin ? t : tmin;
    tmax = t > tmax ? t : tmax;
  }
  printf("Results:\n");
  printf("  Avg latency:  %.2f us\n", total / iterations);
  printf("  Min latency:  %.2f us\n", tmin);
  printf("  Max latency:  %.2f us\n", tmax);
  return true;
}

//=============================================================================
// BAR access test (MMIO, not DMA): back-to-back writes, then reads, then the
// data written is read back (the case that once hung the link)
//=============================================================================
static bool bar_bandwidth_test(pcie::Bar &bar, int iterations) {
  printf("\n=== BAR Access Bandwidth Test (MMIO) ===\n");
  printf("Iterations: %d\n\n", iterations);

  auto start = std::chrono::high_resolution_clock::now();
  for (int i = 0; i < iterations; i++)
    bar.write64(RAM_BASE + 8 * (i % 512), 0xCAFE000000000000ULL | i);
  auto end = std::chrono::high_resolution_clock::now();
  std::chrono::duration<double, std::micro> wt = end - start;

  start = std::chrono::high_resolution_clock::now();
  volatile uint64_t val = 0;
  for (int i = 0; i < iterations; i++)
    val = bar.read64(RAM_BASE + 8 * (i % 512));
  (void)val;
  end = std::chrono::high_resolution_clock::now();
  std::chrono::duration<double, std::micro> rt = end - start;

  // The last write to each QW must be what reads back
  int bad = 0, n = iterations < 512 ? iterations : 512;
  for (int q = 0; q < n; q++) {
    int last = q + ((iterations - 1 - q) / 512) * 512;
    uint64_t exp = 0xCAFE000000000000ULL | (uint64_t)last;
    if (bar.read64(RAM_BASE + 8 * q) != exp)
      bad++;
  }

  printf("Write (posted):\n");
  printf("  Total time: %.2f us for %d writes\n", wt.count(), iterations);
  printf("  Per write:  %.3f us\n", wt.count() / iterations);
  printf("  Throughput: %.2f M writes/s\n", iterations / wt.count());
  printf("\nRead (non-posted):\n");
  printf("  Total time: %.2f us for %d reads\n", rt.count(), iterations);
  printf("  Per read:   %.3f us\n", rt.count() / iterations);
  printf("  Throughput: %.2f M reads/s\n", iterations / rt.count());
  printf("\nRead-back of the last written values: %d / %d wrong\n", bad, n);
  return bad == 0;
}

//=============================================================================
// Verify data integrity (both directions)
//=============================================================================
static bool verify_transfer(pcie::Bar &bar, pcie::DmaBuffer &buf, uint32_t size,
                            bool h2c) {
  auto pat = [](uint32_t i) {
    uint64_t v = 0;
    for (int j = 0; j < 8; j++)
      v |= (uint64_t)((i + j) & 0xFF) << (8 * j);
    return v;
  };
  uint32_t qws = (size + 7) / 8;
  if (h2c) {
    for (uint32_t q = 0; q < qws; q++)
      buf.write64(8 * q, pat(8 * q));
    if (run_dma_transfer(bar, buf.iova(), RAM_BASE, qws * 8, true) < 0)
      return false;
    for (uint32_t q = 0; q < qws; q++) {
      uint64_t got = bar.read64(RAM_BASE + 8 * q);
      if (got != pat(8 * q)) {
        printf("  Mismatch at 0x%04x: expected 0x%016lx, got 0x%016lx\n", 8 * q,
               pat(8 * q), got);
        return false;
      }
    }
  } else {
    for (uint32_t q = 0; q < qws; q++)
      bar.write64(RAM_BASE + 8 * q, pat(8 * q));
    buf.fill(0);
    if (run_dma_transfer(bar, buf.iova(), RAM_BASE, qws * 8, false) < 0)
      return false;
    for (uint32_t q = 0; q < qws; q++) {
      uint64_t got = buf.read64(8 * q);
      if (got != pat(8 * q)) {
        printf("  Mismatch at 0x%04x: expected 0x%016lx, got 0x%016lx\n", 8 * q,
               pat(8 * q), got);
        return false;
      }
    }
  }
  return true;
}

//=============================================================================
// Usage
//=============================================================================
static void usage(const char *prog) {
  printf("Usage: %s <pcie_device|sim> [command] [options]\n\n", prog);
  printf("Commands:\n");
  printf("  all                 Run all tests (default)\n");
  printf("  h2c [size] [iter]   Host-to-Card bandwidth test\n");
  printf("  c2h [size] [iter]   Card-to-Host bandwidth test\n");
  printf("  latency [iter]      Latency test (8-byte transfers)\n");
  printf("  bar [iter]          BAR MMIO test (writes, reads, read-back)\n");
  printf("  verify [size]       Data integrity test, both directions\n");
  printf("\nDefaults: size=256, iterations=100\n");
  printf("Max size: %d bytes (RAM size)\n", RAM_SIZE);
  printf("\nExample: %s 0000:01:00.0 h2c 1024 1000\n", prog);
}

//=============================================================================
// Main
//=============================================================================
static int run(int argc, char *argv[]) {
  if (argc < 2) {
    usage(argv[0]);
    return 1;
  }
  std::string cmd = argc > 2 ? argv[2] : "all";
  // h2c / c2h / verify: [size] [iter]; latency / bar: [iter]
  bool iter_only = cmd == "latency" || cmd == "bar";
  uint32_t size =
      (!iter_only && argc > 3) ? (uint32_t)strtoul(argv[3], nullptr, 0) : 256;
  int iters = argc > 4 ? atoi(argv[4]) : 100;
  if (iter_only)
    iters = argc > 3 ? atoi(argv[3]) : (cmd == "bar" ? 10000 : 100);
  if (size == 0 || size > RAM_SIZE) {
    printf("Size must be 1..%d\n", RAM_SIZE);
    return 1;
  }

  printf("=== PCIe Bandwidth Test ===\n");
  auto dev = pcie::Device::open(argv[1]);
  pcie::Bar &bar = dev->bar(0);
  auto buf = dev->allocDma(RAM_SIZE, IOVA);

  bool ok = true;
  if (cmd == "h2c")
    ok = bandwidth_test(bar, *buf, size, iters, true);
  else if (cmd == "c2h")
    ok = bandwidth_test(bar, *buf, size, iters, false);
  else if (cmd == "latency")
    ok = latency_test(bar, *buf, iters);
  else if (cmd == "bar")
    ok = bar_bandwidth_test(bar, iters);
  else if (cmd == "verify") {
    bool a = verify_transfer(bar, *buf, size, true);
    bool b = verify_transfer(bar, *buf, size, false);
    printf("\nVerify %u B: H2C %s, C2H %s\n", size, a ? "PASS" : "FAIL",
           b ? "PASS" : "FAIL");
    ok = a && b;
  } else if (cmd == "all") {
    ok = bar_bandwidth_test(bar, 10000) &&
         verify_transfer(bar, *buf, 4096, true) &&
         verify_transfer(bar, *buf, 4096, false) &&
         bandwidth_test(bar, *buf, size, iters, true) &&
         bandwidth_test(bar, *buf, size, iters, false) &&
         latency_test(bar, *buf, 100);
  } else {
    usage(argv[0]);
    return 1;
  }
  printf("\n[%s]\n", ok ? "OK PASS" : "X FAIL");
  return ok ? 0 : 1;
}

int main(int argc, char *argv[]) {
  try {
    return run(argc, argv);
  } catch (const std::exception &e) {
    fprintf(stderr, "ERROR: %s\n", e.what());
    return 1;
  }
}
