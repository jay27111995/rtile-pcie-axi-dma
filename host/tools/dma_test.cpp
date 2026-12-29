//=============================================================================
// dma_test.cpp - DMA test tool (hardware via vfio-pci, or "sim")
//
// Polled transfers (done bit), MSI-X completed transfers (timed), and
// sniffer-based latency / interrupt traces. The same code runs against the
// hardware and the co-simulation through pcie::Device.
//=============================================================================
#include "bar0_regs.h" // generated: regs/gen_regs.py
#include "pcie_device.h"
#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <functional>
#include <memory>
#include <unistd.h>
#include <vector>

// DMA registers
#define DMA_CTRL BAR0_DMA_CTRL // [0]=start, [1]=dir (0=H2C, 1=C2H), [2]=irq_en
#define DMA_STATUS BAR0_DMA_STATUS       // [0]=busy, [1]=done
#define DMA_HOST_ADDR BAR0_DMA_HOST_ADDR // 64-bit host address
#define DMA_LOCAL_ADDR                                                         \
  BAR0_DMA_LOCAL_ADDR // local address: RAM 0x1000, DDR4 0x2_0000_0000
#define DMA_LENGTH BAR0_DMA_LENGTH // Transfer length in bytes

// Memory map
#define RAM_BASE BAR0_RAM_BASE
#define RAM_SIZE 4096
#define CLOCK_PERIOD_NS 2 // 500 MHz

using pcie::Bar;
using pcie::DmaBuffer;

//=============================================================================
// Wait for DMA completion
//=============================================================================
bool wait_dma_done(Bar &bar, int timeout_cycles = 10000) {
  for (int i = 0; i < timeout_cycles; i++) {
    uint64_t status = bar.read64(DMA_STATUS);
    if (status & 2)
      return true; // done bit
  }
  return false;
}

//=============================================================================
// Polled H2C / C2H tests, byte-exact
//
// The transfer covers [off, off + size) on both sides (off from
// DMA_TEST_OFFSET, the same byte offset for host and local address). The
// destination is pre-filled with a 0xEE sentinel up to one QW past the end;
// afterwards every byte in the range must hold the pattern and every byte
// outside it the sentinel, so a TLP that writes too many bytes is caught.
//=============================================================================
#define DMA_BURST_LEN BAR0_DMA_BURST_LEN // chunk size in beats (1-64)
// PCIe bridge status page (pcie_status, BAR0 0xA000; DMA 0x40 / 0x48 up to
// build 0x3E)
#define PSTAT_CRDT BAR0_PSTAT_TX_CRDT   // TX credits per type (read-only)
#define PSTAT_EARLY BAR0_PSTAT_TX_EARLY // TLPs sent before TX credit init
#define PSTAT_CAPS BAR0_PSTAT_CAPS      // MAX_RD: host reads in flight
#define PSTAT_DBG                                                              \
  BAR0_PSTAT_RD_SLOTS // 0x018-0x038: host read / H2C debug (0x4A and later)

// Host read path and H2C state after a hang (pcie_status 0x018-0x038).
// Called before the device is closed: the next open resets the design.
static void dump_rd_debug(Bar &bar) {
  uint64_t d0 = bar.read64(PSTAT_DBG), sent = bar.read64(PSTAT_DBG + 8),
           cnt = bar.read64(PSTAT_DBG + 16), d3 = bar.read64(PSTAT_DBG + 24),
           h = bar.read64(PSTAT_DBG + 32);
  printf("  --- host read debug (0xA018-0xA038) ---\n");
  printf("  slots: alloc %lu send %lu ret %lu (mod 256), head beat %lu, "
         "head done %lu / qws %lu, need %lu\n",
         d0 >> 56, (d0 >> 48) & 0xFF, (d0 >> 40) & 0xFF, (d0 >> 32) & 0xFF,
         (d0 >> 24) & 0x7F, (d0 >> 16) & 0x7F, (d0 >> 8) & 0x7F);
  printf("  head sent %lu fresh %lu, R queue %lu, CplD active %lu, MRd "
         "pending %lu, arready %lu\n",
         (d0 >> 7) & 1, (d0 >> 5) & 3, (d0 >> 3) & 3, (d0 >> 2) & 1,
         (d0 >> 1) & 1, d0 & 1);
  printf("  s_sent 0x%016lx\n", sent);
  printf("  CplD headers %lu, dropped (unknown tag) %lu, Cpl without data "
         "%lu\n",
         cnt >> 32, (cnt >> 16) & 0xFFFF, cnt & 0xFFFF);
  printf("  MRds sent %lu, completions with status != SC %lu, RX FIFO "
         "overflow %lu\n",
         d3 >> 32, (d3 >> 16) & 0xFFFF, d3 & 1);
  printf("  H2C: issuer %lu, write side %lu, in flight %lu, chunk FIFO wp %lu "
         "rp %lu, R beat %lu, W beat %lu\n",
         h >> 60, (h >> 56) & 0xF, (h >> 49) & 0x7F, (h >> 42) & 0x7F,
         (h >> 35) & 0x7F, (h >> 27) & 0xFF, (h >> 19) & 0xFF);
  printf("  host ar v/r %lu/%lu r v/r %lu/%lu; local aw v/r %lu/%lu w v/r "
         "%lu/%lu b v/r %lu/%lu\n",
         (h >> 18) & 1, (h >> 17) & 1, (h >> 16) & 1, (h >> 15) & 1,
         (h >> 14) & 1, (h >> 13) & 1, (h >> 12) & 1, (h >> 11) & 1,
         (h >> 10) & 1, (h >> 9) & 1);
}
#define CTRL_ALIGN64 0x10 // ctrl[4]: first chunk ends on a 64 B boundary
#define SENTINEL 0xEEEEEEEEEEEEEEEEULL

static uint32_t test_offset() {
  const char *s = getenv("DMA_TEST_OFFSET");
  return s ? (uint32_t)strtoul(s, nullptr, 0) : 0;
}
static uint64_t ctrl_extra() {
  return getenv("DMA_TEST_ALIGN64") ? CTRL_ALIGN64 : 0;
}

// Byte b of the source pattern (QW q = b & ~7 holds tag | q)
static uint8_t pattern_byte(uint64_t tag, uint32_t b) {
  return (uint8_t)((tag | (b & ~7u)) >> (8 * (b & 7)));
}

// QWs [0, span) cover the range plus one sentinel QW, within RAM_SIZE
static uint32_t span_qw(uint32_t off, uint32_t size) {
  uint32_t span = ((off + size + 7) & ~7u) + 8;
  return span > RAM_SIZE ? RAM_SIZE : span;
}

// Compare the destination QWs against pattern / sentinel, report mismatches
static bool check_bytes(const char *where, uint64_t tag, uint32_t off,
                        uint32_t size,
                        const std::function<uint64_t(uint32_t)> &rd) {
  bool ok = true;
  int shown = 0;
  for (uint32_t q = 0; q < span_qw(off, size); q += 8) {
    uint64_t got = rd(q), exp = 0;
    for (uint32_t i = 0; i < 8; i++) {
      uint32_t b = q + i;
      uint8_t e = (b >= off && b < off + size) ? pattern_byte(tag, b) : 0xEE;
      exp |= (uint64_t)e << (8 * i);
    }
    if (got != exp) {
      if (shown++ < 5)
        printf("  Mismatch in %s at offset 0x%x: expected 0x%016lx, got "
               "0x%016lx\n",
               where, q, exp, got);
      ok = false;
    }
  }
  return ok;
}

static bool test_dir(Bar &bar, DmaBuffer &buf, uint32_t size, bool c2h) {
  uint32_t off = test_offset();
  if (off + size > RAM_SIZE) {
    printf("  [X] FAIL: offset %u + size %u exceeds %d\n", off, size, RAM_SIZE);
    return false;
  }
  const uint64_t tag = c2h ? 0xDDCCBBAA00000000ULL : 0xAABBCCDD00000000ULL;
  printf("\n=== %s DMA Test (%s) ===\n", c2h ? "C2H" : "H2C",
         c2h ? "FPGA -> Host" : "Host -> FPGA");
  printf("Size: %u bytes, offset %u, IOVA: 0x%lx\n", size, off, buf.iova());

  // Source: pattern; destination: sentinel (QWs [0, span))
  printf("Setting up %s with test pattern...\n",
         c2h ? "FPGA RAM" : "host memory");
  printf("Filling %s with sentinel...\n", c2h ? "host memory" : "FPGA RAM");
  for (uint32_t q = 0; q < span_qw(off, size); q += 8) {
    if (c2h) {
      bar.write64(RAM_BASE + q, tag | q);
      buf.write64(q, SENTINEL);
    } else {
      buf.write64(q, tag | q);
      bar.write64(RAM_BASE + q, SENTINEL);
    }
  }

  printf("Configuring DMA...\n");
  bar.write64(DMA_HOST_ADDR, buf.iova() + off);
  bar.write64(DMA_LOCAL_ADDR, RAM_BASE + off);
  bar.write64(DMA_LENGTH, size);

  printf("Starting %s transfer...\n", c2h ? "C2H" : "H2C");
  auto start = std::chrono::high_resolution_clock::now();
  bar.write64(DMA_CTRL, (c2h ? 0x3 : 0x1) | ctrl_extra());

  if (!wait_dma_done(bar)) {
    printf("  [X] FAIL: DMA timeout\n");
    if (!c2h)
      dump_rd_debug(bar);
    return false;
  }
  auto end = std::chrono::high_resolution_clock::now();
  std::chrono::duration<double, std::micro> elapsed = end - start;
  uint64_t status = bar.read64(DMA_STATUS);
  bar.write64(DMA_CTRL, 0);
  if (status & 4) {
    printf("  [X] FAIL: DMA refused the transfer (status.error)\n");
    return false;
  }

  printf("Verifying data in %s...\n", c2h ? "host memory" : "FPGA RAM");
  bool ok = c2h ? check_bytes("host memory", tag, off, size,
                              [&](uint32_t q) { return buf.read64(q); })
                : check_bytes("FPGA RAM", tag, off, size, [&](uint32_t q) {
                    return bar.read64(RAM_BASE + q);
                  });
  if (ok)
    printf("  [OK] PASS (%.2f us)\n", elapsed.count());
  else
    printf("  [X] FAIL: Data mismatch\n");
  return ok;
}

// H2C: host memory -> FPGA RAM
bool test_h2c(Bar &bar, DmaBuffer &buf, uint32_t size) {
  return test_dir(bar, buf, size, false);
}

// C2H: FPGA RAM -> host memory
bool test_c2h(Bar &bar, DmaBuffer &buf, uint32_t size) {
  return test_dir(bar, buf, size, true);
}

//=============================================================================
// Interrupt-driven DMA: completion signalled by MSI-X vector 0
//
// Timing = host wall clock from the start write to the MSI-X arriving at the
// tool. For C2H the MSI-X MWr follows the data MWrs on the link, so PCIe
// ordering guarantees the data is in host memory when the interrupt arrives;
// the tool checks this before doing anything else. Hardware: vfio-pci
// programs the MSI-X table; simulation: the sim backend programs it with
// 32-bit writes the way the kernel does and reports the message cycle.
//=============================================================================
#define CTRL_START (1u << BAR0_DMA_CTRL_START_LSB)
#define CTRL_C2H (1u << BAR0_DMA_CTRL_DIR_LSB)
#define CTRL_IRQ_EN (1u << BAR0_DMA_CTRL_IRQ_EN_LSB)
#define MSIX_TABLE BAR0_MSIX_BASE
#define MSIX_PBA BAR0_MSIX_PBA
#define DMA_VEC 0

// The design's MSI-X Table/PBA live at BAR0 0x8000/0x8800. Refuse otherwise
// (e.g. wrong IP offsets): the kernel would program the vector table into
// whatever register block is there.
static bool irq_setup(pcie::Device &dev) {
  pcie::MsixLayout l = dev.msix().layout();
  if (!l.present) {
    printf("MSI-X: no MSI-X capability (bitstream before v3?)\n");
    return false;
  }
  if (l.table_bar != 0 || l.table_off != MSIX_TABLE || l.pba_bar != 0 ||
      l.pba_off != MSIX_PBA) {
    printf("MSI-X: capability has Table BAR%u+0x%x, PBA BAR%u+0x%x; design "
           "expects BAR0+0x%x / BAR0+0x%x - refusing to enable\n",
           l.table_bar, l.table_off, l.pba_bar, l.pba_off, MSIX_TABLE,
           MSIX_PBA);
    return false;
  }
  dev.msix().enable(1);
  printf("MSI-X enabled: %u vector(s) available, using vector %d\n", l.count,
         DMA_VEC);
  // Test hook: wait until a file exists, so a script can move the interrupt
  // (/proc/irq/N/smp_affinity_list) before the measurement starts
  if (const char *f = getenv("DMA_TEST_WAIT_FILE")) {
    fflush(stdout);
    for (int i = 0; i < 3000 && access(f, F_OK) != 0; i++)
      usleep(10000);
  }
  return true;
}

// How the host learns that a transfer is complete
enum class Completion {
  Poll,     // read status.done over BAR0 until set (each read ~0.8 us)
  Msix,     // MSI-X vector 0 (ctrl.irq_en), eventfd busy-polled
  WriteBack // DMA writes a record to host memory (ctrl.wb_en), CPU polls it
};

static const char *completion_name(Completion m) {
  return m == Completion::Poll   ? "poll done bit"
         : m == Completion::Msix ? "MSI-X"
                                 : "write-back";
}

#define DMA_WB_ADDR BAR0_DMA_WB_ADDR // completion record address
#define WB_IOVA 0x100010000ULL       // record page, next to the data buffer
#define DMA_WB_SEQ BAR0_DMA_WB_SEQ   // completed transfers (read-only)
#define CTRL_WB_EN (1u << BAR0_DMA_CTRL_WB_EN_LSB)

// One timed transfer: start write -> completion seen by the host.
// Checks data (C2H: already in host memory at completion), done bit, record.
static bool timed_transfer(pcie::Device &dev, DmaBuffer &buf, DmaBuffer *wb,
                           uint32_t size, bool c2h, Completion mode, int iter,
                           double *host_us, double *sim_ns) {
  Bar &bar = dev.bar(0);
  pcie::Msix &msix = dev.msix();
  uint64_t salt = (uint64_t)(iter & 0xFF) << 48;
  // Pattern in the source, zeros in the destination
  for (uint32_t i = 0; i < size; i += 8) {
    if (c2h) {
      bar.write64(RAM_BASE + i, 0xC2C20000000000ULL | salt | i);
      buf.write64(i, 0);
    } else {
      buf.write64(i, 0x4C4C0000000000ULL | salt | i);
      bar.write64(RAM_BASE + i, 0);
    }
  }
  bar.write64(DMA_HOST_ADDR, buf.iova());
  bar.write64(DMA_LOCAL_ADDR, RAM_BASE);
  bar.write64(DMA_LENGTH, size);
  uint64_t ctrl = CTRL_START | (c2h ? CTRL_C2H : 0) | ctrl_extra();
  uint64_t exp_rec = 0;
  if (mode == Completion::Msix) {
    msix.drain(DMA_VEC);
    ctrl |= CTRL_IRQ_EN;
  } else if (mode == Completion::WriteBack) {
    bar.write64(DMA_WB_ADDR, wb->iova());
    wb->write64(0, 0);
    uint64_t seq = bar.read64(DMA_WB_SEQ) & 0xFFFFFFFF;
    exp_rec = (((seq + 1) & 0xFFFFFFFF) << 32) | (c2h ? 0x2 : 0) | 0x1;
    ctrl |= CTRL_WB_EN;
  } else {
    bar.read64(DMA_STATUS); // clear a stale done latch
  }

  // DMA_TEST_FLUSH=1: drop the buffer from this CPU's caches before the
  // transfer (NUMA / snoop experiments)
  static const bool flush_bufs = getenv("DMA_TEST_FLUSH") != nullptr;
  if (flush_bufs) {
    buf.flush();
    if (wb)
      wb->flush();
  }
  uint64_t sim_t0 = dev.simCycle(), sim_t1 = 0, n = 1, rec = 0;
  auto t0 = std::chrono::high_resolution_clock::now();
  bar.write64(DMA_CTRL, ctrl);
  bool got;
  if (mode == Completion::Msix) {
    n = msix.wait(DMA_VEC, 100000); // 100 ms
    got = n > 0;
    sim_t1 = msix.lastSimCycle();
  } else if (mode == Completion::WriteBack) {
    got = wb->waitChange(0, 0, 100000, &rec);
    sim_t1 = wb->lastSimCycle();
  } else {
    got = wait_dma_done(bar);
    sim_t1 = dev.simCycle();
  }
  auto t1 = std::chrono::high_resolution_clock::now();
  *host_us = std::chrono::duration<double, std::micro>(t1 - t0).count();
  *sim_ns = dev.isSim() ? (double)(sim_t1 - sim_t0) * CLOCK_PERIOD_NS : 0;

  if (!got) {
    printf("  [X] iter %d: no %s completion within timeout (status=0x%lx "
           "PBA=0x%lx)\n",
           iter, completion_name(mode), bar.read64(DMA_STATUS),
           bar.read64(MSIX_PBA));
    bar.write64(DMA_CTRL, 0);
    return false;
  }
  if (n > 1)
    printf("  [!] iter %d: %lu messages signalled for one transfer\n", iter, n);

  bool ok = true;
  if (mode == Completion::WriteBack && rec != exp_rec) {
    printf("  [X] iter %d: record 0x%016lx expected 0x%016lx\n", iter, rec,
           exp_rec);
    ok = false;
  }
  // C2H: data must already be in host memory when completion is seen
  if (c2h) {
    for (uint32_t i = 0; i < size; i += 8) {
      uint64_t exp = 0xC2C20000000000ULL | salt | i;
      uint64_t got_v = buf.read64(i);
      if (got_v != exp) {
        printf("  [X] iter %d: host[0x%x]=0x%016lx expected 0x%016lx at "
               "completion time\n",
               iter, i, got_v, exp);
        ok = false;
        break;
      }
    }
  }
  // The engine must report done (polling already consumed the latch)
  if (mode != Completion::Poll) {
    uint64_t status = bar.read64(DMA_STATUS);
    if (!(status & 2)) {
      printf("  [X] iter %d: %s but status=0x%lx (done not set)\n", iter,
             completion_name(mode), status);
      ok = false;
    }
  }
  bar.write64(DMA_CTRL, 0);
  if (!c2h) {
    for (uint32_t i = 0; i < size; i += 8) {
      uint64_t exp = 0x4C4C0000000000ULL | salt | i;
      uint64_t got_v = bar.read64(RAM_BASE + i);
      if (got_v != exp) {
        printf("  [X] iter %d: RAM[0x%x]=0x%016lx expected 0x%016lx\n", iter, i,
               got_v, exp);
        ok = false;
        break;
      }
    }
  }
  return ok;
}

static bool irq_transfer(pcie::Device &dev, DmaBuffer &buf, uint32_t size,
                         bool c2h, int iter, double *host_us, double *sim_ns) {
  return timed_transfer(dev, buf, nullptr, size, c2h, Completion::Msix, iter,
                        host_us, sim_ns);
}

struct Stats {
  double mn = 0, avg = 0, mx = 0;
  int n = 0;
};

static Stats stats_of(const std::vector<double> &v) {
  Stats s;
  if (v.empty())
    return s;
  s.mn = s.mx = v[0];
  for (double x : v) {
    s.mn = x < s.mn ? x : s.mn;
    s.mx = x > s.mx ? x : s.mx;
    s.avg += x;
  }
  s.avg /= v.size();
  s.n = (int)v.size();
  return s;
}

// iters transfers with one completion method; times in us (sim: sim time)
static bool run_completion(pcie::Device &dev, DmaBuffer &buf, DmaBuffer *wb,
                           uint32_t size, bool c2h, Completion mode, int iters,
                           Stats *out) {
  std::vector<double> t;
  int fails = 0;
  for (int it = 0; it < iters; it++) {
    double h = 0, sns = 0;
    if (timed_transfer(dev, buf, wb, size, c2h, mode, it, &h, &sns))
      t.push_back(dev.isSim() ? sns / 1000.0 : h);
    else
      fails++;
  }
  if (mode == Completion::Msix) {
    // No stray messages after the last transfer
    uint64_t extra = dev.msix().wait(DMA_VEC, dev.isSim() ? 40 : 1000);
    if (extra) {
      printf("  [X] %lu unexpected MSI-X message(s) after the last transfer\n",
             extra);
      fails++;
    }
  }
  *out = stats_of(t);
  return fails == 0;
}

bool test_irq(pcie::Device &dev, DmaBuffer &buf, uint32_t size, bool c2h,
              int iters) {
  printf("\n=== %s DMA with MSI-X completion ===\n", c2h ? "C2H" : "H2C");
  printf("Size: %u bytes, iterations: %d\n", size, iters);
  Stats s;
  bool ok =
      run_completion(dev, buf, nullptr, size, c2h, Completion::Msix, iters, &s);
  if (s.n) {
    if (dev.isSim())
      printf("  Sim time, start write -> MSI-X at host: min %.0f / avg %.0f / "
             "max %.0f ns\n",
             s.mn * 1000, s.avg * 1000, s.mx * 1000);
    else
      printf("  Host time, start write -> MSI-X seen: min %.2f / avg %.2f / "
             "max %.2f us\n",
             s.mn, s.avg, s.mx);
  }
  printf("  %s (%d/%d transfers OK%s)\n", ok ? "[OK] PASS" : "[X] FAIL", s.n,
         iters, c2h ? ", data visible at interrupt" : "");
  return ok;
}

bool test_wb(pcie::Device &dev, DmaBuffer &buf, DmaBuffer &wb, uint32_t size,
             bool c2h, int iters) {
  printf("\n=== %s DMA with write-back completion ===\n", c2h ? "C2H" : "H2C");
  printf("Size: %u bytes, iterations: %d, record at IOVA 0x%lx\n", size, iters,
         wb.iova());
  Stats s;
  bool ok = run_completion(dev, buf, &wb, size, c2h, Completion::WriteBack,
                           iters, &s);
  if (s.n) {
    if (dev.isSim())
      printf("  Sim time, start write -> record in host memory: min %.0f / "
             "avg %.0f / max %.0f ns\n",
             s.mn * 1000, s.avg * 1000, s.mx * 1000);
    else
      printf("  Host time, start write -> record seen: min %.2f / avg %.2f / "
             "max %.2f us\n",
             s.mn, s.avg, s.mx);
  }
  printf("  %s (%d/%d transfers OK%s)\n", ok ? "[OK] PASS" : "[X] FAIL", s.n,
         iters, c2h ? ", data visible at record" : "");
  return ok;
}

// Same transfer, three completion methods, back to back
bool test_compare(pcie::Device &dev, DmaBuffer &buf, DmaBuffer &wb,
                  uint32_t size, int iters, bool have_msix) {
  bool ok = true;
  for (int d = 0; d < 2; d++) {
    bool c2h = d == 1;
    printf("\n=== %s %u B: completion methods, %d iterations (%s) ===\n",
           c2h ? "C2H" : "H2C", size, iters,
           dev.isSim() ? "sim time" : "host wall clock");
    printf("  %-14s %9s %9s %9s   (us)\n", "method", "min", "avg", "max");
    for (Completion m :
         {Completion::Poll, Completion::Msix, Completion::WriteBack}) {
      if (m == Completion::Msix && !have_msix) {
        printf("  %-14s (MSI-X not available)\n", completion_name(m));
        continue;
      }
      Stats s;
      bool r = run_completion(dev, buf, &wb, size, c2h, m, iters, &s);
      ok &= r;
      printf("  %-14s %9.2f %9.2f %9.2f   %s\n", completion_name(m), s.mn,
             s.avg, s.mx, r ? "" : "[X] FAIL");
    }
  }
  printf("\n  %s\n", ok ? "[OK] PASS" : "[X] FAIL");
  return ok;
}

//=============================================================================
// Usage
//=============================================================================
void usage(const char *prog) {
  printf("Usage: %s <device|sim> [command] [size] [iterations]\n\n", prog);
  printf("Commands:\n");
  printf("  all        Run all tests (default)\n");
  printf("  h2c        Host-to-Card DMA test\n");
  printf("  c2h        Card-to-Host DMA test\n");
  printf("  latency    Measure FPGA→Host→FPGA DMA read latency\n");
  printf("  regs       Just test DMA register access\n");
  printf("  credits    Show the TX credits the R-Tile granted (per type)\n");
  printf("  rddbg      Host read / H2C debug registers (printed on an H2C "
         "timeout too)\n");
  printf("  h2c_irq    H2C with MSI-X completion (timed, iterations)\n");
  printf("  c2h_irq    C2H with MSI-X completion (timed, iterations)\n");
  printf("  irq        Both, with MSI-X completion\n");
  printf("  irq_trace  One MSI-X transfer per direction, FPGA vs. host time\n");
  printf("  h2c_wb     H2C, completion by write-back record (timed)\n");
  printf("  c2h_wb     C2H, completion by write-back record (timed)\n");
  printf("  wb         Both, with write-back completion\n");
  printf("  compare    Poll vs. MSI-X vs. write-back, both directions\n");
  printf("\nDefault size: 64 bytes, iterations: 10\n");
  printf("IOMMU backend: PCIE_IOMMU=auto|iommufd|container (hardware)\n");
  printf("  ddr [size] [iters]  DDR4 round trip: host A -> DDR -> host B, "
         "byte-exact\n");
  printf("             (default 1 MB; DMA_TEST_DDR=N: DDR offset, "
         "DMA_TEST_OFFSET: byte offset)\n");
  printf("h2c/c2h: byte-exact (any size 1-4096), checks bytes outside the "
         "range\n");
  printf(
      "  DMA_TEST_OFFSET=N     byte offset on host and local side (h2c/c2h)\n");
  printf("  DMA_TEST_BURST_LEN=N  max beats (8 B) per TLP, 1-64, default 64 "
         "(4 = 32 B as v3, 16 = 128 B as v4)\n");
  printf("  DMA_TEST_ALIGN64=1    ctrl.align64: first TLP ends on 64 B\n");
  printf("Example: %s sim all 256\n", prog);
}

//=============================================================================
// PCIe Sniffer control (for latency measurement)
//=============================================================================
#define PCIE_BASE BAR0_PCIE_SNF_BASE
#define PCIE_STATUS (PCIE_BASE + 0x000)
#define PCIE_ENTRY_COUNT (PCIE_BASE + 0x010)
#define PCIE_TRACE (PCIE_BASE + 0x100)
#define PCIE_DEPTH 32
#define PCIE_ENTRY_SIZE 64

static void pcie_clear(Bar &bar) { bar.write64(PCIE_STATUS, 4); }
static void pcie_start(Bar &bar) { bar.write64(PCIE_STATUS, 1); }
static void pcie_stop(Bar &bar) { bar.write64(PCIE_STATUS, 2); }

//=============================================================================
// Latency Test: Measure FPGA→Host→FPGA DMA read latency
//=============================================================================
void test_latency(Bar &bar, DmaBuffer &buf, uint32_t size) {
  printf("\n=== FPGA→Host→FPGA DMA Latency Test ===\n");
  printf("Measures: MRd TX → CplD RX (host memory read as seen by FPGA)\n");
  printf("Size: %u bytes\n\n", size);

  // Set up host memory with test pattern
  for (uint32_t i = 0; i < size; i += 8)
    buf.write64(i, 0x1122334455667788ULL);

  // Do one H2C transfer with sniffer capture
  printf("Running H2C DMA transfer with sniffer capture...\n\n");

  // Clear destination RAM
  for (uint32_t i = 0; i < size && i < RAM_SIZE; i += 8) {
    bar.write64(RAM_BASE + i, 0);
  }

  // Clear and start sniffer
  pcie_clear(bar);
  pcie_start(bar);

  // Configure and start H2C DMA
  bar.write64(DMA_HOST_ADDR, buf.iova());
  bar.write64(DMA_LOCAL_ADDR, RAM_BASE);
  bar.write64(DMA_LENGTH, size);
  bar.write64(DMA_CTRL, 0x1); // start H2C

  // Wait for completion
  wait_dma_done(bar);
  bar.write64(DMA_CTRL, 0);

  // Stop sniffer
  pcie_stop(bar);

  // Parse trace to find MRd TX and CplD RX
  int cnt = bar.read64(PCIE_ENTRY_COUNT);
  printf("Captured %d TLP entries:\n\n", cnt);

  uint32_t first_mrd_tx = 0, first_cpld_rx = 0;

  printf("  #  | Dir | Type | Time (ns)\n");
  printf("-----+-----+------+-----------\n");

  for (int j = 0; j < cnt && j < PCIE_DEPTH; j++) {
    uint64_t b = PCIE_TRACE + j * PCIE_ENTRY_SIZE;
    uint64_t qw1 = bar.read64(b + 8);
    uint64_t qw6 = bar.read64(b + 48);

    uint32_t dw0 = (qw1 >> 32) & 0xFFFFFFFF;
    int fmt = (dw0 >> 29) & 7;
    int type = (dw0 >> 24) & 0x1F;
    int dir = qw6 & 1; // 0=RX, 1=TX
    uint32_t ns = ((qw6 >> 1) & 0xFFFFFFFF) * CLOCK_PERIOD_NS;

    const char *type_str = "?";
    if (type == 0x00 && fmt < 2)
      type_str = "MRd";
    else if (type == 0x00 && fmt >= 2)
      type_str = "MWr";
    else if (type == 0x0A)
      type_str = "CplD";

    printf("%4d | %s  | %-4s | %9u\n", j, dir ? "TX" : "RX", type_str, ns);

    // Find first MRd TX (FPGA reading from host)
    if (type == 0x00 && fmt < 2 && dir == 1 && first_mrd_tx == 0) {
      first_mrd_tx = ns;
    }
    // Find first CplD RX after MRd TX (completion from host)
    if (type == 0x0A && dir == 0 && first_mrd_tx > 0 && first_cpld_rx == 0) {
      first_cpld_rx = ns;
    }
  }

  printf("\n");
  if (first_mrd_tx > 0 && first_cpld_rx > first_mrd_tx) {
    uint32_t latency = first_cpld_rx - first_mrd_tx;
    printf("First MRd TX: %u ns\n", first_mrd_tx);
    printf("First CplD RX: %u ns\n", first_cpld_rx);
    printf("\n==> FPGA→Host→FPGA latency: %u ns (%u cycles @ 500MHz)\n",
           latency, latency / CLOCK_PERIOD_NS);
    printf("\nThis is the host memory read latency as seen by the FPGA DMA "
           "engine.\n");
    printf("Compare to Host→FPGA→Host BAR read: ~850 ns (from dump_debug "
           "latency)\n");
  } else {
    printf("Could not find MRd TX → CplD RX pair in trace\n");
    printf("first_mrd_tx=%u, first_cpld_rx=%u\n", first_mrd_tx, first_cpld_rx);
  }
}

//=============================================================================
// Interrupt trace: split one MSI-X transfer into FPGA time (PCIe sniffer)
// and time outside the FPGA (start write to device + interrupt delivery).
// Runs in one process: vfio resets the function on every open, which
// clears the sniffer.
//=============================================================================
#define PCIE_TRACE_DEPTH 128 // pcie_sniffer DEPTH

bool test_irq_trace(pcie::Device &dev, DmaBuffer &buf, uint32_t size,
                    bool c2h) {
  Bar &bar = dev.bar(0);
  printf("\n=== %s %u B with MSI-X: FPGA vs. host time ===\n",
         c2h ? "C2H" : "H2C", size);
  double host_us = 0, sim_ns = 0;
  // Warm-up transfer (IOTLB, caches), not traced
  if (!irq_transfer(dev, buf, size, c2h, 0, &host_us, &sim_ns))
    return false;
  pcie_clear(bar);
  pcie_start(bar);
  bool ok = irq_transfer(dev, buf, size, c2h, 1, &host_us, &sim_ns);
  pcie_stop(bar);
  if (!ok)
    return false;

  int cnt = (int)bar.read64(PCIE_ENTRY_COUNT);
  bool have_start = false, have_msi = false;
  uint32_t t_start = 0, t_msi = 0, t_first = 0, t_last = 0;
  int n_data = 0;
  for (int j = 0; j < cnt && j < PCIE_TRACE_DEPTH; j++) {
    uint64_t b = PCIE_TRACE + j * PCIE_ENTRY_SIZE;
    uint64_t qw0 = bar.read64(b), qw1 = bar.read64(b + 8);
    uint64_t qw2 = bar.read64(b + 16), qw6 = bar.read64(b + 48);
    uint32_t dw0 = qw1 >> 32;
    int fmt = (dw0 >> 29) & 7, type = (dw0 >> 24) & 0x1F;
    int dir = qw6 & 1; // 0 = RX (host -> FPGA), 1 = TX
    uint32_t ts = (qw6 >> 1) & 0xFFFFFFFF;
    bool mwr = type == 0 && fmt >= 2, mrd = type == 0 && fmt < 2;
    uint64_t addr =
        (fmt & 1) ? ((qw0 >> 32) << 32) | (qw0 & 0xFFFFFFFF) : (qw0 >> 32);
    if (mwr && dir == 0 && (addr & 0xFFFF) == DMA_CTRL && (qw2 & CTRL_START)) {
      t_start = ts; // start write arrives at the FPGA
      have_start = true;
      have_msi = false;
      n_data = 0;
    } else if (have_start && mwr && dir == 1 && (addr >> 20) == 0xFEE) {
      t_msi = ts;
      have_msi = true;
    } else if (have_start && !have_msi &&
               ((c2h && mwr && dir == 1) || (!c2h && mrd && dir == 1) ||
                (!c2h && type == 0x0A && dir == 0))) {
      if (n_data++ == 0)
        t_first = ts;
      t_last = ts;
    }
  }
  if (!have_start || !have_msi) {
    printf("  [X] trace incomplete (%d entries, start=%d msi=%d)\n", cnt,
           have_start, have_msi);
    return false;
  }
  double fpga_ns = (double)(t_msi - t_start) * CLOCK_PERIOD_NS;
  printf("  FPGA (sniffer), from start MWr RX:\n");
  printf("    first %s       +%u ns\n", c2h ? "data MWr TX" : "MRd TX     ",
         (t_first - t_start) * CLOCK_PERIOD_NS);
  printf("    last %s        +%u ns   (%d data TLPs)\n",
         c2h ? "data MWr TX" : "CplD RX    ",
         (t_last - t_start) * CLOCK_PERIOD_NS, n_data);
  printf("    MSI-X MWr TX           +%.0f ns\n", fpga_ns);
  if (dev.isSim()) {
    printf("  Sim: start write issue -> MSI-X at host: %.0f ns\n", sim_ns);
  } else {
    printf("  Host wall clock, start write -> MSI-X seen: %.2f us\n", host_us);
    printf("  Outside the FPGA (start write to device + interrupt to "
           "userspace): %.2f us\n",
           host_us - fpga_ns / 1000.0);
  }
  return true;
}

//=============================================================================
// Main
//=============================================================================
// DMA to / from DDR4 (local 0x2_0000_0000, docs/4-ddr4/spec.md):
// buffer A (pattern) -> DDR (H2C), DDR -> buffer B (C2H). B must equal A
// in [off, off + size) and keep its 0xEE sentinel in the 64 bytes around
// it. off from DMA_TEST_OFFSET (host and DDR), DDR base offset from
// DMA_TEST_DDR.
#define DDR_LOCAL_BASE 0x200000000ULL
static int test_ddr(pcie::Device &dev, uint32_t size, int iters) {
  Bar &bar = dev.bar(0);
  uint32_t off = test_offset();
  const char *e = getenv("DMA_TEST_DDR");
  uint64_t ddr = e ? strtoull(e, nullptr, 0) : 0;
  if (ddr + off + (uint64_t)size > (8ULL << 30)) {
    printf("  [X] FAIL: DDR 0x%lx + %u bytes exceeds the 8 GB window\n",
           (unsigned long)(ddr + off), size);
    return 1;
  }
  // Buffers up to 4 GB + offset + sentinel each: IOVAs 8 GB apart
  size_t bsz = ((size_t)off + size + 64 + 4095) & ~(size_t)4095;
  auto a = dev.allocDma(bsz, 0x200000000ULL);
  auto b = dev.allocDma(bsz, 0x400000000ULL);
  bool hw = a->data() != nullptr;
  uint8_t *pa = (uint8_t *)a->data(), *pb = (uint8_t *)b->data();
  printf("=== DDR4 DMA round trip: %u bytes, host +%u, DDR 0x%lx (local 0x%lx) "
         "===\n",
         size, off, (unsigned long)(ddr + off),
         (unsigned long)(DDR_LOCAL_BASE + ddr + off));
  auto put = [&](DmaBuffer &buf, uint8_t *p, size_t i, uint8_t v) {
    if (hw)
      p[i] = v;
    else {
      uint64_t q = buf.read64(i & ~7ul);
      int sh = 8 * (i & 7);
      buf.write64(i & ~7ul, (q & ~(0xFFull << sh)) | ((uint64_t)v << sh));
    }
  };
  auto get = [&](DmaBuffer &buf, uint8_t *p, size_t i) -> uint8_t {
    return hw ? p[i] : (uint8_t)(buf.read64(i & ~7ul) >> (8 * (i & 7)));
  };
  auto run1 = [&](bool c2h, uint64_t host, double *us) -> bool {
    bar.read64(DMA_STATUS); // clear a stale done latch
    bar.write64(DMA_HOST_ADDR, host);
    bar.write64(DMA_LOCAL_ADDR, DDR_LOCAL_BASE + ddr + off);
    bar.write64(DMA_LENGTH, size);
    auto t0 = std::chrono::high_resolution_clock::now();
    bar.write64(DMA_CTRL, CTRL_START | (c2h ? CTRL_C2H : 0) | ctrl_extra());
    bool done = wait_dma_done(bar, 10000 + (int)(size / 8));
    *us = std::chrono::duration<double, std::micro>(
              std::chrono::high_resolution_clock::now() - t0)
              .count();
    uint64_t st = bar.read64(DMA_STATUS);
    if (!done) // also for C2H: the bridge and DDR side are shared
      dump_rd_debug(bar);
    if (done && getenv("DMA_TEST_PERF")) {
      // Perf counters of this transfer (v8 builds; older ones read
      // 0xDEADDEAD): cycles while an engine ran, then each stall as a
      // share of them
      static const struct {
        uint32_t off;
        const char *name;
      } pr[] = {{BAR0_DMA_PERF_SRC_WAIT, "src wait (rready, no rvalid)"},
                {BAR0_DMA_PERF_SRC_HELD, "src held (rvalid, no rready)"},
                {BAR0_DMA_PERF_DST_W, "dst W stall"},
                {BAR0_DMA_PERF_DST_AW, "dst AW stall"},
                {BAR0_DMA_PERF_RD_LIMIT, "reads in flight at limit"},
                {BAR0_DMA_PERF_DDR_LINES, "DDR4 port out of lines"}};
      uint64_t busy = bar.read64(BAR0_DMA_PERF_BUSY);
      printf("  perf %s: %lu cycles (%.1f per 512 B)", c2h ? "C2H" : "H2C",
             (unsigned long)busy, busy * 512.0 / size);
      for (const auto &p : pr)
        printf(", %s %.1f %%", p.name,
               busy ? 100.0 * bar.read64(p.off) / busy : 0.0);
      printf("\n");
    }
    bar.write64(DMA_CTRL, 0);
    if (!done || (st & 4)) {
      printf("  [X] %s: %s (status 0x%lx)\n", c2h ? "C2H" : "H2C",
             done ? "error bit" : "timeout", st);
      return false;
    }
    return true;
  };
  bool ok = true;
  double t_h2c = 0, t_c2h = 0;
  for (int it = 0; it < iters && ok; it++) {
    uint8_t salt = (uint8_t)(it * 37 + 11);
    for (size_t i = 0; i < bsz; i++) {
      put(*a, pa, i, (uint8_t)((i * 131 + (i >> 9) * 7 + salt) & 0xFF));
      put(*b, pb, i, 0xEE);
    }
    double us;
    ok &= run1(false, a->iova() + off, &us);
    t_h2c += us;
    if (!ok)
      break;
    ok &= run1(true, b->iova() + off, &us);
    t_c2h += us;
    if (!ok)
      break;
    int shown = 0;
    size_t lo = off >= 64 ? off - 64 : 0,
           hi = std::min(bsz, (size_t)off + size + 64);
    for (size_t i = lo; i < hi; i++) {
      uint8_t exp =
          (i >= off && i < (size_t)off + size) ? get(*a, pa, i) : 0xEE;
      uint8_t got = get(*b, pb, i);
      if (got != exp) {
        if (shown++ < 5)
          printf("  [X] iter %d: byte +0x%zx = 0x%02x, expected 0x%02x%s\n", it,
                 i, got, exp,
                 (i >= off && i < (size_t)off + size) ? ""
                                                      : " (outside the range)");
        ok = false;
      }
    }
  }
  if (ok) {
    double mb = size / 1e6;
    printf(
        "  H2C %.1f us (%.0f MB/s), C2H %.1f us (%.0f MB/s), average of %d\n",
        t_h2c / iters, mb / (t_h2c / iters / 1e6), t_c2h / iters,
        mb / (t_c2h / iters / 1e6), iters);
  }
  printf("  %s\n", ok ? "[OK] PASS" : "[X] FAIL");
  return ok ? 0 : 1;
}

static int run(int argc, char *argv[]) {
  if (argc < 2) {
    usage(argv[0]);
    return 1;
  }

  std::string deviceStr = argv[1];
  const char *cmd = (argc > 2) ? argv[2] : "all";
  uint32_t size = (argc > 3) ? atoi(argv[3]) : 64;
  int iters = (argc > 4) ? atoi(argv[4]) : 10;
  if (iters < 1)
    iters = 1;

  if (strcmp(cmd, "ddr") == 0) {
    auto dev = pcie::Device::open(deviceStr);
    return test_ddr(
        *dev, (argc > 3) ? (uint32_t)strtoul(argv[3], nullptr, 0) : 1048576,
        (argc > 4) ? iters : 1);
  }

  if (size > RAM_SIZE) {
    printf("Size %u exceeds RAM size %d, clamping.\n", size, RAM_SIZE);
    size = RAM_SIZE;
  }

  // Fixed IOVAs for DMA: data buffer, completion record page
  const uint64_t iova = 0x100000000ULL; // 4GB mark

  bool sim = pcie::isSimSpec(deviceStr);
  printf(sim ? "=== DMA Test (SIMULATION) ===\n\n" : "=== DMA Test ===\n");
  if (!sim)
    printf("Device: %s\n\n", argv[1]);
  auto dev = pcie::Device::open(deviceStr);
  Bar &bar = dev->bar(0);
  auto buf = dev->allocDma(RAM_SIZE, iova);
  printf("DMA buffer: IOVA 0x%lx, %zu bytes (%s)\n\n", buf->iova(), buf->size(),
         dev->backend().c_str());

  // Optional engine settings (the function is reset on every open, so they
  // apply to this run only)
  if (const char *b = getenv("DMA_TEST_BURST_LEN")) {
    bar.write64(DMA_BURST_LEN, strtoul(b, nullptr, 0));
    printf("burst_len = %lu beats\n", bar.read64(DMA_BURST_LEN));
  }
  if (ctrl_extra())
    printf("align64 on\n");
  if (test_offset())
    printf("offset %u (host and local)\n", test_offset());

  if (strcmp(cmd, "credits") == 0) {
    // Per type t at bits [t*20 +: 20]: {done_h, done_d, inf_h, inf_d,
    // header credits (6 bits, saturated), data credits (10 bits, saturated)}
    uint64_t st = bar.read64(PSTAT_CRDT);
    uint64_t early = bar.read64(PSTAT_EARLY) & 0xFFFF;
    static const char *nm[3] = {"P  (MWr, MSI-X)", "NP (MRd)", "CPL (CplD)"};
    printf("=== TX credits held by the design (granted by the R-Tile) ===\n");
    printf("  raw 0xA000 = 0x%016lx\n", st);
    for (int t = 0; t < 3; t++) {
      uint32_t f = (st >> (t * 20)) & 0xFFFFF;
      bool dh = f >> 19 & 1, dd = f >> 18 & 1, ih = f >> 17 & 1,
           id = f >> 16 & 1;
      unsigned h = f >> 10 & 0x3F, d = f & 0x3FF;
      printf("  %-16s init %s, header %s, data %s\n", nm[t],
             (dh && dd) ? "done" : "NOT done",
             ih ? "infinite" : std::to_string(h).c_str(),
             id ? "infinite" : (std::to_string(d) + " x 16 B").c_str());
    }
    printf("  TLPs sent before credit init: %lu\n", early);
    // CAPS: host reads in flight (build parameter MAX_RD; 0 before 0x3F)
    printf("  host reads in flight (CAPS 0xA010): %lu\n",
           bar.read64(PSTAT_CAPS) & 0x7F);
    return 0;
  } else if (strcmp(cmd, "rddbg") == 0) {
    dump_rd_debug(bar);
    return 0;
  } else if (strcmp(cmd, "regs") == 0) {
    printf("=== DMA Register Test ===\n");
    bar.write64(DMA_HOST_ADDR, 0x123456789ABCDEF0ULL);
    bar.write64(DMA_LOCAL_ADDR, 0x1234);
    bar.write64(DMA_LENGTH, 64);

    uint64_t ha = bar.read64(DMA_HOST_ADDR);
    uint64_t la = bar.read64(DMA_LOCAL_ADDR);
    uint64_t len = bar.read64(DMA_LENGTH);

    printf("  host_addr:  0x%016lx (expected 0x123456789ABCDEF0)\n", ha);
    printf("  local_addr: 0x%016lx (expected 0x1234)\n", la);
    printf("  length:     0x%016lx (expected 64)\n", len);

    bool ok = (ha == 0x123456789ABCDEF0ULL && la == 0x1234 && len == 64);
    printf("  %s\n", ok ? "[OK] PASS" : "[X] FAIL");
    return ok ? 0 : 1;
  } else if (strcmp(cmd, "h2c") == 0) {
    return test_h2c(bar, *buf, size) ? 0 : 1;
  } else if (strcmp(cmd, "c2h") == 0) {
    return test_c2h(bar, *buf, size) ? 0 : 1;
  } else if (strcmp(cmd, "latency") == 0) {
    test_latency(bar, *buf, size);
    return 0;
  } else if (strcmp(cmd, "irq_trace") == 0) {
    if (!irq_setup(*dev)) {
      printf("  [X] FAIL: cannot enable MSI-X\n");
      return 1;
    }
    bool ok = test_irq_trace(*dev, *buf, size, false);
    ok &= test_irq_trace(*dev, *buf, size, true);
    return ok ? 0 : 1;
  } else if (strcmp(cmd, "h2c_irq") == 0 || strcmp(cmd, "c2h_irq") == 0 ||
             strcmp(cmd, "irq") == 0) {
    if (!irq_setup(*dev)) {
      printf("  [X] FAIL: cannot enable MSI-X\n");
      return 1;
    }
    bool ok = true;
    if (strcmp(cmd, "c2h_irq") != 0)
      ok &= test_irq(*dev, *buf, size, false, iters);
    if (strcmp(cmd, "h2c_irq") != 0)
      ok &= test_irq(*dev, *buf, size, true, iters);
    return ok ? 0 : 1;
  } else if (strcmp(cmd, "h2c_wb") == 0 || strcmp(cmd, "c2h_wb") == 0 ||
             strcmp(cmd, "wb") == 0) {
    auto wb = dev->allocDma(4096, WB_IOVA);
    bool ok = true;
    if (strcmp(cmd, "c2h_wb") != 0)
      ok &= test_wb(*dev, *buf, *wb, size, false, iters);
    if (strcmp(cmd, "h2c_wb") != 0)
      ok &= test_wb(*dev, *buf, *wb, size, true, iters);
    return ok ? 0 : 1;
  } else if (strcmp(cmd, "compare") == 0) {
    auto wb = dev->allocDma(4096, WB_IOVA);
    bool have_msix = irq_setup(*dev);
    return test_compare(*dev, *buf, *wb, size, iters, have_msix) ? 0 : 1;
  } else if (strcmp(cmd, "all") == 0) {
    bool h2c_ok = test_h2c(bar, *buf, size);
    bool c2h_ok = test_c2h(bar, *buf, size);

    printf("\n=== Summary ===\n");
    printf("H2C: %s\n", h2c_ok ? "PASS" : "FAIL");
    printf("C2H: %s\n", c2h_ok ? "PASS" : "FAIL");

    return (h2c_ok && c2h_ok) ? 0 : 1;
  } else {
    printf("Unknown command: %s\n", cmd);
    usage(argv[0]);
    return 1;
  }
}

int main(int argc, char *argv[]) {
  try {
    return run(argc, argv);
  } catch (const std::exception &e) {
    fprintf(stderr, "ERROR: %s\n", e.what());
    return 1;
  }
}
