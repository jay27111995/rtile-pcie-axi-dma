//=============================================================================
// test_framework.h - RTL Test Framework for PCIe-AXI Bridge
//
// Provides:
//   - Cycle-accurate timing measurement
//   - Test assertion macros
//   - TLP send/receive helpers
//   - Benchmark utilities
//=============================================================================
#ifndef TEST_FRAMEWORK_H
#define TEST_FRAMEWORK_H

#include "Vtop.h"
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <functional>
#include <string>
#include <vector>

//=============================================================================
// Test Framework Class
//=============================================================================
class TestFramework {
public:
  Vtop *dut;
  uint64_t cycle;
  int test_count;
  int pass_count;
  int fail_count;
  std::string current_test;

  // Benchmark results
  struct BenchResult {
    std::string name;
    uint64_t cycles;
    uint64_t bytes;
    double bandwidth_gbps;
    double latency_ns;
  };
  std::vector<BenchResult> bench_results;

  // Clock period in ns (500MHz Gen5)
  static constexpr double CLOCK_NS = 2.0;

  TestFramework(Vtop *d)
      : dut(d), cycle(0), test_count(0), pass_count(0), fail_count(0) {
    reset();
  }

  //=========================================================================
  // Clock and Reset
  //=========================================================================
  void tick() {
    // HIP side of the RX credit init handshake: ack init (R-Tile protocol)
    dut->rx_hcrdt_init_ack = dut->rx_hcrdt_init;
    dut->rx_dcrdt_init_ack = dut->rx_dcrdt_init;
    dut->clk = 0;
    dut->eval();
    dut->clk = 1;
    dut->eval();
    cycle++;
  }

  void tick_n(int n) {
    for (int i = 0; i < n; i++)
      tick();
  }

  // Hold the request beat driven on rx_st_* (rx_st_req = 1) until the DUT
  // takes it: rx_st_ready depends on the beat (v8: CplD and data beats are
  // taken in any state, requests only while TX idles)
  void rx_request_taken() {
    dut->rx_st_req = 1;
    for (int t = 0; t < 10000; t++) {
      dut->clk = 0;
      dut->eval();
      bool taken = dut->rx_st_ready;
      tick();
      if (taken)
        break;
    }
    dut->rx_st_req = 0;
  }

  void reset() {
    dut->rst_n = 0;
    dut->rx_st_hvalid = 0;
    dut->rx_st_dvalid = 0;
    dut->rx_st_sop = 0;
    dut->rx_st_eop = 0;
    dut->rx_st_req = 0;
    dut->tx_st_ready = 1;
    // Clear header and data
    for (int i = 0; i < 4; i++)
      dut->rx_st_hdr[i] = 0;
    for (int i = 0; i < 8; i++)
      dut->rx_st_data[i] = 0;
    tick_n(10);
    dut->rst_n = 1;
    tick_n(10);
    cycle = 0; // Reset cycle counter after reset
  }

  //=========================================================================
  // TLP Helpers
  // R-Tile header format: hdr[3]=DW0, hdr[2]=DW1, hdr[1]=DW2, hdr[0]=DW3
  //=========================================================================

  // Send MWr TLP (write to BAR)
  void send_mwr(uint64_t addr, uint64_t data, uint8_t tag = 0) {
    // Wait for rx_st_ready
    while (!dut->rx_st_ready)
      tick();

    // DW0: fmt=011 (4DW+data), type=00000 (MWr), length=2
    dut->rx_st_hdr[3] = (0b011 << 29) | (0b00000 << 24) | 2;
    // DW1: requester ID, tag, lastBE, firstBE
    dut->rx_st_hdr[2] = (0x0100 << 16) | (tag << 8) | 0xFF;
    // DW2: addr[63:32]
    dut->rx_st_hdr[1] = (addr >> 32) & 0xFFFFFFFF;
    // DW3: addr[31:2]
    dut->rx_st_hdr[0] = addr & 0xFFFFFFFC;

    // Data
    dut->rx_st_data[0] = data & 0xFFFFFFFF;
    dut->rx_st_data[1] = (data >> 32) & 0xFFFFFFFF;
    for (int i = 2; i < 8; i++)
      dut->rx_st_data[i] = 0;

    dut->rx_st_hvalid = 1;
    dut->rx_st_dvalid = 1;
    dut->rx_st_sop = 1;
    dut->rx_st_eop = 1;
    dut->rx_st_bar = 0;
    rx_request_taken();
    dut->rx_st_hvalid = 0;
    dut->rx_st_dvalid = 0;
    dut->rx_st_sop = 0;
    dut->rx_st_eop = 0;
  }

  // Send MRd TLP and wait for CplD, return data and cycles taken
  uint64_t send_mrd(uint64_t addr, uint8_t tag, uint64_t &cycles_taken) {
    // Wait for rx_st_ready
    while (!dut->rx_st_ready)
      tick();

    uint64_t start_cycle = cycle;

    // DW0: fmt=001 (4DW no data), type=00000 (MRd), length=2
    dut->rx_st_hdr[3] = (0b001 << 29) | (0b00000 << 24) | 2;
    // DW1: requester ID, tag, lastBE, firstBE
    dut->rx_st_hdr[2] = (0x0100 << 16) | (tag << 8) | 0xFF;
    // DW2: addr[63:32]
    dut->rx_st_hdr[1] = (addr >> 32) & 0xFFFFFFFF;
    // DW3: addr[31:2]
    dut->rx_st_hdr[0] = addr & 0xFFFFFFFC;

    dut->rx_st_hvalid = 1;
    dut->rx_st_dvalid = 0;
    dut->rx_st_sop = 1;
    dut->rx_st_eop = 1;
    dut->rx_st_bar = 0;
    rx_request_taken();
    dut->rx_st_hvalid = 0;
    dut->rx_st_sop = 0;
    dut->rx_st_eop = 0;

    // Wait for CplD
    int timeout = 1000;
    while (timeout-- > 0) {
      tick();
      if (dut->tx_st_hvalid && dut->tx_st_sop) {
        // Check it's a CplD for our tag
        uint32_t dw0 = dut->tx_st_hdr[3];
        uint32_t dw2 = dut->tx_st_hdr[1];
        uint8_t fmt = (dw0 >> 29) & 0x7;
        uint8_t type = (dw0 >> 24) & 0x1F;
        uint8_t cpl_tag = (dw2 >> 8) & 0xFF;

        if (fmt == 0b010 && type == 0x0A && cpl_tag == tag) {
          cycles_taken = cycle - start_cycle;
          uint64_t data =
              ((uint64_t)dut->tx_st_data[1] << 32) | dut->tx_st_data[0];
          return data;
        }
      }
    }
    cycles_taken = 0;
    return 0xDEADDEADDEADDEAD; // Timeout
  }

  // Simple read (no cycle tracking)
  uint64_t read64(uint64_t addr, uint8_t tag = 0x80) {
    uint64_t cycles;
    return send_mrd(addr, tag, cycles);
  }

  // Simple write
  void write64(uint64_t addr, uint64_t data) {
    send_mwr(addr, data, 0);
    tick_n(5); // Let it complete
  }

  //=========================================================================
  // Test Macros
  //=========================================================================
  void start_test(const char *name) {
    current_test = name;
    test_count++;
    printf("  Test: %s... ", name);
    fflush(stdout);
  }

  void pass() {
    pass_count++;
    printf("\033[32mPASS\033[0m\n");
  }

  void fail(const char *msg) {
    fail_count++;
    printf("\033[31mFAIL\033[0m - %s\n", msg);
  }

  bool check(bool condition, const char *msg) {
    if (!condition) {
      fail(msg);
      return false;
    }
    return true;
  }

  bool check_eq(uint64_t actual, uint64_t expected, const char *name) {
    if (actual != expected) {
      char buf[256];
      snprintf(buf, sizeof(buf), "%s: got 0x%lx, expected 0x%lx", name, actual,
               expected);
      fail(buf);
      return false;
    }
    return true;
  }

  //=========================================================================
  // Benchmark Utilities
  //=========================================================================
  void bench_start(const char *name) {
    current_test = name;
    printf("  Bench: %s... ", name);
    fflush(stdout);
  }

  void bench_record(const char *name, uint64_t cycles, uint64_t bytes = 0) {
    BenchResult r;
    r.name = name;
    r.cycles = cycles;
    r.bytes = bytes;
    r.latency_ns = cycles * CLOCK_NS;
    r.bandwidth_gbps =
        (bytes > 0 && cycles > 0)
            ? (double)bytes / (cycles * CLOCK_NS) // bytes per ns = GB/s
            : 0;
    bench_results.push_back(r);

    if (bytes > 0) {
      printf("%lu cycles (%.1f ns), %.2f GB/s\n", cycles, r.latency_ns,
             r.bandwidth_gbps);
    } else {
      printf("%lu cycles (%.1f ns)\n", cycles, r.latency_ns);
    }
  }

  //=========================================================================
  // Summary
  //=========================================================================
  void print_summary() {
    printf("\n========================================\n");
    printf("Results: %d/%d passed", pass_count, test_count);
    if (fail_count > 0) {
      printf(" (\033[31m%d failed\033[0m)", fail_count);
    }
    printf("\n");

    if (!bench_results.empty()) {
      printf("\nBenchmarks:\n");
      for (const auto &r : bench_results) {
        printf("  %-30s %6lu cycles %8.1f ns", r.name.c_str(), r.cycles,
               r.latency_ns);
        if (r.bandwidth_gbps > 0) {
          printf(" %6.2f GB/s", r.bandwidth_gbps);
        }
        printf("\n");
      }
    }
    printf("========================================\n");
  }

  bool all_passed() { return fail_count == 0; }
};

//=============================================================================
// Convenience macros
//=============================================================================
#define TEST_START(name) tf.start_test(name)
#define TEST_PASS()                                                            \
  do {                                                                         \
    tf.pass();                                                                 \
    return true;                                                               \
  } while (0)
#define TEST_FAIL(msg)                                                         \
  do {                                                                         \
    tf.fail(msg);                                                              \
    return false;                                                              \
  } while (0)
#define CHECK(cond, msg)                                                       \
  if (!tf.check(cond, msg))                                                    \
  return false
#define CHECK_EQ(actual, expected, name)                                       \
  if (!tf.check_eq(actual, expected, name))                                    \
  return false

#define BENCH_START(name) tf.bench_start(name)
#define BENCH_RECORD(name, cycles, bytes) tf.bench_record(name, cycles, bytes)
#define BENCH_RECORD_LAT(name, cycles) tf.bench_record(name, cycles, 0)

#endif // TEST_FRAMEWORK_H
