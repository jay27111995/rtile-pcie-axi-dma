//=============================================================================
// sim_device.cpp - Simulation backend: sim_server over a UNIX socket
//
// Same interfaces as the hardware backend:
//   Bar       -> SIM_CMD_READ32/64, WRITE32/64 (1-DW / 2-DW TLPs in the sim)
//   DmaBuffer -> simulated host memory (SIM_CMD_DMA_MAP/READ/WRITE)
//   Msix      -> the tool side of what the kernel does on hardware: program
//                the design's MSI-X table, then wait for messages
//                (SIM_CMD_IRQ_WAIT)
// Socket: $PCIE_SIM_SOCKET or SIM_SOCKET_PATH.
//=============================================================================
#include "bar0_regs.h" // generated: regs/gen_regs.py
#include "pcie_device.h"
#include "sim_protocol.h"

#include <algorithm>
#include <cerrno>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <sys/socket.h>
#include <sys/un.h>
#include <unistd.h>
#include <vector>

namespace pcie {
namespace {

// Design constants of the simulated FPGA (rtl/msix_table.sv, R-Tile IP)
constexpr uint32_t kMsixTable = BAR0_MSIX_BASE;
constexpr uint32_t kMsixPba = BAR0_MSIX_PBA;
constexpr unsigned kMsixVectors = 4;
constexpr uint32_t kMsiAddr = 0xFEE00000u; // x86 MSI window
constexpr uint32_t kMsiDataBase = 0x00004020u;
constexpr uint64_t kSimBarSize = 4u << 20; // 4 MB, as the bitstream
constexpr uint64_t kCyclesPerUs = 500;     // 500 MHz
constexpr uint64_t kMaxWaitCycles = 2000000;

class SimLink {
public:
  explicit SimLink(const std::string &path) {
    mFd = socket(AF_UNIX, SOCK_STREAM, 0);
    if (mFd < 0)
      throw Error(std::string("sim: socket: ") + strerror(errno));
    struct sockaddr_un a = {};
    a.sun_family = AF_UNIX;
    strncpy(a.sun_path, path.c_str(), sizeof(a.sun_path) - 1);
    if (::connect(mFd, (struct sockaddr *)&a, sizeof(a)) < 0) {
      int e = errno;
      close(mFd);
      throw Error("sim: cannot connect to sim_server at " + path + ": " +
                  strerror(e) + " (start it with: cd tb && ./sim_server)");
    }
  }
  ~SimLink() { close(mFd); }

  SimResponse call(uint32_t cmd, uint64_t offset_or_iova, uint64_t data = 0,
                   uint32_t extra = 0) {
    SimRequest req = {};
    req.cmd = cmd;
    req.offset = (uint32_t)offset_or_iova;
    req.reserved[0] = (uint32_t)(offset_or_iova >> 32);
    req.reserved[1] = extra;
    req.data = data;
    if (write(mFd, &req, sizeof(req)) != (ssize_t)sizeof(req))
      throw Error(std::string("sim: send: ") + strerror(errno));
    SimResponse resp;
    if (read(mFd, &resp, sizeof(resp)) != (ssize_t)sizeof(resp))
      throw Error("sim: connection to sim_server lost");
    return resp;
  }

private:
  int mFd = -1;
};

class SimBar : public Bar {
public:
  explicit SimBar(SimLink &l) : mL(l) {}
  uint32_t read32(uint64_t off) override {
    return (uint32_t)ok(mL.call(SIM_CMD_READ32, off), "read32").data;
  }
  uint64_t read64(uint64_t off) override {
    return ok(mL.call(SIM_CMD_READ64, off), "read64").data;
  }
  void write32(uint64_t off, uint32_t v) override {
    ok(mL.call(SIM_CMD_WRITE32, off, v), "write32");
  }
  void write64(uint64_t off, uint64_t v) override {
    ok(mL.call(SIM_CMD_WRITE64, off, v), "write64");
  }
  uint64_t size() const override { return kSimBarSize; }

private:
  static SimResponse ok(SimResponse r, const char *what) {
    if (r.status != SIM_OK)
      throw Error(std::string("sim: ") + what + " failed, status " +
                  std::to_string(r.status));
    return r;
  }
  SimLink &mL;
};

class SimDmaBuffer : public DmaBuffer {
public:
  SimDmaBuffer(SimLink &l, size_t size, uint64_t iova)
      : mL(l), mSize((size + 7) & ~size_t(7)), mIova(iova) {
    if (!iova)
      throw Error("sim: DMA buffer needs an explicit IOVA");
    if (mL.call(SIM_CMD_DMA_MAP, iova, mSize).status != SIM_OK)
      throw Error("sim: DMA map failed");
  }
  ~SimDmaBuffer() override { mL.call(SIM_CMD_DMA_UNMAP, mIova); }
  uint64_t iova() const override { return mIova; }
  size_t size() const override { return mSize; }
  uint64_t read64(size_t off) override {
    return mL.call(SIM_CMD_DMA_READ, mIova + off).data;
  }
  void write64(size_t off, uint64_t v) override {
    mL.call(SIM_CMD_DMA_WRITE, mIova + off, v);
  }
  void fill(uint64_t v) override {
    for (size_t off = 0; off < mSize; off += 8)
      write64(off, v);
  }
  void *data() override { return nullptr; }
  void flush() override {}
  bool waitChange(size_t off, uint64_t old, int timeout_us,
                  uint64_t *now) override {
    uint32_t budget = (uint32_t)std::min<uint64_t>(
        (uint64_t)std::max(timeout_us, 1) * kCyclesPerUs, kMaxWaitCycles);
    SimResponse r = mL.call(SIM_CMD_MEM_WAIT, mIova + off, old, budget);
    if (r.status != SIM_OK)
      return false;
    mLastCycle = r.data;
    if (now)
      *now = read64(off);
    return true;
  }
  uint64_t lastSimCycle() const override { return mLastCycle; }

private:
  SimLink &mL;
  size_t mSize;
  uint64_t mIova;
  uint64_t mLastCycle = 0;
};

class SimMsix : public Msix {
public:
  SimMsix(SimLink &l, Bar &bar) : mL(l), mBar(bar) {}

  MsixLayout layout() override {
    MsixLayout m;
    m.present = true;
    m.count = kMsixVectors;
    m.table_off = kMsixTable;
    m.pba_off = kMsixPba;
    return m;
  }

  // What Linux does: mask, program address/data with 32-bit writes, unmask
  void enable(unsigned n) override {
    if (n == 0 || n > kMsixVectors)
      throw Error("sim MSI-X: " + std::to_string(n) + " vector(s) requested");
    for (unsigned v = 0; v < n; v++) {
      uint32_t e = kMsixTable + v * 16;
      mBar.write32(e + 12, 1);
      mBar.write32(e + 0, kMsiAddr);
      mBar.write32(e + 4, 0);
      mBar.write32(e + 8, kMsiDataBase + v);
      mBar.write32(e + 12, 0);
      uint32_t lo = mBar.read32(e + 0), dat = mBar.read32(e + 8);
      if (lo != kMsiAddr || dat != kMsiDataBase + v || mBar.read32(e + 12))
        throw Error("sim MSI-X: table readback mismatch, vector " +
                    std::to_string(v));
    }
    mCount.assign(n, 0);
  }

  void disable() override {
    for (unsigned v = 0; v < mCount.size(); v++)
      mBar.write32(kMsixTable + v * 16 + 12, 1);
    mCount.clear();
  }

  bool enabled() const override { return !mCount.empty(); }

  uint64_t wait(unsigned vec, int timeout_us, bool /*spin*/) override {
    check(vec);
    uint64_t budget = std::min<uint64_t>(
        (uint64_t)std::max(timeout_us, 1) * kCyclesPerUs, kMaxWaitCycles);
    uint64_t start = mL.call(SIM_CMD_STATUS, 0).data;
    while (mCount[vec] == 0) {
      uint64_t now = mL.call(SIM_CMD_STATUS, 0).data;
      if (now - start >= budget)
        return 0;
      SimResponse r = mL.call(SIM_CMD_IRQ_WAIT, budget - (now - start));
      if (r.status != SIM_OK)
        return 0;
      uint32_t v = r.reserved - kMsiDataBase;
      if (v < mCount.size()) {
        mCount[v]++;
        mLastCycle = r.data;
      } else {
        fprintf(stderr, "sim MSI-X: unexpected message data 0x%08x\n",
                r.reserved);
      }
    }
    uint64_t n = mCount[vec];
    mCount[vec] = 0;
    return n;
  }

  void drain(unsigned vec) override {
    check(vec);
    mCount[vec] = 0;
  }

  uint64_t lastSimCycle() const override { return mLastCycle; }

private:
  void check(unsigned vec) const {
    if (vec >= mCount.size())
      throw Error("sim MSI-X vector " + std::to_string(vec) + " not enabled");
  }
  SimLink &mL;
  Bar &mBar;
  std::vector<uint64_t> mCount;
  uint64_t mLastCycle = 0;
};

class SimDevice : public Device {
public:
  SimDevice()
      : mLink(getenv("PCIE_SIM_SOCKET") ? getenv("PCIE_SIM_SOCKET")
                                        : SIM_SOCKET_PATH),
        mBar(mLink), mMsix(mLink, mBar) {
    printf("Connected to simulation server\n");
  }
  Bar &bar(unsigned index) override {
    if (index != 0)
      throw Error("sim: only BAR0 is modelled");
    return mBar;
  }
  std::unique_ptr<DmaBuffer> allocDma(size_t size, uint64_t iova) override {
    return std::make_unique<SimDmaBuffer>(mLink, size, iova);
  }
  Msix &msix() override { return mMsix; }
  std::string backend() const override { return "sim"; }
  bool isSim() const override { return true; }
  uint64_t simCycle() override { return mLink.call(SIM_CMD_STATUS, 0).data; }

private:
  SimLink mLink;
  SimBar mBar;
  SimMsix mMsix;
};

} // namespace

std::unique_ptr<Device> openSimDevice() {
  return std::make_unique<SimDevice>();
}

} // namespace pcie
