//=============================================================================
// pcie_device.h - Host access to the FPGA: BARs, DMA buffers, MSI-X
//
// One interface, two families of backends:
//   * Hardware: vfio-pci. DMA mappings through iommufd (/dev/iommu +
//     /dev/vfio/devices/vfioN, default) or the legacy VFIO type1 container
//     (/dev/vfio/vfio + group), chosen automatically or with
//     PCIE_IOMMU=iommufd|container.
//   * Simulation: sim_server over a UNIX socket (device spec "sim").
//
// Tools are written once against pcie::Device and run unchanged on both.
// Errors are reported as pcie::Error (std::runtime_error) with the failing
// operation and errno.
//=============================================================================
#pragma once

#include <cstddef>
#include <cstdint>
#include <memory>
#include <stdexcept>
#include <string>

namespace pcie {

class Error : public std::runtime_error {
public:
  using std::runtime_error::runtime_error;
};

//-----------------------------------------------------------------------------
// Bar - memory-mapped BAR. 32-bit accesses become 1-DW TLPs, 64-bit 2-DW.
//-----------------------------------------------------------------------------
class Bar {
public:
  virtual ~Bar() = default;
  virtual uint32_t read32(uint64_t off) = 0;
  virtual uint64_t read64(uint64_t off) = 0;
  virtual void write32(uint64_t off, uint32_t v) = 0;
  virtual void write64(uint64_t off, uint64_t v) = 0;
  virtual uint64_t size() const = 0;
};

//-----------------------------------------------------------------------------
// DmaBuffer - host memory mapped for device DMA at a fixed IOVA.
// Unmapped from the IOMMU and freed on destruction.
//-----------------------------------------------------------------------------
class DmaBuffer {
public:
  virtual ~DmaBuffer() = default;
  virtual uint64_t iova() const = 0;
  virtual size_t size() const = 0;
  virtual uint64_t read64(size_t off) = 0; // HW and sim
  virtual void write64(size_t off, uint64_t v) = 0;
  virtual void fill(uint64_t v) = 0;
  virtual void *data() = 0; // CPU pointer (hardware only, nullptr in sim)
  // Poll the QW at off until it differs from old (e.g. a completion record
  // written by the device). Busy-polls CPU memory on hardware. Returns
  // false on timeout; *now = new value.
  virtual bool waitChange(size_t off, uint64_t old, int timeout_us,
                          uint64_t *now) = 0;
  // Write back and invalidate the buffer's lines in the CPU caches, so the
  // device does not have to snoop them from this CPU's socket (hardware
  // only; no-op in the simulation). Used to measure NUMA/coherence effects.
  virtual void flush() = 0;
  // Sim only: cycle the last waitChange() saw the new value (0 on hardware)
  virtual uint64_t lastSimCycle() const { return 0; }
};

//-----------------------------------------------------------------------------
// MSI-X capability layout as advertised in config space
//-----------------------------------------------------------------------------
struct MsixLayout {
  bool present = false;
  unsigned count = 0; // table size (vectors)
  unsigned table_bar = 0;
  uint32_t table_off = 0;
  unsigned pba_bar = 0;
  uint32_t pba_off = 0;
};

//-----------------------------------------------------------------------------
// Msix - interrupt delivery to the tool (one eventfd per vector on HW)
//-----------------------------------------------------------------------------
class Msix {
public:
  virtual ~Msix() = default;
  virtual MsixLayout layout() = 0;
  // Enable vectors [0, n). The kernel (HW) or the sim backend programs the
  // MSI-X table. Callers should check layout() against the design first.
  virtual void enable(unsigned n) = 0;
  virtual void disable() = 0;
  virtual bool enabled() const = 0;
  // Wait for vector vec. Returns the number of messages signalled since the
  // last wait/drain (0 on timeout). spin = busy-poll (lowest latency).
  virtual uint64_t wait(unsigned vec, int timeout_us, bool spin = true) = 0;
  virtual void drain(unsigned vec) = 0;
  // Sim only: cycle the last message reached the host (0 on hardware)
  virtual uint64_t lastSimCycle() const { return 0; }
};

//-----------------------------------------------------------------------------
// Device
//-----------------------------------------------------------------------------
class Device {
public:
  virtual ~Device() = default;

  // spec: PCI BDF (e.g. "0000:01:00.0") or "sim" / "simulation".
  // Hardware: binds through vfio-pci and enables Memory Space + Bus Master.
  static std::unique_ptr<Device> open(const std::string &spec);

  virtual Bar &bar(unsigned index) = 0;
  virtual std::unique_ptr<DmaBuffer> allocDma(size_t size, uint64_t iova) = 0;
  virtual Msix &msix() = 0;

  // "iommufd", "vfio-container" or "sim"
  virtual std::string backend() const = 0;
  virtual bool isSim() const { return false; }
  // Sim only: current simulation cycle (0 on hardware)
  virtual uint64_t simCycle() { return 0; }
};

bool isSimSpec(const std::string &spec);

} // namespace pcie
