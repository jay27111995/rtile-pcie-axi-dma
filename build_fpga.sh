#!/usr/bin/env bash
# rtile-pcie-axi-dma FPGA build script (Intel Agilex 7 R-Tile)

set -o pipefail

if [ $# -lt 1 ] || [ $# -gt 3 ]; then
  echo "Error: Missing required argument."
  echo "Usage: $0 <rev_id> [dma_data_width] [max_reads]"
  echo "Example: $0 0x01 512 8   (DMA AXI width 64..1024, default 512;"
  echo "         host reads in flight 1..64, power of 2, default 1)"
  exit 1
fi
if [[ ! $1 =~ ^0x[0-9a-fA-F][0-9a-fA-F]$ ]]; then
  echo "Error: Revision id must be 8-bit hex integer (e.g. 0x01)."
  exit 1
fi
revid=$1
dmaw=${2:-512}
case "${dmaw}" in
  64 | 128 | 256 | 512 | 1024) ;;
  *)
    echo "Error: DMA data width must be 64, 128, 256, 512 or 1024."
    exit 1
    ;;
esac
maxrd=${3:-1}
case "${maxrd}" in
  1 | 2 | 4 | 8 | 16 | 32 | 64) ;;
  *)
    echo "Error: host reads in flight must be 1, 2, 4, 8, 16, 32 or 64."
    exit 1
    ;;
esac

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
BUILD_DIR="${SCRIPT_DIR}/build"

echo "=========================================="
echo "rtile-pcie-axi-dma FPGA Build"
echo "Revision ID: ${revid}"
echo "DMA data width: ${dmaw}"
echo "Build dir: ${BUILD_DIR}"
echo "=========================================="

# Check for Quartus
if ! command -v quartus_sh &>/dev/null; then
  echo "Error: quartus_sh not found. Load Quartus environment first."
  echo "  source /path/to/quartus/settings64.sh"
  exit 1
fi

# Step 1: Setup build directory and copy RTL files
echo ""
echo "[Step 1/4] Setting up build directory..."
rm -rf "${BUILD_DIR}"
mkdir -p "${BUILD_DIR}"
cp "${SCRIPT_DIR}"/rtl/*.sv "${BUILD_DIR}/"
cp "${SCRIPT_DIR}"/fpga/pcie_bridge.tcl "${BUILD_DIR}/"
cp "${SCRIPT_DIR}"/fpga/pcie_bridge.sdc "${BUILD_DIR}/"
cp "${SCRIPT_DIR}"/fpga/ddr_test.sdc "${BUILD_DIR}/"
cp "${SCRIPT_DIR}"/fpga/bridge_hw.tcl "${BUILD_DIR}/"
cp "${SCRIPT_DIR}"/fpga/axi_bridge_hw.sv "${BUILD_DIR}/"

cd "${BUILD_DIR}"

# Step 2: Configure and generate Qsys
echo "[Step 2/4] Generating Qsys..."
rm -f pcie_bridge.qsf
sed -i "s/__REVID__/${revid}/" pcie_bridge.tcl
qsys-script --script=pcie_bridge.tcl --export pcie_bridge.qsys

if [ ! -f pcie_bridge.qsys ]; then
  echo "Error: pcie_bridge.qsys was not generated"
  exit 1
fi

echo "[Step 3/4] Generating Verilog from Qsys..."
qsys-generate pcie_bridge.qsys --synthesis=VERILOG

if [ ! -d "ip/pcie_bridge" ]; then
  echo "Error: qsys-generate failed"
  exit 1
fi

# DDR4 channel 0: EMIF hard PHY (PHY-only) and calibration IP (docs/4-ddr4/spec.md)
mkdir -p ip/ddr
cp "${SCRIPT_DIR}"/fpga/ip/ddr/*.ip ip/ddr/
for ip in emif_phy emif_cal; do
  if ! qsys-generate "ip/ddr/${ip}.ip" --synthesis=VERILOG --part=AGIB027R29A1E1VB; then
    echo "Error: generating ${ip} failed"
    exit 1
  fi
done

# Step 4: Quartus compile
echo "[Step 4/4] Running Quartus compilation..."
rm -f pcie_bridge.qsf
cp "${SCRIPT_DIR}/fpga/pcie_bridge.qsf" pcie_bridge.qsf
echo "set_global_assignment -name VERILOG_MACRO \"DMA_DATA_W=${dmaw}\"" >>pcie_bridge.qsf
echo "set_global_assignment -name VERILOG_MACRO \"DMA_MAX_RD=${maxrd}\"" >>pcie_bridge.qsf

if ! quartus_sh --flow compile pcie_bridge; then
  echo "Error: Quartus compilation failed"
  exit 1
fi

# Package output
gitdesc=$(git -C "${SCRIPT_DIR}" describe --dirty --always --abbrev=7 2>/dev/null || echo "unknown")
output=output_files/pcie_bridge.sof
md5=$(md5sum "${output}" | cut -d ' ' -f1)
final="pcie-bridge-revid-${revid}-w${dmaw}-rd${maxrd}-git-${gitdesc}-md5-${md5}.sof"
cp "${output}" "${final}"
cp "${final}" "${SCRIPT_DIR}/"

echo ""
echo "=========================================="
echo "Build complete: ${final}"
echo "=========================================="
echo ""
echo "To program FPGA:"
echo "  quartus_pgm -c 1 -m JTAG -o \"p;${final}\""
