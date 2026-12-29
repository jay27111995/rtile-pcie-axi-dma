#!/bin/bash
set -e
cd "$(dirname "$0")"

echo "Building sim_server (co-simulation server)..."

# Verilate the SAME top that goes into the bitstream: the R-Tile wrapper
# (fpga/axi_bridge_hw.sv) around the core, with the file list used by
# fpga/bridge_hw.tcl. Uses its own obj dir so other testbenches can't clash.
OBJ=obj_dir_sim_server
rm -rf "$OBJ"
# DMA datapath width: DMA_W=64..1024 ./build_sim_server.sh (default 512);
# host reads in flight: DMA_RD=1..64 (default 1)
verilator --cc --exe -Wall -Wno-fatal --top-module axi_bridge_hw +define+DMA_DATA_W=${DMA_W:-512} +define+DMA_MAX_RD=${DMA_RD:-1} \
    -I../rtl \
    ../rtl/rtile_pkg.sv \
    ../rtl/bar0_regs_pkg.sv \
    ../rtl/rtile_crdt.sv \
    ../rtl/axi_ram.sv \
    ../rtl/dma_engine.sv \
    ../rtl/pcie_axi_bridge.sv \
    ../rtl/pcie_sniffer.sv \
    ../rtl/axi_sniffer.sv \
    ../rtl/msix_table.sv \
    ../rtl/pcie_status.sv \
    ../rtl/ddr_test.sv \
    ../rtl/ddr_axi.sv \
    ../rtl/ddr4_ctrl.sv \
    ../rtl/top.sv \
    ../rtl/rx_seg_fifo.sv \
    ../rtl/tx_rl_adapter.sv \
    ../fpga/axi_bridge_hw.sv \
    sim_server.cpp \
    -CFLAGS "-I../../host/lib -O2 -fno-strict-aliasing" \
    --Mdir "$OBJ"

# -fno-strict-aliasing: GCC 8.5 (RHEL8 default) at -O2 miscompiles this
# Verilator 5.024 model (it never leaves reset; UBSan-clean, fine with GCC 13
# and at -O1). Harmless for newer compilers.

# Build
make -s -C "$OBJ" -f Vaxi_bridge_hw.mk

# Replace the executable atomically (works even if an old server still runs)
cp "$OBJ/Vaxi_bridge_hw" sim_server.new
mv -f sim_server.new sim_server

echo ""
echo "Build complete: sim_server"
echo ""
echo "Usage:"
echo "  ./sim_server [-v] [-s socket_path] [model options, see -h]"
echo ""
echo "Then in another terminal:"
echo "  cd ../host && ./dump_debug sim test"
