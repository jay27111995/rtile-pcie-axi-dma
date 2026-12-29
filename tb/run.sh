#!/bin/bash
set -e
cd "$(dirname "$0")"
rm -rf obj_dir

# DMA datapath width: DMA_W=64|128|256|512|1024 ./run.sh (default 512);
# host reads in flight: DMA_RD=1|2|...|64 (default 1)
verilator --cc --exe --build --trace --top-module top -GDMA_DATA_W=${DMA_W:-512} -GDMA_MAX_RD=${DMA_RD:-1} --unroll-count 256 \
    -Wno-fatal -Wno-UNUSEDSIGNAL -Wno-UNUSEDPARAM -Wno-CASEINCOMPLETE -Wno-WIDTHEXPAND -Wno-UNOPTFLAT \
    -I../rtl \
    ../rtl/rtile_pkg.sv \
    ../rtl/bar0_regs_pkg.sv \
    ../rtl/rtile_crdt.sv \
    ../rtl/axi_ram.sv \
    ../rtl/dma_engine.sv \
    ../rtl/pcie_axi_bridge.sv \
    ../rtl/msix_table.sv \
    ../rtl/pcie_status.sv \
    ../rtl/ddr_test.sv \
    ../rtl/ddr_axi.sv \
    ../rtl/ddr4_ctrl.sv \
    ../rtl/top.sv \
    tb_rtile.cpp \
    -o tb_rtile

./obj_dir/tb_rtile
