#!/bin/bash
set -e
cd "$(dirname "$0")"

echo "Building ddr_test testbench..."
rm -rf obj_dir_ddr
# WIN_LOG2 12: the frequency window is 4096 core cycles (2^20 in hardware)
verilator --cc --exe -Wall -Wno-fatal --top-module ddr_test -GWIN_LOG2=12 \
    --Mdir obj_dir_ddr \
    -I../rtl ../rtl/bar0_regs_pkg.sv ../rtl/ddr_test.sv ../rtl/ddr_axi.sv ../rtl/ddr4_ctrl.sv tb_ddr.cpp

make -s -C obj_dir_ddr -f Vddr_test.mk

echo "Running testbench..."
./obj_dir_ddr/Vddr_test
