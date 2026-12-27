#!/bin/bash
# Test AXI RAM with burst support
set -e
cd "$(dirname "$0")"

echo "=== Testing AXI RAM Burst ==="
echo ""

rm -rf obj_dir_burst

verilator --cc --exe --build \
    -Wno-fatal -Wno-UNUSEDSIGNAL -Wno-UNUSEDPARAM \
    --top-module axi_ram \
    -I../rtl \
    ../rtl/rtile_pkg.sv \
    ../rtl/axi_ram.sv \
    tb_axi_ram_burst.cpp \
    -CFLAGS "-std=c++17" \
    --Mdir obj_dir_burst \
    -o tb_axi_ram_burst

./obj_dir_burst/tb_axi_ram_burst
