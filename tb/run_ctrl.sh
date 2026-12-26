#!/bin/bash
set -e
cd "$(dirname "$0")"

echo "Building ddr4_ctrl testbench..."
rm -rf obj_dir_ctrl
verilator --cc --exe -Wall -Wno-fatal --top-module ddr4_ctrl \
	--Mdir obj_dir_ctrl \
	-I../rtl ../rtl/ddr4_ctrl.sv tb_ctrl.cpp

make -s -C obj_dir_ctrl -f Vddr4_ctrl.mk

echo "Running testbench..."
# afi_wlat 2 (hardware), 1 and 3
for w in 2 1 3; do
	./obj_dir_ctrl/Vddr4_ctrl "$w"
done
