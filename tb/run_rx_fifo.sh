#!/bin/bash
# Unit test for rtl/rx_seg_fifo.sv (lossless R-Tile RX segment FIFO)
set -e
cd "$(dirname "$0")"
OBJ=obj_dir_rx_fifo
rm -rf "$OBJ"
verilator --cc --exe --build -Wall -Wno-fatal --top-module rx_seg_fifo \
    ../rtl/rtile_pkg.sv ../rtl/rx_seg_fifo.sv tb_rx_seg_fifo.cpp \
    -CFLAGS "-O2" --Mdir "$OBJ" -o tb_rx_seg_fifo >"$OBJ.build.log" 2>&1 ||
    {
        cat "$OBJ.build.log"
        exit 1
    }
./"$OBJ"/tb_rx_seg_fifo
