#!/bin/bash
# Waveforms for the docs from simulation: dump the tb_rtile tests the
# configs use (TB_VCD_TEST), then WaveDrom JSON from each *.cfg.json.
# Needs Verilator; render.sh turns the JSON into SVG.
#   docs/wave/gen.sh && docs/wave/render.sh
set -e
cd "$(dirname "$0")"
here=$(pwd)
mkdir -p vcd
cd ../../tb
DMA_RD=8 ./run.sh >/dev/null
for t in 32 33; do
    TB_VCD_TEST=$t ./obj_dir/tb_rtile >/dev/null
    mv pcie_axi_tb.vcd "$here/vcd/t$t.vcd"
done
cd "$here"
python3 vcd2wave.py ./*.cfg.json
