#!/usr/bin/env python3
"""Throughput charts for docs/9-performance.md from throughput.csv.

Writes dma4k.svg (4 KB DMA per design version), ddr.svg (DDR4 path,
bring-up sequencer vs. controller) and maxrd.svg (host reads in flight),
grouped bars on a log scale with the value on each bar.

Run from anywhere (needs matplotlib; on the dev host:
module load python/3.11.5 python/3.11-addons-matplotlib-3.9.0):
    python3 docs/perf/plot.py
"""
import csv
import os

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
COLORS = {"H2C": "#4C72B0", "C2H": "#DD8452", "sequencer": "#8C8C8C", "controller": "#55A868"}


def load():
    with open(os.path.join(HERE, "throughput.csv")) as f:
        rows = [r for r in csv.DictReader(line for line in f if not line.startswith("#"))]
    for r in rows:
        r["mbps"] = float(r["mbps"])
    return rows


def grouped(rows, series, title, ylabel, out, note, ylim, sub=None):
    groups = list(dict.fromkeys(r["group"] for r in rows))
    n = len(series)
    width = 0.8 / n
    fig, ax = plt.subplots(figsize=(max(9, 1.15 * len(groups)), 4.8))
    for i, s in enumerate(series):
        xs, ys = [], []
        for gi, g in enumerate(groups):
            v = [r["mbps"] for r in rows if r["group"] == g and r["direction"] == s]
            if v:
                xs.append(gi + (i - (n - 1) / 2) * width)
                ys.append(v[0])
        bars = ax.bar(xs, ys, width, label=s, color=COLORS[s])
        for b, y in zip(bars, ys):
            ax.annotate(f"{y:,.0f}", (b.get_x() + b.get_width() / 2, y), xytext=(0, 3),
                        textcoords="offset points", ha="center", va="bottom", fontsize=8)
    ax.set_yscale("log")
    ax.set_ylim(*ylim)
    ax.set_xticks(range(len(groups)))
    ax.set_xticklabels([f"{g}\n{sub[g]}" if sub else g for g in groups], fontsize=8)
    ax.set_ylabel(ylabel)
    ax.set_title(title, fontsize=11)
    ax.grid(axis="y", which="both", alpha=0.3)
    ax.set_axisbelow(True)
    ax.legend(fontsize=9, loc="upper left")
    fig.text(0.01, 0.01, note, fontsize=7, color="#555555")
    fig.tight_layout(rect=(0, 0.04, 1, 1))
    fig.savefig(os.path.join(HERE, out), format="svg", metadata={"Date": None})
    plt.close(fig)
    print("wrote", out)


def main():
    plt.rcParams["svg.hashsalt"] = "rtile-pcie-axi-dma"  # stable SVG ids
    rows = load()
    grouped([r for r in rows if r["chart"] == "dma4k"], ["H2C", "C2H"],
            "DMA 4 KB throughput per design version (write-back completion)", "MB/s (log scale)",
            "dma4k.svg",
            "9.4.8.2 / 9.4.13 / 9.4.14: one method per day; 32 B / 128 B TLPs on the 64-bit build via "
            "burst_len. H2C up to v6: one 512 B host read outstanding (~0.8 us each); v7: 32 in flight.",
            (10, 10000),
            sub={"v3: 32 B TLPs": "64-bit, 0x2F", "v4: 128 B TLPs": "64-bit, 0x2F",
                 "v5: 512 B TLPs": "64-bit, 0x2F", "v5: 256-bit": "512 B, 0x30",
                 "v5: 512-bit": "512 B, 0x2E", "v6: DDR4": "512-bit, 0x3E",
                 "v7: 32 reads": "512-bit, 0x4D", "v8: streaming": "512-bit, 0x57",
                 "v8: C2H ahead": "512-bit, 0x5B", "v8: RX + DDR4": "512-bit, 0x5F",
                 "v8: AW queue": "512-bit, 0x63"})
    grouped([r for r in rows if r["chart"] == "ddr"], ["sequencer", "controller"],
            "DDR4 path: bring-up sequencer (0x37) vs. controller (0x3C)", "MB/s (log scale)",
            "ddr.svg",
            "9.4.11: pattern test 8 GB on the FPGA; DMA 1 MB, NUMA-pinned. "
            "H2C is limited by the host read latency, not the DDR4.", (100, 100000))
    grouped([r for r in rows if r["chart"] == "maxrd"], ["H2C", "C2H"],
            "DMA to / from DDR4, 16 MB: host reads in flight", "MB/s (log scale)",
            "maxrd.svg",
            "9.4.12, 9.4.14-17: dma_test ddr 16 MB x 10, polled, NUMA-pinned, Gen4 x16. "
            "v8: H2C streams; C2H reads ahead from 0x5B; 0x63 at 256 MB x 3.",
            (100, 50000),
            sub={"1 read": "0x41", "8 reads": "0x42", "16 reads": "0x47", "32 reads": "0x4D",
                 "v8: 32 reads": "0x58", "v8: 64 reads": "0x57", "v8: C2H ahead": "64 reads, 0x5B",
                 "v8: RX + DDR4": "64 reads, 0x5F",
                 "v8: AW queue": "256 MB, 0x63"})


if __name__ == "__main__":
    main()
