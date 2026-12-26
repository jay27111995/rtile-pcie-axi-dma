# 5.2 Debug: Micro-architecture

How the sniffers are built. Registers and entry formats are in the
[specification](spec.md).

## 5.2.1 Structure

| Module | File | Storage |
|--------|------|---------|
| `pcie_sniffer` | `rtl/pcie_sniffer.sv` | `trace_ram[DEPTH]` x 512 bits (M20K), `DEPTH` = 128 |
| `axi_sniffer` | `rtl/axi_sniffer.sv` | `trace_ram[DEPTH]` x 256 bits (M20K), `DEPTH` = 128 (slave) / 256 (master) |
| timestamp | `rtl/top.sv` | 32-bit counter on `rst_n_core` |

Each sniffer has its own reset chain (`rst_n_pcie_snf`, `rst_n_axi_snf`)
next to its RAM (recovery timing, [1.4](../1-overview.md#14-clocks-and-resets)).

## 5.2.2 Capture

### 5.2.2.1 PCIe sniffer

- The tapped signals are registered first (`*_q`, including the
  timestamp), so the capture decode starts from local flops (the R-Tile
  interface is far away).
- `capture_rx = running && !full && rx_hvalid_q`; `capture_tx = running
  && !full && tx_hvalid_q && !rx_hvalid_q` (RX wins a shared cycle).
- One registered 512-bit RAM write per captured TLP; `write_ptr`,
  `entry_count` and `full` update with it.
- The last RX and TX TLP are kept in registers on every `hvalid`,
  independent of `running`.

### 5.2.2.2 AXI sniffer

- One entry per handshake: AW, each W beat, B, AR, each R beat.
- Beat numbers count W and R beats within a burst (`wr_beat_num`,
  `rd_beat_num`).
- At most one entry per cycle, priority AW > W > B > AR > R: other
  handshakes in the same cycle are not recorded (for example an AW
  together with the previous burst's last W, or a C2H write beat in the
  same cycle as an R beat). The capture is for debugging single
  transfers, not a complete record under full load.

## 5.2.3 Readout

Pipelined BAR read (timing):

| Cycle | PCIe sniffer | AXI sniffer |
|-------|--------------|-------------|
| 1 | latch the address | latch the address |
| 2 | register select or RAM address (`(addr - 0x100) >> 6`) | register select or RAM address (`(addr - 0x040) >> 5`) |
| 3 | RAM read | RAM read |
| 4 | QW select from the 512-bit word | QW select from the 256-bit word |
| 5 | `rvalid` | `rvalid` |

## 5.2.4 Known issues

- PCIe sniffer entries 124-127 lie past the 8 KB window (spec 5.1.3.2).
- The AXI sniffer did not capture reliably in tight BAR loops (works in
  `test_rw`, not in the `latency` loop); not investigated
  ([8.6](../8-build-and-bringup.md#86-known-issues)).

## 5.2.5 Verification

| Feature | Test |
|---------|------|
| PCIe sniffer control, last RX / TX | `tb_rtile` 11 |
| AXI slave sniffer | `tb_rtile` 12 |
| AXI master sniffer with burst fields | `tb_rtile` 13 |
| Debug register read | `tb_rtile` 3 |
| Trace decode in the host tool | co-sim `dump_debug sim test`, hardware `dump_debug test` |
