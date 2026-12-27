# 5.1 Debug: Specification

Three sniffers record traffic into on-chip RAM for `dump_debug`
([7.3](../7-host-tools.md#73-dump_debug---debug-and-trace-tool)). They share one 32-bit timestamp (core
cycles, 2 ns), so traces from different points line up. How they are
built is in the [micro-architecture](mas.md).

## 5.1.1 Overview

| Sniffer | Module | BAR0 | Entries | Taps |
|---------|--------|------|---------|------|
| PCIe | `pcie_sniffer` | `0x2000-0x3FFF` | 124 x 64 B | RX TLPs out of `rx_seg_fifo` (header beats) and TX TLPs into `tx_rl_adapter` (first beat) |
| AXI slave | `axi_sniffer` | `0x4000-0x5FFF` | 128 x 32 B | the bridge's BAR AXI port (all BAR accesses) |
| AXI master | `axi_sniffer` | `0x6000-0x7FFF` | 256 x 32 B | the DMA engine's host port (lowest 64-bit lane) |

Common behavior:
- Capture runs between `start` and `stop`; it stops by itself when the
  buffer is full (`full`), no wrap-around.
- Each event is recorded once, when its handshake completes (valid and
  ready). Events of the same cycle are all recorded, in a fixed order,
  through a 4-entry event queue; an event that still cannot be stored is
  counted in `lost` (`0x030`), which stays 0 in this design.
- `clear` empties the buffer and resets the shared timestamp to 0 (a clear
  on any sniffer clears it for all).
- Reads of the trace are plain BAR reads of 64 bits; the sniffers add no
  back-pressure to the traffic they watch.

## 5.1.2 Control and status (all sniffers)

| Offset | Write | Read |
|--------|-------|------|
| `0x000` | [0] start, [1] stop, [2] clear | [0] running, [1] full |
| `0x008` | - | write pointer (next entry) |
| `0x010` | - | entries captured |
| `0x018` | - | PCIe: RX TLPs seen; AXI: AW transactions seen |
| `0x020` | - | PCIe: TX TLPs seen; AXI: AR transactions seen |
| `0x028` | - | current timestamp |
| `0x030` | - | lost events: not stored while running and not full (queue full, or more than 2 in one cycle on the AXI sniffers); cleared by `clear` |

## 5.1.3 PCIe sniffer

### 5.1.3.1 Extra registers

| Offset | Content |
|--------|---------|
| `0x040-0x06F` | last RX TLP: header (2 QWs), data (4 QWs), captured even when not running |
| `0x080-0x0AF` | last TX TLP, same layout |
| `0x100 + 64n` | trace entry n |

### 5.1.3.2 Trace entry (64 B)

| QW | Content |
|----|---------|
| 0-1 | header [127:0] |
| 2-5 | data [255:0] (first 32 B of the TLP) |
| 6 | `{31'b0, timestamp[31:0], dir}`, dir 0 = RX, 1 = TX |
| 7 | flags (sop, eop, valids, ready, bar) |

QW7 flags (bit 0 up): `rx_sop`, `rx_eop`, `rx_hvalid`, `rx_dvalid`,
`rx_bar[2:0]`, `rx_ready`, `tx_sop`, `tx_eop`, `tx_hvalid`, `tx_dvalid`,
`tx_ready`, as seen in the capture cycle.

One entry per TLP: RX when its header beat is taken from `rx_seg_fifo`,
TX when its first beat is taken by `tx_rl_adapter`. RX and TX of the same
cycle are both recorded, RX first. The 124 entries fill the window
exactly (`0x100 + 124 x 64 = 0x2000`).

## 5.1.4 AXI sniffers

### 5.1.4.1 Trace entry (32 B, from `0x040`)

| QW | Content |
|----|---------|
| 0 | `{24'b0, len[7:0], addr[31:0]}`: address and burst length (beats - 1) |
| 1 | data [63:0] |
| 2 | `{beat[15:0], timestamp[31:0], 16'b0}` |
| 3 | `{48'b0, last, channel, phase[1:0], strb_resp[7:0]}` |

| Channel | Phase | Event |
|---------|-------|-------|
| 0 (write) | 0 / 1 / 2 | AW / W beat / B |
| 1 (read) | 0 / 1 | AR / R beat |

`strb_resp` = write strobe (W) or response (B, R); `last` = `wlast` /
`rlast`. On the master sniffer the data is the lowest 64-bit lane of the
`DMA_DATA_W` beat and `len` counts beats of that width.

Events of one cycle are recorded in the order AW, W, B, AR, R. A W beat
in the same cycle as its AW (the bridge drives both together on BAR
writes) belongs to that AW: address = AW address, beat 0.

## 5.1.5 Timestamp

32-bit counter in `top`, +1 per core cycle (2 ns), wraps after 8.6 s,
cleared by any sniffer `clear`.
