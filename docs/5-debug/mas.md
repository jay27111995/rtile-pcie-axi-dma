# 5.2 Debug: Micro-architecture

How the sniffers are built. Registers and entry formats are in the
[specification](spec.md).

## 5.2.1 Structure

| Module | File | Storage |
|--------|------|---------|
| `pcie_sniffer` | `rtl/pcie_sniffer.sv` | `trace_ram[DEPTH]` x 512 bits (M20K), `DEPTH` = 124 (at most 124 fit the 8 KB window; checked at elaboration) |
| `axi_sniffer` | `rtl/axi_sniffer.sv` | `trace_ram[DEPTH]` x 256 bits (M20K), `DEPTH` = 128 (slave) / 254 (master, the most that fit the 8 KB window; an elaboration check rejects more) |
| timestamp | `rtl/top.sv` | 32-bit counter on `rst_n_core` |

Each sniffer has its own reset chain (`rst_n_pcie_snf`, `rst_n_axi_snf`)
next to its RAM (recovery timing, [1.4](../1-overview.md#14-clocks-and-resets)).

## 5.2.2 Capture

### 5.2.2.1 Event queue (both sniffers)

```mermaid
flowchart LR
    TAP["tapped signals"] --> REG["snoop registers<br/>handshakes, fields, timestamp"]
    REG --> EV["events of the cycle<br/>(up to 2 stored)"]
    EV --> Q["event queue<br/>4 entries, registers"]
    Q -->|"one per cycle"| RAM["trace RAM (M20K)<br/>address + data registered"]
    EV -->|"no room"| LOST[lost_count]
```

- The tapped signals are registered first (handshakes as valid && ready,
  fields, timestamp), so the capture logic starts from local flops.
- Up to two events of one cycle are pushed into a 4-entry queue in
  registers; one entry per cycle is written to the trace RAM, with the
  RAM address registered together with the data.
- No pop once `full` (the pointer would wrap onto entry 0); the queue is
  emptied then.
- The slot write enables use only registers (event flags and the queue
  count, room counted before this cycle's pop, so one entry
  conservative); a slot written without a push is free and overwritten
  later (build 0x3D: `full` -> queue data enables failed by 0.013 ns).
- Anything that finds no room counts in `lost_count`. In this design at
  most two events coincide (AW with W, or an RX with a TX TLP) and bursts
  leave idle cycles to drain, so it stays 0; tests check it.

### 5.2.2.2 PCIe sniffer

- RX event: header beat taken (`rx_st_hvalid && rx_st_ready`); TX event:
  first beat taken (`tx_st_hvalid && tx_st_ready`). Before build 0x3D the
  capture used `hvalid` alone and recorded a TLP once per cycle while the
  bridge held `ready` low, filling the trace with copies of one request.
- The last RX and TX TLP are kept in registers on every such handshake,
  independent of `running`.

### 5.2.2.3 AXI sniffer

- Events: AW, each W beat, B, AR, each R beat, in this order per cycle.
- Burst tracking: the W beat address is the AW address + 8 x beat; a W in
  the same cycle as its AW uses that AW (beat 0). Same for AR / R.
- Before build 0x3D: one event per cycle (the W of every BAR write, which
  comes with its AW, was lost), and the RAM was written at `write_ptr +
  1` (entry 0 stayed empty, the last event was never readable).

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

None open. Fixed in build 0x3D: AXI sniffers lost same-cycle events and
had an off-by-one RAM address; the PCIe sniffer recorded a held TLP every
cycle and its entries 124-127 were outside the BAR window. The earlier
report "AXI sniffer does not capture reliably in tight BAR loops" matches
the lost W beats.

## 5.2.5 Verification

| Feature | Test |
|---------|------|
| PCIe sniffer control; fill with 160 TLPs: stops full at 124, last entry readable, RX / TX alternate | `tb_rtile` 11 |
| AXI slave sniffer: RAM write and DMA register write (AW + W in one cycle) each as AW, W with data and strobe, B; entry 0 real; lost 0 | `tb_rtile` 12 |
| AXI master sniffer: 8 B C2H is exactly AW, W, B; lost 0 | `tb_rtile` 13 |
| Debug register read | `tb_rtile` 3 |
| Trace decode in the host tool | co-sim `dump_debug sim test`, hardware `dump_debug test` |
