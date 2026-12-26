# B. Design History: TLP Sizes and Credits

How the bridge went from fixed 32 B TLPs to exact-length TLPs of up to
512 B with TX credit checks (v4, v5). Current behavior is in the
[bridge specification](../2-pcie-bridge/spec.md).

## B.1 Variable-length TLPs (v4, build 0x1D)

Moving the bridge from fixed 32 B single-beat TLPs to exact-length TLPs of
1 byte up to 128 B (four 256-bit segments), with byte-exact strobes. Rules
in [2.3 TLP Rules](../2-pcie-bridge/tlp-rules.md).

### B.1.1 Why

| Before (up to build 0x1C) | Consequence |
|-------|-------------|
| TX: one 256-bit beat per TLP | max 32 B payload per MWr/MRd/CplD |
| RX: each segment is a whole TLP (`rx_seg_fifo`) | a CplD longer than one segment cannot be received |
| DMA host bursts capped at 4 beats, lengths rounded up to 8 B, strobes forced to `0xFF`, byte enables `F/F` | H2C 4 KB = 128 reads of 32 B (~88 us); odd lengths overwrite bytes |
| BAR read completions are 32 B chunks | violates the RCB rule for reads over 32 B (see below) |

### B.1.2 Decisions

1. **TLP split rule (DMA engine):** a chunk is `min(burst_len, beats left, beats to the next 4 KB host boundary, align64 ? beats to the next 64 B boundary : -)` beats of 8 B; `burst_len` defaults to 16 (128 B). Max TLP size is 128 B for this phase (one cycle across st0-st3); 256/512 B later (multi-cycle).
2. **Alignment (optional, to be measured):** `ctrl[4]` (`align64`) ends the first TLP on a 64 B boundary so later TLPs cover whole cache lines (full-line writes; reads complete as whole RCB blocks). It costs one extra small TLP, so it is a switch, not a rule, and off by default.
3. **Strobes to byte enables:** the DMA engine passes first/last-beat strobes; the bridge turns them into First/Last DW BE and the TLP length in DW. Both BEs are non-zero for lengths over 1 DW and contiguous by construction. The DMA length is byte-exact: no more rounding up to 8 B. `host_addr[2:0]` must equal `local_addr[2:0]` (no byte shifter); otherwise the start is refused with `status[2]` (error), done, and the error bit in the write-back record.
4. **RX path:** `rx_seg_fifo` passes every segment, including data-only continuation segments, as its own beat (one 256-bit beat per cycle to the core). The bridge counts the QWs of each CplD (`rx_len` on the header beat, then the rest on continuation beats) and of each request. A full TLP reassembly stage was not needed: the only multi-segment TLPs the bridge uses are CplDs for its own DMA reads. A BAR MWr longer than one segment still writes only its first 8 B and its continuation beats are ignored, as before (BAR writes over 8 B are not supported).
5. **TX path:** the core hands `tx_rl_adapter` one TLP with up to 1024 data bits; the adapter puts header, SOP and `hvalid` on st0 and sets `dvalid`/EOP on the segments the length needs. Valid is held from SOP to EOP because the whole TLP is in one cycle. Data credits are `ceil(len/16)`.
6. **BAR read completions:** split at the 64 B RCB (one CplD for a read inside one 64 B block, up to 16 DW). The 64 B AVX-512 read that hung the host on 0x0D had two candidate causes: the Lower Address bug (fixed in v3) and the RCB violation (fixed here, in v4); a 64 B read has not been retried on hardware since.
7. **Co-sim first:** the model implements the R-Tile segment rules and a TLP rule checker before any RTL changes, and returns host completions in random RCB-multiple splits (or whole), the full range the spec allows.

### B.1.3 Plan and status

| Step | Content | Status |
|------|---------|--------|
| 1 | Co-sim model: segment-accurate RX/TX, TLP checker (MPS, 4 KB, byte enables, RCB), random completion splitting, model unit test | **done** (`tb/rtile_model.h`, `run_rtile_model.sh`; existing RTL passes unchanged) |
| 2 | RX: `rx_seg_fifo` passes continuation segments, bridge consumes multi-segment CplD | **done** (`run_rx_fifo.sh` 6/6, modes with 1-4 segment TLPs) |
| 3 | TX: MWr/MRd/CplD up to 128 B across st0..st3, `tx_rl_adapter`, wrapper, BAR CplD RCB split | **done** |
| 4 | DMA engine: split rule, byte-exact lengths with strobes/BEs, 16-beat buffers, `align64`, misaligned refusal | **done** |
| 5 | Simulation tests: lengths 1, 3, 4, 8, 70, 72, 128, 130, 255, 4096 B; unaligned (same offset) and 4 KB-crossing transfers; bytes outside the range untouched; all completion split policies | **done** (`run.sh` tests 22-27, 27/27; co-sim with `-cplsplit 0/1/2` and `-txbp 30`: 0 rule / completion / RCB violations, 0 timeouts) |
| 6 | Build, hardware: n-1 first, odd and unaligned sizes, 64 B BAR read (with agreement), pinned measurements | **done** on 0x1D (v4) except the 64 B BAR read (not retried) and misaligned refusal (simulation only); results in [9.4.6](../9-performance.md#946-design-v4-build-0x1d-variable-length-tlps-up-to-128-b) |

Not in this phase: multiple outstanding reads, a wider AXI path (64-bit AXI
caps at 4 GB/s at 500 MHz), TLPs over 128 B (done in v5, below).

### B.1.4 Risks

- Timing: hold slack on 0x1C is +4 ps and this work touches the RX and TX
  paths; expect to add pipeline stages.
- RX reassembly is the likely source of bugs; the model must generate random
  segment starts, wraps and `dvalid` gaps.
- The single-beat path stays supported as a special case so the existing 21
  tests and the MSI-X / write-back paths keep working (they do, with tests 7,
  8, 9, 15 and 19 updated for RCB completions and 128 B TLPs).

## B.2 512 B TLPs and TX credits (v5, build 0x21)

### B.2.1 Decisions

1. **TLP size 512 B** (64 beats of 8 B): DMA `burst_len` 1-64, default 64.
   The split rule is unchanged (4 KB, optional align64).
2. **TX in beats:** the bridge hands `tx_rl_adapter` one 1024-bit beat
   per handshake; a 512 B TLP is 4 beats (first with header and SOP, last
   with EOP). The adapter is a store-and-forward beat FIFO (8 beats, two
   512 B TLPs): a TLP only starts on the link when all its beats are
   buffered, so valid only drops between SOP and EOP when readyLatency
   forbids a beat (`tx_st_ready` was low), which UG 4.3.1.4.1 allows.
   Rejected: building the whole TLP in one 4096-bit transfer (width), and
   streaming beats as the AXI data arrives (valid would drop while the IP
   is ready).
3. **Credit check in the TX arbiter (bridge)**, not in the adapter: a
   source (MRd, MWr, MSI-X, BAR CplD) is only picked when its type has the
   credits, so a P TLP waiting for credits does not block an MRd. Credits
   are taken when the TLP is handed to the adapter (a few cycles before the
   IP sees it, which is conservative).
   The checks are registered: on build 0x1E the combinational compare
   (MWr geometry -> data credits -> source select -> `rx_st_ready` -> the
   64-entry read buffer enables) failed setup by 0.576 ns. The registered
   checks use a worst-case need from stable values (MWr ceil(beats / 2),
   CplD 4) and no source is picked in the two cycles after a `tx_use`, until
   the counters have taken it; the exact need is still what is consumed.
4. **Before TX credit init has finished** a type's TLPs are allowed and
   counted (`0x48`): blocking them would also block BAR read completions if
   the IP never ran the init, leaving no way to read the debug registers.
5. **Re-init** (init high again after it finished) restarts that type's
   tracking (UG 4.3.1.2.2 allows it when both sides are idle).
6. **Debug registers** `0x40` (per type: init done, infinite, header and
   data credits held) and `0x48` (TLPs sent before credit init), shown by
   `dma_test credits`.
7. **Model first:** `rtile::TxCredits` (IP side) runs the init protocol,
   grants finite or infinite credits, returns them after a delay and flags
   any TLP started without enough credits (sim_server `-txcrdt H D`,
   tb_rtile test 30).

### B.2.2 Plan and status

| Step | Content | Status |
|------|---------|--------|
| 1 | Model: TX credits (init, packed counts, infinite, release), TLP checker limit 512 B | **done** (`run_rtile_model.sh` 44/44; with tight credits the v4 RTL is flagged: CPL TLPs without a header credit) |
| 2 | RTL: `rtile_crdt` P/NP/CPL tracking, bridge credit-gated arbiter, 64-beat MRd/MWr buffers, multi-beat MWr, `tx_rl_adapter` store-and-forward, DMA 64-beat chunks, registers 0x40/0x48 | **done** |
| 3 | Tests: `run_crdt.sh` (13), `tb_rtile` tests 28-30 (512 B TLPs and `burst_len`, TX backpressure inside multi-beat TLPs, finite credits with re-init), co-sim with finite credits and backpressure | **done** (30/30; mutation with the credit check removed is caught by test 30) |
| 4 | Build, hardware: n-1 with `burst_len` 16 (v4) and 4 (v3), then 512 B; `dma_test credits` to see what the root port grants; measure 128 B vs 512 B | **done** on 0x21 (0x1E-0x20 failed timing); root port grants finite P / NP, infinite CPL; results in [9.4.7](../9-performance.md#947-design-v5-build-0x21-512-b-tlps-tx-credit-checks) |

Timing: 0x21 meets setup with 0.000 ns slack (worst path: RX FIFO output
to the read buffer write mask). The next RTL change will likely need
another pipeline stage.
