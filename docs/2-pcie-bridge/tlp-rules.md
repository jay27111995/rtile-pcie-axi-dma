# 2.3 TLP Rules

The PCIe and R-Tile rules the bridge and the DMA engine follow, with
sources. What the design does with them is in the [specification](spec.md);
how the rules shaped the design over builds 0x1C-0x21 is in
[B. Design History](../appendix/b-design-history.md).

Sources: PCI Express Base Specification 6.0 ("PCIe 6.0" below, page
numbers of its PDF edition) and the R-Tile Avalon-ST IP User Guide
UG-20316 ("UG" below).

## 2.3.1 PCIe 6.0

| Rule | Where |
|------|-------|
| Length is an integral number of DW. Payload must not exceed MPS (512 B here). Receivers **must** check MPS; a violation is a Malformed TLP. Memory reads are limited by the read request size, not MPS. | 2.2.2, p.141-142 |
| A memory request must not cross a 4 KB boundary (address + length). Receivers *may* check; if they do, it is Malformed. The R-Tile IP checks ("Memory Address 4KB Boundary", UG p.188). | 2.2.7, p.162 |
| 1 DW: Last DW BE must be `0000`. Over 1 DW: First and Last DW BE must both be non-zero. | 2.2.5.1, p.149-150 |
| Non-contiguous byte enables only for 1 DW, or QW-aligned 2 DW. Otherwise (3 DW or more, non-aligned 2 DW) the enabled bytes must be contiguous with the data in between: First BE in `{1111,1110,1100,1000}`, Last BE in `{1111,0111,0011,0001}`. | 2.2.5.1, p.150-151 |
| Root complex RCB is 64 or 128 B (this host: 64 B, `lspci` LnkCtl). A read that does not cross an RCB boundary must be completed with **one** CplD containing all data. A read that crosses may be split: the first CplD ends at an RCB multiple (or the end), middle CplDs are RCB multiples, the last ends at the end of the request. CplDs return in increasing address order; Byte Count is the remaining bytes. Receivers may check; a violation is Malformed. | 2.3.1.1, p.214-215 |
| A completion must not carry more than the sender's MPS. Only bytes enabled in the request's First/Last BE are valid in the first/last DW. | 2.3.1.1, p.214-215 |
| In the first/last DW of read data only the enabled bytes are valid. | 2.3.1.1, p.215 |
| A completer that advertises 10-Bit Tag Completer Supported must accept tags up to 1023 and return all 10 bits: T9 in DW0 bit 23, T8 in DW0 bit 19, Tag[7:0] in the completion's DW2. A requester may use them once its 10-Bit Tag Requester Enable is set (the Linux PCI core sets it when the completer supports them). | 2.2.6.2 |
| A completion carries the same Traffic Class and Attr (No Snoop, Relaxed Ordering, IDO) as its request. | 2.2.9 |

## 2.3.2 R-Tile Avalon-ST, x16 double-width (UG 4.3.1)

| Rule | Where |
|------|-------|
| Four 256-bit data segments, four 128-bit header segments; header and data are separate buses. | Table 48-50 |
| A TLP spans segments in the order st0, st1, st2, st3, st0 (and continues into the next cycle). | 4.3.1.3.1, 4.3.1.4.1 |
| **TX:** a TLP may only start on st0 or st2. The segment that carries EOP is set by the TLP length; a TLP shorter than a segment ends in the segment where it started. Valid must not drop between SOP and EOP unless `tx_st_ready` deasserts (otherwise a bad LCRC can be sent). | 4.3.1.4.1 |
| **RX:** SOP can occur on any segment; up to three SOPs per cycle; `dvalid` may deassert between SOP and EOP, so data must be qualified every cycle. `rx_st_ready` must be treated as always high; flow control is by credits. | 4.3.1.3.1 |
| One data credit is 16 B; one header credit covers the header and optional prefix. | 4.3.1.2.1 |
| Up to 512 B MPS; up to 768 outstanding non-posted requests with 10-bit tags (256 with 8-bit). | UG 1, Table 4 |

Consequence: RX must handle a TLP that starts on any segment and wraps into the next cycle even if payloads are at most 128 B (for example a 128 B CplD starting on st2). TX can avoid wrapping by always starting on st0.

## 2.3.3 Size limits

| Limit | Value | Source |
|-------|-------|--------|
| PCIe Max_Payload_Size encodings | 128 B to 4096 B | PCIe 6.0 7.5.3.3, Device Capabilities, p.955 |
| R-Tile MPS | up to **512 B**; parameter choices 128 / 256 / 512 B (ours: 512) | UG §1 p.7; Table 91 (Device Capabilities) about p.153; `fpga/pcie_bridge.tcl` `core16_virtual_maxpayload_size_hwtcl {512}` |
| R-Tile MRRS | up to 4096 B | UG §1 p.7 |
| Root port (test host, Ice Lake, Gen4) | DevCap MaxPayload 512 B, DevCtl MaxReadReq 4096 B | `lspci -vv` |
| Endpoint (this design) | MPS 512 B, **MRRS 512 B** | `lspci -vv` |

512 B is the largest TLP for both the IP and this host. Reads of 512 B
are within the endpoint's MRRS, so no setting has to change.

## 2.3.4 TX credits (UG 4.3.1.2.3, p.76; 4.3.1.2.5, p.80)

The application is the source of its TX TLPs and must only start one when
the link partner has buffer space: one header credit and ceil(len / 16 B)
data credits of its type (P: MWr and MSI-X; NP: MRd; CPL: CplD). The IP
reports them on `tx_st_hcrdt_*` / `tx_st_dcrdt_*`: during init (`*_init`
high, acked by the application) updates carry the initial grant in packed
counts (header 2 bits per type, at most 3 per cycle; data 4 bits, at most
15); one update of 0 during init means infinite. Later updates return
credits. Up to v4 the design tracked only CPL credits and never checked
them. With 512 B MWrs (32 data credits each) an unchecked design would run
past a finite grant four times sooner.
