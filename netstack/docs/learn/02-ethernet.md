# 02 Ethernet and RMII

## The PHY and the MAC

An Ethernet port is two chips' worth of work:

* The **PHY** (on the Nexys A7, a Microchip LAN8720A) does the analog part: the 4B5B and MLT-3
  line codes, the transformer, auto-negotiation, recovering the clock from the cable. It hands
  bits to the FPGA and takes bits from it.
* The **MAC** (media access controller) is digital: it frames bytes into Ethernet frames,
  computes the FCS, and checks it on the way in. Here that's `rmii_rx.sv` and `rmii_tx.sv`.

Between them is a small standard interface. The LAN8720 uses **RMII**, Reduced MII:

| pin | direction | meaning |
|---|---|---|
| `REF_CLK` | FPGA to PHY (on this board) | 50 MHz; both directions are timed on it |
| `TXD[1:0]`, `TX_EN` | FPGA to PHY | two bits per clock to send, and "these are valid" |
| `RXD[1:0]`, `CRS_DV` | PHY to FPGA | two bits per clock received, and "carrier sense / data valid" |
| `MDC`, `MDIO` | management | a slow serial bus for the PHY's registers (unused here: its pins are strapped for auto-negotiation) |

100 Mbit/s = 50 MHz x 2 bits. Each 2-bit group is called a **dibit**. Bytes go out **least
significant dibit first**: the byte `0xD5` = binary `11 01 01 01` goes on the wire as `01`,
`01`, `01`, `11`.

## A frame on the wire

```
preamble            SFD   destination  source   EtherType  payload            FCS
55 55 55 55 55 55 55  D5    6 bytes      6 bytes  2 bytes    46..1500 bytes     4 bytes
└────────── 8 bytes ──────┘└──────────────────── 64..1518 bytes ─────────────────────┘
                              (what Wireshark shows, minus the FCS)
then at least 12 bytes of idle: the inter-packet gap
```

### Preamble and SFD (8 bytes)

`55` is `01010101`: on the old coax Ethernet this gave the receiver a square wave to lock its
clock to. The **start frame delimiter** `D5` = `11010101` breaks the pattern with two ones in a
row, saying "the frame starts after me". On RMII, that's 31 dibits of `01` and then one `11`.

A PHY can eat some of the preamble while it locks on, and the LAN8720 puts out `00` dibits with
`CRS_DV` high before the preamble starts. So `rmii_rx` doesn't count preamble bytes; it waits for
a `01` followed by a `11` (the last two dibits of the SFD) and starts the frame there.

### Destination and source MAC (6 + 6 bytes)

A MAC address is 6 bytes, written `02:4a:46:50:00:0a`, sent first byte first. Two bits of the
first byte mean something:

* bit 0 (the first bit on the wire!) = **multicast**. `ff:ff:ff:ff:ff:ff` is the **broadcast**
  address: every station receives it. ARP requests are broadcast.
* bit 1 = **locally administered**: made up by you, not assigned by a manufacturer. The board
  uses `02:...` so it can never clash with a real vendor's address.

A network card throws away frames whose destination is neither its own address nor broadcast
(or a multicast group it joined). `net_rx` does the same: it compares each of the first six
bytes to `my_mac` as it arrives.

A *source* address is always one station, so its multicast bit is never set in a valid
frame. `net_rx` drops a frame whose source MAC (or, in ARP, whose sender MAC) has that bit
set: answering it would send a unicast reply to a group address.

### EtherType (2 bytes)

What the payload is. Big-endian, like every multi-byte field in these protocols.

| value | protocol |
|---|---|
| `08 00` | IPv4 |
| `08 06` | ARP |
| `86 dd` | IPv6 (ignored here) |
| `81 00` | a VLAN tag follows (ignored here) |

(Values up to 1500 instead mean "length" in the old 802.3 format. Nobody uses that for IP.)

### Payload and padding

A frame must be at least **64 bytes from the destination MAC to the end of the FCS**, so
46 bytes of payload. A shorter frame (a "runt") is how a 1980s collision looked, and receivers
drop it. If you have less to send, you pad with zeros: `rmii_tx` sends zeros after `len` bytes
until it has sent 60, then the FCS. That's why ARP replies (42 bytes) and small pings have
trailing `00`s in a capture.

The padding is not part of the IP packet. That's why the IP header has its own length field:
a receiver uses **IP total length**, not the frame length, to know where the data ends.
`net_rx` does this too (and checks the IP length fits inside the frame).

The maximum is 1500 bytes of payload (the **MTU**), 1518 with headers and FCS, 1522 with a
VLAN tag. `rmii_rx` counts anything over 1522 as bad.

### FCS (4 bytes): CRC-32

The **frame check sequence** is a 32-bit CRC over everything from the destination MAC to the
end of the payload (and padding). It catches every burst error up to 32 bits and all but one
in four billion random errors.

A CRC is the remainder of dividing the message, as a polynomial over GF(2), by a fixed
polynomial: for Ethernet `0x04C11DB7`. In hardware that's a shift register with XORs, one bit
per clock. Ethernet's flavour has four twists, all in `net_pkg::crc32_byte` and `rmii_tx`:

1. The register starts at `FFFFFFFF`, not 0 (so leading zero bytes still change it).
2. Bits go in **LSB first** (the order they're on the wire), so the register shifts right
   and the polynomial appears bit-reversed: `0xEDB88320`.
3. The FCS sent is the **complement** of the register.
4. It's sent least significant byte first, each byte LSB first.

```systemverilog
function automatic logic [31:0] crc32_byte(input logic [31:0] c, input logic [7:0] d);
    for (int i = 0; i < 8; i++) c = (c[0] ^ d[i]) ? (c >> 1) ^ 32'hEDB8_8320 : (c >> 1);
    return c;
endfunction
```

Synthesis unrolls the loop into a 32-bit XOR network: each output bit is the XOR of a handful
of input bits. At 4 clocks per byte there is plenty of time.

**The residue trick.** How does the receiver check the FCS? It could buffer the last 4 bytes
and compare. But there's a neater way: run *every* byte, FCS included, through the same CRC.
Because of the complement in step 3, a good frame always leaves the register at the same
magic constant, **`0xDEBB20E3`**, whatever the data was. So `rmii_rx` just runs the CRC on
every byte and, when the frame ends, compares against that constant. It never needs to know
which 4 bytes were the FCS. `formal/crc` proves this for every possible register value.

You can check it in Python:

```python
import zlib
frame = bytes.fromhex("024a4650000aa4bb6d123456080045000024000100004001eb7c"
                      "c0a80701c0a8070a08006668000100016162636465666768") + bytes(10)  # padded to 60
fcs = zlib.crc32(frame).to_bytes(4, "little")     # 2d b3 0d c3: 2d goes out first
```

(zlib's `crc32` already does the init, the reflection and the final complement.)

## The end of a frame on RMII

`CRS_DV` is two signals squeezed into one pin: *carrier sense* (the cable is busy) and *data
valid* (RXD has data). When the carrier ends but the PHY's FIFO still holds a few dibits,
CRS_DV **toggles** every clock: low on the first dibit of each nibble, high on the second,
until the data is out. So a single low CRS_DV doesn't end the frame; the dibit under it is
still data. Two lows in a row do. That's this line in `rmii_rx.sv`:

```systemverilog
if (!dv_i && !dv_q) begin   // two lows in a row: the frame is over
```

`test_phy_variants` sends frames with CRS_DV toggling over the last 2 to 48 dibits (half a byte to 12 bytes).

## The inter-packet gap

After a frame, a transmitter must stay quiet for at least 96 bit times = 12 byte times =
0.96 us = 48 clocks, so receivers can finish one frame before the next starts. `rmii_tx`
sends 48 clocks of idle after the FCS before it says `done`. The formal proof `p_tx_gap`
checks TX_EN can never rise sooner than that.

## Timing the pins

The FPGA drives REF_CLK to the PHY, so both directions are timed against a clock the FPGA
makes. The board top makes it with the MMCM at 306 degrees (3 ns early) and forwards it
through an ODDR; `constraints/nexys_a7_net.xdc` tells Vivado the LAN8720's setup/hold numbers
(TXD needs 4 ns setup and 1.5 ns hold at the PHY; RXD is valid 3..14 ns after REF_CLK). The
input and output flops are packed into the I/O blocks (`(* IOB = "TRUE" *)`) so the path
from pad to flop is fixed. This is the same scheme as the detector SoC; its
`docs/learn/11-vivado-and-timing.md` explains the numbers.
