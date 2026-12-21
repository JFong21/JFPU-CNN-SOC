# netstack: a UDP/IP stack in pure RTL

Ethernet, ARP, IPv4, ICMP echo and UDP for the Nexys A7-100T's 100 Mbit/s port, written as
plain SystemVerilog state machines. No CPU, no firmware, no vendor IP. Plug the board into a
PC and it answers `ping` and echoes UDP on port 7.

```
 RMII ─► rmii_rx ─► net_rx ─► RX buffer ─► net_engine ─► TX buffer ─► rmii_tx ─► RMII
        bytes, FCS  parse,    2 x 2 KB     ARP, ping,    2 x 2 KB     preamble,
                    checksums              UDP in/out    (ping-pong)  pad, FCS, gap
                                             │  ▲
                                             ▼  │  AXI-Stream bytes + IP/ports
                                            udp_echo  (or your app)
```

**Start here:** [docs/learn/README.md](docs/learn/README.md), a beginner's guide that walks
through every header field of every protocol, the RTL block by block, the board with
Wireshark, the verification, and ten labs.

## Status

| | |
|---|---|
| RTL | done: `rtl/` (`net.f` lists the files), `board/nexys_a7_net_top.sv`, `constraints/nexys_a7_net.xdc`. Verilator `-Wall` clean |
| Simulation | 29 cocotb tests, every reply compared byte for byte with scapy: `make -C netstack/dv`; coverage `make -C netstack/dv cov` (100% line / branch / toggle after waivers, 58/58 functional bins, [dv/COVERAGE.md](dv/COVERAGE.md)) |
| Formal | SymbiYosys proves the CRC residue, the checksum adder, the RMII framing, the receive buffer bookkeeping, the engine's buffer/stream rules and the echo; a TX-to-RX loopback with a symbolic frame; 17/17 injected bugs caught: `make -C netstack/formal` |
| Vivado | 2023.2, xc7a100t-1, 2026-12-18: timing met, worst setup slack 3.197 ns (an RMII input pin), worst hold 0.036 ns; 1687 LUTs (2.7%), 2069 flip-flops (1.6%), 2.5 block RAM tiles; no critical warnings. DRC warns (REQP-1839/1840) that block RAM addresses come from flip-flops with an asynchronous reset: harmless here, since nothing is written or read while reset is asserted |
| Board | not yet run on hardware |

## Run it

```
make -C netstack/dv              # simulation (Verilator 5.020, cocotb 1.9.2, scapy)
make -C netstack/formal          # proofs (formal/setup.sh at the repo root installs the tools)
cd netstack && vivado -mode batch -nojournal -log build/vivado.log -source scripts/build.tcl
python3 netstack/host/udp_echo_test.py      # with the board on 192.168.7.10
```

## The board

| | |
|---|---|
| IP | 192.168.7.10, or 192.168.7.<SW7..0> |
| MAC | 02:4a:46:50:00:<last octet> |
| LED0 / LED1 | frame received / sent |
| LED15..8 | the IP's last octet |
| 7-segment | two counters, picked by SW15..14: pings / UDP sent, good / bad FCS, ignored / ARP sent, UDP received / dropped |

## Limits

100 Mbit/s full duplex; IPv4 without options or fragments; no VLAN, IPv6, TCP or DHCP; no
gateway (same subnet only); 2 receive buffers (bursts of small frames behind a big reply get
dropped and counted); a 4-entry ARP cache. Chapter 01 of the guide explains each.
