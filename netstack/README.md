# netstack: a UDP/IP stack in pure RTL

Ethernet, ARP, IPv4, ICMP echo, UDP and enough TCP for a web server, for the Nexys A7-100T's
100 Mbit/s port, written as plain SystemVerilog state machines. No CPU, no firmware, no vendor
IP. Plug the board into a PC and it answers `ping`, echoes UDP on port 7, keeps its clock on
the PC's with PTP (IEEE 1588, hardware timestamps at the RMII pins:
[docs/learn/11-ptp.md](docs/learn/11-ptp.md)), and serves a live status page to a browser at
`http://192.168.7.10/` from a TCP server that keeps no connection state (SYN cookies:
[docs/learn/12-tcp-http.md](docs/learn/12-tcp-http.md)).

```
 RMII ─► rmii_rx ─► net_rx ─► RX buffer ─► net_engine ─► TX buffer ─► rmii_tx ─► RMII
        bytes, FCS  parse,    2 x 2 KB     ARP, ping,    2 x 2 KB     preamble,
                    checksums              UDP in/out    (ping-pong)  pad, FCS, gap
                                             │  ▲
                                             ▼  │  AXI-Stream bytes + IP/ports
                               net_app_mux ─ udp_echo (port 7, any other port)
                                            └ ptp_slave (319, 320, 1588) ── steers ── ptp_clock
                                             │  ▲
                                             ▼  │  TCP segments (tm_* / ts_*)
                                           tcp_server (port 80, SYN cookies) ── http_status (page ROM + live digits)
```
`ptp_clock` is the board's time; `rmii_rx`/`rmii_tx` stamp every frame's SFD with it.

**Start here:** [docs/learn/README.md](docs/learn/README.md), a beginner's guide that walks
through every header field of every protocol, the RTL block by block, the board with
Wireshark, the verification, and ten labs.

## Status

| | |
|---|---|
| RTL | done: `rtl/` (`net.f` lists the files), `board/nexys_a7_net_top.sv`, `constraints/nexys_a7_net.xdc`. Verilator `-Wall` clean |
| Simulation | 60 cocotb tests, every reply compared byte for byte with scapy: `make -C netstack/dv` (the PTP suite takes ~20 minutes of that); coverage `make -C netstack/dv cov` (100% line / branch / toggle after waivers, [dv/COVERAGE.md](dv/COVERAGE.md), measured before PTP and TCP were added: their code coverage isn't closed yet; the TCP/HTTP functional bins are (`eng:tcp`, `srv:` in dv/fcov.py)) |
| Formal | SymbiYosys proves the CRC residue, the checksum adder, the RMII framing, the receive buffer bookkeeping, the engine's buffer/stream rules and the echo; a TX-to-RX loopback with a symbolic frame; 17/17 injected bugs caught: `make -C netstack/formal` |
| Vivado | 2023.2, xc7a100t-1, 2026-12-28 (main 7ecfe2b, PTP and web server included): timing met at 50 MHz, WNS +2.145 ns, WHS +0.021 ns; 6,291 LUTs, 6,791 flip-flops, 3 block RAM tiles, 4 DSPs. Earlier, 2026-12-18 (before PTP and the web server): timing met, worst setup slack 3.197 ns (an RMII input pin), worst hold 0.036 ns; 1687 LUTs (2.7%), 2069 flip-flops (1.6%), 2.5 block RAM tiles; no critical warnings. DRC warns (REQP-1839/1840) that block RAM addresses come from flip-flops with an asynchronous reset: harmless here, since nothing is written or read while reset is asserted |
| PTP | slave-only ordinary clock, E2E, UDP/IPv4, linuxptp's PI servo in RTL. 10 cocotb tests against a simulated ptp4l master (`make -C netstack/dv ptp`, ~20 min), RTL bit-exact with `ptp/ptp_model.py`; two proofs (`ptpclk`, `appmux`). **Simulated** accuracy over an hour (`python3 ptp/ptp_sim.py`): ~30 ns rms on a direct cable with hardware stamps at 1 Sync/s, ~15 ns at 8/s. Built in Vivado (row above); not yet run on the board |
| Web | stateless TCP server on port 80 (SYN cookies, one response per connection, fits one 536-byte segment; the SYN+ACK offers MSS 1460) and an HTTP page generator: `/` (HTML, refreshes every second), `/json`, 404 for anything else. Tests: `make -C netstack/dv http web` (12 tests, every segment byte for byte with scapy), `sudo make -C netstack/dv tap` (Linux's ping, curl and Python against the simulated RTL through a TAP device), `formal/tcpsrv` (one answer per segment to its sender, never answering a RST, the page only on a good cookie, the cookie round trip). Built in Vivado (row above); not yet run on the board |
| Board | not yet run on hardware |

## Run it

```
make -C netstack/dv              # simulation (Verilator 5.020, cocotb 1.9.2, scapy)
make -C netstack/formal          # proofs (formal/setup.sh at the repo root installs the tools)
cd netstack && vivado -mode batch -nojournal -log build/vivado.log -source scripts/build.tcl
python3 netstack/host/udp_echo_test.py      # with the board on 192.168.7.10
make -C netstack/dv ptp                     # PTP against a simulated master (~20 min)
python3 netstack/ptp/ptp_sim.py             # an hour of simulated sync per scenario, in a second
sudo ptp4l -i eth0 -f netstack/host/ptp4l-master.conf -m   # a Linux PC as the board's master
python3 netstack/host/ptp_master.py --ip 192.168.7.1       # ...or a software-stamped one (Windows ok)
python3 netstack/host/ptp_status.py         # the board's offset, delay, ppb once a second
curl http://192.168.7.10/json               # the web page's numbers (or open http://192.168.7.10/)
make -C netstack/dv http web                # the web server in simulation (~30 s)
sudo make -C netstack/dv tap                # ...and against Linux's TCP through a TAP device
python3 netstack/http/gen_rom.py            # after editing a page template (netstack/http/*.http)
```

## The board

| | |
|---|---|
| IP | 192.168.7.10, or 192.168.7.<SW7..0> |
| MAC | 02:4a:46:50:00:<last octet> |
| LED0 / LED1 | frame received / sent |
| LED2 / LED3 / LED4 | PTP locked / PPS / following a master |
| LED5 | a web page served |
| Web | `http://<IP>/` status page, `http://<IP>/json` the same numbers as JSON |
| Pmod JA1 | PPS out (first 100 ms of every second of PTP time) |
| LED15..8 | the IP's last octet |
| 7-segment | two counters, picked by SW15..14: pings / UDP sent, good / bad FCS, ignored / ARP sent, UDP received / dropped. SW13 up: PTP offset / path delay (ns) / correction (ppb) in decimal, or Syncs / Delay_Resps. SW12 up (SW13 down): web pages served / connections |

## Limits

100 Mbit/s full duplex; IPv4 without options or fragments; no VLAN, IPv6 or DHCP; no
gateway (same subnet only); 2 receive buffers (bursts of small frames behind a big reply get
dropped and counted); a 4-entry ARP cache. Chapter 01 of the guide explains each. TCP is only
the web server's: one response per connection, which must fit one 536-byte segment, to a
request that fits the client's first data segment; the cookie hash is a CRC (fine on a
bench, not on the internet). Chapter 12 explains each.
