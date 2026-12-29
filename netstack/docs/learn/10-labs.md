# 10 Labs

Each lab names the files to touch and how to know you're done. They get harder.

**1. Change what the board says.** Make replies carry TTL 128 (what Windows uses). Find the
constant, rebuild, and check with `ping` (the TTL is printed) and in Wireshark. Then run
`make -C netstack/dv net`: which tests fail, and why? (They compare against scapy built with
`ttl=64`; fix `netbfm.py`.)

**2. A second UDP service.** Add a "discard" service on port 9 and a "daytime"-style service on
port 13 that answers any datagram with a 4-byte counter of clock cycles since reset. Put it
next to `udp_echo` (you'll need a small arbiter: only one app can drive `s_*` at a time).
Test from the PC with `nc -u 192.168.7.10 13`.

**3. More receive slots.** Make the number of RX slots a parameter (2, 4, 8). `pend`, `older`
and the descriptor array in `net_rx` become a small queue. Run `test_burst` and watch
"dropped for lack of a buffer" go down. What does each slot cost in block RAM?

**4. ARP security.** With scapy, send the board a gratuitous ARP reply claiming 192.168.7.1 is
at some other MAC, then echo a datagram. Where does the echo go? Change the engine so it only
learns from replies to requests it sent (and from requests), and think about what that breaks.

**5. Board-initiated traffic.** Make the board send a UDP datagram to 255.255.255.255:5006 once
a second with its counters. Receive it on the PC with
`python3 -c "import socket;s=socket.socket(2,2);s.bind(('',5006));print(s.recv(100))"`.
Then change it to send to the PC's IP (so the ARP request path gets used on the real board).

**6. Ping the PC.** Add an ICMP echo *request* sender: press BTNC, and the board pings
192.168.7.1 and shows the round-trip time in microseconds on the display. You need: a new job
type in the engine, receiving echo *replies* in `net_rx`, and a timer. (Allow ICMP in the PC's
firewall.)

**7. A default gateway.** Send datagrams to an address outside 192.168.7.0/24 via a router:
the IP header goes to the far host, but the Ethernet frame goes to the *router's* MAC. Add
`netmask` and `gateway` inputs and pick the ARP target accordingly.

**8. Formal: prove more.** Add a property to `formal/engine` that a received ARP request is
answered within N cycles if rmii_tx is idle and the app sends nothing (a bounded liveness
property). Check that `mutate.py` gains a mutant it catches.

**9. Faster delivery.** (Done for the market data engine, guide 69: `rb_addr` looks one byte
ahead on a taken beat, so `DELIV_V` hands over a byte every clock; `h_dlv2` now relates
`rb_data` to `{j_slot, i}`.) Go further: deliver 2 bytes per clock on a 16-bit stream. What
does the RX buffer need, and how does `tkeep` on the last beat change the apps?

**10. Add the CPU back.** Put the stack on the SoC's bus (like `rtl/video_eth.sv`, which does a
lot of this in firmware): registers for my_ip, the counters, and a small FIFO between the UDP
streams and the bus, so firmware on the RV32I core can send and receive datagrams while ARP and
ping stay in hardware. That split, fast paths in hardware and everything else in software, is
how real "TCP offload" network cards work.
