# ids: a network threat detector in hardware

A passive network intrusion detection sensor for the Nexys A7, all RTL, no CPU. It sniffs
every Ethernet frame on its port, follows TCP streams (256 flows), and matches every TCP and
UDP payload against up to 256 regex rules at once (bit-parallel shift-and, 1,024 positions,
one byte per clock at 50 MHz). Alerts go out as UDP datagrams; rules are loaded over UDP while
it runs. The walk-through is [docs/learn/79](../docs/learn/79-network-threat-detector.md).

The rules and traffic here are harmless, made-up test patterns. Keep the board on a cable
between it and your PC.

```
model/   ids_rules.py (rule file -> regex -> shift-and image), ids_model.py (the spec), selftest.py
rules/   demo.rules: 10 test rules
host/    ids_load.py (compile + load + commit, --stats), ids_alerts.py (collector), ids_traffic.py (pcaps)
rtl/     ids_cap (ring + descriptors), ids_parse (headers, flows), ids_match + ids_step (matcher,
         reporter), ids_ctl (control, alert datagrams), ids_engine (all of it), ids_ram, ids_pkg
board/   nexys_a7_ids_top.sv: netstack (its receiver tapped) + ids_engine, LEDs, 7-segment
dv/      test_ids (engine vs model), test_oracle (vs Hyperscan and Suricata), test_board (pins),
         test_tap (Linux tools through a TAP device)
formal/  step (segmented shift-and == reference NFA), cap (ring), ctl (datagram framing)
scripts/ build.tcl (Vivado), est.sh (open-source estimate)
```

Run (see the Makefile header): `make model`, `make test`, `make oracle`, `make board`,
`sudo make tap`, `make formal`, `make cov`, `make lint`, `make est`, `make pcap`.

Tools: Verilator 5.020 + cocotb-free pytest runners, scapy, `pip install hyperscan`, Suricata 7
and tcpreplay (apt) for the oracle and TAP tests, formal/setup.sh for SymbiYosys.

Control: UDP port 9300 on the board ('W' write image, 'C' commit with generation, 'S' 16
counters). Alerts: UDP to the collector given at commit (default the loader's PC, port 9301),
up to 32 records of 24 bytes per datagram. Formats are in model/ids_model.py's docstring.
