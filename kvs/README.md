# kvs: a memcached server in hardware

A key-value store that speaks memcached's text protocol over UDP (port 11211), with no CPU:
`netstack/` for UDP/IP, the protocol engine and the database in RTL, the values in the board's
128 MB DDR2 through `rtl/ddr/ddr_bridge.sv` and the Xilinx MIG. get/gets/gat/gats/touch,
set/add/replace/append/prepend/cas, incr/decr, delete, flush_all, stats, version; items expire,
and when memory is full the CLOCK hand evicts. Learning guide:
[docs/learn/76-key-value-store.md](../docs/learn/76-key-value-store.md).

| | |
|---|---|
| `model/kv_model.py` | the specification and reference model (answers and DDR2 bytes), checked against memcached 1.6.24 |
| `rtl/` | `kv_rx` (request slots), `kv_cmd` (protocol), `kv_store` (index, slabs, CLOCK, DDR2), `kv_tx` (UDP framing), `kv_engine` |
| `board/`, `constraints/`, `scripts/build.tcl` | Nexys A7 top and the Vivado build (MIG added as in `scripts/build.tcl`) |
| `dv/` | model vs memcached (`test_memcached.py`), block tests (`test_kvs.py`), whole board (`test_board.py`), real clients over a TAP device (`test_tap.py`) |
| `../formal/kv_tx`, `../formal/kv_rx` | k-induction proofs of the UDP framing and the request slots |
| `host/kv_client.py` | a memcached UDP client and benchmark (Python standard library only) |

Run: `make -C kvs model | memcached | test | board | formal | lint | est`, and `sudo make -C kvs
tap` for real clients on Linux's network stack (see the Makefile header).

Simulated (whole board, 50 MHz): a get hit 633 clocks wire to wire (377 after the request's
last byte), a miss 464, a set 648; a line-rate burst of gets answered at 107,000 a second.

Vivado 2023.2 (commit 024f6f1): 50 MHz met, WNS +1.316 ns, WHS +0.024 ns; 12,532 LUTs (3,385 of
them the MIG), 11,163 flip-flops, 12 block RAMs, 0 DSPs. Not yet run on the board.
