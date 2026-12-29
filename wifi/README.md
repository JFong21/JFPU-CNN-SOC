# wifi: an 802.11a/g Wi-Fi receiver in hardware

The whole receive chain of 802.11a/g OFDM (the 20 MHz, 6 to 54 Mbit/s modes) in RTL, no CPU:
packet detection, timing, carrier frequency offset correction, 64-point FFT, channel estimation
and equalization, pilot phase tracking, sample clock offset tracking (+-40 ppm), soft demapping (BPSK to 64-QAM), deinterleaving,
depuncturing, a K=7 soft Viterbi decoder, descrambling and the CRC-32 frame check. The Nexys A7
has no radio, so the PC plays one: it sends 8-bit baseband I/Q samples over Ethernet (UDP) and
the board sends back every frame it decodes. Learning guide:
[docs/learn/72-wifi-receiver.md](../docs/learn/72-wifi-receiver.md).

| | |
|---|---|
| `model/wf_tx.py` | test transmitter and radio channel (noise, multipath, carrier and clock offsets), floating point, written from the standard apart from the receiver |
| `model/wf_model.py` | the receiver's specification: a bit-exact model of the RTL; `gen.py` writes `rtl/wf_tables.svh` |
| `rtl/` | `wf_front` (detection, timing, CFO), `wf_fft`, `wf_engine` (derotation, channel, equalizer, demapper), `wf_dec` (deinterleaver, Viterbi, descrambler, CRC), `wf_rx` (all of them), `wf_udp` (the network side) |
| `board/`, `constraints/`, `scripts/build.tcl` | Nexys A7 top `nexys_a7_wifi_top` (50 MHz) and the Vivado build |
| `dv/` | the transmitter vs the standard and the model's error rates (`test_model.py`), blocks and the whole core vs the model bit for bit (`test_front.py`, `test_units.py`, `test_rx.py`), the whole board with a PC on its Ethernet pins (`test_board.py`) |
| `host/wf_send.py` | the PC side: makes packets, streams them, prints and checks the frames that come back |

Run: `make -C wifi model | units | test | board | cov | lint | est` (see the Makefile header).

**Test source.** No third-party transmitter (GNU Radio, MATLAB) was used. The test packets come
from `model/wf_tx.py`, which shares no code or tables with the receiver model and is checked
against the standard's published example (IEEE 802.11-2020 Annex I.1: the 100-octet message at
36 Mbit/s, its CRC, SIGNAL bits and preamble samples) and its pilot sequence. 
What the Annex I.1 check covers: the CRC-32, the SIGNAL field bits (rate code, length, parity), the packet's length in samples, the preamble samples and the pilot polarity sequence. What it doesn't: the annex's later steps (scrambled bits, coded and punctured bits, interleaved bits, constellation points, DATA symbol samples) were not available to check against, so a misreading of the scrambler, convolutional code, puncturing, interleaver or mapping made the same way in both the transmitter and the model would still pass. Writing the two apart makes that less likely, not impossible. Only generated
signals belong on this receiver: don't feed it captures of other people's traffic.

**Protocol** (UDP, all numbers big-endian; board 192.168.7.10, or 192.168.7.SW[7:0]):

| | |
|---|---|
| samples to port 28100 | `'W' 'I'`, flags (16 bits, bit 0 = new stream), sequence number (32), then int8 I, Q pairs (at most 732 pairs) |
| frames back, from 28100 to the samples' sender | `'W' 'R'`, status (0 ok, 1 bad FCS, 2 bad SIGNAL), Mbit/s, length (16), offset (16), start sample (32), CFO (32, 2^-24 cycles per sample), frame number (32), SIGNAL bits (24), flags (bit 0 = last piece); then up to 1024 PSDU bytes |
| `'Q'` to port 28101 | answered with `'W' 'S'` and 12 counters (32 bits): samples, preambles, false alarms, bad SIGNAL, frames ok, bad FCS, datagrams, datagrams lost (sequence gaps), datagrams dropped (FIFO full), bad datagrams, frames sent, datagrams late (reordered or duplicated: dropped) |

A datagram is taken whole into a 4096-sample FIFO or dropped whole (counted). The board sends a
frame only when the stack holds no received datagram for it and the last frame has left the
wire, so its answers never make the stack drop samples. It learns the PC's MAC address from the
PC's own ARP request (any PC asks before its first datagram); if it had to ask itself, samples
arriving during the wait would be lost.

**Speed.** One 50 MHz clock (the Ethernet one). The core needs 5.4 clocks a sample at 54 Mbit/s
(9.3 Msample/s; the traceback of the Viterbi decoder is the limit), less at lower rates. 100
Mbit/s Ethernet carries at most about 6.1 Msample/s of 8-bit I/Q, so the board runs at about 0.3x
real time (a real radio delivers 20 Msample/s), limited by the cable, not the receiver.

**Sensitivity** (model, 200-byte packets, 0 of 30 lost): 6 Mbit/s at 5 dB SNR (AWGN) / 10 dB
(50 ns multipath), 24 Mbit/s at 14 / about 19 dB, 54 Mbit/s at 21 / 30 dB. No detections in
400,000 samples of noise alone at three levels. Carrier offsets to +-232 kHz and sample clock
offsets to +-40 ppm (the standard's +-20 ppm crystals at both ends, 5.8 GHz): 4095-octet frames
at 6 and 54 Mbit/s decode with the windows slipping up to 4 samples.

Open-source estimate (study/timing flow, `make -C wifi est`; not sign-off): Yosys 15.4k LUTs (it runs about 20% high), 7.8k flip-flops, 193 LUT-RAM cells, 414 SRLs, 55 DSPs, 7 RAMB36 + 4 RAMB18; worst path estimate 12.0 ns (equalizer stage 5) against the 20 ns of 50 MHz; nextpnr-xilinx 47.6 / 47.2 MHz on two seeds (it reads 30-45% slow against Vivado). A first run showed the front end's stall decision (a 32-bit counter compare) feeding every pipeline register's clock enable (nextpnr 32-38 MHz); that compare is now registered.

Vivado 2023.2 (commit 9bdbdfd, after the review): 50 MHz met, WNS +3.197 ns (an RMII input pin; worst internal path +4.03 ns), WHS +0.026 ns, no critical warnings; 14,961 LUTs (617 as memory), 8,411 flip-flops, 9 block RAMs, 54 DSPs.

Not yet run on the board.
