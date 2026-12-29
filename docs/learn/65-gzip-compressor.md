# 65. A gzip compressor in hardware

`deflate/` turns the Nexys A7 into a file compressor: a PC sends a file over Ethernet and gets
back a `.gz` file that any computer can open with gunzip or 7-Zip. Everything between the
Ethernet pins and the `.gz` bytes is RTL: the UDP/IP stack in `netstack/` (its own guide is in
`netstack/docs/learn/`), a protocol block, and a DEFLATE compressor. No CPU runs any code.

What you'll meet:

- how DEFLATE works: LZ77 (copy what you've seen before) plus Huffman codes (short codes for
  common symbols), and how gzip wraps it
- hash chains: how a compressor finds earlier copies without searching the whole history
- what it takes to build a Huffman code *in hardware*: sorting, the Moffat-Katajainen
  algorithm, limiting code lengths, canonical codes
- choosing between stored, fixed and dynamic blocks by counting bits exactly
- a reliable file transfer over UDP, where the board never has to remember more than one reply
- testing a compressor: a bit-exact model, gunzip as the judge, and Linux as the PC

## 65.1 The idea of DEFLATE

Compressors win by noticing that data repeats. DEFLATE (RFC 1951, used by gzip, zip and PNG)
does it in two steps.

**LZ77.** Walk through the input. At each position, look back up to 32 KiB for the longest
earlier copy of the bytes starting here. If one of at least 3 bytes exists, write a pair
*(length, distance)*: "copy `length` bytes from `distance` bytes back". Otherwise write the byte
itself, a *literal*. `"abcabcabc"` becomes `a b c (6, 3)`: the copy overlaps itself, which is
allowed and is how runs compress (`"aaaaaaaa"` is `a (7, 1)`).

**Huffman.** The literals (0-255), an end-of-block marker (256) and the length codes (257-285,
each covering a range of lengths plus a few "extra bits") make one alphabet; the 30 distance
codes (again with extra bits) make another. Each alphabet gets a prefix code: frequent symbols
get short bit strings, rare ones long ones, and no code is the start of another, so the decoder
can read them back without separators.

A block can be sent three ways:

| type | what's in it | good for |
|---|---|---|
| stored (00) | the raw bytes, after padding to a byte and a 4-byte length | data that doesn't compress (noise, already-compressed files) |
| fixed (01) | symbols coded with a code written into the standard (8 or 9 bits a literal) | short blocks, where a code table would cost more than it saves |
| dynamic (10) | first the code tables themselves (compressed!), then the symbols | everything else: the codes fit this block's statistics |

gzip (RFC 1952) adds a 10-byte header in front (`1f 8b 08 ...`) and, after the last block, the
CRC-32 of the input and its length, so the receiver can tell that it got the file back intact.

The model, `deflate/model/dfl_model.py`, is about 350 lines of Python and is the spec: every
choice below is written there first, and the RTL must produce the same bytes. Python's `gzip`
module and the `gunzip` program are the independent judges.

## 65.2 Finding copies: hash chains

Comparing every position against every one of the last 32,768 would take forever. Instead, the
three bytes at each position are hashed to 15 bits (zlib's hash: `(b0 << 10) ^ (b1 << 5) ^ b2`),
and two tables remember positions:

```
   head[hash]      the newest position whose 3 bytes had this hash
   prev[p]         the position before p with the same hash (a linked list through history)

   position p: h = hash(p); c = head[h]; prev[p] = c; head[h] = p     (insert)
               then walk c, prev[c], prev[prev[c]] ... comparing bytes at each
```

Positions with the same hash are *candidates*: probably the same 3 bytes, but a hash can
collide, so each candidate is checked by comparing bytes. The walk stops after `MAXCHAIN` (16)
candidates, at one that is too far back, or when a match is as long as it can be (258, or
`NICE`). The longest match wins; on a tie the nearer one (found first) does.

Some details matter in hardware:

- **Positions are 16-bit tags.** Storing full 32-bit positions would double the tables. A tag is
  the position mod 65536, so after 64 KiB an old entry can *look* recent. That's harmless: the
  candidate is still checked by comparing real bytes from the history, and a chain stops when
  distances stop growing. Wrong candidates cost time, never correctness.
- **Look-ahead.** A match can be 258 bytes long, so the input must be 258 bytes ahead of the
  matcher. The input side keeps writing up to 511 bytes ahead; that's why a match can only
  reach 32,768 - 512 = 32,256 bytes back (the last 512 bytes of the 32 KiB history are the
  bytes not yet matched).
- **Every position is inserted**, even the ones inside a match, so later matches can start
  anywhere. Inserting is a 3-stage pipeline (read the hash, read head, write head and prev), one
  position a clock, with one forward: two positions in a row with the same hash (a run of one
  byte) would read head before the previous write lands.

`rtl/dfl_lz77.sv` has five block RAMs:

| RAM | size | why |
|---|---|---|
| `hist` | 32 KiB | the history; candidates are compared against it |
| `look` | 512 B | a copy of the bytes not yet matched, so one clock can read both sides of a compare while the input writes `hist` |
| `hring` | 512 hashes | each look-ahead position's hash, made as its third byte arrives |
| `head` | 32K x 16 bits | cleared at the start of each file (32,768 clocks) |
| `prev` | 32K x 16 bits | never cleared: a slot is always written before it can be read |

`hist` and `look` are each four RAMs side by side (`rtl/dfl_ram4.sv`): byte `a` lives in bank
`a mod 4`, so reading 4 consecutive bytes from any address is one word from each bank. The
compare loop checks 4 bytes a clock, which halved the time on text.

## 65.3 Blocks and the counts

`rtl/dfl_block.sv` takes the symbols into a buffer (8192 symbols x 24 bits) and counts each
literal/length code and each distance code as they arrive. A block ends at 8192 symbols, at
16 KiB of input, or at the end of the file. Then the match finder is held while the block is
coded and sent (about 10% of the time; sending is ~2 clocks a symbol).

One case surprised the model: when the last symbol of the file exactly fills a block, the
hardware can't know that nothing follows (the end marker comes later), so it sends that block
as not-last and then an empty last block. The model does the same; the test
`exact_block_end` checks it.

## 65.4 Building a Huffman code in hardware

zlib builds its codes with a heap and pointers. `rtl/dfl_hufb.sv` uses an algorithm that suits
a small RAM and a state machine, the one in miniz:

1. **Gather** the used symbols as `(count, symbol)` pairs. If fewer than two are used, add
   symbol 0 or 1 with count 1 (a one-symbol code would need a zero-bit code, which decoders
   reject; zlib does the same).
2. **Sort** them by count, smallest first: a bottom-up merge sort between two distributed RAMs,
   one element a clock a pass, 9 passes for 286 symbols.
3. **Moffat-Katajainen.** With counts sorted, the optimal (Huffman) code lengths can be
   computed *in place* in one array, in three linear passes: build the tree by repeatedly
   adding the two lightest of "next leaf" and "next internal node" (a queue in the same array),
   turn parent pointers into depths, then hand depths out to the leaves. About 6 clocks a
   symbol.
4. **Limit the lengths.** DEFLATE allows codes of at most 15 bits (7 for the code-length code).
   Count how many codes have each length, fold longer ones into 15, then fix the Kraft sum: the
   sum of 2^(15 - length) over all codes must be exactly 2^15 for a complete prefix code. While
   it's too big, take one code from length 15 and move a shorter code one level down (which
   frees room for two). This is miniz's rule; it isn't optimal but it's close and simple.
5. **Assign** the lengths: the rarest symbols (start of the sorted list) get the longest.

Then **canonical codes**: DEFLATE never sends the codes themselves, only each symbol's length.
Codes are given out in order of length, then symbol number, so the decoder can rebuild the same
codes from the lengths alone. That's a count per length, a first code per length, and one pass
over the symbols. DEFLATE sends Huffman codes most-significant bit first inside an otherwise
LSB-first stream, so each code is stored bit-reversed and the packer can treat everything as
LSB-first.

The ties matter: optimal lengths aren't unique, and any difference in tie-breaking gives
different (still valid) bytes. That's why the model implements exactly the same steps instead of
calling zlib.

## 65.5 Sending the code tables

A dynamic block starts with the lengths of both codes, compressed:

- the literal/length and distance lengths form one sequence (up to 286 + 30 numbers 0-15)
- runs are shortened: symbol 16 repeats the previous length 3-6 times, 17 gives 3-10 zeros,
  18 gives 11-138 zeros
- those symbols (0-18) get their own Huffman code (the "code-length code", max 7 bits), whose
  19 lengths are sent as 3-bit numbers in a strange fixed order (16, 17, 18, 0, 8, 7, 9, ...)
  chosen so the trailing ones are usually zero and can be left off

So the block unit runs `dfl_hufb` three times: literal/length, distance, code-length.

## 65.6 Stored, fixed or dynamic?

The hardware counts the exact size of all three, with the counts it already has:

```
  fixed   = 3 + sum(count x fixed length) + 5 x distances + extra bits
  dynamic = 3 + 14 + 3 x HCLEN + code-length symbols and their extras + sum(count x length) + extra bits
  stored  = 3 + padding to a byte + 32 + 8 x raw bytes
```

and sends the smallest. On noise, stored wins (the file grows by 23 bytes of gzip framing and 5
bytes a block); on text and source, dynamic wins; the fixed code wins only on tiny files. The
raw bytes of a stored block are read back from the match finder's history, which still holds
them because a block is never more than 16 KiB + 258 bytes.

## 65.7 The protocol: reliable without a TCP stack

UDP can lose, repeat or reorder datagrams. TCP would handle that but would need connection
state, timers and a big buffer for retransmission. `rtl/dfl_udp.sv` uses something simpler,
driven entirely by the PC:

```
  PC                                         board
  'Z' 'S' sid                       ->       start job sid (fresh compressor)
                                    <-       'z' 'S' sid 1
  'Z' 'D' sid seq=0 flags data...   ->       data into the input FIFO
                                    <-       'z' 'D' sid 0 status gz-bytes...
  'Z' 'D' sid seq=1 ...             ->       (this means: the PC has reply 0)
  ...                                        last piece: flags bit 0
  'Z' 'D' sid seq=n (empty polls)   ->       until status says done
```

The trick: a request with the next sequence number proves the PC received the previous reply,
so the board can forget those output bytes (they leave the output ring). A request with the
*previous* number means the reply was lost: the board sends the same reply again, byte for
byte, which it can because those bytes are still in the ring. The board keeps one number (how
many bytes the last reply carried) instead of a retransmission buffer.

Two cases needed care:

- **The input is full.** The compressor is slower than 100 Mbit/s on some data. A request that
  doesn't fit gets "full" (not accepted) and the PC tries again. A "full" reply must carry no
  output: if it did and got lost, the PC couldn't tell. But then the output ring could fill up
  and stop the compressor, which stops draining the input: a deadlock (found by the first
  incompressible test file). Fix: after "full", the PC sends an empty request (a *poll*), which
  is always accepted and whose reply drains the output.
- **A late "full".** The poll uses the same sequence number as the piece that got "full". If
  that "full" reply was slow, the PC may already have sent the piece again and the board taken
  it; the poll is then a resend of the piece and gets the piece's reply. So a reply says (status
  bit 2) whether it took a piece or a poll, and the PC moves to the next piece only on that
  bit, not on what it thinks it sent. Without it the piece went into the file twice, and the
  .gz was valid, with the wrong contents (found in review, `test_late_full_reply`).
- **A stray start.** A repeated start for the running job only answers; a start with a new id,
  or with the id of a job that is already done, resets the compressor through a one-clock soft
  reset.

## 65.8 How it's tested

| test | what it shows |
|---|---|
| `make -C deflate model` | the model's output opens with Python's gzip; size against `gzip -6` |
| `make -C deflate test` | the RTL (`dfl_gzip`) against the model, byte for byte, on edge cases (empty, 1-3 bytes, runs, matches exactly 32,256 back and one byte too far, positions past 64 KiB, a block ending on the last symbol), text and source, five parameter sets (small history, short chains, tiny blocks), random input gaps and output stalls, random files. gunzip opens every result |
| `make -C deflate board` | the whole board top in Verilator with a Python PC (`dv/simpc.py`) on the RMII pins: files of every kind, deliberate loss, duplication and delay both ways, abandoned jobs, junk datagrams, a 260 KB file |
| `make -C deflate tap` (root) | Linux is the PC through a TAP device: `ping`, then the unchanged `host/gz_send.py` on a real UDP socket, then `gunzip` on the file |

The testbench talks to Linux through a small C file (`dv/tb/net_dpi.c`, DPI-C): frames from the
TAP device get a preamble and FCS and go onto the simulated RMII wires two bits a clock; frames
the board sends come back the same way. The simulation runs about 100 times slower than the
real board, which the protocol doesn't mind: slow replies just cause resends, which are part of
what is being tested.

## 65.9 Numbers (simulation, estimate and Vivado)

| | |
|---|---|
| ratio | 22.6% on the model's test set; `gzip -6` gets 21.6% (zlib also does lazy matching: it checks whether the match at the next byte is longer before taking one) |
| speed | ~6.4-8.4 clocks a byte on text, ~8.5 on noise (~6-8 MB/s at 50 MHz); 32,768 clocks to clear the hash table per file |
| size, Vivado | 10,085 LUTs (2,848 of them LUT RAM), 4,231 flip-flops, 53.5 block RAM tiles, no DSPs for the board top with the stack. The first build was 23,629 LUTs and 19,324 flip-flops (see below) |
| timing, Vivado | 50 MHz met: WNS +0.091 ns, WHS +0.022 ns (first build: +0.204 / +0.071) |
| size, open-source estimate | ~8.2k LUTs of logic and ~670 LUT-RAM blocks, ~4.2k flip-flops, 51 RAMB36 + 5 RAMB18 for the board top with the stack (Yosys). Close to Vivado once both tools build the same RAMs |
| timing | worst path ~16.6-17.4 ns estimated (symbol buffer -> length code -> code table -> packer) against 20 ns at 50 MHz |

### Why the estimate was 3x too small

Vivado's first build put two arrays into flip-flops instead of RAM: `K` in the tree builder
(512 x 17 bits = 8,704 flip-flops, plus a 512-way multiplexer for every bit at each of its
readers: the builder alone was 16.2k LUTs) and `rle` in the block coder (512 x 12 = 6,144).

- `K` was read at five places at once: `K[root]`, `K[leaf]`, `K[i]`, `K[K[nxt]]` (an address
  that comes out of the same array) and `K[0] + K[1]` (fixed addresses).
- `rle` was written inside the block coder's big `always_ff` with an asynchronous reset. It
  wasn't in the reset list, but Vivado will not build RAM from an array written in a process
  that has an asynchronous reset.

The first build's log names the reset for `rle` (Synth 8-4767, asynchronous reset). For `K`
it printed no RAM message at all, so the rebuild is what shows the fix worked. Yosys doesn't mind either pattern: it pulls the array out
as a memory, gives each reader its own LUT-RAM copy and ignores the reset process around the
write. So the open-source flow assumed RAM that Vivado didn't build. An estimate is only as
good as its assumption that both tools read the RTL the same way.

The fix keeps the output bit-exact and the clock counts unchanged, and took the board top from
23,629 to 10,085 LUTs and from 19,324 to 4,231 flip-flops. Each array is now its own
small module in Vivado's distributed-RAM template (`rtl/dfl_lram.sv`: one write port, one
asynchronous read port), and every reader gets its own copy. `K` has four copies: root, leaf
(`i` while counting lengths), `nxt`, and one addressed by the `nxt` copy's output. `K[0] + K[1]`
is read through the root and leaf copies by setting root = 0 and leaf = 1 a clock early. `rle`
has one copy, written from outside the reset process. The rule worth keeping: **write a RAM in
its own clocked block without a reset, and give it one reader per copy**.

Vivado also warns (REQP-1839) that an asynchronously reset register (`nsym`) drives the symbol
buffer's block RAM address: harmless here, since every job writes those RAMs before reading them.
The real board comes next.

## 65.10 Things to try

- Lazy matching: before taking a match at p, look for a longer one at p + 1. The model change is
  ~10 lines; measure the ratio, then think about what the hardware has to remember.
- Make the compressor faster on noise, where most of the clocks are spent on candidates that
  fail at the first byte.
- Add a decompressor: Huffman decoding is a nice table-lookup problem, and gunzip gives you test
  files for free.
