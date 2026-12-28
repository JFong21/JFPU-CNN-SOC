"""Step 6: the bitstream. Routing trees and BLE contents -> configuration bits -> a file.

File format (.jfb), all little-endian:
    'JFB1'                     magic
    NX, NY, W, N               one byte each: the device this was built for (the loader checks)
    div                        u16: host clocks per fabric clock
    reserved                   u16, 0
    nbits                      u32: configuration bits that follow
    payload                    ceil(nbits / 8) bytes, chain bit b = byte b>>3, bit b&7
    crc                        u32: CRC-32 (zlib's) of every byte before it
The loader shifts the payload into the configuration chain, checks the CRC, and only then lets
the fabric run (a bad CRC leaves it unconfigured and dark).
"""
import struct
import zlib

from synth import FlowError

MAGIC = b'JFB1'
HDR = struct.Struct('<4s4BHHI')


def set_field(bits, off, width, val):
    for i in range(width):
        bits[off + i] = (val >> i) & 1


def get_field(bits, off, width):
    v = 0
    for i in range(width):
        v |= bits[off + i] << i
    return v


def generate(dev, rr, place, trees):
    bits = bytearray(dev.nbits)
    p = place.p
    for i, b in enumerate(p.bles):
        x, y, k = place.loc[i]
        off = dev.off_ble(x, y, k)
        set_field(bits, off, 16, b.table)
        bits[off + 16] = 1 if b.ff else 0
        bits[off + 17] = b.init if b.ff else 0
    for port, pad in place.pad.items():
        if port in p.outputs:
            bits[dev.off_pad(pad)] = 1          # output enable of a used output pad
    for n, tree in trees.items():
        for node, par in tree.items():
            if par is None:
                continue
            srcs = rr.fanin[node]
            sel = srcs.index(par)
            kind = rr.kind(node)
            if kind == 'wire':
                x, y, d, t = rr.wire_loc(node)
                set_field(bits, dev.off_omux(x, y, d, t), dev.SO, sel)
            elif kind == 'ipin':
                i = node - rr.base_ipin
                j = i % dev.K
                i //= dev.K
                k = i % dev.N
                i //= dev.N
                set_field(bits, dev.off_imux(i % dev.NX, i // dev.NX, k, j), dev.SI, sel)
            else:
                raise FlowError(f'node {rr.name(node)} cannot have a parent')
    return bits


def pack_file(dev, bits, div):
    if len(bits) != dev.nbits:
        raise FlowError('bit count mismatch')
    payload = bytearray((dev.nbits + 7) // 8)
    for b, v in enumerate(bits):
        if v:
            payload[b >> 3] |= 1 << (b & 7)
    body = HDR.pack(MAGIC, dev.NX, dev.NY, dev.W, dev.N, div, 0, dev.nbits) + bytes(payload)
    return body + struct.pack('<I', zlib.crc32(body) & 0xFFFFFFFF)


def unpack_file(data):
    """-> (dims (NX,NY,W,N), div, bits); raises ValueError on a bad file."""
    if len(data) < HDR.size + 4:
        raise ValueError('file too short')
    magic, nx, ny, w, n, div, _, nbits = HDR.unpack_from(data)
    if magic != MAGIC:
        raise ValueError('not a fabric bitstream (bad magic)')
    nbytes = (nbits + 7) // 8
    if len(data) != HDR.size + nbytes + 4:
        raise ValueError('length does not match the header')
    crc, = struct.unpack_from('<I', data, HDR.size + nbytes)
    if zlib.crc32(data[:HDR.size + nbytes]) & 0xFFFFFFFF != crc:
        raise ValueError('CRC mismatch')
    pl = data[HDR.size:HDR.size + nbytes]
    bits = bytearray((pl[b >> 3] >> (b & 7)) & 1 for b in range(nbits))
    return (nx, ny, w, n), div, bits
