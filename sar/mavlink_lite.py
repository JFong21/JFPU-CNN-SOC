"""MAVLink 2 for the search payload's ground tools and tests, no pymavlink needed.

The same messages as fw/mavlink.h (HEARTBEAT, GLOBAL_POSITION_INT, COMMAND_LONG,
COMMAND_ACK, STATUSTEXT, ESC_STATUS, ESC_TELEMETRY_1_TO_4) plus the parser the ground station uses on a telemetry stream.
fw/test_sar.py checks both against pymavlink when it is installed.
"""
import struct

STX = 0xFD
# id: (name, CRC_EXTRA, struct format of the full payload in wire order, field names)
MSGS = {
    0: ('HEARTBEAT', 50, '<IBBBBB', ('custom_mode', 'type', 'autopilot', 'base_mode',
                                    'system_status', 'mavlink_version')),
    33: ('GLOBAL_POSITION_INT', 104, '<IiiiihhhH', ('time_boot_ms', 'lat', 'lon', 'alt',
                                                     'relative_alt', 'vx', 'vy', 'vz', 'hdg')),
    76: ('COMMAND_LONG', 152, '<fffffffHBBB', ('param1', 'param2', 'param3', 'param4', 'param5',
                                               'param6', 'param7', 'command', 'target_system',
                                               'target_component', 'confirmation')),
    77: ('COMMAND_ACK', 143, '<HBBiBB', ('command', 'result', 'progress', 'result_param2',
                                        'target_system', 'target_component')),
    253: ('STATUSTEXT', 83, '<B50sHB', ('severity', 'text', 'id', 'chunk_seq')),
    # the motors' RPM, for the voice detector's rotor notches (fw/voice.h)
    291: ('ESC_STATUS', 10, '<Qiiiiffffffff' + 'B',
          ('time_usec', 'rpm0', 'rpm1', 'rpm2', 'rpm3', 'voltage0', 'voltage1', 'voltage2',
           'voltage3', 'current0', 'current1', 'current2', 'current3', 'index')),
    11030: ('ESC_TELEMETRY_1_TO_4', 144, '<' + 'H' * 20 + 'BBBB',
            tuple(f'{n}{i}' for n in ('voltage', 'current', 'totalcurrent', 'rpm', 'count')
                  for i in range(4)) + tuple(f'temperature{i}' for i in range(4))),
}
IDS = {v[0]: k for k, v in MSGS.items()}

MAV_CMD_DO_GRIPPER = 211
MAV_CMD_USER_1 = 31010          # payload: param1 1 = arm the release, 0 = disarm
MAV_CMD_USER_2 = 31011          # payload: param1 bit 0 strobe, bit 1 siren
MAV_CMD_USER_3 = 31012          # payload: param1 camera pitch (deg below horizon),
                                # param2 body band low (C), param3 fire threshold (C)
MAV_COMP_ID_CAMERA = 100


def crc_x25(data, crc=0xFFFF):
    for b in data:
        t = (b ^ crc) & 0xFF
        t = (t ^ (t << 4)) & 0xFF
        crc = ((crc >> 8) ^ (t << 8) ^ (t << 3) ^ (t >> 4)) & 0xFFFF
    return crc


def encode(msg_id, fields, seq=0, sysid=255, compid=190, truncate=True):
    """A MAVLink 2 frame. fields: dict of field values (missing ones are 0)."""
    name, extra, fmt, names = MSGS[msg_id]
    vals = [fields.get(n, b'' if fmt[1 + names.index(n)] == '5' else 0) for n in names]
    if msg_id == 253:
        vals[1] = vals[1].encode() if isinstance(vals[1], str) else vals[1]
    pay = struct.pack(fmt, *vals)
    if truncate:
        pay = pay.rstrip(b'\0') or pay[:1]
    hdr = bytes([len(pay), 0, 0, seq & 0xFF, sysid, compid, msg_id & 0xFF, msg_id >> 8 & 0xFF, msg_id >> 16])
    crc = crc_x25(hdr + pay)
    crc = crc_x25(bytes([extra]), crc)
    return bytes([STX]) + hdr + pay + struct.pack('<H', crc)


class Parser:
    """Feed bytes, get (msg_name, fields dict, sysid, compid) for every good frame of a known
    message. Unknown messages, MAVLink 1 and bad CRCs are skipped (bad ones counted)."""

    def __init__(self):
        self.buf = bytearray()
        self.n_bad = 0

    def feed(self, data):
        out = []
        self.buf += data
        while True:
            i = self.buf.find(bytes([STX]))
            if i < 0:
                self.buf.clear()
                return out
            del self.buf[:i]
            if len(self.buf) < 12:
                return out
            n = self.buf[1]
            sig = 13 if self.buf[2] & 1 else 0
            total = 10 + n + 2 + sig
            if len(self.buf) < total:
                return out
            frame = bytes(self.buf[:total])
            mid = frame[7] | frame[8] << 8 | frame[9] << 16
            if mid in MSGS:
                name, extra, fmt, names = MSGS[mid]
                crc = crc_x25(frame[1:10 + n])
                crc = crc_x25(bytes([extra]), crc)
                if crc == struct.unpack('<H', frame[10 + n:12 + n])[0]:
                    pay = frame[10:10 + n].ljust(struct.calcsize(fmt), b'\0')[:struct.calcsize(fmt)]
                    vals = dict(zip(names, struct.unpack(fmt, pay)))
                    if 'text' in vals:
                        vals['text'] = vals['text'].split(b'\0')[0].decode('ascii', 'replace')
                    out.append((name, vals, frame[5], frame[6]))
                    del self.buf[:total]
                    continue
                self.n_bad += 1
                del self.buf[:1]          # not a frame after all: hunt on
                continue
            del self.buf[:total]
