"""Build the exact bit sequence of a classic CAN 2.0 frame, as it appears on
the wire, so it can be compared with an oscilloscope capture.

Bits are logic levels as seen on the MCU CAN_TX pin: 0 = dominant, 1 = recessive.
Stuff bits are inserted from SOF to the end of the CRC sequence.
"""

from dataclasses import dataclass


@dataclass
class Bit:
    value: int      # 0 = dominant, 1 = recessive
    field: str      # SOF, ID, RTR, IDE, ...
    stuff: bool     # True if this is a stuff bit


def crc15(bits):
    """CAN CRC-15 (polynomial 0x4599) over a list of 0/1 values."""
    crc = 0
    for b in bits:
        nxt = b ^ ((crc >> 14) & 1)
        crc = (crc << 1) & 0x7FFF
        if nxt:
            crc ^= 0x4599
    return crc


def _num(value, width):
    return [(value >> (width - 1 - i)) & 1 for i in range(width)]


def frame_fields(can_id, ext=False, rtr=False, dlc=0, data=b""):
    """Unstuffed (field, bits) list from SOF to the end of the CRC."""
    fields = [("SOF", [0])]
    if ext:
        fields += [
            ("ID", _num(can_id >> 18, 11)),
            ("SRR", [1]),
            ("IDE", [1]),
            ("ID", _num(can_id & 0x3FFFF, 18)),
            ("RTR", [1 if rtr else 0]),
            ("r1", [0]),
            ("r0", [0]),
        ]
    else:
        fields += [
            ("ID", _num(can_id, 11)),
            ("RTR", [1 if rtr else 0]),
            ("IDE", [0]),
            ("r0", [0]),
        ]
    fields.append(("DLC", _num(dlc, 4)))
    if not rtr:
        for i in range(min(dlc, 8)):
            fields.append(("DATA", _num(data[i], 8)))
    all_bits = [b for _, bits in fields for b in bits]
    fields.append(("CRC", _num(crc15(all_bits), 15)))
    return fields


def frame_bits(can_id, ext=False, rtr=False, dlc=0, data=b""):
    """Full on-wire bit list (with stuff bits) for a frame sent by this node.

    The ACK slot is shown recessive: that is what the transmitter drives on
    CAN_TX. On the bus (CANH/CANL) another node pulls it dominant.
    """
    out = []
    run_val, run_len = None, 0
    for name, bits in frame_fields(can_id, ext, rtr, dlc, data):
        for b in bits:
            out.append(Bit(b, name, False))
            if b == run_val:
                run_len += 1
            else:
                run_val, run_len = b, 1
            if run_len == 5:
                s = 1 - b
                out.append(Bit(s, name, True))
                run_val, run_len = s, 1
    out.append(Bit(1, "CRC DEL", False))
    out.append(Bit(1, "ACK", False))
    out.append(Bit(1, "ACK DEL", False))
    out += [Bit(1, "EOF", False) for _ in range(7)]
    out += [Bit(1, "IFS", False) for _ in range(3)]
    return out


def summary(bits, bitrate):
    """Return a dict with frame length and timing info."""
    stuff = sum(1 for b in bits if b.stuff)
    frame = [b for b in bits if b.field != "IFS"]
    bit_us = 1e6 / bitrate
    return {
        "bits": len(frame),
        "stuff_bits": stuff,
        "bit_time_us": bit_us,
        "frame_us": len(frame) * bit_us,
    }
