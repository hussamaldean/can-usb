"""UART/RS485 wire format and Modbus RTU helpers."""

PARITY_NAMES = {"N": "None", "E": "Even", "O": "Odd"}


def uart_bits(data, parity="N", stop=1):
    """Bits of each character as sent on the TX pin, idle = 1.

    Returns a list of (value, label, byte_index). Labels: S (start),
    D0..D7 (data, LSB first), P (parity), T (stop).
    """
    out = []
    for i, byte in enumerate(data):
        out.append((0, "S", i))
        ones = 0
        for b in range(8):
            v = (byte >> b) & 1
            ones += v
            out.append((v, f"D{b}", i))
        if parity == "E":
            out.append((ones & 1, "P", i))
        elif parity == "O":
            out.append(((ones & 1) ^ 1, "P", i))
        for _ in range(stop):
            out.append((1, "T", i))
    return out


def char_bits(parity="N", stop=1):
    return 1 + 8 + (0 if parity == "N" else 1) + stop


def modbus_crc(data):
    crc = 0xFFFF
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = (crc >> 1) ^ 0xA001 if crc & 1 else crc >> 1
    return crc


def with_crc(data):
    crc = modbus_crc(data)
    return bytes(data) + bytes([crc & 0xFF, crc >> 8])


def crc_ok(frame):
    return len(frame) >= 4 and modbus_crc(frame[:-2]) == (frame[-2] | (frame[-1] << 8))


MODBUS_FUNCTIONS = {
    "01 Read Coils": 0x01,
    "02 Read Discrete Inputs": 0x02,
    "03 Read Holding Registers": 0x03,
    "04 Read Input Registers": 0x04,
    "05 Write Single Coil": 0x05,
    "06 Write Single Register": 0x06,
}


def modbus_request(slave, func, addr, value):
    """Build a Modbus RTU request with CRC. value = quantity for reads,
    the register value for 06, and on/off (non-zero = ON) for 05."""
    if not 0 <= slave <= 247:
        raise ValueError("slave address must be 0..247")
    if not 0 <= addr <= 0xFFFF:
        raise ValueError("address must be 0..65535")
    if func == 0x05:
        value = 0xFF00 if value else 0x0000
    if not 0 <= value <= 0xFFFF:
        raise ValueError("quantity/value must be 0..65535")
    pdu = bytes([slave, func, addr >> 8, addr & 0xFF, value >> 8, value & 0xFF])
    return with_crc(pdu)


def describe_modbus(frame):
    """Short description of a Modbus RTU frame if its CRC is valid, else ''."""
    if not crc_ok(frame):
        return ""
    slave, func = frame[0], frame[1]
    body = frame[2:-2]
    if func & 0x80 and len(body) == 1:
        return f"Modbus: slave {slave} exception {body[0]:02X} on fn {func & 0x7F:02X}"
    if func in (1, 2, 3, 4) and len(body) == 4:
        return f"Modbus: slave {slave} fn {func:02X} req addr {body[0] << 8 | body[1]} qty {body[2] << 8 | body[3]}"
    if func in (1, 2, 3, 4) and len(body) >= 1 and body[0] == len(body) - 1:
        if func in (3, 4):
            regs = [body[1 + i] << 8 | body[2 + i] for i in range(0, body[0] - 1, 2)]
            return f"Modbus: slave {slave} fn {func:02X} reply regs {regs}"
        return f"Modbus: slave {slave} fn {func:02X} reply {body[0]} bytes"
    if func in (5, 6) and len(body) == 4:
        return f"Modbus: slave {slave} fn {func:02X} write addr {body[0] << 8 | body[1]} = {body[2] << 8 | body[3]}"
    return f"Modbus: slave {slave} fn {func:02X} (CRC OK)"
