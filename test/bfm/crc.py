"""Bit-serial CRC helpers shared by the protocol models and the tests."""


def crc_bits(bits, width, poly, init=0, xorout=0):
    """CRC over a sequence of bits, fed in the order given (the "MSB-first
    register" form used by CAN and by the chip's CRC unit)."""
    mask = (1 << width) - 1
    reg = init & mask
    top = 1 << (width - 1)
    for b in bits:
        fb = ((reg & top) != 0) ^ (b & 1)
        reg = (reg << 1) & mask
        if fb:
            reg ^= poly
    return reg ^ xorout


def bytes_to_bits_lsb(data):
    out = []
    for byte in data:
        out += [(byte >> i) & 1 for i in range(8)]
    return out


def bits_to_int_lsb(bits):
    v = 0
    for i, b in enumerate(bits):
        v |= (b & 1) << i
    return v


def reflect(v, width):
    r = 0
    for i in range(width):
        if v & (1 << i):
            r |= 1 << (width - 1 - i)
    return r


def crc5_usb(bits):
    """USB token CRC5 over the data bits as sent (LSB first). Returns the
    5-bit field to transmit, LSB first, i.e. as an integer whose bit 0 goes
    on the wire first."""
    r = crc_bits(bits, 5, 0x05, init=0x1F, xorout=0x1F)
    return reflect(r, 5)


def crc16_usb(data):
    r = crc_bits(bytes_to_bits_lsb(data), 16, 0x8005, init=0xFFFF, xorout=0xFFFF)
    return reflect(r, 16)


def crc15_can(bits):
    return crc_bits(bits, 15, 0x4599, init=0)


def crc32_eth(data):
    r = crc_bits(bytes_to_bits_lsb(data), 32, 0x04C11DB7, init=0xFFFFFFFF, xorout=0xFFFFFFFF)
    return reflect(r, 32)


def crc8_maxim(data):
    """Dallas/Maxim 1-Wire CRC8 (poly x^8+x^5+x^4+1, reflected)."""
    crc = 0
    for byte in data:
        for i in range(8):
            mix = (crc ^ (byte >> i)) & 1
            crc >>= 1
            if mix:
                crc ^= 0x8C
    return crc


if __name__ == "__main__":
    import binascii
    msg = b"123456789"
    assert crc32_eth(msg) == binascii.crc32(msg), hex(crc32_eth(msg))
    assert crc16_usb(msg) == 0xB4C8, hex(crc16_usb(msg))         # CRC-16/USB check value
    assert crc8_maxim(msg) == 0xA1, hex(crc8_maxim(msg))          # CRC-8/MAXIM check value
    # CRC-15/CAN check value for "123456789" is 0x059E
    assert crc15_can(sum(([(c >> (7 - i)) & 1 for i in range(8)] for c in msg), [])) == 0x059E
    # USB CRC5: the SETUP token for address 0, endpoint 0 carries CRC5 = 0x02
    # (wire order). Token data bits: 7 address bits then 4 endpoint bits, LSB first.
    assert crc5_usb([0] * 11) == 0x02, hex(crc5_usb([0] * 11))
    print("crc self-test ok")
