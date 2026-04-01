from periphery import I2C
from numpy import uint8;

class I2CDevice:
    def __init__(self, bus:str="/dev/i2c-1", addr:uint8=0x00) -> None:
        self.addr = addr
        self.i2c = I2C(bus)

    def write_byte(self, reg:uint8, value:uint8) -> None:
        """
        Write one byte to register.
        Example: write_byte(0x10, 0x42)
        """
        msg = [I2C.Message([reg, value & 0xFF])]
        self.i2c.transfer(self.addr, msg)

    def read_byte(self, reg:uint8) -> uint8:
        """
        Read one byte from register.
        Example: val = read_byte(0x10)
        """
        write = I2C.Message([reg])
        read = I2C.Message([0x00], read=True)
        self.i2c.transfer(self.addr, [write, read])
        return read.data[0]

    def write_bytes(self, reg:uint8, data:uint8|list[uint8]) -> None:
        """
        Write several bytes starting from a given register.
        Example: write_bytes(0x10, [0x01, 0x02])
        """
        if isinstance(data, uint8):
            data = [data]
        msg = [I2C.Message([reg] + data)]
        self.i2c.transfer(self.addr, msg)

    def read_bytes(self, reg:uint8, length:uint8=1) -> list[uint8]:
        """
        Read 'length' bytes starting from 'reg'.
        Returns a list of bytes.
        """
        write = I2C.Message([reg])
        read = I2C.Message([0x00] * length, read=True)
        self.i2c.transfer(self.addr, [write, read])
        return list(read.data)

    def write_bit(self, reg:uint8, bit_num:uint8, value:uint8) -> None:
        """
        Write one bit inside a register.
        Example: write_bit(0x10, 3, 1)
        """
        current_val = self.read_byte(reg)
        if value:
            new_val = current_val | (1 << bit_num)
        else:
            new_val = current_val & ~(1 << bit_num)
        self.write_byte(reg, new_val)

    def read_bit(self, reg:uint8, bit_num:uint8) -> uint8:
        """
        Read one bit from a register.
        Example: read_bit(0x10, 3)
        """
        val = self.read_byte(reg)
        return (val >> bit_num) & 0x01

    def write_bits(self, reg:uint8, bit_start:uint8, length:uint8, value:uint8) -> None:
        """
        Modify several bits (bit field) in a register.
        Example: write_bits(0x10, 4, 3, 0b101)
        """
        current_val = self.read_byte(reg)
        mask = ((1 << length) - 1) << (bit_start - length + 1)
        value = (value << (bit_start - length + 1)) & mask
        new_val = (current_val & ~mask) | value
        self.write_byte(reg, new_val)

    def read_bits(self, reg:uint8, bit_start:uint8, length:uint8)-> uint8:
        """
        Read several bits from a register.
        Example: read_bits(0x10, 4, 3)
        """
        val = self.read_byte(reg)
        mask = ((1 << length) - 1) << (bit_start - length + 1)
        bits = (val & mask) >> (bit_start - length + 1)
        return bits

    def close(self) -> None:
        self.i2c.close()
