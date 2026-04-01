import struct

class ByteConverter:

    @staticmethod
    def float32_to_bytes(value: float) -> bytes:
        return struct.pack('<f', value)

    @staticmethod
    def bytes_to_float32(data: bytes) -> float:
        return struct.unpack('<f', data)[0]

    @staticmethod
    def int32_to_bytes(value: int) -> bytes:
        return struct.pack('<i', value)

    @staticmethod
    def bytes_to_int32(data: bytes) -> int:
        return struct.unpack('<i', data)[0]

    @staticmethod
    def uint32_to_bytes(value: int) -> bytes:
        return struct.pack('<I', value)

    @staticmethod
    def bytes_to_uint32(data: bytes) -> int:
        return struct.unpack('<I', data)[0]

    @staticmethod
    def int16_to_bytes(value: int) -> bytes:
        return struct.pack('<h', value)

    @staticmethod
    def bytes_to_int16(data: bytes) -> int:
        return struct.unpack('<h', data)[0]

    @staticmethod
    def uint16_to_bytes(value: int) -> bytes:
        return struct.pack('<H', value)

    @staticmethod
    def bytes_to_uint16(data: bytes) -> int:
        return struct.unpack('<H', data)[0]

    @staticmethod
    def int8_to_bytes(value: int) -> bytes:
        return struct.pack('<b', value)

    @staticmethod
    def bytes_to_int8(data: bytes) -> int:
        return struct.unpack('<b', data)[0]

    @staticmethod
    def uint8_to_bytes(value: int) -> bytes:
        return struct.pack('<B', value)

    @staticmethod
    def bytes_to_uint8(data: bytes) -> int:
        return struct.unpack('<B', data)[0]
