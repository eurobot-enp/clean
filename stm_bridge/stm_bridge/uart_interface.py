from serial import Serial, SerialException
import threading


START_BYTE = 0xAA
END_BYTE   = 0x00

CMD_CODE_MAP = {
    "CMD_SET_WHEEL_SPEED" : 0x01, # rpi -> motor
    "CMD_GET_WHEEL_SPEED" : 0x02, # motor -> rpi
    "CMD_PING"            : 0x10, # rpi -> motor
    "CMD_PONG"            : 0x11,
    "CMD_CONFIG"          : 0x03, # rpi -> motor
    "CMD_MOTOR_ENB"       : 0x04,
    "CMD_ERROR"           : 0x40
}


class UARTInterface:
    def __init__(self, port="/dev/ttyAMA0", baudrate=115200, timeout=0.1, cmap=CMD_CODE_MAP):
        self.CMD_CODES = set(cmap.values())
        self.serial = Serial(port = port, baudrate = baudrate, timeout = timeout)
        self.tx_lock = threading.Lock()
        try:
            self.serial.open()
        except SerialException:
            self.serial.close()
            self.serial.open()

    def _checksum(self, data: bytes) -> int:
        """
        Calculate Checksum
        
        :param self: Self Instance of Serial
        :param data: List of Data Bytes
        :type data: bytes
        :return: Value of checksum
        :rtype: int
        """
        checksum : int = 0
        for b in data:
            checksum ^= b

        return checksum & 0xFF


    def transmit(self, cmd: int, data: bytes) -> int :
        """
        Transmit UART Message (do no check cmd, data validity)

        :param self: Self Instance of Serial
        :param cmd: Command Code (for Packet Protocol)
        :type cmd: int
        :param data: List of Data Bytes (for Packet Protocol)
        :type data: bytes
        :return: None (Raises Errors)
        RETURN_CODE:                                       \\
        -1:   Error busy transmission                      \\
        else:   number of bytes sent                       \\
        """
        # Essayer de prendre le lock sans bloquer
        if not self.tx_lock.acquire(blocking=False):
            return -1  # Busy : une autre transmission est en cours

        try:
            # Frame Header
            length = len(data)
            frame = bytearray([
                START_BYTE,
                cmd & 0xFF,
                length & 0xFF,
            ])

            # Frame Body
            frame.extend(data)

            # Frame Footer
            checksum = self._checksum(frame[1:]) 
            frame.append(checksum)
            frame.append(END_BYTE)
            
            l = len(frame)
            for i in range(32 - l):
                frame.append(END_BYTE)

            # UART Bytes Transmission
            temp : int =  self.serial.write(frame)
            self.serial.flush()

            self.is_transmitting = False

            return temp

        finally:
            # Libérer le lock
            self.tx_lock.release()

        

    def receive(self, n: int) -> tuple:
        """
        Receive UART Message                     \\

        Structure of UART packet:                \\
        ---------------------------------------  \\
        Byte0:             START BYTE            \\
        Byte1:             CMD BYTE              \\
        Byte2:             LENGTH                \\
        Byte3:             DATA[0]               \\
        Byte4:             DATA[1]               \\
        ...                                      \\
        Byte(3 + n):       DATA[n]               \\
        ...                                      \\
        Byte(2 + LENGTH):  DATA[LENGTH - 1]      \\
        Byte(3 + LENGTH):  CHECKSUM              \\
        Byte(4 + LENGTH :  ENDBYTE               \\
        ...                                      \\
        ---------------------------------------  \\

        :param self: Self instance of Serial
        :param n: Number of Raw Bytes to Read
        :type n: int
        :return: (RETURN_CODE, List of read bytes)
        :rtype: tuple
        
        RETURN_CODE:                                       \\
        -1:   Timeout Error length frame is returned       \\
        -2:   Header Verification failed                   \\
        -3:   Command Verification failed                  \\
        -4:   Checksum Verification failed                 \\    
        -5:   Footer Ver4 Mbpsification failed                    

        else: Command Code
        0xAA CMD 0x00 CHK END
        """
        
        # UART Bytes Reception
        frame = bytearray(b"\xAA")
        self.serial.read_until(expected = b"\xAA", size=None)
        raw = self.serial.read(n-1)
        frame.extend(raw)
        

        # Timeout detection
        if len(frame) < n: 
            return (-1, len(frame))

        # Header verification
        if frame[0] != START_BYTE:
            return (-2, b"")
        
        # Command Verfication
        cmd    = frame[1]
        if cmd not in self.CMD_CODES:
            return (-3, b"")

        # Extract data
        length = frame[2]
        data_start = 3
        data_end   = data_start + length
        data       = frame[data_start : data_end]

        # Extract checksum and verification
        try:
            checksum = frame[data_end]
            if checksum != self._checksum(frame[1:data_end]):
                return (-4, b"")
        except IndexError:
            return (-4, b"")
        
        # End Verification
        if frame[data_end+1] != END_BYTE:
            return (-5, b"")
        
        return (cmd, bytes(data))
