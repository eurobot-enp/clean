from .i2c_utils import I2CDevice
from .register import *
from numpy import int16, uint16, sin, cos, pi, sqrt
import time



# Constants
G : float                       = 9.80665 #m.s^-2

# Timing Constants
POR_DELAY : float               = 0.65 # In Seconds
START_DELAY : float             = 0.4
TIME_SAMPLING : float           = 0.01 

# START BIT Constants
RST_SYS_BIT_START : int         = 5 
OPR_MODE_BIT_START : int        = 3
PWR_MODE_BIT_START : int        = 1
ACC_UNIT_BIT_START : int        = 0
RATE_UNIT_BIT_START : int       = 1
ANGLE_UNIT_BIT_START : int      = 2
ACC_CALIB_STAT_BIT_START : int  = 3
GYRO_CALIB_STAT_BIT_START : int = 5
MAG_CALIB_STAT_BIT_START : int  = 1
SYS_CALIB_STAT_BIT_START : int  = 7

# Length Constants
OPR_MODE_LENGTH : int           = 4
PWR_MODE_LENGTH : int           = 2
CALIB_STAT_BIT_LENGTH : int     = 2

# Covariances Constants
ACC_NOISE_DENSITY: float   = 190 # in µg / sqrt(Hz)
ACC_MAX_BANDWIDTH : float  = 500 # in Hz
GYRO_NOISE_DENSITY : float = 0.043 # in deg /s / sqrt(Hz)
GRYO_MAX_BANDWIDTH : float  = 523 # in Hz
MAG_PRECISION : float =    2.5 # in deg

class BNO055_Handler():
    # Units and Scale factors
    ACC_UNIT : int =             0 # 0 for m.s^-2 | 1 for m.g
    RATE_UNIT : int =            0 # 0 for dps    | 1 for rps
    ANGLE_UNIT : int =           0 # 0 for deg    | 1 for rad

    ACC_SCALE : float =          1.0
    RATE_SCALE : float =         1.0
    ANGLE_SCALE : float =        1.0
    QUATRERNION_SCALE : float =  1.0

    # Variances
    ACC_VARIANCE : float = (ACC_NOISE_DENSITY * G * 10**(-6) )**2 * ACC_MAX_BANDWIDTH
    GYRO_VARIANCE : float = (GYRO_NOISE_DENSITY * pi / 180)**2 * GRYO_MAX_BANDWIDTH 
    MAG_VARIANCE : float =   ((pi / 180) * MAG_PRECISION / 3) ** 2
    ANGLE_VARIANCE : float = max(MAG_VARIANCE, GYRO_VARIANCE * TIME_SAMPLING)

    # Measurements
    Acc_x : float =  0.0
    Acc_y : float =  0.0
    Acc_z : float =  0.0

    Gyro_x : float = 0.0
    Gyro_y : float = 0.0
    Gyro_z : float = 0.0
    
    Quat_w : float = 0.0
    Quat_x : float = 0.0
    Quat_y : float = 0.0
    Quat_z : float = 0.0

    # Status
    Acc_Calib_Stat : uint8 = 0
    Gyro_Calib_Stat : uint8 = 0
    Mag_Calib_Stat : uint8 = 0
    Sys_Calib_Stat : uint8 = 0

    
    def __init__(self, bus="/dev/i2c-1", addr=0x29):
        # I2C Parameters
        self.device = I2CDevice(bus=bus, addr=addr)

        time.sleep(START_DELAY) # Datasheet Specifications
        
        try:
            self.Setup()
        except:
            pass

        return
    
    def Setup(self) -> None:
        # Setting and Configuration Mode
        self.Set_Operation_Mode(BNO055OperationMode.CONFIG_MODE)
        self.Reset()
        self.Set_Power_Mode(mode=BNO055PowerMode.NORMAL_MODE)

        # Setting Units/Scales
        self.Set_Acceleration_Unit(BNO055Units.ACC_MG)
        self.Set_Rates_Unit(BNO055Units.RATE_RPS)
        self.Set_Quaternion_Unit()

        # Operating Mode
        self.Set_Operation_Mode(BNO055OperationMode.NDOF_MODE)

        return

    def Reset(self) -> None:
        self.device.write_bit(BNO055Register.Page0.SYS_TRIGGER.value, RST_SYS_BIT_START, 1) # Reset
        time.sleep(POR_DELAY)   # Datasheet Specifications
        self.device.write_bit(BNO055Register.Page0.SYS_TRIGGER.value, RST_SYS_BIT_START, 0) # Clear Reset

        return

    def Set_Power_Mode(self, mode : BNO055OperationMode) -> None:
        self.device.write_bits(BNO055Register.Page0.PWR_MODE.value, PWR_MODE_BIT_START, PWR_MODE_BIT_START, mode.value)
        return
    
    def Set_Operation_Mode(self, mode : BNO055OperationMode) -> None:
        self.device.write_bits(BNO055Register.Page0.OPR_MODE.value, OPR_MODE_BIT_START, OPR_MODE_BIT_START, mode.value)
        return
    
    def Set_Acceleration_Unit(self, unit : BNO055Units) -> None:
        self.device.write_bit(BNO055Register.Page0.UNIT_SEL.value, ACC_UNIT_BIT_START, unit.value)
        self.ACC_UNIT = unit.value

        if (unit.value == BNO055Units.ACC_MS2.value) : 
            self.ACC_SCALE = 100.0  # 1 ms2 par 100 LSB
        else : 
            self.ACC_SCALE = 1000.0 / G # 1mg par 1 LSB
        return
    
    def Set_Rates_Unit(self, unit : BNO055Units) -> None:
        self.device.write_bit(BNO055Register.Page0.UNIT_SEL.value, RATE_UNIT_BIT_START, unit.value)
        self.RATE_UNIT = unit.value
        
        if (unit.value == BNO055Units.RATE_RPS.value) : 
            self.RATE_SCALE = 900.0              # 1 rps par 900 LSB
        else : 
            self.RATE_SCALE = 16.0  * 180 / pi   # 1 dps par 16 LSB
        
        return
    
    def Set_Angles_Unit(self, unit : BNO055Units) -> None:
        self.device.write_bit(BNO055Register.Page0.UNIT_SEL.value, ANGLE_UNIT_BIT_START, unit.value)
        self.ANGLE_UNIT = unit.value
        
        if (unit.value == BNO055Units.ANGLE_RAD.value) : 
            self.ANGLE_SCALE = 900.0
        else : 
            self.ANGLE_SCALE = 16.0 * 180 / pi
        
        return

    def Set_Quaternion_Unit(self) -> None:
        self.QUATRERNION_SCALE = 2**14 
        self.Set_Angles_Unit(BNO055Units.ANGLE_RAD)
        return
 
    def Get_Quaternion(self) -> None:
        raw_data = self.device.read_bytes(BNO055Register.Page0.QUA_DATA_W_LSB.value, 8)
    
        self.Quat_w = int16((raw_data[1] << 8) | raw_data[0]) / self.QUATRERNION_SCALE
        self.Quat_x = int16((raw_data[3] << 8) | raw_data[2]) / self.QUATRERNION_SCALE
        self.Quat_y = int16((raw_data[5] << 8) | raw_data[4]) / self.QUATRERNION_SCALE
        self.Quat_z = int16((raw_data[7] << 8) | raw_data[6]) / self.QUATRERNION_SCALE

        return

    def Get_Linear_Acceleration(self) -> None:
        """
        Docstring for Get_Linear_Acceleration \\
        acceleration in m.s^-2  \\
        
        :param self: Description
        """
        raw_data = self.device.read_bytes(BNO055Register.Page0.LIA_DATA_X_LSB.value, 6)
        
        self.Acc_x = int16((raw_data[1] << 8) | raw_data[0]) / self.ACC_SCALE
        self.Acc_y = int16((raw_data[3] << 8) | raw_data[2]) / self.ACC_SCALE
        self.Acc_y = int16((raw_data[5] << 8) | raw_data[4]) / self.ACC_SCALE

        return

    def Get_Angular_Velocity(self) -> None:
        raw_data = self.device.read_bytes(BNO055Register.Page0.GYR_DATA_X_LSB.value, 6)

        self.Gyro_x = int16((raw_data[1] << 8) | raw_data[0]) / self.RATE_SCALE
        self.Gyro_y = int16((raw_data[3] << 8) | raw_data[2]) / self.RATE_SCALE
        self.Gyro_z = int16((raw_data[5] << 8) | raw_data[4]) / self.RATE_SCALE

        return

    def Get_Euler_Angles(self) -> None:
        raw_data = self.device.read_bytes(BNO055Register.Page0.EUL_HEADING_LSB.value, 6)

        self.Heading = int16((raw_data[1] << 8) | raw_data[0]) / self.ANGLE_SCALE
        self.Roll = int16((raw_data[3] << 8) | raw_data[2])    / self.ANGLE_SCALE
        self.Pitch = int16((raw_data[5] << 8) | raw_data[4])   / self.ANGLE_SCALE

        return

    def Get_Calibration_Status(self) -> None:
        self.Acc_Calib_Stat = self.device.read_bits(BNO055Register.Page0.CALIB_STAT.value, ACC_CALIB_STAT_BIT_START, CALIB_STAT_BIT_LENGTH )
        self.Gyro_Calib_Stat = self.device.read_bits(BNO055Register.Page0.CALIB_STAT.value, GYRO_CALIB_STAT_BIT_START, CALIB_STAT_BIT_LENGTH )
        self.Mag_Calib_Stat = self.device.read_bits(BNO055Register.Page0.CALIB_STAT.value, MAG_CALIB_STAT_BIT_START, CALIB_STAT_BIT_LENGTH )
        self.Sys_Calib_Stat = self.device.read_bits(BNO055Register.Page0.CALIB_STAT.value, SYS_CALIB_STAT_BIT_START, CALIB_STAT_BIT_LENGTH )
        return
    
    def Get_ID(self) -> bool:
        return self.device.read_byte(BNO055Register.Page0.CHIP_ID.value) == BNO055_ID.CHIP_ID.value

