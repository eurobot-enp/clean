from enum import Enum
from numpy import uint8


class BNO055Register():
    """BNO055 Register Map"""
    class Page0(Enum):
        """BNO055 Register Map - Page 0"""
        CHIP_ID                = uint8(0x00)
        ACC_ID                 = uint8(0x01)
        MAG_ID                 = uint8(0x02)
        GYR_ID                 = uint8(0x03)
        SW_REV_ID_LSB          = uint8(0x04)
        SW_REV_ID_MSB          = uint8(0x05)
        BL_REV_ID              = uint8(0x06)
        PAGE_ID                = uint8(0x07)

        # Sensor Data
        ACC_DATA_X_LSB         = uint8(0x08)
        ACC_DATA_X_MSB         = uint8(0x09)
        ACC_DATA_Y_LSB         = uint8(0x0A)
        ACC_DATA_Y_MSB         = uint8(0x0B)
        ACC_DATA_Z_LSB         = uint8(0x0C)
        ACC_DATA_Z_MSB         = uint8(0x0D)

        MAG_DATA_X_LSB         = uint8(0x0E)
        MAG_DATA_X_MSB         = uint8(0x0F)
        MAG_DATA_Y_LSB         = uint8(0x10)
        MAG_DATA_Y_MSB         = uint8(0x11)
        MAG_DATA_Z_LSB         = uint8(0x12)
        MAG_DATA_Z_MSB         = uint8(0x13)

        GYR_DATA_X_LSB         = uint8(0x14)
        GYR_DATA_X_MSB         = uint8(0x15)
        GYR_DATA_Y_LSB         = uint8(0x16)
        GYR_DATA_Y_MSB         = uint8(0x17)
        GYR_DATA_Z_LSB         = uint8(0x18)
        GYR_DATA_Z_MSB         = uint8(0x19)

        # Euler Angles
        EUL_HEADING_LSB        = uint8(0x1A)
        EUL_HEADING_MSB        = uint8(0x1B)
        EUL_ROLL_LSB           = uint8(0x1C)
        EUL_ROLL_MSB           = uint8(0x1D)
        EUL_PITCH_LSB          = uint8(0x1E)
        EUL_PITCH_MSB          = uint8(0x1F)

        # Quaternion
        QUA_DATA_W_LSB         = uint8(0x20)
        QUA_DATA_W_MSB         = uint8(0x21)
        QUA_DATA_X_LSB         = uint8(0x22)
        QUA_DATA_X_MSB         = uint8(0x23)
        QUA_DATA_Y_LSB         = uint8(0x24)
        QUA_DATA_Y_MSB         = uint8(0x25)
        QUA_DATA_Z_LSB         = uint8(0x26)
        QUA_DATA_Z_MSB         = uint8(0x27)

        # Linear Acceleration
        LIA_DATA_X_LSB         = uint8(0x28)
        LIA_DATA_X_MSB         = uint8(0x29)
        LIA_DATA_Y_LSB         = uint8(0x2A)
        LIA_DATA_Y_MSB         = uint8(0x2B)
        LIA_DATA_Z_LSB         = uint8(0x2C)
        LIA_DATA_Z_MSB         = uint8(0x2D)

        # Gravity Vector
        GRV_DATA_X_LSB         = uint8(0x2E)
        GRV_DATA_X_MSB         = uint8(0x2F)
        GRV_DATA_Y_LSB         = uint8(0x30)
        GRV_DATA_Y_MSB         = uint8(0x31)
        GRV_DATA_Z_LSB         = uint8(0x32)
        GRV_DATA_Z_MSB         = uint8(0x33)

        # System Status
        TEMP                   = uint8(0x34)
        CALIB_STAT             = uint8(0x35)
        ST_RESULT              = uint8(0x36)
        INT_STATUS             = uint8(0x37)
        SYS_CLK_STATUS         = uint8(0x38)
        SYS_STATUS             = uint8(0x39)
        SYS_ERR                = uint8(0x3A)

        UNIT_SEL               = uint8(0x3B)
        OPR_MODE               = uint8(0x3D)
        PWR_MODE               = uint8(0x3E)
        SYS_TRIGGER            = uint8(0x3F)
        TEMP_SOURCE            = uint8(0x40)

        # Calibration Offsets
        ACC_OFFSET_X_LSB       = uint8(0x55)
        ACC_OFFSET_X_MSB       = uint8(0x56)
        ACC_OFFSET_Y_LSB       = uint8(0x57)
        ACC_OFFSET_Y_MSB       = uint8(0x58)
        ACC_OFFSET_Z_LSB       = uint8(0x59)
        ACC_OFFSET_Z_MSB       = uint8(0x5A)

        MAG_OFFSET_X_LSB       = uint8(0x5B)
        MAG_OFFSET_X_MSB       = uint8(0x5C)
        MAG_OFFSET_Y_LSB       = uint8(0x5D)
        MAG_OFFSET_Y_MSB       = uint8(0x5E)
        MAG_OFFSET_Z_LSB       = uint8(0x5F)
        MAG_OFFSET_Z_MSB       = uint8(0x60)

        GYR_OFFSET_X_LSB       = uint8(0x61)
        GYR_OFFSET_X_MSB       = uint8(0x62)
        GYR_OFFSET_Y_LSB       = uint8(0x63)
        GYR_OFFSET_Y_MSB       = uint8(0x64)
        GYR_OFFSET_Z_LSB       = uint8(0x65)
        GYR_OFFSET_Z_MSB       = uint8(0x66)

        ACC_RADIUS_LSB         = uint8(0x67)
        ACC_RADIUS_MSB         = uint8(0x68)
        MAG_RADIUS_LSB         = uint8(0x69)
        MAG_RADIUS_MSB         = uint8(0x6A)

    class Page1(Enum):
        """BNO055 Register Map - Page 1"""
        PAGE_ID                = uint8(0x07)

        ACC_CONFIG             = uint8(0x08)
        MAG_CONFIG             = uint8(0x09)
        GYR_CONFIG_0           = uint8(0x0A)
        GYR_CONFIG_1           = uint8(0x0B)
        ACC_SLEEP_CONFIG       = uint8(0x0C)
        GYR_SLEEP_CONFIG       = uint8(0x0D)
        INT_MSK                = uint8(0x0F)
        INT_EN                 = uint8(0x10)
        ACC_AM_THRES           = uint8(0x11)
        ACC_INT_SETTINGS       = uint8(0x12)
        ACC_HG_DURATION        = uint8(0x13)
        ACC_HG_THRESH          = uint8(0x14)
        ACC_NM_THRESH          = uint8(0x15)
        ACC_NM_SET             = uint8(0x16)
        GYR_INT_SETTINGS       = uint8(0x17)
        GYR_HR_X_SET           = uint8(0x18)
        GYR_DUR_X              = uint8(0x19)
        GYR_HR_Y_SET           = uint8(0x1A)
        GYR_DUR_Y              = uint8(0x1B)
        GYR_HR_Z_SET           = uint8(0x1C)
        GYR_DUR_Z              = uint8(0x1D)
        GYR_AM_THRESH          = uint8(0x1E)
        GYR_AM_SET             = uint8(0x1F)


class BNO055OperationMode(Enum):
    """BNO055 Operation Modes - start 3 - length 4bits"""
    CONFIG_MODE            = uint8(0x00)
    ACCONLY_MODE           = uint8(0x01)
    MAGONLY_MODE           = uint8(0x02)
    GYROONLY_MODE          = uint8(0x03)
    ACCMAG_MODE            = uint8(0x04)
    ACCGYRO_MODE           = uint8(0x05)
    MAGGYRO_MODE           = uint8(0x06)
    AMG_MODE               = uint8(0x07)
    IMU_MODE               = uint8(0x08)
    COMPASS_MODE           = uint8(0x09)
    M4G_MODE               = uint8(0x0A)
    NDOF_FMC_OFF_MODE      = uint8(0x0B)
    NDOF_MODE              = uint8(0x0C)


class BNO055PowerMode(Enum):
    """BNO055 Operation Modes - start 1 - length 2bits"""
    NORMAL_MODE            = uint8(0x00)
    LOW_POWER_MODE         = uint8(0x01)
    SUSPEND_MODE           = uint8(0x02)

# Range Classes
class BNO055AccelRange(Enum):
    """BNO055 Senitivity"""
    RANGE_2G               = uint8(0x00)
    RANGE_4G               = uint8(0x01)
    RANGE_8G               = uint8(0x02)
    RANGE_16G              = uint8(0x03)

class BNO055GyroRange(Enum):
    """BNO055 Senitivity"""
    RANGE_2000DPS          = uint8(0x00)
    RANGE_1000DPS          = uint8(0x01)
    RANGE_500DPS           = uint8(0x02)
    RANGE_250DPS           = uint8(0x03)
    RANGE_125DPS           = uint8(0x04)


# Range Classes
class BNO055AccelBandwidth(Enum):
    """BNO055 Senitivity"""
    BAND_7_81HZ            = uint8(0x00)
    BAND_15_63HZ           = uint8(0x01)
    BAND_31_25HZ           = uint8(0x02)
    BAND_62_5HZ            = uint8(0x03)
    BAND_125HZ             = uint8(0x04)
    BAND_250HZ             = uint8(0x05)
    BAND_500HZ             = uint8(0x06)
    BAND_1000HZ            = uint8(0x07)

class BNO055GyroBandwidth(Enum):
    """BNO055 Senitivity"""
    BAND_523HZ            = uint8(0x00)
    BAND_230HZ            = uint8(0x01)
    BAND_116HZ            = uint8(0x02)
    BAND_47HZ             = uint8(0x03)
    BAND_23HZ             = uint8(0x04)
    BAND_12HZ             = uint8(0x05)
    BAND_64HZ             = uint8(0x06)
    BAND_32HZ             = uint8(0x07)

class BNO055Units(Enum):
    """BNO055 Units Selection"""
    ACC_MS2               = uint8(0x00)
    ACC_MG                = uint8(0X01)

    RATE_DPS              = uint8(0x00)
    RATE_RPS              = uint8(0x01)

    ANGLE_DEG             = uint8(0x00)
    ANGLE_RAD             = uint8(0x01)

class BNO055_ID(Enum):
    """BNO055 Default ID"""
    CHIP_ID                = uint8(0xA0)
    ACC_ID                 = uint8(0xFB)
    MAG_ID                 = uint8(0x32)
    GYR_ID                 = uint8(0x0F)
