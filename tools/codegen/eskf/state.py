## @brief indices of the nominal state exported to the firmware.
class State:
    POS = slice(0, 3)
    VEL = slice(3, 6)
    QUAT = slice(6, 10)  ##< body-to-world quaternion in scalar-first order.
    GYRO_BIAS = slice(10, 13)
    ACCEL_BIAS = slice(13, 16)
    BARO_BIAS = 16
    GND_HEIGHT = 17

    DIM = 18


## @brief indices of the local error state used by the covariance.
# @details attitude uses a three-component rotation vector.
class ErrorState:
    POS = slice(0, 3)
    VEL = slice(3, 6)
    ATT = slice(6, 9)
    GYRO_BIAS = slice(9, 12)
    ACCEL_BIAS = slice(12, 15)
    BARO_BIAS = 15
    GND_HEIGHT = 16

    DIM = 17


## @brief indices of the body-frame gyroscope and accelerometer measurements.
class IMU:
    GYRO = slice(0, 3)
    ACCEL = slice(3, 6)

    DIM = 6


## @brief indices of the diagonal process-noise covariance.
# @details the first two blocks perturb the imu readings. the rest are per-step increments.
class ProcessNoise:
    GYRO = slice(0, 3)
    ACCEL = slice(3, 6)
    GYRO_BIAS = slice(6, 9)
    ACCEL_BIAS = slice(9, 12)
    BARO_BIAS = 12
    GND_HEIGHT = 13

    DIM = 14
