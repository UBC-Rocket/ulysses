#ifndef ULYSSES_SVC_PX4_LOG
#define ULYSSES_SVC_PX4_LOG

#include <stdbool.h>
#include <stdint.h>

#include "ulysses/status.h"

/**
 * @brief PX4 ULog flight data recorder service instance
 *
 * Call all functions on an instance from a single task (never from an ISR).
 */
typedef struct px4_log px4_log_t;

/** @name PX4 uORB fixed array counts */
/** @{ */
#define PX4_LOG_ACTUATOR_OUTPUTS_COUNT (16)
#define PX4_LOG_ACTUATOR_MOTORS_COUNT (12)
#define PX4_LOG_ACTUATOR_SERVOS_COUNT (15)
#define PX4_LOG_ESC_STATUS_MAX (12)
/** @} */

enum px4_log_event_level {
    PX4_LOG_EVENT_EMERG = '0',   ///< System unusable
    PX4_LOG_EVENT_ALERT = '1',   ///< Immediate action needed
    PX4_LOG_EVENT_CRIT = '2',    ///< Critical condition
    PX4_LOG_EVENT_ERR = '3',     ///< Error condition
    PX4_LOG_EVENT_WARNING = '4', ///< Warning condition
    PX4_LOG_EVENT_NOTICE = '5',  ///< Significant normal condition
    PX4_LOG_EVENT_INFO = '6',    ///< Informational message
    PX4_LOG_EVENT_DEBUG = '7',   ///< Debug message
};

enum px4_log_arming_state {
    PX4_LOG_ARMING_STATE_DISARMED = 1, ///< Vehicle disarmed
    PX4_LOG_ARMING_STATE_ARMED = 2,    ///< Vehicle armed
};

// PX4-specific:
// enum px4_log_nav_state {
//     PX4_LOG_NAV_STATE_MANUAL = 0,
//     PX4_LOG_NAV_STATE_ALTCTL = 1,
//     PX4_LOG_NAV_STATE_POSCTL = 2,
//     PX4_LOG_NAV_STATE_AUTO_MISSION = 3,
//     PX4_LOG_NAV_STATE_AUTO_LOITER = 4,
//     PX4_LOG_NAV_STATE_AUTO_RTL = 5,
//     PX4_LOG_NAV_STATE_ACRO = 10,
//     PX4_LOG_NAV_STATE_DESCEND = 12,
//     PX4_LOG_NAV_STATE_TERMINATION = 13,
//     PX4_LOG_NAV_STATE_OFFBOARD = 14,
//     PX4_LOG_NAV_STATE_STAB = 15,
//     PX4_LOG_NAV_STATE_AUTO_TAKEOFF = 17,
//     PX4_LOG_NAV_STATE_AUTO_LAND = 18,
// };
//
// enum px4_log_vehicle_type {
//     PX4_LOG_VEHICLE_TYPE_UNSPECIFIED = 0,
//     PX4_LOG_VEHICLE_TYPE_ROTARY_WING = 1,
//     PX4_LOG_VEHICLE_TYPE_FIXED_WING = 2,
//     PX4_LOG_VEHICLE_TYPE_ROVER = 3,
//     PX4_LOG_VEHICLE_TYPE_AIRSHIP = 4,
// };

enum px4_log_gps_fix_type {
    PX4_LOG_GPS_FIX_NONE = 1,                   ///< No fix
    PX4_LOG_GPS_FIX_2D = 2,                     ///< 2D fix
    PX4_LOG_GPS_FIX_3D = 3,                     ///< 3D fix
    PX4_LOG_GPS_FIX_RTCM_CODE_DIFFERENTIAL = 4, ///< RTCM code differential
    PX4_LOG_GPS_FIX_RTK_FLOAT = 5,              ///< RTK float
    PX4_LOG_GPS_FIX_RTK_FIXED = 6,              ///< RTK fixed
    PX4_LOG_GPS_FIX_EXTRAPOLATED = 8,           ///< Extrapolated fix
};

enum px4_log_distance_sensor_type {
    PX4_LOG_DISTANCE_SENSOR_LASER = 0,      ///< Laser rangefinder / LiDAR
    PX4_LOG_DISTANCE_SENSOR_ULTRASOUND = 1, ///< Ultrasonic sensor
    PX4_LOG_DISTANCE_SENSOR_INFRARED = 2,   ///< Infrared sensor
    PX4_LOG_DISTANCE_SENSOR_RADAR = 3,      ///< Radar sensor
};

enum px4_log_battery_warning {
    PX4_LOG_BATTERY_WARNING_NONE = 0,      ///< No warning
    PX4_LOG_BATTERY_WARNING_LOW = 1,       ///< Low battery
    PX4_LOG_BATTERY_WARNING_CRITICAL = 2,  ///< Critical battery
    PX4_LOG_BATTERY_WARNING_EMERGENCY = 3, ///< Emergency battery
    PX4_LOG_BATTERY_WARNING_FAILED = 4,    ///< Battery failed
    PX4_LOG_BATTERY_WARNING_UNHEALTHY = 6, ///< Battery unhealthy
    PX4_LOG_BATTERY_WARNING_CHARGING = 7,  ///< Battery charging
};

struct px4_log_event {
    enum px4_log_event_level level; ///< Event severity
    const char *message;            ///< NUL-terminated message text
};

struct px4_log_sensor_combined {
    float gyro_rad[3]; ///< Body angular rate [rad/s]
    // uint32_t gyro_integral_dt;                 // PX4-specific
    // int32_t accelerometer_timestamp_relative;  // PX4-specific
    float accelerometer_m_s2[3]; ///< Body specific force [m/s^2]
    // uint32_t accelerometer_integral_dt;        // PX4-specific
    uint8_t accelerometer_clipping; ///< Accel axis clipping bitmask
    uint8_t gyro_clipping;          ///< Gyro axis clipping bitmask
};

struct px4_log_sensor_accel {
    uint64_t timestamp_sample; ///< Raw sample capture timestamp [us]
    float x;                   ///< X-axis acceleration [m/s^2]
    float y;                   ///< Y-axis acceleration [m/s^2]
    float z;                   ///< Z-axis acceleration [m/s^2]
    float temperature;         ///< Sensor temperature [degC]
    uint8_t clip_counter[3];   ///< Per-axis clipping event counters
};

struct px4_log_sensor_gyro {
    uint64_t timestamp_sample; ///< Raw sample capture timestamp [us]
    float x;                   ///< X-axis angular velocity [rad/s]
    float y;                   ///< Y-axis angular velocity [rad/s]
    float z;                   ///< Z-axis angular velocity [rad/s]
    float temperature;         ///< Sensor temperature [degC]
    uint8_t clip_counter[3];   ///< Per-axis clipping event counters
};

struct px4_log_vehicle_air_data {
    uint64_t timestamp_sample; ///< Raw sample capture timestamp [us]
    float baro_alt_meter;      ///< Pressure altitude above MSL [m]
    float baro_pressure_pa;    ///< Static pressure [Pa]
    float ambient_temperature; ///< Ambient temperature [degC]
    float rho;                 ///< Air density [kg/m^3]
};

struct px4_log_vehicle_magnetometer {
    uint64_t timestamp_sample; ///< Raw sample capture timestamp [us]
    float magnetometer_ga[3];  ///< Body magnetic field [Gauss]
};

struct px4_log_distance_sensor {
    float min_distance;     ///< Minimum measurable distance [m]
    float max_distance;     ///< Maximum measurable distance [m]
    float current_distance; ///< Measured distance [m]
    float variance;         ///< Measurement variance [m^2]
    int8_t signal_quality;  ///< Signal quality (-1 unknown, 0..100%)
    uint8_t type;           ///< Sensor type (enum px4_log_distance_sensor_type)
    // float h_fov;         // PX4-specific
    // float v_fov;         // PX4-specific
    // float q[4];          // PX4-specific
    // uint8_t orientation; // PX4-specific
};

struct px4_log_sensor_gps {
    double latitude_deg;         ///< Latitude [deg]
    double longitude_deg;        ///< Longitude [deg]
    double altitude_msl_m;       ///< Altitude above MSL [m]
    double altitude_ellipsoid_m; ///< Altitude above WGS84 ellipsoid [m]
    float eph;                   ///< Horizontal position accuracy [m]
    float epv;                   ///< Vertical position accuracy [m]
    float vel_m_s;               ///< Ground speed [m/s]
    float cog_rad;               ///< Course over ground [rad]
    uint8_t fix_type;            ///< GPS fix type (enum px4_log_gps_fix_type)
    uint8_t satellites_used;     ///< Number of satellites used
};

struct px4_log_vehicle_attitude {
    uint64_t timestamp_sample; ///< Estimator sample timestamp [us]
    float q[4];                ///< Body-to-NED attitude quaternion [w, x, y, z]
    // float delta_q_reset[4];     // PX4-specific
    // uint8_t quat_reset_counter; // PX4-specific
};

struct px4_log_vehicle_attitude_setpoint {
    // float yaw_sp_move_rate; // PX4-specific
    float q_d[4];         ///< Desired attitude quaternion [w, x, y, z]
    float thrust_body[3]; ///< Normalized body thrust setpoint [-1, 1]
};

struct px4_log_vehicle_angular_velocity {
    uint64_t timestamp_sample; ///< Raw sample capture timestamp [us]
    float xyz[3];              ///< Filtered body angular velocity [rad/s]
};

struct px4_log_vehicle_rates_setpoint {
    float roll;           ///< Desired roll rate [rad/s]
    float pitch;          ///< Desired pitch rate [rad/s]
    float yaw;            ///< Desired yaw rate [rad/s]
    float thrust_body[3]; ///< Normalized body thrust setpoint [-1, 1]
};

struct px4_log_vehicle_acceleration {
    uint64_t timestamp_sample; ///< Raw sample capture timestamp [us]
    float xyz[3];              ///< Filtered body acceleration [m/s^2]
};

struct px4_log_vehicle_thrust_setpoint {
    uint64_t timestamp_sample; ///< Controller sample timestamp [us]
    float xyz[3];              ///< Normalized thrust setpoint [-1, 1]
};

struct px4_log_vehicle_torque_setpoint {
    uint64_t timestamp_sample; ///< Controller sample timestamp [us]
    float xyz[3];              ///< Normalized torque setpoint [-1, 1]
};

struct px4_log_vehicle_local_position {
    uint64_t timestamp_sample; ///< Estimator sample timestamp [us]
    bool xy_global;            ///< True if horizontal position has a global reference
    bool z_global;             ///< True if vertical position has a global reference
    float x;                   ///< North position [m]
    float y;                   ///< East position [m]
    float z;                   ///< Down position [m]
    float vx;                  ///< North velocity [m/s]
    float vy;                  ///< East velocity [m/s]
    float vz;                  ///< Down velocity [m/s]
    float ax;                  ///< North acceleration [m/s^2]
    float ay;                  ///< East acceleration [m/s^2]
    float az;                  ///< Down acceleration [m/s^2]
    float heading;             ///< Heading relative to true north [rad]
    float eph;                 ///< Horizontal position std dev [m]
    float epv;                 ///< Vertical position std dev [m]
    float evh;                 ///< Horizontal velocity std dev [m/s]
    float evv;                 ///< Vertical velocity std dev [m/s]
    float dist_bottom;         ///< Distance to ground [m]
    bool dist_bottom_valid;    ///< True if dist_bottom is valid
    bool dead_reckoning;       ///< True if estimating via dead reckoning
};

struct px4_log_vehicle_local_position_setpoint {
    float x;               ///< Desired north position [m]
    float y;               ///< Desired east position [m]
    float z;               ///< Desired down position [m]
    float vx;              ///< Desired north velocity [m/s]
    float vy;              ///< Desired east velocity [m/s]
    float vz;              ///< Desired down velocity [m/s]
    float acceleration[3]; ///< Desired NED acceleration [m/s^2]
    float thrust[3];       ///< Normalized NED thrust setpoint [-1, 1]
    float yaw;             ///< Desired yaw [rad]
    float yawspeed;        ///< Desired yaw rate [rad/s]
};

struct px4_log_trajectory_setpoint {
    float position[3];     ///< Desired NED position [m]
    float velocity[3];     ///< Desired NED velocity [m/s]
    float acceleration[3]; ///< Desired NED acceleration [m/s^2]
    float jerk[3];         ///< Desired NED jerk [m/s^3]
    float yaw;             ///< Desired yaw [rad]
    float yawspeed;        ///< Desired yaw rate [rad/s]
};

struct px4_log_vehicle_global_position {
    uint64_t timestamp_sample; ///< Estimator sample timestamp [us]
    double lat;                ///< Latitude [deg]
    double lon;                ///< Longitude [deg]
    float alt;                 ///< Altitude above MSL [m]
    float alt_ellipsoid;       ///< Altitude above WGS84 ellipsoid [m]
    bool lat_lon_valid;        ///< True if lat/lon estimate is valid
    bool alt_valid;            ///< True if altitude estimate is valid
    float eph;                 ///< Horizontal position std dev [m]
    float epv;                 ///< Vertical position std dev [m]
    float terrain_alt;         ///< Terrain altitude above MSL [m]
    bool terrain_alt_valid;    ///< True if terrain_alt is valid
    bool dead_reckoning;       ///< True if estimating via dead reckoning
};

struct px4_log_estimator_sensor_bias {
    uint64_t timestamp_sample; ///< Estimator sample timestamp [us]
    float gyro_bias[3];        ///< Estimated gyro bias [rad/s]
    bool gyro_bias_valid;      ///< True if gyro_bias is valid
    float accel_bias[3];       ///< Estimated accel bias [m/s^2]
    bool accel_bias_valid;     ///< True if accel_bias is valid
    float mag_bias[3];         ///< Estimated mag bias [Gauss]
    bool mag_bias_valid;       ///< True if mag_bias is valid
};

struct px4_log_actuator_outputs {
    uint32_t noutputs;                            ///< Number of valid outputs
    float output[PX4_LOG_ACTUATOR_OUTPUTS_COUNT]; ///< Actuator output values
};

struct px4_log_actuator_motors {
    uint64_t timestamp_sample; ///< Control sample timestamp [us]
    // uint16_t reversible_flags; // PX4-specific
    float control[PX4_LOG_ACTUATOR_MOTORS_COUNT]; ///< Normalized motor commands
};

struct px4_log_actuator_servos {
    uint64_t timestamp_sample;                    ///< Control sample timestamp [us]
    float control[PX4_LOG_ACTUATOR_SERVOS_COUNT]; ///< Normalized servo commands
};

struct px4_log_esc_report {
    uint64_t timestamp;        ///< Report timestamp [us]
    uint32_t esc_errorcount;   ///< Cumulative ESC error count
    int32_t esc_rpm;           ///< Motor electrical/mechanical RPM
    float esc_voltage;         ///< ESC input voltage [V]
    float esc_current;         ///< ESC phase/bus current [A]
    float esc_temperature;     ///< ESC temperature [degC]
    int16_t motor_temperature; ///< Motor temperature [degC]
    // uint8_t esc_state;         // PX4-specific
    // uint8_t actuator_function; // PX4-specific
    uint16_t failures; ///< ESC failure bitmask
    int8_t esc_power;  ///< Applied power output [0..100%]
};

struct px4_log_esc_status {
    // uint16_t counter;           // PX4-specific
    uint8_t esc_count; ///< Number of connected ESCs
    // uint8_t esc_connectiontype; // PX4-specific
    uint16_t esc_online_flags;                             ///< Bitmask of online ESCs
    uint16_t esc_armed_flags;                              ///< Bitmask of armed ESCs
    struct px4_log_esc_report esc[PX4_LOG_ESC_STATUS_MAX]; ///< Per-ESC telemetry reports
};

struct px4_log_battery_status {
    bool connected;          ///< True if battery is connected
    float voltage_v;         ///< Pack voltage [V]
    float current_a;         ///< Instantaneous pack current [A]
    float current_average_a; ///< Filtered pack current [A]
    float discharged_mah;    ///< Cumulative discharged capacity [mAh]
    float remaining;         ///< Remaining state of charge [0.0..1.0]
    float time_remaining_s;  ///< Estimated remaining runtime [s]
    float temperature;       ///< Battery temperature [degC]
    uint8_t cell_count;      ///< Number of cells in series
    uint16_t faults;         ///< Battery fault bitmask
    uint8_t warning;         ///< Warning level (enum px4_log_battery_warning)
};

struct px4_log_vehicle_status {
    uint64_t armed_time;   ///< Timestamp when armed [us]
    uint64_t takeoff_time; ///< Timestamp when takeoff detected [us]
    uint8_t arming_state;  ///< Arming state (enum px4_log_arming_state)
    // uint8_t nav_state;                // PX4-specific
    // uint16_t failure_detector_status; // PX4-specific
    // uint8_t vehicle_type;             // PX4-specific
    bool failsafe; ///< True if in failsafe
    // bool rc_signal_lost;              // PX4-specific
    // bool data_link_lost;              // PX4-specific
    // bool gcs_connection_lost;         // PX4-specific
};

/**
 * @brief Starts a new logging session
 *
 * @param[in,out] log Initialized logger instance
 *
 * @retval ULS_STATUS_OK Session started
 * @retval ULS_STATUS_BUSY A session is already active or faulted
 * @return Other ULS_STATUS_* error on storage failure
 */
enum uls_status px4_log_start(px4_log_t *log);

/**
 * @brief Flushes buffered data and syncs the active log file to storage
 *
 * A small trailing portion may remain buffered until the next flush or px4_log_stop().
 *
 * @param[in,out] log Initialized logger instance
 *
 * @retval ULS_STATUS_OK Storage synced
 * @retval ULS_STATUS_NOT_READY Logger is idle
 * @retval ULS_STATUS_ERROR Logger is in the fault state
 * @return Other ULS_STATUS_* error on storage failure
 */
enum uls_status px4_log_sync(px4_log_t *log);

/**
 * @brief Stops the active logging session and closes the log file
 *
 * Flushes remaining data, syncs, and closes the file. Resets a faulted logger to idle.
 * Calling when idle is a no-op returning ULS_STATUS_OK.
 *
 * @param[in,out] log Initialized logger instance
 *
 * @retval ULS_STATUS_OK Session closed and returned to idle
 * @return First ULS_STATUS_* error encountered while flushing, syncing, or closing
 */
enum uls_status px4_log_stop(px4_log_t *log);

/**
 * @brief Records a logging dropout
 *
 * @param[in,out] log Initialized logger instance
 * @param duration_ms Duration of the dropout [ms]
 *
 * @retval ULS_STATUS_OK Dropout was logged
 * @retval ULS_STATUS_NOT_READY Logger is idle
 * @retval ULS_STATUS_ERROR Logger is in the fault state
 * @return Other ULS_STATUS_* error on storage failure
 */
enum uls_status px4_log_dropout(px4_log_t *log, uint16_t duration_ms);

/**
 * @brief Logs a diagnostic text event
 *
 * @param[in,out] log Initialized logger instance
 * @param timestamp_us Event timestamp in microseconds
 * @param event Event severity and NUL-terminated message
 *
 * @retval ULS_STATUS_OK Event was logged
 * @retval ULS_STATUS_NOT_READY Logger is idle
 * @retval ULS_STATUS_INVALID_INPUT Invalid event level or message exceeds length limits
 * @retval ULS_STATUS_ERROR Logger is in the fault state
 * @return Other ULS_STATUS_* error on storage failure
 */
enum uls_status px4_log_event(px4_log_t *log, uint64_t timestamp_us,
                              const struct px4_log_event *event);

/**
 * @brief Logs a sensor_combined sample
 *
 * @param[in,out] log Initialized logger instance
 * @param timestamp_us Sample timestamp in microseconds
 * @param sample Sample payload
 *
 * @retval ULS_STATUS_OK Sample was logged
 * @retval ULS_STATUS_NOT_READY Logger is idle
 * @retval ULS_STATUS_NO_SPACE Maximum active subscriptions exceeded
 * @retval ULS_STATUS_ERROR Logger is in the fault state
 * @return Other ULS_STATUS_* error on storage failure
 */
enum uls_status px4_log_sensor_combined(px4_log_t *log, uint64_t timestamp_us,
                                        const struct px4_log_sensor_combined *sample);

/**
 * @brief Logs a sensor_accel sample for a specific IMU instance
 *
 * @param[in,out] log Initialized logger instance
 * @param instance Topic instance index
 * @param timestamp_us Sample timestamp in microseconds
 * @param sample Sample payload
 *
 * @retval ULS_STATUS_OK Sample was logged
 * @retval ULS_STATUS_NOT_READY Logger is idle
 * @retval ULS_STATUS_NO_SPACE Maximum active subscriptions exceeded
 * @retval ULS_STATUS_ERROR Logger is in the fault state
 * @return Other ULS_STATUS_* error on storage failure
 */
enum uls_status px4_log_sensor_accel(px4_log_t *log, uint8_t instance, uint64_t timestamp_us,
                                     const struct px4_log_sensor_accel *sample);

/**
 * @brief Logs a sensor_gyro sample for a specific IMU instance
 *
 * @param[in,out] log Initialized logger instance
 * @param instance Topic instance index
 * @param timestamp_us Sample timestamp in microseconds
 * @param sample Sample payload
 *
 * @retval ULS_STATUS_OK Sample was logged
 * @retval ULS_STATUS_NOT_READY Logger is idle
 * @retval ULS_STATUS_NO_SPACE Maximum active subscriptions exceeded
 * @retval ULS_STATUS_ERROR Logger is in the fault state
 * @return Other ULS_STATUS_* error on storage failure
 */
enum uls_status px4_log_sensor_gyro(px4_log_t *log, uint8_t instance, uint64_t timestamp_us,
                                    const struct px4_log_sensor_gyro *sample);

/**
 * @brief Logs a vehicle_air_data sample
 *
 * @param[in,out] log Initialized logger instance
 * @param timestamp_us Sample timestamp in microseconds
 * @param sample Sample payload
 *
 * @retval ULS_STATUS_OK Sample was logged
 * @retval ULS_STATUS_NOT_READY Logger is idle
 * @retval ULS_STATUS_NO_SPACE Maximum active subscriptions exceeded
 * @retval ULS_STATUS_ERROR Logger is in the fault state
 * @return Other ULS_STATUS_* error on storage failure
 */
enum uls_status px4_log_vehicle_air_data(px4_log_t *log, uint64_t timestamp_us,
                                         const struct px4_log_vehicle_air_data *sample);

/**
 * @brief Logs a vehicle_magnetometer sample
 *
 * @param[in,out] log Initialized logger instance
 * @param timestamp_us Sample timestamp in microseconds
 * @param sample Sample payload
 *
 * @retval ULS_STATUS_OK Sample was logged
 * @retval ULS_STATUS_NOT_READY Logger is idle
 * @retval ULS_STATUS_NO_SPACE Maximum active subscriptions exceeded
 * @retval ULS_STATUS_ERROR Logger is in the fault state
 * @return Other ULS_STATUS_* error on storage failure
 */
enum uls_status px4_log_vehicle_magnetometer(px4_log_t *log, uint64_t timestamp_us,
                                             const struct px4_log_vehicle_magnetometer *sample);

/**
 * @brief Logs a distance_sensor sample
 *
 * @param[in,out] log Initialized logger instance
 * @param timestamp_us Sample timestamp in microseconds
 * @param sample Sample payload
 *
 * @retval ULS_STATUS_OK Sample was logged
 * @retval ULS_STATUS_NOT_READY Logger is idle
 * @retval ULS_STATUS_NO_SPACE Maximum active subscriptions exceeded
 * @retval ULS_STATUS_ERROR Logger is in the fault state
 * @return Other ULS_STATUS_* error on storage failure
 */
enum uls_status px4_log_distance_sensor(px4_log_t *log, uint64_t timestamp_us,
                                        const struct px4_log_distance_sensor *sample);

/**
 * @brief Logs a sensor_gps sample
 *
 * @param[in,out] log Initialized logger instance
 * @param timestamp_us Sample timestamp in microseconds
 * @param sample Sample payload
 *
 * @retval ULS_STATUS_OK Sample was logged
 * @retval ULS_STATUS_NOT_READY Logger is idle
 * @retval ULS_STATUS_NO_SPACE Maximum active subscriptions exceeded
 * @retval ULS_STATUS_ERROR Logger is in the fault state
 * @return Other ULS_STATUS_* error on storage failure
 */
enum uls_status px4_log_sensor_gps(px4_log_t *log, uint64_t timestamp_us,
                                   const struct px4_log_sensor_gps *sample);

/**
 * @brief Logs a vehicle_attitude sample
 *
 * @param[in,out] log Initialized logger instance
 * @param timestamp_us Sample timestamp in microseconds
 * @param sample Sample payload
 *
 * @retval ULS_STATUS_OK Sample was logged
 * @retval ULS_STATUS_NOT_READY Logger is idle
 * @retval ULS_STATUS_NO_SPACE Maximum active subscriptions exceeded
 * @retval ULS_STATUS_ERROR Logger is in the fault state
 * @return Other ULS_STATUS_* error on storage failure
 */
enum uls_status px4_log_vehicle_attitude(px4_log_t *log, uint64_t timestamp_us,
                                         const struct px4_log_vehicle_attitude *sample);

/**
 * @brief Logs a vehicle_attitude_setpoint sample
 *
 * @param[in,out] log Initialized logger instance
 * @param timestamp_us Sample timestamp in microseconds
 * @param sample Sample payload
 *
 * @retval ULS_STATUS_OK Sample was logged
 * @retval ULS_STATUS_NOT_READY Logger is idle
 * @retval ULS_STATUS_NO_SPACE Maximum active subscriptions exceeded
 * @retval ULS_STATUS_ERROR Logger is in the fault state
 * @return Other ULS_STATUS_* error on storage failure
 */
enum uls_status
px4_log_vehicle_attitude_setpoint(px4_log_t *log, uint64_t timestamp_us,
                                  const struct px4_log_vehicle_attitude_setpoint *sample);

/**
 * @brief Logs a vehicle_angular_velocity sample
 *
 * @param[in,out] log Initialized logger instance
 * @param timestamp_us Sample timestamp in microseconds
 * @param sample Sample payload
 *
 * @retval ULS_STATUS_OK Sample was logged
 * @retval ULS_STATUS_NOT_READY Logger is idle
 * @retval ULS_STATUS_NO_SPACE Maximum active subscriptions exceeded
 * @retval ULS_STATUS_ERROR Logger is in the fault state
 * @return Other ULS_STATUS_* error on storage failure
 */
enum uls_status
px4_log_vehicle_angular_velocity(px4_log_t *log, uint64_t timestamp_us,
                                 const struct px4_log_vehicle_angular_velocity *sample);

/**
 * @brief Logs a vehicle_rates_setpoint sample
 *
 * @param[in,out] log Initialized logger instance
 * @param timestamp_us Sample timestamp in microseconds
 * @param sample Sample payload
 *
 * @retval ULS_STATUS_OK Sample was logged
 * @retval ULS_STATUS_NOT_READY Logger is idle
 * @retval ULS_STATUS_NO_SPACE Maximum active subscriptions exceeded
 * @retval ULS_STATUS_ERROR Logger is in the fault state
 * @return Other ULS_STATUS_* error on storage failure
 */
enum uls_status px4_log_vehicle_rates_setpoint(px4_log_t *log, uint64_t timestamp_us,
                                               const struct px4_log_vehicle_rates_setpoint *sample);

/**
 * @brief Logs a vehicle_acceleration sample
 *
 * @param[in,out] log Initialized logger instance
 * @param timestamp_us Sample timestamp in microseconds
 * @param sample Sample payload
 *
 * @retval ULS_STATUS_OK Sample was logged
 * @retval ULS_STATUS_NOT_READY Logger is idle
 * @retval ULS_STATUS_NO_SPACE Maximum active subscriptions exceeded
 * @retval ULS_STATUS_ERROR Logger is in the fault state
 * @return Other ULS_STATUS_* error on storage failure
 */
enum uls_status px4_log_vehicle_acceleration(px4_log_t *log, uint64_t timestamp_us,
                                             const struct px4_log_vehicle_acceleration *sample);

/**
 * @brief Logs a vehicle_thrust_setpoint sample
 *
 * @param[in,out] log Initialized logger instance
 * @param timestamp_us Sample timestamp in microseconds
 * @param sample Sample payload
 *
 * @retval ULS_STATUS_OK Sample was logged
 * @retval ULS_STATUS_NOT_READY Logger is idle
 * @retval ULS_STATUS_NO_SPACE Maximum active subscriptions exceeded
 * @retval ULS_STATUS_ERROR Logger is in the fault state
 * @return Other ULS_STATUS_* error on storage failure
 */
enum uls_status
px4_log_vehicle_thrust_setpoint(px4_log_t *log, uint64_t timestamp_us,
                                const struct px4_log_vehicle_thrust_setpoint *sample);

/**
 * @brief Logs a vehicle_torque_setpoint sample
 *
 * @param[in,out] log Initialized logger instance
 * @param timestamp_us Sample timestamp in microseconds
 * @param sample Sample payload
 *
 * @retval ULS_STATUS_OK Sample was logged
 * @retval ULS_STATUS_NOT_READY Logger is idle
 * @retval ULS_STATUS_NO_SPACE Maximum active subscriptions exceeded
 * @retval ULS_STATUS_ERROR Logger is in the fault state
 * @return Other ULS_STATUS_* error on storage failure
 */
enum uls_status
px4_log_vehicle_torque_setpoint(px4_log_t *log, uint64_t timestamp_us,
                                const struct px4_log_vehicle_torque_setpoint *sample);

/**
 * @brief Logs a vehicle_local_position sample
 *
 * @param[in,out] log Initialized logger instance
 * @param timestamp_us Sample timestamp in microseconds
 * @param sample Sample payload
 *
 * @retval ULS_STATUS_OK Sample was logged
 * @retval ULS_STATUS_NOT_READY Logger is idle
 * @retval ULS_STATUS_NO_SPACE Maximum active subscriptions exceeded
 * @retval ULS_STATUS_ERROR Logger is in the fault state
 * @return Other ULS_STATUS_* error on storage failure
 */
enum uls_status px4_log_vehicle_local_position(px4_log_t *log, uint64_t timestamp_us,
                                               const struct px4_log_vehicle_local_position *sample);

/**
 * @brief Logs a vehicle_local_position_setpoint sample
 *
 * @param[in,out] log Initialized logger instance
 * @param timestamp_us Sample timestamp in microseconds
 * @param sample Sample payload
 *
 * @retval ULS_STATUS_OK Sample was logged
 * @retval ULS_STATUS_NOT_READY Logger is idle
 * @retval ULS_STATUS_NO_SPACE Maximum active subscriptions exceeded
 * @retval ULS_STATUS_ERROR Logger is in the fault state
 * @return Other ULS_STATUS_* error on storage failure
 */
enum uls_status px4_log_vehicle_local_position_setpoint(
    px4_log_t *log, uint64_t timestamp_us,
    const struct px4_log_vehicle_local_position_setpoint *sample);

/**
 * @brief Logs a trajectory_setpoint sample
 *
 * @param[in,out] log Initialized logger instance
 * @param timestamp_us Sample timestamp in microseconds
 * @param sample Sample payload
 *
 * @retval ULS_STATUS_OK Sample was logged
 * @retval ULS_STATUS_NOT_READY Logger is idle
 * @retval ULS_STATUS_NO_SPACE Maximum active subscriptions exceeded
 * @retval ULS_STATUS_ERROR Logger is in the fault state
 * @return Other ULS_STATUS_* error on storage failure
 */
enum uls_status px4_log_trajectory_setpoint(px4_log_t *log, uint64_t timestamp_us,
                                            const struct px4_log_trajectory_setpoint *sample);

/**
 * @brief Logs a vehicle_global_position sample
 *
 * @param[in,out] log Initialized logger instance
 * @param timestamp_us Sample timestamp in microseconds
 * @param sample Sample payload
 *
 * @retval ULS_STATUS_OK Sample was logged
 * @retval ULS_STATUS_NOT_READY Logger is idle
 * @retval ULS_STATUS_NO_SPACE Maximum active subscriptions exceeded
 * @retval ULS_STATUS_ERROR Logger is in the fault state
 * @return Other ULS_STATUS_* error on storage failure
 */
enum uls_status
px4_log_vehicle_global_position(px4_log_t *log, uint64_t timestamp_us,
                                const struct px4_log_vehicle_global_position *sample);

/**
 * @brief Logs an estimator_sensor_bias sample
 *
 * @param[in,out] log Initialized logger instance
 * @param timestamp_us Sample timestamp in microseconds
 * @param sample Sample payload
 *
 * @retval ULS_STATUS_OK Sample was logged
 * @retval ULS_STATUS_NOT_READY Logger is idle
 * @retval ULS_STATUS_NO_SPACE Maximum active subscriptions exceeded
 * @retval ULS_STATUS_ERROR Logger is in the fault state
 * @return Other ULS_STATUS_* error on storage failure
 */
enum uls_status px4_log_estimator_sensor_bias(px4_log_t *log, uint64_t timestamp_us,
                                              const struct px4_log_estimator_sensor_bias *sample);

/**
 * @brief Logs an actuator_outputs sample
 *
 * @param[in,out] log Initialized logger instance
 * @param timestamp_us Sample timestamp in microseconds
 * @param sample Sample payload
 *
 * @retval ULS_STATUS_OK Sample was logged
 * @retval ULS_STATUS_NOT_READY Logger is idle
 * @retval ULS_STATUS_NO_SPACE Maximum active subscriptions exceeded
 * @retval ULS_STATUS_ERROR Logger is in the fault state
 * @return Other ULS_STATUS_* error on storage failure
 */
enum uls_status px4_log_actuator_outputs(px4_log_t *log, uint64_t timestamp_us,
                                         const struct px4_log_actuator_outputs *sample);

/**
 * @brief Logs an actuator_motors sample
 *
 * @param[in,out] log Initialized logger instance
 * @param timestamp_us Sample timestamp in microseconds
 * @param sample Sample payload
 *
 * @retval ULS_STATUS_OK Sample was logged
 * @retval ULS_STATUS_NOT_READY Logger is idle
 * @retval ULS_STATUS_NO_SPACE Maximum active subscriptions exceeded
 * @retval ULS_STATUS_ERROR Logger is in the fault state
 * @return Other ULS_STATUS_* error on storage failure
 */
enum uls_status px4_log_actuator_motors(px4_log_t *log, uint64_t timestamp_us,
                                        const struct px4_log_actuator_motors *sample);

/**
 * @brief Logs an actuator_servos sample
 *
 * @param[in,out] log Initialized logger instance
 * @param timestamp_us Sample timestamp in microseconds
 * @param sample Sample payload
 *
 * @retval ULS_STATUS_OK Sample was logged
 * @retval ULS_STATUS_NOT_READY Logger is idle
 * @retval ULS_STATUS_NO_SPACE Maximum active subscriptions exceeded
 * @retval ULS_STATUS_ERROR Logger is in the fault state
 * @return Other ULS_STATUS_* error on storage failure
 */
enum uls_status px4_log_actuator_servos(px4_log_t *log, uint64_t timestamp_us,
                                        const struct px4_log_actuator_servos *sample);

/**
 * @brief Logs an esc_status sample
 *
 * @param[in,out] log Initialized logger instance
 * @param timestamp_us Sample timestamp in microseconds
 * @param sample Sample payload
 *
 * @retval ULS_STATUS_OK Sample was logged
 * @retval ULS_STATUS_NOT_READY Logger is idle
 * @retval ULS_STATUS_NO_SPACE Maximum active subscriptions exceeded
 * @retval ULS_STATUS_ERROR Logger is in the fault state
 * @return Other ULS_STATUS_* error on storage failure
 */
enum uls_status px4_log_esc_status(px4_log_t *log, uint64_t timestamp_us,
                                   const struct px4_log_esc_status *sample);

/**
 * @brief Logs a battery_status sample
 *
 * @param[in,out] log Initialized logger instance
 * @param timestamp_us Sample timestamp in microseconds
 * @param sample Sample payload
 *
 * @retval ULS_STATUS_OK Sample was logged
 * @retval ULS_STATUS_NOT_READY Logger is idle
 * @retval ULS_STATUS_NO_SPACE Maximum active subscriptions exceeded
 * @retval ULS_STATUS_ERROR Logger is in the fault state
 * @return Other ULS_STATUS_* error on storage failure
 */
enum uls_status px4_log_battery_status(px4_log_t *log, uint64_t timestamp_us,
                                       const struct px4_log_battery_status *sample);

/**
 * @brief Logs a vehicle_status sample
 *
 * @param[in,out] log Initialized logger instance
 * @param timestamp_us Sample timestamp in microseconds
 * @param sample Sample payload
 *
 * @retval ULS_STATUS_OK Sample was logged
 * @retval ULS_STATUS_NOT_READY Logger is idle
 * @retval ULS_STATUS_NO_SPACE Maximum active subscriptions exceeded
 * @retval ULS_STATUS_ERROR Logger is in the fault state
 * @return Other ULS_STATUS_* error on storage failure
 */
enum uls_status px4_log_vehicle_status(px4_log_t *log, uint64_t timestamp_us,
                                       const struct px4_log_vehicle_status *sample);

#endif // ULYSSES_SVC_PX4_LOG
