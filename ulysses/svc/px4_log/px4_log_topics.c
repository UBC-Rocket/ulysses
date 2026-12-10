#include <assert.h>
#include <stddef.h>
#include <string.h>

#include "ulysses/lib/assert.h"
#include "ulysses/lib/buffer.h"
#include "ulysses/lib/ulog.h"

#include "px4_log/px4_log.h"

#ifndef PX4_LOG_SW_VERSION
#define PX4_LOG_SW_VERSION "unknown"
#endif

#define INFO_KEY_CAPACITY (64)

static_assert(sizeof(float) == 4, "floats must be 4 bytes wide");
static_assert(sizeof(double) == 8, "doubles must be 8 bytes wide");

enum px4_log_topic {
    TOPIC_SENSOR_COMBINED = 0,
    TOPIC_SENSOR_ACCEL = 1,
    TOPIC_SENSOR_GYRO = 2,
    TOPIC_VEHICLE_AIR_DATA = 3,
    TOPIC_VEHICLE_MAGNETOMETER = 4,
    TOPIC_DISTANCE_SENSOR = 5,
    TOPIC_SENSOR_GPS = 6,
    TOPIC_VEHICLE_ATTITUDE = 7,
    TOPIC_VEHICLE_ATTITUDE_SETPOINT = 8,
    TOPIC_VEHICLE_ANGULAR_VELOCITY = 9,
    TOPIC_VEHICLE_RATES_SETPOINT = 10,
    TOPIC_VEHICLE_ACCELERATION = 11,
    TOPIC_VEHICLE_THRUST_SETPOINT = 12,
    TOPIC_VEHICLE_TORQUE_SETPOINT = 13,
    TOPIC_VEHICLE_LOCAL_POSITION = 14,
    TOPIC_VEHICLE_LOCAL_POSITION_SETPOINT = 15,
    TOPIC_TRAJECTORY_SETPOINT = 16,
    TOPIC_VEHICLE_GLOBAL_POSITION = 17,
    TOPIC_ESTIMATOR_SENSOR_BIAS = 18,
    TOPIC_ACTUATOR_OUTPUTS = 19,
    TOPIC_ACTUATOR_MOTORS = 20,
    TOPIC_ACTUATOR_SERVOS = 21,
    TOPIC_ESC_REPORT = 22,
    TOPIC_ESC_STATUS = 23,
    TOPIC_BATTERY_STATUS = 24,
    TOPIC_VEHICLE_STATUS = 25,
    TOPIC_COUNT = 26,
};

struct topic_def {
    const char *name;
    const char *format;
};

// clang-format off
static const struct topic_def topic_defs[TOPIC_COUNT] = {
    [TOPIC_SENSOR_COMBINED] = {
        .name = "sensor_combined",
        .format = ULOG_FORMAT_NAME(sensor_combined)
            ULOG_FIELD(ULOG_TYPE_UINT64, timestamp)
            ULOG_FIELD(ULOG_TYPE_FLOAT "[3]", gyro_rad)
            // ULOG_FIELD(ULOG_TYPE_UINT32, gyro_integral_dt)                 // PX4-specific
            // ULOG_FIELD(ULOG_TYPE_INT32, accelerometer_timestamp_relative)  // PX4-specific
            ULOG_FIELD(ULOG_TYPE_FLOAT "[3]", accelerometer_m_s2)
            // ULOG_FIELD(ULOG_TYPE_UINT32, accelerometer_integral_dt)        // PX4-specific
            ULOG_FIELD(ULOG_TYPE_UINT8, accelerometer_clipping)
            ULOG_FIELD(ULOG_TYPE_UINT8, gyro_clipping),
    },
    [TOPIC_SENSOR_ACCEL] = {
        .name = "sensor_accel",
        .format = ULOG_FORMAT_NAME(sensor_accel)
            ULOG_FIELD(ULOG_TYPE_UINT64, timestamp)
            ULOG_FIELD(ULOG_TYPE_UINT64, timestamp_sample)
            ULOG_FIELD(ULOG_TYPE_FLOAT, x)
            ULOG_FIELD(ULOG_TYPE_FLOAT, y)
            ULOG_FIELD(ULOG_TYPE_FLOAT, z)
            ULOG_FIELD(ULOG_TYPE_FLOAT, temperature)
            ULOG_FIELD(ULOG_TYPE_UINT8 "[3]", clip_counter),
    },
    [TOPIC_SENSOR_GYRO] = {
        .name = "sensor_gyro",
        .format = ULOG_FORMAT_NAME(sensor_gyro)
            ULOG_FIELD(ULOG_TYPE_UINT64, timestamp)
            ULOG_FIELD(ULOG_TYPE_UINT64, timestamp_sample)
            ULOG_FIELD(ULOG_TYPE_FLOAT, x)
            ULOG_FIELD(ULOG_TYPE_FLOAT, y)
            ULOG_FIELD(ULOG_TYPE_FLOAT, z)
            ULOG_FIELD(ULOG_TYPE_FLOAT, temperature)
            ULOG_FIELD(ULOG_TYPE_UINT8 "[3]", clip_counter),
    },
    [TOPIC_VEHICLE_AIR_DATA] = {
        .name = "vehicle_air_data",
        .format = ULOG_FORMAT_NAME(vehicle_air_data)
            ULOG_FIELD(ULOG_TYPE_UINT64, timestamp)
            ULOG_FIELD(ULOG_TYPE_UINT64, timestamp_sample)
            ULOG_FIELD(ULOG_TYPE_FLOAT, baro_alt_meter)
            ULOG_FIELD(ULOG_TYPE_FLOAT, baro_pressure_pa)
            ULOG_FIELD(ULOG_TYPE_FLOAT, ambient_temperature)
            ULOG_FIELD(ULOG_TYPE_FLOAT, rho),
    },
    [TOPIC_VEHICLE_MAGNETOMETER] = {
        .name = "vehicle_magnetometer",
        .format = ULOG_FORMAT_NAME(vehicle_magnetometer)
            ULOG_FIELD(ULOG_TYPE_UINT64, timestamp)
            ULOG_FIELD(ULOG_TYPE_UINT64, timestamp_sample)
            ULOG_FIELD(ULOG_TYPE_FLOAT "[3]", magnetometer_ga),
    },
    [TOPIC_DISTANCE_SENSOR] = {
        .name = "distance_sensor",
        .format = ULOG_FORMAT_NAME(distance_sensor)
            ULOG_FIELD(ULOG_TYPE_UINT64, timestamp)
            ULOG_FIELD(ULOG_TYPE_FLOAT, min_distance)
            ULOG_FIELD(ULOG_TYPE_FLOAT, max_distance)
            ULOG_FIELD(ULOG_TYPE_FLOAT, current_distance)
            ULOG_FIELD(ULOG_TYPE_FLOAT, variance)
            ULOG_FIELD(ULOG_TYPE_INT8, signal_quality)
            ULOG_FIELD(ULOG_TYPE_UINT8, type)
            // ULOG_FIELD(ULOG_TYPE_FLOAT, h_fov)         // PX4-specific
            // ULOG_FIELD(ULOG_TYPE_FLOAT, v_fov)         // PX4-specific
            // ULOG_FIELD(ULOG_TYPE_FLOAT "[4]", q)       // PX4-specific
            // ULOG_FIELD(ULOG_TYPE_UINT8, orientation)   // PX4-specific
        ,
    },
    [TOPIC_SENSOR_GPS] = {
        .name = "sensor_gps",
        .format = ULOG_FORMAT_NAME(sensor_gps)
            ULOG_FIELD(ULOG_TYPE_UINT64, timestamp)
            ULOG_FIELD(ULOG_TYPE_DOUBLE, latitude_deg)
            ULOG_FIELD(ULOG_TYPE_DOUBLE, longitude_deg)
            ULOG_FIELD(ULOG_TYPE_DOUBLE, altitude_msl_m)
            ULOG_FIELD(ULOG_TYPE_DOUBLE, altitude_ellipsoid_m)
            ULOG_FIELD(ULOG_TYPE_FLOAT, eph)
            ULOG_FIELD(ULOG_TYPE_FLOAT, epv)
            ULOG_FIELD(ULOG_TYPE_FLOAT, vel_m_s)
            ULOG_FIELD(ULOG_TYPE_FLOAT, cog_rad)
            ULOG_FIELD(ULOG_TYPE_UINT8, fix_type)
            ULOG_FIELD(ULOG_TYPE_UINT8, satellites_used),
    },
    [TOPIC_VEHICLE_ATTITUDE] = {
        .name = "vehicle_attitude",
        .format = ULOG_FORMAT_NAME(vehicle_attitude)
            ULOG_FIELD(ULOG_TYPE_UINT64, timestamp)
            ULOG_FIELD(ULOG_TYPE_UINT64, timestamp_sample)
            ULOG_FIELD(ULOG_TYPE_FLOAT "[4]", q)
            // ULOG_FIELD(ULOG_TYPE_FLOAT "[4]", delta_q_reset)   // PX4-specific
            // ULOG_FIELD(ULOG_TYPE_UINT8, quat_reset_counter)    // PX4-specific
        ,
    },
    [TOPIC_VEHICLE_ATTITUDE_SETPOINT] = {
        .name = "vehicle_attitude_setpoint",
        .format = ULOG_FORMAT_NAME(vehicle_attitude_setpoint)
            ULOG_FIELD(ULOG_TYPE_UINT64, timestamp)
            // ULOG_FIELD(ULOG_TYPE_FLOAT, yaw_sp_move_rate)      // PX4-specific
            ULOG_FIELD(ULOG_TYPE_FLOAT "[4]", q_d)
            ULOG_FIELD(ULOG_TYPE_FLOAT "[3]", thrust_body),
    },
    [TOPIC_VEHICLE_ANGULAR_VELOCITY] = {
        .name = "vehicle_angular_velocity",
        .format = ULOG_FORMAT_NAME(vehicle_angular_velocity)
            ULOG_FIELD(ULOG_TYPE_UINT64, timestamp)
            ULOG_FIELD(ULOG_TYPE_UINT64, timestamp_sample)
            ULOG_FIELD(ULOG_TYPE_FLOAT "[3]", xyz),
    },
    [TOPIC_VEHICLE_RATES_SETPOINT] = {
        .name = "vehicle_rates_setpoint",
        .format = ULOG_FORMAT_NAME(vehicle_rates_setpoint)
            ULOG_FIELD(ULOG_TYPE_UINT64, timestamp)
            ULOG_FIELD(ULOG_TYPE_FLOAT, roll)
            ULOG_FIELD(ULOG_TYPE_FLOAT, pitch)
            ULOG_FIELD(ULOG_TYPE_FLOAT, yaw)
            ULOG_FIELD(ULOG_TYPE_FLOAT "[3]", thrust_body),
    },
    [TOPIC_VEHICLE_ACCELERATION] = {
        .name = "vehicle_acceleration",
        .format = ULOG_FORMAT_NAME(vehicle_acceleration)
            ULOG_FIELD(ULOG_TYPE_UINT64, timestamp)
            ULOG_FIELD(ULOG_TYPE_UINT64, timestamp_sample)
            ULOG_FIELD(ULOG_TYPE_FLOAT "[3]", xyz),
    },
    [TOPIC_VEHICLE_THRUST_SETPOINT] = {
        .name = "vehicle_thrust_setpoint",
        .format = ULOG_FORMAT_NAME(vehicle_thrust_setpoint)
            ULOG_FIELD(ULOG_TYPE_UINT64, timestamp)
            ULOG_FIELD(ULOG_TYPE_UINT64, timestamp_sample)
            ULOG_FIELD(ULOG_TYPE_FLOAT "[3]", xyz),
    },
    [TOPIC_VEHICLE_TORQUE_SETPOINT] = {
        .name = "vehicle_torque_setpoint",
        .format = ULOG_FORMAT_NAME(vehicle_torque_setpoint)
            ULOG_FIELD(ULOG_TYPE_UINT64, timestamp)
            ULOG_FIELD(ULOG_TYPE_UINT64, timestamp_sample)
            ULOG_FIELD(ULOG_TYPE_FLOAT "[3]", xyz),
    },
    [TOPIC_VEHICLE_LOCAL_POSITION] = {
        .name = "vehicle_local_position",
        .format = ULOG_FORMAT_NAME(vehicle_local_position)
            ULOG_FIELD(ULOG_TYPE_UINT64, timestamp)
            ULOG_FIELD(ULOG_TYPE_UINT64, timestamp_sample)
            ULOG_FIELD(ULOG_TYPE_BOOL, xy_global)
            ULOG_FIELD(ULOG_TYPE_BOOL, z_global)
            ULOG_FIELD(ULOG_TYPE_FLOAT, x)
            ULOG_FIELD(ULOG_TYPE_FLOAT, y)
            ULOG_FIELD(ULOG_TYPE_FLOAT, z)
            ULOG_FIELD(ULOG_TYPE_FLOAT, vx)
            ULOG_FIELD(ULOG_TYPE_FLOAT, vy)
            ULOG_FIELD(ULOG_TYPE_FLOAT, vz)
            ULOG_FIELD(ULOG_TYPE_FLOAT, ax)
            ULOG_FIELD(ULOG_TYPE_FLOAT, ay)
            ULOG_FIELD(ULOG_TYPE_FLOAT, az)
            ULOG_FIELD(ULOG_TYPE_FLOAT, heading)
            ULOG_FIELD(ULOG_TYPE_FLOAT, eph)
            ULOG_FIELD(ULOG_TYPE_FLOAT, epv)
            ULOG_FIELD(ULOG_TYPE_FLOAT, evh)
            ULOG_FIELD(ULOG_TYPE_FLOAT, evv)
            ULOG_FIELD(ULOG_TYPE_FLOAT, dist_bottom)
            ULOG_FIELD(ULOG_TYPE_BOOL, dist_bottom_valid)
            ULOG_FIELD(ULOG_TYPE_BOOL, dead_reckoning),
    },
    [TOPIC_VEHICLE_LOCAL_POSITION_SETPOINT] = {
        .name = "vehicle_local_position_setpoint",
        .format = ULOG_FORMAT_NAME(vehicle_local_position_setpoint)
            ULOG_FIELD(ULOG_TYPE_UINT64, timestamp)
            ULOG_FIELD(ULOG_TYPE_FLOAT, x)
            ULOG_FIELD(ULOG_TYPE_FLOAT, y)
            ULOG_FIELD(ULOG_TYPE_FLOAT, z)
            ULOG_FIELD(ULOG_TYPE_FLOAT, vx)
            ULOG_FIELD(ULOG_TYPE_FLOAT, vy)
            ULOG_FIELD(ULOG_TYPE_FLOAT, vz)
            ULOG_FIELD(ULOG_TYPE_FLOAT "[3]", acceleration)
            ULOG_FIELD(ULOG_TYPE_FLOAT "[3]", jerk)
            ULOG_FIELD(ULOG_TYPE_FLOAT, yaw)
            ULOG_FIELD(ULOG_TYPE_FLOAT, yawspeed),
    },
    [TOPIC_TRAJECTORY_SETPOINT] = {
        .name = "trajectory_setpoint",
        .format = ULOG_FORMAT_NAME(trajectory_setpoint)
            ULOG_FIELD(ULOG_TYPE_UINT64, timestamp)
            ULOG_FIELD(ULOG_TYPE_FLOAT "[3]", position)
            ULOG_FIELD(ULOG_TYPE_FLOAT "[3]", velocity)
            ULOG_FIELD(ULOG_TYPE_FLOAT "[3]", acceleration)
            ULOG_FIELD(ULOG_TYPE_FLOAT "[3]", jerk)
            ULOG_FIELD(ULOG_TYPE_FLOAT, yaw)
            ULOG_FIELD(ULOG_TYPE_FLOAT, yawspeed),
    },
    [TOPIC_VEHICLE_GLOBAL_POSITION] = {
        .name = "vehicle_global_position",
        .format = ULOG_FORMAT_NAME(vehicle_global_position)
            ULOG_FIELD(ULOG_TYPE_UINT64, timestamp)
            ULOG_FIELD(ULOG_TYPE_UINT64, timestamp_sample)
            ULOG_FIELD(ULOG_TYPE_DOUBLE, lat)
            ULOG_FIELD(ULOG_TYPE_DOUBLE, lon)
            ULOG_FIELD(ULOG_TYPE_FLOAT, alt)
            ULOG_FIELD(ULOG_TYPE_FLOAT, alt_ellipsoid)
            ULOG_FIELD(ULOG_TYPE_BOOL, lat_lon_valid)
            ULOG_FIELD(ULOG_TYPE_BOOL, alt_valid)
            ULOG_FIELD(ULOG_TYPE_FLOAT, eph)
            ULOG_FIELD(ULOG_TYPE_FLOAT, epv)
            ULOG_FIELD(ULOG_TYPE_FLOAT, terrain_alt)
            ULOG_FIELD(ULOG_TYPE_BOOL, terrain_alt_valid)
            ULOG_FIELD(ULOG_TYPE_BOOL, dead_reckoning),
    },
    [TOPIC_ESTIMATOR_SENSOR_BIAS] = {
        .name = "estimator_sensor_bias",
        .format = ULOG_FORMAT_NAME(estimator_sensor_bias)
            ULOG_FIELD(ULOG_TYPE_UINT64, timestamp)
            ULOG_FIELD(ULOG_TYPE_UINT64, timestamp_sample)
            ULOG_FIELD(ULOG_TYPE_FLOAT "[3]", gyro_bias)
            ULOG_FIELD(ULOG_TYPE_BOOL, gyro_bias_valid)
            ULOG_FIELD(ULOG_TYPE_FLOAT "[3]", accel_bias)
            ULOG_FIELD(ULOG_TYPE_BOOL, accel_bias_valid)
            ULOG_FIELD(ULOG_TYPE_FLOAT "[3]", mag_bias)
            ULOG_FIELD(ULOG_TYPE_BOOL, mag_bias_valid),
    },
    [TOPIC_ACTUATOR_OUTPUTS] = {
        .name = "actuator_outputs",
        .format = ULOG_FORMAT_NAME(actuator_outputs)
            ULOG_FIELD(ULOG_TYPE_UINT64, timestamp)
            ULOG_FIELD(ULOG_TYPE_UINT32, noutputs)
            ULOG_FIELD(ULOG_TYPE_FLOAT "[16]", output),
    },
    [TOPIC_ACTUATOR_MOTORS] = {
        .name = "actuator_motors",
        .format = ULOG_FORMAT_NAME(actuator_motors)
            ULOG_FIELD(ULOG_TYPE_UINT64, timestamp)
            ULOG_FIELD(ULOG_TYPE_UINT64, timestamp_sample)
            // ULOG_FIELD(ULOG_TYPE_UINT16, reversible_flags)     // PX4-specific
            ULOG_FIELD(ULOG_TYPE_FLOAT "[12]", control),
    },
    [TOPIC_ACTUATOR_SERVOS] = {
        .name = "actuator_servos",
        .format = ULOG_FORMAT_NAME(actuator_servos)
            ULOG_FIELD(ULOG_TYPE_UINT64, timestamp)
            ULOG_FIELD(ULOG_TYPE_UINT64, timestamp_sample)
            ULOG_FIELD(ULOG_TYPE_FLOAT "[15]", control),
    },
    [TOPIC_ESC_REPORT] = {
        .name = "esc_report",
        .format = ULOG_FORMAT_NAME(esc_report)
            ULOG_FIELD(ULOG_TYPE_UINT64, timestamp)
            ULOG_FIELD(ULOG_TYPE_UINT32, esc_errorcount)
            ULOG_FIELD(ULOG_TYPE_INT32, esc_rpm)
            ULOG_FIELD(ULOG_TYPE_FLOAT, esc_voltage)
            ULOG_FIELD(ULOG_TYPE_FLOAT, esc_current)
            ULOG_FIELD(ULOG_TYPE_FLOAT, esc_temperature)
            ULOG_FIELD(ULOG_TYPE_INT16, motor_temperature)
            // ULOG_FIELD(ULOG_TYPE_UINT8, esc_state)             // PX4-specific
            // ULOG_FIELD(ULOG_TYPE_UINT8, actuator_function)     // PX4-specific
            ULOG_FIELD(ULOG_TYPE_UINT16, failures)
            ULOG_FIELD(ULOG_TYPE_INT8, esc_power),
    },
    [TOPIC_ESC_STATUS] = {
        .name = "esc_status",
        .format = ULOG_FORMAT_NAME(esc_status)
            ULOG_FIELD(ULOG_TYPE_UINT64, timestamp)
            // ULOG_FIELD(ULOG_TYPE_UINT16, counter)              // PX4-specific
            ULOG_FIELD(ULOG_TYPE_UINT8, esc_count)
            // ULOG_FIELD(ULOG_TYPE_UINT8, esc_connectiontype)    // PX4-specific
            ULOG_FIELD(ULOG_TYPE_UINT16, esc_online_flags)
            ULOG_FIELD(ULOG_TYPE_UINT16, esc_armed_flags)
            ULOG_FIELD("esc_report[12]", esc),
    },
    [TOPIC_BATTERY_STATUS] = {
        .name = "battery_status",
        .format = ULOG_FORMAT_NAME(battery_status)
            ULOG_FIELD(ULOG_TYPE_UINT64, timestamp)
            ULOG_FIELD(ULOG_TYPE_BOOL, connected)
            ULOG_FIELD(ULOG_TYPE_FLOAT, voltage_v)
            ULOG_FIELD(ULOG_TYPE_FLOAT, current_a)
            ULOG_FIELD(ULOG_TYPE_FLOAT, current_average_a)
            ULOG_FIELD(ULOG_TYPE_FLOAT, discharged_mah)
            ULOG_FIELD(ULOG_TYPE_FLOAT, remaining)
            ULOG_FIELD(ULOG_TYPE_FLOAT, time_remaining_s)
            ULOG_FIELD(ULOG_TYPE_FLOAT, temperature)
            ULOG_FIELD(ULOG_TYPE_UINT8, cell_count)
            ULOG_FIELD(ULOG_TYPE_UINT16, faults)
            ULOG_FIELD(ULOG_TYPE_UINT8, warning),
    },
    [TOPIC_VEHICLE_STATUS] = {
        .name = "vehicle_status",
        .format = ULOG_FORMAT_NAME(vehicle_status)
            ULOG_FIELD(ULOG_TYPE_UINT64, timestamp)
            ULOG_FIELD(ULOG_TYPE_UINT64, armed_time)
            ULOG_FIELD(ULOG_TYPE_UINT64, takeoff_time)
            ULOG_FIELD(ULOG_TYPE_UINT8, arming_state)
            // ULOG_FIELD(ULOG_TYPE_UINT8, nav_state)                 // PX4-specific
            // ULOG_FIELD(ULOG_TYPE_UINT16, failure_detector_status)  // PX4-specific
            // ULOG_FIELD(ULOG_TYPE_UINT8, vehicle_type)              // PX4-specific
            ULOG_FIELD(ULOG_TYPE_BOOL, failsafe)
            // ULOG_FIELD(ULOG_TYPE_BOOL, rc_signal_lost)             // PX4-specific
            // ULOG_FIELD(ULOG_TYPE_BOOL, data_link_lost)             // PX4-specific
            // ULOG_FIELD(ULOG_TYPE_BOOL, gcs_connection_lost)        // PX4-specific
        ,
    },
};
// clang-format on

static inline void pack_u64(uint8_t **p, uint64_t val)
{
    buffer_write_uint64_le(*p, val);
    *p += 8;
}

static inline void pack_u32(uint8_t **p, uint32_t val)
{
    buffer_write_uint32_le(*p, val);
    *p += 4;
}

static inline void pack_i32(uint8_t **p, int32_t val)
{
    buffer_write_int32_le(*p, val);
    *p += 4;
}

static inline void pack_u16(uint8_t **p, uint16_t val)
{
    buffer_write_uint16_le(*p, val);
    *p += 2;
}

static inline void pack_i16(uint8_t **p, int16_t val)
{
    buffer_write_int16_le(*p, val);
    *p += 2;
}

static inline void pack_u8(uint8_t **p, uint8_t val)
{
    *(*p)++ = val;
}

static inline void pack_i8(uint8_t **p, int8_t val)
{
    *(*p)++ = val;
}

static inline void pack_bool(uint8_t **p, bool val)
{
    *(*p)++ = val ? 1 : 0;
}

static inline void pack_f32(uint8_t **p, float val)
{
    uint32_t bits;
    memcpy(&bits, &val, sizeof(bits));
    pack_u32(p, bits);
}

static inline void pack_f32_array(uint8_t **p, const float *vals, uint32_t count)
{
    for (uint32_t i = 0; i < count; i++) {
        pack_f32(p, vals[i]);
    }
}

static inline void pack_u8_array(uint8_t **p, const uint8_t *vals, uint32_t count)
{
    memcpy(*p, vals, count);
    *p += count;
}

static inline void pack_f64(uint8_t **p, double val)
{
    uint64_t bits;
    memcpy(&bits, &val, sizeof(bits));
    pack_u64(p, bits);
}

static enum uls_status write_string_info(const struct ulog_writer *writer, const char *name,
                                         const char *value)
{
    uint32_t len = strlen(value);
    char key[INFO_KEY_CAPACITY];
    enum uls_status status =
        ulog_build_vector_info_key(ULOG_TYPE_CHAR, len, name, key, sizeof(key));
    if (status != ULS_STATUS_OK) {
        return status;
    }

    return ulog_write_info(writer, key, (const uint8_t *)value, len);
}

enum uls_status px4_log_topics_write_preamble(const struct ulog_writer *writer,
                                              uint64_t timestamp_us, const char *hw_version)
{
    enum uls_status status = ulog_write_header(writer, timestamp_us, false);
    if (status != ULS_STATUS_OK) {
        return status;
    }

    status = write_string_info(writer, "sys_name", "Ulysses");
    if (status != ULS_STATUS_OK) {
        return status;
    }

    status = write_string_info(writer, "ver_hw", hw_version);
    if (status != ULS_STATUS_OK) {
        return status;
    }

    status = write_string_info(writer, "ver_sw", PX4_LOG_SW_VERSION);
    if (status != ULS_STATUS_OK) {
        return status;
    }

    for (uint32_t i = 0; i < TOPIC_COUNT; i++) {
        status = ulog_write_format(writer, topic_defs[i].format);
        if (status != ULS_STATUS_OK) {
            return status;
        }
    }

    return ULS_STATUS_OK;
}

static inline void assert_topic_args(const px4_log_t *log, const void *sample)
{
    ULYSSES_ASSERT(log != NULL, "px4_log instance must not be NULL");
    ULYSSES_ASSERT(sample != NULL, "px4_log sample must not be NULL");
}

static inline enum uls_status write_topic(px4_log_t *log, enum px4_log_topic topic,
                                          uint8_t multi_id, const uint8_t *payload, uint32_t length)
{
    return px4_log_core_write_data(log, topic, multi_id, topic_defs[topic].name, payload, length);
}

enum uls_status px4_log_sensor_combined(px4_log_t *log, uint64_t timestamp_us,
                                        const struct px4_log_sensor_combined *sample)
{
    assert_topic_args(log, sample);

    uint8_t payload[34];
    uint8_t *p = payload;
    pack_u64(&p, timestamp_us);
    pack_f32_array(&p, sample->gyro_rad, 3);
    // pack_u32(&p, sample->gyro_integral_dt);                 // PX4-specific
    // pack_i32(&p, sample->accelerometer_timestamp_relative); // PX4-specific
    pack_f32_array(&p, sample->accelerometer_m_s2, 3);
    // pack_u32(&p, sample->accelerometer_integral_dt);        // PX4-specific
    pack_u8(&p, sample->accelerometer_clipping);
    pack_u8(&p, sample->gyro_clipping);

    ULYSSES_ASSERT(p == payload + sizeof(payload), "sensor_combined payload size mismatch");
    return write_topic(log, TOPIC_SENSOR_COMBINED, 0, payload, sizeof(payload));
}

enum uls_status px4_log_sensor_accel(px4_log_t *log, uint8_t instance, uint64_t timestamp_us,
                                     const struct px4_log_sensor_accel *sample)
{
    assert_topic_args(log, sample);

    uint8_t payload[35];
    uint8_t *p = payload;
    pack_u64(&p, timestamp_us);
    pack_u64(&p, sample->timestamp_sample);
    pack_f32(&p, sample->x);
    pack_f32(&p, sample->y);
    pack_f32(&p, sample->z);
    pack_f32(&p, sample->temperature);
    pack_u8_array(&p, sample->clip_counter, 3);

    ULYSSES_ASSERT(p == payload + sizeof(payload), "sensor_accel payload size mismatch");
    return write_topic(log, TOPIC_SENSOR_ACCEL, instance, payload, sizeof(payload));
}

enum uls_status px4_log_sensor_gyro(px4_log_t *log, uint8_t instance, uint64_t timestamp_us,
                                    const struct px4_log_sensor_gyro *sample)
{
    assert_topic_args(log, sample);

    uint8_t payload[35];
    uint8_t *p = payload;
    pack_u64(&p, timestamp_us);
    pack_u64(&p, sample->timestamp_sample);
    pack_f32(&p, sample->x);
    pack_f32(&p, sample->y);
    pack_f32(&p, sample->z);
    pack_f32(&p, sample->temperature);
    pack_u8_array(&p, sample->clip_counter, 3);

    ULYSSES_ASSERT(p == payload + sizeof(payload), "sensor_gyro payload size mismatch");
    return write_topic(log, TOPIC_SENSOR_GYRO, instance, payload, sizeof(payload));
}

enum uls_status px4_log_vehicle_air_data(px4_log_t *log, uint64_t timestamp_us,
                                         const struct px4_log_vehicle_air_data *sample)
{
    assert_topic_args(log, sample);

    uint8_t payload[32];
    uint8_t *p = payload;
    pack_u64(&p, timestamp_us);
    pack_u64(&p, sample->timestamp_sample);
    pack_f32(&p, sample->baro_alt_meter);
    pack_f32(&p, sample->baro_pressure_pa);
    pack_f32(&p, sample->ambient_temperature);
    pack_f32(&p, sample->rho);

    ULYSSES_ASSERT(p == payload + sizeof(payload), "vehicle_air_data payload size mismatch");
    return write_topic(log, TOPIC_VEHICLE_AIR_DATA, 0, payload, sizeof(payload));
}

enum uls_status px4_log_vehicle_magnetometer(px4_log_t *log, uint64_t timestamp_us,
                                             const struct px4_log_vehicle_magnetometer *sample)
{
    assert_topic_args(log, sample);

    uint8_t payload[28];
    uint8_t *p = payload;
    pack_u64(&p, timestamp_us);
    pack_u64(&p, sample->timestamp_sample);
    pack_f32_array(&p, sample->magnetometer_ga, 3);

    ULYSSES_ASSERT(p == payload + sizeof(payload), "vehicle_magnetometer payload size mismatch");
    return write_topic(log, TOPIC_VEHICLE_MAGNETOMETER, 0, payload, sizeof(payload));
}

enum uls_status px4_log_distance_sensor(px4_log_t *log, uint64_t timestamp_us,
                                        const struct px4_log_distance_sensor *sample)
{
    assert_topic_args(log, sample);

    uint8_t payload[26];
    uint8_t *p = payload;
    pack_u64(&p, timestamp_us);
    pack_f32(&p, sample->min_distance);
    pack_f32(&p, sample->max_distance);
    pack_f32(&p, sample->current_distance);
    pack_f32(&p, sample->variance);
    pack_i8(&p, sample->signal_quality);
    pack_u8(&p, sample->type);
    // pack_f32(&p, sample->h_fov);        // PX4-specific
    // pack_f32(&p, sample->v_fov);        // PX4-specific
    // pack_f32_array(&p, sample->q, 4);   // PX4-specific
    // pack_u8(&p, sample->orientation);   // PX4-specific

    ULYSSES_ASSERT(p == payload + sizeof(payload), "distance_sensor payload size mismatch");
    return write_topic(log, TOPIC_DISTANCE_SENSOR, 0, payload, sizeof(payload));
}

enum uls_status px4_log_sensor_gps(px4_log_t *log, uint64_t timestamp_us,
                                   const struct px4_log_sensor_gps *sample)
{
    assert_topic_args(log, sample);

    uint8_t payload[58];
    uint8_t *p = payload;
    pack_u64(&p, timestamp_us);
    pack_f64(&p, sample->latitude_deg);
    pack_f64(&p, sample->longitude_deg);
    pack_f64(&p, sample->altitude_msl_m);
    pack_f64(&p, sample->altitude_ellipsoid_m);
    pack_f32(&p, sample->eph);
    pack_f32(&p, sample->epv);
    pack_f32(&p, sample->vel_m_s);
    pack_f32(&p, sample->cog_rad);
    pack_u8(&p, sample->fix_type);
    pack_u8(&p, sample->satellites_used);

    ULYSSES_ASSERT(p == payload + sizeof(payload), "sensor_gps payload size mismatch");
    return write_topic(log, TOPIC_SENSOR_GPS, 0, payload, sizeof(payload));
}

enum uls_status px4_log_vehicle_attitude(px4_log_t *log, uint64_t timestamp_us,
                                         const struct px4_log_vehicle_attitude *sample)
{
    assert_topic_args(log, sample);

    uint8_t payload[32];
    uint8_t *p = payload;
    pack_u64(&p, timestamp_us);
    pack_u64(&p, sample->timestamp_sample);
    pack_f32_array(&p, sample->q, 4);
    // pack_f32_array(&p, sample->delta_q_reset, 4); // PX4-specific
    // pack_u8(&p, sample->quat_reset_counter);      // PX4-specific

    ULYSSES_ASSERT(p == payload + sizeof(payload), "vehicle_attitude payload size mismatch");
    return write_topic(log, TOPIC_VEHICLE_ATTITUDE, 0, payload, sizeof(payload));
}

enum uls_status
px4_log_vehicle_attitude_setpoint(px4_log_t *log, uint64_t timestamp_us,
                                  const struct px4_log_vehicle_attitude_setpoint *sample)
{
    assert_topic_args(log, sample);

    uint8_t payload[36];
    uint8_t *p = payload;
    pack_u64(&p, timestamp_us);
    // pack_f32(&p, sample->yaw_sp_move_rate); // PX4-specific
    pack_f32_array(&p, sample->q_d, 4);
    pack_f32_array(&p, sample->thrust_body, 3);

    ULYSSES_ASSERT(p == payload + sizeof(payload),
                   "vehicle_attitude_setpoint payload size mismatch");
    return write_topic(log, TOPIC_VEHICLE_ATTITUDE_SETPOINT, 0, payload, sizeof(payload));
}

enum uls_status
px4_log_vehicle_angular_velocity(px4_log_t *log, uint64_t timestamp_us,
                                 const struct px4_log_vehicle_angular_velocity *sample)
{
    assert_topic_args(log, sample);

    uint8_t payload[28];
    uint8_t *p = payload;
    pack_u64(&p, timestamp_us);
    pack_u64(&p, sample->timestamp_sample);
    pack_f32_array(&p, sample->xyz, 3);

    ULYSSES_ASSERT(p == payload + sizeof(payload),
                   "vehicle_angular_velocity payload size mismatch");
    return write_topic(log, TOPIC_VEHICLE_ANGULAR_VELOCITY, 0, payload, sizeof(payload));
}

enum uls_status px4_log_vehicle_rates_setpoint(px4_log_t *log, uint64_t timestamp_us,
                                               const struct px4_log_vehicle_rates_setpoint *sample)
{
    assert_topic_args(log, sample);

    uint8_t payload[32];
    uint8_t *p = payload;
    pack_u64(&p, timestamp_us);
    pack_f32(&p, sample->roll);
    pack_f32(&p, sample->pitch);
    pack_f32(&p, sample->yaw);
    pack_f32_array(&p, sample->thrust_body, 3);

    ULYSSES_ASSERT(p == payload + sizeof(payload), "vehicle_rates_setpoint payload size mismatch");
    return write_topic(log, TOPIC_VEHICLE_RATES_SETPOINT, 0, payload, sizeof(payload));
}

enum uls_status px4_log_vehicle_acceleration(px4_log_t *log, uint64_t timestamp_us,
                                             const struct px4_log_vehicle_acceleration *sample)
{
    assert_topic_args(log, sample);

    uint8_t payload[28];
    uint8_t *p = payload;
    pack_u64(&p, timestamp_us);
    pack_u64(&p, sample->timestamp_sample);
    pack_f32_array(&p, sample->xyz, 3);

    ULYSSES_ASSERT(p == payload + sizeof(payload), "vehicle_acceleration payload size mismatch");
    return write_topic(log, TOPIC_VEHICLE_ACCELERATION, 0, payload, sizeof(payload));
}

enum uls_status
px4_log_vehicle_thrust_setpoint(px4_log_t *log, uint64_t timestamp_us,
                                const struct px4_log_vehicle_thrust_setpoint *sample)
{
    assert_topic_args(log, sample);

    uint8_t payload[28];
    uint8_t *p = payload;
    pack_u64(&p, timestamp_us);
    pack_u64(&p, sample->timestamp_sample);
    pack_f32_array(&p, sample->xyz, 3);

    ULYSSES_ASSERT(p == payload + sizeof(payload), "vehicle_thrust_setpoint payload size mismatch");
    return write_topic(log, TOPIC_VEHICLE_THRUST_SETPOINT, 0, payload, sizeof(payload));
}

enum uls_status
px4_log_vehicle_torque_setpoint(px4_log_t *log, uint64_t timestamp_us,
                                const struct px4_log_vehicle_torque_setpoint *sample)
{
    assert_topic_args(log, sample);

    uint8_t payload[28];
    uint8_t *p = payload;
    pack_u64(&p, timestamp_us);
    pack_u64(&p, sample->timestamp_sample);
    pack_f32_array(&p, sample->xyz, 3);

    ULYSSES_ASSERT(p == payload + sizeof(payload), "vehicle_torque_setpoint payload size mismatch");
    return write_topic(log, TOPIC_VEHICLE_TORQUE_SETPOINT, 0, payload, sizeof(payload));
}

enum uls_status px4_log_vehicle_local_position(px4_log_t *log, uint64_t timestamp_us,
                                               const struct px4_log_vehicle_local_position *sample)
{
    assert_topic_args(log, sample);

    uint8_t payload[80];
    uint8_t *p = payload;
    pack_u64(&p, timestamp_us);
    pack_u64(&p, sample->timestamp_sample);
    pack_bool(&p, sample->xy_global);
    pack_bool(&p, sample->z_global);
    pack_f32(&p, sample->x);
    pack_f32(&p, sample->y);
    pack_f32(&p, sample->z);
    pack_f32(&p, sample->vx);
    pack_f32(&p, sample->vy);
    pack_f32(&p, sample->vz);
    pack_f32(&p, sample->ax);
    pack_f32(&p, sample->ay);
    pack_f32(&p, sample->az);
    pack_f32(&p, sample->heading);
    pack_f32(&p, sample->eph);
    pack_f32(&p, sample->epv);
    pack_f32(&p, sample->evh);
    pack_f32(&p, sample->evv);
    pack_f32(&p, sample->dist_bottom);
    pack_bool(&p, sample->dist_bottom_valid);
    pack_bool(&p, sample->dead_reckoning);

    ULYSSES_ASSERT(p == payload + sizeof(payload), "vehicle_local_position payload size mismatch");
    return write_topic(log, TOPIC_VEHICLE_LOCAL_POSITION, 0, payload, sizeof(payload));
}

enum uls_status px4_log_vehicle_local_position_setpoint(
    px4_log_t *log, uint64_t timestamp_us,
    const struct px4_log_vehicle_local_position_setpoint *sample)
{
    assert_topic_args(log, sample);

    uint8_t payload[64];
    uint8_t *p = payload;
    pack_u64(&p, timestamp_us);
    pack_f32(&p, sample->x);
    pack_f32(&p, sample->y);
    pack_f32(&p, sample->z);
    pack_f32(&p, sample->vx);
    pack_f32(&p, sample->vy);
    pack_f32(&p, sample->vz);
    pack_f32_array(&p, sample->acceleration, 3);
    pack_f32_array(&p, sample->jerk, 3);
    pack_f32(&p, sample->yaw);
    pack_f32(&p, sample->yawspeed);

    ULYSSES_ASSERT(p == payload + sizeof(payload),
                   "vehicle_local_position_setpoint payload size mismatch");
    return write_topic(log, TOPIC_VEHICLE_LOCAL_POSITION_SETPOINT, 0, payload, sizeof(payload));
}

enum uls_status px4_log_trajectory_setpoint(px4_log_t *log, uint64_t timestamp_us,
                                            const struct px4_log_trajectory_setpoint *sample)
{
    assert_topic_args(log, sample);

    uint8_t payload[64];
    uint8_t *p = payload;
    pack_u64(&p, timestamp_us);
    pack_f32_array(&p, sample->position, 3);
    pack_f32_array(&p, sample->velocity, 3);
    pack_f32_array(&p, sample->acceleration, 3);
    pack_f32_array(&p, sample->jerk, 3);
    pack_f32(&p, sample->yaw);
    pack_f32(&p, sample->yawspeed);

    ULYSSES_ASSERT(p == payload + sizeof(payload), "trajectory_setpoint payload size mismatch");
    return write_topic(log, TOPIC_TRAJECTORY_SETPOINT, 0, payload, sizeof(payload));
}

enum uls_status
px4_log_vehicle_global_position(px4_log_t *log, uint64_t timestamp_us,
                                const struct px4_log_vehicle_global_position *sample)
{
    assert_topic_args(log, sample);

    uint8_t payload[56];
    uint8_t *p = payload;
    pack_u64(&p, timestamp_us);
    pack_u64(&p, sample->timestamp_sample);
    pack_f64(&p, sample->lat);
    pack_f64(&p, sample->lon);
    pack_f32(&p, sample->alt);
    pack_f32(&p, sample->alt_ellipsoid);
    pack_bool(&p, sample->lat_lon_valid);
    pack_bool(&p, sample->alt_valid);
    pack_f32(&p, sample->eph);
    pack_f32(&p, sample->epv);
    pack_f32(&p, sample->terrain_alt);
    pack_bool(&p, sample->terrain_alt_valid);
    pack_bool(&p, sample->dead_reckoning);

    ULYSSES_ASSERT(p == payload + sizeof(payload), "vehicle_global_position payload size mismatch");
    return write_topic(log, TOPIC_VEHICLE_GLOBAL_POSITION, 0, payload, sizeof(payload));
}

enum uls_status px4_log_estimator_sensor_bias(px4_log_t *log, uint64_t timestamp_us,
                                              const struct px4_log_estimator_sensor_bias *sample)
{
    assert_topic_args(log, sample);

    uint8_t payload[55];
    uint8_t *p = payload;
    pack_u64(&p, timestamp_us);
    pack_u64(&p, sample->timestamp_sample);
    pack_f32_array(&p, sample->gyro_bias, 3);
    pack_bool(&p, sample->gyro_bias_valid);
    pack_f32_array(&p, sample->accel_bias, 3);
    pack_bool(&p, sample->accel_bias_valid);
    pack_f32_array(&p, sample->mag_bias, 3);
    pack_bool(&p, sample->mag_bias_valid);

    ULYSSES_ASSERT(p == payload + sizeof(payload), "estimator_sensor_bias payload size mismatch");
    return write_topic(log, TOPIC_ESTIMATOR_SENSOR_BIAS, 0, payload, sizeof(payload));
}

enum uls_status px4_log_actuator_outputs(px4_log_t *log, uint64_t timestamp_us,
                                         const struct px4_log_actuator_outputs *sample)
{
    assert_topic_args(log, sample);

    uint8_t payload[76];
    uint8_t *p = payload;
    pack_u64(&p, timestamp_us);
    pack_u32(&p, sample->noutputs);
    pack_f32_array(&p, sample->output, PX4_LOG_ACTUATOR_OUTPUTS_COUNT);

    ULYSSES_ASSERT(p == payload + sizeof(payload), "actuator_outputs payload size mismatch");
    return write_topic(log, TOPIC_ACTUATOR_OUTPUTS, 0, payload, sizeof(payload));
}

enum uls_status px4_log_actuator_motors(px4_log_t *log, uint64_t timestamp_us,
                                        const struct px4_log_actuator_motors *sample)
{
    assert_topic_args(log, sample);

    uint8_t payload[64];
    uint8_t *p = payload;
    pack_u64(&p, timestamp_us);
    pack_u64(&p, sample->timestamp_sample);
    // pack_u16(&p, sample->reversible_flags); // PX4-specific
    pack_f32_array(&p, sample->control, PX4_LOG_ACTUATOR_MOTORS_COUNT);

    ULYSSES_ASSERT(p == payload + sizeof(payload), "actuator_motors payload size mismatch");
    return write_topic(log, TOPIC_ACTUATOR_MOTORS, 0, payload, sizeof(payload));
}

enum uls_status px4_log_actuator_servos(px4_log_t *log, uint64_t timestamp_us,
                                        const struct px4_log_actuator_servos *sample)
{
    assert_topic_args(log, sample);

    uint8_t payload[76];
    uint8_t *p = payload;
    pack_u64(&p, timestamp_us);
    pack_u64(&p, sample->timestamp_sample);
    pack_f32_array(&p, sample->control, PX4_LOG_ACTUATOR_SERVOS_COUNT);

    ULYSSES_ASSERT(p == payload + sizeof(payload), "actuator_servos payload size mismatch");
    return write_topic(log, TOPIC_ACTUATOR_SERVOS, 0, payload, sizeof(payload));
}

enum uls_status px4_log_esc_status(px4_log_t *log, uint64_t timestamp_us,
                                   const struct px4_log_esc_status *sample)
{
    assert_topic_args(log, sample);

    uint8_t payload[409];
    uint8_t *p = payload;
    pack_u64(&p, timestamp_us);
    // pack_u16(&p, sample->counter);          // PX4-specific
    pack_u8(&p, sample->esc_count);
    // pack_u8(&p, sample->esc_connectiontype); // PX4-specific
    pack_u16(&p, sample->esc_online_flags);
    pack_u16(&p, sample->esc_armed_flags);

    for (uint32_t i = 0; i < PX4_LOG_ESC_STATUS_MAX; i++) {
        const struct px4_log_esc_report *r = &sample->esc[i];
        pack_u64(&p, r->timestamp);
        pack_u32(&p, r->esc_errorcount);
        pack_i32(&p, r->esc_rpm);
        pack_f32(&p, r->esc_voltage);
        pack_f32(&p, r->esc_current);
        pack_f32(&p, r->esc_temperature);
        pack_i16(&p, r->motor_temperature);
        // pack_u8(&p, r->esc_state);         // PX4-specific
        // pack_u8(&p, r->actuator_function); // PX4-specific
        pack_u16(&p, r->failures);
        pack_i8(&p, r->esc_power);
    }

    ULYSSES_ASSERT(p == payload + sizeof(payload), "esc_status payload size mismatch");
    return write_topic(log, TOPIC_ESC_STATUS, 0, payload, sizeof(payload));
}

enum uls_status px4_log_battery_status(px4_log_t *log, uint64_t timestamp_us,
                                       const struct px4_log_battery_status *sample)
{
    assert_topic_args(log, sample);

    uint8_t payload[41];
    uint8_t *p = payload;
    pack_u64(&p, timestamp_us);
    pack_bool(&p, sample->connected);
    pack_f32(&p, sample->voltage_v);
    pack_f32(&p, sample->current_a);
    pack_f32(&p, sample->current_average_a);
    pack_f32(&p, sample->discharged_mah);
    pack_f32(&p, sample->remaining);
    pack_f32(&p, sample->time_remaining_s);
    pack_f32(&p, sample->temperature);
    pack_u8(&p, sample->cell_count);
    pack_u16(&p, sample->faults);
    pack_u8(&p, sample->warning);

    ULYSSES_ASSERT(p == payload + sizeof(payload), "battery_status payload size mismatch");
    return write_topic(log, TOPIC_BATTERY_STATUS, 0, payload, sizeof(payload));
}

enum uls_status px4_log_vehicle_status(px4_log_t *log, uint64_t timestamp_us,
                                       const struct px4_log_vehicle_status *sample)
{
    assert_topic_args(log, sample);

    uint8_t payload[26];
    uint8_t *p = payload;
    pack_u64(&p, timestamp_us);
    pack_u64(&p, sample->armed_time);
    pack_u64(&p, sample->takeoff_time);
    pack_u8(&p, sample->arming_state);
    // pack_u8(&p, sample->nav_state);                // PX4-specific
    // pack_u16(&p, sample->failure_detector_status); // PX4-specific
    // pack_u8(&p, sample->vehicle_type);             // PX4-specific
    pack_bool(&p, sample->failsafe);
    // pack_bool(&p, sample->rc_signal_lost);         // PX4-specific
    // pack_bool(&p, sample->data_link_lost);         // PX4-specific
    // pack_bool(&p, sample->gcs_connection_lost);    // PX4-specific

    ULYSSES_ASSERT(p == payload + sizeof(payload), "vehicle_status payload size mismatch");
    return write_topic(log, TOPIC_VEHICLE_STATUS, 0, payload, sizeof(payload));
}
