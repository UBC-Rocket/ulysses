#include "unity.h"

#include <stdbool.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#include "ulysses/lib/buffer.h"
#include "ulysses/lib/timestamp.h"
#include "ulysses/svc/px4_log.h"

#include "px4_log/px4_log.h"

#define MOCK_STORAGE_CAP (65536)
#define MAX_WRITE_CALLS (256)
#define MAX_FORMATS (32)
#define MAX_SUBS (64)
#define MAX_DATA_RECORDS (256)

static uint64_t fake_now_us = 1000000;

static uint64_t fake_timestamp(void)
{
    return fake_now_us;
}

struct mock_write_call {
    uint32_t length;
    bool aligned_4;
};

struct mock_storage {
    uint8_t bytes[MOCK_STORAGE_CAP];
    uint32_t size;
    uint32_t open_count;
    uint32_t write_count;
    uint32_t sync_count;
    uint32_t close_count;
    struct mock_write_call writes[MAX_WRITE_CALLS];

    enum uls_status open_error;
    enum uls_status write_error;
    uint32_t fail_write_on_call; // 1-based call index; 0 disables
    enum uls_status sync_error;
    enum uls_status close_error;
};

static enum uls_status mock_open_next(void *ctx)
{
    struct mock_storage *m = ctx;
    m->open_count++;
    if (m->open_error != ULS_STATUS_OK) {
        return m->open_error;
    }
    m->size = 0;
    m->write_count = 0;
    m->sync_count = 0;
    return ULS_STATUS_OK;
}

static enum uls_status mock_write(void *ctx, const uint8_t *data, uint32_t length)
{
    struct mock_storage *m = ctx;
    m->write_count++;
    if (m->write_count <= MAX_WRITE_CALLS) {
        m->writes[m->write_count - 1].length = length;
        m->writes[m->write_count - 1].aligned_4 = (((uintptr_t)data) % 4) == 0;
    }

    if (m->fail_write_on_call != 0 && m->write_count == m->fail_write_on_call) {
        return m->write_error;
    }

    if (m->size + length > MOCK_STORAGE_CAP) {
        return ULS_STATUS_NO_SPACE;
    }

    memcpy(m->bytes + m->size, data, length);
    m->size += length;
    return ULS_STATUS_OK;
}

static enum uls_status mock_sync(void *ctx)
{
    struct mock_storage *m = ctx;
    m->sync_count++;
    return m->sync_error;
}

static enum uls_status mock_close(void *ctx)
{
    struct mock_storage *m = ctx;
    m->close_count++;
    return m->close_error;
}

static const struct px4_log_storage_ops mock_ops = {
    .open_next = mock_open_next,
    .write = mock_write,
    .sync = mock_sync,
    .close = mock_close,
};

static void init_logger(px4_log_t *log, struct mock_storage *storage, uint32_t sync_interval_ms)
{
    memset(storage, 0, sizeof(*storage));
    struct px4_log_config cfg = {
        .storage = {.ctx = storage, .ops = &mock_ops},
        .hw_version = "TVR_FC_2026-27",
        .sync_interval_ms = sync_interval_ms,
    };
    px4_log_core_init(log, &cfg);
}

static float read_f32_le(const uint8_t *buf)
{
    uint32_t bits = buffer_read_uint32_le(buf);
    float val;
    memcpy(&val, &bits, sizeof(val));
    return val;
}

static double read_f64_le(const uint8_t *buf)
{
    uint64_t bits = buffer_read_uint64_le(buf);
    double val;
    memcpy(&val, &bits, sizeof(val));
    return val;
}

struct parsed_format {
    char name[64];
    uint32_t payload_size;
};

struct parsed_sub {
    uint16_t msg_id;
    uint8_t multi_id;
    char name[64];
};

struct parsed_data {
    uint16_t msg_id;
    const uint8_t *payload;
    uint32_t length;
};

struct parsed_event {
    char level;
    uint64_t timestamp;
    char message[128];
};

struct parsed_ulog {
    uint64_t header_timestamp;
    uint32_t flag_bits_count;
    char sys_name[64];
    char ver_hw[64];
    char ver_sw[128];
    uint32_t format_count;
    struct parsed_format formats[MAX_FORMATS];
    uint32_t sub_count;
    struct parsed_sub subs[MAX_SUBS];
    uint32_t data_count;
    struct parsed_data data[MAX_DATA_RECORDS];
    uint32_t event_count;
    struct parsed_event events[16];
    uint32_t dropout_count;
    uint16_t dropouts[16];
};

static uint32_t ulog_base_type_size(const char *type, uint32_t len)
{
    if (len == 6 && memcmp(type, "uint64", 6) == 0) {
        return 8;
    }
    if (len == 8 && memcmp(type, "uint64_t", 8) == 0) {
        return 8;
    }
    if (len == 7 && memcmp(type, "int64_t", 7) == 0) {
        return 8;
    }
    if (len == 6 && memcmp(type, "double", 6) == 0) {
        return 8;
    }
    if (len == 8 && memcmp(type, "uint32_t", 8) == 0) {
        return 4;
    }
    if (len == 7 && memcmp(type, "int32_t", 7) == 0) {
        return 4;
    }
    if (len == 5 && memcmp(type, "float", 5) == 0) {
        return 4;
    }
    if (len == 8 && memcmp(type, "uint16_t", 8) == 0) {
        return 2;
    }
    if (len == 7 && memcmp(type, "int16_t", 7) == 0) {
        return 2;
    }
    if (len == 7 && memcmp(type, "uint8_t", 7) == 0) {
        return 1;
    }
    if (len == 6 && memcmp(type, "int8_t", 6) == 0) {
        return 1;
    }
    if (len == 4 && memcmp(type, "bool", 4) == 0) {
        return 1;
    }
    if (len == 4 && memcmp(type, "char", 4) == 0) {
        return 1;
    }
    return 0;
}

static uint32_t resolve_type_size(const struct parsed_ulog *u, const char *type, uint32_t len)
{
    uint32_t base = ulog_base_type_size(type, len);
    if (base > 0) {
        return base;
    }

    for (uint32_t i = 0; i < u->format_count; i++) {
        if (strlen(u->formats[i].name) == len && memcmp(u->formats[i].name, type, len) == 0) {
            return u->formats[i].payload_size;
        }
    }
    return 0;
}

static void parse_format_record(const struct parsed_ulog *u, const uint8_t *payload,
                                uint32_t length, struct parsed_format *out)
{
    const char *p = (const char *)payload;
    const char *end = p + length;

    const char *colon = memchr(p, ':', end - p);
    TEST_ASSERT_NOT_NULL(colon);
    uint32_t name_len = colon - p;
    TEST_ASSERT_TRUE(name_len < sizeof(out->name));
    memcpy(out->name, p, name_len);
    out->name[name_len] = '\0';

    p = colon + 1;
    uint32_t total_size = 0;
    while (p < end) {
        const char *semi = memchr(p, ';', end - p);
        TEST_ASSERT_NOT_NULL(semi);
        const char *space = memchr(p, ' ', semi - p);
        TEST_ASSERT_NOT_NULL(space);

        const char *lbrack = memchr(p, '[', space - p);
        uint32_t base_len = lbrack != NULL ? (uint32_t)(lbrack - p) : (uint32_t)(space - p);
        uint32_t elem_size = resolve_type_size(u, p, base_len);
        TEST_ASSERT_TRUE(elem_size > 0);

        uint32_t count = 1;
        if (lbrack != NULL) {
            count = strtoul(lbrack + 1, NULL, 10);
            TEST_ASSERT_TRUE(count > 0);
        }

        total_size += elem_size * count;
        p = semi + 1;
    }

    out->payload_size = total_size;
}

static void parse_ulog_stream(const uint8_t *buf, uint32_t size, struct parsed_ulog *out)
{
    memset(out, 0, sizeof(*out));
    TEST_ASSERT_TRUE(size >= 16);

    static const uint8_t magic[8] = {'U', 'L', 'o', 'g', 0x01, 0x12, 0x35, 0x01};
    TEST_ASSERT_EQUAL_UINT8_ARRAY(magic, buf, 8);
    out->header_timestamp = buffer_read_uint64_le(buf + 8);

    uint32_t pos = 16;
    while (pos < size) {
        TEST_ASSERT_TRUE(pos + 3 <= size);
        uint16_t msg_size = buffer_read_uint16_le(buf + pos);
        uint8_t msg_type = buf[pos + 2];
        pos += 3;
        TEST_ASSERT_TRUE(pos + msg_size <= size);
        const uint8_t *payload = buf + pos;

        if (msg_type == 'B') {
            TEST_ASSERT_EQUAL_UINT16(40, msg_size);
            out->flag_bits_count++;
        } else if (msg_type == 'I') {
            TEST_ASSERT_TRUE(msg_size >= 1);
            uint8_t key_len = payload[0];
            TEST_ASSERT_TRUE(1 + key_len <= msg_size);
            const char *key = (const char *)(payload + 1);
            const char *val = (const char *)(payload + 1 + key_len);
            uint32_t val_len = msg_size - 1 - key_len;

            if (key_len >= 8 && memcmp(key + key_len - 8, "sys_name", 8) == 0) {
                TEST_ASSERT_TRUE(val_len < sizeof(out->sys_name));
                memcpy(out->sys_name, val, val_len);
                out->sys_name[val_len] = '\0';
            } else if (key_len >= 6 && memcmp(key + key_len - 6, "ver_hw", 6) == 0) {
                TEST_ASSERT_TRUE(val_len < sizeof(out->ver_hw));
                memcpy(out->ver_hw, val, val_len);
                out->ver_hw[val_len] = '\0';
            } else if (key_len >= 6 && memcmp(key + key_len - 6, "ver_sw", 6) == 0) {
                TEST_ASSERT_TRUE(val_len < sizeof(out->ver_sw));
                memcpy(out->ver_sw, val, val_len);
                out->ver_sw[val_len] = '\0';
            }
        } else if (msg_type == 'F') {
            TEST_ASSERT_TRUE(out->format_count < MAX_FORMATS);
            parse_format_record(out, payload, msg_size, &out->formats[out->format_count]);
            out->format_count++;
        } else if (msg_type == 'A') {
            TEST_ASSERT_TRUE(msg_size > 3);
            TEST_ASSERT_TRUE(out->sub_count < MAX_SUBS);
            struct parsed_sub *sub = &out->subs[out->sub_count++];
            sub->multi_id = payload[0];
            sub->msg_id = buffer_read_uint16_le(payload + 1);
            uint32_t name_len = msg_size - 3;
            TEST_ASSERT_TRUE(name_len < sizeof(sub->name));
            memcpy(sub->name, payload + 3, name_len);
            sub->name[name_len] = '\0';
        } else if (msg_type == 'D') {
            TEST_ASSERT_TRUE(msg_size >= 2);
            if (out->data_count < MAX_DATA_RECORDS) {
                struct parsed_data *d = &out->data[out->data_count++];
                d->msg_id = buffer_read_uint16_le(payload);
                d->payload = payload + 2;
                d->length = msg_size - 2;
            }
        } else if (msg_type == 'L') {
            TEST_ASSERT_TRUE(msg_size >= 9);
            TEST_ASSERT_TRUE(out->event_count < 16);
            struct parsed_event *ev = &out->events[out->event_count++];
            ev->level = payload[0];
            ev->timestamp = buffer_read_uint64_le(payload + 1);
            uint32_t msg_len = msg_size - 9;
            TEST_ASSERT_TRUE(msg_len < sizeof(ev->message));
            memcpy(ev->message, payload + 9, msg_len);
            ev->message[msg_len] = '\0';
        } else if (msg_type == 'O') {
            TEST_ASSERT_EQUAL_UINT16(2, msg_size);
            TEST_ASSERT_TRUE(out->dropout_count < 16);
            out->dropouts[out->dropout_count++] = buffer_read_uint16_le(payload);
        } else {
            TEST_FAIL_MESSAGE("unexpected ULog record type");
        }

        pos += msg_size;
    }
    TEST_ASSERT_EQUAL_UINT32(size, pos);
}

static uint32_t find_format_size(const struct parsed_ulog *u, const char *name)
{
    for (uint32_t i = 0; i < u->format_count; i++) {
        if (strcmp(u->formats[i].name, name) == 0) {
            return u->formats[i].payload_size;
        }
    }
    TEST_FAIL_MESSAGE("format not found");
    return 0;
}

void setUp(void)
{
    fake_now_us = 1000000;
    timestamp_set_source(fake_timestamp);
}

void tearDown(void)
{
}

void test_preamble_records(void)
{
    px4_log_t log;
    struct mock_storage storage;
    init_logger(&log, &storage, 1000);

    TEST_ASSERT_EQUAL(ULS_STATUS_OK, px4_log_start(&log));
    TEST_ASSERT_EQUAL(ULS_STATUS_OK, px4_log_stop(&log));

    struct parsed_ulog u;
    parse_ulog_stream(storage.bytes, storage.size, &u);

    TEST_ASSERT_TRUE(u.header_timestamp == 1000000);
    TEST_ASSERT_EQUAL_UINT32(1, u.flag_bits_count);
    TEST_ASSERT_EQUAL_STRING("Ulysses", u.sys_name);
    TEST_ASSERT_EQUAL_STRING("TVR_FC_2026-27", u.ver_hw);
    TEST_ASSERT_TRUE(strlen(u.ver_sw) > 0);
    TEST_ASSERT_EQUAL_UINT32(26, u.format_count);
    TEST_ASSERT_EQUAL_UINT32(0, u.sub_count);
}

void test_all_topics_events_and_dropouts(void)
{
    px4_log_t log;
    struct mock_storage storage;
    init_logger(&log, &storage, 5000);

    TEST_ASSERT_EQUAL(ULS_STATUS_OK, px4_log_start(&log));

    const struct px4_log_sensor_combined sc = {
        .gyro_rad = {0.1f, -0.2f, 0.3f},
        .accelerometer_m_s2 = {0.0f, 0.0f, -9.81f},
        .accelerometer_clipping = 1,
        .gyro_clipping = 2,
    };
    TEST_ASSERT_EQUAL(ULS_STATUS_OK, px4_log_sensor_combined(&log, 1000100, &sc));

    // Include an arbitrary higher multi_id (5) to verify generic lazy subscription.
    const uint8_t imu_instances[4] = {0, 1, 2, 5};
    for (uint32_t k = 0; k < 4; k++) {
        uint8_t i = imu_instances[k];
        const struct px4_log_sensor_accel accel = {
            .timestamp_sample = 1000100 + i,
            .x = 1.0f + i,
            .y = -2.0f,
            .z = -9.81f,
            .temperature = 35.5f,
            .clip_counter = {1, 2, 3},
        };
        TEST_ASSERT_EQUAL(ULS_STATUS_OK, px4_log_sensor_accel(&log, i, 1000200 + i, &accel));

        if (i < 3) {
            const struct px4_log_sensor_gyro gyro = {
                .timestamp_sample = 1000300 + i,
                .x = 0.01f + i,
                .y = 0.02f,
                .z = 0.03f,
                .temperature = 36.0f,
                .clip_counter = {0, 1, 0},
            };
            TEST_ASSERT_EQUAL(ULS_STATUS_OK, px4_log_sensor_gyro(&log, i, 1000400 + i, &gyro));
        }
    }

    const struct px4_log_vehicle_air_data air = {
        .timestamp_sample = 1000500,
        .baro_alt_meter = 123.4f,
        .baro_pressure_pa = 101325.0f,
        .ambient_temperature = 21.5f,
        .rho = 1.225f,
    };
    TEST_ASSERT_EQUAL(ULS_STATUS_OK, px4_log_vehicle_air_data(&log, 1000510, &air));

    const struct px4_log_vehicle_magnetometer mag = {
        .timestamp_sample = 1000600,
        .magnetometer_ga = {0.2f, 0.05f, 0.45f},
    };
    TEST_ASSERT_EQUAL(ULS_STATUS_OK, px4_log_vehicle_magnetometer(&log, 1000610, &mag));

    const struct px4_log_distance_sensor dist = {
        .min_distance = 0.05f,
        .max_distance = 6.0f,
        .current_distance = 1.75f,
        .variance = 0.01f,
        .signal_quality = 85,
        .type = PX4_LOG_DISTANCE_SENSOR_LASER,
    };
    TEST_ASSERT_EQUAL(ULS_STATUS_OK, px4_log_distance_sensor(&log, 1000700, &dist));

    const struct px4_log_sensor_gps gps = {
        .latitude_deg = 49.260605,
        .longitude_deg = -123.245994,
        .altitude_msl_m = 95.25,
        .altitude_ellipsoid_m = 77.5,
        .eph = 0.4f,
        .epv = 0.6f,
        .vel_m_s = 1.2f,
        .cog_rad = 1.57f,
        .fix_type = PX4_LOG_GPS_FIX_RTK_FIXED,
        .satellites_used = 18,
    };
    TEST_ASSERT_EQUAL(ULS_STATUS_OK, px4_log_sensor_gps(&log, 1000800, &gps));

    const struct px4_log_vehicle_attitude att = {
        .timestamp_sample = 1000900,
        .q = {1.0f, 0.0f, 0.0f, 0.0f},
    };
    TEST_ASSERT_EQUAL(ULS_STATUS_OK, px4_log_vehicle_attitude(&log, 1000910, &att));

    const struct px4_log_vehicle_attitude_setpoint att_sp = {
        .q_d = {0.99f, 0.05f, -0.05f, 0.1f},
        .thrust_body = {0.0f, 0.0f, -0.6f},
    };
    TEST_ASSERT_EQUAL(ULS_STATUS_OK, px4_log_vehicle_attitude_setpoint(&log, 1001000, &att_sp));

    const struct px4_log_vehicle_angular_velocity ang_vel = {
        .timestamp_sample = 1001100,
        .xyz = {0.01f, -0.02f, 0.03f},
    };
    TEST_ASSERT_EQUAL(ULS_STATUS_OK, px4_log_vehicle_angular_velocity(&log, 1001110, &ang_vel));

    const struct px4_log_vehicle_rates_setpoint rates_sp = {
        .roll = 0.2f,
        .pitch = -0.3f,
        .yaw = 0.1f,
        .thrust_body = {0.0f, 0.0f, -0.5f},
    };
    TEST_ASSERT_EQUAL(ULS_STATUS_OK, px4_log_vehicle_rates_setpoint(&log, 1001200, &rates_sp));

    const struct px4_log_vehicle_acceleration vacc = {
        .timestamp_sample = 1001300,
        .xyz = {0.1f, 0.2f, -9.8f},
    };
    TEST_ASSERT_EQUAL(ULS_STATUS_OK, px4_log_vehicle_acceleration(&log, 1001310, &vacc));

    const struct px4_log_vehicle_thrust_setpoint thrust_sp = {
        .timestamp_sample = 1001400,
        .xyz = {0.0f, 0.0f, -0.7f},
    };
    TEST_ASSERT_EQUAL(ULS_STATUS_OK, px4_log_vehicle_thrust_setpoint(&log, 1001410, &thrust_sp));

    const struct px4_log_vehicle_torque_setpoint torque_sp = {
        .timestamp_sample = 1001500,
        .xyz = {0.05f, -0.05f, 0.01f},
    };
    TEST_ASSERT_EQUAL(ULS_STATUS_OK, px4_log_vehicle_torque_setpoint(&log, 1001510, &torque_sp));

    const struct px4_log_vehicle_local_position lpos = {
        .timestamp_sample = 1001600,
        .xy_global = true,
        .z_global = true,
        .x = 1.0f,
        .y = 2.0f,
        .z = -10.0f,
        .vx = 0.5f,
        .vy = -0.5f,
        .vz = -0.1f,
        .ax = 0.01f,
        .ay = 0.02f,
        .az = 0.03f,
        .heading = 0.25f,
        .eph = 0.3f,
        .epv = 0.5f,
        .evh = 0.1f,
        .evv = 0.2f,
        .dist_bottom = 10.0f,
        .dist_bottom_valid = true,
        .dead_reckoning = false,
    };
    TEST_ASSERT_EQUAL(ULS_STATUS_OK, px4_log_vehicle_local_position(&log, 1001610, &lpos));

    const struct px4_log_vehicle_local_position_setpoint lpos_sp = {
        .x = 2.0f,
        .y = 3.0f,
        .z = -12.0f,
        .vx = 0.0f,
        .vy = 0.0f,
        .vz = 0.0f,
        .acceleration = {0.0f, 0.0f, 0.0f},
        .jerk = {0.0f, 0.0f, 0.0f},
        .yaw = 0.5f,
        .yawspeed = 0.0f,
    };
    TEST_ASSERT_EQUAL(ULS_STATUS_OK,
                      px4_log_vehicle_local_position_setpoint(&log, 1001700, &lpos_sp));

    const struct px4_log_trajectory_setpoint traj_sp = {
        .position = {1.0f, 2.0f, -5.0f},
        .velocity = {0.1f, 0.2f, -0.3f},
        .acceleration = {0.0f, 0.0f, 0.0f},
        .jerk = {0.0f, 0.0f, 0.0f},
        .yaw = 1.0f,
        .yawspeed = 0.1f,
    };
    TEST_ASSERT_EQUAL(ULS_STATUS_OK, px4_log_trajectory_setpoint(&log, 1001800, &traj_sp));

    const struct px4_log_vehicle_global_position gpos = {
        .timestamp_sample = 1001900,
        .lat = 49.260605,
        .lon = -123.245994,
        .alt = 105.0f,
        .alt_ellipsoid = 87.0f,
        .lat_lon_valid = true,
        .alt_valid = true,
        .eph = 0.4f,
        .epv = 0.6f,
        .terrain_alt = 95.0f,
        .terrain_alt_valid = true,
        .dead_reckoning = false,
    };
    TEST_ASSERT_EQUAL(ULS_STATUS_OK, px4_log_vehicle_global_position(&log, 1001910, &gpos));

    const struct px4_log_estimator_sensor_bias bias = {
        .timestamp_sample = 1002000,
        .gyro_bias = {0.001f, -0.002f, 0.003f},
        .gyro_bias_valid = true,
        .accel_bias = {0.01f, -0.02f, 0.03f},
        .accel_bias_valid = true,
        .mag_bias = {0.005f, 0.006f, -0.007f},
        .mag_bias_valid = false,
    };
    TEST_ASSERT_EQUAL(ULS_STATUS_OK, px4_log_estimator_sensor_bias(&log, 1002010, &bias));

    const struct px4_log_actuator_outputs act_out = {
        .noutputs = 4,
        .output = {0.5f, 0.5f, 0.1f, -0.1f},
    };
    TEST_ASSERT_EQUAL(ULS_STATUS_OK, px4_log_actuator_outputs(&log, 1002100, &act_out));

    const struct px4_log_actuator_motors motors = {
        .timestamp_sample = 1002200,
        .control = {0.6f, 0.65f},
    };
    TEST_ASSERT_EQUAL(ULS_STATUS_OK, px4_log_actuator_motors(&log, 1002210, &motors));

    const struct px4_log_actuator_servos servos = {
        .timestamp_sample = 1002300,
        .control = {0.1f, -0.1f, 0.2f, -0.2f},
    };
    TEST_ASSERT_EQUAL(ULS_STATUS_OK, px4_log_actuator_servos(&log, 1002310, &servos));

    const struct px4_log_esc_status esc_status = {
        .esc_count = 2,
        .esc_online_flags = 0x0003,
        .esc_armed_flags = 0x0003,
        .esc =
            {
                [0] =
                    {
                        .timestamp = 1002400,
                        .esc_errorcount = 0,
                        .esc_rpm = 12000,
                        .esc_voltage = 24.5f,
                        .esc_current = 18.2f,
                        .esc_temperature = 42.0f,
                        .motor_temperature = 55,
                        .failures = 0,
                        .esc_power = 65,
                    },
                [1] =
                    {
                        .timestamp = 1002401,
                        .esc_errorcount = 1,
                        .esc_rpm = 12500,
                        .esc_voltage = 24.4f,
                        .esc_current = 18.5f,
                        .esc_temperature = 43.0f,
                        .motor_temperature = 56,
                        .failures = 0,
                        .esc_power = 66,
                    },
            },
    };
    TEST_ASSERT_EQUAL(ULS_STATUS_OK, px4_log_esc_status(&log, 1002410, &esc_status));

    const struct px4_log_battery_status batt = {
        .connected = true,
        .voltage_v = 24.4f,
        .current_a = 36.4f,
        .current_average_a = 35.0f,
        .discharged_mah = 420.0f,
        .remaining = 0.85f,
        .time_remaining_s = 300.0f,
        .temperature = 31.0f,
        .cell_count = 6,
        .faults = 0,
        .warning = PX4_LOG_BATTERY_WARNING_NONE,
    };
    TEST_ASSERT_EQUAL(ULS_STATUS_OK, px4_log_battery_status(&log, 1002500, &batt));

    const struct px4_log_vehicle_status vstat = {
        .armed_time = 900000,
        .takeoff_time = 950000,
        .arming_state = PX4_LOG_ARMING_STATE_ARMED,
        .failsafe = false,
    };
    TEST_ASSERT_EQUAL(ULS_STATUS_OK, px4_log_vehicle_status(&log, 1002600, &vstat));

    // Repeat a sample on an already-subscribed topic to ensure no duplicate 'A' is emitted.
    TEST_ASSERT_EQUAL(ULS_STATUS_OK, px4_log_vehicle_status(&log, 1002650, &vstat));

    const struct px4_log_event ev = {
        .level = PX4_LOG_EVENT_WARNING,
        .message = "high vibration detected",
    };
    TEST_ASSERT_EQUAL(ULS_STATUS_OK, px4_log_event(&log, 1002700, &ev));
    TEST_ASSERT_EQUAL(ULS_STATUS_OK, px4_log_dropout(&log, 125));

    TEST_ASSERT_EQUAL(ULS_STATUS_OK, px4_log_stop(&log));

    struct parsed_ulog u;
    parse_ulog_stream(storage.bytes, storage.size, &u);

    // 30 unique (topic, multi_id) subscriptions created lazily (msg_id 0..29), 31 data records.
    TEST_ASSERT_EQUAL_UINT32(30, u.sub_count);
    TEST_ASSERT_EQUAL_UINT32(31, u.data_count);
    for (uint16_t i = 0; i < u.sub_count; i++) {
        TEST_ASSERT_EQUAL_UINT16(i, u.subs[i].msg_id);
    }
    for (uint32_t i = 0; i < u.data_count; i++) {
        uint16_t id = u.data[i].msg_id;
        TEST_ASSERT_TRUE(id < u.sub_count);
        uint32_t expected_len = find_format_size(&u, u.subs[id].name);
        TEST_ASSERT_EQUAL_UINT32(expected_len, u.data[i].length);
    }

    // Verify arbitrary IMU instance 5 was subscribed with multi_id == 5
    TEST_ASSERT_EQUAL_STRING("sensor_accel", u.subs[7].name);
    TEST_ASSERT_EQUAL_UINT8(5, u.subs[7].multi_id);

    // Spot-check little-endian field encoding across representative types
    // sensor_combined (record 0)
    const uint8_t *p0 = u.data[0].payload;
    TEST_ASSERT_TRUE(buffer_read_uint64_le(p0) == 1000100);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.1f, read_f32_le(p0 + 8));
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, -9.81f, read_f32_le(p0 + 28));
    TEST_ASSERT_EQUAL_UINT8(1, p0[32]);
    TEST_ASSERT_EQUAL_UINT8(2, p0[33]);

    // sensor_gps (record 11)
    const uint8_t *pgps = u.data[11].payload;
    TEST_ASSERT_TRUE(buffer_read_uint64_le(pgps) == 1000800);
    TEST_ASSERT_TRUE(read_f64_le(pgps + 8) == 49.260605);
    TEST_ASSERT_TRUE(read_f64_le(pgps + 16) == -123.245994);
    TEST_ASSERT_EQUAL_UINT8(PX4_LOG_GPS_FIX_RTK_FIXED, pgps[56]);
    TEST_ASSERT_EQUAL_UINT8(18, pgps[57]);

    // esc_status (record 27, with nested esc_report[12])
    const uint8_t *pesc = u.data[27].payload;
    TEST_ASSERT_EQUAL_UINT32(409, u.data[27].length);
    TEST_ASSERT_TRUE(buffer_read_uint64_le(pesc) == 1002410);
    TEST_ASSERT_EQUAL_UINT8(2, pesc[8]);
    TEST_ASSERT_EQUAL_UINT16(0x0003, buffer_read_uint16_le(pesc + 9));
    TEST_ASSERT_EQUAL_INT32(12000, buffer_read_int32_le(pesc + 13 + 12));
    TEST_ASSERT_EQUAL_INT32(12500, buffer_read_int32_le(pesc + 13 + 33 + 12));

    // vehicle_status (records 29 and 30 share the same msg_id 29)
    TEST_ASSERT_EQUAL_UINT16(29, u.data[29].msg_id);
    TEST_ASSERT_EQUAL_UINT16(29, u.data[30].msg_id);
    const uint8_t *pvs = u.data[29].payload;
    TEST_ASSERT_TRUE(buffer_read_uint64_le(pvs) == 1002600);
    TEST_ASSERT_TRUE(buffer_read_uint64_le(pvs + 8) == 900000);
    TEST_ASSERT_EQUAL_UINT8(PX4_LOG_ARMING_STATE_ARMED, pvs[24]);
    TEST_ASSERT_EQUAL_UINT8(0, pvs[25]); // failsafe

    // Event and dropout records
    TEST_ASSERT_EQUAL_UINT32(1, u.event_count);
    TEST_ASSERT_EQUAL_CHAR('4', u.events[0].level);
    TEST_ASSERT_TRUE(u.events[0].timestamp == 1002700);
    TEST_ASSERT_EQUAL_STRING("high vibration detected", u.events[0].message);

    TEST_ASSERT_EQUAL_UINT32(1, u.dropout_count);
    TEST_ASSERT_EQUAL_UINT16(125, u.dropouts[0]);
}

void test_4kb_buffer_flushing_and_sector_aligned_sync(void)
{
    px4_log_t log;
    struct mock_storage storage;
    init_logger(&log, &storage, 60000);

    TEST_ASSERT_EQUAL(ULS_STATUS_OK, px4_log_start(&log));

    const struct px4_log_actuator_outputs sample = {
        .noutputs = 8,
        .output = {1.0f, 2.0f, 3.0f, 4.0f, 5.0f, 6.0f, 7.0f, 8.0f},
    };

    // Write enough samples (~81 bytes each) to cross at least two 4 KB buffer flushes.
    for (uint32_t i = 0; i < 90; i++) {
        TEST_ASSERT_EQUAL(ULS_STATUS_OK,
                          px4_log_actuator_outputs(&log, 2000000 + i * 100, &sample));
    }

    // Ensure there are buffered bytes with a non-512 remainder before mid-session sync.
    TEST_ASSERT_TRUE(log.buf_used > PX4_LOG_SECTOR_SIZE);
    TEST_ASSERT_TRUE((log.buf_used % PX4_LOG_SECTOR_SIZE) != 0);
    uint32_t expected_remainder = log.buf_used % PX4_LOG_SECTOR_SIZE;

    uint32_t writes_before_sync = storage.write_count;
    TEST_ASSERT_TRUE(writes_before_sync >= 2);
    for (uint32_t i = 0; i < writes_before_sync; i++) {
        TEST_ASSERT_EQUAL_UINT32(PX4_LOG_BUFFER_SIZE, storage.writes[i].length);
        TEST_ASSERT_TRUE(storage.writes[i].aligned_4);
    }

    TEST_ASSERT_EQUAL(ULS_STATUS_OK, px4_log_sync(&log));
    TEST_ASSERT_EQUAL_UINT32(expected_remainder, log.buf_used);
    TEST_ASSERT_EQUAL_UINT32(1, storage.sync_count);
    TEST_ASSERT_EQUAL_UINT32(writes_before_sync + 1, storage.write_count);
    TEST_ASSERT_EQUAL_UINT32(0, storage.writes[writes_before_sync].length % PX4_LOG_SECTOR_SIZE);
    TEST_ASSERT_TRUE(storage.writes[writes_before_sync].aligned_4);

    // Log additional samples after the memmove remainder to verify stream continuity.
    for (uint32_t i = 90; i < 120; i++) {
        TEST_ASSERT_EQUAL(ULS_STATUS_OK,
                          px4_log_actuator_outputs(&log, 2000000 + i * 100, &sample));
    }

    TEST_ASSERT_EQUAL(ULS_STATUS_OK, px4_log_stop(&log));

    // Verify every single record parses cleanly with zero corruption across flushes and sync.
    struct parsed_ulog u;
    parse_ulog_stream(storage.bytes, storage.size, &u);
    TEST_ASSERT_EQUAL_UINT32(1, u.sub_count);
    TEST_ASSERT_EQUAL_STRING("actuator_outputs", u.subs[0].name);
    TEST_ASSERT_EQUAL_UINT32(120, u.data_count);
    for (uint32_t i = 0; i < 120; i++) {
        TEST_ASSERT_EQUAL_UINT16(0, u.data[i].msg_id);
        TEST_ASSERT_TRUE(buffer_read_uint64_le(u.data[i].payload) == (2000000 + i * 100));
    }
}

void test_periodic_sync(void)
{
    px4_log_t log;
    struct mock_storage storage;
    init_logger(&log, &storage, 500);

    TEST_ASSERT_EQUAL(ULS_STATUS_OK, px4_log_start(&log));
    TEST_ASSERT_EQUAL_UINT32(0, storage.sync_count);

    const struct px4_log_vehicle_acceleration sample = {
        .timestamp_sample = 1000100,
        .xyz = {0.0f, 0.0f, -9.81f},
    };

    // Before 500 ms interval elapses: no automatic sync.
    fake_now_us = 1400000;
    TEST_ASSERT_EQUAL(ULS_STATUS_OK, px4_log_vehicle_acceleration(&log, fake_now_us, &sample));
    TEST_ASSERT_EQUAL_UINT32(0, storage.sync_count);

    // At 500 ms: triggers sector-aligned flush + sync.
    fake_now_us = 1500000;
    TEST_ASSERT_EQUAL(ULS_STATUS_OK, px4_log_vehicle_acceleration(&log, fake_now_us, &sample));
    TEST_ASSERT_EQUAL_UINT32(1, storage.sync_count);

    // Immediate next write before another 500 ms: no extra sync.
    fake_now_us = 1700000;
    TEST_ASSERT_EQUAL(ULS_STATUS_OK, px4_log_vehicle_acceleration(&log, fake_now_us, &sample));
    TEST_ASSERT_EQUAL_UINT32(1, storage.sync_count);

    TEST_ASSERT_EQUAL(ULS_STATUS_OK, px4_log_stop(&log));
}

void test_lifecycle_and_fault_recovery(void)
{
    px4_log_t log;
    struct mock_storage storage;
    init_logger(&log, &storage, 1000);

    const struct px4_log_vehicle_acceleration sample = {
        .timestamp_sample = 1000100,
        .xyz = {0.0f, 0.0f, -9.81f},
    };
    const struct px4_log_event ev = {.level = PX4_LOG_EVENT_INFO, .message = "hello"};

    // IDLE preconditions
    TEST_ASSERT_EQUAL(ULS_STATUS_NOT_READY, px4_log_vehicle_acceleration(&log, 1000100, &sample));
    TEST_ASSERT_EQUAL(ULS_STATUS_NOT_READY, px4_log_event(&log, 1000100, &ev));
    TEST_ASSERT_EQUAL(ULS_STATUS_NOT_READY, px4_log_dropout(&log, 10));
    TEST_ASSERT_EQUAL(ULS_STATUS_NOT_READY, px4_log_sync(&log));
    TEST_ASSERT_EQUAL(ULS_STATUS_OK, px4_log_stop(&log));
    TEST_ASSERT_EQUAL_UINT32(0, storage.close_count);

    // Start + double start
    TEST_ASSERT_EQUAL(ULS_STATUS_OK, px4_log_start(&log));
    TEST_ASSERT_EQUAL(ULS_STATUS_BUSY, px4_log_start(&log));

    // Invalid event level leaves logger healthy
    const struct px4_log_event bad_ev = {
        .level = (enum px4_log_event_level)99,
        .message = "bad",
    };
    TEST_ASSERT_EQUAL(ULS_STATUS_INVALID_INPUT, px4_log_event(&log, 1000200, &bad_ev));

    // Buffer at least one full sector so the next sync triggers a storage write.
    uint64_t ts = 1000250;
    while (log.buf_used < PX4_LOG_SECTOR_SIZE) {
        TEST_ASSERT_EQUAL(ULS_STATUS_OK, px4_log_vehicle_acceleration(&log, ts++, &sample));
    }

    // Inject storage write failure on the next write call (triggered via sync).
    storage.write_error = ULS_STATUS_NO_SPACE;
    storage.fail_write_on_call = storage.write_count + 1;
    TEST_ASSERT_EQUAL(ULS_STATUS_NO_SPACE, px4_log_sync(&log));

    // Subsequent writes fail fast in FAULT state
    TEST_ASSERT_EQUAL(ULS_STATUS_ERROR, px4_log_vehicle_acceleration(&log, 1000300, &sample));
    TEST_ASSERT_EQUAL(ULS_STATUS_BUSY, px4_log_start(&log));

    // Stop from FAULT closes best-effort and resets cleanly to IDLE
    storage.fail_write_on_call = 0;
    TEST_ASSERT_EQUAL(ULS_STATUS_OK, px4_log_stop(&log));
    TEST_ASSERT_EQUAL_UINT32(1, storage.close_count);

    // Second session starts and logs cleanly after recovery
    TEST_ASSERT_EQUAL(ULS_STATUS_OK, px4_log_start(&log));
    TEST_ASSERT_EQUAL(ULS_STATUS_OK, px4_log_vehicle_acceleration(&log, 1000400, &sample));
    TEST_ASSERT_EQUAL(ULS_STATUS_OK, px4_log_stop(&log));
    TEST_ASSERT_EQUAL_UINT32(2, storage.open_count);
    TEST_ASSERT_EQUAL_UINT32(2, storage.close_count);

    struct parsed_ulog u;
    parse_ulog_stream(storage.bytes, storage.size, &u);
    TEST_ASSERT_EQUAL_UINT32(1, u.data_count);
}

void test_filename_format_and_parse(void)
{
    char buf[PX4_LOG_FILENAME_CAPACITY];
    uint32_t index = 0;

    TEST_ASSERT_TRUE(px4_log_format_filename(0, buf, sizeof(buf)));
    TEST_ASSERT_EQUAL_STRING("LOG00000.ULG", buf);
    TEST_ASSERT_TRUE(px4_log_parse_filename(buf, &index));
    TEST_ASSERT_EQUAL_UINT32(0, index);

    TEST_ASSERT_TRUE(px4_log_format_filename(42, buf, sizeof(buf)));
    TEST_ASSERT_EQUAL_STRING("LOG00042.ULG", buf);
    TEST_ASSERT_TRUE(px4_log_parse_filename(buf, &index));
    TEST_ASSERT_EQUAL_UINT32(42, index);

    TEST_ASSERT_TRUE(px4_log_format_filename(99999, buf, sizeof(buf)));
    TEST_ASSERT_EQUAL_STRING("LOG99999.ULG", buf);
    TEST_ASSERT_TRUE(px4_log_parse_filename(buf, &index));
    TEST_ASSERT_EQUAL_UINT32(99999, index);

    // Case-insensitive parsing
    TEST_ASSERT_TRUE(px4_log_parse_filename("log00123.ulg", &index));
    TEST_ASSERT_EQUAL_UINT32(123, index);

    // Invalid format arguments
    TEST_ASSERT_FALSE(px4_log_format_filename(100000, buf, sizeof(buf)));
    TEST_ASSERT_FALSE(px4_log_format_filename(0, buf, 12));

    // Invalid filenames
    TEST_ASSERT_FALSE(px4_log_parse_filename("", &index));
    TEST_ASSERT_FALSE(px4_log_parse_filename("LOG0001.ULG", &index));
    TEST_ASSERT_FALSE(px4_log_parse_filename("LOG000001.ULG", &index));
    TEST_ASSERT_FALSE(px4_log_parse_filename("LOG0000A.ULG", &index));
    TEST_ASSERT_FALSE(px4_log_parse_filename("FOO00000.ULG", &index));
    TEST_ASSERT_FALSE(px4_log_parse_filename("LOG00000.TXT", &index));
    TEST_ASSERT_FALSE(px4_log_parse_filename("LOG00000_ULG", &index));
}

int main(void)
{
    UNITY_BEGIN();

    RUN_TEST(test_preamble_records);
    RUN_TEST(test_all_topics_events_and_dropouts);
    RUN_TEST(test_4kb_buffer_flushing_and_sector_aligned_sync);
    RUN_TEST(test_periodic_sync);
    RUN_TEST(test_lifecycle_and_fault_recovery);
    RUN_TEST(test_filename_format_and_parse);

    return UNITY_END();
}
