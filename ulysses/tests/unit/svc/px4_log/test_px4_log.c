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

    enum uls_status write_error;
    uint32_t fail_write_on_call; // 1-based call index; 0 disables
};

static enum uls_status mock_open_next(void *ctx)
{
    struct mock_storage *m = ctx;
    m->open_count++;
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
    return ULS_STATUS_OK;
}

static enum uls_status mock_close(void *ctx)
{
    struct mock_storage *m = ctx;
    m->close_count++;
    return ULS_STATUS_OK;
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

struct parsed_ulog {
    uint32_t format_count;
    struct parsed_format formats[MAX_FORMATS];
    uint32_t sub_count;
    struct parsed_sub subs[MAX_SUBS];
    uint32_t data_count;
    struct parsed_data data[MAX_DATA_RECORDS];
    uint32_t sync_marker_count;
};

static uint32_t ulog_base_type_size(const char *type, uint32_t len)
{
    if ((len == 8 && memcmp(type, "uint64_t", 8) == 0) ||
        (len == 7 && memcmp(type, "int64_t", 7) == 0) ||
        (len == 6 && memcmp(type, "double", 6) == 0)) {
        return 8;
    }
    if ((len == 8 && memcmp(type, "uint32_t", 8) == 0) ||
        (len == 7 && memcmp(type, "int32_t", 7) == 0) ||
        (len == 5 && memcmp(type, "float", 5) == 0)) {
        return 4;
    }
    if ((len == 8 && memcmp(type, "uint16_t", 8) == 0) ||
        (len == 7 && memcmp(type, "int16_t", 7) == 0)) {
        return 2;
    }
    if ((len == 7 && memcmp(type, "uint8_t", 7) == 0) ||
        (len == 6 && memcmp(type, "int8_t", 6) == 0) ||
        (len == 4 && memcmp(type, "bool", 4) == 0) || (len == 4 && memcmp(type, "char", 4) == 0)) {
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

        uint32_t count = lbrack != NULL ? strtoul(lbrack + 1, NULL, 10) : 1;
        TEST_ASSERT_TRUE(count > 0);

        total_size += elem_size * count;
        p = semi + 1;
    }

    out->payload_size = total_size;
}

static void parse_ulog_stream(const uint8_t *buf, uint32_t size, struct parsed_ulog *out)
{
    memset(out, 0, sizeof(*out));
    TEST_ASSERT_TRUE(size >= 16);

    uint32_t pos = 16;
    while (pos < size) {
        TEST_ASSERT_TRUE(pos + 3 <= size);
        uint16_t msg_size = buffer_read_uint16_le(buf + pos);
        uint8_t msg_type = buf[pos + 2];
        pos += 3;
        TEST_ASSERT_TRUE(pos + msg_size <= size);
        const uint8_t *payload = buf + pos;

        if (msg_type == 'F') {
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
        } else if (msg_type == 'S') {
            static const uint8_t sync_magic[8] = {0x2F, 0x73, 0x13, 0x20, 0x25, 0x0C, 0xBB, 0x12};
            TEST_ASSERT_EQUAL_UINT16(sizeof(sync_magic), msg_size);
            TEST_ASSERT_EQUAL_UINT8_ARRAY(sync_magic, payload, sizeof(sync_magic));
            out->sync_marker_count++;
        } else if (msg_type != 'B' && msg_type != 'I' && msg_type != 'L' && msg_type != 'O') {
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

void test_topic_schemas_and_lazy_subscriptions(void)
{
    px4_log_t log;
    struct mock_storage storage;
    init_logger(&log, &storage, 5000);

    TEST_ASSERT_EQUAL(ULS_STATUS_OK, px4_log_start(&log));

    uint64_t ts = 1000100;
    TEST_ASSERT_EQUAL(ULS_STATUS_OK,
                      px4_log_sensor_combined(&log, ts++, &(struct px4_log_sensor_combined){0}));
    TEST_ASSERT_EQUAL(ULS_STATUS_OK,
                      px4_log_sensor_accel(&log, 0, ts++, &(struct px4_log_sensor_accel){0}));
    TEST_ASSERT_EQUAL(ULS_STATUS_OK,
                      px4_log_sensor_accel(&log, 5, ts++, &(struct px4_log_sensor_accel){0}));
    TEST_ASSERT_EQUAL(ULS_STATUS_OK,
                      px4_log_sensor_gyro(&log, 0, ts++, &(struct px4_log_sensor_gyro){0}));
    TEST_ASSERT_EQUAL(ULS_STATUS_OK,
                      px4_log_vehicle_air_data(&log, ts++, &(struct px4_log_vehicle_air_data){0}));
    TEST_ASSERT_EQUAL(ULS_STATUS_OK, px4_log_vehicle_magnetometer(
                                         &log, ts++, &(struct px4_log_vehicle_magnetometer){0}));
    TEST_ASSERT_EQUAL(ULS_STATUS_OK,
                      px4_log_distance_sensor(&log, ts++, &(struct px4_log_distance_sensor){0}));
    TEST_ASSERT_EQUAL(ULS_STATUS_OK,
                      px4_log_sensor_gps(&log, ts++, &(struct px4_log_sensor_gps){0}));
    TEST_ASSERT_EQUAL(ULS_STATUS_OK,
                      px4_log_vehicle_attitude(&log, ts++, &(struct px4_log_vehicle_attitude){0}));
    TEST_ASSERT_EQUAL(ULS_STATUS_OK,
                      px4_log_vehicle_attitude_setpoint(
                          &log, ts++, &(struct px4_log_vehicle_attitude_setpoint){0}));
    TEST_ASSERT_EQUAL(ULS_STATUS_OK,
                      px4_log_vehicle_angular_velocity(
                          &log, ts++, &(struct px4_log_vehicle_angular_velocity){0}));
    TEST_ASSERT_EQUAL(ULS_STATUS_OK, px4_log_vehicle_rates_setpoint(
                                         &log, ts++, &(struct px4_log_vehicle_rates_setpoint){0}));
    TEST_ASSERT_EQUAL(ULS_STATUS_OK, px4_log_vehicle_acceleration(
                                         &log, ts++, &(struct px4_log_vehicle_acceleration){0}));
    TEST_ASSERT_EQUAL(ULS_STATUS_OK, px4_log_vehicle_thrust_setpoint(
                                         &log, ts++, &(struct px4_log_vehicle_thrust_setpoint){0}));
    TEST_ASSERT_EQUAL(ULS_STATUS_OK, px4_log_vehicle_torque_setpoint(
                                         &log, ts++, &(struct px4_log_vehicle_torque_setpoint){0}));
    TEST_ASSERT_EQUAL(ULS_STATUS_OK, px4_log_vehicle_local_position(
                                         &log, ts++, &(struct px4_log_vehicle_local_position){0}));
    TEST_ASSERT_EQUAL(ULS_STATUS_OK,
                      px4_log_vehicle_local_position_setpoint(
                          &log, ts++, &(struct px4_log_vehicle_local_position_setpoint){0}));
    TEST_ASSERT_EQUAL(ULS_STATUS_OK, px4_log_trajectory_setpoint(
                                         &log, ts++, &(struct px4_log_trajectory_setpoint){0}));
    TEST_ASSERT_EQUAL(ULS_STATUS_OK, px4_log_vehicle_global_position(
                                         &log, ts++, &(struct px4_log_vehicle_global_position){0}));
    TEST_ASSERT_EQUAL(ULS_STATUS_OK, px4_log_estimator_sensor_bias(
                                         &log, ts++, &(struct px4_log_estimator_sensor_bias){0}));
    TEST_ASSERT_EQUAL(ULS_STATUS_OK,
                      px4_log_actuator_outputs(&log, ts++, &(struct px4_log_actuator_outputs){0}));
    TEST_ASSERT_EQUAL(ULS_STATUS_OK,
                      px4_log_actuator_motors(&log, ts++, &(struct px4_log_actuator_motors){0}));
    TEST_ASSERT_EQUAL(ULS_STATUS_OK,
                      px4_log_actuator_servos(&log, ts++, &(struct px4_log_actuator_servos){0}));
    TEST_ASSERT_EQUAL(ULS_STATUS_OK,
                      px4_log_esc_status(&log, ts++, &(struct px4_log_esc_status){0}));
    TEST_ASSERT_EQUAL(ULS_STATUS_OK,
                      px4_log_battery_status(&log, ts++, &(struct px4_log_battery_status){0}));
    TEST_ASSERT_EQUAL(ULS_STATUS_OK,
                      px4_log_vehicle_status(&log, ts++, &(struct px4_log_vehicle_status){0}));
    // Repeat write on an already-subscribed topic must reuse its msg_id without a duplicate 'A'.
    TEST_ASSERT_EQUAL(ULS_STATUS_OK,
                      px4_log_vehicle_status(&log, ts++, &(struct px4_log_vehicle_status){0}));

    TEST_ASSERT_EQUAL(ULS_STATUS_OK, px4_log_stop(&log));

    struct parsed_ulog u;
    parse_ulog_stream(storage.bytes, storage.size, &u);

    TEST_ASSERT_EQUAL_UINT32(26, u.format_count);
    TEST_ASSERT_EQUAL_UINT32(26, u.sub_count);
    TEST_ASSERT_EQUAL_UINT32(27, u.data_count);

    for (uint16_t i = 0; i < u.sub_count; i++) {
        TEST_ASSERT_EQUAL_UINT16(i, u.subs[i].msg_id);
    }
    TEST_ASSERT_EQUAL_STRING("sensor_accel", u.subs[2].name);
    TEST_ASSERT_EQUAL_UINT8(5, u.subs[2].multi_id);
    TEST_ASSERT_EQUAL_UINT16(u.data[25].msg_id, u.data[26].msg_id);

    // Every topic's serialized payload size must match its parsed 'F' schema (including nested).
    for (uint32_t i = 0; i < u.data_count; i++) {
        uint16_t id = u.data[i].msg_id;
        TEST_ASSERT_TRUE(id < u.sub_count);
        TEST_ASSERT_EQUAL_UINT32(find_format_size(&u, u.subs[id].name), u.data[i].length);
    }
}

void test_buffer_flushing_and_sector_sync(void)
{
    px4_log_t log;
    struct mock_storage storage;
    init_logger(&log, &storage, 60000);

    TEST_ASSERT_EQUAL(ULS_STATUS_OK, px4_log_start(&log));

    const struct px4_log_actuator_outputs sample = {0};
    for (uint32_t i = 0; i < 90; i++) {
        TEST_ASSERT_EQUAL(ULS_STATUS_OK,
                          px4_log_actuator_outputs(&log, 2000000 + i * 100, &sample));
    }

    uint32_t sample_count = 90;
    uint32_t sync_overhead = log.bytes_since_sync_marker > 0 ? 11 : 0;
    while (log.buf_used + sync_overhead < PX4_LOG_SECTOR_SIZE ||
           ((log.buf_used + sync_overhead) % PX4_LOG_SECTOR_SIZE) == 0 ||
           log.buf_used + sync_overhead >= PX4_LOG_BUFFER_SIZE) {
        TEST_ASSERT_EQUAL(ULS_STATUS_OK,
                          px4_log_actuator_outputs(&log, 2000000 + sample_count * 100, &sample));
        sample_count++;
        sync_overhead = log.bytes_since_sync_marker > 0 ? 11 : 0;
    }
    uint32_t expected_remainder = (log.buf_used + sync_overhead) % PX4_LOG_SECTOR_SIZE;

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

    for (uint32_t i = sample_count; i < 120; i++) {
        TEST_ASSERT_EQUAL(ULS_STATUS_OK,
                          px4_log_actuator_outputs(&log, 2000000 + i * 100, &sample));
    }

    TEST_ASSERT_EQUAL(ULS_STATUS_OK, px4_log_stop(&log));

    struct parsed_ulog u;
    parse_ulog_stream(storage.bytes, storage.size, &u);
    TEST_ASSERT_EQUAL_UINT32(2, u.sync_marker_count);
    TEST_ASSERT_EQUAL_UINT32(120, u.data_count);
    for (uint32_t i = 0; i < 120; i++) {
        TEST_ASSERT_TRUE(buffer_read_uint64_le(u.data[i].payload) == (2000000 + i * 100));
    }
}

void test_periodic_sync(void)
{
    px4_log_t log;
    struct mock_storage storage;
    init_logger(&log, &storage, 500);

    TEST_ASSERT_EQUAL(ULS_STATUS_OK, px4_log_start(&log));

    const struct px4_log_vehicle_acceleration sample = {0};

    fake_now_us = 1400000;
    TEST_ASSERT_EQUAL(ULS_STATUS_OK, px4_log_vehicle_acceleration(&log, fake_now_us, &sample));
    TEST_ASSERT_EQUAL_UINT32(0, storage.sync_count);

    fake_now_us = 1500000;
    TEST_ASSERT_EQUAL(ULS_STATUS_OK, px4_log_vehicle_acceleration(&log, fake_now_us, &sample));
    TEST_ASSERT_EQUAL_UINT32(1, storage.sync_count);

    fake_now_us = 1700000;
    TEST_ASSERT_EQUAL(ULS_STATUS_OK, px4_log_vehicle_acceleration(&log, fake_now_us, &sample));
    TEST_ASSERT_EQUAL_UINT32(1, storage.sync_count);

    TEST_ASSERT_EQUAL(ULS_STATUS_OK, px4_log_stop(&log));

    struct parsed_ulog u;
    parse_ulog_stream(storage.bytes, storage.size, &u);
    TEST_ASSERT_EQUAL_UINT32(1, u.sync_marker_count);
}

void test_fault_latch_and_recovery(void)
{
    px4_log_t log;
    struct mock_storage storage;
    init_logger(&log, &storage, 1000);

    const struct px4_log_vehicle_acceleration sample = {0};
    TEST_ASSERT_EQUAL(ULS_STATUS_NOT_READY, px4_log_vehicle_acceleration(&log, 1000100, &sample));
    TEST_ASSERT_EQUAL(ULS_STATUS_OK, px4_log_stop(&log));

    TEST_ASSERT_EQUAL(ULS_STATUS_OK, px4_log_start(&log));
    TEST_ASSERT_EQUAL(ULS_STATUS_BUSY, px4_log_start(&log));

    uint64_t ts = 1000250;
    while (log.buf_used < PX4_LOG_SECTOR_SIZE) {
        TEST_ASSERT_EQUAL(ULS_STATUS_OK, px4_log_vehicle_acceleration(&log, ts++, &sample));
    }

    storage.write_error = ULS_STATUS_NO_SPACE;
    storage.fail_write_on_call = storage.write_count + 1;
    TEST_ASSERT_EQUAL(ULS_STATUS_NO_SPACE, px4_log_sync(&log));

    TEST_ASSERT_EQUAL(ULS_STATUS_ERROR, px4_log_vehicle_acceleration(&log, ts++, &sample));
    TEST_ASSERT_EQUAL(ULS_STATUS_BUSY, px4_log_start(&log));

    storage.fail_write_on_call = 0;
    TEST_ASSERT_EQUAL(ULS_STATUS_OK, px4_log_stop(&log));

    TEST_ASSERT_EQUAL(ULS_STATUS_OK, px4_log_start(&log));
    TEST_ASSERT_EQUAL(ULS_STATUS_OK, px4_log_vehicle_acceleration(&log, ts++, &sample));
    TEST_ASSERT_EQUAL(ULS_STATUS_OK, px4_log_stop(&log));
    TEST_ASSERT_EQUAL_UINT32(2, storage.open_count);
    TEST_ASSERT_EQUAL_UINT32(2, storage.close_count);

    struct parsed_ulog u;
    parse_ulog_stream(storage.bytes, storage.size, &u);
    TEST_ASSERT_EQUAL_UINT32(1, u.data_count);
}

int main(void)
{
    UNITY_BEGIN();

    RUN_TEST(test_topic_schemas_and_lazy_subscriptions);
    RUN_TEST(test_buffer_flushing_and_sector_sync);
    RUN_TEST(test_periodic_sync);
    RUN_TEST(test_fault_latch_and_recovery);

    return UNITY_END();
}
