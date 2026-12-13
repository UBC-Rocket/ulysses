#include "unity.h"

#include <ctype.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "ulysses/lib/buffer.h"
#include "ulysses/lib/math.h"
#include "ulysses/lib/timestamp.h"
#include "ulysses/svc/px4_log.h"

#include "px4_log/px4_log.h"

#define MOCK_STORAGE_CAPACITY (65536)
#define MAX_WRITE_CALLS (256)
#define MAX_FORMATS (32)
#define MAX_SUBSCRIPTIONS (64)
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
    uint8_t bytes[MOCK_STORAGE_CAPACITY];
    uint32_t size;
    uint32_t open_count;
    uint32_t write_count;
    uint32_t sync_count;
    uint32_t close_count;
    struct mock_write_call writes[MAX_WRITE_CALLS];

    enum uls_status open_error;
    enum uls_status write_error;
    enum uls_status sync_error;
    enum uls_status close_error;
    uint32_t fail_write_on_call; // 1-based call index; 0 disables
};

static enum uls_status mock_open_next(void *context)
{
    struct mock_storage *storage = context;
    storage->open_count++;
    if (storage->open_error != ULS_STATUS_OK) {
        return storage->open_error;
    }
    storage->size = 0;
    storage->write_count = 0;
    storage->sync_count = 0;
    return ULS_STATUS_OK;
}

static enum uls_status mock_write(void *context, const uint8_t *data, uint32_t length)
{
    struct mock_storage *storage = context;
    storage->write_count++;
    if (storage->write_count <= MAX_WRITE_CALLS) {
        storage->writes[storage->write_count - 1].length = length;
        storage->writes[storage->write_count - 1].aligned_4 = (((uintptr_t)data) % 4) == 0;
    }

    if (storage->fail_write_on_call != 0 && storage->write_count == storage->fail_write_on_call) {
        return storage->write_error;
    }

    if (storage->size + length > MOCK_STORAGE_CAPACITY) {
        return ULS_STATUS_NO_SPACE;
    }

    memcpy(storage->bytes + storage->size, data, length);
    storage->size += length;
    return ULS_STATUS_OK;
}

static enum uls_status mock_sync(void *context)
{
    struct mock_storage *storage = context;
    storage->sync_count++;
    return storage->sync_error;
}

static enum uls_status mock_close(void *context)
{
    struct mock_storage *storage = context;
    storage->close_count++;
    return storage->close_error;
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
    struct px4_log_config config = {
        .hardware_version = "TVR_FC_2026-27",
        .sync_interval_ms = sync_interval_ms,
    };
    px4_log_core_init(log, &config, &mock_ops, storage);
}

struct parsed_format {
    char name[64];
    uint32_t payload_size;
};

struct parsed_subscription {
    uint16_t message_id;
    uint8_t multi_id;
    char name[64];
};

struct parsed_data {
    uint16_t message_id;
    const uint8_t *payload;
    uint32_t length;
};

struct parsed_ulog {
    uint64_t start_timestamp_us;
    uint32_t flag_bits_count;
    uint32_t info_count;
    uint32_t format_count;
    struct parsed_format formats[MAX_FORMATS];
    uint32_t subscription_count;
    struct parsed_subscription subscriptions[MAX_SUBSCRIPTIONS];
    uint32_t data_count;
    struct parsed_data data[MAX_DATA_RECORDS];
    uint32_t event_count;
    uint32_t dropout_count;
    uint32_t sync_marker_count;
};

static uint32_t ulog_base_type_size(const char *type, uint32_t length)
{
    static const struct {
        const char *name;
        uint32_t size;
    } base_types[] = {
        {"uint64_t", 8}, {"int64_t", 8}, {"double", 8},   {"uint32_t", 4},
        {"int32_t", 4},  {"float", 4},   {"uint16_t", 2}, {"int16_t", 2},
        {"uint8_t", 1},  {"int8_t", 1},  {"bool", 1},     {"char", 1},
    };

    uint32_t size = 0;
    for (uint32_t i = 0; i < ARRAY_LEN(base_types); i++) {
        if (strlen(base_types[i].name) == length && memcmp(base_types[i].name, type, length) == 0) {
            size = base_types[i].size;
            break;
        }
    }
    return size;
}

static uint32_t resolve_type_size(const struct parsed_ulog *parsed, const char *type,
                                  uint32_t length)
{
    uint32_t base = ulog_base_type_size(type, length);
    if (base > 0) {
        return base;
    }

    for (uint32_t i = 0; i < parsed->format_count; i++) {
        if (strlen(parsed->formats[i].name) == length &&
            memcmp(parsed->formats[i].name, type, length) == 0) {
            return parsed->formats[i].payload_size;
        }
    }
    return 0;
}

static void parse_format_record(const struct parsed_ulog *parsed, const uint8_t *payload,
                                uint32_t length, struct parsed_format *out)
{
    const char *p = (const char *)payload;
    const char *end = p + length;

    const char *colon = memchr(p, ':', end - p);
    TEST_ASSERT_NOT_NULL(colon);
    uint32_t name_length = colon - p;
    TEST_ASSERT_TRUE(name_length < sizeof(out->name));
    memcpy(out->name, p, name_length);
    out->name[name_length] = '\0';

    p = colon + 1;
    uint32_t total_size = 0;
    while (p < end) {
        const char *semicolon = memchr(p, ';', end - p);
        TEST_ASSERT_NOT_NULL(semicolon);
        const char *space = memchr(p, ' ', semicolon - p);
        TEST_ASSERT_NOT_NULL(space);

        const char *left_bracket = memchr(p, '[', space - p);
        uint32_t base_length =
            left_bracket != NULL ? (uint32_t)(left_bracket - p) : (uint32_t)(space - p);
        uint32_t element_size = resolve_type_size(parsed, p, base_length);
        TEST_ASSERT_TRUE(element_size > 0);

        uint32_t count = 1;
        if (left_bracket != NULL) {
            TEST_ASSERT_TRUE(left_bracket + 2 < space && space[-1] == ']');
            count = 0;
            for (const char *c = left_bracket + 1; c < space - 1; c++) {
                TEST_ASSERT_TRUE(isdigit((unsigned char)*c));
                count = count * 10 + (uint32_t)(*c - '0');
            }
        }
        TEST_ASSERT_TRUE(count > 0);

        total_size += element_size * count;
        p = semicolon + 1;
    }

    out->payload_size = total_size;
}

static void parse_subscription_record(const uint8_t *payload, uint16_t length,
                                      struct parsed_ulog *out)
{
    TEST_ASSERT_TRUE(length > 3);
    TEST_ASSERT_TRUE(out->subscription_count < MAX_SUBSCRIPTIONS);

    struct parsed_subscription *subscription = &out->subscriptions[out->subscription_count++];
    subscription->multi_id = payload[0];
    subscription->message_id = buffer_read_uint16_le(payload + 1);

    uint32_t name_length = length - 3;
    TEST_ASSERT_TRUE(name_length < sizeof(subscription->name));
    memcpy(subscription->name, payload + 3, name_length);
    subscription->name[name_length] = '\0';
}

static void parse_ulog_stream(const uint8_t *buffer, uint32_t size, struct parsed_ulog *out)
{
    static const uint8_t header_magic[8] = {'U', 'L', 'o', 'g', 0x01, 0x12, 0x35, 0x01};
    static const uint8_t sync_magic[8] = {0x2F, 0x73, 0x13, 0x20, 0x25, 0x0C, 0xBB, 0x12};

    memset(out, 0, sizeof(*out));
    TEST_ASSERT_TRUE(size >= 16);
    TEST_ASSERT_EQUAL_UINT8_ARRAY(header_magic, buffer, sizeof(header_magic));
    out->start_timestamp_us = buffer_read_uint64_le(buffer + 8);

    uint32_t position = 16;
    while (position < size) {
        TEST_ASSERT_TRUE(position + 3 <= size);
        uint16_t message_size = buffer_read_uint16_le(buffer + position);
        uint8_t message_type = buffer[position + 2];
        position += 3;
        TEST_ASSERT_TRUE(position + message_size <= size);
        const uint8_t *payload = buffer + position;

        switch (message_type) {
        case 'B':
            TEST_ASSERT_EQUAL_UINT16(40, message_size);
            out->flag_bits_count++;
            break;
        case 'I':
            TEST_ASSERT_TRUE(message_size >= 1);
            out->info_count++;
            break;
        case 'F':
            TEST_ASSERT_TRUE(out->format_count < MAX_FORMATS);
            parse_format_record(out, payload, message_size, &out->formats[out->format_count]);
            out->format_count++;
            break;
        case 'A':
            parse_subscription_record(payload, message_size, out);
            break;
        case 'D':
            TEST_ASSERT_TRUE(message_size >= 2);
            TEST_ASSERT_TRUE(out->data_count < MAX_DATA_RECORDS);
            {
                struct parsed_data *record = &out->data[out->data_count++];
                record->message_id = buffer_read_uint16_le(payload);
                record->payload = payload + 2;
                record->length = message_size - 2;
            }
            break;
        case 'L':
            TEST_ASSERT_TRUE(message_size >= 9);
            out->event_count++;
            break;
        case 'O':
            TEST_ASSERT_EQUAL_UINT16(2, message_size);
            out->dropout_count++;
            break;
        case 'S':
            TEST_ASSERT_EQUAL_UINT16(sizeof(sync_magic), message_size);
            TEST_ASSERT_EQUAL_UINT8_ARRAY(sync_magic, payload, sizeof(sync_magic));
            out->sync_marker_count++;
            break;
        default:
            TEST_FAIL_MESSAGE("unexpected ULog record type");
            break;
        }

        position += message_size;
    }
    TEST_ASSERT_EQUAL_UINT32(size, position);
}

static uint32_t find_format_size(const struct parsed_ulog *parsed, const char *name)
{
    for (uint32_t i = 0; i < parsed->format_count; i++) {
        if (strcmp(parsed->formats[i].name, name) == 0) {
            return parsed->formats[i].payload_size;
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

    uint64_t timestamp_us = 1000100;
    TEST_ASSERT_EQUAL(ULS_STATUS_OK, px4_log_sensor_combined(&log, timestamp_us++,
                                                             &(struct px4_log_sensor_combined){0}));
    TEST_ASSERT_EQUAL(ULS_STATUS_OK, px4_log_sensor_accel(&log, 0, timestamp_us++,
                                                          &(struct px4_log_sensor_accel){0}));
    TEST_ASSERT_EQUAL(ULS_STATUS_OK, px4_log_sensor_accel(&log, 5, timestamp_us++,
                                                          &(struct px4_log_sensor_accel){0}));
    TEST_ASSERT_EQUAL(ULS_STATUS_OK, px4_log_sensor_gyro(&log, 0, timestamp_us++,
                                                         &(struct px4_log_sensor_gyro){0}));
    TEST_ASSERT_EQUAL(
        ULS_STATUS_OK,
        px4_log_vehicle_air_data(&log, timestamp_us++, &(struct px4_log_vehicle_air_data){0}));
    TEST_ASSERT_EQUAL(ULS_STATUS_OK,
                      px4_log_vehicle_magnetometer(&log, timestamp_us++,
                                                   &(struct px4_log_vehicle_magnetometer){0}));
    TEST_ASSERT_EQUAL(ULS_STATUS_OK, px4_log_distance_sensor(&log, timestamp_us++,
                                                             &(struct px4_log_distance_sensor){0}));
    TEST_ASSERT_EQUAL(ULS_STATUS_OK,
                      px4_log_sensor_gps(&log, timestamp_us++, &(struct px4_log_sensor_gps){0}));
    TEST_ASSERT_EQUAL(
        ULS_STATUS_OK,
        px4_log_vehicle_attitude(&log, timestamp_us++, &(struct px4_log_vehicle_attitude){0}));
    TEST_ASSERT_EQUAL(ULS_STATUS_OK,
                      px4_log_vehicle_attitude_setpoint(
                          &log, timestamp_us++, &(struct px4_log_vehicle_attitude_setpoint){0}));
    TEST_ASSERT_EQUAL(ULS_STATUS_OK,
                      px4_log_vehicle_angular_velocity(
                          &log, timestamp_us++, &(struct px4_log_vehicle_angular_velocity){0}));
    TEST_ASSERT_EQUAL(ULS_STATUS_OK,
                      px4_log_vehicle_rates_setpoint(&log, timestamp_us++,
                                                     &(struct px4_log_vehicle_rates_setpoint){0}));
    TEST_ASSERT_EQUAL(ULS_STATUS_OK,
                      px4_log_vehicle_acceleration(&log, timestamp_us++,
                                                   &(struct px4_log_vehicle_acceleration){0}));
    TEST_ASSERT_EQUAL(ULS_STATUS_OK,
                      px4_log_vehicle_thrust_setpoint(
                          &log, timestamp_us++, &(struct px4_log_vehicle_thrust_setpoint){0}));
    TEST_ASSERT_EQUAL(ULS_STATUS_OK,
                      px4_log_vehicle_torque_setpoint(
                          &log, timestamp_us++, &(struct px4_log_vehicle_torque_setpoint){0}));
    TEST_ASSERT_EQUAL(ULS_STATUS_OK,
                      px4_log_vehicle_local_position(&log, timestamp_us++,
                                                     &(struct px4_log_vehicle_local_position){0}));
    TEST_ASSERT_EQUAL(ULS_STATUS_OK, px4_log_vehicle_local_position_setpoint(
                                         &log, timestamp_us++,
                                         &(struct px4_log_vehicle_local_position_setpoint){0}));
    TEST_ASSERT_EQUAL(ULS_STATUS_OK,
                      px4_log_trajectory_setpoint(&log, timestamp_us++,
                                                  &(struct px4_log_trajectory_setpoint){0}));
    TEST_ASSERT_EQUAL(ULS_STATUS_OK,
                      px4_log_vehicle_global_position(
                          &log, timestamp_us++, &(struct px4_log_vehicle_global_position){0}));
    TEST_ASSERT_EQUAL(ULS_STATUS_OK,
                      px4_log_estimator_sensor_bias(&log, timestamp_us++,
                                                    &(struct px4_log_estimator_sensor_bias){0}));
    TEST_ASSERT_EQUAL(
        ULS_STATUS_OK,
        px4_log_actuator_outputs(&log, timestamp_us++, &(struct px4_log_actuator_outputs){0}));
    TEST_ASSERT_EQUAL(ULS_STATUS_OK, px4_log_actuator_motors(&log, timestamp_us++,
                                                             &(struct px4_log_actuator_motors){0}));
    TEST_ASSERT_EQUAL(ULS_STATUS_OK, px4_log_actuator_servos(&log, timestamp_us++,
                                                             &(struct px4_log_actuator_servos){0}));
    TEST_ASSERT_EQUAL(ULS_STATUS_OK,
                      px4_log_esc_status(&log, timestamp_us++, &(struct px4_log_esc_status){0}));
    TEST_ASSERT_EQUAL(ULS_STATUS_OK, px4_log_battery_status(&log, timestamp_us++,
                                                            &(struct px4_log_battery_status){0}));
    TEST_ASSERT_EQUAL(ULS_STATUS_OK, px4_log_vehicle_status(&log, timestamp_us++,
                                                            &(struct px4_log_vehicle_status){0}));
    // Repeat write on an already-subscribed topic must reuse its message ID without a duplicate 'A'.
    TEST_ASSERT_EQUAL(ULS_STATUS_OK, px4_log_vehicle_status(&log, timestamp_us++,
                                                            &(struct px4_log_vehicle_status){0}));

    TEST_ASSERT_EQUAL(ULS_STATUS_OK, px4_log_stop(&log));

    struct parsed_ulog parsed;
    parse_ulog_stream(storage.bytes, storage.size, &parsed);

    TEST_ASSERT_TRUE(parsed.start_timestamp_us == 1000000);
    TEST_ASSERT_EQUAL_UINT32(1, parsed.flag_bits_count);
    TEST_ASSERT_EQUAL_UINT32(3, parsed.info_count);
    TEST_ASSERT_EQUAL_UINT32(26, parsed.format_count);
    TEST_ASSERT_EQUAL_UINT32(26, parsed.subscription_count);
    TEST_ASSERT_EQUAL_UINT32(27, parsed.data_count);

    for (uint16_t i = 0; i < parsed.subscription_count; i++) {
        TEST_ASSERT_EQUAL_UINT16(i, parsed.subscriptions[i].message_id);
    }
    TEST_ASSERT_EQUAL_STRING("sensor_accel", parsed.subscriptions[2].name);
    TEST_ASSERT_EQUAL_UINT8(5, parsed.subscriptions[2].multi_id);
    TEST_ASSERT_EQUAL_UINT16(parsed.data[25].message_id, parsed.data[26].message_id);

    // Every topic's serialized payload size must match its parsed 'F' schema (including nested).
    for (uint32_t i = 0; i < parsed.data_count; i++) {
        uint16_t id = parsed.data[i].message_id;
        TEST_ASSERT_TRUE(id < parsed.subscription_count);
        TEST_ASSERT_EQUAL_UINT32(find_format_size(&parsed, parsed.subscriptions[id].name),
                                 parsed.data[i].length);
    }
}

void test_buffer_flushing_and_sector_sync(void)
{
    const uint32_t sync_interval_ms = 60000;
    px4_log_t log;
    struct mock_storage storage;
    init_logger(&log, &storage, sync_interval_ms);

    TEST_ASSERT_EQUAL(ULS_STATUS_OK, px4_log_start(&log));

    const struct px4_log_actuator_outputs sample = {0};
    for (uint32_t i = 0; i < 90; i++) {
        TEST_ASSERT_EQUAL(ULS_STATUS_OK,
                          px4_log_actuator_outputs(&log, 2000000 + i * 100, &sample));
    }

    // Leave a partial sector after the dropout record triggers periodic sync.
    const uint32_t dropout_record_size = 5;
    const uint32_t sync_record_size = 11;
    uint32_t sample_count = 90;
    while (log.buffer_used < PX4_LOG_SECTOR_SIZE ||
           log.buffer_used + dropout_record_size >= PX4_LOG_BUFFER_SIZE ||
           (log.buffer_used + dropout_record_size) % PX4_LOG_SECTOR_SIZE == 0) {
        TEST_ASSERT_EQUAL(ULS_STATUS_OK,
                          px4_log_actuator_outputs(&log, 2000000 + sample_count * 100, &sample));
        sample_count++;
    }
    uint32_t expected_remainder =
        (log.buffer_used + dropout_record_size) % PX4_LOG_SECTOR_SIZE + sync_record_size;

    uint32_t writes_before_sync = storage.write_count;
    TEST_ASSERT_TRUE(writes_before_sync >= 2);
    for (uint32_t i = 0; i < writes_before_sync; i++) {
        TEST_ASSERT_EQUAL_UINT32(PX4_LOG_BUFFER_SIZE, storage.writes[i].length);
        TEST_ASSERT_TRUE(storage.writes[i].aligned_4);
    }

    fake_now_us += (uint64_t)sync_interval_ms * 1000;
    TEST_ASSERT_EQUAL(ULS_STATUS_OK, px4_log_dropout(&log, 1));
    TEST_ASSERT_EQUAL_UINT32(expected_remainder, log.buffer_used);
    TEST_ASSERT_EQUAL_UINT32(1, storage.sync_count);
    TEST_ASSERT_EQUAL_UINT32(writes_before_sync + 1, storage.write_count);
    TEST_ASSERT_EQUAL_UINT32(0, storage.writes[writes_before_sync].length % PX4_LOG_SECTOR_SIZE);
    TEST_ASSERT_TRUE(storage.writes[writes_before_sync].aligned_4);

    for (uint32_t i = sample_count; i < 120; i++) {
        TEST_ASSERT_EQUAL(ULS_STATUS_OK,
                          px4_log_actuator_outputs(&log, 2000000 + i * 100, &sample));
    }

    TEST_ASSERT_EQUAL(ULS_STATUS_OK, px4_log_stop(&log));

    struct parsed_ulog parsed;
    parse_ulog_stream(storage.bytes, storage.size, &parsed);
    TEST_ASSERT_EQUAL_UINT32(1, parsed.dropout_count);
    TEST_ASSERT_EQUAL_UINT32(1, parsed.sync_marker_count);
    TEST_ASSERT_EQUAL_UINT32(120, parsed.data_count);
    for (uint32_t i = 0; i < 120; i++) {
        TEST_ASSERT_TRUE(buffer_read_uint64_le(parsed.data[i].payload) == (2000000 + i * 100));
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
    do {
        TEST_ASSERT_EQUAL(ULS_STATUS_OK, px4_log_vehicle_acceleration(&log, fake_now_us, &sample));
    } while (log.buffer_used % PX4_LOG_SECTOR_SIZE > PX4_LOG_SECTOR_SIZE / 2);
    TEST_ASSERT_EQUAL_UINT32(0, storage.sync_count);

    fake_now_us = 1500000;
    TEST_ASSERT_EQUAL(ULS_STATUS_OK, px4_log_vehicle_acceleration(&log, fake_now_us, &sample));
    TEST_ASSERT_EQUAL_UINT32(1, storage.sync_count);

    fake_now_us = 1700000;
    TEST_ASSERT_EQUAL(ULS_STATUS_OK, px4_log_vehicle_acceleration(&log, fake_now_us, &sample));
    TEST_ASSERT_EQUAL_UINT32(1, storage.sync_count);

    // Next periodic sync with less than one sector buffered must sync without calling write().
    uint32_t writes_before_no_flush_sync = storage.write_count;
    fake_now_us = 2000000;
    TEST_ASSERT_EQUAL(ULS_STATUS_OK, px4_log_vehicle_acceleration(&log, fake_now_us, &sample));
    TEST_ASSERT_EQUAL_UINT32(2, storage.sync_count);
    TEST_ASSERT_EQUAL_UINT32(writes_before_no_flush_sync, storage.write_count);

    TEST_ASSERT_EQUAL(ULS_STATUS_OK, px4_log_stop(&log));

    struct parsed_ulog parsed;
    parse_ulog_stream(storage.bytes, storage.size, &parsed);
    TEST_ASSERT_EQUAL_UINT32(2, parsed.sync_marker_count);
}

void test_fault_latch_and_recovery(void)
{
    const uint32_t sync_interval_ms = 1000;
    px4_log_t log;
    struct mock_storage storage;
    init_logger(&log, &storage, sync_interval_ms);

    const struct px4_log_vehicle_acceleration sample = {0};
    TEST_ASSERT_EQUAL(ULS_STATUS_NOT_READY, px4_log_vehicle_acceleration(&log, 1000100, &sample));
    TEST_ASSERT_EQUAL(ULS_STATUS_OK, px4_log_stop(&log));

    TEST_ASSERT_EQUAL(ULS_STATUS_OK, px4_log_start(&log));
    TEST_ASSERT_EQUAL(ULS_STATUS_BUSY, px4_log_start(&log));

    const uint32_t dropout_record_size = 5;
    uint64_t timestamp_us = 1000250;
    while (log.buffer_used < PX4_LOG_SECTOR_SIZE ||
           log.buffer_used + dropout_record_size >= PX4_LOG_BUFFER_SIZE) {
        TEST_ASSERT_EQUAL(ULS_STATUS_OK,
                          px4_log_vehicle_acceleration(&log, timestamp_us++, &sample));
    }

    storage.write_error = ULS_STATUS_NO_SPACE;
    storage.fail_write_on_call = storage.write_count + 1;
    fake_now_us += (uint64_t)sync_interval_ms * 1000;
    TEST_ASSERT_EQUAL(ULS_STATUS_NO_SPACE, px4_log_dropout(&log, 1));
    TEST_ASSERT_TRUE(storage.writes[storage.write_count - 1].length < PX4_LOG_BUFFER_SIZE);

    TEST_ASSERT_EQUAL(ULS_STATUS_ERROR,
                      px4_log_vehicle_acceleration(&log, timestamp_us++, &sample));
    TEST_ASSERT_EQUAL(ULS_STATUS_BUSY, px4_log_start(&log));

    storage.fail_write_on_call = 0;
    uint32_t writes_before_stop = storage.write_count;
    TEST_ASSERT_EQUAL(ULS_STATUS_OK, px4_log_stop(&log));
    TEST_ASSERT_EQUAL_UINT32(writes_before_stop, storage.write_count);

    TEST_ASSERT_EQUAL(ULS_STATUS_OK, px4_log_start(&log));
    TEST_ASSERT_EQUAL(ULS_STATUS_OK, px4_log_vehicle_acceleration(&log, fake_now_us, &sample));
    TEST_ASSERT_EQUAL(ULS_STATUS_OK, px4_log_stop(&log));
    TEST_ASSERT_EQUAL_UINT32(2, storage.open_count);
    TEST_ASSERT_EQUAL_UINT32(2, storage.close_count);

    struct parsed_ulog parsed;
    parse_ulog_stream(storage.bytes, storage.size, &parsed);
    TEST_ASSERT_EQUAL_UINT32(1, parsed.data_count);
}

void test_events_and_subscription_limit(void)
{
    px4_log_t log;
    struct mock_storage storage;
    init_logger(&log, &storage, 60000);

    TEST_ASSERT_EQUAL(ULS_STATUS_OK, px4_log_start(&log));

    TEST_ASSERT_EQUAL(ULS_STATUS_OK, px4_log_event(&log, 1000100, ULOG_LOG_LEVEL_INFO, "armed"));
    TEST_ASSERT_EQUAL(ULS_STATUS_INVALID_INPUT,
                      px4_log_event(&log, 1000200, (enum ulog_log_level)'9', "bad level"));

    const struct px4_log_sensor_accel sample = {0};
    for (uint8_t i = 0; i < PX4_LOG_MAX_SUBSCRIPTIONS; i++) {
        TEST_ASSERT_EQUAL(ULS_STATUS_OK, px4_log_sensor_accel(&log, i, 1001000 + i, &sample));
    }

    // Exceeding the subscription table must fail without faulting active subscriptions.
    TEST_ASSERT_EQUAL(ULS_STATUS_NO_SPACE,
                      px4_log_sensor_accel(&log, PX4_LOG_MAX_SUBSCRIPTIONS, 1002000, &sample));
    TEST_ASSERT_EQUAL(ULS_STATUS_OK, px4_log_sensor_accel(&log, 0, 1002001, &sample));

    TEST_ASSERT_EQUAL(ULS_STATUS_OK, px4_log_stop(&log));

    struct parsed_ulog parsed;
    parse_ulog_stream(storage.bytes, storage.size, &parsed);
    TEST_ASSERT_EQUAL_UINT32(1, parsed.event_count);
    TEST_ASSERT_EQUAL_UINT32(PX4_LOG_MAX_SUBSCRIPTIONS, parsed.subscription_count);
    TEST_ASSERT_EQUAL_UINT32(PX4_LOG_MAX_SUBSCRIPTIONS + 1, parsed.data_count);
}

void test_start_sync_and_stop_errors(void)
{
    px4_log_t log;
    struct mock_storage storage;
    init_logger(&log, &storage, 500);

    // open_next failure stays IDLE without calling close.
    storage.open_error = ULS_STATUS_NOT_READY;
    TEST_ASSERT_EQUAL(ULS_STATUS_NOT_READY, px4_log_start(&log));
    TEST_ASSERT_EQUAL_UINT32(0, storage.close_count);
    TEST_ASSERT_EQUAL(PX4_LOG_STATE_IDLE, log.state);
    TEST_ASSERT_EQUAL(ULS_STATUS_NOT_READY, px4_log_dropout(&log, 1));

    // Preamble write failure closes the opened file and resets to IDLE.
    char long_hw[PX4_LOG_BUFFER_SIZE];
    memset(long_hw, 'A', sizeof(long_hw) - 1);
    long_hw[sizeof(long_hw) - 1] = '\0';
    struct px4_log_config long_config = {.hardware_version = long_hw, .sync_interval_ms = 500};
    memset(&storage, 0, sizeof(storage));
    px4_log_core_init(&log, &long_config, &mock_ops, &storage);
    storage.write_error = ULS_STATUS_NO_SPACE;
    storage.fail_write_on_call = 1;
    TEST_ASSERT_EQUAL(ULS_STATUS_NO_SPACE, px4_log_start(&log));
    TEST_ASSERT_EQUAL_UINT32(1, storage.write_count);
    TEST_ASSERT_EQUAL_UINT32(1, storage.close_count);
    TEST_ASSERT_EQUAL(PX4_LOG_STATE_IDLE, log.state);
    TEST_ASSERT_EQUAL_UINT32(0, log.buffer_used);
    storage.fail_write_on_call = 0;
    TEST_ASSERT_EQUAL(ULS_STATUS_OK, px4_log_start(&log));
    TEST_ASSERT_EQUAL(ULS_STATUS_OK, px4_log_stop(&log));

    // sync failure latches FAULT until px4_log_stop(), which skips final flush and recovers.
    init_logger(&log, &storage, 500);
    TEST_ASSERT_EQUAL(ULS_STATUS_OK, px4_log_start(&log));
    storage.sync_error = ULS_STATUS_TIMEOUT;
    fake_now_us += 500000;
    TEST_ASSERT_EQUAL(ULS_STATUS_TIMEOUT, px4_log_dropout(&log, 10));
    TEST_ASSERT_EQUAL_UINT32(1, storage.sync_count);
    TEST_ASSERT_EQUAL(ULS_STATUS_ERROR, px4_log_dropout(&log, 10));
    uint32_t writes_before_stop = storage.write_count;
    TEST_ASSERT_EQUAL(ULS_STATUS_OK, px4_log_stop(&log));
    TEST_ASSERT_EQUAL_UINT32(writes_before_stop, storage.write_count);
    TEST_ASSERT_EQUAL(PX4_LOG_STATE_IDLE, log.state);
    storage.sync_error = ULS_STATUS_OK;
    TEST_ASSERT_EQUAL(ULS_STATUS_OK, px4_log_start(&log));
    TEST_ASSERT_EQUAL(ULS_STATUS_OK, px4_log_stop(&log));

    // px4_log_stop() returns the first error when both final write and close fail, and resets.
    init_logger(&log, &storage, 60000);
    TEST_ASSERT_EQUAL(ULS_STATUS_OK, px4_log_start(&log));
    storage.write_error = ULS_STATUS_NO_SPACE;
    storage.fail_write_on_call = storage.write_count + 1;
    storage.close_error = ULS_STATUS_ERROR;
    TEST_ASSERT_EQUAL(ULS_STATUS_NO_SPACE, px4_log_stop(&log));
    TEST_ASSERT_EQUAL_UINT32(1, storage.close_count);

    // px4_log_stop() propagates close error when flush succeeds, and resets to IDLE.
    storage.fail_write_on_call = 0;
    TEST_ASSERT_EQUAL(ULS_STATUS_OK, px4_log_start(&log));
    TEST_ASSERT_EQUAL(ULS_STATUS_ERROR, px4_log_stop(&log));
    TEST_ASSERT_EQUAL_UINT32(2, storage.close_count);
    storage.close_error = ULS_STATUS_OK;
    TEST_ASSERT_EQUAL(ULS_STATUS_OK, px4_log_start(&log));
    TEST_ASSERT_EQUAL(ULS_STATUS_OK, px4_log_stop(&log));
}

int main(void)
{
    UNITY_BEGIN();

    RUN_TEST(test_topic_schemas_and_lazy_subscriptions);
    RUN_TEST(test_buffer_flushing_and_sector_sync);
    RUN_TEST(test_periodic_sync);
    RUN_TEST(test_fault_latch_and_recovery);
    RUN_TEST(test_events_and_subscription_limit);
    RUN_TEST(test_start_sync_and_stop_errors);

    return UNITY_END();
}
