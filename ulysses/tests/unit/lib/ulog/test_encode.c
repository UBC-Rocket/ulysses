#include "unity.h"

#include <stddef.h>
#include <stdint.h>

#include "ulysses/lib/ulog.h"

struct expected_packet {
    const uint8_t *next;
    uint32_t length;
};

static const uint8_t string_info_packet[] = {0x11, 0x00, 0x49, 0x0C, 0x63, 0x68, 0x61,
                                             0x72, 0x5B, 0x34, 0x5D, 0x20, 0x6E, 0x61,
                                             0x6D, 0x65, 0x74, 0x65, 0x73, 0x74};

static inline enum uls_status assert_packet(const uint8_t *data, uint32_t length, void *user_data)
{
    struct expected_packet *packet = user_data;
    TEST_ASSERT_GREATER_THAN_UINT32(0, length);
    TEST_ASSERT_LESS_OR_EQUAL_UINT32(packet->length, length);
    TEST_ASSERT_EQUAL_HEX8_ARRAY(packet->next, data, length);
    packet->next += length;
    packet->length -= length;
    return ULS_STATUS_OK;
}

static inline void expect_packet(struct expected_packet *packet, const uint8_t *bytes,
                                 uint32_t length)
{
    packet->next = bytes;
    packet->length = length;
}

static inline void assert_packet_written(const struct expected_packet *packet)
{
    TEST_ASSERT_EQUAL_UINT32(0, packet->length);
}

void setUp(void)
{
}

void tearDown(void)
{
}

void test_file_header_and_flag_bits(void)
{
    const uint8_t with_defaults[] = {
        0x55, 0x4C, 0x6F, 0x67, 0x01, 0x12, 0x35, 0x01, 0x40, 0x42, 0x0F, 0x00, 0x00, 0x00, 0x00,
        0x00, 0x28, 0x00, 0x42, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
        0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
        0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
    const uint8_t without_defaults[] = {
        0x55, 0x4C, 0x6F, 0x67, 0x01, 0x12, 0x35, 0x01, 0x08, 0x07, 0x06, 0x05, 0x04, 0x03, 0x02,
        0x01, 0x28, 0x00, 0x42, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
        0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
        0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};

    struct expected_packet expected;
    const struct ulog_writer writer = {assert_packet, &expected};

    expect_packet(&expected, with_defaults, sizeof(with_defaults));
    TEST_ASSERT_EQUAL(ULS_STATUS_OK, ulog_write_header(&writer, 1000000, true));
    assert_packet_written(&expected);

    expect_packet(&expected, without_defaults, sizeof(without_defaults));
    TEST_ASSERT_EQUAL(ULS_STATUS_OK, ulog_write_header(&writer, 0x0102030405060708, false));
    assert_packet_written(&expected);
}

void test_format(void)
{
    const char sample[] = ULOG_FORMAT_NAME(sample) ULOG_FIELD(ULOG_TYPE_UINT64, timestamp)
        ULOG_FIELD(ULOG_TYPE_FLOAT, value);
    const uint8_t sample_packet[] = {
        0x26, 0x00, 0x46, 0x73, 0x61, 0x6D, 0x70, 0x6C, 0x65, 0x3A, 0x75, 0x69, 0x6E, 0x74,
        0x36, 0x34, 0x5F, 0x74, 0x20, 0x74, 0x69, 0x6D, 0x65, 0x73, 0x74, 0x61, 0x6D, 0x70,
        0x3B, 0x66, 0x6C, 0x6F, 0x61, 0x74, 0x20, 0x76, 0x61, 0x6C, 0x75, 0x65, 0x3B};

    struct expected_packet expected;
    const struct ulog_writer writer = {assert_packet, &expected};

    expect_packet(&expected, sample_packet, sizeof(sample_packet));
    TEST_ASSERT_EQUAL(ULS_STATUS_OK, ulog_write_format(&writer, sample));
    assert_packet_written(&expected);

    const char vector[] = ULOG_FORMAT_NAME(vector) ULOG_FIELD(ULOG_TYPE_UINT64, timestamp)
        ULOG_FIELD(ULOG_TYPE_INT16 "[2]", axes);
    const uint8_t vector_packet[] = {
        0x2A, 0x00, 0x46, 0x76, 0x65, 0x63, 0x74, 0x6F, 0x72, 0x3A, 0x75, 0x69, 0x6E, 0x74, 0x36,
        0x34, 0x5F, 0x74, 0x20, 0x74, 0x69, 0x6D, 0x65, 0x73, 0x74, 0x61, 0x6D, 0x70, 0x3B, 0x69,
        0x6E, 0x74, 0x31, 0x36, 0x5F, 0x74, 0x5B, 0x32, 0x5D, 0x20, 0x61, 0x78, 0x65, 0x73, 0x3B};

    expect_packet(&expected, vector_packet, sizeof(vector_packet));
    TEST_ASSERT_EQUAL(ULS_STATUS_OK, ulog_write_format(&writer, vector));
    assert_packet_written(&expected);
}

void test_information(void)
{
    char key[sizeof(ULOG_TYPE_UINT32 " sys/build-id")];
    const uint8_t text[] = {'t', 'e', 's', 't'};

    TEST_ASSERT_EQUAL(ULS_STATUS_OK, ulog_build_vector_info_key(ULOG_TYPE_CHAR, sizeof(text),
                                                                "name", key, sizeof(key)));

    struct expected_packet expected;
    const struct ulog_writer writer = {assert_packet, &expected};

    expect_packet(&expected, string_info_packet, sizeof(string_info_packet));
    TEST_ASSERT_EQUAL(ULS_STATUS_OK, ulog_write_info(&writer, key, text, sizeof(text)));
    assert_packet_written(&expected);

    const uint8_t empty_string_packet[] = {0x0D, 0x00, 0x49, 0x0C, 0x63, 0x68, 0x61, 0x72,
                                           0x5B, 0x30, 0x5D, 0x20, 0x6E, 0x61, 0x6D, 0x65};

    TEST_ASSERT_EQUAL(ULS_STATUS_OK,
                      ulog_build_vector_info_key(ULOG_TYPE_CHAR, 0, "name", key, sizeof(key)));
    expect_packet(&expected, empty_string_packet, sizeof(empty_string_packet));
    TEST_ASSERT_EQUAL(ULS_STATUS_OK, ulog_write_info(&writer, key, NULL, 0));
    assert_packet_written(&expected);

    const uint8_t build_id[] = {0x78, 0x56, 0x34, 0x12};
    const uint8_t build_id_packet[] = {0x1A, 0x00, 0x49, 0x15, 0x75, 0x69, 0x6E, 0x74, 0x33, 0x32,
                                       0x5F, 0x74, 0x20, 0x73, 0x79, 0x73, 0x2F, 0x62, 0x75, 0x69,
                                       0x6C, 0x64, 0x2D, 0x69, 0x64, 0x78, 0x56, 0x34, 0x12};

    TEST_ASSERT_EQUAL(ULS_STATUS_OK, ulog_build_scalar_info_key(ULOG_TYPE_UINT32, "sys/build-id",
                                                                key, sizeof(key)));
    expect_packet(&expected, build_id_packet, sizeof(build_id_packet));
    TEST_ASSERT_EQUAL(ULS_STATUS_OK, ulog_write_info(&writer, key, build_id, sizeof(build_id)));
    assert_packet_written(&expected);
}

void test_multi_information(void)
{
    char key[sizeof(ULOG_TYPE_CHAR "[3] report")];
    const uint8_t first[] = {'a', 'b', 'c'};
    const uint8_t continued[] = {'d', 'e', 'f'};
    const uint8_t first_packet[] = {0x13, 0x00, 0x4D, 0x00, 0x0E, 0x63, 0x68, 0x61,
                                    0x72, 0x5B, 0x33, 0x5D, 0x20, 0x72, 0x65, 0x70,
                                    0x6F, 0x72, 0x74, 0x61, 0x62, 0x63};
    const uint8_t continued_packet[] = {0x13, 0x00, 0x4D, 0x01, 0x0E, 0x63, 0x68, 0x61,
                                        0x72, 0x5B, 0x33, 0x5D, 0x20, 0x72, 0x65, 0x70,
                                        0x6F, 0x72, 0x74, 0x64, 0x65, 0x66};

    TEST_ASSERT_EQUAL(ULS_STATUS_OK, ulog_build_vector_info_key(ULOG_TYPE_CHAR, sizeof(first),
                                                                "report", key, sizeof(key)));

    struct expected_packet expected;
    const struct ulog_writer writer = {assert_packet, &expected};

    expect_packet(&expected, first_packet, sizeof(first_packet));
    TEST_ASSERT_EQUAL(ULS_STATUS_OK,
                      ulog_write_info_multiple(&writer, false, key, first, sizeof(first)));
    assert_packet_written(&expected);

    expect_packet(&expected, continued_packet, sizeof(continued_packet));
    TEST_ASSERT_EQUAL(ULS_STATUS_OK,
                      ulog_write_info_multiple(&writer, true, key, continued, sizeof(continued)));
    assert_packet_written(&expected);
}

void test_parameter(void)
{
    const uint8_t int_packet[] = {0x0E, 0x00, 0x50, 0x09, 0x69, 0x6E, 0x74, 0x33, 0x32,
                                  0x5F, 0x74, 0x20, 0x58, 0xFE, 0xFF, 0xFF, 0xFF};
    const uint8_t float_packet[] = {0x0C, 0x00, 0x50, 0x07, 0x66, 0x6C, 0x6F, 0x61,
                                    0x74, 0x20, 0x59, 0x00, 0x00, 0x40, 0xBF};

    struct expected_packet expected;
    const struct ulog_writer writer = {assert_packet, &expected};

    expect_packet(&expected, int_packet, sizeof(int_packet));
    TEST_ASSERT_EQUAL(ULS_STATUS_OK, ulog_write_parameter_int32(&writer, "X", -2));
    assert_packet_written(&expected);

    expect_packet(&expected, float_packet, sizeof(float_packet));
    TEST_ASSERT_EQUAL(ULS_STATUS_OK, ulog_write_parameter_float(&writer, "Y", -0.75f));
    assert_packet_written(&expected);
}

void test_default_parameter(void)
{
    const uint8_t system_packet[] = {0x0F, 0x00, 0x51, 0x01, 0x09, 0x69, 0x6E, 0x74, 0x33,
                                     0x32, 0x5F, 0x74, 0x20, 0x58, 0xFD, 0xFF, 0xFF, 0xFF};
    const uint8_t configuration_packet[] = {0x0D, 0x00, 0x51, 0x02, 0x07, 0x66, 0x6C, 0x6F,
                                            0x61, 0x74, 0x20, 0x59, 0x00, 0x00, 0xC0, 0x3F};

    struct expected_packet expected;
    const struct ulog_writer writer = {assert_packet, &expected};

    expect_packet(&expected, system_packet, sizeof(system_packet));
    TEST_ASSERT_EQUAL(ULS_STATUS_OK, ulog_write_default_parameter_int32(
                                         &writer, ULOG_DEFAULT_TYPE_SYSTEM, "X", -3));
    assert_packet_written(&expected);

    expect_packet(&expected, configuration_packet, sizeof(configuration_packet));
    TEST_ASSERT_EQUAL(ULS_STATUS_OK, ulog_write_default_parameter_float(
                                         &writer, ULOG_DEFAULT_TYPE_CONFIGURATION, "Y", 1.5f));
    assert_packet_written(&expected);
}

void test_subscription(void)
{
    const uint8_t first_packet[] = {0x09, 0x00, 0x41, 0x00, 0x00, 0x00,
                                    0x73, 0x61, 0x6D, 0x70, 0x6C, 0x65};
    const uint8_t second_packet[] = {0x09, 0x00, 0x41, 0x01, 0x34, 0x12,
                                     0x73, 0x61, 0x6D, 0x70, 0x6C, 0x65};

    struct expected_packet expected;
    const struct ulog_writer writer = {assert_packet, &expected};

    expect_packet(&expected, first_packet, sizeof(first_packet));
    TEST_ASSERT_EQUAL(ULS_STATUS_OK, ulog_write_subscription(&writer, 0, 0, "sample"));
    assert_packet_written(&expected);

    expect_packet(&expected, second_packet, sizeof(second_packet));
    TEST_ASSERT_EQUAL(ULS_STATUS_OK, ulog_write_subscription(&writer, 0x1234, 1, "sample"));
    assert_packet_written(&expected);
}

void test_data(void)
{
    const uint8_t first_sample[] = {0xA4, 0x42, 0x0F, 0x00, 0x00, 0x00,
                                    0x00, 0x00, 0x00, 0x00, 0xC0, 0x3F};
    const uint8_t first_packet[] = {0x0E, 0x00, 0x44, 0x00, 0x00, 0xA4, 0x42, 0x0F, 0x00,
                                    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xC0, 0x3F};

    struct expected_packet expected;
    const struct ulog_writer writer = {assert_packet, &expected};

    expect_packet(&expected, first_packet, sizeof(first_packet));
    TEST_ASSERT_EQUAL(ULS_STATUS_OK,
                      ulog_write_data(&writer, 0, first_sample, sizeof(first_sample)));
    assert_packet_written(&expected);

    const uint8_t second_sample[] = {0x08, 0x43, 0x0F, 0x00, 0x00, 0x00,
                                     0x00, 0x00, 0x00, 0x00, 0x10, 0xC0};
    const uint8_t second_packet[] = {0x0E, 0x00, 0x44, 0x34, 0x12, 0x08, 0x43, 0x0F, 0x00,
                                     0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x10, 0xC0};

    expect_packet(&expected, second_packet, sizeof(second_packet));
    TEST_ASSERT_EQUAL(ULS_STATUS_OK,
                      ulog_write_data(&writer, 0x1234, second_sample, sizeof(second_sample)));
    assert_packet_written(&expected);
}

void test_logged_string(void)
{
    const uint8_t info_packet[] = {0x0E, 0x00, 0x4C, 0x36, 0xBD, 0x42, 0x0F, 0x00, 0x00,
                                   0x00, 0x00, 0x00, 0x72, 0x65, 0x61, 0x64, 0x79};
    const uint8_t warning_packet[] = {0x0E, 0x00, 0x4C, 0x34, 0x21, 0x43, 0x0F, 0x00, 0x00,
                                      0x00, 0x00, 0x00, 0x72, 0x65, 0x74, 0x72, 0x79};

    struct expected_packet expected;
    const struct ulog_writer writer = {assert_packet, &expected};

    expect_packet(&expected, info_packet, sizeof(info_packet));
    TEST_ASSERT_EQUAL(ULS_STATUS_OK,
                      ulog_write_string(&writer, ULOG_LOG_LEVEL_INFO, 1000125, "ready"));
    assert_packet_written(&expected);

    expect_packet(&expected, warning_packet, sizeof(warning_packet));
    TEST_ASSERT_EQUAL(ULS_STATUS_OK,
                      ulog_write_string(&writer, ULOG_LOG_LEVEL_WARNING, 1000225, "retry"));
    assert_packet_written(&expected);
}

void test_sync(void)
{
    const uint8_t packet[] = {0x08, 0x00, 0x53, 0x2F, 0x73, 0x13, 0x20, 0x25, 0x0C, 0xBB, 0x12};

    struct expected_packet expected;
    const struct ulog_writer writer = {assert_packet, &expected};

    expect_packet(&expected, packet, sizeof(packet));
    TEST_ASSERT_EQUAL(ULS_STATUS_OK, ulog_write_sync(&writer));
    assert_packet_written(&expected);
}

void test_dropout(void)
{
    const uint8_t short_packet[] = {0x02, 0x00, 0x4F, 0x0F, 0x00};
    const uint8_t long_packet[] = {0x02, 0x00, 0x4F, 0x02, 0x01};

    struct expected_packet expected;
    const struct ulog_writer writer = {assert_packet, &expected};

    expect_packet(&expected, short_packet, sizeof(short_packet));
    TEST_ASSERT_EQUAL(ULS_STATUS_OK, ulog_write_dropout(&writer, 15));
    assert_packet_written(&expected);

    expect_packet(&expected, long_packet, sizeof(long_packet));
    TEST_ASSERT_EQUAL(ULS_STATUS_OK, ulog_write_dropout(&writer, 258));
    assert_packet_written(&expected);
}

static inline enum uls_status write_timeout(const uint8_t *data, uint32_t length, void *user_data)
{
    (void)data;
    (void)length;
    TEST_ASSERT_NULL(user_data);
    return ULS_STATUS_TIMEOUT;
}

void test_callback_error_before_any_bytes(void)
{
    const struct ulog_writer no_context = {write_timeout, NULL};
    const char format[] = ULOG_FORMAT_NAME(sample) ULOG_FIELD(ULOG_TYPE_UINT64, timestamp);

    TEST_ASSERT_EQUAL(ULS_STATUS_TIMEOUT, ulog_write_format(&no_context, format));
}

static inline enum uls_status write_once(const uint8_t *data, uint32_t length, void *user_data)
{
    uint32_t *calls = user_data;
    (*calls)++;
    if (*calls > 1) {
        return ULS_STATUS_NO_SPACE;
    }

    TEST_ASSERT_GREATER_THAN_UINT32(0, length);
    TEST_ASSERT_LESS_THAN_UINT32(sizeof(string_info_packet), length);
    TEST_ASSERT_EQUAL_HEX8_ARRAY(string_info_packet, data, length);
    return ULS_STATUS_OK;
}

void test_callback_error_after_emitting_bytes(void)
{
    char key[16];
    const uint8_t text[] = {'t', 'e', 's', 't'};
    uint32_t calls = 0;
    const struct ulog_writer failing_writer = {write_once, &calls};

    TEST_ASSERT_EQUAL(ULS_STATUS_OK, ulog_build_vector_info_key(ULOG_TYPE_CHAR, sizeof(text),
                                                                "name", key, sizeof(key)));
    TEST_ASSERT_EQUAL(ULS_STATUS_NO_SPACE,
                      ulog_write_info(&failing_writer, key, text, sizeof(text)));
    TEST_ASSERT_EQUAL_UINT32(2, calls);
}

int main(void)
{
    UNITY_BEGIN();

    RUN_TEST(test_file_header_and_flag_bits);
    RUN_TEST(test_format);
    RUN_TEST(test_information);
    RUN_TEST(test_multi_information);
    RUN_TEST(test_parameter);
    RUN_TEST(test_default_parameter);
    RUN_TEST(test_subscription);
    RUN_TEST(test_data);
    RUN_TEST(test_logged_string);
    RUN_TEST(test_sync);
    RUN_TEST(test_dropout);
    RUN_TEST(test_callback_error_before_any_bytes);
    RUN_TEST(test_callback_error_after_emitting_bytes);

    return UNITY_END();
}
