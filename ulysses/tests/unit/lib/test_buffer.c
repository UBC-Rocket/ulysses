#include "unity.h"

#include <math.h>
#include <stdint.h>
#include <string.h>

#include "ulysses/lib/buffer.h"
#include "ulysses/lib/math.h"

void setUp(void)
{
}

void tearDown(void)
{
}

void test_buffer_reads(void)
{
    const uint8_t small_bytes[] = {0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07, 0x08};
    const uint8_t large_bytes[] = {0xFB, 0xFC, 0xFD, 0xFE, 0xF7, 0xF8, 0xF9, 0xFA};

    TEST_ASSERT_EQUAL_HEX16(0x0201, buffer_read_uint16_le(small_bytes));
    TEST_ASSERT_EQUAL_HEX16(0x0102, buffer_read_uint16_be(small_bytes));
    TEST_ASSERT_EQUAL_HEX32(0x030201, buffer_read_uint24_le(small_bytes));
    TEST_ASSERT_EQUAL_HEX32(0x010203, buffer_read_uint24_be(small_bytes));
    TEST_ASSERT_EQUAL_HEX32(0x04030201, buffer_read_uint32_le(small_bytes));
    TEST_ASSERT_EQUAL_HEX32(0x01020304, buffer_read_uint32_be(small_bytes));

    TEST_ASSERT_EQUAL_INT16(0x0201, buffer_read_int16_le(small_bytes));
    TEST_ASSERT_EQUAL_INT16(0x0102, buffer_read_int16_be(small_bytes));
    TEST_ASSERT_EQUAL_INT32(0x030201, buffer_read_int24_le(small_bytes));
    TEST_ASSERT_EQUAL_INT32(0x010203, buffer_read_int24_be(small_bytes));
    TEST_ASSERT_EQUAL_INT32(0x04030201, buffer_read_int32_le(small_bytes));
    TEST_ASSERT_EQUAL_INT32(0x01020304, buffer_read_int32_be(small_bytes));

    TEST_ASSERT_EQUAL_HEX16(0xFCFB, buffer_read_uint16_le(large_bytes));
    TEST_ASSERT_EQUAL_HEX16(0xFBFC, buffer_read_uint16_be(large_bytes));
    TEST_ASSERT_EQUAL_HEX32(0xFDFCFB, buffer_read_uint24_le(large_bytes));
    TEST_ASSERT_EQUAL_HEX32(0xFBFCFD, buffer_read_uint24_be(large_bytes));
    TEST_ASSERT_EQUAL_HEX32(0xFEFDFCFB, buffer_read_uint32_le(large_bytes));
    TEST_ASSERT_EQUAL_HEX32(0xFBFCFDFE, buffer_read_uint32_be(large_bytes));

    TEST_ASSERT_EQUAL_HEX16(0xFCFB, buffer_read_int16_le(large_bytes));
    TEST_ASSERT_EQUAL_HEX16(0xFBFC, buffer_read_int16_be(large_bytes));
    TEST_ASSERT_EQUAL_HEX32(0xFFFDFCFB, buffer_read_int24_le(large_bytes));
    TEST_ASSERT_EQUAL_HEX32(0xFFFBFCFD, buffer_read_int24_be(large_bytes));
    TEST_ASSERT_EQUAL_HEX32(0xFEFDFCFB, buffer_read_int32_le(large_bytes));
    TEST_ASSERT_EQUAL_HEX32(0xFBFCFDFE, buffer_read_int32_be(large_bytes));

    // HACK: Unity requires 64 bit support, this is done for better portability
    TEST_ASSERT_TRUE(buffer_read_uint64_le(small_bytes) == 0x0807060504030201);
    TEST_ASSERT_TRUE(buffer_read_uint64_be(small_bytes) == 0x0102030405060708);
    TEST_ASSERT_TRUE(buffer_read_int64_le(small_bytes) == 0x0807060504030201);
    TEST_ASSERT_TRUE(buffer_read_int64_be(small_bytes) == 0x0102030405060708);

    TEST_ASSERT_TRUE(buffer_read_uint64_le(large_bytes) == 0xFAF9F8F7FEFDFCFB);
    TEST_ASSERT_TRUE(buffer_read_uint64_be(large_bytes) == 0xFBFCFDFEF7F8F9FA);
    TEST_ASSERT_TRUE(buffer_read_int64_le(large_bytes) == -0x0506070801020305);
    TEST_ASSERT_TRUE(buffer_read_int64_be(large_bytes) == -0x0403020108070606);
}

void test_buffer_writes(void)
{
    const int16_t int16_value = -0x3F3E;
    const int32_t int24_value = -0x3F3E3D;
    const int32_t int32_value = -0x3F3E3D3C;
    const int64_t int64_value = -0x3F3E3D3C3B3A3938;
    uint8_t data[8] = {0};

    buffer_write_uint16_le(data, 0x7F7E);
    TEST_ASSERT_EQUAL_HEX16(0x7F7E, buffer_read_uint16_le(data));

    memset(data, 0, sizeof(data));
    buffer_write_uint16_be(data, 0x7F7E);
    TEST_ASSERT_EQUAL_HEX16(0x7F7E, buffer_read_uint16_be(data));

    memset(data, 0, sizeof(data));
    buffer_write_uint24_le(data, 0x7F7E7D);
    TEST_ASSERT_EQUAL_HEX32(0x7F7E7D, buffer_read_uint24_le(data));

    memset(data, 0, sizeof(data));
    buffer_write_uint24_be(data, 0x7F7E7D);
    TEST_ASSERT_EQUAL_HEX32(0x7F7E7D, buffer_read_uint24_be(data));

    memset(data, 0, sizeof(data));
    buffer_write_uint32_le(data, 0x7F7E7D7C);
    TEST_ASSERT_EQUAL_HEX32(0x7F7E7D7C, buffer_read_uint32_le(data));

    memset(data, 0, sizeof(data));
    buffer_write_uint32_be(data, 0x7F7E7D7C);
    TEST_ASSERT_EQUAL_HEX32(0x7F7E7D7C, buffer_read_uint32_be(data));

    memset(data, 0, sizeof(data));
    buffer_write_uint64_le(data, 0x7F7E7D7C7B7A7978);
    TEST_ASSERT_TRUE(buffer_read_uint64_le(data) == 0x7F7E7D7C7B7A7978);

    memset(data, 0, sizeof(data));
    buffer_write_uint64_be(data, 0x7F7E7D7C7B7A7978);
    TEST_ASSERT_TRUE(buffer_read_uint64_be(data) == 0x7F7E7D7C7B7A7978);

    memset(data, 0, sizeof(data));
    buffer_write_int16_le(data, int16_value);
    TEST_ASSERT_EQUAL_INT16(int16_value, buffer_read_int16_le(data));

    memset(data, 0, sizeof(data));
    buffer_write_int16_be(data, int16_value);
    TEST_ASSERT_EQUAL_INT16(int16_value, buffer_read_int16_be(data));

    memset(data, 0, sizeof(data));
    buffer_write_int24_le(data, int24_value);
    TEST_ASSERT_EQUAL_INT32(int24_value, buffer_read_int24_le(data));

    memset(data, 0, sizeof(data));
    buffer_write_int24_be(data, int24_value);
    TEST_ASSERT_EQUAL_INT32(int24_value, buffer_read_int24_be(data));

    memset(data, 0, sizeof(data));
    buffer_write_int32_le(data, int32_value);
    TEST_ASSERT_EQUAL_INT32(int32_value, buffer_read_int32_le(data));

    memset(data, 0, sizeof(data));
    buffer_write_int32_be(data, int32_value);
    TEST_ASSERT_EQUAL_INT32(int32_value, buffer_read_int32_be(data));

    memset(data, 0, sizeof(data));
    buffer_write_int64_le(data, int64_value);
    TEST_ASSERT_TRUE(buffer_read_int64_le(data) == int64_value);

    memset(data, 0, sizeof(data));
    buffer_write_int64_be(data, int64_value);
    TEST_ASSERT_TRUE(buffer_read_int64_be(data) == int64_value);
}

static uint32_t float_bits(float value)
{
    uint32_t bits;
    memcpy(&bits, &value, sizeof(bits));
    return bits;
}

static uint64_t double_bits(double value)
{
    uint64_t bits;
    memcpy(&bits, &value, sizeof(bits));
    return bits;
}

void test_buffer_floats(void)
{
    // Verify wire byte order for a known IEEE 754 value (1.0f = 0x3F800000, 1.0 = 0x3FF0000000000000)
    const uint8_t float_one_le[4] = {0x00, 0x00, 0x80, 0x3F};
    const uint8_t float_one_be[4] = {0x3F, 0x80, 0x00, 0x00};
    const uint8_t double_one_le[8] = {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xF0, 0x3F};
    const uint8_t double_one_be[8] = {0x3F, 0xF0, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};

    uint8_t data[8] = {0};

    buffer_write_float_le(data, 1.0f);
    TEST_ASSERT_EQUAL_UINT8_ARRAY(float_one_le, data, 4);
    TEST_ASSERT_EQUAL_HEX32(float_bits(1.0f), float_bits(buffer_read_float_le(float_one_le)));

    buffer_write_float_be(data, 1.0f);
    TEST_ASSERT_EQUAL_UINT8_ARRAY(float_one_be, data, 4);
    TEST_ASSERT_EQUAL_HEX32(float_bits(1.0f), float_bits(buffer_read_float_be(float_one_be)));

    buffer_write_double_le(data, 1.0);
    TEST_ASSERT_EQUAL_UINT8_ARRAY(double_one_le, data, 8);
    TEST_ASSERT_TRUE(double_bits(buffer_read_double_le(double_one_le)) == double_bits(1.0));

    buffer_write_double_be(data, 1.0);
    TEST_ASSERT_EQUAL_UINT8_ARRAY(double_one_be, data, 8);
    TEST_ASSERT_TRUE(double_bits(buffer_read_double_be(double_one_be)) == double_bits(1.0));

    const float float_values[] = {
        1.0f, -1.0f, 3.1415927f, -3.1415927f, 0.0f, INFINITY, -INFINITY, NAN,
    };

    for (uint32_t i = 0; i < ARRAY_LEN(float_values); i++) {
        uint32_t expected_bits = float_bits(float_values[i]);

        memset(data, 0, sizeof(data));
        buffer_write_float_le(data, float_values[i]);
        float decoded_le = buffer_read_float_le(data);
        TEST_ASSERT_EQUAL_HEX32(expected_bits, float_bits(decoded_le));

        memset(data, 0, sizeof(data));
        buffer_write_float_be(data, float_values[i]);
        float decoded_be = buffer_read_float_be(data);
        TEST_ASSERT_EQUAL_HEX32(expected_bits, float_bits(decoded_be));
    }

    const double double_values[] = {
        1.0, -1.0, 3.141592653589793, -3.141592653589793, 0.0, INFINITY, -INFINITY, NAN,
    };

    for (uint32_t i = 0; i < ARRAY_LEN(double_values); i++) {
        uint64_t expected_bits = double_bits(double_values[i]);

        memset(data, 0, sizeof(data));
        buffer_write_double_le(data, double_values[i]);
        double decoded_le = buffer_read_double_le(data);
        TEST_ASSERT_TRUE(double_bits(decoded_le) == expected_bits);

        memset(data, 0, sizeof(data));
        buffer_write_double_be(data, double_values[i]);
        double decoded_be = buffer_read_double_be(data);
        TEST_ASSERT_TRUE(double_bits(decoded_be) == expected_bits);
    }
}

int main(void)
{
    UNITY_BEGIN();

    RUN_TEST(test_buffer_reads);
    RUN_TEST(test_buffer_writes);
    RUN_TEST(test_buffer_floats);

    return UNITY_END();
}
