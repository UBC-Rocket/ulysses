#include "unity.h"

#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "ulysses/lib/cobs.h"

void setUp(void)
{
}

void tearDown(void)
{
}

static void assert_roundtrip(const uint8_t *data, uint32_t data_length,
                             const uint8_t *expected_encoded, uint32_t expected_encoded_length)
{
    uint32_t encode_capacity = cobs_max_encoded_length(data_length);
    uint8_t encoded[encode_capacity + 16];
    const uint8_t guard = 0xA5;
    memset(encoded, guard, sizeof(encoded));
    uint32_t encoded_length = 0;

    TEST_ASSERT_EQUAL(ULS_STATUS_OK,
                      cobs_encode(data, data_length, encoded, encode_capacity, &encoded_length));
    TEST_ASSERT_GREATER_OR_EQUAL_UINT32(2, encoded_length);
    TEST_ASSERT_LESS_OR_EQUAL_UINT32(encode_capacity, encoded_length);
    TEST_ASSERT_NULL(memchr(encoded, 0, encoded_length - 1));
    TEST_ASSERT_EQUAL_HEX8(0x00, encoded[encoded_length - 1]);
    if (expected_encoded != NULL) {
        TEST_ASSERT_EQUAL_UINT32(expected_encoded_length, encoded_length);
        TEST_ASSERT_EQUAL_HEX8_ARRAY(expected_encoded, encoded, expected_encoded_length);
    }
    TEST_ASSERT_EACH_EQUAL_HEX8(guard, &encoded[encode_capacity],
                                sizeof(encoded) - encode_capacity);

    uint32_t decode_capacity = encoded_length - 2;
    uint8_t decoded[decode_capacity + 16];
    memset(decoded, guard, sizeof(decoded));
    uint32_t decoded_length = 0;

    TEST_ASSERT_EQUAL(ULS_STATUS_OK, cobs_decode(encoded, encoded_length, decoded, decode_capacity,
                                                 &decoded_length));
    TEST_ASSERT_EQUAL_UINT32(data_length, decoded_length);
    if (data_length > 0) {
        TEST_ASSERT_EQUAL_HEX8_ARRAY(data, decoded, data_length);
    }
    TEST_ASSERT_EACH_EQUAL_HEX8(guard, &decoded[decode_capacity],
                                sizeof(decoded) - decode_capacity);
}

static void assert_decode_invalid(const uint8_t *encoded, uint32_t encoded_length)
{
    uint8_t data[16];
    uint32_t data_length = 0xCAFE;

    TEST_ASSERT_EQUAL(ULS_STATUS_INVALID_INPUT,
                      cobs_decode(encoded, encoded_length, data, sizeof(data), &data_length));
    TEST_ASSERT_EQUAL_UINT32(0xCAFE, data_length);
}

void test_cobs_standard_vectors(void)
{
    const uint8_t empty_enc[] = {0x01, 0x00};
    assert_roundtrip(NULL, 0, empty_enc, sizeof(empty_enc));

    uint32_t decoded_length = 99;
    TEST_ASSERT_EQUAL(ULS_STATUS_OK,
                      cobs_decode(empty_enc, sizeof(empty_enc), NULL, 0, &decoded_length));
    TEST_ASSERT_EQUAL_UINT32(0, decoded_length);

    const uint8_t zeros[] = {0x00, 0x00};
    const uint8_t zeros_enc[] = {0x01, 0x01, 0x01, 0x00};
    assert_roundtrip(zeros, sizeof(zeros), zeros_enc, sizeof(zeros_enc));

    const uint8_t mixed[] = {0x11, 0x22, 0x00, 0x33};
    const uint8_t mixed_enc[] = {0x03, 0x11, 0x22, 0x02, 0x33, 0x00};
    assert_roundtrip(mixed, sizeof(mixed), mixed_enc, sizeof(mixed_enc));
}

void test_cobs_overhead_boundaries(void)
{
    uint8_t data[255];
    uint8_t expected[258];

    expected[0] = 0xFF;
    for (uint32_t i = 0; i < 254; i++) {
        data[i] = i + 1;
        expected[i + 1] = data[i];
    }
    expected[255] = 0x00;
    assert_roundtrip(data, 254, expected, 256);

    // Non-minimal trailing 0x01 after 0xFF must decode without a phantom zero.
    expected[255] = 0x01;
    expected[256] = 0x00;
    uint8_t decoded[255];
    uint32_t decoded_length = 0;
    TEST_ASSERT_EQUAL(ULS_STATUS_OK,
                      cobs_decode(expected, 257, decoded, sizeof(decoded), &decoded_length));
    TEST_ASSERT_EQUAL_UINT32(254, decoded_length);
    TEST_ASSERT_EQUAL_HEX8_ARRAY(data, decoded, 254);

    data[254] = 0xFF;
    expected[255] = 0x02;
    expected[256] = 0xFF;
    expected[257] = 0x00;
    assert_roundtrip(data, 255, expected, 258);

    data[254] = 0x00;
    expected[255] = 0x01;
    expected[256] = 0x01;
    expected[257] = 0x00;
    assert_roundtrip(data, 255, expected, 258);
}

void test_cobs_multiblock_roundtrip(void)
{
    uint8_t data[600];
    for (size_t i = 0; i < sizeof(data); i++) {
        data[i] = (i % 255) + 1;
    }

    assert_roundtrip(data, sizeof(data), NULL, 0);

    data[0] = 0x00;
    data[254] = 0x00;
    data[509] = 0x00;
    data[599] = 0x00;
    assert_roundtrip(data, sizeof(data), NULL, 0);
}

void test_cobs_no_space(void)
{
    const uint8_t sample[] = {0x11, 0x22, 0x00, 0x33};
    const uint8_t encoded[] = {0x03, 0x11, 0x22, 0x02, 0x33, 0x00};
    uint8_t buf[16];
    memset(buf, 0x5A, sizeof(buf));
    uint32_t length = 0xBEEF;

    TEST_ASSERT_EQUAL(ULS_STATUS_NO_SPACE, cobs_encode(NULL, 0, buf, 1, &length));
    TEST_ASSERT_EQUAL(ULS_STATUS_NO_SPACE,
                      cobs_encode(sample, sizeof(sample), buf,
                                  cobs_max_encoded_length(sizeof(sample)) - 1, &length));
    TEST_ASSERT_EQUAL(ULS_STATUS_NO_SPACE, cobs_decode(encoded, sizeof(encoded), NULL, 0, &length));
    TEST_ASSERT_EQUAL(ULS_STATUS_NO_SPACE,
                      cobs_decode(encoded, sizeof(encoded), buf, sizeof(encoded) - 3, &length));
    TEST_ASSERT_EQUAL_UINT32(0xBEEF, length);
    TEST_ASSERT_EACH_EQUAL_HEX8(0x5A, buf, sizeof(buf));
}

void test_cobs_decode_invalid_input(void)
{
    const uint8_t missing_delim[] = {0x02, 0x11};
    const uint8_t zero_code[] = {0x00, 0x00};
    const uint8_t embedded_zero[] = {0x03, 0x11, 0x00, 0x00};
    const uint8_t truncated[] = {0x02, 0x11, 0x04, 0x22, 0x00};

    assert_decode_invalid(NULL, 0);
    assert_decode_invalid(zero_code, 1);
    assert_decode_invalid(missing_delim, sizeof(missing_delim));
    assert_decode_invalid(zero_code, sizeof(zero_code));
    assert_decode_invalid(embedded_zero, sizeof(embedded_zero));
    assert_decode_invalid(truncated, sizeof(truncated));
}

int main(void)
{
    UNITY_BEGIN();

    RUN_TEST(test_cobs_standard_vectors);
    RUN_TEST(test_cobs_overhead_boundaries);
    RUN_TEST(test_cobs_multiblock_roundtrip);
    RUN_TEST(test_cobs_no_space);
    RUN_TEST(test_cobs_decode_invalid_input);

    return UNITY_END();
}
