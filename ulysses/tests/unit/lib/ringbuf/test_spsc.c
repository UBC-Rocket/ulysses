#include "unity.h"

#include <stddef.h>
#include <stdint.h>

#include "ulysses/lib/ringbuf/spsc.h"

struct test_item {
    uint8_t tag;
    uint32_t id;
    int16_t x;
};

void setUp(void)
{
}

void tearDown(void)
{
}

void test_spsc_push_pop(void)
{
    SPSC_RING_STORAGE(uint32_t, 4) ring;
    SPSC_INIT(&ring);

    uint32_t in = 42;
    uint32_t out = 0;

    TEST_ASSERT_EQUAL_INT(ULS_STATUS_OK, SPSC_PUSH(&ring, &in));
    TEST_ASSERT_EQUAL_INT(ULS_STATUS_OK, SPSC_POP(&ring, &out));
    TEST_ASSERT_EQUAL_UINT32(42, out);
}

void test_spsc_empty_pop_returns_not_ready(void)
{
    SPSC_RING_STORAGE(uint32_t, 4) ring;
    SPSC_INIT(&ring);

    uint32_t out = 0xDEADBEEF;
    TEST_ASSERT_EQUAL_INT(ULS_STATUS_NOT_READY, SPSC_POP(&ring, &out));
    TEST_ASSERT_EQUAL_UINT32(0xDEADBEEF, out);

    uint32_t in = 7;
    TEST_ASSERT_EQUAL_INT(ULS_STATUS_OK, SPSC_PUSH(&ring, &in));
    TEST_ASSERT_EQUAL_INT(ULS_STATUS_OK, SPSC_POP(&ring, &out));
    TEST_ASSERT_EQUAL_UINT32(in, out);

    out = 0x12345678;
    TEST_ASSERT_EQUAL_INT(ULS_STATUS_NOT_READY, SPSC_POP(&ring, &out));
    TEST_ASSERT_EQUAL_UINT32(0x12345678, out);
}

void test_spsc_full_returns_no_space(void)
{
    SPSC_RING_STORAGE(uint32_t, 4) ring;
    SPSC_INIT(&ring);

    for (uint32_t i = 0; i < 4; i++) {
        TEST_ASSERT_EQUAL_INT(ULS_STATUS_OK, SPSC_PUSH(&ring, &i));
    }

    uint32_t extra = 99;
    TEST_ASSERT_EQUAL_INT(ULS_STATUS_NO_SPACE, SPSC_PUSH(&ring, &extra));
}

void test_spsc_fifo_wraparound(void)
{
    SPSC_RING_STORAGE(uint32_t, 4) ring;
    SPSC_INIT(&ring);

    uint32_t next_in = 0;
    uint32_t next_out = 0;
    uint32_t out = 0;

    // Keep one item in flight so pushes/pops cross the wrap boundary while full.
    TEST_ASSERT_EQUAL_INT(ULS_STATUS_OK, SPSC_PUSH(&ring, &next_in));
    next_in++;

    for (uint32_t round = 0; round < 5; round++) {
        for (uint32_t i = 0; i < 3; i++) {
            TEST_ASSERT_EQUAL_INT(ULS_STATUS_OK, SPSC_PUSH(&ring, &next_in));
            next_in++;
        }

        TEST_ASSERT_EQUAL_INT(ULS_STATUS_NO_SPACE, SPSC_PUSH(&ring, &next_in));

        for (uint32_t i = 0; i < 3; i++) {
            TEST_ASSERT_EQUAL_INT(ULS_STATUS_OK, SPSC_POP(&ring, &out));
            TEST_ASSERT_EQUAL_UINT32(next_out, out);
            next_out++;
        }
    }

    TEST_ASSERT_EQUAL_INT(ULS_STATUS_OK, SPSC_POP(&ring, &out));
    TEST_ASSERT_EQUAL_UINT32(next_out, out);
    TEST_ASSERT_EQUAL_INT(ULS_STATUS_NOT_READY, SPSC_POP(&ring, &out));
}

void test_spsc_struct_element(void)
{
    SPSC_RING_STORAGE(struct test_item, 4) ring;
    SPSC_INIT(&ring);

    const struct test_item items[] = {
        {
            .tag = 0xAA,
            .id = 0x11223344,
            .x = -10,
        },
        {
            .tag = 0x55,
            .id = 0x55667788,
            .x = 2048,
        },
        {
            .tag = 0xFF,
            .id = 0x99AABBCC,
            .x = -32768,
        },
    };

    for (size_t i = 0; i < ARRAY_LEN(items); i++) {
        TEST_ASSERT_EQUAL_INT(ULS_STATUS_OK, SPSC_PUSH(&ring, &items[i]));
    }

    for (size_t i = 0; i < ARRAY_LEN(items); i++) {
        struct test_item out = {0};
        TEST_ASSERT_EQUAL_INT(ULS_STATUS_OK, SPSC_POP(&ring, &out));
        TEST_ASSERT_EQUAL_UINT8(items[i].tag, out.tag);
        TEST_ASSERT_EQUAL_UINT32(items[i].id, out.id);
        TEST_ASSERT_EQUAL_INT16(items[i].x, out.x);
    }
}

int main(void)
{
    UNITY_BEGIN();

    RUN_TEST(test_spsc_push_pop);
    RUN_TEST(test_spsc_empty_pop_returns_not_ready);
    RUN_TEST(test_spsc_full_returns_no_space);
    RUN_TEST(test_spsc_fifo_wraparound);
    RUN_TEST(test_spsc_struct_element);

    return UNITY_END();
}
