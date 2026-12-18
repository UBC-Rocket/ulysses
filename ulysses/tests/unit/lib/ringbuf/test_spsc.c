#include "unity.h"

#include <stdint.h>

#include "ulysses/lib/ringbuf/spsc.h"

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

int main(void)
{
    UNITY_BEGIN();

    RUN_TEST(test_spsc_push_pop);
    RUN_TEST(test_spsc_full_returns_no_space);

    return UNITY_END();
}
