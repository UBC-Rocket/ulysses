#include "unity.h"

#include <stdatomic.h>
#include <stdint.h>

#include "ulysses/lib/seqlock.h"

struct test_payload {
    uint8_t c;
    uint32_t a;
    int16_t b;
};

void setUp(void)
{
}

void tearDown(void)
{
}

void test_seqlock_write_read(void)
{
    SEQLOCK_STORAGE(struct test_payload) lock;
    SEQLOCK_INIT(&lock);

    TEST_ASSERT_EQUAL_UINT32(0, atomic_load(&lock.seq));

    const struct test_payload in = {
        .c = 0xAB,
        .a = 0x12345678,
        .b = -42,
    };
    struct test_payload out = {0};

    SEQLOCK_WRITE(&lock, &in);

    TEST_ASSERT_EQUAL_INT(ULS_STATUS_OK, SEQLOCK_TRY_READ(&lock, &out));
    TEST_ASSERT_EQUAL_UINT32(in.a, out.a);
    TEST_ASSERT_EQUAL_INT16(in.b, out.b);
    TEST_ASSERT_EQUAL_UINT8(in.c, out.c);
}

void test_seqlock_overwrite(void)
{
    SEQLOCK_STORAGE(uint32_t) lock;
    SEQLOCK_INIT(&lock);

    uint32_t first = 111;
    uint32_t second = 222;
    uint32_t out = 0;

    SEQLOCK_WRITE(&lock, &first);
    TEST_ASSERT_EQUAL_UINT32(2, atomic_load(&lock.seq));
    TEST_ASSERT_EQUAL_INT(ULS_STATUS_OK, SEQLOCK_TRY_READ(&lock, &out));
    TEST_ASSERT_EQUAL_UINT32(first, out);

    SEQLOCK_WRITE(&lock, &second);
    TEST_ASSERT_EQUAL_UINT32(4, atomic_load(&lock.seq));
    TEST_ASSERT_EQUAL_INT(ULS_STATUS_OK, SEQLOCK_TRY_READ(&lock, &out));
    TEST_ASSERT_EQUAL_UINT32(second, out);
}

void test_seqlock_odd_seq_returns_busy(void)
{
    SEQLOCK_STORAGE(uint32_t) lock;
    SEQLOCK_INIT(&lock);

    uint32_t in = 42;
    uint32_t out = 0;

    SEQLOCK_WRITE(&lock, &in);
    atomic_store(&lock.seq, 1);

    TEST_ASSERT_EQUAL_INT(ULS_STATUS_BUSY, SEQLOCK_TRY_READ(&lock, &out));
}

void test_seqlock_wraparound(void)
{
    SEQLOCK_STORAGE(uint32_t) lock;
    SEQLOCK_INIT(&lock);

    atomic_store(&lock.seq, UINT32_MAX - 1);

    uint32_t in = 0xCAFEBABE;
    uint32_t out = 0;

    SEQLOCK_WRITE(&lock, &in);
    TEST_ASSERT_EQUAL_UINT32(0, atomic_load(&lock.seq));
    TEST_ASSERT_EQUAL_INT(ULS_STATUS_OK, SEQLOCK_TRY_READ(&lock, &out));
    TEST_ASSERT_EQUAL_UINT32(in, out);

    in = 0x12345678;
    SEQLOCK_WRITE(&lock, &in);
    TEST_ASSERT_EQUAL_UINT32(2, atomic_load(&lock.seq));
    TEST_ASSERT_EQUAL_INT(ULS_STATUS_OK, SEQLOCK_TRY_READ(&lock, &out));
    TEST_ASSERT_EQUAL_UINT32(in, out);
}

int main(void)
{
    UNITY_BEGIN();

    RUN_TEST(test_seqlock_write_read);
    RUN_TEST(test_seqlock_overwrite);
    RUN_TEST(test_seqlock_odd_seq_returns_busy);
    RUN_TEST(test_seqlock_wraparound);

    return UNITY_END();
}
