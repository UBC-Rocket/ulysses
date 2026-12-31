#include "unity.h"

#include <stdint.h>

#include "ulysses/io/irq.h"

struct handler_record {
    uint32_t call_count;
    void *last_user_data;
};

static void record_handler(void *user_data)
{
    struct handler_record *record = user_data;
    record->call_count++;
    record->last_user_data = user_data;
}

void setUp(void)
{
}

void tearDown(void)
{
}

void test_irq_signal_matching_id(void)
{
    const uint64_t id = 100;
    static struct handler_record record = {0};

    io_irq_register(id, IO_IRQ_EVENT_TX_COMPLETE, record_handler, &record);

    io_irq_signal(id, IO_IRQ_EVENT_TX_COMPLETE);
    TEST_ASSERT_EQUAL_UINT32(1, record.call_count);
    TEST_ASSERT_EQUAL_PTR(&record, record.last_user_data);

    io_irq_signal(id, IO_IRQ_EVENT_TX_COMPLETE);
    TEST_ASSERT_EQUAL_UINT32(2, record.call_count);
}

void test_irq_signal_non_matching_id_and_event(void)
{
    const uint64_t registered_id = 200;
    const uint64_t other_id = 201;
    static struct handler_record record = {0};

    io_irq_register(registered_id, IO_IRQ_EVENT_RX_COMPLETE, record_handler, &record);

    io_irq_signal(other_id, IO_IRQ_EVENT_RX_COMPLETE);
    TEST_ASSERT_EQUAL_UINT32(0, record.call_count);

    io_irq_signal(registered_id, IO_IRQ_EVENT_ERROR);
    TEST_ASSERT_EQUAL_UINT32(0, record.call_count);

    io_irq_signal(registered_id, IO_IRQ_EVENT_RX_COMPLETE);
    TEST_ASSERT_EQUAL_UINT32(1, record.call_count);
}

void test_irq_multiple_handlers(void)
{
    const uint64_t shared_id = 300;
    const uint64_t separate_id = 301;
    static struct handler_record first = {0};
    static struct handler_record second = {0};
    static struct handler_record separate = {0};

    io_irq_register(shared_id, IO_IRQ_EVENT_TRANSFER_COMPLETE, record_handler, &first);
    io_irq_register(shared_id, IO_IRQ_EVENT_TRANSFER_COMPLETE, record_handler, &second);
    io_irq_register(separate_id, IO_IRQ_EVENT_TRANSFER_COMPLETE, record_handler, &separate);

    io_irq_signal(shared_id, IO_IRQ_EVENT_TRANSFER_COMPLETE);
    TEST_ASSERT_EQUAL_UINT32(1, first.call_count);
    TEST_ASSERT_EQUAL_PTR(&first, first.last_user_data);
    TEST_ASSERT_EQUAL_UINT32(1, second.call_count);
    TEST_ASSERT_EQUAL_PTR(&second, second.last_user_data);
    TEST_ASSERT_EQUAL_UINT32(0, separate.call_count);

    io_irq_signal(separate_id, IO_IRQ_EVENT_TRANSFER_COMPLETE);
    TEST_ASSERT_EQUAL_UINT32(1, first.call_count);
    TEST_ASSERT_EQUAL_UINT32(1, second.call_count);
    TEST_ASSERT_EQUAL_UINT32(1, separate.call_count);
    TEST_ASSERT_EQUAL_PTR(&separate, separate.last_user_data);
}

void test_irq_hal_handle_to_id(void)
{
    static int handle_a = 0;
    static int handle_b = 0;
    static struct handler_record record_a = {0};
    static struct handler_record record_b = {0};

    io_irq_register(IO_IRQ_HAL_HANDLE_TO_ID(&handle_a), IO_IRQ_EVENT_ABORT_COMPLETE, record_handler,
                    &record_a);
    io_irq_register(IO_IRQ_HAL_HANDLE_TO_ID(&handle_b), IO_IRQ_EVENT_ABORT_COMPLETE, record_handler,
                    &record_b);

    io_irq_signal(IO_IRQ_HAL_HANDLE_TO_ID(&handle_a), IO_IRQ_EVENT_ABORT_COMPLETE);
    TEST_ASSERT_EQUAL_UINT32(1, record_a.call_count);
    TEST_ASSERT_EQUAL_UINT32(0, record_b.call_count);

    io_irq_signal(IO_IRQ_HAL_HANDLE_TO_ID(&handle_b), IO_IRQ_EVENT_ABORT_COMPLETE);
    TEST_ASSERT_EQUAL_UINT32(1, record_a.call_count);
    TEST_ASSERT_EQUAL_UINT32(1, record_b.call_count);
}

void test_irq_exti_register_and_signal(void)
{
    static struct handler_record line0_record = {0};
    static struct handler_record line15_record = {0};

    io_irq_exti_register(0, record_handler, &line0_record);
    io_irq_exti_register(15, record_handler, &line15_record);

    io_irq_exti_signal(0);
    TEST_ASSERT_EQUAL_UINT32(1, line0_record.call_count);
    TEST_ASSERT_EQUAL_PTR(&line0_record, line0_record.last_user_data);
    TEST_ASSERT_EQUAL_UINT32(0, line15_record.call_count);

    io_irq_exti_signal(15);
    TEST_ASSERT_EQUAL_UINT32(1, line0_record.call_count);
    TEST_ASSERT_EQUAL_UINT32(1, line15_record.call_count);
    TEST_ASSERT_EQUAL_PTR(&line15_record, line15_record.last_user_data);
}

void test_irq_exti_signal_unregistered_line(void)
{
    static struct handler_record line3_record = {0};

    io_irq_exti_register(3, record_handler, &line3_record);

    io_irq_exti_signal(7);
    TEST_ASSERT_EQUAL_UINT32(0, line3_record.call_count);

    io_irq_exti_signal(3);
    TEST_ASSERT_EQUAL_UINT32(1, line3_record.call_count);
}

int main(void)
{
    UNITY_BEGIN();

    RUN_TEST(test_irq_signal_matching_id);
    RUN_TEST(test_irq_signal_non_matching_id_and_event);
    RUN_TEST(test_irq_multiple_handlers);
    RUN_TEST(test_irq_hal_handle_to_id);
    RUN_TEST(test_irq_exti_register_and_signal);
    RUN_TEST(test_irq_exti_signal_unregistered_line);

    return UNITY_END();
}
