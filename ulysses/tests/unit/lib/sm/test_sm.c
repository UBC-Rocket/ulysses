#include "unity.h"

#include "ulysses/lib/math.h"
#include "ulysses/lib/sm.h"

#define MAX_TRACE_LENGTH (8)

enum test_states {
    STATE_TARGET,
    STATE_INITIAL,
    STATE_IDLE,
    STATE_COUNT,
};

enum test_events {
    EVENT_HANDLE,
    EVENT_TRANSITION,
    EVENT_SELF_TRANSITION,
    EVENT_IDLE,
    EVENT_TERMINATE,
};

enum trace_actions {
    TRACE_ENTER_INITIAL,
    TRACE_EXIT_INITIAL,
    TRACE_ENTER_TARGET,
    TRACE_HANDLE,
};

struct test_data {
    enum trace_actions trace[MAX_TRACE_LENGTH];
    size_t trace_length;
};

static struct sm_context context;
static struct test_data data;
static const struct sm_state states[STATE_COUNT];

static void record(struct test_data *test, enum trace_actions action)
{
    TEST_ASSERT_TRUE(test->trace_length < ARRAY_LEN(test->trace));
    test->trace[test->trace_length++] = action;
}

static void assert_trace(const enum trace_actions *expected, size_t expected_length)
{
    TEST_ASSERT_EQUAL_UINT(expected_length, data.trace_length);

    for (size_t i = 0; i < expected_length; i++) {
        TEST_ASSERT_EQUAL_INT(expected[i], data.trace[i]);
    }
}

static void enter_initial(void *user_data)
{
    record(user_data, TRACE_ENTER_INITIAL);
}

static void exit_initial(void *user_data)
{
    record(user_data, TRACE_EXIT_INITIAL);
}

static void enter_target(void *user_data)
{
    record(user_data, TRACE_ENTER_TARGET);
}

static struct sm_transition run_initial(void *user_data, const struct sm_event *event)
{
    record(user_data, TRACE_HANDLE);

    switch (event->id) {
    case EVENT_HANDLE:
        *(uint16_t *)event->parameters = event->id;
        return sm_transition_handled();
    case EVENT_TRANSITION:
        return sm_transition_to(&states[STATE_TARGET]);
    case EVENT_SELF_TRANSITION:
        return sm_transition_to(&states[STATE_INITIAL]);
    case EVENT_IDLE:
        return sm_transition_to(&states[STATE_IDLE]);
    case EVENT_TERMINATE:
        return sm_transition_terminate();
    default:
        return sm_transition_handled();
    }
}

static struct sm_transition run_in_place(void *user_data, const struct sm_event *event)
{
    (void)event;
    record(user_data, TRACE_HANDLE);
    return sm_transition_handled();
}

static const struct sm_state states[STATE_COUNT] = {
    [STATE_TARGET] = SM_DEFINE_STATE(enter_target, run_in_place, NULL),
    [STATE_INITIAL] = SM_DEFINE_STATE(enter_initial, run_initial, exit_initial),
    [STATE_IDLE] = SM_DEFINE_STATE(NULL, run_in_place, NULL),
};

static const struct sm_model model = {
    .states = states,
    .states_count = STATE_COUNT,
    .initial_state = &states[STATE_INITIAL],
};

void setUp(void)
{
    data.trace_length = 0;
    TEST_ASSERT_EQUAL_INT(SM_STATUS_OK, sm_context_init(&context, &model, &data));
}

void tearDown(void)
{
}

void test_init_enters_initial_state(void)
{
    TEST_ASSERT_EQUAL_PTR(model.initial_state, context.state);
    const enum trace_actions expected[] = {
        TRACE_ENTER_INITIAL,
    };
    assert_trace(expected, ARRAY_LEN(expected));
}

void test_handled_event_stays_in_state(void)
{
    uint16_t payload = UINT16_MAX;
    const struct sm_event event = {.id = EVENT_HANDLE, .parameters = &payload};
    TEST_ASSERT_EQUAL_INT(SM_STATUS_OK, sm_process_event(&context, &event));
    TEST_ASSERT_EQUAL_UINT16(EVENT_HANDLE, payload);
    TEST_ASSERT_EQUAL_PTR(model.initial_state, context.state);
    const enum trace_actions expected[] = {
        TRACE_ENTER_INITIAL,
        TRACE_HANDLE,
    };
    assert_trace(expected, ARRAY_LEN(expected));
}

void test_transition_exits_source_then_enters_target(void)
{
    const struct sm_event event = {.id = EVENT_TRANSITION};
    TEST_ASSERT_EQUAL_INT(SM_STATUS_OK, sm_process_event(&context, &event));
    TEST_ASSERT_EQUAL_PTR(&states[STATE_TARGET], context.state);
    const enum trace_actions expected[] = {
        TRACE_ENTER_INITIAL,
        TRACE_HANDLE,
        TRACE_EXIT_INITIAL,
        TRACE_ENTER_TARGET,
    };
    assert_trace(expected, ARRAY_LEN(expected));
}

void test_self_transition_exits_and_reenters_state(void)
{
    const struct sm_event event = {.id = EVENT_SELF_TRANSITION};
    TEST_ASSERT_EQUAL_INT(SM_STATUS_OK, sm_process_event(&context, &event));
    TEST_ASSERT_EQUAL_PTR(model.initial_state, context.state);
    const enum trace_actions expected[] = {
        TRACE_ENTER_INITIAL,
        TRACE_HANDLE,
        TRACE_EXIT_INITIAL,
        TRACE_ENTER_INITIAL,
    };
    assert_trace(expected, ARRAY_LEN(expected));
}

void test_state_without_entry_or_exit_can_receive_events(void)
{
    const struct sm_event idle_event = {.id = EVENT_IDLE};
    const struct sm_event transition_event = {.id = EVENT_TRANSITION};
    TEST_ASSERT_EQUAL_INT(SM_STATUS_OK, sm_process_event(&context, &idle_event));
    TEST_ASSERT_EQUAL_INT(SM_STATUS_OK, sm_process_event(&context, &transition_event));
    TEST_ASSERT_EQUAL_PTR(&states[STATE_IDLE], context.state);
    const enum trace_actions expected[] = {
        TRACE_ENTER_INITIAL,
        TRACE_HANDLE,
        TRACE_EXIT_INITIAL,
        TRACE_HANDLE,
    };
    assert_trace(expected, ARRAY_LEN(expected));
}

void test_termination_stops_dispatch_without_exiting(void)
{
    const struct sm_event terminate_event = {.id = EVENT_TERMINATE};
    const struct sm_event transition_event = {.id = EVENT_TRANSITION};
    TEST_ASSERT_EQUAL_INT(SM_STATUS_TERMINATE, sm_process_event(&context, &terminate_event));
    TEST_ASSERT_NULL(context.state);
    TEST_ASSERT_EQUAL_INT(SM_STATUS_TERMINATE, sm_process_event(&context, &transition_event));
    const enum trace_actions expected[] = {
        TRACE_ENTER_INITIAL,
        TRACE_HANDLE,
    };
    assert_trace(expected, ARRAY_LEN(expected));
}

int main(void)
{
    UNITY_BEGIN();

    RUN_TEST(test_init_enters_initial_state);
    RUN_TEST(test_handled_event_stays_in_state);
    RUN_TEST(test_transition_exits_source_then_enters_target);
    RUN_TEST(test_self_transition_exits_and_reenters_state);
    RUN_TEST(test_state_without_entry_or_exit_can_receive_events);
    RUN_TEST(test_termination_stops_dispatch_without_exiting);

    return UNITY_END();
}
