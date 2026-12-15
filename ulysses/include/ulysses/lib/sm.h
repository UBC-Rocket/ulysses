#ifndef ULYSSES_LIB_SM
#define ULYSSES_LIB_SM

#include <stdint.h>

struct sm_event {
    uint16_t id;
    void *parameters;
};

enum sm_transition_type {
    SM_TRANSITION_TYPE_HANDLED, //< Internal transition
    SM_TRANSITION_TYPE_TO_STATE,
    SM_TRANSITION_TYPE_TERMINATE,
};

struct sm_transition {
    enum sm_transition_type type;

    union {
        const struct sm_state *to_state;
    } args;
};

typedef void (*sm_state_action_fn_t)(void *user_data);

typedef struct sm_transition (*sm_state_action_run_fn_t)(void *user_data,
                                                         const struct sm_event *event);

struct sm_state {
    const sm_state_action_fn_t entry;   //< Ran when a transition enters this state, optional
    const sm_state_action_run_fn_t run; //< Ran when this state receives an event
    const sm_state_action_fn_t exit;    //< Ran when a transition exits this state, optional
};

struct sm_model {
    const struct sm_state *states;
    uint32_t states_count;
    const struct sm_state *initial_state;
};

struct sm_context {
    void *user_data;
    const struct sm_model *model;
    const struct sm_state *state;
};

enum sm_status {
    SM_STATUS_OK,
    SM_STATUS_TERMINATE,
};

enum sm_status sm_context_init(struct sm_context *ctx, const struct sm_model *model,
                               void *user_data);

enum sm_status sm_process_event(struct sm_context *ctx, const struct sm_event *event);

static inline struct sm_transition sm_transition_to(const struct sm_state *state)
{
    return (struct sm_transition){
        .type = SM_TRANSITION_TYPE_TO_STATE,
        .args =
            {
                .to_state = state,
            },
    };
}

static inline struct sm_transition sm_transition_handled(void)
{
    return (struct sm_transition){
        .type = SM_TRANSITION_TYPE_HANDLED,
    };
}

static inline struct sm_transition sm_transition_terminate(void)
{
    return (struct sm_transition){
        .type = SM_TRANSITION_TYPE_TERMINATE,
    };
}

#define SM_DEFINE_STATE(entry_fn, run_fn, exit_fn) \
    {                                              \
        .entry = (entry_fn),                       \
        .run = (run_fn),                           \
        .exit = (exit_fn),                         \
    }

#endif // ULYSSES_LIB_SM
