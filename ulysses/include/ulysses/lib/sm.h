#ifndef ULYSSES_LIB_SM
#define ULYSSES_LIB_SM

#include <stdint.h>

struct sm_event {
    uint16_t id;      ///< Arbitrary identifier indicating the type of event dispatched
    void *parameters; ///< Arbitrary data to pass into the state
};

enum sm_transition_type {
    SM_TRANSITION_TYPE_HANDLED, ///< Internal transition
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
    const sm_state_action_fn_t entry;   ///< Ran when a transition enters this state, optional
    const sm_state_action_run_fn_t run; ///< Ran when this state receives an event
    const sm_state_action_fn_t exit;    ///< Ran when a transition exits this state, optional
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

/**
 * @brief Initializes an instance of a state machine
 *
 * Lifetime of the user data must be longer than that of the state machine.
 * 
 * @param[out] ctx Instance of the state machine to initialize
 * @param model Model of the state machine to initialize from
 * @param user_data Arbitrary data accessible in states
 * @return enum sm_status 
 */
enum sm_status sm_context_init(struct sm_context *ctx, const struct sm_model *model,
                               void *user_data);

/**
 * @brief Processes an external event
 *
 * Must not be called within the state machine receiving the event.
 * 
 * @param ctx State machine receiving the event
 * @param event Event to dispatch
 * @retval SM_STATUS_OK Continue processing events
 * @retval SM_STATUS_TERMINATE State machine has finished and no future events should be processed
 */
enum sm_status sm_process_event(struct sm_context *ctx, const struct sm_event *event);

/**
 * @brief Transition to another state
 * 
 * @param state State to transition to
 * @return struct sm_transition 
 */
static inline struct sm_transition sm_transition_to(const struct sm_state *state)
{
    return (struct sm_transition){
        .type = SM_TRANSITION_TYPE_TO_STATE,
        .args = {
            .to_state = state,
        },
    };
}

/**
 * @brief Handles the event without transitioning
 *
 * In UML state machine terms, this is an internal transition.
 * 
 * @return struct sm_transition 
 */
static inline struct sm_transition sm_transition_handled(void)
{
    return (struct sm_transition){
        .type = SM_TRANSITION_TYPE_HANDLED,
    };
}

/**
 * @brief Terminates the state machine
 *
 * Terminating the state machine skips all state exit actions.
 * 
 * @return struct sm_transition 
 */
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
