#include "ulysses/lib/sm.h"

#include <stdbool.h>
#include <stddef.h>

#include "ulysses/lib/assert.h"

static bool sm_model_contains_state(const struct sm_model *model, const struct sm_state *state)
{
    bool found = false;

    for (uint32_t i = 0; i < model->states_count; i++) {
        if (state == &model->states[i]) {
            found = true;
            break;
        }
    }

    return found;
}

static bool sm_model_states_is_valid(const struct sm_model *model)
{
    bool valid = true;

    for (uint32_t i = 0; i < model->states_count; i++) {
        if (model->states[i].run == NULL) {
            valid = false;
            break;
        }
    }

    return valid;
}

enum sm_status sm_context_init(struct sm_context *ctx, const struct sm_model *model,
                               void *user_data)
{
    ULYSSES_ASSERT(ctx != NULL, "Missing context");
    ULYSSES_ASSERT(model != NULL && model->states != NULL, "Missing model");
    ULYSSES_ASSERT(sm_model_contains_state(model, model->initial_state),
                   "Initial state not in model");
    ULYSSES_ASSERT(sm_model_states_is_valid(model), "Some model states are invalid");

    ctx->model = model;
    ctx->user_data = user_data;
    ctx->state = model->initial_state;

    // Enter initial state
    if (ctx->state->entry != NULL) {
        ctx->state->entry(user_data);
    }

    return SM_STATUS_OK;
}

enum sm_status sm_process_event(struct sm_context *ctx, const struct sm_event *event)
{
    ULYSSES_ASSERT(ctx != NULL, "Missing context");
    ULYSSES_ASSERT(ctx->model != NULL, "Context not initialized");
    ULYSSES_ASSERT(event != NULL, "Must have event to process");

    enum sm_status status = SM_STATUS_OK;

    const struct sm_state *source = ctx->state;

    if (source == NULL) {
        status = SM_STATUS_TERMINATE;
    } else {
        struct sm_transition transition = source->run(ctx->user_data, event);

        switch (transition.type) {
        case SM_TRANSITION_TYPE_HANDLED: {
            break;
        }

        case SM_TRANSITION_TYPE_TO_STATE: {
            const struct sm_state *target = transition.args.to_state;

            ULYSSES_ASSERT(target != NULL, "Must have transition target");

            if (source->exit != NULL) {
                source->exit(ctx->user_data);
            }

            ctx->state = target;

            if (target->entry != NULL) {
                target->entry(ctx->user_data);
            }

            break;
        }

        case SM_TRANSITION_TYPE_TERMINATE: {
            ctx->state = NULL;
            status = SM_STATUS_TERMINATE;
            break;
        }

        default: {
            ULYSSES_ASSERT(false, "Invalid transition");
        }
        }
    }

    return status;
}
