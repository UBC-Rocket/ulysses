#ifndef ULYSSES_SVC_DEV_BUZZER_BUZZER_H
#define ULYSSES_SVC_DEV_BUZZER_BUZZER_H

#include <stdbool.h>
#include <stdint.h>

#include "ulysses/svc/dev/buzzer.h"

// Implementation-specific functions that turn the sound on and off
typedef void (*dev_buzzer_on_fn_t)(const dev_buzzer_t *buzzer);
typedef void (*dev_buzzer_off_fn_t)(const dev_buzzer_t *buzzer);

struct dev_buzzer_ops {
    dev_buzzer_on_fn_t on;   ///< Implementation-specific on function
    dev_buzzer_off_fn_t off; ///< Implementation-specific off function
};

struct dev_buzzer {
    const void *config;               ///< Implementation-specific configuration
    const struct dev_buzzer_ops *ops; ///< Implementation-specific functions
    enum dev_buzzer_pattern pattern;  ///< Current pattern
    bool on;                          ///< Sound is on
    uint32_t change_ms;               ///< Time the sound last turned on or off
};

#endif // ULYSSES_SVC_DEV_BUZZER_BUZZER_H
