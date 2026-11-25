#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "ulysses/lib/assert.h"
#include "ulysses/svc/dev/buzzer.h"

#include "dev/buzzer/buzzer.h"

#define ARRAY_LEN(array) (sizeof(array) / sizeof((array)[0]))

struct pattern {
    uint32_t on_ms;  ///< Time on per beep, 0 for always off
    uint32_t off_ms; ///< Time off per beep, 0 for always on
};

static const struct pattern PATTERNS[] = {
    [DEV_BUZZER_PATTERN_OFF] = {.on_ms = 0, .off_ms = 1000},
    [DEV_BUZZER_PATTERN_ON] = {.on_ms = 1000, .off_ms = 0},
    [DEV_BUZZER_PATTERN_ARMED] = {.on_ms = 500, .off_ms = 500},
};

static void set_sound(dev_buzzer_t *buzzer, bool on, uint32_t now_ms)
{
    buzzer->change_ms = now_ms;

    // Implementations may not allow turning on a sound that is already on
    if (on == buzzer->on) {
        return;
    }

    buzzer->on = on;

    if (on) {
        buzzer->ops->on(buzzer);
    } else {
        buzzer->ops->off(buzzer);
    }
}

void dev_buzzer_set_pattern(dev_buzzer_t *buzzer, enum dev_buzzer_pattern pattern, uint32_t now_ms)
{
    ULYSSES_ASSERT(buzzer != NULL, "Buzzer must be non NULL");
    ULYSSES_ASSERT(buzzer->ops != NULL, "Buzzer must be initialized");
    ULYSSES_ASSERT((size_t)pattern < ARRAY_LEN(PATTERNS), "Buzzer pattern must be valid");

    buzzer->pattern = pattern;
    set_sound(buzzer, PATTERNS[pattern].on_ms > 0, now_ms);
}

void dev_buzzer_update(dev_buzzer_t *buzzer, uint32_t now_ms)
{
    ULYSSES_ASSERT(buzzer != NULL, "Buzzer must be non NULL");
    ULYSSES_ASSERT(buzzer->ops != NULL, "Buzzer must be initialized");

    const struct pattern *pattern = &PATTERNS[buzzer->pattern];
    // Always on and always off patterns never change
    if (pattern->on_ms == 0 || pattern->off_ms == 0) {
        return;
    }

    uint32_t duration_ms;
    if (buzzer->on) {
        duration_ms = pattern->on_ms;
    } else {
        duration_ms = pattern->off_ms;
    }

    if (now_ms - buzzer->change_ms < duration_ms) {
        return;
    }

    set_sound(buzzer, !buzzer->on, now_ms);
}
