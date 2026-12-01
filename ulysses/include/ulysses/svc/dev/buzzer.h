#ifndef ULYSSES_SVC_DEV_BUZZER
#define ULYSSES_SVC_DEV_BUZZER

#include <stdint.h>

/** @brief Buzzer, initialized by an implementation-specific init function */
typedef struct dev_buzzer dev_buzzer_t;

/** @brief Beep pattern of a buzzer */
enum dev_buzzer_pattern {
    DEV_BUZZER_PATTERN_OFF,   ///< Always off
    DEV_BUZZER_PATTERN_ON,    ///< Always on
    DEV_BUZZER_PATTERN_ARMED, ///< On for 0.5 s, then off for 0.5 s
};

/**
 * @brief Starts playing a beep pattern from the beginning
 *
 * @param buzzer Non-NULL initialized buzzer
 * @param pattern Pattern to play
 * @param now_ms Current time in milliseconds
 */
void dev_buzzer_set_pattern(dev_buzzer_t *buzzer, enum dev_buzzer_pattern pattern, uint32_t now_ms);

/**
 * @brief Moves the beep pattern forward
 *
 * Call periodically. The buzzer changes at most once per call.
 *
 * @param buzzer Non-NULL initialized buzzer
 * @param now_ms Current time in milliseconds
 */
void dev_buzzer_update(dev_buzzer_t *buzzer, uint32_t now_ms);

#endif // ULYSSES_SVC_DEV_BUZZER
