#ifndef ULYSSES_SVC_DEV_BUZZER_QMB09B05_BUZZER_QMB09B05_H
#define ULYSSES_SVC_DEV_BUZZER_QMB09B05_BUZZER_QMB09B05_H

#include <stdint.h>

#include "ulysses/io/pwm.h"
#include "ulysses/svc/dev/buzzer.h"

/** @brief Wiring of a QMB-09B-05 passive buzzer */
struct dev_buzzer_qmb09b05_config {
    /** @brief PWM timer the buzzer is connected to, set to 2.7 kHz, the resonant frequency */
    const io_pwm_dev_t *pwm;
    uint32_t channel; ///< Channel of the timer the buzzer is connected to
};

/**
 * @brief Initializes a QMB-09B-05 passive buzzer
 *
 * It starts with DEV_BUZZER_PATTERN_OFF.
 *
 * @param[out] buzzer Buzzer to initialize
 * @param config Wiring of the buzzer, must stay valid while the buzzer is used
 */
void dev_buzzer_qmb09b05_init(dev_buzzer_t *buzzer,
                              const struct dev_buzzer_qmb09b05_config *config);

#endif // ULYSSES_SVC_DEV_BUZZER_QMB09B05_BUZZER_QMB09B05_H
