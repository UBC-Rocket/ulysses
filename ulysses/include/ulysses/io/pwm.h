#ifndef ULYSSES_IO_PWM
#define ULYSSES_IO_PWM

#include <stdint.h>

#include "ulysses/status.h"

/** @brief PWM timer, whose channels share one frequency */
typedef struct io_pwm_dev io_pwm_dev_t;

/**
 * @brief Starts a PWM channel
 *
 * @param dev Timer of the channel
 * @param channel Channel number, starting from 1, must not be running
 * @param duty_pct Duty cycle in percent, from 0 to 100
 *
 * @return ULS_STATUS_ERROR if the timer has no such channel
 */
enum uls_status io_pwm_start(const io_pwm_dev_t *dev, uint32_t channel, uint8_t duty_pct);

/**
 * @brief Stops a PWM channel
 *
 * @param dev Timer of the channel
 * @param channel Channel number, starting from 1
 *
 * @return ULS_STATUS_ERROR if the timer has no such channel
 */
enum uls_status io_pwm_stop(const io_pwm_dev_t *dev, uint32_t channel);

#endif // ULYSSES_IO_PWM
