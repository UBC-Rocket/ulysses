#ifndef ULYSSES_IO_PWM_STM32_PWM_STM32_H
#define ULYSSES_IO_PWM_STM32_PWM_STM32_H

#include <stdint.h>

#include "stm32h7xx_hal.h" // IWYU pragma: keep

#include "ulysses/io/pwm.h"

#include "pwm/pwm.h"

// STM32 wiring of a PWM timer
struct io_pwm_stm32_config {
    TIM_HandleTypeDef *hw_handle; ///< HAL timer handle
    uint32_t clock_hz;            ///< Timer input clock in Hz
    uint32_t freq_hz;             ///< PWM frequency in Hz, shared by all channels of the timer
};

/**
 * @brief Initializes a PWM timer on an STM32 and sets its frequency
 *
 * The timer channels must already be configured for PWM. They stay stopped until
 * io_pwm_start() is called.
 *
 * @param dev Timer to initialize
 * @param config Wiring of the timer, must stay valid while the timer is used
 */
void io_pwm_stm32_init(io_pwm_dev_t *dev, const struct io_pwm_stm32_config *config);

#endif // ULYSSES_IO_PWM_STM32_PWM_STM32_H
