#ifndef ULYSSES_IO_TIMER_TIMER_H
#define ULYSSES_IO_TIMER_TIMER_H

#include "stm32h7xx_hal.h" // IWYU pragma: keep

#include "ulysses/io/timer.h"

struct io_timer {
    TIM_TypeDef *instance;        ///< Timer registers
    volatile uint32_t wrap_count; ///< Counter wraps
};

struct io_timer_stm32_config {
    TIM_HandleTypeDef *hw_handle; ///< Board-configured HAL timer handle
};

/**
 * @brief Starts a timestamp timer using an initialized STM32 timer handle
 *
 * Configure a 32-bit free-running 1 MHz up-counter with a reload value of 0x7fffffff and enable
 * its IRQ in the NVIC. Keep the handle valid while the timer is in use. Call once before reading
 * timestamps. The update interrupt must be serviced at least once per wrap.
 * Its preemption priority must be at least as high as any interrupt that reads the timer.
 * Timestamps are valid for fewer than 2^32 hardware counter wraps.
 *
 * @param[out] timer Timer device to initialize
 * @param config STM32 timer configuration
 */
void io_timer_stm32_init(io_timer_t *timer, const struct io_timer_stm32_config *config);

#endif // ULYSSES_IO_TIMER_TIMER_H
