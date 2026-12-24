#ifndef ULYSSES_IO_TIMER_TIMER_H
#define ULYSSES_IO_TIMER_TIMER_H

#include <stdint.h>

#if defined(CORE_CM7)
#include "stm32h7xx_hal.h" // IWYU pragma: keep

/**
 * @brief Starts the shared monotonic timestamp timer on CM7
 *
 * Expects TIM5 configured as a 32-bit free-running 1 MHz up-counter with Period = 0xFFFFFFFF,
 * Output Compare channel 1 in timing mode (no output), and its NVIC interrupt enabled.
 * Keep @p handle valid while the timer is running.
 *
 * @param[in,out] handle Board-configured HAL timer handle for TIM5
 */
void io_timer_init_cm7(TIM_HandleTypeDef *handle);
#elif defined(CORE_CM4)
/**
 * @brief Waits until CM7 has initialized and started the shared timestamp timer
 */
void io_timer_init_cm4(void);
#endif

/**
 * @brief Reads elapsed microseconds from the shared monotonic timer
 *
 * Safe to call on both CM7 and CM4 from tasks and maskable interrupt handlers.
 *
 * @return Nondecreasing time in microseconds since the timer started.
 */
uint64_t io_timer_now_us(void);

#endif // ULYSSES_IO_TIMER_TIMER_H
