#ifndef ULYSSES_IO_TIMER_TIMER_H
#define ULYSSES_IO_TIMER_TIMER_H

#include <stdint.h>

#include "ulysses/lib/ipc.h"

#if defined(CORE_CM7)
#include "stm32h7xx_hal.h" // IWYU pragma: keep

/**
 * @brief Starts the shared monotonic timestamp timer on CM7
 *
 * Expects TIM5 configured as a 32-bit free-running 1 MHz up-counter with Period = 0xFFFFFFFF,
 * Output Compare channel 1 in timing mode (no output), and its NVIC interrupt enabled.
 * Keep @p handle and @p ipc valid while the timer is running.
 *
 * @param[in,out] handle Board-configured HAL timer handle for TIM5
 * @param[in,out] ipc Shared SRAM4 timer IPC state
 */
void io_timer_init_cm7(TIM_HandleTypeDef *handle, struct ipc_timer *ipc);
#elif defined(CORE_CM4)
/**
 * @brief Waits until CM7 has initialized and started the shared timestamp timer
 *
 * Keep @p ipc valid while the timer is in use.
 *
 * @param ipc Shared SRAM4 timer IPC state
 */
void io_timer_init_cm4(struct ipc_timer *ipc);
#endif

/**
 * @brief Reads elapsed microseconds from the shared monotonic timer
 *
 * Lock-free and safe to call on both CM7 and CM4 from tasks and interrupt handlers.
 *
 * @return Nondecreasing time in microseconds since the timer started.
 */
uint64_t io_timer_now_us(void);

#endif // ULYSSES_IO_TIMER_TIMER_H
