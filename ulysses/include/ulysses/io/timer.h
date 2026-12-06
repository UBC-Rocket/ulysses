#ifndef ULYSSES_IO_TIMER
#define ULYSSES_IO_TIMER

#include <stdint.h>

/** @brief Monotonic timer device */
typedef struct io_timer io_timer_t;

/**
 * @brief Reads elapsed time from a running monotonic timer
 *
 * May be called from tasks and maskable interrupt handlers.
 *
 * @param timer Initialized and started timer
 * @return Nondecreasing time in microseconds since the timer started.
 */
uint64_t io_timer_now_us(const io_timer_t *timer);

#endif // ULYSSES_IO_TIMER
