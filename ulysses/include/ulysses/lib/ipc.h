#ifndef ULYSSES_LIB_IPC
#define ULYSSES_LIB_IPC

#include <stdatomic.h>
#include <stdbool.h>
#include <stdint.h>

/**
 * @brief Shared IPC channels
 *
 * Add SPSC_RING_STORAGE(type, capacity) and SEQLOCK_STORAGE(type) members here.
 */
struct ipc_shared {
    _Atomic uint32_t timer_half_wraps; ///< Completed 2^31 us half-wraps of TIM5 (CM7 writer)
    _Atomic bool timer_ready;          ///< Set by CM7 once TIM5 is started
};

#endif // ULYSSES_LIB_IPC
