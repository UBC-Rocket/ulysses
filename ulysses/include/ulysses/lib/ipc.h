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
    _Atomic uint32_t timer_half_wraps; ///< Completed monotonic timer half-wraps
    _Atomic bool timer_ready;          ///< Set once the shared timestamp timer is started
};

#endif // ULYSSES_LIB_IPC
