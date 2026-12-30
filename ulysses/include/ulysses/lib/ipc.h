#ifndef ULYSSES_LIB_IPC
#define ULYSSES_LIB_IPC

#include <stdatomic.h>
#include <stdbool.h>
#include <stdint.h>

/** @brief Shared monotonic timestamp timer IPC state */
struct ipc_timer {
    _Atomic uint32_t half_wraps; ///< Completed monotonic timer half-wraps
    _Atomic bool ready;          ///< Set once the shared timestamp timer is started
};

/**
 * @brief Shared IPC channels
 *
 * Add SPSC_RING_STORAGE(type, capacity) and SEQLOCK_STORAGE(type) members here.
 */
struct ipc_shared {
    struct ipc_timer timer; ///< Shared monotonic timestamp timer state
};

#endif // ULYSSES_LIB_IPC
