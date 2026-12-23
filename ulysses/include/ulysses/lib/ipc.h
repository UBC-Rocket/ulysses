#ifndef ULYSSES_LIB_IPC
#define ULYSSES_LIB_IPC

#include <stdatomic.h>
#include <stdbool.h>
#include <stdint.h>

#include "ulysses/lib/seqlock.h"

/**
 * @brief Shared IPC channels
 *
 * Add SPSC_RING_STORAGE(type, capacity) and SEQLOCK_STORAGE(type) members here.
 */
struct ipc_shared {
    SEQLOCK_STORAGE(uint64_t) timer_anchor_us; ///< Monotonic timestamp anchor [us] (CM7 writer)
    _Atomic bool timer_ready;                  ///< Set by CM7 once TIM5 is started
};

#endif // ULYSSES_LIB_IPC
