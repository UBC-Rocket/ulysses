#ifndef ULYSSES_LIB_IPC
#define ULYSSES_LIB_IPC

#include <stdint.h>

#include "ulysses/lib/ringbuf/spsc.h"
#include "ulysses/lib/seqlock.h"

/**
 * @brief Shared IPC channels
 *
 * Add SPSC_RING_STORAGE(type, capacity) and SEQLOCK_STORAGE(type) members here.
 */
struct ipc_shared {
    uint32_t reserved; ///< Placeholder until channels are added (C11 forbids empty structs)
};

#endif // ULYSSES_LIB_IPC
