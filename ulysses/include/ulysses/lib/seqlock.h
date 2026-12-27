#ifndef ULYSSES_LIB_SEQLOCK
#define ULYSSES_LIB_SEQLOCK

#include <stdatomic.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "ulysses/lib/assert.h"
#include "ulysses/status.h"

/**
 * @brief Inline anonymous struct pairing a seqlock with its payload
 *
 * Must remain naturally aligned (do not embed in a packed struct).
 *
 * @param type Payload type
 */
#define SEQLOCK_STORAGE(type) \
    struct {                  \
        _Atomic uint32_t seq; \
        type value;           \
    }

/**
 * @brief Sets the sequence counter to zero; leaves payload untouched
 *
 * Call once before concurrent access; zero-initialize or SEQLOCK_WRITE before reading.
 *
 * @param[out] storage_ptr Pointer to a SEQLOCK_STORAGE(type)
 */
#define SEQLOCK_INIT(storage_ptr) \
    (seqlock_assert_nonnull(storage_ptr), seqlock_internal_init(&(storage_ptr)->seq))

/**
 * @brief Wait-free single-writer snapshot write
 *
 * Single writer only (do not call concurrently). @p storage_ptr is evaluated
 * multiple times; do not pass an expression with side effects.
 *
 * @param[in,out] storage_ptr Pointer to a SEQLOCK_STORAGE(type)
 * @param value_ptr Pointer to the value to write
 */
#define SEQLOCK_WRITE(storage_ptr, value_ptr)                           \
    (seqlock_assert_nonnull(storage_ptr),                               \
     seqlock_internal_write(&(storage_ptr)->seq, &(storage_ptr)->value, \
                            sizeof((storage_ptr)->value),               \
                            (/* type-check */ 1 ? (value_ptr) : &(storage_ptr)->value)))

/**
 * @brief Non-blocking SWMR snapshot read
 *
 * @p storage_ptr must be non-const and is evaluated multiple times; do not pass
 * an expression with side effects. On ULS_STATUS_BUSY, *@p value_ptr may contain
 * garbage and must be discarded.
 *
 * @param storage_ptr Pointer to a SEQLOCK_STORAGE(type)
 * @param[out] value_ptr Destination for the snapshot
 * @retval ULS_STATUS_OK Consistent snapshot copied
 * @retval ULS_STATUS_BUSY Concurrent write detected
 */
#define SEQLOCK_TRY_READ(storage_ptr, value_ptr)                           \
    (seqlock_assert_nonnull(storage_ptr),                                  \
     seqlock_internal_try_read(&(storage_ptr)->seq, &(storage_ptr)->value, \
                               sizeof((storage_ptr)->value),               \
                               (/* type-check */ 1 ? (value_ptr) : &(storage_ptr)->value)))

/** @cond INTERNAL */

// Internal implementation helpers; use SEQLOCK_INIT / SEQLOCK_WRITE / SEQLOCK_TRY_READ instead.

static inline void seqlock_assert_nonnull(void *ptr)
{
    ULYSSES_ASSERT(ptr != NULL, "ptr must be non NULL");
}

static inline void seqlock_internal_init(_Atomic uint32_t *seq)
{
    atomic_store_explicit(seq, 0, memory_order_relaxed);
}

static inline void seqlock_internal_write(_Atomic uint32_t *seq, void *storage, size_t size,
                                          const void *value)
{
    ULYSSES_ASSERT(value != NULL, "seqlock value must not be NULL");

    uint32_t s = atomic_load_explicit(seq, memory_order_relaxed);
    atomic_store_explicit(seq, s + 1, memory_order_relaxed);
    atomic_thread_fence(memory_order_acq_rel);

    memcpy(storage, value, size);

    atomic_store_explicit(seq, s + 2, memory_order_release);
}

static inline enum uls_status seqlock_internal_try_read(const _Atomic uint32_t *seq,
                                                        const void *storage, size_t size,
                                                        void *value)
{
    ULYSSES_ASSERT(value != NULL, "seqlock value must not be NULL");

    uint32_t s1 = atomic_load_explicit(seq, memory_order_acquire);
    if ((s1 & 1) != 0) {
        return ULS_STATUS_BUSY;
    }

    memcpy(value, storage, size);

    atomic_thread_fence(memory_order_acquire);
    uint32_t s2 = atomic_load_explicit(seq, memory_order_relaxed);

    return (s1 == s2) ? ULS_STATUS_OK : ULS_STATUS_BUSY;
}

/** @endcond */

#endif // ULYSSES_LIB_SEQLOCK
