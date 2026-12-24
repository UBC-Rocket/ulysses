#ifndef ULYSSES_LIB_RINGBUF_SPSC
#define ULYSSES_LIB_RINGBUF_SPSC

#include <assert.h>
#include <stdatomic.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "ulysses/lib/assert.h"
#include "ulysses/lib/math.h"
#include "ulysses/status.h"

/**
 * @brief Inline anonymous struct for a fixed-capacity lock-free SPSC ring buffer
 *
 * Must remain naturally aligned (do not embed in a packed struct).
 *
 * @param type Element type
 * @param capacity Number of elements (compile-time power of two <= 2^31)
 */
#define SPSC_RING_STORAGE(type, capacity)                                           \
    struct {                                                                        \
        static_assert(((capacity) > 0) && (((capacity) & ((capacity) - 1)) == 0) && \
                          ((capacity) <= 0x80000000),                               \
                      "SPSC ring capacity must be a power of two <= 2^31");         \
        _Atomic uint32_t head;                                                      \
        _Atomic uint32_t tail;                                                      \
        type items[capacity];                                                       \
    }

/**
 * @brief Resets the ring buffer indices to zero (empty); leaves items untouched
 *
 * Call once before concurrent access. @p storage_ptr is evaluated multiple times;
 * do not pass an expression with side effects.
 *
 * @param[out] storage_ptr Pointer to an SPSC_RING_STORAGE(type, capacity)
 */
#define SPSC_INIT(storage_ptr) spsc_internal_init(&(storage_ptr)->head, &(storage_ptr)->tail)

/**
 * @brief Lock-free single-producer push
 *
 * Single producer only (do not call concurrently). @p storage_ptr is evaluated
 * multiple times; do not pass an expression with side effects.
 *
 * @param[in,out] storage_ptr Pointer to an SPSC_RING_STORAGE(type, capacity)
 * @param item_ptr Pointer to the element to push
 * @retval ULS_STATUS_OK Element pushed
 * @retval ULS_STATUS_NO_SPACE Ring buffer is full
 */
#define SPSC_PUSH(storage_ptr, item_ptr)                                                 \
    spsc_internal_push(&(storage_ptr)->head, &(storage_ptr)->tail, (storage_ptr)->items, \
                       ARRAY_LEN((storage_ptr)->items), sizeof((storage_ptr)->items[0]), \
                       (/* type-check */ 1 ? (item_ptr) : &(storage_ptr)->items[0]))

/**
 * @brief Lock-free single-consumer pop
 *
 * Single consumer only (do not call concurrently). @p storage_ptr is evaluated
 * multiple times; do not pass an expression with side effects. On
 * ULS_STATUS_NOT_READY, *@p item_ptr is left untouched.
 *
 * @param[in,out] storage_ptr Pointer to an SPSC_RING_STORAGE(type, capacity)
 * @param[out] item_ptr Destination for the popped element
 * @retval ULS_STATUS_OK Element popped
 * @retval ULS_STATUS_NOT_READY Ring buffer is empty
 */
#define SPSC_POP(storage_ptr, item_ptr)                                                 \
    spsc_internal_pop(&(storage_ptr)->head, &(storage_ptr)->tail, (storage_ptr)->items, \
                      ARRAY_LEN((storage_ptr)->items), sizeof((storage_ptr)->items[0]), \
                      (/* type-check */ 1 ? (item_ptr) : &(storage_ptr)->items[0]))

/** @cond INTERNAL */

// Internal implementation helpers; use SPSC_INIT / SPSC_PUSH / SPSC_POP instead.

static inline void spsc_internal_init(_Atomic uint32_t *head, _Atomic uint32_t *tail)
{
    ULYSSES_ASSERT(head != NULL, "spsc ring must not be NULL");
    ULYSSES_ASSERT(tail != NULL, "spsc tail must not be NULL");

    atomic_store_explicit(head, 0, memory_order_relaxed);
    atomic_store_explicit(tail, 0, memory_order_relaxed);
}

static inline enum uls_status spsc_internal_push(_Atomic uint32_t *head,
                                                 const _Atomic uint32_t *tail, void *items,
                                                 size_t capacity, size_t item_size,
                                                 const void *item)
{
    ULYSSES_ASSERT(head != NULL, "spsc ring must not be NULL");
    ULYSSES_ASSERT(tail != NULL, "spsc tail must not be NULL");
    ULYSSES_ASSERT(items != NULL, "spsc items must not be NULL");
    ULYSSES_ASSERT(item != NULL, "spsc item must not be NULL");

    uint32_t h = atomic_load_explicit(head, memory_order_relaxed);
    uint32_t t = atomic_load_explicit(tail, memory_order_acquire);

    if ((h - t) >= capacity) {
        return ULS_STATUS_NO_SPACE;
    }

    uint8_t *base = items;
    size_t slot = h & (capacity - 1);
    memcpy(base + slot * item_size, item, item_size);

    atomic_store_explicit(head, h + 1, memory_order_release);
    return ULS_STATUS_OK;
}

static inline enum uls_status spsc_internal_pop(const _Atomic uint32_t *head,
                                                _Atomic uint32_t *tail, const void *items,
                                                size_t capacity, size_t item_size, void *item)
{
    ULYSSES_ASSERT(head != NULL, "spsc ring must not be NULL");
    ULYSSES_ASSERT(tail != NULL, "spsc tail must not be NULL");
    ULYSSES_ASSERT(items != NULL, "spsc items must not be NULL");
    ULYSSES_ASSERT(item != NULL, "spsc item must not be NULL");

    uint32_t t = atomic_load_explicit(tail, memory_order_relaxed);
    uint32_t h = atomic_load_explicit(head, memory_order_acquire);

    if (h == t) {
        return ULS_STATUS_NOT_READY;
    }

    const uint8_t *base = items;
    size_t slot = t & (capacity - 1);
    memcpy(item, base + slot * item_size, item_size);

    atomic_store_explicit(tail, t + 1, memory_order_release);
    return ULS_STATUS_OK;
}

/** @endcond */

#endif // ULYSSES_LIB_RINGBUF_SPSC
