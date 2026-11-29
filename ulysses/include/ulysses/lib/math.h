#ifndef ULYSSES_LIB_MATH
#define ULYSSES_LIB_MATH

#include <stddef.h>

/** @brief Standard gravitational acceleration in meters per second squared */
#define GRAVITY_MPS2 (9.80665f)

/** @brief PI */
#define PI (3.141592653589793f)

/** @brief Number of elements in a statically sized array */
#define ARRAY_LEN(array) (sizeof(array) / sizeof((array)[0]))

static inline size_t min(size_t a, size_t b)
{
    return a < b ? a : b;
}

static inline size_t max(size_t a, size_t b)
{
    return a > b ? a : b;
}

static inline size_t clamp(size_t value, size_t lower, size_t upper)
{
    return max(lower, min(value, upper));
}

#endif // ULYSSES_LIB_MATH
