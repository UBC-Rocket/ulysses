#ifndef ULYSSES_LIB_MATH
#define ULYSSES_LIB_MATH

#include <stdint.h>

/** @brief Standard gravitational acceleration in meters per second squared */
#define GRAVITY_MPS2 (9.80665f)

/** @brief PI */
#define PI (3.141592653589793f)

/** @brief Number of elements in a statically sized array */
#define ARRAY_LEN(array) (sizeof(array) / sizeof((array)[0]))

static inline uint64_t min(uint64_t a, uint64_t b)
{
    return a < b ? a : b;
}

static inline uint64_t max(uint64_t a, uint64_t b)
{
    return a > b ? a : b;
}

static inline uint64_t clamp(uint64_t value, uint64_t lower, uint64_t upper)
{
    return max(lower, min(value, upper));
}

#endif // ULYSSES_LIB_MATH
