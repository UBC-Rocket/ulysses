#ifndef ULYSSES_LIB_CONVERSION
#define ULYSSES_LIB_CONVERSION

#include <stddef.h>
#include "ulysses/lib/math.h"

/**
 * @brief Converts minutes to microseconds
 * 
 * @param minutes Minutes to convert
 *
 * @return Time in microseconds
 */
static inline float minutes_to_us(float minutes)
{
    return minutes * 60 * 1000000;
}

/**
 * @brief Converts degrees to radians
 *
 * @param degrees Angle in degrees
 *
 * @return Angle in radians
 */
static inline float deg_to_rad(float degrees)
{
    return degrees * (PI / 180.0f);
}

#endif // ULYSSES_LIB_CONVERSION
