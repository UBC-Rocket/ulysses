#ifndef ULYSSES_CONVERSION
#define ULYSSES_CONVERSION

#include <stddef.h>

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
    return degrees * (3.141592653589793f / 180.0f);
}

#endif // ULYSSES_CONVERSION
