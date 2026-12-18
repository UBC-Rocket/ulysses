#ifndef ULYSSES_LIB_BUFFER
#define ULYSSES_LIB_BUFFER

#include <assert.h>
#include <stdint.h>
#include <string.h>

static_assert(sizeof(float) == 4, "float must be 4 bytes wide");
static_assert(sizeof(double) == 8, "double must be 8 bytes wide");

/**
 * @brief Reads a unsigned 16-bit little-endian integer.
 *
 * @param data Pointer to 2 readable bytes.
 * @return The decoded value.
 */
static inline uint16_t buffer_read_uint16_le(const uint8_t *data)
{
    return data[0] | ((uint16_t)data[1] << 8);
}

/**
 * @brief Reads a unsigned 16-bit big-endian integer.
 *
 * @param data Pointer to 2 readable bytes.
 * @return The decoded value.
 */
static inline uint16_t buffer_read_uint16_be(const uint8_t *data)
{
    return ((uint16_t)data[0] << 8) | data[1];
}

/**
 * @brief Writes a unsigned 16-bit little-endian integer.
 *
 * @param[out] data Pointer to 2 writable bytes.
 * @param value The value to encode.
 */
static inline void buffer_write_uint16_le(uint8_t *data, uint16_t value)
{
    data[0] = value;
    data[1] = value >> 8;
}

/**
 * @brief Writes a unsigned 16-bit big-endian integer.
 *
 * @param[out] data Pointer to 2 writable bytes.
 * @param value The value to encode.
 */
static inline void buffer_write_uint16_be(uint8_t *data, uint16_t value)
{
    data[0] = value >> 8;
    data[1] = value;
}

/**
 * @brief Reads a unsigned 24-bit little-endian integer.
 *
 * @param data Pointer to 3 readable bytes.
 * @return The decoded value.
 */
static inline uint32_t buffer_read_uint24_le(const uint8_t *data)
{
    return data[0] | ((uint32_t)data[1] << 8) | ((uint32_t)data[2] << 16);
}

/**
 * @brief Reads a unsigned 24-bit big-endian integer.
 *
 * @param data Pointer to 3 readable bytes.
 * @return The decoded value.
 */
static inline uint32_t buffer_read_uint24_be(const uint8_t *data)
{
    return ((uint32_t)data[0] << 16) | ((uint32_t)data[1] << 8) | data[2];
}

/**
 * @brief Writes a unsigned 24-bit little-endian integer.
 *
 * @param[out] data Pointer to 3 writable bytes.
 * @param value The value to encode. Only the low 24 bits are written.
 */
static inline void buffer_write_uint24_le(uint8_t *data, uint32_t value)
{
    data[0] = value;
    data[1] = value >> 8;
    data[2] = value >> 16;
}

/**
 * @brief Writes a unsigned 24-bit big-endian integer.
 *
 * @param[out] data Pointer to 3 writable bytes.
 * @param value The value to encode. Only the low 24 bits are written.
 */
static inline void buffer_write_uint24_be(uint8_t *data, uint32_t value)
{
    data[0] = value >> 16;
    data[1] = value >> 8;
    data[2] = value;
}

/**
 * @brief Reads a unsigned 32-bit little-endian integer.
 *
 * @param data Pointer to 4 readable bytes.
 * @return The decoded value.
 */
static inline uint32_t buffer_read_uint32_le(const uint8_t *data)
{
    return data[0] | ((uint32_t)data[1] << 8) | ((uint32_t)data[2] << 16) |
           ((uint32_t)data[3] << 24);
}

/**
 * @brief Reads a unsigned 32-bit big-endian integer.
 *
 * @param data Pointer to 4 readable bytes.
 * @return The decoded value.
 */
static inline uint32_t buffer_read_uint32_be(const uint8_t *data)
{
    return ((uint32_t)data[0] << 24) | ((uint32_t)data[1] << 16) | ((uint32_t)data[2] << 8) |
           data[3];
}

/**
 * @brief Writes a unsigned 32-bit little-endian integer.
 *
 * @param[out] data Pointer to 4 writable bytes.
 * @param value The value to encode.
 */
static inline void buffer_write_uint32_le(uint8_t *data, uint32_t value)
{
    data[0] = value;
    data[1] = value >> 8;
    data[2] = value >> 16;
    data[3] = value >> 24;
}

/**
 * @brief Writes a unsigned 32-bit big-endian integer.
 *
 * @param[out] data Pointer to 4 writable bytes.
 * @param value The value to encode.
 */
static inline void buffer_write_uint32_be(uint8_t *data, uint32_t value)
{
    data[0] = value >> 24;
    data[1] = value >> 16;
    data[2] = value >> 8;
    data[3] = value;
}

/**
 * @brief Reads an unsigned 64-bit little-endian integer.
 * @param data Pointer to 8 readable bytes.
 * @return The decoded value.
 */
static inline uint64_t buffer_read_uint64_le(const uint8_t *data)
{
    return data[0] | ((uint64_t)data[1] << 8) | ((uint64_t)data[2] << 16) |
           ((uint64_t)data[3] << 24) | ((uint64_t)data[4] << 32) | ((uint64_t)data[5] << 40) |
           ((uint64_t)data[6] << 48) | ((uint64_t)data[7] << 56);
}

/**
 * @brief Reads an unsigned 64-bit big-endian integer.
 * @param data Pointer to 8 readable bytes.
 * @return The decoded value.
 */
static inline uint64_t buffer_read_uint64_be(const uint8_t *data)
{
    return ((uint64_t)data[0] << 56) | ((uint64_t)data[1] << 48) | ((uint64_t)data[2] << 40) |
           ((uint64_t)data[3] << 32) | ((uint64_t)data[4] << 24) | ((uint64_t)data[5] << 16) |
           ((uint64_t)data[6] << 8) | data[7];
}

/**
 * @brief Writes an unsigned 64-bit little-endian integer.
 * @param[out] data Pointer to 8 writable bytes.
 * @param value The value to encode.
 */
static inline void buffer_write_uint64_le(uint8_t *data, uint64_t value)
{
    data[0] = value;
    data[1] = value >> 8;
    data[2] = value >> 16;
    data[3] = value >> 24;
    data[4] = value >> 32;
    data[5] = value >> 40;
    data[6] = value >> 48;
    data[7] = value >> 56;
}

/**
 * @brief Writes an unsigned 64-bit big-endian integer.
 * @param[out] data Pointer to 8 writable bytes.
 * @param value The value to encode.
 */
static inline void buffer_write_uint64_be(uint8_t *data, uint64_t value)
{
    data[0] = value >> 56;
    data[1] = value >> 48;
    data[2] = value >> 40;
    data[3] = value >> 32;
    data[4] = value >> 24;
    data[5] = value >> 16;
    data[6] = value >> 8;
    data[7] = value;
}

/**
 * @brief Reads a signed 16-bit little-endian integer.
 *
 * @param data Pointer to 2 readable bytes.
 * @return The decoded value.
 */
static inline int16_t buffer_read_int16_le(const uint8_t *data)
{
    uint16_t value = buffer_read_uint16_le(data);
    return *(int16_t *)&value;
}

/**
 * @brief Reads a signed 16-bit big-endian integer.
 *
 * @param data Pointer to 2 readable bytes.
 * @return The decoded value.
 */
static inline int16_t buffer_read_int16_be(const uint8_t *data)
{
    uint16_t value = buffer_read_uint16_be(data);
    return *(int16_t *)&value;
}

/**
 * @brief Writes a signed 16-bit little-endian integer.
 *
 * @param[out] data Pointer to 2 writable bytes.
 * @param value The value to encode.
 */
static inline void buffer_write_int16_le(uint8_t *data, int16_t value)
{
    buffer_write_uint16_le(data, *(uint16_t *)&value);
}

/**
 * @brief Writes a signed 16-bit big-endian integer.
 *
 * @param[out] data Pointer to 2 writable bytes.
 * @param value The value to encode.
 */
static inline void buffer_write_int16_be(uint8_t *data, int16_t value)
{
    buffer_write_uint16_be(data, *(uint16_t *)&value);
}

/**
 * @brief Reads a signed 24-bit little-endian integer.
 *
 * @param data Pointer to 3 readable bytes.
 * @return The value sign-extended to 32 bits.
 */
static inline int32_t buffer_read_int24_le(const uint8_t *data)
{
    uint32_t value = buffer_read_uint24_le(data);
    // HACK: technically signed >> is implementation-defined behavior, but
    // gcc emits an extra instruction for the more correct
    // return (int32_t)(value ^ 0x800000) - 0x800000;
    // and the tests will catch if your compiler doesn't sign-extend anyways
    return (int32_t)(value << 8) >> 8;
}

/**
 * @brief Reads a signed 24-bit big-endian integer.
 *
 * @param data Pointer to 3 readable bytes.
 * @return The value sign-extended to 32 bits.
 */
static inline int32_t buffer_read_int24_be(const uint8_t *data)
{
    uint32_t value = buffer_read_uint24_be(data);
    // HACK: see buffer_read_int24_le
    return (int32_t)(value << 8) >> 8;
}

/**
 * @brief Writes a signed 24-bit little-endian integer.
 *
 * @param[out] data Pointer to 3 writable bytes.
 * @param value The value to encode. Only the low 24 bits are written.
 */
static inline void buffer_write_int24_le(uint8_t *data, int32_t value)
{
    buffer_write_uint24_le(data, *(uint32_t *)&value);
}

/**
 * @brief Writes a signed 24-bit big-endian integer.
 *
 * @param[out] data Pointer to 3 writable bytes.
 * @param value The value to encode. Only the low 24 bits are written.
 */
static inline void buffer_write_int24_be(uint8_t *data, int32_t value)
{
    buffer_write_uint24_be(data, *(uint32_t *)&value);
}

/**
 * @brief Reads a signed 32-bit little-endian integer.
 *
 * @param data Pointer to 4 readable bytes.
 * @return The decoded value.
 */
static inline int32_t buffer_read_int32_le(const uint8_t *data)
{
    uint32_t value = buffer_read_uint32_le(data);
    return *(int32_t *)&value;
}

/**
 * @brief Reads a signed 32-bit big-endian integer.
 *
 * @param data Pointer to 4 readable bytes.
 * @return The decoded value.
 */
static inline int32_t buffer_read_int32_be(const uint8_t *data)
{
    uint32_t value = buffer_read_uint32_be(data);
    return *(int32_t *)&value;
}

/**
 * @brief Writes a signed 32-bit little-endian integer.
 *
 * @param[out] data Pointer to 4 writable bytes.
 * @param value The value to encode.
 */
static inline void buffer_write_int32_le(uint8_t *data, int32_t value)
{
    buffer_write_uint32_le(data, *(uint32_t *)&value);
}

/**
 * @brief Writes a signed 32-bit big-endian integer.
 *
 * @param[out] data Pointer to 4 writable bytes.
 * @param value The value to encode.
 */
static inline void buffer_write_int32_be(uint8_t *data, int32_t value)
{
    buffer_write_uint32_be(data, *(uint32_t *)&value);
}

/**
 * @brief Reads a signed 64-bit little-endian integer.
 * @param data Pointer to 8 readable bytes.
 * @return The decoded value.
 */
static inline int64_t buffer_read_int64_le(const uint8_t *data)
{
    uint64_t value = buffer_read_uint64_le(data);
    return *(int64_t *)&value;
}

/**
 * @brief Reads a signed 64-bit big-endian integer.
 * @param data Pointer to 8 readable bytes.
 * @return The decoded value.
 */
static inline int64_t buffer_read_int64_be(const uint8_t *data)
{
    uint64_t value = buffer_read_uint64_be(data);
    return *(int64_t *)&value;
}

/**
 * @brief Writes a signed 64-bit little-endian integer.
 * @param[out] data Pointer to 8 writable bytes.
 * @param value The value to encode.
 */
static inline void buffer_write_int64_le(uint8_t *data, int64_t value)
{
    buffer_write_uint64_le(data, value);
}

/**
 * @brief Writes a signed 64-bit big-endian integer.
 * @param[out] data Pointer to 8 writable bytes.
 * @param value The value to encode.
 */
static inline void buffer_write_int64_be(uint8_t *data, int64_t value)
{
    buffer_write_uint64_be(data, value);
}

/**
 * @brief Reads a 32-bit IEEE 754 little-endian float.
 *
 * @param data Pointer to 4 readable bytes.
 * @return The decoded value.
 */
static inline float buffer_read_float_le(const uint8_t *data)
{
    uint32_t bits = buffer_read_uint32_le(data);
    float value;
    memcpy(&value, &bits, sizeof(value));
    return value;
}

/**
 * @brief Reads a 32-bit IEEE 754 big-endian float.
 *
 * @param data Pointer to 4 readable bytes.
 * @return The decoded value.
 */
static inline float buffer_read_float_be(const uint8_t *data)
{
    uint32_t bits = buffer_read_uint32_be(data);
    float value;
    memcpy(&value, &bits, sizeof(value));
    return value;
}

/**
 * @brief Writes a 32-bit IEEE 754 little-endian float.
 *
 * @param[out] data Pointer to 4 writable bytes.
 * @param value The value to encode.
 */
static inline void buffer_write_float_le(uint8_t *data, float value)
{
    uint32_t bits;
    memcpy(&bits, &value, sizeof(bits));
    buffer_write_uint32_le(data, bits);
}

/**
 * @brief Writes a 32-bit IEEE 754 big-endian float.
 *
 * @param[out] data Pointer to 4 writable bytes.
 * @param value The value to encode.
 */
static inline void buffer_write_float_be(uint8_t *data, float value)
{
    uint32_t bits;
    memcpy(&bits, &value, sizeof(bits));
    buffer_write_uint32_be(data, bits);
}

/**
 * @brief Reads a 64-bit IEEE 754 little-endian double.
 *
 * @param data Pointer to 8 readable bytes.
 * @return The decoded value.
 */
static inline double buffer_read_double_le(const uint8_t *data)
{
    uint64_t bits = buffer_read_uint64_le(data);
    double value;
    memcpy(&value, &bits, sizeof(value));
    return value;
}

/**
 * @brief Reads a 64-bit IEEE 754 big-endian double.
 *
 * @param data Pointer to 8 readable bytes.
 * @return The decoded value.
 */
static inline double buffer_read_double_be(const uint8_t *data)
{
    uint64_t bits = buffer_read_uint64_be(data);
    double value;
    memcpy(&value, &bits, sizeof(value));
    return value;
}

/**
 * @brief Writes a 64-bit IEEE 754 little-endian double.
 *
 * @param[out] data Pointer to 8 writable bytes.
 * @param value The value to encode.
 */
static inline void buffer_write_double_le(uint8_t *data, double value)
{
    uint64_t bits;
    memcpy(&bits, &value, sizeof(bits));
    buffer_write_uint64_le(data, bits);
}

/**
 * @brief Writes a 64-bit IEEE 754 big-endian double.
 *
 * @param[out] data Pointer to 8 writable bytes.
 * @param value The value to encode.
 */
static inline void buffer_write_double_be(uint8_t *data, double value)
{
    uint64_t bits;
    memcpy(&bits, &value, sizeof(bits));
    buffer_write_uint64_be(data, bits);
}

/**
 * @brief Unpacks an unsigned 16-bit little-endian integer and advances the pointer by 2 bytes.
 *
 * @param[in,out] data Pointer to buffer cursor with at least 2 readable bytes.
 * @return The decoded value.
 */
static inline uint16_t buffer_unpack_uint16_le(const uint8_t **data)
{
    uint16_t value = buffer_read_uint16_le(*data);
    *data += 2;
    return value;
}

/**
 * @brief Unpacks an unsigned 16-bit big-endian integer and advances the pointer by 2 bytes.
 *
 * @param[in,out] data Pointer to buffer cursor with at least 2 readable bytes.
 * @return The decoded value.
 */
static inline uint16_t buffer_unpack_uint16_be(const uint8_t **data)
{
    uint16_t value = buffer_read_uint16_be(*data);
    *data += 2;
    return value;
}

/**
 * @brief Packs an unsigned 16-bit little-endian integer and advances the pointer by 2 bytes.
 *
 * @param[in,out] data Pointer to buffer cursor with at least 2 writable bytes.
 * @param value The value to encode.
 */
static inline void buffer_pack_uint16_le(uint8_t **data, uint16_t value)
{
    buffer_write_uint16_le(*data, value);
    *data += 2;
}

/**
 * @brief Packs an unsigned 16-bit big-endian integer and advances the pointer by 2 bytes.
 *
 * @param[in,out] data Pointer to buffer cursor with at least 2 writable bytes.
 * @param value The value to encode.
 */
static inline void buffer_pack_uint16_be(uint8_t **data, uint16_t value)
{
    buffer_write_uint16_be(*data, value);
    *data += 2;
}

/**
 * @brief Unpacks an unsigned 24-bit little-endian integer and advances the pointer by 3 bytes.
 *
 * @param[in,out] data Pointer to buffer cursor with at least 3 readable bytes.
 * @return The decoded value.
 */
static inline uint32_t buffer_unpack_uint24_le(const uint8_t **data)
{
    uint32_t value = buffer_read_uint24_le(*data);
    *data += 3;
    return value;
}

/**
 * @brief Unpacks an unsigned 24-bit big-endian integer and advances the pointer by 3 bytes.
 *
 * @param[in,out] data Pointer to buffer cursor with at least 3 readable bytes.
 * @return The decoded value.
 */
static inline uint32_t buffer_unpack_uint24_be(const uint8_t **data)
{
    uint32_t value = buffer_read_uint24_be(*data);
    *data += 3;
    return value;
}

/**
 * @brief Packs an unsigned 24-bit little-endian integer and advances the pointer by 3 bytes.
 *
 * @param[in,out] data Pointer to buffer cursor with at least 3 writable bytes.
 * @param value The value to encode. Only the low 24 bits are written.
 */
static inline void buffer_pack_uint24_le(uint8_t **data, uint32_t value)
{
    buffer_write_uint24_le(*data, value);
    *data += 3;
}

/**
 * @brief Packs an unsigned 24-bit big-endian integer and advances the pointer by 3 bytes.
 *
 * @param[in,out] data Pointer to buffer cursor with at least 3 writable bytes.
 * @param value The value to encode. Only the low 24 bits are written.
 */
static inline void buffer_pack_uint24_be(uint8_t **data, uint32_t value)
{
    buffer_write_uint24_be(*data, value);
    *data += 3;
}

/**
 * @brief Unpacks an unsigned 32-bit little-endian integer and advances the pointer by 4 bytes.
 *
 * @param[in,out] data Pointer to buffer cursor with at least 4 readable bytes.
 * @return The decoded value.
 */
static inline uint32_t buffer_unpack_uint32_le(const uint8_t **data)
{
    uint32_t value = buffer_read_uint32_le(*data);
    *data += 4;
    return value;
}

/**
 * @brief Unpacks an unsigned 32-bit big-endian integer and advances the pointer by 4 bytes.
 *
 * @param[in,out] data Pointer to buffer cursor with at least 4 readable bytes.
 * @return The decoded value.
 */
static inline uint32_t buffer_unpack_uint32_be(const uint8_t **data)
{
    uint32_t value = buffer_read_uint32_be(*data);
    *data += 4;
    return value;
}

/**
 * @brief Packs an unsigned 32-bit little-endian integer and advances the pointer by 4 bytes.
 *
 * @param[in,out] data Pointer to buffer cursor with at least 4 writable bytes.
 * @param value The value to encode.
 */
static inline void buffer_pack_uint32_le(uint8_t **data, uint32_t value)
{
    buffer_write_uint32_le(*data, value);
    *data += 4;
}

/**
 * @brief Packs an unsigned 32-bit big-endian integer and advances the pointer by 4 bytes.
 *
 * @param[in,out] data Pointer to buffer cursor with at least 4 writable bytes.
 * @param value The value to encode.
 */
static inline void buffer_pack_uint32_be(uint8_t **data, uint32_t value)
{
    buffer_write_uint32_be(*data, value);
    *data += 4;
}

/**
 * @brief Unpacks an unsigned 64-bit little-endian integer and advances the pointer by 8 bytes.
 *
 * @param[in,out] data Pointer to buffer cursor with at least 8 readable bytes.
 * @return The decoded value.
 */
static inline uint64_t buffer_unpack_uint64_le(const uint8_t **data)
{
    uint64_t value = buffer_read_uint64_le(*data);
    *data += 8;
    return value;
}

/**
 * @brief Unpacks an unsigned 64-bit big-endian integer and advances the pointer by 8 bytes.
 *
 * @param[in,out] data Pointer to buffer cursor with at least 8 readable bytes.
 * @return The decoded value.
 */
static inline uint64_t buffer_unpack_uint64_be(const uint8_t **data)
{
    uint64_t value = buffer_read_uint64_be(*data);
    *data += 8;
    return value;
}

/**
 * @brief Packs an unsigned 64-bit little-endian integer and advances the pointer by 8 bytes.
 *
 * @param[in,out] data Pointer to buffer cursor with at least 8 writable bytes.
 * @param value The value to encode.
 */
static inline void buffer_pack_uint64_le(uint8_t **data, uint64_t value)
{
    buffer_write_uint64_le(*data, value);
    *data += 8;
}

/**
 * @brief Packs an unsigned 64-bit big-endian integer and advances the pointer by 8 bytes.
 *
 * @param[in,out] data Pointer to buffer cursor with at least 8 writable bytes.
 * @param value The value to encode.
 */
static inline void buffer_pack_uint64_be(uint8_t **data, uint64_t value)
{
    buffer_write_uint64_be(*data, value);
    *data += 8;
}

/**
 * @brief Unpacks a signed 16-bit little-endian integer and advances the pointer by 2 bytes.
 *
 * @param[in,out] data Pointer to buffer cursor with at least 2 readable bytes.
 * @return The decoded value.
 */
static inline int16_t buffer_unpack_int16_le(const uint8_t **data)
{
    int16_t value = buffer_read_int16_le(*data);
    *data += 2;
    return value;
}

/**
 * @brief Unpacks a signed 16-bit big-endian integer and advances the pointer by 2 bytes.
 *
 * @param[in,out] data Pointer to buffer cursor with at least 2 readable bytes.
 * @return The decoded value.
 */
static inline int16_t buffer_unpack_int16_be(const uint8_t **data)
{
    int16_t value = buffer_read_int16_be(*data);
    *data += 2;
    return value;
}

/**
 * @brief Packs a signed 16-bit little-endian integer and advances the pointer by 2 bytes.
 *
 * @param[in,out] data Pointer to buffer cursor with at least 2 writable bytes.
 * @param value The value to encode.
 */
static inline void buffer_pack_int16_le(uint8_t **data, int16_t value)
{
    buffer_write_int16_le(*data, value);
    *data += 2;
}

/**
 * @brief Packs a signed 16-bit big-endian integer and advances the pointer by 2 bytes.
 *
 * @param[in,out] data Pointer to buffer cursor with at least 2 writable bytes.
 * @param value The value to encode.
 */
static inline void buffer_pack_int16_be(uint8_t **data, int16_t value)
{
    buffer_write_int16_be(*data, value);
    *data += 2;
}

/**
 * @brief Unpacks a signed 24-bit little-endian integer and advances the pointer by 3 bytes.
 *
 * @param[in,out] data Pointer to buffer cursor with at least 3 readable bytes.
 * @return The value sign-extended to 32 bits.
 */
static inline int32_t buffer_unpack_int24_le(const uint8_t **data)
{
    int32_t value = buffer_read_int24_le(*data);
    *data += 3;
    return value;
}

/**
 * @brief Unpacks a signed 24-bit big-endian integer and advances the pointer by 3 bytes.
 *
 * @param[in,out] data Pointer to buffer cursor with at least 3 readable bytes.
 * @return The value sign-extended to 32 bits.
 */
static inline int32_t buffer_unpack_int24_be(const uint8_t **data)
{
    int32_t value = buffer_read_int24_be(*data);
    *data += 3;
    return value;
}

/**
 * @brief Packs a signed 24-bit little-endian integer and advances the pointer by 3 bytes.
 *
 * @param[in,out] data Pointer to buffer cursor with at least 3 writable bytes.
 * @param value The value to encode. Only the low 24 bits are written.
 */
static inline void buffer_pack_int24_le(uint8_t **data, int32_t value)
{
    buffer_write_int24_le(*data, value);
    *data += 3;
}

/**
 * @brief Packs a signed 24-bit big-endian integer and advances the pointer by 3 bytes.
 *
 * @param[in,out] data Pointer to buffer cursor with at least 3 writable bytes.
 * @param value The value to encode. Only the low 24 bits are written.
 */
static inline void buffer_pack_int24_be(uint8_t **data, int32_t value)
{
    buffer_write_int24_be(*data, value);
    *data += 3;
}

/**
 * @brief Unpacks a signed 32-bit little-endian integer and advances the pointer by 4 bytes.
 *
 * @param[in,out] data Pointer to buffer cursor with at least 4 readable bytes.
 * @return The decoded value.
 */
static inline int32_t buffer_unpack_int32_le(const uint8_t **data)
{
    int32_t value = buffer_read_int32_le(*data);
    *data += 4;
    return value;
}

/**
 * @brief Unpacks a signed 32-bit big-endian integer and advances the pointer by 4 bytes.
 *
 * @param[in,out] data Pointer to buffer cursor with at least 4 readable bytes.
 * @return The decoded value.
 */
static inline int32_t buffer_unpack_int32_be(const uint8_t **data)
{
    int32_t value = buffer_read_int32_be(*data);
    *data += 4;
    return value;
}

/**
 * @brief Packs a signed 32-bit little-endian integer and advances the pointer by 4 bytes.
 *
 * @param[in,out] data Pointer to buffer cursor with at least 4 writable bytes.
 * @param value The value to encode.
 */
static inline void buffer_pack_int32_le(uint8_t **data, int32_t value)
{
    buffer_write_int32_le(*data, value);
    *data += 4;
}

/**
 * @brief Packs a signed 32-bit big-endian integer and advances the pointer by 4 bytes.
 *
 * @param[in,out] data Pointer to buffer cursor with at least 4 writable bytes.
 * @param value The value to encode.
 */
static inline void buffer_pack_int32_be(uint8_t **data, int32_t value)
{
    buffer_write_int32_be(*data, value);
    *data += 4;
}

/**
 * @brief Unpacks a signed 64-bit little-endian integer and advances the pointer by 8 bytes.
 *
 * @param[in,out] data Pointer to buffer cursor with at least 8 readable bytes.
 * @return The decoded value.
 */
static inline int64_t buffer_unpack_int64_le(const uint8_t **data)
{
    int64_t value = buffer_read_int64_le(*data);
    *data += 8;
    return value;
}

/**
 * @brief Unpacks a signed 64-bit big-endian integer and advances the pointer by 8 bytes.
 *
 * @param[in,out] data Pointer to buffer cursor with at least 8 readable bytes.
 * @return The decoded value.
 */
static inline int64_t buffer_unpack_int64_be(const uint8_t **data)
{
    int64_t value = buffer_read_int64_be(*data);
    *data += 8;
    return value;
}

/**
 * @brief Packs a signed 64-bit little-endian integer and advances the pointer by 8 bytes.
 *
 * @param[in,out] data Pointer to buffer cursor with at least 8 writable bytes.
 * @param value The value to encode.
 */
static inline void buffer_pack_int64_le(uint8_t **data, int64_t value)
{
    buffer_write_int64_le(*data, value);
    *data += 8;
}

/**
 * @brief Packs a signed 64-bit big-endian integer and advances the pointer by 8 bytes.
 *
 * @param[in,out] data Pointer to buffer cursor with at least 8 writable bytes.
 * @param value The value to encode.
 */
static inline void buffer_pack_int64_be(uint8_t **data, int64_t value)
{
    buffer_write_int64_be(*data, value);
    *data += 8;
}

/**
 * @brief Unpacks a 32-bit IEEE 754 little-endian float and advances the pointer by 4 bytes.
 *
 * @param[in,out] data Pointer to buffer cursor with at least 4 readable bytes.
 * @return The decoded value.
 */
static inline float buffer_unpack_float_le(const uint8_t **data)
{
    float value = buffer_read_float_le(*data);
    *data += 4;
    return value;
}

/**
 * @brief Unpacks a 32-bit IEEE 754 big-endian float and advances the pointer by 4 bytes.
 *
 * @param[in,out] data Pointer to buffer cursor with at least 4 readable bytes.
 * @return The decoded value.
 */
static inline float buffer_unpack_float_be(const uint8_t **data)
{
    float value = buffer_read_float_be(*data);
    *data += 4;
    return value;
}

/**
 * @brief Packs a 32-bit IEEE 754 little-endian float and advances the pointer by 4 bytes.
 *
 * @param[in,out] data Pointer to buffer cursor with at least 4 writable bytes.
 * @param value The value to encode.
 */
static inline void buffer_pack_float_le(uint8_t **data, float value)
{
    buffer_write_float_le(*data, value);
    *data += 4;
}

/**
 * @brief Packs a 32-bit IEEE 754 big-endian float and advances the pointer by 4 bytes.
 *
 * @param[in,out] data Pointer to buffer cursor with at least 4 writable bytes.
 * @param value The value to encode.
 */
static inline void buffer_pack_float_be(uint8_t **data, float value)
{
    buffer_write_float_be(*data, value);
    *data += 4;
}

/**
 * @brief Unpacks a 64-bit IEEE 754 little-endian double and advances the pointer by 8 bytes.
 *
 * @param[in,out] data Pointer to buffer cursor with at least 8 readable bytes.
 * @return The decoded value.
 */
static inline double buffer_unpack_double_le(const uint8_t **data)
{
    double value = buffer_read_double_le(*data);
    *data += 8;
    return value;
}

/**
 * @brief Unpacks a 64-bit IEEE 754 big-endian double and advances the pointer by 8 bytes.
 *
 * @param[in,out] data Pointer to buffer cursor with at least 8 readable bytes.
 * @return The decoded value.
 */
static inline double buffer_unpack_double_be(const uint8_t **data)
{
    double value = buffer_read_double_be(*data);
    *data += 8;
    return value;
}

/**
 * @brief Packs a 64-bit IEEE 754 little-endian double and advances the pointer by 8 bytes.
 *
 * @param[in,out] data Pointer to buffer cursor with at least 8 writable bytes.
 * @param value The value to encode.
 */
static inline void buffer_pack_double_le(uint8_t **data, double value)
{
    buffer_write_double_le(*data, value);
    *data += 8;
}

/**
 * @brief Packs a 64-bit IEEE 754 big-endian double and advances the pointer by 8 bytes.
 *
 * @param[in,out] data Pointer to buffer cursor with at least 8 writable bytes.
 * @param value The value to encode.
 */
static inline void buffer_pack_double_be(uint8_t **data, double value)
{
    buffer_write_double_be(*data, value);
    *data += 8;
}

#endif // ULYSSES_LIB_BUFFER
