#ifndef ULYSSES_LIB_COBS
#define ULYSSES_LIB_COBS

#include <stdint.h>

#include "ulysses/status.h"

/**
 * @brief Size the output buffer for cobs_encode(), including the trailing 0 delimiter.
 *
 * Handles @p data_length == 0 (an empty input encodes as `{1, 0}`).
 *
 * @param data_length Unencoded data byte count
 * @return Minimum capacity in bytes, including worst-case COBS overhead and the 0 delimiter
 */
static inline uint32_t cobs_max_encoded_length(uint32_t data_length)
{
    return data_length + data_length / 254 + 2;
}

/**
 * @brief Encode a byte buffer as a 0-delimited COBS frame.
 *
 * Writes COBS-encoded bytes containing no 0 bytes followed by a single trailing 0 frame delimiter.
 * An empty input (@p data_length == 0) encodes to `{1, 0}`.
 *
 * @param data Input buffer. May be NULL when @p data_length is zero.
 * @param data_length Number of input bytes
 * @param[out] encoded Encoded frame on success, ending with 0
 * @param capacity Output buffer capacity in bytes. Use cobs_max_encoded_length() to size the
 *                 buffer.
 * @param[out] encoded_length Number of encoded bytes on success, including the 0 delimiter
 * @retval ULS_STATUS_OK Encoding succeeded
 * @retval ULS_STATUS_NO_SPACE Output buffer is too small. Both outputs stay untouched.
 */
enum uls_status cobs_encode(const uint8_t *restrict data, uint32_t data_length,
                            uint8_t *restrict encoded, uint32_t capacity, uint32_t *encoded_length);

/**
 * @brief Decode a 0-delimited COBS frame.
 *
 * @param encoded Encoded frame ending with 0. May be NULL when @p encoded_length is zero.
 * @param encoded_length Number of encoded bytes, including the trailing 0 delimiter
 * @param[out] data Decoded bytes on success. May be NULL when @p capacity is zero.
 * @param capacity Output buffer capacity in bytes. For a valid frame, use @p encoded_length minus 2
 *                 to fit any decoded output.
 * @param[out] data_length Number of decoded bytes on success
 * @retval ULS_STATUS_OK Decoding succeeded
 * @retval ULS_STATUS_NO_SPACE Output buffer is too small. Both outputs stay untouched.
 * @retval ULS_STATUS_INVALID_INPUT Frame is too short, missing the trailing 0 delimiter, contains
 *                                  an embedded 0 byte, or is truncated. Malformed input can leave
 *                                  partial data. Length stays untouched.
 */
enum uls_status cobs_decode(const uint8_t *restrict encoded, uint32_t encoded_length,
                            uint8_t *restrict data, uint32_t capacity, uint32_t *data_length);

#endif // ULYSSES_LIB_COBS
