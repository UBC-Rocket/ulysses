#include "ulysses/lib/cobs.h"

#include <stddef.h>
#include <stdint.h>

#include "ulysses/lib/assert.h"

enum uls_status cobs_encode(const uint8_t *restrict data, uint32_t data_length,
                            uint8_t *restrict encoded, uint32_t capacity, uint32_t *encoded_length)
{
    ULYSSES_ASSERT(data != NULL || data_length == 0,
                   "cobs data must not be NULL for nonzero length");
    ULYSSES_ASSERT(encoded != NULL, "cobs encoded output must not be NULL");
    ULYSSES_ASSERT(encoded_length != NULL, "cobs encoded length output must not be NULL");

    if (capacity < cobs_max_encoded_length(data_length)) {
        return ULS_STATUS_NO_SPACE;
    }

    uint32_t code_offset = 0;
    uint32_t length = 1;
    uint8_t code = 1;

    for (uint32_t i = 0; i < data_length; i++) {
        if (code == 0xFF) {
            encoded[code_offset] = code;
            code_offset = length++;
            code = 1;
        }

        if (data[i] == 0) {
            encoded[code_offset] = code;
            code_offset = length++;
            code = 1;
        } else {
            encoded[length++] = data[i];
            code++;
        }
    }

    encoded[code_offset] = code;
    encoded[length++] = 0;
    *encoded_length = length;

    return ULS_STATUS_OK;
}

enum uls_status cobs_decode(const uint8_t *restrict encoded, uint32_t encoded_length,
                            uint8_t *restrict data, uint32_t capacity, uint32_t *data_length)
{
    ULYSSES_ASSERT(encoded != NULL || encoded_length == 0,
                   "cobs encoded input must not be NULL for nonzero length");
    ULYSSES_ASSERT(data != NULL || capacity == 0,
                   "cobs decoded output must not be NULL for nonzero capacity");
    ULYSSES_ASSERT(data_length != NULL, "cobs decoded length output must not be NULL");

    if (encoded_length < 2 || encoded[encoded_length - 1] != 0) {
        return ULS_STATUS_INVALID_INPUT;
    }

    uint32_t payload_length = encoded_length - 1;
    if (capacity < payload_length - 1) {
        return ULS_STATUS_NO_SPACE;
    }

    uint32_t offset = 0;
    uint32_t length = 0;

    while (offset < payload_length) {
        uint8_t code = encoded[offset++];
        if (code == 0) {
            return ULS_STATUS_INVALID_INPUT;
        }

        uint32_t block_length = code - 1;
        if (block_length > payload_length - offset) {
            return ULS_STATUS_INVALID_INPUT;
        }

        for (uint32_t i = 0; i < block_length; i++) {
            uint8_t byte = encoded[offset++];
            if (byte == 0) {
                return ULS_STATUS_INVALID_INPUT;
            }
            data[length++] = byte;
        }

        if (code < 0xFF && offset < payload_length) {
            data[length++] = 0;
        }
    }

    *data_length = length;

    return ULS_STATUS_OK;
}
