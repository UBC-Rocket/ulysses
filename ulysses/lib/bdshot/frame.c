#include "ulysses/lib/bdshot/frame.h"

#include <stddef.h>

#include "ulysses/lib/bdshot/protocol.h"

#include "ulysses/lib/conversion.h"
#include "ulysses/lib/assert.h"

#define GCR_SYMBOL_MASK (0x1F)
#define GCR_SYMBOL_BITS (5)
#define GCR_NULL (0xFF)

// clang-format off: clang-format is not good at formatting large tables
static const uint8_t GCR_DECODE_TABLE[32] = {
    GCR_NULL, GCR_NULL, GCR_NULL, GCR_NULL, GCR_NULL, GCR_NULL, GCR_NULL, GCR_NULL,
    GCR_NULL, 0x09,     0x0A,     0x0B,     GCR_NULL, 0x0D,     0x0E,     0x0F,
    GCR_NULL, GCR_NULL, 0x02,     0x03,     GCR_NULL, 0x05,     0x06,     0x07,
    GCR_NULL, 0x00,     0x08,     0x01,     GCR_NULL, 0x04,     0x0C,     GCR_NULL,
};
// clang-format on

static bool convert_to_frame_throttle(uint16_t *frame_throttle, uint16_t throttle);
static void bdshot_frame_pack(uint16_t *frame, uint16_t data, bool request_telemetry);

static uint8_t bdshot_frame_get_checksum(uint16_t frame);
static uint8_t bdshot_frame_get_erpm_exponent(uint16_t frame);
static uint16_t bdshot_frame_get_erpm_mantissa(uint16_t frame);

static bool convert_to_frame_throttle(uint16_t *frame_throttle, uint16_t throttle)
{
    if (throttle >= (BDSHOT_MAX_THROTTLE - BDSHOT_MIN_THROTTLE + 1)) {
        return false;
    }

    *frame_throttle = throttle + BDSHOT_MIN_THROTTLE;

    return true;
}

static void bdshot_frame_pack(uint16_t *frame, uint16_t data, bool request_telemetry)
{
    uint8_t bdshot_telemetry = request_telemetry ? 1 : 0;

    *frame = 0x0000;

    *frame |= (data << BDSHOT_PAYLOAD_SHIFT) & BDSHOT_PAYLOAD_MASK;
    *frame |= (bdshot_telemetry << BDSHOT_TELEMETRY_SHIFT) & BDSHOT_TELEMETRY_MASK;
    *frame |= (bdshot_frame_checksum(*frame) << BDSHOT_CHECKSUM_SHIFT) & BDSHOT_CHECKSUM_MASK;
}

static uint8_t bdshot_frame_get_checksum(uint16_t frame)
{
    return (frame & BDSHOT_CHECKSUM_MASK) >> BDSHOT_CHECKSUM_SHIFT;
}

static uint8_t bdshot_frame_get_erpm_exponent(uint16_t frame)
{
    return (frame & BDSHOT_ERPM_EXPONENT_MASK) >> BDSHOT_ERPM_EXPONENT_SHIFT;
}

static uint16_t bdshot_frame_get_erpm_mantissa(uint16_t frame)
{
    return (frame & BDSHOT_ERPM_MANTISSA_MASK) >> BDSHOT_ERPM_MANTISSA_SHIFT;
}

bool bdshot_frame_pack_throttle(uint16_t *frame, uint16_t throttle, bool request_telemetry)
{
    ULYSSES_ASSERT(frame != NULL, "Must provide out pointer for packed frame");

    uint16_t frame_throttle = 0;

    if (!convert_to_frame_throttle(&frame_throttle, throttle)) {
        return false;
    }

    bdshot_frame_pack(frame, frame_throttle, request_telemetry);

    return true;
}

bool bdshot_frame_pack_command(uint16_t *frame, enum bdshot_command command, bool request_telemetry)
{
    ULYSSES_ASSERT(frame != NULL, "Must provide out pointer for packed frame");

    bdshot_frame_pack(frame, command, request_telemetry);

    return true;
}

uint8_t bdshot_frame_checksum(uint16_t frame)
{
    // Checksum is calculated over the throttle and telemetry bits
    frame >>= BDSHOT_CHECKSUM_BITS;

    uint8_t checksum = frame ^ (frame >> 4) ^ (frame >> 8);

    // Bidirectional DShot uses the inverse of the normal DShot checksum
    return (~checksum) & BDSHOT_CHECKSUM_MASK;
}

enum bdshot_decode_status bdshot_frame_decode_from_wire(uint16_t *frame, uint32_t wire_frame)
{
    ULYSSES_ASSERT(frame != NULL, "Must provide out pointer for decoded frame");

    enum bdshot_decode_status status = BDSHOT_DECODE_STATUS_OK;

    uint32_t gcr_frame = (wire_frame ^ (wire_frame >> 1)) & BDSHOT_TELEMETRY_GCR_MASK;

    *frame = 0x0000;

    // Decode the GCR frame by mapping each 5-bit symbol in the 20-bit encoded
    // frame to its corresponding 4-bit nibble
    for (uint8_t i = 0; i < sizeof(uint16_t) * 2; i++) {
        // Iterate from MSb to LSb in groups of 5 bits
        uint8_t shift = 15 - (i * GCR_SYMBOL_BITS);

        uint8_t symbol = (gcr_frame >> shift) & GCR_SYMBOL_MASK;
        uint8_t nibble = GCR_DECODE_TABLE[symbol];

        if (nibble != GCR_NULL) {
            *frame = (*frame << 4) | nibble;
        } else {
            status = BDSHOT_DECODE_INVALID_WIRE;
            break;
        }
    }

    if (status == BDSHOT_DECODE_STATUS_OK) {
        // Documentation based on the original Brushless Whoop article (https://brushlesswhoop.com/dshot-and-bidirectional-dshot/)
        // such as Betaflight, incorrectly states that the checksum for an eRPM telemetry frame
        // is uninverted. If you look at actual ESC responses and existing BDShot implementations,
        // the eRPM frame checksum is inverted.
        uint8_t received_checksum = bdshot_frame_get_checksum(*frame);
        uint8_t expected_checksum = bdshot_frame_checksum(*frame);

        if (received_checksum != expected_checksum) {
            status = BDSHOT_DECODE_STATUS_CHECKSUM_MISMATCH;
        }
    }

    return status;
}

bool bdshot_frame_is_edt(uint16_t frame)
{
    // See: https://github.com/bird-sanctuary/extended-dshot-telemetry
    return (frame & 0xF000) != 0 && (frame & 0x1000) == 0;
}

float bdshot_frame_calculate_rpm(uint16_t frame, uint8_t motor_pole_count)
{
    ULYSSES_ASSERT(motor_pole_count != 0, "Cannot have a motor with 0 poles");

    uint8_t exponent = bdshot_frame_get_erpm_exponent(frame);
    uint16_t mantissa = bdshot_frame_get_erpm_mantissa(frame);

    float erpm = 0;

    if (mantissa == 0) {
        // Avoid division by 0 in the general calculation
        erpm = 0;
    } else if (exponent == 0x7 && mantissa == 0x1FF) {
        // All ones for eRPM data is equivalent to 0 eRPM
        erpm = 0;
    } else {
        uint32_t period_us = (uint32_t)mantissa << (uint32_t)exponent;

        erpm = minutes_to_us(1.0f) / (float)period_us;
    }

    return (erpm / motor_pole_count) * 2.0f;
}
