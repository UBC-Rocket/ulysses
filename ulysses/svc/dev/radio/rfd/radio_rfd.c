#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "ulysses/io/uart.h"
#include "ulysses/lib/assert.h"
#include "ulysses/lib/buffer.h"
#include "ulysses/lib/checksum/crc.h"
#include "ulysses/lib/cobs.h"
#include "ulysses/status.h"
#include "ulysses/svc/dev/radio.h"

#include "dev/radio/radio.h"
#include "dev/radio/rfd/radio_rfd.h"

static void on_uart_transmit(enum uls_status status, void *user_data)
{
    struct dev_radio_rfd_data *data = user_data;
    dev_radio_transmit_cb_t cb = data->transmit_cb;
    void *cb_user_data = data->transmit_user_data;

    data->transmit_busy = false;

    if (cb != NULL) {
        cb(status, cb_user_data);
    }
}

static enum uls_status decode_frame(const uint8_t *wire, uint32_t wire_length, uint8_t *data,
                                    uint32_t capacity, uint32_t *length)
{
    uint8_t frame[DEV_RADIO_RFD_MAX_WIRE_SIZE - 2];
    uint32_t frame_length = 0;
    enum uls_status status = cobs_decode(wire, wire_length, frame, sizeof(frame), &frame_length);
    if (status != ULS_STATUS_OK || frame_length < DEV_RADIO_RFD_CRC_SIZE + 1 ||
        frame_length > DEV_RADIO_RFD_MAX_FRAME_SIZE)
    {
        return ULS_STATUS_INVALID_INPUT;
    }

    uint32_t data_length = frame_length - DEV_RADIO_RFD_CRC_SIZE;
    uint16_t expected_crc = checksum_crc16_ccitt_false(frame, data_length);
    uint16_t received_crc = buffer_read_uint16_le(&frame[data_length]);
    if (received_crc != expected_crc) {
        return ULS_STATUS_INVALID_INPUT;
    }

    if (capacity < data_length) {
        return ULS_STATUS_NO_SPACE;
    }

    memcpy(data, frame, data_length);
    *length = data_length;
    return ULS_STATUS_OK;
}

// Preconditions are checked by the radio device layer.
static void rfd_set_transmit_cb(dev_radio_t *radio, dev_radio_transmit_cb_t cb, void *user_data)
{
    struct dev_radio_rfd_data *data = radio->data;
    data->transmit_user_data = user_data;
    data->transmit_cb = cb;
}

static void rfd_set_receive_cb(dev_radio_t *radio, dev_radio_receive_cb_t cb, void *user_data)
{
    const struct dev_radio_rfd_config *config = radio->config;
    io_uart_set_receive_cb(config->uart, cb, user_data);
}

static enum uls_status rfd_start_receive(dev_radio_t *radio)
{
    const struct dev_radio_rfd_config *config = radio->config;
    struct dev_radio_rfd_data *data = radio->data;

    enum uls_status status = io_uart_receive_continuous(config->uart, data->receive_dma_buffer,
                                                        sizeof(data->receive_dma_buffer));
    if (status == ULS_STATUS_OK) {
        data->receive_read_index = 0;
    }
    return status;
}

static enum uls_status rfd_transmit(dev_radio_t *radio, const uint8_t *data, uint32_t length)
{
    const struct dev_radio_rfd_config *config = radio->config;
    struct dev_radio_rfd_data *rfd_data = radio->data;

    if (length > DEV_RADIO_RFD_MAX_DATA_SIZE) {
        return ULS_STATUS_NO_SPACE;
    }
    if (rfd_data->transmit_busy) {
        return ULS_STATUS_BUSY;
    }
    rfd_data->transmit_busy = true;

    uint8_t frame[DEV_RADIO_RFD_MAX_FRAME_SIZE];
    memcpy(frame, data, length);
    buffer_write_uint16_le(&frame[length], checksum_crc16_ccitt_false(data, length));

    uint32_t wire_length = 0;
    (void)cobs_encode(frame, length + DEV_RADIO_RFD_CRC_SIZE, rfd_data->transmit_wire,
                      sizeof(rfd_data->transmit_wire), &wire_length);

    enum uls_status status =
        io_uart_transmit_async(config->uart, rfd_data->transmit_wire, wire_length);
    if (status != ULS_STATUS_OK) {
        rfd_data->transmit_busy = false;
    }
    return status;
}

// Copies the next 0-delimited wire frame into wire[]; returns its length or 0 if incomplete.
static uint32_t read_wire_frame(struct dev_radio_rfd_data *rfd_data, uint16_t write_pos,
                                uint8_t *wire, uint32_t capacity)
{
    uint16_t index = rfd_data->receive_read_index;
    uint32_t length = 0;

    while (index != write_pos) {
        uint8_t byte = rfd_data->receive_dma_buffer[index];
        index = (index + 1) % sizeof(rfd_data->receive_dma_buffer);

        if (length < capacity) {
            wire[length] = byte;
        }
        length++;

        if (byte == 0) {
            rfd_data->receive_read_index = index;
            if (length > 1 && length <= capacity) {
                return length;
            }
            length = 0;
        }
    }

    return 0;
}

static enum uls_status rfd_read_message(dev_radio_t *radio, uint8_t *data, uint32_t capacity,
                                        uint32_t *length)
{
    const struct dev_radio_rfd_config *config = radio->config;
    struct dev_radio_rfd_data *rfd_data = radio->data;

    uint16_t write_pos = 0;
    if (io_uart_get_receive_position(config->uart, &write_pos) != ULS_STATUS_OK) {
        enum uls_status status = rfd_start_receive(radio);
        return status == ULS_STATUS_OK ? ULS_STATUS_NOT_READY : status;
    }

    uint8_t wire[DEV_RADIO_RFD_MAX_WIRE_SIZE];
    uint32_t wire_length;
    while ((wire_length = read_wire_frame(rfd_data, write_pos, wire, sizeof(wire))) > 0) {
        enum uls_status status = decode_frame(wire, wire_length, data, capacity, length);
        if (status != ULS_STATUS_INVALID_INPUT) {
            return status;
        }
    }

    return ULS_STATUS_NOT_READY;
}

static const struct dev_radio_ops rfd_ops = {
    .set_transmit_cb = rfd_set_transmit_cb,
    .set_receive_cb = rfd_set_receive_cb,
    .start_receive = rfd_start_receive,
    .transmit = rfd_transmit,
    .read_message = rfd_read_message,
};

void dev_radio_rfd_init(dev_radio_t *radio, const struct dev_radio_rfd_config *config,
                        struct dev_radio_rfd_data *data)
{
    ULYSSES_ASSERT(radio != NULL, "Radio must not be NULL");
    ULYSSES_ASSERT(config != NULL, "RFD radio config must not be NULL");
    ULYSSES_ASSERT(data != NULL, "RFD radio data must not be NULL");

    memset(data, 0, sizeof(*data));

    io_uart_set_transmit_cb(config->uart, on_uart_transmit, data);
    io_uart_set_receive_cb(config->uart, NULL, NULL);

    radio->config = config;
    radio->data = data;
    radio->ops = &rfd_ops;
}
