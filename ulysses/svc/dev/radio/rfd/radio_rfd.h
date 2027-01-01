#ifndef ULYSSES_SVC_DEV_RADIO_RFD_RADIO_RFD_H
#define ULYSSES_SVC_DEV_RADIO_RFD_RADIO_RFD_H

#include <stdbool.h>
#include <stdint.h>

#include "ulysses/io/uart.h"
#include "ulysses/svc/dev/radio.h"

#define DEV_RADIO_RFD_MAX_DATA_SIZE (256)
#define DEV_RADIO_RFD_CRC_SIZE (2)
#define DEV_RADIO_RFD_MAX_FRAME_SIZE (DEV_RADIO_RFD_MAX_DATA_SIZE + DEV_RADIO_RFD_CRC_SIZE)
#define DEV_RADIO_RFD_MAX_WIRE_SIZE \
    (DEV_RADIO_RFD_MAX_FRAME_SIZE + DEV_RADIO_RFD_MAX_FRAME_SIZE / 254 + 2)
#define DEV_RADIO_RFD_RX_BUFFER_SIZE (1024)

/** @brief Wiring of an RFD900x radio */
struct dev_radio_rfd_config {
    const io_uart_dev_t *uart; ///< DMA continuous-receive UART with 0 match character
};

/** @brief State of an RFD900x radio, filled in by dev_radio_rfd_init() */
struct dev_radio_rfd_data {
    uint8_t transmit_wire[DEV_RADIO_RFD_MAX_WIRE_SIZE];
    volatile bool transmit_busy;
    volatile dev_radio_transmit_cb_t transmit_cb;
    void *volatile transmit_user_data;

    uint8_t receive_dma_buffer[DEV_RADIO_RFD_RX_BUFFER_SIZE];
    uint16_t receive_read_index;
};

/**
 * @brief Initializes an RFD900x radio
 *
 * Frames messages as `cobs_encode(data || crc16_ccitt_false_le)` with a trailing 0 delimiter.
 * Call dev_radio_set_receive_cb() if needed, then dev_radio_start_receive() to begin receiving.
 *
 * @param[out] radio Radio to initialize
 * @param config Radio wiring, must stay valid while in use
 * @param[out] data Static radio state in DMA-reachable RAM, must stay valid while in use
 */
void dev_radio_rfd_init(dev_radio_t *radio, const struct dev_radio_rfd_config *config,
                        struct dev_radio_rfd_data *data);

#endif // ULYSSES_SVC_DEV_RADIO_RFD_RADIO_RFD_H
