#ifndef ULYSSES_SVC_DEV_GNSS_ZEDF9P04B_GNSS_ZEDF9P04B_H
#define ULYSSES_SVC_DEV_GNSS_ZEDF9P04B_GNSS_ZEDF9P04B_H

#include <stdatomic.h>
#include <stdbool.h>
#include <stdint.h>

#include "lwgps/lwgps.h"
#include "ulysses/io/gpio.h"
#include "ulysses/io/uart.h"
#include "ulysses/status.h"
#include "ulysses/svc/dev/gnss.h"

/// Receive buffer size; holds about 175 ms of back-to-back bytes at 115200 baud
#define DEV_GNSS_ZEDF9P04B_RX_BUFFER_SIZE (2048U)

/** @brief Wiring of a ZED-F9P-04B receiver */
struct dev_gnss_zedf9p04b_config {
    /** @brief Receiver UART1, NMEA output. DMA continuous receive mode with a '\n' match. */
    const io_uart_dev_t *uart;
    const io_uart_dev_t *correction_uart; ///< Receiver UART2, RTCM 3 input
    const io_gpio_dev_t *reset;           ///< RESET_N, active low
};

/** @brief State of a ZED-F9P-04B receiver, filled in by dev_gnss_zedf9p04b_init() */
struct dev_gnss_zedf9p04b_data {
    uint8_t rx_buffer[DEV_GNSS_ZEDF9P04B_RX_BUFFER_SIZE]; ///< Circular DMA receive buffer
    uint16_t read_index;                                  ///< Next byte in rx_buffer not yet parsed
    atomic_bool sentence_pending;  ///< A match character or receive error arrived
    lwgps_t parser;                ///< NMEA parser state
    bool gga_seen;                 ///< A GGA of the current epoch was parsed
    bool rmc_seen;                 ///< An RMC of the current epoch was parsed
    struct dev_gnss_sample sample; ///< Latest complete solution
    bool sample_ready;             ///< sample is newer than the last dev_gnss_get_sample()
};

/**
 * @brief Initializes a ZED-F9P-04B receiver and starts receiving NMEA
 *
 * The receiver must already be configured to output GGA and RMC on UART1 at the UART's baud rate
 * and to accept RTCM 3 on UART2. A sample is produced once both the GGA and the RMC of an epoch
 * are received. Supports one receiver, because the NMEA parser reports statements without context.
 *
 * @param[out] gnss Receiver to initialize
 * @param config Wiring of the receiver, must stay valid while the receiver is used
 * @param[out] data State of the receiver, must stay valid while the receiver is used. Use static
 *                  storage reachable by the UART's DMA controller.
 *
 * @return Status of starting reception
 */
enum uls_status dev_gnss_zedf9p04b_init(dev_gnss_t *gnss,
                                        const struct dev_gnss_zedf9p04b_config *config,
                                        struct dev_gnss_zedf9p04b_data *data);

#endif // ULYSSES_SVC_DEV_GNSS_ZEDF9P04B_GNSS_ZEDF9P04B_H
