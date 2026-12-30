#ifndef ULYSSES_IO_UART
#define ULYSSES_IO_UART

#include <stdint.h>

#include "ulysses/status.h"

/**
 * @brief UART object
 *
 * Calls that start transmit or receive operations on the same UART must be serialized.
 */
typedef struct io_uart_dev io_uart_dev_t;

/**
 * @brief UART asynchronous transmit callback type
 *
 * Called once in interrupt context after transmission stops. ULS_STATUS_OK means the last byte
 * has finished transmitting; ULS_STATUS_ERROR means transmission failed and partial data may have
 * been transmitted. The buffer may be reused when the callback runs.
 *
 * @param status Transmit result
 * @param user_data Context passed when registering the transmit callback
 */
typedef void (*io_uart_transmit_cb_t)(enum uls_status status, void *user_data);

/**
 * @brief UART asynchronous receive callback type
 *
 * For fixed-length reception, called once in interrupt context after reception stops.
 * ULS_STATUS_OK means all requested bytes were received. ULS_STATUS_ERROR means reception failed
 * and partial data may have been received. The buffer may be reused when the callback runs.
 *
 * For continuous reception, called in interrupt context with ULS_STATUS_OK each time the
 * configured match character is received, while reception keeps running. Called with ULS_STATUS_ERROR once if reception stops
 * on an error, after which reception must be restarted.
 *
 * @param status Receive result
 * @param user_data Context passed when registering the receive callback
 */
typedef void (*io_uart_receive_cb_t)(enum uls_status status, void *user_data);

/**
 * @brief Set or unset transmit callback
 *
 * Set the callback and context before starting a transmit and keep both unchanged until completion.
 *
 * @param uart Initialized UART object
 * @param cb Callback function, or NULL to disable transmit callbacks
 * @param user_data Context passed to cb. May be NULL.
 */
void io_uart_set_transmit_cb(const io_uart_dev_t *uart, io_uart_transmit_cb_t cb, void *user_data);

/**
 * @brief Set or unset receive callback
 *
 * Set the callback and context before starting a receive and keep both unchanged until completion.
 *
 * @param uart Initialized UART object
 * @param cb Callback function, or NULL to disable receive callbacks
 * @param user_data Context passed to cb. May be NULL.
 */
void io_uart_set_receive_cb(const io_uart_dev_t *uart, io_uart_receive_cb_t cb, void *user_data);

/**
 * @brief Transmits data synchronously
 *
 * A failed or timed-out transmit may have sent only part of the data.
 *
 * @param uart Initialized UART object
 * @param data Data to transmit
 * @param length Number of bytes to transmit
 * @param timeout_ms Timeout in milliseconds
 *
 * @retval ULS_STATUS_OK The transmit completed, or length was zero
 * @retval ULS_STATUS_BUSY A transmit is already in progress
 * @retval ULS_STATUS_TIMEOUT The transmit timed out
 * @retval ULS_STATUS_ERROR The transmit failed; some bytes may have been transmitted
 */
enum uls_status io_uart_transmit(const io_uart_dev_t *uart, const uint8_t *data, uint16_t length,
                                 uint32_t timeout_ms);

/**
 * @brief Receives data synchronously
 *
 * A failed or timed-out receive may have written part of the receive buffer.
 *
 * @param uart Initialized UART object in packet receive mode
 * @param[out] data Buffer to store received data
 * @param length Number of bytes to receive
 * @param timeout_ms Timeout in milliseconds
 *
 * @retval ULS_STATUS_OK The receive completed, or length was zero
 * @retval ULS_STATUS_BUSY A receive is already in progress
 * @retval ULS_STATUS_TIMEOUT The receive timed out
 * @retval ULS_STATUS_ERROR The receive failed; some bytes may have been received
 */
enum uls_status io_uart_receive(const io_uart_dev_t *uart, uint8_t *data, uint16_t length,
                                uint32_t timeout_ms);

/**
 * @brief Starts an asynchronous transmit operation
 *
 * Keep data valid and unchanged until the transmit callback runs. A zero length returns
 * ULS_STATUS_OK without starting a transmit or calling the callback. A failed start does not
 * call the callback. No timeout is applied to an asynchronous transmit.
 *
 * @param uart Initialized UART object
 * @param data Data to transmit
 * @param length Number of bytes to transmit
 *
 * @retval ULS_STATUS_OK The transmit was started, or length was zero
 * @retval ULS_STATUS_BUSY A transmit is already in progress
 * @retval ULS_STATUS_ERROR The transmit could not be started
 */
enum uls_status io_uart_transmit_async(const io_uart_dev_t *uart, const uint8_t *data,
                                       uint16_t length);

/**
 * @brief Starts an asynchronous fixed-length receive operation
 *
 * Keep data valid and do not access it until the receive callback runs. A zero length returns
 * ULS_STATUS_OK without starting a receive or calling the callback. A failed start does not
 * call the callback. No timeout is applied to an asynchronous receive.
 *
 * @param uart Initialized UART object in packet receive mode
 * @param[out] data Buffer to store received data
 * @param length Number of bytes to receive
 *
 * @retval ULS_STATUS_OK The receive was started, or length was zero
 * @retval ULS_STATUS_BUSY A receive is already in progress
 * @retval ULS_STATUS_ERROR The receive could not be started
 */
enum uls_status io_uart_receive_async(const io_uart_dev_t *uart, uint8_t *data, uint16_t length);

/**
 * @brief Starts continuous reception
 *
 * DMA mode only.
 *
 * @param uart Initialized UART object in DMA mode and continuous receive mode
 * @param[out] data Buffer to store received data
 * @param length Buffer capacity in bytes, greater than 0
 *
 * @retval ULS_STATUS_OK The continuous receive was started
 * @retval ULS_STATUS_BUSY A receive is already in progress
 * @retval ULS_STATUS_ERROR The continuous receive could not be started
 */
enum uls_status io_uart_receive_continuous(const io_uart_dev_t *uart, uint8_t *data,
                                           uint16_t length);

/**
 * @brief Gets the continuous reception write position
 *
 * Returns the index in the continuous receive buffer where the next received byte will be
 * written. Bytes between the caller's previous read index and this position are new; when the
 * position is below the read index, the data wrapped around the end of the buffer. The caller
 * keeps its own read index.
 *
 * The receive buffer must:
 * - stay valid for as long as reception runs, so use static storage,
 * - be in RAM reachable by the UART's DMA controller,
 * - be large enough to hold all bytes received between two reads, because new bytes overwrite
 *   unread ones without notice.
 *
 * DMA mode only. Call from one task only. On the CM7, the receive buffer must be in non-cacheable
 * memory or be invalidated from the data cache before reading.
 *
 * @param uart Initialized UART object in DMA mode, after io_uart_receive_continuous() succeeded
 * @param[out] position Write index in the receive buffer, less than the buffer length
 *
 * @retval ULS_STATUS_OK The position was read
 * @retval ULS_STATUS_ERROR Reception stopped on an error and must be restarted
 */
enum uls_status io_uart_get_receive_position(const io_uart_dev_t *uart, uint16_t *position);

#endif // ULYSSES_IO_UART
