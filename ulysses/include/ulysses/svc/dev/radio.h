#ifndef ULYSSES_SVC_DEV_RADIO
#define ULYSSES_SVC_DEV_RADIO

#include <stdint.h>

#include "ulysses/status.h"

/**
 * @brief Radio transceiver backed by a hardware-specific driver
 *
 * Serialize calls per radio from one task.
 */
typedef struct dev_radio dev_radio_t;

/**
 * @brief Transmit completion callback, runs in interrupt context
 *
 * @param status ULS_STATUS_OK if transmitted, otherwise ULS_STATUS_ERROR
 * @param user_data Context passed to dev_radio_set_transmit_cb()
 */
typedef void (*dev_radio_transmit_cb_t)(enum uls_status status, void *user_data);

/**
 * @brief Receive event callback, runs in interrupt context
 *
 * @param status ULS_STATUS_OK when a message may be ready, or ULS_STATUS_ERROR on a receive error
 * @param user_data Context passed to dev_radio_set_receive_cb()
 */
typedef void (*dev_radio_receive_cb_t)(enum uls_status status, void *user_data);

/**
 * @brief Sets or unsets the transmit completion callback
 *
 * Keep the callback and context unchanged while a transmit is in progress.
 *
 * @param radio Non-NULL initialized radio
 * @param cb Callback function, or NULL to disable
 * @param user_data Passed to @p cb, may be NULL
 */
void dev_radio_set_transmit_cb(dev_radio_t *radio, dev_radio_transmit_cb_t cb, void *user_data);

/**
 * @brief Sets or unsets the receive notification callback
 *
 * Set the callback and context before calling dev_radio_start_receive() and keep both unchanged
 * while reception is active.
 *
 * @param radio Non-NULL initialized radio
 * @param cb Callback function, or NULL to disable
 * @param user_data Passed to @p cb, may be NULL
 */
void dev_radio_set_receive_cb(dev_radio_t *radio, dev_radio_receive_cb_t cb, void *user_data);

/**
 * @brief Starts continuous message reception
 *
 * @param radio Non-NULL initialized radio
 *
 * @retval ULS_STATUS_OK Reception started
 * @retval ULS_STATUS_BUSY Reception is already active or transport is busy
 * @retval ULS_STATUS_ERROR Transport failed to start reception
 */
enum uls_status dev_radio_start_receive(dev_radio_t *radio);

/**
 * @brief Starts an asynchronous transmit of one message
 *
 * @p data may be reused once this call returns. A failed start does not invoke the callback.
 *
 * @param radio Non-NULL initialized radio
 * @param data Non-NULL bytes to transmit
 * @param length Nonzero byte count
 *
 * @retval ULS_STATUS_OK Transmit started
 * @retval ULS_STATUS_BUSY A transmit is already in progress
 * @retval ULS_STATUS_NO_SPACE @p length exceeds the backend's maximum message size
 * @retval ULS_STATUS_ERROR Transport failed to start the transmit
 */
enum uls_status dev_radio_transmit(dev_radio_t *radio, const uint8_t *data, uint32_t length);

/**
 * @brief Reads the next complete, valid message from the radio
 *
 * Call from task context (never from an interrupt) after dev_radio_start_receive(), typically in a
 * loop until ULS_STATUS_NOT_READY. If reception stopped on a transport error, attempts to restart
 * reception automatically.
 *
 * @param radio Non-NULL initialized radio
 * @param[out] data Non-NULL output buffer
 * @param capacity Nonzero buffer capacity in bytes
 * @param[out] length Non-NULL output for received byte count on success
 *
 * @retval ULS_STATUS_OK Message written to @p data and *@p length
 * @retval ULS_STATUS_NOT_READY No complete valid message available (including after a clean
 *                              receive reset)
 * @retval ULS_STATUS_NO_SPACE Message exceeded @p capacity and was dropped; outputs untouched
 * @retval ULS_STATUS_BUSY Reception stopped and could not be restarted yet; retry later
 * @retval ULS_STATUS_ERROR Reception stopped and failed to restart; retry later
 */
enum uls_status dev_radio_read_message(dev_radio_t *radio, uint8_t *data, uint32_t capacity,
                                       uint32_t *length);

#endif // ULYSSES_SVC_DEV_RADIO
