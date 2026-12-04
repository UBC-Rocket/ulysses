#include <stdbool.h>
#include <string.h>

#include "ulysses/io/irq.h"
#include "ulysses/status.h"
#include "ulysses/lib/assert.h"

#include "uart/stm32/uart_stm32.h"
#include "uart/stm32/uart_dma_stm32.h"
#include "uart/stm32/uart_irq_stm32.h"

bool io_uart_stm32_dma_abort_pending(const struct io_uart_stm32_config *config)
{
    const UART_HandleTypeDef *handle = config->hw_handle;
    return config->async_mode == IO_UART_DMA &&
           ((handle->hdmatx != NULL && HAL_DMA_GetState(handle->hdmatx) == HAL_DMA_STATE_ABORT) ||
            (handle->hdmarx != NULL && HAL_DMA_GetState(handle->hdmarx) == HAL_DMA_STATE_ABORT));
}

static void stm32_set_transmit_cb(const io_uart_dev_t *uart, io_uart_transmit_cb_t cb,
                                  void *user_data)
{
    struct io_uart_stm32_data *data = uart->data;
    data->transmit_user_data = user_data;
    data->transmit_cb = cb;
}

static void stm32_set_receive_cb(const io_uart_dev_t *uart, io_uart_receive_cb_t cb,
                                 void *user_data)
{
    struct io_uart_stm32_data *data = uart->data;
    data->receive_user_data = user_data;
    data->receive_cb = cb;
}

enum uls_status io_uart_stm32_to_uls_status(HAL_StatusTypeDef hal_status)
{
    switch (hal_status) {
    case HAL_OK:
        return ULS_STATUS_OK;
    case HAL_TIMEOUT:
        return ULS_STATUS_TIMEOUT;
    case HAL_BUSY:
        return ULS_STATUS_BUSY;
    default:
        return ULS_STATUS_ERROR;
    }
}

enum uls_status io_uart_stm32_prepare_transfer(const io_uart_dev_t *uart,
                                               enum io_uart_stm32_transfer_direction direction)
{
    const struct io_uart_stm32_config *config = uart->config;
    const struct io_uart_stm32_data *data = uart->data;

    const bool pending =
        direction == UART_STM32_TRANSMIT ? data->transmit_pending : data->receive_pending;
    if (pending || io_uart_stm32_dma_abort_pending(config)) {
        return ULS_STATUS_BUSY;
    }

    return ULS_STATUS_OK;
}

static enum uls_status stm32_transmit_blocking(const io_uart_dev_t *uart, const uint8_t *data,
                                               uint16_t length, uint32_t timeout_ms)
{
    const struct io_uart_stm32_config *config = uart->config;

    if (length == 0) {
        return ULS_STATUS_OK;
    }

    enum uls_status status = io_uart_stm32_prepare_transfer(uart, UART_STM32_TRANSMIT);
    if (status != ULS_STATUS_OK) {
        return status;
    }

    return io_uart_stm32_to_uls_status(
        HAL_UART_Transmit(config->hw_handle, data, length, timeout_ms));
}

static enum uls_status stm32_receive_blocking(const io_uart_dev_t *uart, uint8_t *data,
                                              uint16_t length, uint32_t timeout_ms)
{
    const struct io_uart_stm32_config *config = uart->config;

    ULYSSES_ASSERT(config->receive_mode == IO_UART_PACKET, "uart must be in packet receive mode");

    if (length == 0) {
        return ULS_STATUS_OK;
    }

    enum uls_status status = io_uart_stm32_prepare_transfer(uart, UART_STM32_RECEIVE);
    if (status != ULS_STATUS_OK) {
        return status;
    }

    return io_uart_stm32_to_uls_status(
        HAL_UART_Receive(config->hw_handle, data, length, timeout_ms));
}

// Write index of continuous reception given the remaining transfer count, which counts down.
static enum uls_status stm32_get_receive_position(const io_uart_dev_t *uart, uint16_t remaining,
                                                  uint16_t *position)
{
    const struct io_uart_stm32_config *config = uart->config;
    const struct io_uart_stm32_data *data = uart->data;
    ULYSSES_ASSERT(config->receive_mode == IO_UART_CONTINUOUS,
                   "uart must be in continuous receive mode");

    // receive_pending stays set while continuous reception runs and clears when it stops
    if (!data->receive_pending) {
        return ULS_STATUS_ERROR;
    }

    const uint16_t length = config->hw_handle->RxXferSize;
    const uint16_t written = (uint16_t)(length - remaining);
    // a zero count reads as a full buffer just before the circular DMA reloads it
    *position = written == length ? 0U : written;
    return ULS_STATUS_OK;
}

static enum uls_status stm32_get_receive_position_dma(const io_uart_dev_t *uart, uint16_t *position)
{
    const struct io_uart_stm32_config *config = uart->config;
    const uint16_t remaining = (uint16_t)__HAL_DMA_GET_COUNTER(config->hw_handle->hdmarx);
    return stm32_get_receive_position(uart, remaining, position);
}

static enum uls_status stm32_get_receive_position_irq(const io_uart_dev_t *uart, uint16_t *position)
{
    const struct io_uart_stm32_config *config = uart->config;
    return stm32_get_receive_position(uart, config->hw_handle->RxXferCount, position);
}

static const struct io_uart_ops stm32_dma_ops = {
    .set_transmit_cb = stm32_set_transmit_cb,
    .set_receive_cb = stm32_set_receive_cb,
    .transmit = stm32_transmit_blocking,
    .receive = stm32_receive_blocking,
    .transmit_async = io_uart_stm32_transmit_dma,
    .receive_async = io_uart_stm32_receive_dma,
    .receive_continuous = io_uart_stm32_receive_continuous_dma,
    .get_receive_position = stm32_get_receive_position_dma,
};

static const struct io_uart_ops stm32_irq_ops = {
    .set_transmit_cb = stm32_set_transmit_cb,
    .set_receive_cb = stm32_set_receive_cb,
    .transmit = stm32_transmit_blocking,
    .receive = stm32_receive_blocking,
    .transmit_async = io_uart_stm32_transmit_irq,
    .receive_async = io_uart_stm32_receive_irq,
    .receive_continuous = io_uart_stm32_receive_continuous_irq,
    .get_receive_position = stm32_get_receive_position_irq,
};

void io_uart_stm32_finish_transmit(const io_uart_dev_t *uart, enum uls_status status)
{
    struct io_uart_stm32_data *data = uart->data;
    data->transmit_pending = false;

    if (data->transmit_cb != NULL) {
        data->transmit_cb(status, data->transmit_user_data);
    }
}

void io_uart_stm32_finish_receive(const io_uart_dev_t *uart, enum uls_status status)
{
    struct io_uart_stm32_data *data = uart->data;
    data->receive_pending = false;

    if (data->receive_cb != NULL) {
        data->receive_cb(status, data->receive_user_data);
    }
}

// Abort both directions on HAL errors; notify pending transfers after abort completion.
static void stm32_error_handler(void *user_data)
{
    const io_uart_dev_t *uart = (const io_uart_dev_t *)user_data;
    const struct io_uart_stm32_config *config = uart->config;

    // automatic DMA abort delivers another error event when it finishes
    if (!io_uart_stm32_dma_abort_pending(config)) {
        (void)HAL_UART_Abort_IT(config->hw_handle);
    }
}

static void stm32_abort_complete_handler(void *user_data)
{
    const io_uart_dev_t *uart = (const io_uart_dev_t *)user_data;
    const struct io_uart_stm32_config *config = uart->config;
    const struct io_uart_stm32_data *data = uart->data;

    if (io_uart_stm32_dma_abort_pending(config)) {
        return;
    }

    // snapshot pending transfers before the transmit callback can start another receive
    const bool transmit_pending = data->transmit_pending;
    const bool receive_pending = data->receive_pending;
    if (transmit_pending) {
        io_uart_stm32_finish_transmit(uart, ULS_STATUS_ERROR);
    }
    if (receive_pending) {
        io_uart_stm32_finish_receive(uart, ULS_STATUS_ERROR);
    }
}

// Notifies the receive callback that the match character arrived; reception keeps running.
static void stm32_character_match_handler(void *user_data)
{
    const io_uart_dev_t *uart = (const io_uart_dev_t *)user_data;
    const struct io_uart_stm32_data *data = uart->data;

    if (data->receive_pending && data->receive_cb != NULL) {
        data->receive_cb(ULS_STATUS_OK, data->receive_user_data);
    }
}

// Sets the match character and enables its interrupt; the USART must be disabled to write ADD.
static void configure_character_match(UART_HandleTypeDef *handle)
{
    __HAL_UART_DISABLE(handle);
    MODIFY_REG(handle->Instance->CR2, USART_CR2_ADD,
               (uint32_t)IO_UART_STM32_MATCH_CHARACTER << USART_CR2_ADD_Pos);
    __HAL_UART_ENABLE(handle);
    __HAL_UART_ENABLE_IT(handle, UART_IT_CM);
}

void io_uart_stm32_init(io_uart_dev_t *uart, const struct io_uart_stm32_config *config,
                        struct io_uart_stm32_data *data)
{
    ULYSSES_ASSERT(uart != NULL, "uart object must not be NULL");
    ULYSSES_ASSERT(config != NULL, "uart initialization config must not be NULL");
    ULYSSES_ASSERT(data != NULL, "uart initialization data must not be NULL");
    ULYSSES_ASSERT(config->hw_handle != NULL, "uart handle must not be NULL");

    uart->config = config;

    data->transmit_pending = false;
    data->receive_pending = false;
    uart->data = data;

    const uint64_t id = IO_IRQ_HAL_HANDLE_TO_ID(config->hw_handle);
    io_irq_register(id, IO_IRQ_EVENT_ERROR, stm32_error_handler, uart);
    io_irq_register(id, IO_IRQ_EVENT_ABORT_COMPLETE, stm32_abort_complete_handler, uart);
    if (config->receive_mode == IO_UART_CONTINUOUS) {
        io_irq_register(id, IO_IRQ_EVENT_CHARACTER_MATCH, stm32_character_match_handler, uart);
        configure_character_match(config->hw_handle);
    }
    switch (config->async_mode) {
    case IO_UART_DMA:
        uart->ops = &stm32_dma_ops;
        io_irq_register(id, IO_IRQ_EVENT_TX_COMPLETE, io_uart_stm32_transmit_complete_dma, uart);
        io_irq_register(id, IO_IRQ_EVENT_RX_COMPLETE, io_uart_stm32_receive_complete_dma, uart);
        break;
    case IO_UART_IRQ:
        uart->ops = &stm32_irq_ops;
        io_irq_register(id, IO_IRQ_EVENT_TX_COMPLETE, io_uart_stm32_transmit_complete_irq, uart);
        io_irq_register(id, IO_IRQ_EVENT_RX_COMPLETE, io_uart_stm32_receive_complete_irq, uart);
        break;
    default:
        ULYSSES_ASSERT(false, "invalid uart asynchronous mode");
    }
}
