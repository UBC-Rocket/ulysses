#ifndef ULYSSES_IO_IRQ
#define ULYSSES_IO_IRQ

#include <stdint.h>

#define IO_IRQ_HAL_HANDLE_TO_ID(handle_ptr) ((uint64_t)(uintptr_t)(handle_ptr))

enum io_irq_event {
    IO_IRQ_EVENT_TRIGGER,
    IO_IRQ_EVENT_TX_COMPLETE,
    IO_IRQ_EVENT_RX_COMPLETE,
    IO_IRQ_EVENT_TX_RX_COMPLETE,
    IO_IRQ_EVENT_TRANSFER_COMPLETE,
    IO_IRQ_EVENT_ERROR,
    IO_IRQ_EVENT_ABORT_COMPLETE,
    IO_IRQ_EVENT_CHARACTER_MATCH,
    IO_IRQ_EVENT_COUNT,
};

typedef void (*io_irq_handler_t)(void *user_data);

/**
 * @brief Registers a handler for an interrupt request
 *
 * The handler runs in ISR context.
 * 
 * @param id Identifier of the interrupt request source
 * @param event Event associated with the interrupt request
 * @param handler Function to be called when receiving an interrupt request
 * @param user_data Data to be passed to the handler
 */
void io_irq_register(uint64_t id, enum io_irq_event event, io_irq_handler_t handler,
                     void *user_data);

/**
 * @brief Signals that an interrupt has occurred
 * 
 * @param id Identifier of the interrupt request source
 * @param event Event associated with the interrupt request
 */
void io_irq_signal(uint64_t id, enum io_irq_event event);

/**
 * @brief Registers a handler for a GPIO EXTI line
 *
 * The handler runs in ISR context.
 *
 * @param line The EXTI line to register for
 * @param handler Function to call when the line triggers
 * @param user_data Data to pass to the handler
 */
void io_irq_exti_register(uint8_t line, io_irq_handler_t handler, void *user_data);

/**
 * @brief Signals that an EXTI has occurred
 *
 * @param line The EXTI line to signal
 */
void io_irq_exti_signal(uint8_t line);

/**
 * @brief Registers a transfer-complete handler for a standalone DMA stream
 *
 * For DMA streams driven directly with `HAL_DMA_Start_IT()`, not peripheral-managed
 * DMA (e.g. `HAL_UART_*_DMA`). The handler runs in ISR context.
 *
 * @param[in,out] dma_handle Platform DMA handle (on STM32, an initialized, idle
 *                           `DMA_HandleTypeDef *`)
 * @param handler Function to call when a transfer completes
 * @param user_data Data to be passed to the handler
 */
void io_irq_dma_register(void *dma_handle, io_irq_handler_t handler, void *user_data);

#endif // ULYSSES_IO_IRQ
