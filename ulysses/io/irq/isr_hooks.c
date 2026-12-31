#include <stddef.h>
#include <stdint.h>

#include "stm32h7xx_hal.h"
#include "stm32h7xx_it.h"

#include "ulysses/io/irq.h"
#include "ulysses/lib/assert.h"

#define EXTI_LINE_COUNT (16)

// DMA hooks

static void dma_xfer_cplt_callback(DMA_HandleTypeDef *hdma)
{
    io_irq_signal(IO_IRQ_HAL_HANDLE_TO_ID(hdma), IO_IRQ_EVENT_TRANSFER_COMPLETE);
}

void io_irq_dma_register(void *dma_handle, io_irq_handler_t handler, void *user_data)
{
    ULYSSES_ASSERT(dma_handle != NULL, "DMA handle must be non NULL");

    io_irq_register(IO_IRQ_HAL_HANDLE_TO_ID(dma_handle), IO_IRQ_EVENT_TRANSFER_COMPLETE, handler,
                    user_data);

    HAL_StatusTypeDef status =
        HAL_DMA_RegisterCallback(dma_handle, HAL_DMA_XFER_CPLT_CB_ID, dma_xfer_cplt_callback);
    ULYSSES_ASSERT(status == HAL_OK, "Failed to register DMA callback");
}

// GPIO EXTI hooks

void HAL_GPIO_EXTI_Callback(uint16_t gpio_pin)
{
    for (uint8_t line = 0; line < EXTI_LINE_COUNT; line++) {
        if ((gpio_pin & (1 << line)) != 0) {
            io_irq_exti_signal(line);
        }
    }
}

// I2C hooks

void HAL_I2C_MemTxCpltCallback(I2C_HandleTypeDef *hi2c)
{
    io_irq_signal(IO_IRQ_HAL_HANDLE_TO_ID(hi2c), IO_IRQ_EVENT_TX_COMPLETE);
}

void HAL_I2C_MemRxCpltCallback(I2C_HandleTypeDef *hi2c)
{
    io_irq_signal(IO_IRQ_HAL_HANDLE_TO_ID(hi2c), IO_IRQ_EVENT_RX_COMPLETE);
}

void HAL_I2C_ErrorCallback(I2C_HandleTypeDef *hi2c)
{
    io_irq_signal(IO_IRQ_HAL_HANDLE_TO_ID(hi2c), IO_IRQ_EVENT_ERROR);
}

// SPI hooks

void HAL_SPI_TxRxCpltCallback(SPI_HandleTypeDef *hspi)
{
    io_irq_signal(IO_IRQ_HAL_HANDLE_TO_ID(hspi), IO_IRQ_EVENT_TX_RX_COMPLETE);
}

void HAL_SPI_TxCpltCallback(SPI_HandleTypeDef *hspi)
{
    io_irq_signal(IO_IRQ_HAL_HANDLE_TO_ID(hspi), IO_IRQ_EVENT_TX_COMPLETE);
}

void HAL_SPI_RxCpltCallback(SPI_HandleTypeDef *hspi)
{
    io_irq_signal(IO_IRQ_HAL_HANDLE_TO_ID(hspi), IO_IRQ_EVENT_RX_COMPLETE);
}

void HAL_SPI_ErrorCallback(SPI_HandleTypeDef *hspi)
{
    io_irq_signal(IO_IRQ_HAL_HANDLE_TO_ID(hspi), IO_IRQ_EVENT_ERROR);
}

// TIM hooks

void HAL_TIM_OC_DelayElapsedCallback(TIM_HandleTypeDef *htim)
{
    io_irq_signal(IO_IRQ_HAL_HANDLE_TO_ID(htim), IO_IRQ_EVENT_TRIGGER);
}

// UART hooks

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
    io_irq_signal(IO_IRQ_HAL_HANDLE_TO_ID(huart), IO_IRQ_EVENT_TX_COMPLETE);
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    io_irq_signal(IO_IRQ_HAL_HANDLE_TO_ID(huart), IO_IRQ_EVENT_RX_COMPLETE);
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    io_irq_signal(IO_IRQ_HAL_HANDLE_TO_ID(huart), IO_IRQ_EVENT_ERROR);
}

void HAL_UART_AbortCpltCallback(UART_HandleTypeDef *huart)
{
    io_irq_signal(IO_IRQ_HAL_HANDLE_TO_ID(huart), IO_IRQ_EVENT_ABORT_COMPLETE);
}

// Invoked from stm32h7xx_it.c (HAL_UART_IRQHandler does not handle CMF)
void UART_CharMatchCallback(UART_HandleTypeDef *huart)
{
    io_irq_signal(IO_IRQ_HAL_HANDLE_TO_ID(huart), IO_IRQ_EVENT_CHARACTER_MATCH);
}
