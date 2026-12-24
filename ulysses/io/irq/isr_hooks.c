// TODO: once the IOC is finalized, define the necessary HAL callbacks here and
// TODO: signal the appropriate interrupt

#include "stm32h7xx_hal.h"

#include "ulysses/io/irq.h"

void HAL_TIM_OC_DelayElapsedCallback(TIM_HandleTypeDef *htim)
{
    io_irq_signal(IO_IRQ_HAL_HANDLE_TO_ID(htim), IO_IRQ_EVENT_TRIGGER);
}
