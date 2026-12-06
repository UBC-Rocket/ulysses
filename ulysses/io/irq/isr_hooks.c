// TODO: once the IOC is finalized, define the necessary HAL callbacks here and
// TODO: signal the appropriate interrupt

#include "ulysses/io/irq.h"

#if defined(CORE_CM7)
#include "tim.h"

void TIM5_IRQHandler(void)
{
    io_irq_signal(IO_IRQ_HAL_HANDLE_TO_ID(&htim5), IO_IRQ_EVENT_TRIGGER);
}
#endif
