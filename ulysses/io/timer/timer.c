#include <stddef.h>

#include "ulysses/io/irq.h"
#include "ulysses/lib/assert.h"

#include "timer/timer.h"

uint64_t io_timer_now_us(const io_timer_t *timer)
{
    ULYSSES_ASSERT(timer != NULL, "Timer must be non NULL");
    const TIM_TypeDef *instance = timer->instance;
    ULYSSES_ASSERT(instance != NULL, "Timer must be initialized");

    uint32_t wraps;
    uint32_t counter;
    do {
        wraps = timer->wrap_count;
        __DMB();
        counter = instance->CNT;
        __DMB();
    } while (wraps != timer->wrap_count);

    return (uint64_t)wraps * TIM_CNT_UIFCPY + counter;
}

static void stm32_update_handler(void *user_data)
{
    io_timer_t *timer = user_data;
    TIM_TypeDef *instance = timer->instance;

    if ((instance->SR & TIM_SR_UIF) != 0U) {
        timer->wrap_count++;
        instance->SR = ~TIM_SR_UIF;
        __DSB();
    }
}

void io_timer_stm32_init(io_timer_t *timer, const struct io_timer_stm32_config *config)
{
    ULYSSES_ASSERT(timer != NULL, "Timer must be non NULL");
    ULYSSES_ASSERT(config != NULL, "Timer config must be non NULL");
    TIM_HandleTypeDef *handle = config->hw_handle;
    ULYSSES_ASSERT(handle != NULL, "Timer HAL handle must be non NULL");
    ULYSSES_ASSERT(handle->State == HAL_TIM_STATE_READY, "Timer peripheral must be ready");
    ULYSSES_ASSERT(__HAL_TIM_GET_AUTORELOAD(handle) == TIM_CNT_UIFCPY - 1U,
                   "Timer reload must be UIFCPY - 1");

    __HAL_TIM_URS_ENABLE(handle);
    __HAL_TIM_UIFREMAP_ENABLE(handle);
    __HAL_TIM_CLEAR_FLAG(handle, TIM_FLAG_UPDATE);

    timer->instance = handle->Instance;
    timer->wrap_count = 0;

    io_irq_register(IO_IRQ_HAL_HANDLE_TO_ID(handle), IO_IRQ_EVENT_TRIGGER, stm32_update_handler,
                    timer);

    HAL_StatusTypeDef status = HAL_TIM_Base_Start_IT(handle);
    ULYSSES_ASSERT(status == HAL_OK, "Timestamp timer start failed");
}
