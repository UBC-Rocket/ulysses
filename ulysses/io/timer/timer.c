#include "timer/timer.h"

#include <stdatomic.h>
#include <stdbool.h>
#include <stdint.h>

#include "stm32h7xx_hal.h"

#include "ulysses/io/ipc.h"
#include "ulysses/lib/seqlock.h"
#include "ulysses/status.h"

#if defined(CORE_CM7)
#include <stddef.h>

#include "ulysses/io/irq.h"
#include "ulysses/lib/assert.h"

#define IO_TIMER_SYNC_INTERVAL_US (0x80000000U)

static uint64_t timer_anchor_us;

static void stm32_oc_handler(void *user_data)
{
    TIM_HandleTypeDef *handle = user_data;

    uint32_t primask = __get_PRIMASK();
    __disable_irq();

    uint32_t cnt = handle->Instance->CNT;
    timer_anchor_us += (uint32_t)(cnt - (uint32_t)timer_anchor_us);
    SEQLOCK_WRITE(&io_ipc_shared.timer_anchor_us, &timer_anchor_us);

    __set_PRIMASK(primask);

    __HAL_TIM_SET_COMPARE(handle, TIM_CHANNEL_1, cnt + IO_TIMER_SYNC_INTERVAL_US);
}

void io_timer_init_cm7(TIM_HandleTypeDef *handle)
{
    ULYSSES_ASSERT(handle != NULL, "Timer HAL handle must be non NULL");
    ULYSSES_ASSERT(handle->Instance == TIM5, "Timestamp timer must be TIM5");
    ULYSSES_ASSERT(handle->State == HAL_TIM_STATE_READY, "Timer peripheral must be ready");
    ULYSSES_ASSERT(__HAL_TIM_GET_AUTORELOAD(handle) == UINT32_MAX,
                   "Timer reload must be 0xFFFFFFFF");

    timer_anchor_us = 0;

    __HAL_TIM_SET_COUNTER(handle, 0U);
    __HAL_TIM_DISABLE_OCxPRELOAD(handle, TIM_CHANNEL_1);
    __HAL_TIM_SET_COMPARE(handle, TIM_CHANNEL_1, IO_TIMER_SYNC_INTERVAL_US);
    __HAL_TIM_CLEAR_FLAG(handle, TIM_FLAG_CC1);

    io_irq_register(IO_IRQ_HAL_HANDLE_TO_ID(handle), IO_IRQ_EVENT_TRIGGER, stm32_oc_handler,
                    handle);

    HAL_StatusTypeDef status = HAL_TIM_OC_Start_IT(handle, TIM_CHANNEL_1);
    ULYSSES_ASSERT(status == HAL_OK, "Timestamp timer start failed");

    atomic_store_explicit(&io_ipc_shared.timer_ready, true, memory_order_release);
}
#elif defined(CORE_CM4)
void io_timer_init_cm4(void)
{
    while (!atomic_load_explicit(&io_ipc_shared.timer_ready, memory_order_acquire)) {
    }
}
#endif

uint64_t io_timer_now_us(void)
{
    uint64_t anchor_us;
    while (SEQLOCK_TRY_READ(&io_ipc_shared.timer_anchor_us, &anchor_us) != ULS_STATUS_OK) {
    }

    uint32_t cnt = TIM5->CNT;
    return anchor_us + (uint32_t)(cnt - (uint32_t)anchor_us);
}
