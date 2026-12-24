#include "timer/timer.h"

#include <stdatomic.h>
#include <stdint.h>

#include "stm32h7xx_hal.h"

#include "ulysses/io/ipc.h"

#if defined(CORE_CM7)
#include <stdbool.h>
#include <stddef.h>

#include "ulysses/io/irq.h"
#include "ulysses/lib/assert.h"
#endif

#define IO_TIMER_HALF_PERIOD (0x80000000)
#define IO_TIMER_HALF_MASK (IO_TIMER_HALF_PERIOD - 1)

#if defined(CORE_CM7)

static void stm32_oc_handler(void *user_data)
{
    TIM_HandleTypeDef *handle = user_data;

    uint32_t half_wraps =
        atomic_load_explicit(&io_ipc_shared.timer_half_wraps, memory_order_relaxed) + 1;
    atomic_store_explicit(&io_ipc_shared.timer_half_wraps, half_wraps, memory_order_release);

    uint32_t next_ccr = __HAL_TIM_GET_COMPARE(handle, TIM_CHANNEL_1) ^ IO_TIMER_HALF_PERIOD;
    __HAL_TIM_SET_COMPARE(handle, TIM_CHANNEL_1, next_ccr);
}

void io_timer_init_cm7(TIM_HandleTypeDef *handle)
{
    ULYSSES_ASSERT(handle != NULL, "Timer HAL handle must be non NULL");
    ULYSSES_ASSERT(handle->Instance == TIM5, "Timestamp timer must be TIM5");
    ULYSSES_ASSERT(handle->State == HAL_TIM_STATE_READY, "Timer peripheral must be ready");
    ULYSSES_ASSERT(__HAL_TIM_GET_AUTORELOAD(handle) == UINT32_MAX,
                   "Timer reload must be 0xFFFFFFFF");
    // Missing TIM5 NVIC wouldn't surface until the first 71.6 min rollover
    ULYSSES_ASSERT(NVIC_GetEnableIRQ(TIM5_IRQn) != 0, "TIM5 NVIC interrupt must be enabled");

    __HAL_TIM_SET_COUNTER(handle, 0);
    __HAL_TIM_DISABLE_OCxPRELOAD(handle, TIM_CHANNEL_1);
    __HAL_TIM_SET_COMPARE(handle, TIM_CHANNEL_1, IO_TIMER_HALF_PERIOD);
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
    uint32_t half_wraps =
        atomic_load_explicit(&io_ipc_shared.timer_half_wraps, memory_order_acquire);
    uint32_t cnt = TIM5->CNT;

    if ((half_wraps & 1) != (cnt >> 31)) {
        half_wraps++;
    }

    return ((uint64_t)half_wraps << 31) | (cnt & IO_TIMER_HALF_MASK);
}
