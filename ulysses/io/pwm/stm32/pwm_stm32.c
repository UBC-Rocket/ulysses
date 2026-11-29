#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "ulysses/lib/assert.h"
#include "ulysses/io/pwm.h"
#include "ulysses/status.h"

#include "pwm/stm32/pwm_stm32.h"

// Counts per period of a 16-bit timer
#define MAX_PERIOD_TICKS (65536U)

static bool to_hal_channel(uint32_t channel, uint32_t *hal_channel)
{
    switch (channel) {
    case 1:
        *hal_channel = TIM_CHANNEL_1;
        return true;
    case 2:
        *hal_channel = TIM_CHANNEL_2;
        return true;
    case 3:
        *hal_channel = TIM_CHANNEL_3;
        return true;
    case 4:
        *hal_channel = TIM_CHANNEL_4;
        return true;
    default:
        return false;
    }
}

static enum uls_status stm32_start(const io_pwm_dev_t *dev, uint32_t channel, uint8_t duty_pct)
{
    const struct io_pwm_stm32_config *config = dev->config;

    uint32_t hal_channel;
    if (!to_hal_channel(channel, &hal_channel)) {
        return ULS_STATUS_ERROR;
    }

    uint32_t period = __HAL_TIM_GET_AUTORELOAD(config->hw_handle) + 1;

    // Applies the compare value now instead of at the end of the current period
    __HAL_TIM_DISABLE_OCxPRELOAD(config->hw_handle, hal_channel);
    __HAL_TIM_SET_COMPARE(config->hw_handle, hal_channel, period * duty_pct / 100);
    __HAL_TIM_ENABLE_OCxPRELOAD(config->hw_handle, hal_channel);

    HAL_StatusTypeDef status = HAL_TIM_PWM_Start(config->hw_handle, hal_channel);
    ULYSSES_ASSERT(status == HAL_OK, "PWM channel must not be running");

    return ULS_STATUS_OK;
}

static enum uls_status stm32_stop(const io_pwm_dev_t *dev, uint32_t channel)
{
    const struct io_pwm_stm32_config *config = dev->config;

    uint32_t hal_channel;
    if (!to_hal_channel(channel, &hal_channel)) {
        return ULS_STATUS_ERROR;
    }

    HAL_TIM_PWM_Stop(config->hw_handle, hal_channel);

    return ULS_STATUS_OK;
}

static const struct io_pwm_ops stm32_pwm_ops = {
    .start = stm32_start,
    .stop = stm32_stop,
};

void io_pwm_stm32_init(io_pwm_dev_t *dev, const struct io_pwm_stm32_config *config)
{
    ULYSSES_ASSERT(dev != NULL, "PWM device must be non NULL");
    ULYSSES_ASSERT(config != NULL, "PWM config must be non NULL");
    ULYSSES_ASSERT(config->hw_handle != NULL, "PWM timer handle must be non NULL");
    ULYSSES_ASSERT(config->clock_hz != 0, "PWM timer clock must be non zero");
    ULYSSES_ASSERT(config->freq_hz != 0, "PWM frequency must be non zero");
    ULYSSES_ASSERT(config->freq_hz <= config->clock_hz,
                   "PWM frequency must be at most the timer clock");

    // Smallest prescaler that fits the period in the counter
    uint32_t ticks = config->clock_hz / config->freq_hz;
    uint32_t prescaler = (ticks - 1) / MAX_PERIOD_TICKS + 1;
    uint32_t period = ticks / prescaler;

    __HAL_TIM_SET_PRESCALER(config->hw_handle, prescaler - 1);
    __HAL_TIM_SET_AUTORELOAD(config->hw_handle, period - 1);

    // Applies the prescaler now instead of at the end of the first period
    HAL_StatusTypeDef status = HAL_TIM_GenerateEvent(config->hw_handle, TIM_EVENTSOURCE_UPDATE);
    ULYSSES_ASSERT(status == HAL_OK, "PWM timer must not be busy");

    dev->config = config;
    dev->ops = &stm32_pwm_ops;
}
