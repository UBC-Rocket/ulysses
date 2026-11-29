#include <stddef.h>
#include <stdint.h>

#include "ulysses/lib/assert.h"
#include "ulysses/io/pwm.h"
#include "ulysses/status.h"

#include "pwm/pwm.h"

enum uls_status io_pwm_start(const io_pwm_dev_t *dev, uint32_t channel, uint8_t duty_pct)
{
    ULYSSES_ASSERT(dev != NULL, "PWM device must be non NULL");
    ULYSSES_ASSERT(dev->ops != NULL, "PWM device must be initialized");
    ULYSSES_ASSERT(dev->ops->start != NULL, "PWM start function must be non NULL");
    ULYSSES_ASSERT(duty_pct <= 100, "PWM duty cycle must be at most 100");

    return dev->ops->start(dev, channel, duty_pct);
}

enum uls_status io_pwm_stop(const io_pwm_dev_t *dev, uint32_t channel)
{
    ULYSSES_ASSERT(dev != NULL, "PWM device must be non NULL");
    ULYSSES_ASSERT(dev->ops != NULL, "PWM device must be initialized");
    ULYSSES_ASSERT(dev->ops->stop != NULL, "PWM stop function must be non NULL");

    return dev->ops->stop(dev, channel);
}
