#include <stdbool.h>
#include <stddef.h>

#include "ulysses/io/pwm.h"
#include "ulysses/lib/assert.h"
#include "ulysses/status.h"
#include "ulysses/svc/dev/buzzer.h"

#include "dev/buzzer/buzzer.h"
#include "dev/buzzer/qmb09b05/buzzer_qmb09b05.h"

#define DUTY_PCT (50)

static void qmb09b05_on(const dev_buzzer_t *buzzer)
{
    const struct dev_buzzer_qmb09b05_config *config = buzzer->config;

    enum uls_status status = io_pwm_start(config->pwm, config->channel, DUTY_PCT);
    ULYSSES_ASSERT(status == ULS_STATUS_OK, "Buzzer PWM channel must exist");
}

static void qmb09b05_off(const dev_buzzer_t *buzzer)
{
    const struct dev_buzzer_qmb09b05_config *config = buzzer->config;

    enum uls_status status = io_pwm_stop(config->pwm, config->channel);
    ULYSSES_ASSERT(status == ULS_STATUS_OK, "Buzzer PWM channel must exist");
}

static const struct dev_buzzer_ops qmb09b05_ops = {
    .on = qmb09b05_on,
    .off = qmb09b05_off,
};

void dev_buzzer_qmb09b05_init(dev_buzzer_t *buzzer, const struct dev_buzzer_qmb09b05_config *config)
{
    ULYSSES_ASSERT(buzzer != NULL, "Buzzer must be non NULL");
    ULYSSES_ASSERT(config != NULL, "Buzzer config must be non NULL");
    ULYSSES_ASSERT(config->pwm != NULL, "Buzzer PWM output must be non NULL");

    buzzer->config = config;
    buzzer->ops = &qmb09b05_ops;
    buzzer->on = false;
    dev_buzzer_set_pattern(buzzer, DEV_BUZZER_PATTERN_OFF, 0);
}
