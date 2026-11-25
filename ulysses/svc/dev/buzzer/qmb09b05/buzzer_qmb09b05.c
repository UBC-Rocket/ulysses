#include <stdbool.h>
#include <stddef.h>

#include "ulysses/io/pwm.h"
#include "ulysses/lib/assert.h"
#include "ulysses/svc/dev/buzzer.h"

#include "dev/buzzer/buzzer.h"
#include "dev/buzzer/qmb09b05/buzzer_qmb09b05.h"

// Resonant frequency of the QMB-09B-05, where it is loudest
#define FREQ_HZ (2700)
#define DUTY_PCT (50)

static void qmb09b05_on(const dev_buzzer_t *buzzer)
{
    const struct dev_buzzer_qmb09b05_config *config = buzzer->config;

    io_pwm_start(config->pwm, FREQ_HZ, DUTY_PCT);
}

static void qmb09b05_off(const dev_buzzer_t *buzzer)
{
    const struct dev_buzzer_qmb09b05_config *config = buzzer->config;

    io_pwm_stop(config->pwm);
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
