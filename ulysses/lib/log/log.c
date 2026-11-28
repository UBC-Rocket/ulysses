#include "ulysses/lib/log.h"

#include <stddef.h>

static enum log_level log_min_level = LOG_LEVEL_DBG;
static log_vhandler_t log_handler = NULL;

void log_set_level(enum log_level level)
{
    log_min_level = level;
}

void log_set_handler(log_vhandler_t handler)
{
    log_handler = handler;
}

void log_default_handler(enum log_level level, const char *format, ...)
{
    if (log_handler != NULL && level >= log_min_level) {
        va_list args;

        va_start(args, format);
        log_handler(level, format, &args);
        va_end(args);
    }
}
