#ifndef ULYSSES_LIB_LOG
#define ULYSSES_LIB_LOG

#include <stdarg.h>

enum log_level {
    LOG_LEVEL_DBG, //< Debug
    LOG_LEVEL_INF, //< Info
    LOG_LEVEL_WRN, //< Warning
    LOG_LEVEL_ERR, //< Error
};

typedef void (*log_vhandler_t)(enum log_level level, const char *format, va_list *args);

void log_set_level(enum log_level level);
void log_set_handler(log_vhandler_t handler);

#ifdef ULYSSES_DEBUG_LOG_ENABLE

#include "ulysses/compiler.h"

void log_default_handler(enum log_level level, const char *format, ...)
    ULYSSES_FORMAT(printf, 2, 3);

#define LOG_DBG(...) log_default_handler(LOG_LEVEL_DBG, __VA_ARGS__)
#define LOG_INF(...) log_default_handler(LOG_LEVEL_INF, __VA_ARGS__)
#define LOG_WRN(...) log_default_handler(LOG_LEVEL_WRN, __VA_ARGS__)
#define LOG_ERR(...) log_default_handler(LOG_LEVEL_ERR, __VA_ARGS__)

#else // ULYSSES_DEBUG_LOG_ENABLE

#define LOG_DBG(...) \
    do {             \
    } while (0)

#define LOG_INF(...) \
    do {             \
    } while (0)

#define LOG_WRN(...) \
    do {             \
    } while (0)

#define LOG_ERR(...) \
    do {             \
    } while (0)

#endif // ULYSSES_DEBUG_LOG_ENABLE

#endif // ULYSSES_LIB_LOG
