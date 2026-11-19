#pragma once
#include <cstdarg>
#include <cstdio>

namespace logging {
    enum class LoggerLevel { LOGGER_LEVEL_DEBUG, LOGGER_LEVEL_INFO, LOGGER_LEVEL_WARN, LOGGER_LEVEL_ERROR };
    class Logger {
      public:
        bool quiet = true;
        void log(LoggerLevel, const char* module, const char* fmt, ...) {
            if (quiet) return;
            va_list a;
            va_start(a, fmt);
            printf("[%s] ", module);
            vprintf(fmt, a);
            printf("\n");
            va_end(a);
        }
    };
}
