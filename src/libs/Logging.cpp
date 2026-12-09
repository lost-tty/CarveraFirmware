// Logging.cpp
#include "Logging.h"
#include "libs/StreamOutputPool.h"

StreamOutputPool console_bus;

void printk(const char* format, ...) {
    va_list args;
    va_start(args, format);
    console_bus.vprintf(format, args);
    va_end(args);
}
