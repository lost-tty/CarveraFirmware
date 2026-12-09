#include "SharedBuffer.h"

bool SharedBuffer::take(const void* who)
{
    const void* expected = nullptr;
    return holder.compare_exchange_strong(expected, who, std::memory_order_acq_rel)
        || expected == who;
}

void SharedBuffer::give(const void* who)
{
    const void* expected = who;
    holder.compare_exchange_strong(expected, nullptr, std::memory_order_release);
}
