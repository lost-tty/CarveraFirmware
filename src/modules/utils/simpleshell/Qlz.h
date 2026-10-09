#ifndef QLZ_H
#define QLZ_H

#include <cstddef>
#include <cstdint>

// One QuickLZ level 3 packet of packed bytes, read from fd as it unpacks into out. Bytes
// unpacked, 0 when the packet is bad or the file short; fd ends up past the packed bytes.
size_t qlz_unpack_block(int fd, uint32_t packed, uint8_t* out, size_t room);

#endif
