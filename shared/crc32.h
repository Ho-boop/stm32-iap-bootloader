#ifndef SHARED_CRC32_H
#define SHARED_CRC32_H

#include <stddef.h>
#include <stdint.h>

/* IEEE 802.3 CRC32 (0xEDB88320)，与 Python zlib.crc32 一致 */
uint32_t crc32_init(void);
uint32_t crc32_update(uint32_t crc, const uint8_t *data, size_t len);
uint32_t crc32_final(uint32_t crc);
uint32_t crc32_calc(const uint8_t *data, size_t len);

#endif /* SHARED_CRC32_H */
