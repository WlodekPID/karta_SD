#ifndef LUAMCU_FIRMWARE_SD_DRIVER_H
#define LUAMCU_FIRMWARE_SD_DRIVER_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

typedef enum {
    SD_RESULT_OK = 0,
    SD_RESULT_NO_RESPONSE,
    SD_RESULT_UNSUPPORTED_CARD,
    SD_RESULT_INITIALIZATION_TIMEOUT,
    SD_RESULT_READ_ERROR,
    SD_RESULT_INVALID_CSD,
    SD_RESULT_WRITE_ERROR,
    SD_RESULT_DRIVER_UNAVAILABLE,
} sd_result_t;

typedef enum {
    SD_CARD_NONE = 0,
    SD_CARD_SDSC,
    SD_CARD_SDHC,
} sd_card_type_t;

typedef enum {
    SD_FILESYSTEM_UNKNOWN = 0,
    SD_FILESYSTEM_FAT12,
    SD_FILESYSTEM_FAT16,
    SD_FILESYSTEM_FAT32,
} sd_filesystem_t;

typedef struct {
    bool initialized;
    sd_result_t result;
    sd_card_type_t card_type;
    sd_filesystem_t filesystem;
    uint64_t capacity_bytes;
    uint32_t sector_count;
    uint32_t partition_lba;
    uint8_t manufacturer_id;
    char product_name[6];
} sd_info_t;

bool sd_driver_configure(
    uint8_t *verification_workspace,
    size_t verification_workspace_size);
bool sd_driver_init(void);
void sd_driver_deinit(void);
bool sd_driver_read_sectors(
    uint32_t lba,
    uint8_t *output,
    uint32_t count);
bool sd_driver_write_sectors(
    uint32_t lba,
    const uint8_t *input,
    uint32_t count);
bool sd_driver_sync(void);
sd_info_t sd_driver_info(void);
const char *sd_result_string(sd_result_t result);
const char *sd_card_type_string(sd_card_type_t type);
const char *sd_filesystem_string(sd_filesystem_t filesystem);

#endif
