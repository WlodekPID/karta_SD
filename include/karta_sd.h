#ifndef KARTA_SD_H
#define KARTA_SD_H

#include "hardware/pio.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define KARTA_SD_SECTOR_SIZE 512U
#define KARTA_SD_MAX_TRANSFER_SECTORS 512U
#define KARTA_SD_RX_WORDS_PER_SECTOR 130U
#define KARTA_SD_FILE_STORAGE_SIZE 64U
#define KARTA_SD_DIRECTORY_STORAGE_SIZE 64U

typedef enum {
    KARTA_SD_OK = 0,
    KARTA_SD_NOT_CONFIGURED,
    KARTA_SD_INVALID_ARGUMENT,
    KARTA_SD_NO_CARD,
    KARTA_SD_UNSUPPORTED_CARD,
    KARTA_SD_INITIALIZATION_TIMEOUT,
    KARTA_SD_INVALID_CSD,
    KARTA_SD_READ_ERROR,
    KARTA_SD_WRITE_ERROR,
    KARTA_SD_FILESYSTEM_ERROR,
    KARTA_SD_NOT_FOUND,
    KARTA_SD_ALREADY_EXISTS,
    KARTA_SD_END_OF_DIRECTORY,
    KARTA_SD_RESOURCE_UNAVAILABLE,
} karta_sd_result_t;

typedef enum {
    KARTA_SD_CARD_NONE = 0,
    KARTA_SD_CARD_SDSC,
    KARTA_SD_CARD_SDHC,
} karta_sd_card_type_t;

typedef enum {
    KARTA_SD_FILESYSTEM_UNKNOWN = 0,
    KARTA_SD_FILESYSTEM_FAT12,
    KARTA_SD_FILESYSTEM_FAT16,
    KARTA_SD_FILESYSTEM_FAT32,
} karta_sd_filesystem_t;

typedef enum {
    KARTA_SD_OPEN_READ = 1U << 0,
    KARTA_SD_OPEN_WRITE = 1U << 1,
    KARTA_SD_OPEN_CREATE = 1U << 2,
    KARTA_SD_OPEN_TRUNCATE = 1U << 3,
    KARTA_SD_OPEN_APPEND = 1U << 4,
    KARTA_SD_OPEN_EXCLUSIVE = 1U << 5,
} karta_sd_open_flags_t;

typedef struct {
    uint clock_pin;
    uint command_pin;
    uint data0_pin;
    PIO pio;
    uint32_t transfer_clock_hz;
    uint32_t *receive_workspace;
    size_t receive_workspace_words;
    uint8_t *verification_workspace;
    size_t verification_workspace_size;
    uint32_t (*fat_timestamp)(void *context);
    void *fat_timestamp_context;
} karta_sd_config_t;

typedef struct {
    bool initialized;
    bool mounted;
    karta_sd_result_t result;
    karta_sd_card_type_t card_type;
    karta_sd_filesystem_t filesystem;
    uint64_t capacity_bytes;
    uint32_t sector_count;
    uint32_t partition_lba;
    uint8_t manufacturer_id;
    char product_name[6];
} karta_sd_info_t;

typedef union {
    max_align_t alignment;
    uint8_t storage[KARTA_SD_FILE_STORAGE_SIZE];
} karta_sd_file_t;

typedef union {
    max_align_t alignment;
    uint8_t storage[KARTA_SD_DIRECTORY_STORAGE_SIZE];
} karta_sd_directory_t;

typedef struct {
    char name[256];
    uint64_t size;
    bool directory;
    bool read_only;
    bool hidden;
} karta_sd_directory_entry_t;

bool karta_sd_configure(const karta_sd_config_t *config);
bool karta_sd_initialize(void);
void karta_sd_deinitialize(void);
karta_sd_info_t karta_sd_info(void);
karta_sd_result_t karta_sd_last_result(void);

bool karta_sd_read_sectors(
    uint32_t lba,
    void *output,
    uint32_t count);
bool karta_sd_write_sectors(
    uint32_t lba,
    const void *input,
    uint32_t count);
bool karta_sd_sync(void);

bool karta_sd_mount(void);
void karta_sd_unmount(void);
bool karta_sd_is_mounted(void);

karta_sd_result_t karta_sd_file_open(
    karta_sd_file_t *file,
    const char *path,
    uint32_t flags);
karta_sd_result_t karta_sd_file_read(
    karta_sd_file_t *file,
    void *output,
    size_t size,
    size_t *bytes_read);
karta_sd_result_t karta_sd_file_write(
    karta_sd_file_t *file,
    const void *input,
    size_t size,
    size_t *bytes_written);
karta_sd_result_t karta_sd_file_seek(
    karta_sd_file_t *file,
    uint64_t offset);
uint64_t karta_sd_file_position(const karta_sd_file_t *file);
uint64_t karta_sd_file_size(const karta_sd_file_t *file);
karta_sd_result_t karta_sd_file_sync(karta_sd_file_t *file);
karta_sd_result_t karta_sd_file_close(karta_sd_file_t *file);

karta_sd_result_t karta_sd_directory_open(
    karta_sd_directory_t *directory,
    const char *path);
karta_sd_result_t karta_sd_directory_read(
    karta_sd_directory_t *directory,
    karta_sd_directory_entry_t *entry);
karta_sd_result_t karta_sd_directory_close(
    karta_sd_directory_t *directory);
karta_sd_result_t karta_sd_directory_create(const char *path);
karta_sd_result_t karta_sd_remove(const char *path);
karta_sd_result_t karta_sd_rename(
    const char *old_path,
    const char *new_path);

const char *karta_sd_result_string(karta_sd_result_t result);
const char *karta_sd_card_type_string(karta_sd_card_type_t type);
const char *karta_sd_filesystem_string(karta_sd_filesystem_t filesystem);

#endif
