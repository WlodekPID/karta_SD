#include "karta_sd.h"

#include "ff.h"
#include "sd_driver.h"
#include "sd_filesystem.h"
#include "sdio_pio.h"
#include "sdio_probe_internal.h"

#include "pico/mutex.h"

#include <limits.h>
#include <stdatomic.h>
#include <string.h>

static karta_sd_config_t active_config;
static bool configured;
static _Atomic karta_sd_result_t last_result =
    KARTA_SD_NOT_CONFIGURED;
auto_init_mutex(filesystem_mutex);

_Static_assert(
    sizeof(FIL) <= KARTA_SD_FILE_STORAGE_SIZE,
    "KARTA_SD_FILE_STORAGE_SIZE is too small");
_Static_assert(
    sizeof(DIR) <= KARTA_SD_DIRECTORY_STORAGE_SIZE,
    "KARTA_SD_DIRECTORY_STORAGE_SIZE is too small");

static FIL *file_handle(karta_sd_file_t *file)
{
    return (FIL *)file->storage;
}

static const FIL *const_file_handle(const karta_sd_file_t *file)
{
    return (const FIL *)file->storage;
}

static DIR *directory_handle(karta_sd_directory_t *directory)
{
    return (DIR *)directory->storage;
}

static karta_sd_result_t map_filesystem_result(FRESULT result)
{
    switch (result) {
    case FR_OK:
        return KARTA_SD_OK;
    case FR_NO_FILE:
    case FR_NO_PATH:
        return KARTA_SD_NOT_FOUND;
    case FR_EXIST:
        return KARTA_SD_ALREADY_EXISTS;
    case FR_INVALID_PARAMETER:
    case FR_INVALID_NAME:
        return KARTA_SD_INVALID_ARGUMENT;
    case FR_NOT_READY:
        return KARTA_SD_NO_CARD;
    default:
        return KARTA_SD_FILESYSTEM_ERROR;
    }
}

static karta_sd_result_t map_driver_result(sd_result_t result)
{
    switch (result) {
    case SD_RESULT_OK:
        return KARTA_SD_OK;
    case SD_RESULT_NO_RESPONSE:
        return KARTA_SD_NO_CARD;
    case SD_RESULT_UNSUPPORTED_CARD:
        return KARTA_SD_UNSUPPORTED_CARD;
    case SD_RESULT_INITIALIZATION_TIMEOUT:
        return KARTA_SD_INITIALIZATION_TIMEOUT;
    case SD_RESULT_WRITE_ERROR:
        return KARTA_SD_WRITE_ERROR;
    case SD_RESULT_DRIVER_UNAVAILABLE:
        return KARTA_SD_RESOURCE_UNAVAILABLE;
    case SD_RESULT_INVALID_CSD:
        return KARTA_SD_INVALID_CSD;
    case SD_RESULT_READ_ERROR:
    default:
        return KARTA_SD_READ_ERROR;
    }
}

static karta_sd_result_t set_filesystem_result(FRESULT result)
{
    last_result = map_filesystem_result(result);
    return last_result;
}

bool karta_sd_configure(const karta_sd_config_t *config)
{
    if (config == NULL
        || config->pio == NULL
        || config->clock_pin >= NUM_BANK0_GPIOS
        || config->command_pin >= NUM_BANK0_GPIOS
        || config->data0_pin + 3U >= NUM_BANK0_GPIOS
        || config->clock_pin == config->command_pin
        || (config->clock_pin >= config->data0_pin
            && config->clock_pin <= config->data0_pin + 3U)
        || (config->command_pin >= config->data0_pin
            && config->command_pin <= config->data0_pin + 3U)
        || config->transfer_clock_hz == 0U
        || config->receive_workspace == NULL
        || config->receive_workspace_words
            < KARTA_SD_RX_WORDS_PER_SECTOR
        || config->verification_workspace == NULL
        || config->verification_workspace_size < KARTA_SD_SECTOR_SIZE
        || config->verification_workspace_size % KARTA_SD_SECTOR_SIZE != 0U) {
        last_result = KARTA_SD_INVALID_ARGUMENT;
        return false;
    }

    active_config = *config;
    if (!sdio_pio_configure(
            config->pio,
            config->clock_pin,
            config->data0_pin,
            config->transfer_clock_hz)
        || !sdio_probe_configure(
            config->clock_pin,
            config->command_pin,
            config->data0_pin,
            config->receive_workspace,
            config->receive_workspace_words)
        || !sd_driver_configure(
            config->verification_workspace,
            config->verification_workspace_size)) {
        last_result = KARTA_SD_INVALID_ARGUMENT;
        return false;
    }

    configured = true;
    last_result = KARTA_SD_OK;
    return true;
}

bool karta_sd_initialize(void)
{
    if (!configured) {
        last_result = KARTA_SD_NOT_CONFIGURED;
        return false;
    }
    if (!sd_driver_init()) {
        last_result = map_driver_result(sd_driver_info().result);
        return false;
    }
    last_result = KARTA_SD_OK;
    return true;
}

void karta_sd_deinitialize(void)
{
    karta_sd_unmount();
    sd_driver_deinit();
}

karta_sd_info_t karta_sd_info(void)
{
    sd_info_t source = sd_driver_info();
    bool mounted;

    mutex_enter_blocking(&filesystem_mutex);
    mounted = sd_filesystem_is_mounted();
    mutex_exit(&filesystem_mutex);
    karta_sd_info_t result = {
        .initialized = source.initialized,
        .mounted = mounted,
        .result = map_driver_result(source.result),
        .card_type = (karta_sd_card_type_t)source.card_type,
        .filesystem = (karta_sd_filesystem_t)source.filesystem,
        .capacity_bytes = source.capacity_bytes,
        .sector_count = source.sector_count,
        .partition_lba = source.partition_lba,
        .manufacturer_id = source.manufacturer_id,
    };

    memcpy(result.product_name, source.product_name, sizeof(result.product_name));
    return result;
}

karta_sd_result_t karta_sd_last_result(void)
{
    return atomic_load(&last_result);
}

bool karta_sd_read_sectors(
    uint32_t lba,
    void *output,
    uint32_t count)
{
    bool success = sd_driver_read_sectors(lba, output, count);

    last_result = success
        ? KARTA_SD_OK
        : map_driver_result(sd_driver_info().result);
    return success;
}

bool karta_sd_write_sectors(
    uint32_t lba,
    const void *input,
    uint32_t count)
{
    bool success = sd_driver_write_sectors(lba, input, count);

    last_result = success
        ? KARTA_SD_OK
        : map_driver_result(sd_driver_info().result);
    return success;
}

bool karta_sd_sync(void)
{
    bool success = sd_driver_sync();

    last_result = success
        ? KARTA_SD_OK
        : map_driver_result(sd_driver_info().result);
    return success;
}

bool karta_sd_mount(void)
{
    bool success;

    mutex_enter_blocking(&filesystem_mutex);
    success = sd_filesystem_mount();
    mutex_exit(&filesystem_mutex);
    last_result = success ? KARTA_SD_OK : KARTA_SD_FILESYSTEM_ERROR;
    return success;
}

void karta_sd_unmount(void)
{
    mutex_enter_blocking(&filesystem_mutex);
    sd_filesystem_unmount();
    mutex_exit(&filesystem_mutex);
}

bool karta_sd_is_mounted(void)
{
    bool mounted;

    mutex_enter_blocking(&filesystem_mutex);
    mounted = sd_filesystem_is_mounted();
    mutex_exit(&filesystem_mutex);
    return mounted;
}

karta_sd_result_t karta_sd_file_open(
    karta_sd_file_t *file,
    const char *path,
    uint32_t flags)
{
    BYTE mode = 0U;
    FRESULT result;
    uint32_t creation_flags = flags
        & (KARTA_SD_OPEN_CREATE
            | KARTA_SD_OPEN_TRUNCATE
            | KARTA_SD_OPEN_APPEND
            | KARTA_SD_OPEN_EXCLUSIVE);

    if (file == NULL || path == NULL
        || (flags & (KARTA_SD_OPEN_READ | KARTA_SD_OPEN_WRITE)) == 0U
        || (creation_flags != 0U
            && (creation_flags & (creation_flags - 1U)) != 0U)) {
        return set_filesystem_result(FR_INVALID_PARAMETER);
    }
    if ((flags & KARTA_SD_OPEN_READ) != 0U) {
        mode |= FA_READ;
    }
    if ((flags & KARTA_SD_OPEN_WRITE) != 0U) {
        mode |= FA_WRITE;
    }
    if ((flags & KARTA_SD_OPEN_APPEND) != 0U) {
        mode |= FA_OPEN_APPEND;
    } else if ((flags & KARTA_SD_OPEN_EXCLUSIVE) != 0U) {
        mode |= FA_CREATE_NEW;
    } else if ((flags & KARTA_SD_OPEN_TRUNCATE) != 0U) {
        mode |= FA_CREATE_ALWAYS;
    } else if ((flags & KARTA_SD_OPEN_CREATE) != 0U) {
        mode |= FA_OPEN_ALWAYS;
    } else {
        mode |= FA_OPEN_EXISTING;
    }

    memset(file, 0, sizeof(*file));
    mutex_enter_blocking(&filesystem_mutex);
    result = f_open(file_handle(file), path, mode);
    mutex_exit(&filesystem_mutex);
    return set_filesystem_result(result);
}

karta_sd_result_t karta_sd_file_read(
    karta_sd_file_t *file,
    void *output,
    size_t size,
    size_t *bytes_read)
{
    UINT transferred = 0U;
    FRESULT result;

    if (file == NULL || (output == NULL && size != 0U)
        || size > UINT_MAX) {
        return set_filesystem_result(FR_INVALID_PARAMETER);
    }
    mutex_enter_blocking(&filesystem_mutex);
    result = f_read(file_handle(file), output, (UINT)size, &transferred);
    mutex_exit(&filesystem_mutex);
    if (bytes_read != NULL) {
        *bytes_read = transferred;
    }
    return set_filesystem_result(result);
}

karta_sd_result_t karta_sd_file_write(
    karta_sd_file_t *file,
    const void *input,
    size_t size,
    size_t *bytes_written)
{
    UINT transferred = 0U;
    FRESULT result;

    if (file == NULL || (input == NULL && size != 0U)
        || size > UINT_MAX) {
        return set_filesystem_result(FR_INVALID_PARAMETER);
    }
    mutex_enter_blocking(&filesystem_mutex);
    result = f_write(file_handle(file), input, (UINT)size, &transferred);
    mutex_exit(&filesystem_mutex);
    if (bytes_written != NULL) {
        *bytes_written = transferred;
    }
    if (result == FR_OK && transferred != size) {
        last_result = KARTA_SD_WRITE_ERROR;
        return last_result;
    }
    return set_filesystem_result(result);
}

karta_sd_result_t karta_sd_file_seek(
    karta_sd_file_t *file,
    uint64_t offset)
{
    FRESULT result;

    if (file == NULL || offset > (FSIZE_t)-1) {
        return set_filesystem_result(FR_INVALID_PARAMETER);
    }
    mutex_enter_blocking(&filesystem_mutex);
    result = f_lseek(file_handle(file), (FSIZE_t)offset);
    mutex_exit(&filesystem_mutex);
    return set_filesystem_result(result);
}

uint64_t karta_sd_file_position(const karta_sd_file_t *file)
{
    uint64_t position;

    if (file == NULL) {
        return 0U;
    }
    mutex_enter_blocking(&filesystem_mutex);
    position = f_tell(const_file_handle(file));
    mutex_exit(&filesystem_mutex);
    return position;
}

uint64_t karta_sd_file_size(const karta_sd_file_t *file)
{
    uint64_t size;

    if (file == NULL) {
        return 0U;
    }
    mutex_enter_blocking(&filesystem_mutex);
    size = f_size(const_file_handle(file));
    mutex_exit(&filesystem_mutex);
    return size;
}

karta_sd_result_t karta_sd_file_sync(karta_sd_file_t *file)
{
    FRESULT result;

    if (file == NULL) {
        return set_filesystem_result(FR_INVALID_PARAMETER);
    }
    mutex_enter_blocking(&filesystem_mutex);
    result = f_sync(file_handle(file));
    mutex_exit(&filesystem_mutex);
    return set_filesystem_result(result);
}

karta_sd_result_t karta_sd_file_close(karta_sd_file_t *file)
{
    FRESULT result;

    if (file == NULL) {
        return set_filesystem_result(FR_INVALID_PARAMETER);
    }
    mutex_enter_blocking(&filesystem_mutex);
    result = f_close(file_handle(file));
    mutex_exit(&filesystem_mutex);
    memset(file, 0, sizeof(*file));
    return set_filesystem_result(result);
}

karta_sd_result_t karta_sd_directory_open(
    karta_sd_directory_t *directory,
    const char *path)
{
    FRESULT result;

    if (directory == NULL || path == NULL) {
        return set_filesystem_result(FR_INVALID_PARAMETER);
    }
    memset(directory, 0, sizeof(*directory));
    mutex_enter_blocking(&filesystem_mutex);
    result = f_opendir(directory_handle(directory), path);
    mutex_exit(&filesystem_mutex);
    return set_filesystem_result(result);
}

karta_sd_result_t karta_sd_directory_read(
    karta_sd_directory_t *directory,
    karta_sd_directory_entry_t *entry)
{
    FILINFO info = {0};
    FRESULT result;

    if (directory == NULL || entry == NULL) {
        return set_filesystem_result(FR_INVALID_PARAMETER);
    }
    mutex_enter_blocking(&filesystem_mutex);
    result = f_readdir(directory_handle(directory), &info);
    mutex_exit(&filesystem_mutex);
    if (result == FR_OK && info.fname[0] == '\0') {
        last_result = KARTA_SD_END_OF_DIRECTORY;
        return last_result;
    }
    if (result != FR_OK) {
        return set_filesystem_result(result);
    }
    memset(entry, 0, sizeof(*entry));
    memcpy(
        entry->name,
        info.fname,
        strnlen(info.fname, sizeof(entry->name) - 1U));
    entry->size = info.fsize;
    entry->directory = (info.fattrib & AM_DIR) != 0U;
    entry->read_only = (info.fattrib & AM_RDO) != 0U;
    entry->hidden = (info.fattrib & AM_HID) != 0U;
    last_result = KARTA_SD_OK;
    return last_result;
}

karta_sd_result_t karta_sd_directory_close(
    karta_sd_directory_t *directory)
{
    FRESULT result;

    if (directory == NULL) {
        return set_filesystem_result(FR_INVALID_PARAMETER);
    }
    mutex_enter_blocking(&filesystem_mutex);
    result = f_closedir(directory_handle(directory));
    mutex_exit(&filesystem_mutex);
    memset(directory, 0, sizeof(*directory));
    return set_filesystem_result(result);
}

karta_sd_result_t karta_sd_directory_create(const char *path)
{
    FRESULT result;

    if (path == NULL) {
        return set_filesystem_result(FR_INVALID_PARAMETER);
    }
    mutex_enter_blocking(&filesystem_mutex);
    result = f_mkdir(path);
    mutex_exit(&filesystem_mutex);
    return set_filesystem_result(result);
}

karta_sd_result_t karta_sd_remove(const char *path)
{
    FRESULT result;

    if (path == NULL) {
        return set_filesystem_result(FR_INVALID_PARAMETER);
    }
    mutex_enter_blocking(&filesystem_mutex);
    result = f_unlink(path);
    mutex_exit(&filesystem_mutex);
    return set_filesystem_result(result);
}

karta_sd_result_t karta_sd_rename(
    const char *old_path,
    const char *new_path)
{
    FRESULT result;

    if (old_path == NULL || new_path == NULL) {
        return set_filesystem_result(FR_INVALID_PARAMETER);
    }
    mutex_enter_blocking(&filesystem_mutex);
    result = f_rename(old_path, new_path);
    mutex_exit(&filesystem_mutex);
    return set_filesystem_result(result);
}

uint32_t karta_sd_fat_timestamp(void)
{
    return active_config.fat_timestamp == NULL
        ? 0U
        : active_config.fat_timestamp(active_config.fat_timestamp_context);
}

const char *karta_sd_result_string(karta_sd_result_t result)
{
    switch (result) {
    case KARTA_SD_OK:
        return "ok";
    case KARTA_SD_NOT_CONFIGURED:
        return "not_configured";
    case KARTA_SD_INVALID_ARGUMENT:
        return "invalid_argument";
    case KARTA_SD_NO_CARD:
        return "no_response";
    case KARTA_SD_UNSUPPORTED_CARD:
        return "unsupported_card";
    case KARTA_SD_INITIALIZATION_TIMEOUT:
        return "initialization_timeout";
    case KARTA_SD_INVALID_CSD:
        return "invalid_csd";
    case KARTA_SD_READ_ERROR:
        return "read_error";
    case KARTA_SD_WRITE_ERROR:
        return "write_error";
    case KARTA_SD_FILESYSTEM_ERROR:
        return "filesystem_error";
    case KARTA_SD_NOT_FOUND:
        return "not_found";
    case KARTA_SD_ALREADY_EXISTS:
        return "already_exists";
    case KARTA_SD_END_OF_DIRECTORY:
        return "end_of_directory";
    case KARTA_SD_RESOURCE_UNAVAILABLE:
        return "driver_unavailable";
    default:
        return "unknown";
    }
}

const char *karta_sd_card_type_string(karta_sd_card_type_t type)
{
    switch (type) {
    case KARTA_SD_CARD_SDSC:
        return "SDSC";
    case KARTA_SD_CARD_SDHC:
        return "SDHC";
    case KARTA_SD_CARD_NONE:
    default:
        return "none";
    }
}

const char *karta_sd_filesystem_string(
    karta_sd_filesystem_t filesystem)
{
    switch (filesystem) {
    case KARTA_SD_FILESYSTEM_FAT12:
        return "FAT12";
    case KARTA_SD_FILESYSTEM_FAT16:
        return "FAT16";
    case KARTA_SD_FILESYSTEM_FAT32:
        return "FAT32";
    case KARTA_SD_FILESYSTEM_UNKNOWN:
    default:
        return "unknown";
    }
}
