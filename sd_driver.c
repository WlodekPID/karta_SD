#include "sd_driver.h"

#include "karta_sd_diagnostics.h"

#include "pico/mutex.h"

#include <stddef.h>
#include <string.h>

#define SD_MBR_PARTITION_OFFSET 446U
#define SD_MBR_PARTITION_SIZE 16U
#define SD_MBR_PARTITION_COUNT 4U
static sd_info_t info = {
    .result = SD_RESULT_DRIVER_UNAVAILABLE,
};
static sdio_session_t card_session;
static uint8_t *write_verification;
static size_t write_verification_size;
auto_init_mutex(card_mutex);

bool sd_driver_configure(
    uint8_t *verification_workspace,
    size_t verification_workspace_size)
{
    if (verification_workspace == NULL
        || verification_workspace_size < SDIO_SECTOR_SIZE
        || verification_workspace_size % SDIO_SECTOR_SIZE != 0U) {
        return false;
    }
    write_verification = verification_workspace;
    write_verification_size = verification_workspace_size;
    return true;
}

static uint16_t load_le16(const uint8_t *bytes)
{
    return (uint16_t)bytes[0]
        | (uint16_t)bytes[1] << 8U;
}

static uint32_t load_le32(const uint8_t *bytes)
{
    return (uint32_t)bytes[0]
        | (uint32_t)bytes[1] << 8U
        | (uint32_t)bytes[2] << 16U
        | (uint32_t)bytes[3] << 24U;
}

static bool has_boot_signature(const uint8_t sector[SDIO_SECTOR_SIZE])
{
    return sector[510] == 0x55U && sector[511] == 0xaaU;
}

static sd_filesystem_t filesystem_from_bpb(
    const uint8_t sector[SDIO_SECTOR_SIZE])
{
    uint32_t total_sectors;
    uint32_t fat_sectors;
    uint32_t root_directory_sectors;
    uint32_t non_data_sectors;
    uint32_t cluster_count;
    uint16_t root_entries;
    uint16_t reserved_sectors;
    uint8_t sectors_per_cluster;
    uint8_t fat_count;

    if (!has_boot_signature(sector)
        || load_le16(&sector[11]) != SDIO_SECTOR_SIZE) {
        return SD_FILESYSTEM_UNKNOWN;
    }

    sectors_per_cluster = sector[13];
    reserved_sectors = load_le16(&sector[14]);
    fat_count = sector[16];
    root_entries = load_le16(&sector[17]);
    total_sectors = load_le16(&sector[19]);
    if (total_sectors == 0U) {
        total_sectors = load_le32(&sector[32]);
    }
    fat_sectors = load_le16(&sector[22]);
    if (fat_sectors == 0U) {
        fat_sectors = load_le32(&sector[36]);
    }
    if (sectors_per_cluster == 0U
        || reserved_sectors == 0U
        || fat_count == 0U
        || fat_sectors == 0U
        || total_sectors == 0U) {
        return SD_FILESYSTEM_UNKNOWN;
    }

    root_directory_sectors =
        ((uint32_t)root_entries * 32U + SDIO_SECTOR_SIZE - 1U)
        / SDIO_SECTOR_SIZE;
    non_data_sectors = reserved_sectors
        + (uint32_t)fat_count * fat_sectors
        + root_directory_sectors;
    if (total_sectors <= non_data_sectors) {
        return SD_FILESYSTEM_UNKNOWN;
    }
    cluster_count =
        (total_sectors - non_data_sectors) / sectors_per_cluster;
    if (cluster_count < 4085U) {
        return SD_FILESYSTEM_FAT12;
    }
    if (cluster_count < 65525U) {
        return SD_FILESYSTEM_FAT16;
    }
    return SD_FILESYSTEM_FAT32;
}

static uint32_t find_fat_partition(
    const uint8_t sector[SDIO_SECTOR_SIZE])
{
    static const uint8_t fat_types[] = {
        0x01U,
        0x04U,
        0x06U,
        0x0bU,
        0x0cU,
        0x0eU,
    };

    if (!has_boot_signature(sector)) {
        return 0U;
    }
    for (size_t partition = 0U;
         partition < SD_MBR_PARTITION_COUNT;
         ++partition) {
        size_t offset = SD_MBR_PARTITION_OFFSET
            + partition * SD_MBR_PARTITION_SIZE;

        for (size_t type = 0U;
             type < sizeof(fat_types);
             ++type) {
            if (sector[offset + 4U] == fat_types[type]) {
                return load_le32(&sector[offset + 8U]);
            }
        }
    }
    return 0U;
}

static sd_result_t map_probe_result(sdio_probe_result_t result)
{
    switch (result) {
    case SDIO_PROBE_CARD_ABSENT:
        return SD_RESULT_NO_RESPONSE;
    case SDIO_PROBE_INVALID_CSD:
        return SD_RESULT_INVALID_CSD;
    case SDIO_PROBE_ACMD41_TIMEOUT:
        return SD_RESULT_INITIALIZATION_TIMEOUT;
    case SDIO_PROBE_OK:
        return SD_RESULT_OK;
    default:
        return SD_RESULT_READ_ERROR;
    }
}

static bool ensure_card_session(void)
{
    if (sdio_probe_session_valid(&card_session)) {
        return true;
    }

    sdio_probe_session_close(&card_session);
    if (!sdio_probe_session_open(&card_session)) {
        info.result = map_probe_result(card_session.card.result);
        info.initialized = false;
        return false;
    }
    if (info.sector_count != 0U
        && card_session.card.sector_count != info.sector_count) {
        info.result = SD_RESULT_READ_ERROR;
        info.initialized = false;
        sdio_probe_session_close(&card_session);
        return false;
    }
    return true;
}

bool sd_driver_init(void)
{
    uint8_t sector[SDIO_SECTOR_SIZE];
    sdio_sector0_info_t read;
    uint32_t partition_lba;
    bool initialized = false;

    mutex_enter_blocking(&card_mutex);
    sdio_probe_session_close(&card_session);
    memset(&info, 0, sizeof(info));
    if (write_verification == NULL) {
        info.result = SD_RESULT_DRIVER_UNAVAILABLE;
        goto done;
    }
    if (!sdio_probe_session_open(&card_session)) {
        info.result = map_probe_result(card_session.card.result);
        goto done;
    }

    read = sdio_probe_session_read_sector(
        &card_session,
        0U,
        sector);
    info.result = map_probe_result(read.result);
    if (read.result != SDIO_PROBE_OK) {
        goto done;
    }

    info.card_type = read.card.high_capacity
        ? SD_CARD_SDHC
        : SD_CARD_SDSC;
    info.sector_count = read.card.sector_count;
    info.capacity_bytes =
        (uint64_t)info.sector_count * SDIO_SECTOR_SIZE;
    info.manufacturer_id = read.card.manufacturer_id;
    memcpy(info.product_name, read.card.product_name, 5U);

    info.filesystem = filesystem_from_bpb(sector);
    if (info.filesystem != SD_FILESYSTEM_UNKNOWN) {
        info.partition_lba = 0U;
    } else {
        partition_lba = find_fat_partition(sector);
        if (partition_lba == 0U
            || partition_lba >= info.sector_count) {
            info.result = SD_RESULT_READ_ERROR;
            goto done;
        }
        read = sdio_probe_session_read_sector(
            &card_session,
            partition_lba,
            sector);
        if (read.result != SDIO_PROBE_OK) {
            info.result = map_probe_result(read.result);
            goto done;
        }
        info.filesystem = filesystem_from_bpb(sector);
        if (info.filesystem == SD_FILESYSTEM_UNKNOWN) {
            info.result = SD_RESULT_READ_ERROR;
            goto done;
        }
        info.partition_lba = partition_lba;
    }

    info.initialized = true;
    info.result = SD_RESULT_OK;
    initialized = true;

done:
    if (!initialized) {
        sdio_probe_session_close(&card_session);
    }
    mutex_exit(&card_mutex);
    return initialized;
}

void sd_driver_deinit(void)
{
    mutex_enter_blocking(&card_mutex);
    sdio_probe_session_close(&card_session);
    memset(&info, 0, sizeof(info));
    info.result = SD_RESULT_DRIVER_UNAVAILABLE;
    mutex_exit(&card_mutex);
}

bool sd_driver_read_sectors(
    uint32_t lba,
    uint8_t *output,
    uint32_t count)
{
    bool success = false;

    mutex_enter_blocking(&card_mutex);
    if (!info.initialized
        || output == NULL
        || count == 0U
        || lba >= info.sector_count
        || count > info.sector_count - lba) {
        info.result = SD_RESULT_READ_ERROR;
        goto done;
    }

    if (!ensure_card_session()) {
        goto done;
    }
    {
        sdio_probe_result_t result =
            sdio_probe_session_read_sectors(
                &card_session,
                lba,
                output,
                count);

        if (result != SDIO_PROBE_OK) {
            info.result = map_probe_result(result);
            info.initialized = false;
            sdio_probe_session_close(&card_session);
            goto done;
        }
    }

    info.result = SD_RESULT_OK;
    success = true;

done:
    mutex_exit(&card_mutex);
    return success;
}

bool sd_driver_write_sectors(
    uint32_t lba,
    const uint8_t *input,
    uint32_t count)
{
    bool success = false;

    mutex_enter_blocking(&card_mutex);
    if (!info.initialized
        || input == NULL
        || count == 0U
        || lba >= info.sector_count
        || count > info.sector_count - lba
        || !ensure_card_session()) {
        info.result = SD_RESULT_WRITE_ERROR;
        goto done;
    }

    if (sdio_probe_session_write_sectors(
            &card_session,
            lba,
            input,
            count) != SDIO_PROBE_OK) {
        info.result = SD_RESULT_WRITE_ERROR;
        info.initialized = false;
        sdio_probe_session_close(&card_session);
        goto done;
    }

    if (write_verification == NULL
        || write_verification_size < SDIO_SECTOR_SIZE) {
        info.result = SD_RESULT_WRITE_ERROR;
        info.initialized = false;
        sdio_probe_session_close(&card_session);
        goto done;
    }
    for (uint32_t index = 0U; index < count;) {
        uint32_t verify_count = count - index;
        size_t verify_size;

        if (verify_count
            > write_verification_size / SDIO_SECTOR_SIZE) {
            verify_count =
                write_verification_size / SDIO_SECTOR_SIZE;
        }
        verify_size = (size_t)verify_count * SDIO_SECTOR_SIZE;
        if (sdio_probe_session_read_sectors(
                &card_session,
                lba + index,
                write_verification,
                verify_count) != SDIO_PROBE_OK
            || memcmp(
                input + (size_t)index * SDIO_SECTOR_SIZE,
                write_verification,
                verify_size) != 0) {
            info.result = SD_RESULT_WRITE_ERROR;
            info.initialized = false;
            sdio_probe_session_close(&card_session);
            goto done;
        }
        index += verify_count;
    }

    info.result = SD_RESULT_OK;
    success = true;

done:
    mutex_exit(&card_mutex);
    return success;
}

bool sd_driver_sync(void)
{
    bool synchronized;

    mutex_enter_blocking(&card_mutex);
    if (!info.initialized) {
        synchronized = false;
    } else {
        info.result = SD_RESULT_OK;
        synchronized = true;
    }
    mutex_exit(&card_mutex);
    return synchronized;
}

sd_info_t sd_driver_info(void)
{
    sd_info_t snapshot;

    mutex_enter_blocking(&card_mutex);
    snapshot = info;
    mutex_exit(&card_mutex);
    return snapshot;
}

const char *sd_result_string(sd_result_t result)
{
    switch (result) {
    case SD_RESULT_OK:
        return "ok";
    case SD_RESULT_NO_RESPONSE:
        return "no_response";
    case SD_RESULT_UNSUPPORTED_CARD:
        return "unsupported_card";
    case SD_RESULT_INITIALIZATION_TIMEOUT:
        return "initialization_timeout";
    case SD_RESULT_READ_ERROR:
        return "read_error";
    case SD_RESULT_INVALID_CSD:
        return "invalid_csd";
    case SD_RESULT_WRITE_ERROR:
        return "write_error";
    case SD_RESULT_DRIVER_UNAVAILABLE:
        return "driver_unavailable";
    default:
        return "unknown";
    }
}

const char *sd_card_type_string(sd_card_type_t type)
{
    switch (type) {
    case SD_CARD_SDSC:
        return "SDSC";
    case SD_CARD_SDHC:
        return "SDHC";
    case SD_CARD_NONE:
    default:
        return "none";
    }
}

const char *sd_filesystem_string(sd_filesystem_t filesystem)
{
    switch (filesystem) {
    case SD_FILESYSTEM_FAT12:
        return "FAT12";
    case SD_FILESYSTEM_FAT16:
        return "FAT16";
    case SD_FILESYSTEM_FAT32:
        return "FAT32";
    case SD_FILESYSTEM_UNKNOWN:
    default:
        return "unknown";
    }
}
