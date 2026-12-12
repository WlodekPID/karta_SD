#ifndef KARTA_SD_DIAGNOSTICS_H
#define KARTA_SD_DIAGNOSTICS_H

#include <stdbool.h>
#include <stdint.h>

#define SDIO_SECTOR_SIZE 512U

typedef enum {
    SDIO_PROBE_OK = 0,
    SDIO_PROBE_CARD_ABSENT,
    SDIO_PROBE_CMD0_FAILED,
    SDIO_PROBE_CMD8_FAILED,
    SDIO_PROBE_ACMD41_TIMEOUT,
    SDIO_PROBE_CMD2_FAILED,
    SDIO_PROBE_CMD3_FAILED,
    SDIO_PROBE_CMD9_FAILED,
    SDIO_PROBE_INVALID_CSD,
    SDIO_PROBE_CMD7_FAILED,
    SDIO_PROBE_ACMD6_FAILED,
    SDIO_PROBE_CMD17_FAILED,
    SDIO_PROBE_CMD18_FAILED,
    SDIO_PROBE_CMD12_FAILED,
    SDIO_PROBE_CMD24_FAILED,
    SDIO_PROBE_CMD25_FAILED,
    SDIO_PROBE_CMD13_FAILED,
    SDIO_PROBE_ACMD23_FAILED,
    SDIO_PROBE_DATA_TIMEOUT,
    SDIO_PROBE_PIO_FAILED,
    SDIO_PROBE_DATA_CRC_FAILED,
    SDIO_PROBE_DATA_END_FAILED,
    SDIO_PROBE_WRITE_RESPONSE_FAILED,
} sdio_probe_result_t;

typedef struct {
    sdio_probe_result_t result;
    bool card_detected;
    bool high_capacity;
    bool wide_bus;
    bool high_speed_supported;
    uint16_t rca;
    uint32_t sector_count;
    uint8_t manufacturer_id;
    char product_name[6];
} sdio_probe_info_t;

typedef struct {
    sdio_probe_result_t result;
    sdio_probe_info_t card;
    uint16_t calculated_crc[4];
    uint16_t received_crc[4];
} sdio_sector0_info_t;

typedef struct {
    bool active;
    uint32_t generation;
    sdio_probe_info_t card;
} sdio_session_t;

sdio_probe_info_t sdio_probe_run(void);
bool sdio_probe_session_open(sdio_session_t *session);
bool sdio_probe_session_valid(const sdio_session_t *session);
sdio_sector0_info_t sdio_probe_session_read_sector(
    sdio_session_t *session,
    uint32_t lba,
    uint8_t data[SDIO_SECTOR_SIZE]);
sdio_probe_result_t sdio_probe_session_read_sectors(
    sdio_session_t *session,
    uint32_t lba,
    uint8_t *data,
    uint32_t count);
sdio_probe_result_t sdio_probe_session_write_sector(
    sdio_session_t *session,
    uint32_t lba,
    const uint8_t data[SDIO_SECTOR_SIZE]);
sdio_probe_result_t sdio_probe_session_write_sectors(
    sdio_session_t *session,
    uint32_t lba,
    const uint8_t *data,
    uint32_t count);
void sdio_probe_session_close(sdio_session_t *session);
uint8_t sdio_probe_last_write_token(void);
uint32_t sdio_probe_last_write_block(void);
sdio_sector0_info_t sdio_probe_read_sector(
    uint32_t lba,
    uint8_t data[SDIO_SECTOR_SIZE]);
sdio_sector0_info_t sdio_probe_read_sector0(
    uint8_t data[SDIO_SECTOR_SIZE]);
sdio_probe_result_t sdio_probe_read_sectors(
    uint32_t lba,
    uint8_t *data,
    uint32_t count);
const char *sdio_probe_result_string(sdio_probe_result_t result);

#endif
