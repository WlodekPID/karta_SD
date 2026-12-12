#include "ff.h"
#include "diskio.h"

#include "sd_driver.h"

#include <stddef.h>
#include <stdint.h>

uint32_t karta_sd_fat_timestamp(void);

DSTATUS disk_status(BYTE drive)
{
    sd_info_t card = sd_driver_info();

    return drive == 0U && card.initialized ? 0U : STA_NOINIT;
}

DSTATUS disk_initialize(BYTE drive)
{
    return disk_status(drive);
}

DRESULT disk_read(
    BYTE drive,
    BYTE *buffer,
    LBA_t sector,
    UINT count)
{
    if (drive != 0U || buffer == NULL || count == 0U) {
        return RES_PARERR;
    }
    return sd_driver_read_sectors(
        (uint32_t)sector,
        buffer,
        (uint32_t)count)
        ? RES_OK
        : RES_ERROR;
}

#if FF_FS_READONLY == 0
DRESULT disk_write(
    BYTE drive,
    const BYTE *buffer,
    LBA_t sector,
    UINT count)
{
    if (drive != 0U || buffer == NULL || count == 0U) {
        return RES_PARERR;
    }
    return sd_driver_write_sectors(
        (uint32_t)sector,
        buffer,
        (uint32_t)count)
        ? RES_OK
        : RES_ERROR;
}
#endif

DRESULT disk_ioctl(BYTE drive, BYTE command, void *buffer)
{
    sd_info_t card;

    if (drive != 0U) {
        return RES_PARERR;
    }
    card = sd_driver_info();
    switch (command) {
    case CTRL_SYNC:
        return sd_driver_sync() ? RES_OK : RES_ERROR;
    case GET_SECTOR_COUNT:
        *(LBA_t *)buffer = card.sector_count;
        return RES_OK;
    case GET_SECTOR_SIZE:
        *(WORD *)buffer = 512U;
        return RES_OK;
    case GET_BLOCK_SIZE:
        *(DWORD *)buffer = 1U;
        return RES_OK;
    default:
        return RES_PARERR;
    }
}

DWORD get_fattime(void)
{
    return karta_sd_fat_timestamp();
}
