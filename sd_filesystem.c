#include "sd_filesystem.h"

#include "ff.h"
#include "sd_driver.h"

#include <stddef.h>

static FATFS filesystem;
static bool mounted;

bool sd_filesystem_mount(void)
{
    if (mounted) {
        return true;
    }
    if (!sd_driver_info().initialized
        || f_mount(&filesystem, "", 1U) != FR_OK) {
        return false;
    }
    mounted = true;
    return true;
}

void sd_filesystem_unmount(void)
{
    if (mounted) {
        (void)f_mount(NULL, "", 0U);
        mounted = false;
    }
}

bool sd_filesystem_is_mounted(void)
{
    return mounted;
}
