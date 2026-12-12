#ifndef LUAMCU_FIRMWARE_SD_FILESYSTEM_H
#define LUAMCU_FIRMWARE_SD_FILESYSTEM_H

#include <stdbool.h>

bool sd_filesystem_mount(void);
void sd_filesystem_unmount(void);
bool sd_filesystem_is_mounted(void);

#endif
