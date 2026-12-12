#ifndef KARTA_SD_SDIO_PROBE_INTERNAL_H
#define KARTA_SD_SDIO_PROBE_INTERNAL_H

#include "karta_sd_diagnostics.h"

#include <stddef.h>
#include <stdint.h>

bool sdio_probe_configure(
    unsigned int clock_pin,
    unsigned int command_pin,
    unsigned int data0_pin,
    uint32_t *receive_workspace,
    size_t receive_workspace_words);

#endif
