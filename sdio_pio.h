#ifndef LUAMCU_FIRMWARE_SDIO_PIO_H
#define LUAMCU_FIRMWARE_SDIO_PIO_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "hardware/pio.h"

#define SDIO_PIO_BLOCK_WORDS 130U

bool sdio_pio_configure(
    PIO pio,
    unsigned int clock_pin,
    unsigned int data0_pin,
    uint32_t clock_hz);
void sdio_pio_set_clock_hz(uint32_t clock_hz);
bool sdio_pio_read_nibbles(
    uint8_t *output,
    size_t nibble_count,
    uint32_t timeout_ms);
bool sdio_pio_read_blocks(
    uint32_t *output,
    uint32_t block_count,
    uint32_t timeout_ms);
bool sdio_pio_write_nibbles(
    const uint8_t *input,
    size_t nibble_count,
    uint32_t timeout_ms);

#endif
