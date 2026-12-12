#include "sdio_pio.h"

#include "sdio_rx.pio.h"
#include "sdio_tx.pio.h"

#include "hardware/clocks.h"
#include "hardware/dma.h"
#include "hardware/gpio.h"
#include "hardware/pio.h"
#include "pico/stdlib.h"

#include <string.h>

#define SDIO_PIO_DEFAULT_CLOCK_HZ 20000000U
#define SDIO_PIO_MAX_WORDS 132U

static int state_machine = -1;
static int dma_channel = -1;
static uint rx_program_offset;
static uint rx_multiblock_program_offset;
static uint tx_program_offset;
static bool resources_checked;
static bool resources_available;
static uint32_t sdio_pio_clock_hz = SDIO_PIO_DEFAULT_CLOCK_HZ;
static uint32_t dma_words[SDIO_PIO_MAX_WORDS];
static PIO active_pio;
static unsigned int clock_pin;
static unsigned int data0_pin;

#undef pio2
#define pio2 active_pio
#define LUAMCU_PIN_SD_CLK clock_pin
#define LUAMCU_PIN_SD_DAT0 data0_pin
#define LUAMCU_PIN_SD_DAT1 (data0_pin + 1U)
#define LUAMCU_PIN_SD_DAT2 (data0_pin + 2U)
#define LUAMCU_PIN_SD_DAT3 (data0_pin + 3U)

bool sdio_pio_configure(
    PIO configured_pio,
    unsigned int configured_clock_pin,
    unsigned int configured_data0_pin,
    uint32_t clock_hz)
{
    if (configured_pio == NULL
        || clock_hz == 0U
        || resources_checked) {
        return false;
    }
    active_pio = configured_pio;
    clock_pin = configured_clock_pin;
    data0_pin = configured_data0_pin;
    sdio_pio_clock_hz = clock_hz;
    return true;
}

void sdio_pio_set_clock_hz(uint32_t clock_hz)
{
    if (clock_hz != 0U) {
        sdio_pio_clock_hz = clock_hz;
    }
}

static void restore_sio_pins(void)
{
    gpio_set_function(LUAMCU_PIN_SD_CLK, GPIO_FUNC_SIO);
    gpio_init(LUAMCU_PIN_SD_CLK);
    gpio_put(LUAMCU_PIN_SD_CLK, false);
    gpio_set_dir(LUAMCU_PIN_SD_CLK, GPIO_OUT);

    for (uint pin = LUAMCU_PIN_SD_DAT0;
         pin <= LUAMCU_PIN_SD_DAT3;
         ++pin) {
        gpio_set_function(pin, GPIO_FUNC_SIO);
        gpio_init(pin);
        gpio_set_dir(pin, GPIO_IN);
        gpio_pull_up(pin);
    }
}

static bool ensure_resources(void)
{
    if (resources_checked) {
        return resources_available;
    }
    resources_checked = true;

    state_machine = pio_claim_unused_sm(pio2, false);
    if (state_machine < 0
        || !pio_can_add_program(pio2, &sdio_rx_program)) {
        return false;
    }
    rx_program_offset = pio_add_program(pio2, &sdio_rx_program);
    if (!pio_can_add_program(pio2, &sdio_rx_multiblock_program)) {
        pio_remove_program(
            pio2,
            &sdio_rx_program,
            rx_program_offset);
        pio_sm_unclaim(pio2, (uint)state_machine);
        state_machine = -1;
        return false;
    }
    rx_multiblock_program_offset =
        pio_add_program(pio2, &sdio_rx_multiblock_program);
    if (!pio_can_add_program(pio2, &sdio_tx_program)) {
        pio_remove_program(
            pio2,
            &sdio_rx_multiblock_program,
            rx_multiblock_program_offset);
        pio_remove_program(
            pio2,
            &sdio_rx_program,
            rx_program_offset);
        pio_sm_unclaim(pio2, (uint)state_machine);
        state_machine = -1;
        return false;
    }
    tx_program_offset = pio_add_program(pio2, &sdio_tx_program);
    dma_channel = dma_claim_unused_channel(false);
    if (dma_channel < 0) {
        pio_remove_program(
            pio2,
            &sdio_tx_program,
            tx_program_offset);
        pio_remove_program(
            pio2,
            &sdio_rx_multiblock_program,
            rx_multiblock_program_offset);
        pio_remove_program(
            pio2,
            &sdio_rx_program,
            rx_program_offset);
        pio_sm_unclaim(pio2, (uint)state_machine);
        state_machine = -1;
        return false;
    }

    resources_available = true;
    return true;
}

bool sdio_pio_read_blocks(
    uint32_t *output,
    uint32_t block_count,
    uint32_t timeout_ms)
{
    pio_sm_config state_config;
    dma_channel_config dma_config;
    absolute_time_t deadline;
    size_t word_count;

    if (output == NULL || block_count == 0U
        || !ensure_resources()) {
        return false;
    }
    word_count = (size_t)block_count * SDIO_PIO_BLOCK_WORDS;

    pio_gpio_init(pio2, LUAMCU_PIN_SD_CLK);
    for (uint pin = LUAMCU_PIN_SD_DAT0;
         pin <= LUAMCU_PIN_SD_DAT3;
         ++pin) {
        pio_gpio_init(pio2, pin);
    }

    state_config = sdio_rx_multiblock_program_get_default_config(
        rx_multiblock_program_offset);
    sm_config_set_sideset_pins(
        &state_config,
        LUAMCU_PIN_SD_CLK);
    sm_config_set_in_pins(&state_config, LUAMCU_PIN_SD_DAT0);
    sm_config_set_jmp_pin(&state_config, LUAMCU_PIN_SD_DAT0);
    sm_config_set_in_shift(&state_config, false, true, 32U);
    sm_config_set_clkdiv(
        &state_config,
        (float)clock_get_hz(clk_sys)
            / (4.0f * (float)sdio_pio_clock_hz));

    pio_sm_set_consecutive_pindirs(
        pio2,
        (uint)state_machine,
        LUAMCU_PIN_SD_CLK,
        1U,
        true);
    pio_sm_set_consecutive_pindirs(
        pio2,
        (uint)state_machine,
        LUAMCU_PIN_SD_DAT0,
        4U,
        false);
    pio_sm_init(
        pio2,
        (uint)state_machine,
        rx_multiblock_program_offset,
        &state_config);
    pio_sm_clear_fifos(pio2, (uint)state_machine);
    pio_sm_restart(pio2, (uint)state_machine);
    pio_interrupt_clear(pio2, 0U);
    pio_interrupt_clear(pio2, 1U);
    pio_sm_put_blocking(
        pio2,
        (uint)state_machine,
        block_count - 1U);
    pio_sm_exec(
        pio2,
        (uint)state_machine,
        pio_encode_pull(false, false));
    pio_sm_exec(
        pio2,
        (uint)state_machine,
        pio_encode_out(pio_y, 32U));
    pio_sm_put_blocking(
        pio2,
        (uint)state_machine,
        1040U - 1U);
    pio_sm_exec(
        pio2,
        (uint)state_machine,
        pio_encode_pull(false, false));

    dma_config = dma_channel_get_default_config(
        (uint)dma_channel);
    channel_config_set_transfer_data_size(
        &dma_config,
        DMA_SIZE_32);
    channel_config_set_read_increment(&dma_config, false);
    channel_config_set_write_increment(&dma_config, true);
    channel_config_set_dreq(
        &dma_config,
        pio_get_dreq(pio2, (uint)state_machine, false));
    dma_channel_configure(
        (uint)dma_channel,
        &dma_config,
        output,
        &pio2->rxf[state_machine],
        word_count,
        true);
    pio_sm_set_enabled(pio2, (uint)state_machine, true);

    deadline = make_timeout_time_ms(timeout_ms);
    while (dma_channel_is_busy((uint)dma_channel)
           && !time_reached(deadline)) {
        tight_loop_contents();
    }
    if (dma_channel_is_busy((uint)dma_channel)) {
        dma_channel_abort((uint)dma_channel);
        pio_sm_set_enabled(pio2, (uint)state_machine, false);
        pio_interrupt_clear(pio2, 0U);
        pio_interrupt_clear(pio2, 1U);
        restore_sio_pins();
        return false;
    }
    while (!pio_interrupt_get(pio2, 0U)
           && !time_reached(deadline)) {
        tight_loop_contents();
    }
    if (!pio_interrupt_get(pio2, 0U)
        || pio_interrupt_get(pio2, 1U)) {
        pio_sm_set_enabled(pio2, (uint)state_machine, false);
        pio_interrupt_clear(pio2, 0U);
        pio_interrupt_clear(pio2, 1U);
        restore_sio_pins();
        return false;
    }

    pio_sm_set_enabled(pio2, (uint)state_machine, false);
    pio_interrupt_clear(pio2, 0U);
    pio_interrupt_clear(pio2, 1U);
    restore_sio_pins();
    return true;
}

bool sdio_pio_read_nibbles(
    uint8_t *output,
    size_t nibble_count,
    uint32_t timeout_ms)
{
    pio_sm_config state_config;
    dma_channel_config dma_config;
    absolute_time_t deadline;
    size_t word_count;

    if (output == NULL
        || nibble_count == 0U
        || nibble_count % 8U != 0U
        || !ensure_resources()) {
        return false;
    }
    word_count = nibble_count / 8U;
    if (word_count > SDIO_PIO_MAX_WORDS) {
        return false;
    }

    pio_gpio_init(pio2, LUAMCU_PIN_SD_CLK);
    for (uint pin = LUAMCU_PIN_SD_DAT0;
         pin <= LUAMCU_PIN_SD_DAT3;
         ++pin) {
        pio_gpio_init(pio2, pin);
    }

    state_config = sdio_rx_program_get_default_config(
        rx_program_offset);
    sm_config_set_sideset_pins(
        &state_config,
        LUAMCU_PIN_SD_CLK);
    sm_config_set_in_pins(&state_config, LUAMCU_PIN_SD_DAT0);
    sm_config_set_in_shift(&state_config, false, true, 32U);
    sm_config_set_clkdiv(
        &state_config,
        (float)clock_get_hz(clk_sys)
            / (4.0f * (float)sdio_pio_clock_hz));

    pio_sm_set_consecutive_pindirs(
        pio2,
        (uint)state_machine,
        LUAMCU_PIN_SD_CLK,
        1U,
        true);
    pio_sm_set_consecutive_pindirs(
        pio2,
        (uint)state_machine,
        LUAMCU_PIN_SD_DAT0,
        4U,
        false);
    pio_sm_init(
        pio2,
        (uint)state_machine,
        rx_program_offset,
        &state_config);
    pio_sm_clear_fifos(pio2, (uint)state_machine);
    pio_sm_restart(pio2, (uint)state_machine);
    pio_interrupt_clear(pio2, 0U);
    pio_sm_put_blocking(
        pio2,
        (uint)state_machine,
        (uint32_t)nibble_count - 1U);
    pio_sm_exec(
        pio2,
        (uint)state_machine,
        pio_encode_pull(false, false));
    pio_sm_exec(
        pio2,
        (uint)state_machine,
        pio_encode_out(pio_x, 32U));

    dma_config = dma_channel_get_default_config(
        (uint)dma_channel);
    channel_config_set_transfer_data_size(
        &dma_config,
        DMA_SIZE_32);
    channel_config_set_read_increment(&dma_config, false);
    channel_config_set_write_increment(&dma_config, true);
    channel_config_set_dreq(
        &dma_config,
        pio_get_dreq(pio2, (uint)state_machine, false));
    dma_channel_configure(
        (uint)dma_channel,
        &dma_config,
        dma_words,
        &pio2->rxf[state_machine],
        word_count,
        true);
    pio_sm_set_enabled(pio2, (uint)state_machine, true);

    deadline = make_timeout_time_ms(timeout_ms);
    while (dma_channel_is_busy((uint)dma_channel)
           && !time_reached(deadline)) {
        tight_loop_contents();
    }
    if (dma_channel_is_busy((uint)dma_channel)) {
        dma_channel_abort((uint)dma_channel);
        pio_sm_set_enabled(pio2, (uint)state_machine, false);
        pio_interrupt_clear(pio2, 0U);
        restore_sio_pins();
        return false;
    }
    while (!pio_interrupt_get(pio2, 0U)
           && !time_reached(deadline)) {
        tight_loop_contents();
    }
    if (!pio_interrupt_get(pio2, 0U)) {
        pio_sm_set_enabled(pio2, (uint)state_machine, false);
        restore_sio_pins();
        return false;
    }

    pio_sm_set_enabled(pio2, (uint)state_machine, false);
    pio_interrupt_clear(pio2, 0U);
    restore_sio_pins();
    for (size_t word = 0U; word < word_count; ++word) {
        for (size_t nibble = 0U; nibble < 8U; ++nibble) {
            output[word * 8U + nibble] = (uint8_t)(
                (dma_words[word] >> (28U - 4U * nibble))
                & 0x0fU);
        }
    }
    return true;
}

bool sdio_pio_write_nibbles(
    const uint8_t *input,
    size_t nibble_count,
    uint32_t timeout_ms)
{
    pio_sm_config state_config;
    dma_channel_config dma_config;
    absolute_time_t deadline;
    size_t word_count;

    if (input == NULL
        || nibble_count == 0U
        || !ensure_resources()) {
        return false;
    }
    word_count = (nibble_count + 7U) / 8U;
    if (word_count > SDIO_PIO_MAX_WORDS) {
        return false;
    }
    memset(dma_words, 0, word_count * sizeof(dma_words[0]));
    for (size_t nibble = 0U; nibble < nibble_count; ++nibble) {
        dma_words[nibble / 8U] |=
            (uint32_t)(input[nibble] & 0x0fU)
            << (28U - 4U * (nibble % 8U));
    }

    pio_gpio_init(pio2, LUAMCU_PIN_SD_CLK);
    for (uint pin = LUAMCU_PIN_SD_DAT0;
         pin <= LUAMCU_PIN_SD_DAT3;
         ++pin) {
        pio_gpio_init(pio2, pin);
    }

    state_config = sdio_tx_program_get_default_config(
        tx_program_offset);
    sm_config_set_sideset_pins(
        &state_config,
        LUAMCU_PIN_SD_CLK);
    sm_config_set_out_pins(
        &state_config,
        LUAMCU_PIN_SD_DAT0,
        4U);
    sm_config_set_out_shift(&state_config, false, true, 32U);
    sm_config_set_clkdiv(
        &state_config,
        (float)clock_get_hz(clk_sys)
            / (4.0f * (float)sdio_pio_clock_hz));

    pio_sm_set_consecutive_pindirs(
        pio2,
        (uint)state_machine,
        LUAMCU_PIN_SD_CLK,
        1U,
        true);
    pio_sm_set_consecutive_pindirs(
        pio2,
        (uint)state_machine,
        LUAMCU_PIN_SD_DAT0,
        4U,
        true);
    pio_sm_init(
        pio2,
        (uint)state_machine,
        tx_program_offset,
        &state_config);
    pio_sm_set_pins_with_mask(
        pio2,
        (uint)state_machine,
        0x0fU << LUAMCU_PIN_SD_DAT0,
        (1U << LUAMCU_PIN_SD_CLK)
            | (0x0fU << LUAMCU_PIN_SD_DAT0));
    pio_sm_clear_fifos(pio2, (uint)state_machine);
    pio_sm_restart(pio2, (uint)state_machine);
    pio_interrupt_clear(pio2, 0U);
    pio_sm_put_blocking(
        pio2,
        (uint)state_machine,
        (uint32_t)nibble_count - 1U);
    pio_sm_exec(
        pio2,
        (uint)state_machine,
        pio_encode_pull(false, false));
    pio_sm_exec(
        pio2,
        (uint)state_machine,
        pio_encode_out(pio_x, 32U));

    dma_config = dma_channel_get_default_config(
        (uint)dma_channel);
    channel_config_set_transfer_data_size(
        &dma_config,
        DMA_SIZE_32);
    channel_config_set_read_increment(&dma_config, true);
    channel_config_set_write_increment(&dma_config, false);
    channel_config_set_dreq(
        &dma_config,
        pio_get_dreq(pio2, (uint)state_machine, true));
    dma_channel_configure(
        (uint)dma_channel,
        &dma_config,
        &pio2->txf[state_machine],
        dma_words,
        word_count,
        true);
    pio_sm_set_enabled(pio2, (uint)state_machine, true);

    deadline = make_timeout_time_ms(timeout_ms);
    while (dma_channel_is_busy((uint)dma_channel)
           && !time_reached(deadline)) {
        tight_loop_contents();
    }
    if (dma_channel_is_busy((uint)dma_channel)) {
        dma_channel_abort((uint)dma_channel);
        pio_sm_set_enabled(pio2, (uint)state_machine, false);
        pio_interrupt_clear(pio2, 0U);
        restore_sio_pins();
        return false;
    }
    while (!pio_interrupt_get(pio2, 0U)
           && !time_reached(deadline)) {
        tight_loop_contents();
    }
    if (!pio_interrupt_get(pio2, 0U)) {
        pio_sm_set_enabled(pio2, (uint)state_machine, false);
        restore_sio_pins();
        return false;
    }

    pio_sm_set_enabled(pio2, (uint)state_machine, false);
    pio_interrupt_clear(pio2, 0U);
    restore_sio_pins();
    return true;
}
