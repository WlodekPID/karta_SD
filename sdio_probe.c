#include "sdio_probe_internal.h"

#include "sdio_pio.h"

#include "pico/mutex.h"
#include "pico/stdlib.h"

#include <stddef.h>
#include <string.h>

#define SDIO_PROBE_HALF_PERIOD_US 2U
#define SDIO_PROBE_RESPONSE_WAIT_CLOCKS 64U
#define SDIO_PROBE_ACMD41_TIMEOUT_MS 1500U
#define SDIO_PROBE_BUSY_TIMEOUT_MS 500U
#define SDIO_PROBE_WRITE_IDLE_CLOCKS 8U
#define SDIO_PROBE_DATA_TIMEOUT_MS 250U
#define SDIO_RESPONSE_SHORT_BITS 48U
#define SDIO_RESPONSE_LONG_BITS 136U
#define SDIO_DATA_NIBBLES (SDIO_SECTOR_SIZE * 2U)
#define SDIO_CRC_NIBBLES 16U
#define SDIO_PIO_NIBBLES \
    (SDIO_DATA_NIBBLES + SDIO_CRC_NIBBLES)
#define SDIO_WRITE_NIBBLES \
    (SDIO_PROBE_WRITE_IDLE_CLOCKS + 1U + SDIO_PIO_NIBBLES + 1U)
#define SDIO_MULTIBLOCK_MAX_SECTORS 512U

auto_init_mutex(sdio_bus_mutex);
static uint32_t bus_generation;
static uint8_t last_write_token = 0xffU;
static uint32_t last_write_block;
static uint8_t write_nibbles[SDIO_WRITE_NIBBLES];
static uint16_t data_crc16_table[256];
static uint8_t data_line_pairs[256];
static bool data_crc16_table_ready;
static unsigned int clock_pin;
static unsigned int command_pin;
static unsigned int data0_pin;
static uint32_t *multiblock_rx_words;
static size_t multiblock_rx_word_count;

#define LUAMCU_PIN_SD_CLK clock_pin
#define LUAMCU_PIN_SD_CMD command_pin
#define LUAMCU_PIN_SD_DAT0 data0_pin
#define LUAMCU_PIN_SD_DAT1 (data0_pin + 1U)
#define LUAMCU_PIN_SD_DAT2 (data0_pin + 2U)
#define LUAMCU_PIN_SD_DAT3 (data0_pin + 3U)

bool sdio_probe_configure(
    unsigned int configured_clock_pin,
    unsigned int configured_command_pin,
    unsigned int configured_data0_pin,
    uint32_t *receive_workspace,
    size_t receive_workspace_words)
{
    if (receive_workspace == NULL
        || receive_workspace_words < SDIO_PIO_BLOCK_WORDS) {
        return false;
    }
    clock_pin = configured_clock_pin;
    command_pin = configured_command_pin;
    data0_pin = configured_data0_pin;
    multiblock_rx_words = receive_workspace;
    multiblock_rx_word_count = receive_workspace_words;
    return true;
}

static bool clock_sample(uint pin)
{
    bool value;

    gpio_put(LUAMCU_PIN_SD_CLK, true);
    busy_wait_us_32(SDIO_PROBE_HALF_PERIOD_US);
    value = gpio_get(pin);
    gpio_put(LUAMCU_PIN_SD_CLK, false);
    busy_wait_us_32(SDIO_PROBE_HALF_PERIOD_US);
    return value;
}

static void clock_output_bit(bool value)
{
    gpio_put(LUAMCU_PIN_SD_CMD, value);
    (void)clock_sample(LUAMCU_PIN_SD_CMD);
}

static void clock_command_idle(void)
{
    gpio_put(LUAMCU_PIN_SD_CMD, true);
    for (uint32_t clock = 0U; clock < 8U; ++clock) {
        (void)clock_sample(LUAMCU_PIN_SD_CMD);
    }
}

static uint8_t command_crc7(const uint8_t bytes[5])
{
    uint8_t crc = 0U;

    for (size_t byte = 0U; byte < 5U; ++byte) {
        uint8_t value = bytes[byte];

        for (uint8_t bit = 0U; bit < 8U; ++bit) {
            crc <<= 1U;
            if (((value ^ crc) & 0x80U) != 0U) {
                crc ^= 0x09U;
            }
            value <<= 1U;
        }
    }
    return (uint8_t)((crc << 1U) | 1U);
}

static void store_bit(uint8_t *output, size_t position, bool value)
{
    if (value) {
        output[position / 8U] |=
            (uint8_t)(1U << (7U - position % 8U));
    }
}

static bool receive_response(uint8_t *output, size_t bit_count)
{
    size_t position = 0U;

    memset(output, 0, (bit_count + 7U) / 8U);
    gpio_set_dir(LUAMCU_PIN_SD_CMD, GPIO_IN);
    gpio_pull_up(LUAMCU_PIN_SD_CMD);
    for (uint32_t wait = 0U;
         wait < SDIO_PROBE_RESPONSE_WAIT_CLOCKS;
         ++wait) {
        if (!clock_sample(LUAMCU_PIN_SD_CMD)) {
            store_bit(output, position++, false);
            break;
        }
    }
    if (position == 0U) {
        return false;
    }
    while (position < bit_count) {
        store_bit(
            output,
            position++,
            clock_sample(LUAMCU_PIN_SD_CMD));
    }
    return true;
}

static bool send_command(
    uint8_t command,
    uint32_t argument,
    uint8_t *response,
    size_t response_bits)
{
    uint8_t frame[6] = {
        (uint8_t)(0x40U | command),
        (uint8_t)(argument >> 24U),
        (uint8_t)(argument >> 16U),
        (uint8_t)(argument >> 8U),
        (uint8_t)argument,
        0U,
    };

    frame[5] = command_crc7(frame);
    gpio_disable_pulls(LUAMCU_PIN_SD_CMD);
    gpio_set_dir(LUAMCU_PIN_SD_CMD, GPIO_OUT);
    clock_command_idle();
    for (size_t byte = 0U; byte < sizeof(frame); ++byte) {
        for (uint8_t mask = 0x80U; mask != 0U; mask >>= 1U) {
            clock_output_bit((frame[byte] & mask) != 0U);
        }
    }
    if (response_bits == 0U) {
        gpio_set_dir(LUAMCU_PIN_SD_CMD, GPIO_IN);
        gpio_pull_up(LUAMCU_PIN_SD_CMD);
        return true;
    }
    return receive_response(response, response_bits);
}

static uint32_t load_be32(const uint8_t bytes[4])
{
    return ((uint32_t)bytes[0] << 24U)
        | ((uint32_t)bytes[1] << 16U)
        | ((uint32_t)bytes[2] << 8U)
        | bytes[3];
}

static bool command_status_ok(const uint8_t response[6])
{
    return (load_be32(&response[1]) & 0xfff9e008U) == 0U;
}

static bool wait_not_busy(void)
{
    absolute_time_t deadline =
        make_timeout_time_ms(SDIO_PROBE_BUSY_TIMEOUT_MS);

    while (!time_reached(deadline)) {
        if (clock_sample(LUAMCU_PIN_SD_DAT0)) {
            return true;
        }
    }
    return false;
}

static uint8_t clock_data_nibble(void)
{
    uint8_t value;

    gpio_put(LUAMCU_PIN_SD_CLK, true);
    busy_wait_us_32(SDIO_PROBE_HALF_PERIOD_US);
    value = (uint8_t)(
        (gpio_get_all() >> LUAMCU_PIN_SD_DAT0) & 0x0fU);
    gpio_put(LUAMCU_PIN_SD_CLK, false);
    busy_wait_us_32(SDIO_PROBE_HALF_PERIOD_US);
    return value;
}

static void set_data_direction(bool output)
{
    for (uint pin = LUAMCU_PIN_SD_DAT0;
         pin <= LUAMCU_PIN_SD_DAT3;
         ++pin) {
        if (output) {
            gpio_disable_pulls(pin);
            gpio_put(pin, true);
            gpio_set_dir(pin, GPIO_OUT);
        } else {
            gpio_set_dir(pin, GPIO_IN);
            gpio_pull_up(pin);
        }
    }
}

static uint16_t data_crc16_update(uint16_t crc, bool bit)
{
    bool feedback = ((crc & 0x8000U) != 0U) ^ bit;

    crc <<= 1U;
    if (feedback) {
        crc ^= 0x1021U;
    }
    return crc;
}

static void ensure_data_crc16_table(void)
{
    if (data_crc16_table_ready) {
        return;
    }
    for (uint32_t value = 0U; value < 256U; ++value) {
        uint16_t crc = (uint16_t)(value << 8U);
        uint8_t high = (uint8_t)value >> 4U;
        uint8_t low = (uint8_t)value & 0x0fU;

        for (uint8_t bit = 0U; bit < 8U; ++bit) {
            crc = (crc & 0x8000U) != 0U
                ? (uint16_t)((crc << 1U) ^ 0x1021U)
                : (uint16_t)(crc << 1U);
        }
        data_crc16_table[value] = crc;
        for (uint8_t line = 0U; line < 4U; ++line) {
            data_line_pairs[value] |= (uint8_t)(
                ((((high >> line) & 1U) << 1U)
                    | ((low >> line) & 1U))
                << (2U * line));
        }
    }
    data_crc16_table_ready = true;
}

static bool receive_switch_status(uint8_t data[64])
{
    uint8_t nibbles[64U * 2U + SDIO_CRC_NIBBLES];
    uint16_t calculated_crc[4] = {0};
    uint16_t received_crc[4] = {0};
    absolute_time_t deadline =
        make_timeout_time_ms(SDIO_PROBE_DATA_TIMEOUT_MS);
    uint8_t nibble = 0x0fU;

    while (!time_reached(deadline)) {
        nibble = clock_data_nibble();
        if (nibble == 0U) {
            break;
        }
    }
    if (nibble != 0U
        || !sdio_pio_read_nibbles(
            nibbles,
            sizeof(nibbles),
            SDIO_PROBE_DATA_TIMEOUT_MS)) {
        return false;
    }
    for (size_t byte = 0U; byte < 64U; ++byte) {
        uint8_t high = nibbles[byte * 2U];
        uint8_t low = nibbles[byte * 2U + 1U];

        data[byte] = (uint8_t)((high << 4U) | low);
        for (uint8_t line = 0U; line < 4U; ++line) {
            calculated_crc[line] = data_crc16_update(
                calculated_crc[line],
                ((high >> line) & 1U) != 0U);
            calculated_crc[line] = data_crc16_update(
                calculated_crc[line],
                ((low >> line) & 1U) != 0U);
        }
    }
    for (uint8_t bit = 0U; bit < SDIO_CRC_NIBBLES; ++bit) {
        nibble = nibbles[128U + bit];
        for (uint8_t line = 0U; line < 4U; ++line) {
            received_crc[line] = (uint16_t)(
                (received_crc[line] << 1U)
                | ((nibble >> line) & 1U));
        }
    }
    for (uint8_t line = 0U; line < 4U; ++line) {
        if (calculated_crc[line] != received_crc[line]) {
            return false;
        }
    }
    return clock_data_nibble() == 0x0fU;
}

static bool send_switch_command(
    uint32_t argument,
    uint8_t status[64])
{
    uint8_t response[6];

    return send_command(
            6U,
            argument,
            response,
            SDIO_RESPONSE_SHORT_BITS)
        && command_status_ok(response)
        && receive_switch_status(status);
}

static void configure_pins(void)
{
    gpio_init(LUAMCU_PIN_SD_CLK);
    gpio_put(LUAMCU_PIN_SD_CLK, false);
    gpio_set_dir(LUAMCU_PIN_SD_CLK, GPIO_OUT);

    gpio_init(LUAMCU_PIN_SD_CMD);
    gpio_set_dir(LUAMCU_PIN_SD_CMD, GPIO_IN);
    gpio_pull_up(LUAMCU_PIN_SD_CMD);

    for (uint pin = LUAMCU_PIN_SD_DAT0;
         pin <= LUAMCU_PIN_SD_DAT3;
         ++pin) {
        gpio_init(pin);
        gpio_set_dir(pin, GPIO_IN);
        gpio_pull_up(pin);
    }
}

static void release_bus(void)
{
    gpio_set_dir(LUAMCU_PIN_SD_CLK, GPIO_IN);
    gpio_disable_pulls(LUAMCU_PIN_SD_CLK);
    gpio_set_dir(LUAMCU_PIN_SD_CMD, GPIO_IN);
    gpio_pull_up(LUAMCU_PIN_SD_CMD);
    for (uint pin = LUAMCU_PIN_SD_DAT0;
         pin <= LUAMCU_PIN_SD_DAT3;
         ++pin) {
        gpio_set_dir(pin, GPIO_IN);
        gpio_pull_up(pin);
    }
}

static bool send_application_command(
    uint16_t rca,
    uint8_t command,
    uint32_t argument,
    uint8_t response[6])
{
    uint8_t app_response[6];

    return send_command(
            55U,
            (uint32_t)rca << 16U,
            app_response,
            SDIO_RESPONSE_SHORT_BITS)
        && command_status_ok(app_response)
        && send_command(
            command,
            argument,
            response,
            SDIO_RESPONSE_SHORT_BITS);
}

static sdio_probe_info_t initialize_card(void)
{
    sdio_probe_info_t info = {0};
    uint8_t response[17];
    absolute_time_t deadline;
    uint32_t ocr = 0U;

    ++bus_generation;
    if (bus_generation == 0U) {
        ++bus_generation;
    }
    configure_pins();

    gpio_disable_pulls(LUAMCU_PIN_SD_CMD);
    gpio_set_dir(LUAMCU_PIN_SD_CMD, GPIO_OUT);
    gpio_put(LUAMCU_PIN_SD_CMD, true);
    for (uint32_t clock = 0U; clock < 80U; ++clock) {
        (void)clock_sample(LUAMCU_PIN_SD_CMD);
    }

    if (!send_command(0U, 0U, response, 0U)) {
        info.result = SDIO_PROBE_CMD0_FAILED;
        release_bus();
        return info;
    }
    if (!send_command(
            8U,
            0x000001aaU,
            response,
            SDIO_RESPONSE_SHORT_BITS)) {
        info.result = SDIO_PROBE_CARD_ABSENT;
        release_bus();
        return info;
    }
    info.card_detected = true;
    if (load_be32(&response[1]) != 0x000001aaU) {
        info.result = SDIO_PROBE_CMD8_FAILED;
        release_bus();
        return info;
    }

    deadline = make_timeout_time_ms(SDIO_PROBE_ACMD41_TIMEOUT_MS);
    do {
        if (!send_application_command(
                0U,
                41U,
                0x40ff8000U,
                response)) {
            info.result = SDIO_PROBE_ACMD41_TIMEOUT;
            release_bus();
            return info;
        }
        ocr = load_be32(&response[1]);
        if ((ocr & 0x80000000U) != 0U) {
            break;
        }
        sleep_ms(10U);
    } while (!time_reached(deadline));
    if ((ocr & 0x80000000U) == 0U) {
        info.result = SDIO_PROBE_ACMD41_TIMEOUT;
        release_bus();
        return info;
    }
    info.high_capacity = (ocr & 0x40000000U) != 0U;

    if (!send_command(
            2U,
            0U,
            response,
            SDIO_RESPONSE_LONG_BITS)) {
        info.result = SDIO_PROBE_CMD2_FAILED;
        release_bus();
        return info;
    }
    info.manufacturer_id = response[1];
    memcpy(info.product_name, &response[4], 5U);
    if (!send_command(
            3U,
            0U,
            response,
            SDIO_RESPONSE_SHORT_BITS)) {
        info.result = SDIO_PROBE_CMD3_FAILED;
        release_bus();
        return info;
    }
    info.rca = (uint16_t)response[1] << 8U | response[2];
    if (info.rca == 0U) {
        info.result = SDIO_PROBE_CMD3_FAILED;
        release_bus();
        return info;
    }
    if (!send_command(
            9U,
            (uint32_t)info.rca << 16U,
            response,
            SDIO_RESPONSE_LONG_BITS)) {
        info.result = SDIO_PROBE_CMD9_FAILED;
        release_bus();
        return info;
    }
    if ((response[1] >> 6U) != 1U) {
        info.result = SDIO_PROBE_INVALID_CSD;
        release_bus();
        return info;
    }
    {
        uint32_t c_size =
            ((uint32_t)(response[8] & 0x3fU) << 16U)
            | ((uint32_t)response[9] << 8U)
            | response[10];
        uint64_t sectors = ((uint64_t)c_size + 1U) * 1024U;

        if (sectors > UINT32_MAX) {
            info.result = SDIO_PROBE_INVALID_CSD;
            release_bus();
            return info;
        }
        info.sector_count = (uint32_t)sectors;
    }
    if (!send_command(
            7U,
            (uint32_t)info.rca << 16U,
            response,
            SDIO_RESPONSE_SHORT_BITS)
        || !command_status_ok(response)
        || !wait_not_busy()) {
        info.result = SDIO_PROBE_CMD7_FAILED;
        release_bus();
        return info;
    }
    if (!send_application_command(
            info.rca,
            6U,
            2U,
            response)
        || !command_status_ok(response)) {
        info.result = SDIO_PROBE_ACMD6_FAILED;
        release_bus();
        return info;
    }

    info.wide_bus = true;
    {
        uint8_t switch_status[64];

        info.high_speed_supported =
            send_switch_command(0x00ffffffU, switch_status)
            && (switch_status[13] & 0x02U) != 0U;
    }
    info.result = SDIO_PROBE_OK;
    return info;
}

sdio_probe_info_t sdio_probe_run(void)
{
    sdio_probe_info_t info;

    mutex_enter_blocking(&sdio_bus_mutex);
    info = initialize_card();
    if (info.result == SDIO_PROBE_OK) {
        release_bus();
    }
    mutex_exit(&sdio_bus_mutex);
    return info;
}

bool sdio_probe_session_open(sdio_session_t *session)
{
    mutex_enter_blocking(&sdio_bus_mutex);
    memset(session, 0, sizeof(*session));
    session->card = initialize_card();
    session->active = session->card.result == SDIO_PROBE_OK;
    session->generation = bus_generation;
    mutex_exit(&sdio_bus_mutex);
    return session->active;
}

bool sdio_probe_session_valid(const sdio_session_t *session)
{
    bool valid;

    mutex_enter_blocking(&sdio_bus_mutex);
    valid = session->active
        && session->generation == bus_generation;
    mutex_exit(&sdio_bus_mutex);
    return valid;
}

static sdio_sector0_info_t receive_data_block_locked(
    sdio_session_t *session,
    uint8_t data[SDIO_SECTOR_SIZE])
{
    sdio_sector0_info_t info = {0};
    uint8_t nibbles[SDIO_PIO_NIBBLES];
    absolute_time_t deadline;
    uint8_t nibble = 0x0fU;

    memset(data, 0, SDIO_SECTOR_SIZE);
    info.card = session->card;
    info.result = info.card.result;
    if (!session->active
        || session->generation != bus_generation
        || info.card.result != SDIO_PROBE_OK) {
        return info;
    }
    deadline = make_timeout_time_ms(SDIO_PROBE_DATA_TIMEOUT_MS);
    while (!time_reached(deadline)) {
        nibble = clock_data_nibble();
        if (nibble == 0U) {
            break;
        }
    }
    if (nibble != 0U) {
        info.result = SDIO_PROBE_DATA_TIMEOUT;
        return info;
    }
    if (!sdio_pio_read_nibbles(
            nibbles,
            SDIO_PIO_NIBBLES,
            SDIO_PROBE_DATA_TIMEOUT_MS)) {
        info.result = SDIO_PROBE_PIO_FAILED;
        return info;
    }

    for (size_t byte = 0U; byte < SDIO_SECTOR_SIZE; ++byte) {
        uint8_t high = nibbles[byte * 2U];
        uint8_t low = nibbles[byte * 2U + 1U];

        data[byte] = (uint8_t)((high << 4U) | low);
        for (uint8_t line = 0U; line < 4U; ++line) {
            info.calculated_crc[line] = data_crc16_update(
                info.calculated_crc[line],
                ((high >> line) & 1U) != 0U);
            info.calculated_crc[line] = data_crc16_update(
                info.calculated_crc[line],
                ((low >> line) & 1U) != 0U);
        }
    }

    for (uint8_t bit = 0U; bit < 16U; ++bit) {
        nibble = nibbles[SDIO_DATA_NIBBLES + bit];
        for (uint8_t line = 0U; line < 4U; ++line) {
            info.received_crc[line] = (uint16_t)(
                (info.received_crc[line] << 1U)
                | ((nibble >> line) & 1U));
        }
    }
    for (uint8_t line = 0U; line < 4U; ++line) {
        if (info.calculated_crc[line] != info.received_crc[line]) {
            info.result = SDIO_PROBE_DATA_CRC_FAILED;
            return info;
        }
    }

    if (clock_data_nibble() != 0x0fU) {
        info.result = SDIO_PROBE_DATA_END_FAILED;
        return info;
    }

    info.result = SDIO_PROBE_OK;
    return info;
}

static sdio_sector0_info_t read_sector_locked(
    sdio_session_t *session,
    uint32_t lba,
    uint8_t data[SDIO_SECTOR_SIZE])
{
    sdio_sector0_info_t info = {0};
    uint8_t response[6];

    info.card = session->card;
    info.result = info.card.result;
    if (!session->active
        || session->generation != bus_generation
        || info.card.result != SDIO_PROBE_OK) {
        return info;
    }
    if (lba >= info.card.sector_count) {
        info.result = SDIO_PROBE_CMD17_FAILED;
        return info;
    }
    if (!send_command(
            17U,
            lba,
            response,
            SDIO_RESPONSE_SHORT_BITS)
        || !command_status_ok(response)) {
        info.result = SDIO_PROBE_CMD17_FAILED;
        return info;
    }
    return receive_data_block_locked(session, data);
}

static sdio_probe_result_t receive_data_blocks_locked(
    sdio_session_t *session,
    uint8_t *data,
    uint32_t count)
{
    if (!session->active
        || session->generation != bus_generation
        || session->card.result != SDIO_PROBE_OK
        || data == NULL
        || count == 0U
        || count > SDIO_MULTIBLOCK_MAX_SECTORS
        || multiblock_rx_words == NULL
        || multiblock_rx_word_count
            < (size_t)count * SDIO_PIO_BLOCK_WORDS
        || !sdio_pio_read_blocks(
            multiblock_rx_words,
            count,
            SDIO_PROBE_DATA_TIMEOUT_MS)) {
        return SDIO_PROBE_PIO_FAILED;
    }
    ensure_data_crc16_table();

    for (uint32_t block = 0U; block < count; ++block) {
        uint16_t calculated_crc[4] = {0};
        uint16_t received_crc[4] = {0};
        const uint32_t *block_words =
            multiblock_rx_words
                + (size_t)block * SDIO_PIO_BLOCK_WORDS;
        uint8_t *block_data =
            data + (size_t)block * SDIO_SECTOR_SIZE;

        for (size_t word_index = 0U;
             word_index < SDIO_DATA_NIBBLES / 8U;
             ++word_index) {
            uint32_t word = block_words[word_index];
            size_t byte_index = word_index * 4U;

            block_data[byte_index] =
                (uint8_t)(word >> 24U);
            block_data[byte_index + 1U] =
                (uint8_t)(word >> 16U);
            block_data[byte_index + 2U] =
                (uint8_t)(word >> 8U);
            block_data[byte_index + 3U] =
                (uint8_t)word;
            {
                uint8_t pairs[4] = {
                    data_line_pairs[block_data[byte_index]],
                    data_line_pairs[block_data[byte_index + 1U]],
                    data_line_pairs[block_data[byte_index + 2U]],
                    data_line_pairs[block_data[byte_index + 3U]],
                };

            for (uint8_t line = 0U; line < 4U; ++line) {
                uint8_t shift = (uint8_t)(2U * line);
                uint8_t line_byte = (uint8_t)(
                    ((pairs[0] >> shift) & 0x03U) << 6U
                    | ((pairs[1] >> shift) & 0x03U) << 4U
                    | ((pairs[2] >> shift) & 0x03U) << 2U
                    | ((pairs[3] >> shift) & 0x03U));
                calculated_crc[line] = (uint16_t)(
                    (calculated_crc[line] << 8U)
                    ^ data_crc16_table[
                        (calculated_crc[line] >> 8U)
                        ^ line_byte]);
            }
            }
        }
        for (uint8_t bit = 0U;
             bit < SDIO_CRC_NIBBLES;
             ++bit) {
            uint32_t word = block_words[
                SDIO_DATA_NIBBLES / 8U + bit / 8U];
            uint8_t nibble = (uint8_t)(
                (word >> (28U - 4U * (bit % 8U)))
                & 0x0fU);

            for (uint8_t line = 0U; line < 4U; ++line) {
                received_crc[line] = (uint16_t)(
                    (received_crc[line] << 1U)
                    | ((nibble >> line) & 1U));
            }
        }
        for (uint8_t line = 0U; line < 4U; ++line) {
            if (calculated_crc[line] != received_crc[line]) {
                return SDIO_PROBE_DATA_CRC_FAILED;
            }
        }
    }
    return SDIO_PROBE_OK;
}

sdio_sector0_info_t sdio_probe_session_read_sector(
    sdio_session_t *session,
    uint32_t lba,
    uint8_t data[SDIO_SECTOR_SIZE])
{
    sdio_sector0_info_t info;

    mutex_enter_blocking(&sdio_bus_mutex);
    info = read_sector_locked(session, lba, data);
    mutex_exit(&sdio_bus_mutex);
    return info;
}

sdio_probe_result_t sdio_probe_session_read_sectors(
    sdio_session_t *session,
    uint32_t lba,
    uint8_t *data,
    uint32_t count)
{
    sdio_probe_result_t result = SDIO_PROBE_OK;
    uint8_t response[6];

    mutex_enter_blocking(&sdio_bus_mutex);
    if (!session->active
        || session->generation != bus_generation
        || session->card.result != SDIO_PROBE_OK
        || count == 0U
        || lba >= session->card.sector_count
        || count > session->card.sector_count - lba
        || !send_command(
            18U,
            lba,
            response,
            SDIO_RESPONSE_SHORT_BITS)
        || !command_status_ok(response)) {
        result = SDIO_PROBE_CMD18_FAILED;
    } else {
        for (uint32_t index = 0U;
             index < count && result == SDIO_PROBE_OK;) {
            uint32_t chunk = count - index;
            uint32_t workspace_blocks = (uint32_t)(
                multiblock_rx_word_count / SDIO_PIO_BLOCK_WORDS);

            if (chunk > SDIO_MULTIBLOCK_MAX_SECTORS) {
                chunk = SDIO_MULTIBLOCK_MAX_SECTORS;
            }
            if (chunk > workspace_blocks) {
                chunk = workspace_blocks;
            }
            if (index != 0U
                && (!send_command(
                        18U,
                        lba + index,
                        response,
                        SDIO_RESPONSE_SHORT_BITS)
                    || !command_status_ok(response))) {
                result = SDIO_PROBE_CMD18_FAILED;
                break;
            }
            result = receive_data_blocks_locked(
                session,
                data + (size_t)index * SDIO_SECTOR_SIZE,
                chunk);
            if (!send_command(
                    12U,
                    0U,
                    response,
                    SDIO_RESPONSE_SHORT_BITS)
                || !command_status_ok(response)
                || !wait_not_busy()) {
                if (result == SDIO_PROBE_OK) {
                    result = SDIO_PROBE_CMD12_FAILED;
                }
            }
            index += chunk;
        }
    }
    mutex_exit(&sdio_bus_mutex);
    return result;
}

static sdio_probe_result_t transmit_data_block_locked(
    const uint8_t data[SDIO_SECTOR_SIZE])
{
    sdio_probe_result_t result = SDIO_PROBE_OK;
    uint16_t crc[4] = {0};
    uint8_t token = 0U;
    absolute_time_t deadline;
    bool token_started = false;
    size_t position = 0U;

    last_write_token = 0xffU;
    ensure_data_crc16_table();
    for (uint8_t clock = 0U;
         clock < SDIO_PROBE_WRITE_IDLE_CLOCKS;
         ++clock) {
        write_nibbles[position++] = 0x0fU;
    }
    write_nibbles[position++] = 0U;
    for (size_t byte = 0U;
         byte < SDIO_SECTOR_SIZE;
         byte += 4U) {
        uint32_t word =
            (uint32_t)data[byte] << 24U
            | (uint32_t)data[byte + 1U] << 16U
            | (uint32_t)data[byte + 2U] << 8U
            | data[byte + 3U];

        for (uint8_t nibble = 0U; nibble < 8U; ++nibble) {
            write_nibbles[position++] = (uint8_t)(
                (word >> (28U - 4U * nibble)) & 0x0fU);
        }
        {
            uint8_t pairs[4] = {
                data_line_pairs[data[byte]],
                data_line_pairs[data[byte + 1U]],
                data_line_pairs[data[byte + 2U]],
                data_line_pairs[data[byte + 3U]],
            };

        for (uint8_t line = 0U; line < 4U; ++line) {
            uint8_t shift = (uint8_t)(2U * line);
            uint8_t line_byte = (uint8_t)(
                ((pairs[0] >> shift) & 0x03U) << 6U
                | ((pairs[1] >> shift) & 0x03U) << 4U
                | ((pairs[2] >> shift) & 0x03U) << 2U
                | ((pairs[3] >> shift) & 0x03U));
            crc[line] = (uint16_t)(
                (crc[line] << 8U)
                ^ data_crc16_table[
                    (crc[line] >> 8U) ^ line_byte]);
        }
        }
    }
    for (uint8_t bit = 0U; bit < 16U; ++bit) {
        uint8_t crc_nibble = 0U;

        for (uint8_t line = 0U; line < 4U; ++line) {
            crc_nibble |= (uint8_t)(
                ((crc[line] >> (15U - bit)) & 1U) << line);
        }
        write_nibbles[position++] = crc_nibble;
    }
    write_nibbles[position++] = 0x0fU;
    if (position != SDIO_WRITE_NIBBLES
        || !sdio_pio_write_nibbles(
            write_nibbles,
            position,
            SDIO_PROBE_DATA_TIMEOUT_MS)) {
        result = SDIO_PROBE_PIO_FAILED;
        goto done;
    }

    deadline = make_timeout_time_ms(SDIO_PROBE_DATA_TIMEOUT_MS);
    while (!time_reached(deadline)) {
        if (!clock_sample(LUAMCU_PIN_SD_DAT0)) {
            token_started = true;
            break;
        }
    }
    if (!token_started) {
        result = SDIO_PROBE_DATA_TIMEOUT;
        goto done;
    }
    for (uint8_t bit = 0U; bit < 4U; ++bit) {
        token = (uint8_t)(
            (token << 1U)
            | (clock_sample(LUAMCU_PIN_SD_DAT0) ? 1U : 0U));
    }
    last_write_token = token;
    if (token != 0x05U) {
        result = SDIO_PROBE_WRITE_RESPONSE_FAILED;
        return result;
    }
    if (!wait_not_busy()) {
        result = SDIO_PROBE_DATA_TIMEOUT;
        return result;
    }
    return result;

done:
    set_data_direction(false);
    return result;
}

sdio_probe_result_t sdio_probe_session_write_sector(
    sdio_session_t *session,
    uint32_t lba,
    const uint8_t data[SDIO_SECTOR_SIZE])
{
    sdio_probe_result_t result = SDIO_PROBE_OK;
    uint8_t response[6];

    mutex_enter_blocking(&sdio_bus_mutex);
    last_write_block = 0U;
    if (!session->active
        || session->generation != bus_generation
        || session->card.result != SDIO_PROBE_OK
        || lba >= session->card.sector_count
        || !send_command(
            24U,
            lba,
            response,
            SDIO_RESPONSE_SHORT_BITS)
        || !command_status_ok(response)) {
        result = SDIO_PROBE_CMD24_FAILED;
        goto done;
    }

    result = transmit_data_block_locked(data);
    if (result == SDIO_PROBE_OK
        && (!send_command(
                13U,
                (uint32_t)session->card.rca << 16U,
                response,
                SDIO_RESPONSE_SHORT_BITS)
            || !command_status_ok(response))) {
        result = SDIO_PROBE_CMD13_FAILED;
    }

done:
    set_data_direction(false);
    mutex_exit(&sdio_bus_mutex);
    return result;
}

sdio_probe_result_t sdio_probe_session_write_sectors(
    sdio_session_t *session,
    uint32_t lba,
    const uint8_t *data,
    uint32_t count)
{
    sdio_probe_result_t result = SDIO_PROBE_OK;
    uint8_t response[6];
    bool transfer_started = false;

    if (count == 1U) {
        return sdio_probe_session_write_sector(
            session,
            lba,
            data);
    }

    mutex_enter_blocking(&sdio_bus_mutex);
    last_write_block = 0U;
    if (!session->active
        || session->generation != bus_generation
        || session->card.result != SDIO_PROBE_OK
        || count == 0U
        || lba >= session->card.sector_count
        || count > session->card.sector_count - lba) {
        result = SDIO_PROBE_CMD25_FAILED;
        goto done;
    }
    if (!send_application_command(
            session->card.rca,
            23U,
            count,
            response)
        || !command_status_ok(response)) {
        result = SDIO_PROBE_ACMD23_FAILED;
        goto done;
    }
    if (!send_command(
            25U,
            lba,
            response,
            SDIO_RESPONSE_SHORT_BITS)
        || !command_status_ok(response)) {
        result = SDIO_PROBE_CMD25_FAILED;
        goto done;
    }
    transfer_started = true;

    for (uint32_t index = 0U; index < count; ++index) {
        last_write_block = index;
        result = transmit_data_block_locked(
            data + (size_t)index * SDIO_SECTOR_SIZE);
        if (result != SDIO_PROBE_OK) {
            break;
        }
    }
    if (!send_command(
            12U,
            0U,
            response,
            SDIO_RESPONSE_SHORT_BITS)
        || !command_status_ok(response)
        || !wait_not_busy()) {
        if (result == SDIO_PROBE_OK) {
            result = SDIO_PROBE_CMD12_FAILED;
        }
    }
    if (result == SDIO_PROBE_OK
        && (!send_command(
                13U,
                (uint32_t)session->card.rca << 16U,
                response,
                SDIO_RESPONSE_SHORT_BITS)
            || !command_status_ok(response))) {
        result = SDIO_PROBE_CMD13_FAILED;
    }

done:
    if (transfer_started) {
        set_data_direction(false);
    }
    mutex_exit(&sdio_bus_mutex);
    return result;
}

uint8_t sdio_probe_last_write_token(void)
{
    return last_write_token;
}

uint32_t sdio_probe_last_write_block(void)
{
    return last_write_block;
}

void sdio_probe_session_close(sdio_session_t *session)
{
    mutex_enter_blocking(&sdio_bus_mutex);
    if (session->active
        && session->generation == bus_generation) {
        release_bus();
    }
    session->active = false;
    mutex_exit(&sdio_bus_mutex);
}

sdio_sector0_info_t sdio_probe_read_sector(
    uint32_t lba,
    uint8_t data[SDIO_SECTOR_SIZE])
{
    sdio_session_t session;
    sdio_sector0_info_t info;

    if (!sdio_probe_session_open(&session)) {
        memset(&info, 0, sizeof(info));
        info.card = session.card;
        info.result = session.card.result;
        memset(data, 0, SDIO_SECTOR_SIZE);
        return info;
    }
    info = sdio_probe_session_read_sector(&session, lba, data);
    sdio_probe_session_close(&session);
    return info;
}

sdio_sector0_info_t sdio_probe_read_sector0(
    uint8_t data[SDIO_SECTOR_SIZE])
{
    return sdio_probe_read_sector(0U, data);
}

sdio_probe_result_t sdio_probe_read_sectors(
    uint32_t lba,
    uint8_t *data,
    uint32_t count)
{
    sdio_session_t session;
    sdio_probe_result_t result;

    if (!sdio_probe_session_open(&session)) {
        return session.card.result;
    }
    result = sdio_probe_session_read_sectors(
        &session,
        lba,
        data,
        count);
    sdio_probe_session_close(&session);
    return result;
}

const char *sdio_probe_result_string(sdio_probe_result_t result)
{
    switch (result) {
    case SDIO_PROBE_OK:
        return "ok";
    case SDIO_PROBE_CARD_ABSENT:
        return "card_absent";
    case SDIO_PROBE_CMD0_FAILED:
        return "cmd0_failed";
    case SDIO_PROBE_CMD8_FAILED:
        return "cmd8_failed";
    case SDIO_PROBE_ACMD41_TIMEOUT:
        return "acmd41_timeout";
    case SDIO_PROBE_CMD2_FAILED:
        return "cmd2_failed";
    case SDIO_PROBE_CMD3_FAILED:
        return "cmd3_failed";
    case SDIO_PROBE_CMD9_FAILED:
        return "cmd9_failed";
    case SDIO_PROBE_INVALID_CSD:
        return "invalid_csd";
    case SDIO_PROBE_CMD7_FAILED:
        return "cmd7_failed";
    case SDIO_PROBE_ACMD6_FAILED:
        return "acmd6_failed";
    case SDIO_PROBE_CMD17_FAILED:
        return "cmd17_failed";
    case SDIO_PROBE_CMD18_FAILED:
        return "cmd18_failed";
    case SDIO_PROBE_CMD12_FAILED:
        return "cmd12_failed";
    case SDIO_PROBE_CMD24_FAILED:
        return "cmd24_failed";
    case SDIO_PROBE_CMD25_FAILED:
        return "cmd25_failed";
    case SDIO_PROBE_CMD13_FAILED:
        return "cmd13_failed";
    case SDIO_PROBE_ACMD23_FAILED:
        return "acmd23_failed";
    case SDIO_PROBE_DATA_TIMEOUT:
        return "data_timeout";
    case SDIO_PROBE_PIO_FAILED:
        return "pio_failed";
    case SDIO_PROBE_DATA_CRC_FAILED:
        return "data_crc_failed";
    case SDIO_PROBE_DATA_END_FAILED:
        return "data_end_failed";
    case SDIO_PROBE_WRITE_RESPONSE_FAILED:
        return "write_response_failed";
    default:
        return "unknown";
    }
}
