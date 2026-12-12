# karta_sd

`karta_sd` is a reusable, thread-safe SD-card module for RP2350/RP2354
programs built with the Pico SDK. It owns the native 4-bit SDIO transport,
PIO programs, DMA integration, block driver, FatFs, and filesystem adapter.
It does not depend on LuaMCU board pins, PSRAM, RTC, Lua, Studio, logging, or
application code.

## Integration

Add the module after `pico_sdk_init()`:

```cmake
add_subdirectory(path/to/karta_sd)
target_link_libraries(my_program PRIVATE karta_sd)
```

It can also be fetched directly from GitHub:

```cmake
include(FetchContent)
FetchContent_Declare(
    karta_sd
    GIT_REPOSITORY https://github.com/WlodekPID/karta_SD.git
    GIT_TAG v0.1.0
)
FetchContent_MakeAvailable(karta_sd)
target_link_libraries(my_program PRIVATE karta_sd)
```

Include the public API:

```c
#include "karta_sd.h"
```

The application supplies all board-specific resources at runtime:

```c
static uint32_t receive_workspace[
    KARTA_SD_RX_WORDS_PER_SECTOR * 8U];
static uint8_t verification_workspace[4096];

const karta_sd_config_t config = {
    .clock_pin = 26U,
    .command_pin = 27U,
    .data0_pin = 28U,
    .pio = pio2,
    .transfer_clock_hz = 20000000U,
    .receive_workspace = receive_workspace,
    .receive_workspace_words =
        sizeof(receive_workspace) / sizeof(receive_workspace[0]),
    .verification_workspace = verification_workspace,
    .verification_workspace_size =
        sizeof(verification_workspace),
    .fat_timestamp = application_fat_timestamp,
};

if (!karta_sd_configure(&config)
    || !karta_sd_initialize()
    || !karta_sd_mount()) {
    /* Handle karta_sd_last_result(). */
}
```

`data0_pin` identifies four consecutive pins used as DAT0..DAT3. The clock
and command pins must not overlap those pins. The module dynamically claims
one unused state machine from the configured PIO instance and one unused DMA
channel.

The receive workspace needs at least `KARTA_SD_RX_WORDS_PER_SECTOR` words.
Its size controls the number of sectors transferred per multiblock chunk.
The verification workspace needs at least one 512-byte sector and controls
the chunk used for mandatory write readback.

The FAT timestamp callback is optional. It returns the standard packed FAT
date/time value and receives `fat_timestamp_context`. Files receive timestamp
zero when the callback is omitted.

## API layers

- Card lifecycle: `karta_sd_configure`, `karta_sd_initialize`,
  `karta_sd_deinitialize`, and `karta_sd_info`.
- Raw sectors: `karta_sd_read_sectors`, `karta_sd_write_sectors`, and
  `karta_sd_sync`.
- Filesystem lifecycle: `karta_sd_mount`, `karta_sd_unmount`, and
  `karta_sd_is_mounted`.
- Files: opaque `karta_sd_file_t` handles with open, read, write, seek, sync,
  size, position, and close operations.
- Directories: opaque `karta_sd_directory_t` handles with open, read, close,
  create, remove, and rename operations.
- Hardware diagnostics: `karta_sd_diagnostics.h` exposes SDIO session and
  result details without adding application dependencies to the module.

All public operations are synchronous. Card, filesystem, file, and directory
operations are serialized internally and may be called from either RP2354
core. Callers must still coordinate access to the same file handle when its
logical operation spans multiple API calls.

## Write safety

Every successful sector write is read back and compared byte for byte before
the operation reports success. A transport or verification failure invalidates
the active card session; the application must call `karta_sd_initialize()`
again before continuing.
