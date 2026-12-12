add_library(karta_sd STATIC
    fatfs_diskio.c
    karta_sd.c
    sd_driver.c
    sd_filesystem.c
    sdio_pio.c
    sdio_probe.c
    third_party/fatfs/ff.c
)

pico_generate_pio_header(
    karta_sd
    "${CMAKE_CURRENT_LIST_DIR}/sdio_rx.pio"
)
pico_generate_pio_header(
    karta_sd
    "${CMAKE_CURRENT_LIST_DIR}/sdio_tx.pio"
)

target_include_directories(karta_sd
    PUBLIC
        include
    PRIVATE
        .
        third_party/fatfs
)

target_link_libraries(karta_sd
    PUBLIC
        hardware_pio
        pico_sync
    PRIVATE
        hardware_clocks
        hardware_dma
        hardware_gpio
        pico_stdlib
)

target_compile_options(karta_sd PRIVATE
    -Wall
    -Wextra
)
