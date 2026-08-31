add_library(flash_driver STATIC
    flash.c
    spi_flash.c
)

target_include_directories(flash_driver
    PUBLIC
        ${CMAKE_CURRENT_SOURCE_DIR}/include
)

target_link_libraries(flash_driver
    PUBLIC
        stm32cubemx
        esp_link
        led_diagnostic
)
