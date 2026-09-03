add_library(diagnostics STATIC
    diagnostics.c
)

target_include_directories(diagnostics
    PUBLIC
        ${CMAKE_CURRENT_SOURCE_DIR}/include
)

target_link_libraries(diagnostics
    PUBLIC
        stm32cubemx
        esp_link
        flash_driver
)
