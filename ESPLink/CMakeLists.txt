add_library(esp_link STATIC
    ESPLink.c
)

target_include_directories(esp_link
    PUBLIC
        ${CMAKE_CURRENT_SOURCE_DIR}/include
        ${CMAKE_CURRENT_SOURCE_DIR}/../Flash/include
)

target_link_libraries(esp_link
    PUBLIC
        stm32cubemx
        led_diagnostic
)
