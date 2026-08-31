add_library(led_diagnostic STATIC
    led_diagnostic.c
)

target_include_directories(led_diagnostic
    PUBLIC
        ${CMAKE_CURRENT_SOURCE_DIR}/include
)

target_link_libraries(led_diagnostic
    PUBLIC
        stm32cubemx
)
