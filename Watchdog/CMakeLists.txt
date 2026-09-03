add_library(watchdog_supervisor STATIC
    watchdog_supervisor.c
)

target_include_directories(watchdog_supervisor
    PUBLIC
        ${CMAKE_CURRENT_SOURCE_DIR}/include
)

target_link_libraries(watchdog_supervisor
    PUBLIC
        stm32cubemx
        diagnostics
)
