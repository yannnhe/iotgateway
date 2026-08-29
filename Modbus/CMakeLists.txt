add_library(modbus STATIC
    modbus.c
)

target_include_directories(modbus
    PUBLIC
        ${CMAKE_CURRENT_SOURCE_DIR}/include
)

target_link_libraries(modbus
    PUBLIC
        stm32cubemx
        flash_driver
)
