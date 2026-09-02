set(LVGL_ROOT ${CMAKE_CURRENT_SOURCE_DIR}/../lvgl)

# LVGL 9.5 is kept vendor-style in ../lvgl. Compile only the core, software
# renderer and three widgets used by this product; desktop, filesystem, demos,
# extra themes, fonts and unused widgets remain reference-only.
file(GLOB LVGL_CORE_SOURCES CONFIGURE_DEPENDS
    ${LVGL_ROOT}/src/lv_init.c
    ${LVGL_ROOT}/src/core/*.c
    ${LVGL_ROOT}/src/display/*.c
    ${LVGL_ROOT}/src/draw/*.c
    ${LVGL_ROOT}/src/draw/convert/lv_draw_buf_convert.c
    ${LVGL_ROOT}/src/draw/sw/*.c
    ${LVGL_ROOT}/src/draw/sw/blend/*.c
    ${LVGL_ROOT}/src/indev/*.c
    ${LVGL_ROOT}/src/misc/*.c
    ${LVGL_ROOT}/src/misc/cache/*.c
    ${LVGL_ROOT}/src/misc/cache/instance/*.c
    ${LVGL_ROOT}/src/libs/bin_decoder/lv_bin_decoder.c
    ${LVGL_ROOT}/src/tick/*.c
)

list(APPEND LVGL_CORE_SOURCES
    ${LVGL_ROOT}/src/font/lv_font.c
    ${LVGL_ROOT}/src/font/fmt_txt/lv_font_fmt_txt.c
    ${LVGL_ROOT}/src/font/lv_font_montserrat_14.c
    ${LVGL_ROOT}/src/font/lv_font_montserrat_20.c
    ${LVGL_ROOT}/src/layouts/lv_layout.c
    ${LVGL_ROOT}/src/layouts/flex/lv_flex.c
    ${LVGL_ROOT}/src/osal/lv_os.c
    ${LVGL_ROOT}/src/osal/lv_os_none.c
    ${LVGL_ROOT}/src/stdlib/lv_mem.c
    ${LVGL_ROOT}/src/stdlib/builtin/lv_mem_core_builtin.c
    ${LVGL_ROOT}/src/stdlib/builtin/lv_sprintf_builtin.c
    ${LVGL_ROOT}/src/stdlib/builtin/lv_string_builtin.c
    ${LVGL_ROOT}/src/stdlib/builtin/lv_tlsf.c
    ${LVGL_ROOT}/src/misc/cache/class/lv_cache_lru_rb.c
    ${LVGL_ROOT}/src/themes/lv_theme.c
    ${LVGL_ROOT}/src/themes/default/lv_theme_default.c
    ${LVGL_ROOT}/src/widgets/button/lv_button.c
    ${LVGL_ROOT}/src/widgets/label/lv_label.c
    ${LVGL_ROOT}/src/widgets/list/lv_list.c
)

add_library(lvgl_95 STATIC ${LVGL_CORE_SOURCES})
target_include_directories(lvgl_95 PUBLIC
    ${LVGL_ROOT}
    ${CMAKE_CURRENT_SOURCE_DIR}/include
)
target_compile_definitions(lvgl_95 PUBLIC LV_CONF_INCLUDE_SIMPLE)
target_link_libraries(lvgl_95 PUBLIC stm32cubemx)

add_library(ui STATIC
    lcd_ili9341.c
    touch_spi.c
    lvgl_port.c
    ui_app.c
)
target_include_directories(ui PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(ui PUBLIC stm32cubemx lvgl_95 modbus esp_link flash_driver)
