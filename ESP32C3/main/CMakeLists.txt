idf_component_register(
    SRCS
        "main.c"
    INCLUDE_DIRS
        "."

    REQUIRES
        esp_event
        esp_netif
        network
        nvs_flash
        uart_link
)
