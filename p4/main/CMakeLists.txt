idf_component_register(
    SRCS "main.c" "modem.c" "nmea.c" "ui.c" "blackbox.c"
    INCLUDE_DIRS "."
    REQUIRES esp_driver_uart esp_timer nvs_flash fatfs vfs
)
