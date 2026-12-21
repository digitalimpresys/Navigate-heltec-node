idf_component_register(
    SRCS "main.c" "modem.c" "nmea.c" "ui.c" "blackbox.c" "settings.c" "traffic.c" "chart.c" "tiles.c" "compass.c" "route.c" "ais.c" "wifi.c" "radar.c" "web.c" "plan.c" "plan_ui.c" "sound.c"
    INCLUDE_DIRS "."
    EMBED_FILES "web_page.html.gz"
    REQUIRES esp_http_server esp_wifi esp_netif esp_event lwip espressif__esp_wifi_remote esp_driver_uart esp_driver_jpeg esp_timer nvs_flash fatfs vfs esp32_p4_module_dev_kit lvgl__lvgl usb espressif__usb_host_cdc_acm
)
