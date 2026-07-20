idf_component_register(SRCS "main.c" "imu9250.c" "bmp280.c" "i2c_scan.c" "wifi_server.c"
                    INCLUDE_DIRS "." "pins"
                    REQUIRES esp_driver_gpio driver esp_wifi esp_event nvs_flash esp_netif esp_http_server mdns)