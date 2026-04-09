idf_component_register(SRCS "esp32s3-cam-webserver.c"
                    INCLUDE_DIRS "."
                    REQUIRES driver nvs_flash freertos esp32-camera esp_driver_usb_serial_jtag
                    PRIV_REQUIRES esp_psram)
